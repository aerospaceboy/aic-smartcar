from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType, VehicleControl

from aic.continuous import ContinuousTask
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.l4_follow_survey import L4_FOLLOW_REUSE_03, L4_FOLLOW_SURVEY, L4_FOLLOW_SURVEY_LOW_CAP, L4FollowSurvey
from aic.params import SceneParams
from aic.tasks import TaskOutput


def _point(x, y=0):
    return Data(x=x, y=y, z=0)


def _road(rid, left, right):
    def border(y, kind):
        return Data(type=Data(name=kind), path_points=[_point(left, y), _point(right, y)])

    lane = Data(id=rid + "-1", width=4.0, path_points=[_point(left), _point(right)],
                left_lane_id="", right_lane_id="",
                left_border=border(2, "MIDDLE_LINE"), right_border=border(-2, "SIDE_LINE"))
    return Data(id=rid, lanes=[lane], driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                predecessor_ids=[], successor_ids=[], stop_line=[])


def _setup(*, ring_gap=True, mode=L4_FOLLOW_SURVEY, continue_after_turn=False):
    elements = [Data(name=name, start_point=_point(a), end_point=_point(b)) for name, a, b in (
        ("车辆直行", 0, 15), ("连续转弯", 16, 55), ("环岛驶入、驶出", 56, 128),
        ("车辆跟随", 129, 200), ("十字路口通行", 201, 230),
    )]
    points = [_point(x) for x in range(251)]
    roads = [_road("approach", 45, 77 if ring_gap else 137), _road("follow", 121 if ring_gap else 137, 250)]
    static = Data(roads=roads, route=points, sub_scenes=elements)
    task = ContinuousTask(RoutePath.from_route(points), elements[0].end_point, SceneParams(), static=static)
    task.elements_completed = {0}
    task.continue_after_turn = continue_after_turn
    task.turn_index = 1
    task.element_records[1].timeout_observed = True
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"), retry_level=lambda: calls.append("retry"),
               get_scene_static_data=lambda: static)
    probe = L4FollowSurvey(mode)

    def frame(now, index, clock, x, *, trajectory_x=None, leader=None, gear=GearMode.PARKING, speed=0.0):
        task.observed_index = index
        car = Data(gear=gear, throttle=0.0, brake=1.0, length=4.814, width=2.18)
        element = elements[index]
        obs = [] if leader is None else [Data(id=leader, type=ObstacleType.CAR, pos_x=x + 16, pos_y=0.0,
               pos_z=0.0, ori_x=0.0, ori_y=0.0, ori_z=0.0, length=4.2, width=1.8, height=1.6,
               vel_x=1.5, vel_y=0.0, vel_z=0.0)]
        msg = Data(main_vehicle=car, scene_status=Data(sub_scene_name=element.name, end_point=element.end_point,
                   used_time=clock, time_limit=200.0), trajectory=[_point((x if trajectory_x is None else trajectory_x) + i)
                   for i in range(18)], obstacles=obs, traffic_light_groups=[], pose_gnss=Data(pos_x=x, pos_y=0))
        msg.model_copy = lambda *, update: Data(**{**vars(msg), **update})
        st = VehicleState(x, 0, 0, 0, speed, 0, x, 0, abs(element.end_point.x - x), 600 + now)
        result = probe.step(api, task, msg, st, TaskOutput(VehicleControl(gear=GearMode.PARKING), failure="initial timeout"),
                            now=now, sdk_running=True)
        probe.record_control_sent()
        return result

    return probe, calls, frame


def _arrive_ring(frame):
    for t in (0, .06, .12, .18, .24):
        frame(t, 1, t + 1.0, 24)
    frame(.30, 2, 0, 24)
    for t in (.37, .44, .51, .58, .65, .72):
        out = frame(t, 2, t - .30, 57)
    return out


def _arrive_follow(frame):
    _arrive_ring(frame)
    for t in (.78, .84, .90, .96, 1.02):
        assert not frame(t, 2, t - .30, 57).failure
    frame(1.08, 3, 0, 57)
    for t in (1.15, 1.22, 1.29, 1.36, 1.43, 1.50):
        out = frame(t, 3, t - 1.08, 130)
    return out


def test_reused_follow_controller_tracks_then_continues_after_current_target_exits():
    probe, _, frame = _setup(mode=L4_FOLLOW_REUSE_03)
    _arrive_follow(frame)
    for t in (1.57, 1.64, 1.71, 1.78):
        frame(t, 3, t - 1.08, 130, leader=5)
    frame(1.85, 3, .77, 130, leader=5, gear=GearMode.DRIVE)
    out = frame(1.95, 3, .87, 130.1, gear=GearMode.DRIVE, speed=1.)
    follow = probe.evidence["follow_handoff"]
    assert not out.failure and 0 < out.v_target <= 1.6
    assert follow["frames_under_guard_without_associated_lead"] == 1
    assert follow["leader_tracker_mode"].startswith("外推")
    # A sudden return of an unfamiliar target must still brake.
    out = frame(2.05, 3, .97, 130.2, gear=GearMode.DRIVE, speed=1., leader=6)
    assert out.vc.throttle == 0 and out.vc.brake > 0


def test_l4_archive_adapter_allows_no_junction_capture():
    probe, _, frame = _setup(mode=L4_FOLLOW_REUSE_03)
    assert probe.signal is None and probe.capture is None
    _arrive_follow(frame)
    assert probe.signal is None and probe.capture is None


def test_real_ring_refusal_then_two_bound_skips_only_and_no_leader_means_park():
    probe, calls, frame = _setup()
    out = _arrive_follow(frame)
    assert not out.failure and out.vc.gear == GearMode.PARKING
    assert calls == ["skip", "skip"] and probe.evidence["state"] == "awaiting_verified_lead"
    assert len(probe.evidence["ring_refusal"]["uncovered_reference_s_m"]) == 5
    for t in (4.6, 4.67, 4.74, 4.81, 4.88):
        out = frame(t, 3, t - 1.08, 130)
        assert out.vc.gear == GearMode.PARKING and out.vc.throttle == 0
    assert out.failure and not probe.evidence["driving_resumed"] and len(calls) == 2


def test_full_candidate_returns_turn_failure_without_requesting_a_skip():
    probe, calls, frame = _setup(continue_after_turn=True)
    for t in (0, .06, .12, .18, .24, .30):
        out = frame(t, 1, t + 1., 24)
    assert out.failure == "initial timeout"
    assert calls == [] and not probe.owns_control


def test_continuous_public_ring_bounds_never_authorize_the_second_skip():
    probe, calls, frame = _setup(ring_gap=False)
    out = _arrive_ring(frame)
    assert out.failure and probe.follow is None and calls == ["skip"]
    assert "ring_refusal" not in probe.evidence


def test_existing_follow_control_waits_for_d_and_holds_at_next_sdk_identity():
    probe, calls, frame = _setup()
    _arrive_follow(frame)
    for t in (1.57, 1.64, 1.71, 1.78):
        out = frame(t, 3, t - 1.08, 130, leader=5)
        assert out.vc.throttle == 0
    assert out.vc.gear == GearMode.DRIVE and not probe.evidence["driving_resumed"]
    out = frame(1.85, 3, .77, 130, leader=5, gear=GearMode.DRIVE)
    assert probe.evidence["driving_resumed"] and out.v_target <= 2.0
    for i in range(1, 341):
        t = 1.85 + i * .1
        out = frame(t, 3, t - 1.08, 130 + i * .2, leader=5, gear=GearMode.DRIVE, speed=2.0)
        assert not out.failure and out.vc.gear == GearMode.DRIVE
    out = frame(t + .10, 4, .02, 198.2, leader=5, gear=GearMode.DRIVE, speed=1.0)
    assert out.vc.brake > 0 and out.vc.throttle == 0
    assert probe.evidence["follow_handoff"]["sdk_advanced_after_live_following"]["sdk_element"] == "十字路口通行"
    assert calls == ["skip", "skip"]


def test_replaced_leader_id_triggers_brake_even_within_same_lane():
    probe, calls, frame = _setup()
    _arrive_follow(frame)
    for t in (1.57, 1.64, 1.71, 1.78):
        frame(t, 3, t - 1.08, 130, leader=5)
    frame(1.85, 3, .77, 130, leader=5, gear=GearMode.DRIVE)
    out = frame(1.92, 3, .84, 130.1, leader=7, gear=GearMode.DRIVE, speed=0.5)
    assert out.vc.throttle == 0 and out.vc.brake > 0
    assert "身份变化" in out.note and calls == ["skip", "skip"]


def test_one_point_six_command_keeps_measured_two_point_two_guard():
    probe, calls, frame = _setup(mode=L4_FOLLOW_SURVEY_LOW_CAP)
    _arrive_follow(frame)
    for t in (1.57, 1.64, 1.71, 1.78):
        frame(t, 3, t - 1.08, 130, leader=5)
    armed = frame(1.85, 3, .77, 130, leader=5, gear=GearMode.DRIVE)
    assert 0 < armed.v_target <= 1.6
    below_guard = frame(1.95, 3, .87, 130.22, leader=5, gear=GearMode.DRIVE, speed=2.20)
    assert not below_guard.note.startswith("跟车速度") and below_guard.v_target <= 1.6
    assert probe.follow.stop_reason is None
    above_guard = frame(2.05, 3, .97, 130.44, leader=5, gear=GearMode.DRIVE, speed=2.204)
    assert above_guard.vc.throttle == 0 and above_guard.vc.brake > 0
    assert "保护触发" in above_guard.note and calls == ["skip", "skip"]
