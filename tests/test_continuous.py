from dataclasses import replace

from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType, VehicleControl
import pytest

from aic.continuous import (
    L1_PARK_AUDIT_KEY, L1_PARK_SLOW_KEY, L2_PARK_AUDIT_KEY, ContinuousRecoveryProbe, ContinuousTask,
    ContinuousTerminalSkipProbe, plan_route,
)
from aic.continuous_parking import L1VerticalParkTask
from aic.continuous_recovery import ContinuousSkipRetryProbe
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.parking_maneuver import StationaryParkingManeuver
from aic.scene import SceneSession, _sdk_geometry
from aic.tasks import AuditedParkTask, ParkTask, TaskOutput


def point(x, y):
    return Data(x=x, y=y)


def scene(points, roads=(), elements=()):
    return Data(route=[point(*p) for p in points], roads=roads, sub_scenes=elements)


def road(name, points, successors=()):
    return Data(id=name, successor_ids=successors, predecessor_ids=(),
                driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                lanes=[Data(path_points=[point(*p) for p in points])])


def test_route_gap_requires_continuous_sdk_lane_evidence():
    points = [(0, 0), (3, 0), (11, 0), (14, 0)]
    unrelated = road("unrelated", [(3, 4), (11, 4)])
    blocked = plan_route(scene(points, [unrelated]))
    assert blocked[0].path.length == 3
    assert blocked[0].unverified_gap == 8

    # The SDK provides a single lane with a continuous centerline across the gap.
    lane = road("connected", [(0, 0), (3, 0), (6, 1), (9, 1), (11, 0), (14, 0)])
    joined = plan_route(scene(points, [lane]))
    assert len(joined) == 1 and joined[0].unverified_gap is None
    assert (6, 1) in joined[0].path.pts


def test_adjacent_lanes_do_not_bridge_without_directional_topology():
    points = [(0, 0), (3, 0), (11, 0), (14, 0)]
    first = road("a", [(0, 0), (3, 0), (5, 0), (7, 0)])
    second = road("b", [(7, 0), (9, 0), (11, 0), (14, 0)])
    assert len(plan_route(scene(points, [first, second]))) == 2
    first.successor_ids = ("b",)
    assert len(plan_route(scene(points, [first, second]))) == 1


def packet(x, y, t, name, end, speed=1.0, time_limit=100.0):
    return Data(pose_gnss=Data(pos_x=x, pos_y=y, ori_z=0.0), main_vehicle=Data(speed=speed),
                scene_status=Data(used_time=t, sub_scene_name=name, end_point=end, time_limit=time_limit),
                traffic_light_groups=(), obstacles=())


def test_l2_final_parallel_parking_waits_for_p_feedback_and_uses_existing_audit(monkeypatch):
    points = [(i, 0) for i in range(66)]
    approach = Data(name="道路", start_point=point(0, 0), end_point=point(10, 0))
    parking = Data(name="平行车道泊车", start_point=point(10, 0), end_point=point(65, 0))
    static = scene(points, elements=[approach, parking])
    task = ContinuousTask(RoutePath(points), approach.end_point, SceneParams(), static=static,
                          parking_profile=L2_PARK_AUDIT_KEY)
    prior = task.frame_state(packet(9, 0, 1.0, approach.name, approach.end_point), None)
    msg = packet(10, 0, 0.033, parking.name, parking.end_point)
    assert task.frame_state(msg, (prior.v, prior.sim_t)).x == parking.start_point.x
    msg.main_vehicle = Data(length=4.814, width=2.18, gear=GearMode.DRIVE, throttle=0.017, brake=0.0)
    msg.obstacles = [Data(type=ObstacleType.PARKING_SLOT, length=5.5, width=2.5,
                          pos_x=65.0, pos_y=0.0, ori_z=0.0)]
    moving = VehicleState(48.4, 0.0, 0.0, 0.0, 3.0, 0.0, 48.4, 0.0, 16.6, 20.0)
    searches = []

    def reject_plan(maneuver, *args):
        assert maneuver.audit_variant and maneuver.gear_ack_wall_guard
        searches.append(args)
        maneuver.plan_reason = "full-body sweep rejected"
        return False

    monkeypatch.setattr(StationaryParkingManeuver, "_choose_plan", reject_plan)
    assert task.step(msg, moving, 0.1).vc.brake > 0
    assert not searches and not task.elements_completed - {0}
    assert isinstance(task.parking_tasks[1], AuditedParkTask)
    msg.main_vehicle.throttle, msg.main_vehicle.brake = 0.0, 0.05
    stopped = replace(moving, x=49.1, d_goal=15.9, v=0.0)
    assert task.step(msg, stopped, 0.1).vc.gear is GearMode.PARKING
    assert not searches
    msg.main_vehicle.gear = GearMode.PARKING
    for _ in range(3):
        result = task.step(msg, stopped, 0.1)
    assert len(searches) == 1 and result.vc.gear is GearMode.PARKING and result.failure
    task.step(msg, stopped, 0.1)
    assert len(searches) == 1

    plain = ContinuousTask(RoutePath(points), approach.end_point, SceneParams(), static=static)
    plain.element_index = 1
    plain.step(msg, replace(stopped, x=30.0, d_goal=35.0), 0.1)
    assert type(plain.parking_tasks[1]) is ParkTask


def test_l2_parallel_parking_refuses_unverified_final_checkpoint():
    points = [(i, 0) for i in range(31)]
    target = Data(name="平行车道泊车", start_point=point(0, 0), end_point=point(30, 0))
    opts = dict(static=scene(points, elements=[target]), parking_profile=L2_PARK_AUDIT_KEY)
    for name, goal in ((target.name, None), (target.name, point(27, 0)), ("垂直车道泊车", target.end_point)):
        task = ContinuousTask(RoutePath(points), target.end_point, SceneParams(), **opts)
        msg = packet(0, 0, 0.033, name, goal, speed=0.0)
        out = task.step(msg, task.frame_state(msg, None), 0.033)
        assert out.vc.gear is GearMode.PARKING and "SDK 检查点" in out.failure
        assert task.parking_tasks == {}
    with pytest.raises(ValueError, match="lianxu2"):
        SceneSession("lianxu", L2_PARK_AUDIT_KEY).run()


def test_l1_parking_stays_on_approach_until_the_published_hard_lines_bind():
    points = [(i, 0) for i in range(31)]
    target = Data(name="垂直泊车", start_point=point(0, 0), end_point=point(30, 0))
    static = scene(points, elements=[target])
    task = ContinuousTask(RoutePath(points), target.end_point, SceneParams(), static=static,
                          parking_profile=L1_PARK_AUDIT_KEY)
    msg = packet(0, 0, 0.0, target.name, target.end_point)
    msg.main_vehicle = Data(speed=1.0, gear=GearMode.DRIVE, length=4.814, width=2.18, brake=0.0, throttle=0.0)
    task.step(msg, task.frame_state(msg, None), 0.033)
    trial = task.parking_tasks[0]
    assert isinstance(trial, L1VerticalParkTask) and trial.maneuver.marking is None
    assert trial.maneuver.stationary is None
    near = VehicleState(21.0, 0.0, 0.0, 0.0, 1.0, 0.0, 21.0, 0.0, 9.0, 1.0)
    out = task.step(msg, near, 0.033)
    assert out.vc.brake > 0 and trial.maneuver.stationary["search_attempts"] == 0
    assert trial.acceptance["continuous_marking_handoff"]["last_refusal"]["reason"]
    with pytest.raises(ValueError, match="lianxu"):
        SceneSession("lianxu2", L1_PARK_AUDIT_KEY).run()


def test_l1_slow_profile_caps_speed_and_retains_the_stationary_brake_guard():
    points = [(i, 0) for i in range(181)]
    final = Data(name="垂直泊车", start_point=point(0, 0), end_point=point(180, 0))
    static = scene(points, elements=[final])
    task = ContinuousTask(RoutePath(points), final.end_point, SceneParams(), static=static,
                          parking_profile=L1_PARK_SLOW_KEY)
    msg = packet(0, 0, 1.0, final.name, final.end_point, speed=0.7)
    msg.main_vehicle = Data(speed=0.7, gear=GearMode.DRIVE, length=4.814, width=2.18, brake=0.0, throttle=0.0)
    start = task.frame_state(msg, None)
    assert task.step(msg, start, 0.033).v_target == 1.8
    near = replace(start, x=110.0, s=110.0, d_goal=70.0, sim_t=50.0)
    assert task.step(msg, near, 0.033).v_target == 1.1
    trial = task.parking_tasks[0]
    side_vehicle = Data(type=ObstacleType.CAR, length=4.0, width=1.8, pos_x=110.0, pos_y=4.20, ori_z=0.0)
    msg.obstacles = [side_vehicle]
    assert task.step(msg, near, 0.033).v_target == pytest.approx(0.68, abs=0.03)
    assert trial.maneuver.stationary is None
    side_vehicle.pos_y = 3.20
    command = task.step(msg, near, 0.033)
    assert command.vc.brake == trial.maneuver.brake_request and command.vc.throttle == 0.0
    assert trial.maneuver.stationary["search_attempts"] == 0


@pytest.mark.parametrize("observations, searches_expected", (("fresh", 1), ("stale", 0), ("duplicate", 0), ("no neighbor", 0)))
def test_l1_search_revalidates_slot_and_neighbor_from_acknowledged_park_frame(monkeypatch, observations, searches_expected):
    lane = RoutePath([(-20, 0), (20, 0)])
    goal = point(0, 0)
    target = Data(name="垂直泊车", start_point=point(-20, 0), end_point=goal)
    task = L1VerticalParkTask(lane, goal, SceneParams(), static=scene(lane.pts, elements=[target]), active_element=target)
    maneuver = task.maneuver
    maneuver.marking = Data(stopping_envelope_safe=lambda *args, **kwargs: True)
    maneuver.past_route = lane
    searches = []

    def reject(*args):
        searches.append(args)
        maneuver.plan_reason = "no checked arc"
        return False

    monkeypatch.setattr(maneuver, "_choose_plan", reject)
    slot = Data(type=ObstacleType.PARKING_SLOT, length=5.5, width=2.5, pos_x=0.0, pos_y=0.0, ori_z=0.0)
    neighbor = Data(type=ObstacleType.CAR, length=4.0, width=1.8, pos_x=-4.0, pos_y=4.0, ori_z=0.0)
    msg = Data(main_vehicle=Data(gear=GearMode.PARKING, length=4.814, width=2.18, brake=1.0, throttle=0.0),
               obstacles=[slot, neighbor])
    state = VehicleState(4.5, 0.0, 0.0, 0.0, 0.0, 0.0, 24.5, 0.0, 4.5, 1.0)
    maneuver.step(msg, state, 0.1, goal)
    assert not searches
    msg.obstacles = {"fresh": [slot, neighbor], "stale": [neighbor], "duplicate": [slot, slot, neighbor],
                     "no neighbor": [slot]}[observations]
    for _ in range(3):
        command, done = maneuver.step(msg, state, 0.1, goal)
    assert not done and command.gear is GearMode.PARKING
    assert len(searches) == searches_expected and maneuver.failure
    rejected = maneuver.acceptance["rejection_geometry"]
    expected_slots = 0 if observations == "stale" else 2 if observations == "duplicate" else 1
    assert len(rejected["slot_candidates"]) == expected_slots
    assert len(rejected["obstacle_corners"]) == (0 if observations == "no neighbor" else 1)


def test_sdk_geometry_archive_preserves_directed_links_and_published_landmarks():
    p0, p1 = Data(x=0, y=1, z=2), Data(x=3, y=4, z=5)
    left = Data(type=Data(name="MIDDLE_LINE"), path_points=[p0, p1])
    right = Data(type=Data(name="DASH_LINE"), path_points=[p1, p0])
    lane = Data(id="B1", width=3.5, left_lane_id="B2", right_lane_id="", path_points=[p0, p1],
                left_border=left, right_border=right)
    published_road = Data(id="B", begin_pos=p0, end_pos=p1, driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"),
                          traffic_sign_type=Data(name="STOP_SIGN"), predecessor_ids=["A"], successor_ids=["C"],
                          stop_line=[p0, p1], lanes=[lane])
    static = Data(route=[p0, p1], roads=[published_road],
                  sub_scenes=[Data(name="first", start_point=None, end_point=p1)])
    layout = _sdk_geometry(static)
    assert layout["route_xy"] == [[0, 1], [3, 4]]
    assert layout["sub_scenes"] == [{"name": "first", "start_xyz": None, "end_xyz": [3, 4, 5]}]
    road = layout["roads"][0]
    assert (road["predecessor_ids"], road["successor_ids"]) == (["A"], ["C"])
    assert road["traffic_sign_type"] == "STOP_SIGN" and road["stop_line"] == [[0, 1], [3, 4]]
    assert road["lanes"][0]["left_lane_id"] == "B2"
    assert road["lanes"][0]["borders"][0] == {"kind": "MIDDLE_LINE", "xy": [[0, 1], [3, 4]]}


def test_subscene_reset_is_not_a_completed_element_without_pose_evidence():
    points = [(i, 0) for i in range(21)]
    first = Data(name="a", start_point=point(0, 0), end_point=point(10, 0))
    second = Data(name="b", start_point=point(10, 0), end_point=point(20, 0))
    static = scene(points, elements=[first, second])
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=static)
    prior = task.frame_state(packet(0, 0, 99.98, "a", first.end_point), None)
    new_msg = packet(10, 0, 0.02, "b", second.end_point)
    current = task.frame_state(new_msg, (prior.v, prior.sim_t))
    out = task.step(new_msg, current, current.sim_t - prior.sim_t)
    assert current.sim_t > prior.sim_t
    assert not out.done
    assert task.acceptance["elements_completed"] == 0


def test_velocity_envelope_brakes_before_turn_but_does_not_cap_long_approach():
    straight = [(i, 0) for i in range(25)]
    corner = [(24, i) for i in range(1, 15)]
    points = straight + corner
    task = ContinuousTask(RoutePath(points), None, replace(SceneParams(), v_cruise=5.0), static=scene(points))
    assert task.planned_speed(0, 0) == 5.0
    assert task.planned_speed(0, 22) < 4.0


def test_speed_constraint_records_sdk_sign_and_nominal_lead_without_changing_targets():
    points = [(i, 0) for i in range(41)]
    element = Data(name="bend", start_point=point(0, 0), end_point=point(40, 0))
    task = ContinuousTask(RoutePath(points), element.end_point, SceneParams(), static=scene(points, elements=[element]))
    msg = packet(2.0, 0, 1.0, element.name, element.end_point)
    msg.obstacles = [Data(type=ObstacleType.SPEED_LIMIT_SIGN, extra_info="SpeedLimit|9")]
    state = task.frame_state(msg, None)
    signed = task.step(msg, state, 0.033)
    assert signed.v_target == 2.375 and signed.speed_limit == 2.5
    assert "speed_constraint=sdk_speed_sign" in signed.note

    msg = packet(2.0, 0, 1.033, element.name, element.end_point)
    msg.obstacles = [Data(type=ObstacleType.CAR, pos_x=8.0, pos_y=0.0, vel_x=1.0, vel_y=0.0)]
    state = task.frame_state(msg, (state.v, state.sim_t))
    following = task.step(msg, state, 0.033)
    assert following.gap == 6.0 and following.v_target == pytest.approx(1 + 0.65 * (6.0 - 5.15))
    assert "speed_constraint=lead_gap" in following.note
    evidence = task.acceptance["element_evidence"][0]
    assert evidence["speed_constraint_frames"] == {"sdk_speed_sign": 1, "lead_gap": 1}
    assert evidence["speed_sign_observed_frames"] == evidence["lead_observed_frames"] == 1

def test_same_element_clock_reset_freezes_last_trusted_projection():
    points = [(i, 0) for i in range(21)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(20, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first]))
    prev = None
    for i in range(11):
        frame = task.frame_state(packet(i, 0, 197.98 + 0.2 * i, "bend", first.end_point), prev)
        prev = frame.v, frame.sim_t
    reset = packet(0, 0, 0.0, "bend", first.end_point, speed=0.0)
    after = task.frame_state(reset, prev)
    assert after.s == frame.s == 10.0
    assert task.step(reset, after, after.sim_t - frame.sim_t).failure
    evidence = task.acceptance["pose_discontinuity"]
    assert evidence["clock_reset"] and evidence["jump_m"] == 10.0
    assert task.acceptance["elements_completed"] == 0


def test_ordered_advance_separates_checkpoint_boundary_and_score_evidence():
    points = [(i, 0) for i in range(11)]
    first = Data(name="a", start_point=point(0, 0), end_point=point(4, 0))
    second = Data(name="b", start_point=point(4, 0), end_point=point(10, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first, second]))
    entry = task.frame_state(packet(0, 0, 0.0, first.name, first.end_point), None)
    task.observe_boundary((), nearby_geometry=False)
    checkpoint = task.frame_state(packet(3, 0, 3.0, first.name, first.end_point), (entry.v, entry.sim_t))
    task.observe_boundary(("SOLID_LINE",), nearby_geometry=True)
    task.frame_state(packet(4, 0, 0.033, second.name, second.end_point), (checkpoint.v, checkpoint.sim_t))
    a, b = task.acceptance["element_evidence"]
    assert a["sdk_checkpoint_xy"] == [4, 0]
    assert a["closest_checkpoint_pose"]["checkpoint_distance_m"] == 1.0
    assert a["outcome"] == "sdk_advanced_after_checkpoint_proximity"
    assert a["clock_resets_in_element"] == 0 and a["exit"]["next_clock_reset"]
    assert a["hard_line_overlap_frames"] == {"SOLID_LINE": 1} and a["official_element_score"] is None
    assert b["hard_line_evidence"] == "unavailable" and b["hard_line_overlap_frames"] is None


def test_near_deadline_reset_is_a_failure_even_without_position_jump():
    points = [(i, 0) for i in range(21)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(20, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first]))
    before = task.frame_state(packet(2, 0, 99.98, first.name, first.end_point), None)
    msg = packet(0, 0, 0.0, first.name, first.end_point, speed=0.0)
    reset = task.frame_state(msg, (before.v, before.sim_t))
    assert task.step(msg, reset, reset.sim_t - before.sim_t).failure
    row = task.acceptance["element_evidence"][0]
    assert row["outcome"] == "timeout_reset_observed"
    assert row["first_clock_reset"]["sdk_time_before_s"] == 99.98
    assert row["sdk_time_limit_s"] == 100.0 and row["clock_resets_in_element"] == 1


def test_prolonged_stall_and_persistent_route_error_end_the_training_attempt():
    points = [(i, 0) for i in range(31)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(30, 0))
    static = scene(points, elements=[first])
    for y, seconds, expect in ((0.0, 21, "未取得"), (2.1, 2, "持续偏离")):
        task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=static)
        prev = None
        for i in range(seconds * 10):
            msg = packet(0, y, i / 10, first.name, first.end_point, speed=0.0)
            st = task.frame_state(msg, prev)
            out = task.step(msg, st, 0.1)
            prev = st.v, st.sim_t
            if out.failure:
                break
        assert expect in out.failure
        assert out.vc.gear.name == "PARKING"
        assert task.acceptance["elements_completed"] == 0
        assert expect in task.acceptance["element_evidence"][0]["candidate_failure"]


def _recovery_fixture(action, *, request_error=None):
    points = [(i, 0) for i in range(25)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(12, 0))
    second = Data(name="bend", start_point=point(12, 0), end_point=point(24, 0))
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=scene(points, elements=[first, second]))
    task.observed_index = 0
    calls = []
    def request(command):
        calls.append(command)
        if request_error:
            raise request_error

    api = Data(retry_level=lambda: request("retry"), skip_level=lambda: request("skip"))
    probe = ContinuousRecoveryProbe(action)

    def frame(now, raw, *, gear=GearMode.PARKING, brake=0.0, speed=0.0, x=7.0,
              element=first, reported=None, sdk_running=True, failed=True):
        msg = packet(x, 0, raw, element.name, element.end_point if reported is None else reported, speed)
        msg.main_vehicle.gear = gear
        msg.main_vehicle.throttle = 0.0
        msg.main_vehicle.brake = brake
        st = VehicleState(x, 0.0, 0.0, 0.0, speed, 0.0, x, 0.0, 10.0, 15.0 + now)
        normal = TaskOutput(VehicleControl(gear=GearMode.DRIVE), failure="off route" if failed else "")
        return probe.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)

    return probe, calls, first, second, frame


def test_retry_requires_confirmed_stop_and_both_clock_rewind_and_sdk_start():
    probe, calls, _, _, frame = _recovery_fixture("retry")
    assert frame(0.0, 15.0, failed=False).vc.gear == GearMode.DRIVE
    braking = frame(0.1, 15.1, gear=GearMode.DRIVE, speed=0.5)
    assert braking.vc.brake > 0 and not calls
    frame(0.3, 15.3, gear=GearMode.DRIVE, brake=0.06)
    frame(0.5, 15.5)
    assert not calls
    frame(0.7, 15.7)
    assert calls == ["retry"]
    probe.record_control_sent()
    assert not frame(0.8, 0.02, x=7.0).failure
    assert frame(0.9, 0.12, x=0.0).failure
    assert calls == ["retry"] and probe.evidence["state"] == "confirmed_parked"
    assert probe.evidence["request_frame_send_completed"]
    assert probe.evidence["confirmation_pose"]["elapsed_s"] > probe.evidence["request_pose"]["elapsed_s"]


def test_skip_uses_next_checkpoint_even_when_names_repeat_and_never_resumes():
    probe, calls, _, second, frame = _recovery_fixture("skip")
    frame(0.0, 15.0)
    frame(0.2, 15.2)
    probe.record_control_sent()
    assert not frame(0.3, 0.03, element=second, reported=point(19, 0)).failure
    requested = frame(0.4, 0.10, element=second, gear=GearMode.DRIVE, speed=0.4, x=12.0)
    assert requested.vc.brake > 0 and requested.vc.throttle == 0
    finished = frame(0.6, 0.30, element=second, x=12.0)
    assert finished.failure and finished.vc.gear == GearMode.PARKING
    assert calls == ["skip"]
    assert probe.evidence["confirmed_skip_rule_element_points"] == 0
    assert not probe.evidence["continuous_time_bonus_eligible"]


def test_recovery_stays_parked_without_ack_or_live_sdk():
    probe, calls, _, _, frame = _recovery_fixture("retry")
    frame(0.0, 15.0)
    frame(0.2, 15.2)
    end = frame(3.3, 16.0)
    assert end.failure and end.vc.gear == GearMode.PARKING
    assert calls == ["retry"] and probe.evidence["state"] == "unconfirmed"

    probe, calls, _, _, frame = _recovery_fixture("skip")
    frame(0.0, 15.0)
    assert frame(0.2, 15.2, sdk_running=False).failure
    assert not calls and probe.evidence["state"] == "session_ended"

    probe, _, _, _, frame = _recovery_fixture("retry")
    frame(0.0, 15.0)
    frame(0.2, 15.2)
    probe.record_stream_end("connection_interrupted")
    assert probe.evidence["state"] == "stream_ended_unconfirmed"
    assert "request_frame_send_completed" not in probe.evidence


def test_near_platform_deadline_declines_retry_instead_of_crediting_auto_reset():
    probe, calls, _, _, frame = _recovery_fixture("retry")
    frame(0.0, 99.0)
    result = frame(0.2, 99.2)
    assert result.failure and result.vc.gear == GearMode.PARKING
    assert not calls and probe.evidence["state"] == "ineligible"


def test_recovery_propagates_request_errors_for_session_logging():
    probe, calls, _, _, frame = _recovery_fixture("retry", request_error=OSError("SDK request failed"))
    # An unavailable or failing SDK request is an auditable session failure.
    frame(0.0, 15.0)
    with pytest.raises(OSError, match="SDK request failed"):
        frame(0.2, 15.2)
    assert calls == ["retry"] and probe.evidence["state"] == "requesting"


def test_l2_terminal_skip_waits_parked_for_code5_without_claiming_a_score():
    final = Data(name="平行车道泊车", start_point=point(12, 0), end_point=point(40, 0))
    first = Data(name="bend", start_point=point(0, 0), end_point=point(12, 0))
    task = Data(observed_index=1, elements=[first, final], elements_completed={0},
                parking_profile=L2_PARK_AUDIT_KEY, _distance=ContinuousTask._distance,
                parking_tasks={1: Data(acceptance={"stationary_search": {
                    "park_confirmed": {"gear_feedback": "PARKING"}, "outcome": "sweep rejected"}})})
    state = VehicleState(25, 0, 0, 0, 0, 0, 25, 0, 15, 30)
    msg = packet(25, 0, 15, final.name, final.end_point, speed=0)
    msg.main_vehicle = Data(gear=GearMode.PARKING, brake=1, throttle=0)
    normal = TaskOutput(VehicleControl(gear=GearMode.PARKING), failure="sweep rejected")
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"))
    probe = ContinuousTerminalSkipProbe()
    assert not probe.step(api, task, msg, state, normal, now=0.0, sdk_running=True).failure
    assert not calls
    assert not probe.step(api, task, msg, state, normal, now=0.2, sdk_running=True).failure
    assert calls == ["skip"]
    probe.record_control_sent()
    probe.record_stream_end("platform_end")
    assert probe.evidence["state"] == "terminal_platform_end_observed"
    assert probe.evidence["official_score"] is None

    task.elements_completed.clear()
    refusal = ContinuousTerminalSkipProbe()
    refusal.step(api, task, msg, state, normal, now=0.0, sdk_running=True)
    assert refusal.step(api, task, msg, state, normal, now=0.2, sdk_running=True).failure
    assert calls == ["skip"]


@pytest.mark.parametrize("teleported_by_skip", [False, True])
def test_skip_retry_requires_persistent_position_mismatch_and_records_public_route(teleported_by_skip):
    points = [(i, 0) for i in range(41)]
    first = Data(name="bend", start_point=point(0, 0), end_point=point(20, 0))
    second = Data(name="bend", start_point=point(20, 0), end_point=point(40, 0))
    static = scene(points, elements=[first, second])
    task = ContinuousTask(RoutePath(points), first.end_point, SceneParams(), static=static)
    task.observed_index = 0
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"), retry_level=lambda: calls.append("retry"),
               get_scene_static_data=lambda: static)
    probe = ContinuousSkipRetryProbe()

    def step(now, raw, x, element, gear=GearMode.PARKING):
        msg = packet(x, 0, raw, element.name, element.end_point, speed=0)
        msg.main_vehicle = Data(gear=gear, brake=1, throttle=0)
        msg.trajectory = [Data(x=i, y=0, z=0) for i in range(20, 40)]
        st = VehicleState(x, 0, 0, 0, 0, 0, x, 0, 15, 100 + now)
        normal = TaskOutput(VehicleControl(gear=GearMode.DRIVE), failure="timeout")
        return probe.step(api, task, msg, st, normal, now=now, sdk_running=True)

    step(0, 1, 3, first)
    step(0.2, 1.2, 3, first)
    assert calls == ["skip"]
    probe.record_control_sent()
    new_x = 20 if teleported_by_skip else 3
    step(0.3, 0.03, new_x, second)
    step(0.6, 0.35, new_x, second)
    before = step(0.95, 0.70, new_x, second)
    assert before.vc.gear is GearMode.PARKING and not before.failure
    if teleported_by_skip:
        stopped = step(3.0, 2.8, new_x, second)
        assert stopped.failure and calls == ["skip"]
    else:
        assert calls == ["skip", "retry"]
        assert not step(1.0, 0.04, 3, second).failure  # Clock alone is insufficient.
        assert not step(1.1, 0.06, 20, second).failure
        assert probe.retry_confirmed_at is None
        probe.record_control_sent()
        assert not step(1.2, 0.08, 20, second).failure
        assert step(1.4, 0.10, 20, second).failure
        assert probe.evidence["state"] == "retry_confirmed_parked"
        assert probe.evidence["retry_confirmation"]["xy_m"] == [20, 0]
        assert probe.evidence["retry_frame_send_completed"]
    assert probe.evidence["route_samples"][0]["trajectory_point_count"] == 20
    assert len(probe.evidence["trajectory_snapshots"]) == 1
    assert not probe.evidence["driving_resumed"]
