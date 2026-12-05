from dataclasses import replace

from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType, VehicleControl
import pytest

from aic.continuous import ContinuousRecoveryProbe, ContinuousTask, plan_route
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.tasks import TaskOutput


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
