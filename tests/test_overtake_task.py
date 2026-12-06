"""Exercise the SDK adapter without opening simulator ports."""

from types import SimpleNamespace as NS

from metacar import DrivingType, LineType, ObstacleType

from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.overtake import OvertakeState
from aic.overtake_task import PREP_SPEED_MPS, OvertakeTask
from aic.params import SceneParams
from aic.tasks import build_task


def _task(border: LineType = LineType.DASH_LINE, home_offset: float = 0.0,
          retry_after_yield: bool = False, checkpoint_m: float = 120.0, review_footprints: bool = False,
          lane_end_m: float = 120.0) -> OvertakeTask:
    def lane(lane_id, y, left_id, right_id):
        return NS(id=lane_id, width=3.75, path_points=[NS(x=0, y=y), NS(x=lane_end_m, y=y)],
                  left_lane_id=left_id, right_lane_id=right_id,
                  left_border=NS(type=border), right_border=NS(type=border))

    road = NS(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
              lanes=[lane("home", home_offset, "left", ""),
                     lane("left", home_offset + 3.75, "", "home")])
    path = RoutePath([(0.0, 0.0), (120.0, 0.0)])
    goal = NS(x=checkpoint_m, y=0.0)
    params = SceneParams(v_cruise=5.0)
    static = NS(roads=[road])
    if review_footprints:
        return build_task("overtake-safety-review", path, goal, params, static=static)
    return OvertakeTask(path, goal, params, static=static, retry_after_yield=retry_after_yield)


def _slow_vehicle() -> NS:
    return NS(id=12, type=ObstacleType.CAR, pos_x=32.0, pos_y=0.0,
              vel_x=0.0, vel_y=0.0, ori_z=0.0, length=4.8, width=2.2)


def test_adapter_records_measured_pass_and_return_without_ending_session() -> None:
    task = _task()
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[_slow_vehicle()])
    s, v, dt = 12.0, 4.0, 0.1
    for frame in range(450):
        lateral = task.machine.offset
        state = VehicleState(s, lateral, 0.0, 0.0, v, 0.0, s, lateral, 120.0 - s, frame * dt)
        out = task.step(msg, state, dt)
        assert not out.done
        if task.maneuver_complete:
            break
        v += max(-3.0 * dt, min(1.5 * dt, out.v_target - v))
        s += v * dt
    evidence = task.maneuver_evidence()
    assert evidence["complete"], evidence
    assert evidence["observed_left_lane"] and evidence["observed_pass_clear"] and evidence["observed_return"]
    assert [event["state"] for event in evidence["states"]][-4:] == ["PASS", "CHECK_RETURN", "RETURN", "CRUISE"]


def test_adapter_does_not_use_solid_boundary_or_accept_endpoint_only() -> None:
    task = _task(LineType.SOLID_LINE)
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[_slow_vehicle()])
    for frame in range(30):
        st = VehicleState(12.0, 0.0, 0.0, 0.0, 4.0, 0.0, 12.0, 0.0, 108.0, frame * 0.1)
        assert not task.step(msg, st, 0.1).vc.left_blinker_on
    msg.obstacles.clear()
    st = VehicleState(120.0, 0.0, 0.0, 0.0, 0.0, 0.0, 120.0, 0.0, 0.0, 4.0)
    assert not task.step(msg, st, 0.1).done
    assert not task.maneuver_complete
    assert task.maneuver_evidence()["topology"] == "nondashed_boundary"


def test_adapter_preserves_given_route_before_lane_change() -> None:
    task = _task(home_offset=0.38)
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[_slow_vehicle()])
    state = VehicleState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 120.0, 0.0)
    output = task.step(msg, state, 1.0 / 30.0)
    assert task.maneuver_evidence()["topology"] == "confirmed"
    assert abs(output.vc.steering) < 0.001


def test_checkpoint_past_lane_end_does_not_count_as_return_to_home_lane() -> None:
    task = _task(lane_end_m=100.0)
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[])
    first = VehicleState(12.0, 0.0, 0.0, 0.0, 4.0, 0.0, 12.0, 0.0, 108.0, 0.0)
    task.step(msg, first, 0.1)

    # Test the checkpoint independently of the previously verified maneuver.
    task._left_seen = task._pass_seen = task._returned = True
    end = VehicleState(120.0, 0.0, 0.0, 0.0, 0.0, 0.0, 120.0, 0.0, 0.0, 25.0)
    task.step(msg, end, 0.1)
    assert not task.maneuver_evidence()["observed_home_lane_checkpoint"]
    assert not task.maneuver_complete


def test_observed_target_motion_overrides_inconsistent_velocity_components() -> None:
    task = _task()
    leader = _slow_vehicle()
    leader.vel_y = 3.0
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[leader])
    first = VehicleState(12.0, 0.0, 0.0, 0.0, 4.0, 0.0, 12.0, 0.0, 108.0, 0.0)
    assert "left_clear=0" in task.step(msg, first, 0.1).note

    leader.pos_x += 0.6
    second = VehicleState(12.8, 0.0, 0.0, 0.0, 4.0, 0.0, 12.8, 0.0, 107.2, 0.2)
    corrected = task.step(msg, second, 0.2)
    assert "left_clear=1" in corrected.note
    assert "lead_v=3.00" in corrected.note


def test_shared_sdk_id_keeps_home_lane_leader_when_obstacle_order_reverses() -> None:
    task = _task()
    leader, left_car = _slow_vehicle(), _slow_vehicle()
    left_car.pos_y = 3.75
    left_car.pos_x -= 3.0
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[leader, left_car])
    first = VehicleState(12.0, 0.0, 0.0, 0.0, 4.0, 0.0, 12.0, 0.0, 108.0, 0.0)
    task.step(msg, first, 0.1)
    leader.pos_x += 0.6
    left_car.pos_x += 0.2
    msg.obstacles.reverse()
    second = VehicleState(12.8, 0.0, 0.0, 0.0, 4.0, 0.0, 12.8, 0.0, 107.2, 0.2)
    result = task.step(msg, second, 0.2)
    assert abs(result.gap - 19.8) < 1e-6
    assert "lead_v=3.00" in result.note
    assert "left_conflicts=[(12, 2)]" in result.note


def test_missed_checkpoint_brakes_then_ends_as_failure() -> None:
    task = _task()
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[])
    task.step(msg, VehicleState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 120.0, 0.0), 0.03)
    passed_checkpoint = VehicleState(120.5, 3.75, 0.0, 0.0, 4.8, 0.0, 120.0, 3.75, 3.78, 20.0)
    braking = task.step(msg, passed_checkpoint, 0.03)
    assert braking.v_target == 0.0
    assert braking.vc.throttle == 0.0 and braking.vc.brake > 0.0
    assert not braking.done and not braking.failure

    passed_checkpoint.v = 0.0
    stopped = task.step(msg, passed_checkpoint, 0.4)
    assert stopped.failure and not stopped.done
    assert not task.maneuver_complete


def _after_yield(enabled: bool = True):
    task = _task(retry_after_yield=enabled)
    leader = _slow_vehicle()
    leader.pos_x = 22.56
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[leader])
    st = VehicleState(12.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.0, 0.0, 108.0, 0.0)
    task.step(msg, st, 0.1)
    task.machine.state = OvertakeState.ABORT
    task.machine.abort_reason = "left_lane_conflict"
    task.machine._t_change = task.machine._dur
    st.sim_t = 0.1
    task.step(msg, st, 0.1)
    return task, msg, st


def test_stopped_preparation_waits_then_leaves_machine_on_measured_speed_only() -> None:
    task, msg, st = _after_yield()
    for frame in range(2, 8):
        st.sim_t = frame / 10
        assert "stop_preparation=0" in task.step(msg, st, 0.1).note
    for frame in range(8, 12):
        st.sim_t = frame / 10
        assert task.step(msg, st, 0.1).v_target == PREP_SPEED_MPS
        assert task.machine.state is OvertakeState.CHECK_GAP
    st.v = 0.95
    for frame in range(12, 15):
        st.x += 0.095
        st.s = st.x
        st.sim_t = frame / 10
        task.step(msg, st, 0.1)
    assert task.machine.state is OvertakeState.CHANGE_LANE
    assert task.maneuver_evidence()["stopped_preparation_attempts"] == 1


def test_preparation_is_opt_in_and_cancels_when_left_conflict_returns() -> None:
    for enabled in (False, True):
        task, msg, st = _after_yield(enabled)
        for frame in range(2, 10):
            st.sim_t = frame / 10
            out = task.step(msg, st, 0.1)
        assert out.v_target == (PREP_SPEED_MPS if enabled else 0.0)
        left_car = _slow_vehicle()
        left_car.id = 27
        left_car.pos_x = 13.0
        left_car.pos_y = 3.75
        msg.obstacles.append(left_car)
        st.sim_t = 1.0
        out = task.step(msg, st, 0.1)
        assert out.v_target == 0.0
        assert out.vc.throttle == 0.0 and out.vc.brake > 0.0
        assert not out.vc.left_blinker_on
        assert task.machine.state is OvertakeState.CHECK_GAP


def test_preparation_does_not_start_with_insufficient_stopping_margin() -> None:
    task, msg, st = _after_yield()
    obstruction = _slow_vehicle()
    obstruction.id = 27
    obstruction.pos_x = 17.8
    obstruction.type = ObstacleType.STATIC
    msg.obstacles.append(obstruction)
    for frame in range(2, 20):
        st.sim_t = frame / 10
        task.step(msg, st, 0.1)
    assert task.machine.state is OvertakeState.CHECK_GAP
    assert task.maneuver_evidence()["stopped_preparation_attempts"] == 0


def test_short_checkpoint_prevents_committing_to_an_incomplete_maneuver() -> None:
    task = _task(checkpoint_m=80.0)
    lead = _slow_vehicle()
    lead.pos_x = 49.0
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[lead])
    for frame in range(12):
        t = frame / 10
        lead.pos_x = 49.0 + 3.0 * t
        x = 24.0 + 4.78 * t
        st = VehicleState(x, 0.0, 0.0, 0.0, 4.78, 0.0, x, 0.0, 80.0 - x, t)
        assert not task.step(msg, st, 0.1).vc.left_blinker_on
    budget = task.maneuver_evidence()["last_maneuver_budget"]
    assert budget["reason"] == "insufficient_checkpoint_space"
    assert budget["required_m"] > budget["available_m"]
    assert budget["target_speed_mps"] == 3.0
    assert task.machine.state is OvertakeState.CHECK_GAP


def test_commit_checks_advertised_time_and_conflicts_beyond_initial_lane_window() -> None:
    for reason in ("insufficient_sdk_time", "projected_left_lane_conflict"):
        task = _task()
        lead = _slow_vehicle()
        msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[lead])
        if reason == "insufficient_sdk_time":
            msg.scene_status = NS(time_limit=13.0)
        else:
            left_car = _slow_vehicle()
            left_car.id = 29
            left_car.pos_x = 44.0
            left_car.pos_y = 3.75
            msg.obstacles.append(left_car)
        for frame in range(9):
            t = frame / 10
            x = 12.0 + 4.0 * t
            st = VehicleState(x, 0.0, 0.0, 0.0, 4.0, 0.0, x, 0.0, 120.0 - x, t)
            out = task.step(msg, st, 0.1)
            assert not out.vc.left_blinker_on
        assert "left_clear=1" in out.note
        assert task.maneuver_evidence()["last_maneuver_budget"]["reason"] == reason
        assert task.machine.state is OvertakeState.CHECK_GAP


def test_opt_in_footprint_review_adds_stop_on_observed_overlap_only() -> None:
    standard = _task()
    review = _task(review_footprints=True)
    car = _slow_vehicle()
    car.pos_x, car.ori_z = 5.0, 90.0
    msg = NS(main_vehicle=NS(length=4.814, width=2.18), obstacles=[car])
    st = VehicleState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 120.0, 0.0)
    assert review.step(msg, st, 0.03).vc == standard.step(msg, st, 0.03).vc
    before = review.maneuver_evidence()["independent_footprint_review"]
    assert round(before["minimum_signed_clearance_sample"]["signed_clearance_m"], 3) == 1.493
    car.pos_x = -3.5
    st.sim_t += 0.1
    output = review.step(msg, st, 0.1)
    measurement = review.maneuver_evidence()["independent_footprint_review"]
    assert measurement["sampled_footprint_overlap_frames"] == 1
    assert round(measurement["first_sampled_footprint_overlap"]["signed_clearance_m"], 3) == -0.007
    assert output.v_target == 0.0 and output.vc.brake > 0.0
    assert not standard.maneuver_evidence().get("independent_footprint_review")
