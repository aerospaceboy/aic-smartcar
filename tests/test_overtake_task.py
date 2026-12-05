"""Exercise the SDK adapter without opening simulator ports."""

from types import SimpleNamespace as NS

from metacar import DrivingType, LineType, ObstacleType

from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.overtake_task import OvertakeTask
from aic.params import SceneParams


def _task(border: LineType = LineType.DASH_LINE) -> OvertakeTask:
    def lane(lane_id, y, left_id, right_id):
        return NS(id=lane_id, width=3.75, path_points=[NS(x=0, y=y), NS(x=120, y=y)],
                  left_lane_id=left_id, right_lane_id=right_id,
                  left_border=NS(type=border), right_border=NS(type=border))

    road = NS(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
              lanes=[lane("home", 0.0, "left", ""), lane("left", 3.75, "", "home")])
    path = RoutePath([(0.0, 0.0), (120.0, 0.0)])
    return OvertakeTask(path, NS(x=120.0, y=0.0), SceneParams(v_cruise=5.0), static=NS(roads=[road]))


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
