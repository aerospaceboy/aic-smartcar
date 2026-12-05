from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType

from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.parking_maneuver import StationaryParkingManeuver
from aic.tasks import ParkTask, StationaryAuditParkTask, build_task


def _message(gear, throttle=0.0, brake=0.0):
    return Data(main_vehicle=Data(length=4.814, width=2.18, gear=gear, throttle=throttle, brake=brake),
                obstacles=[Data(type=ObstacleType.PARKING_SLOT, length=5.5, width=2.5,
                                pos_x=0, pos_y=0, ori_z=0)])


def _state(t, distance, speed):
    return Data(x=distance, y=0.0, yaw=0.0, v=speed, a=0.0, sim_t=t, d_goal=distance)


def test_stop_before_search_waits_for_actual_brake_and_park_feedback():
    maneuver = StationaryParkingManeuver()
    goal = Data(x=0, y=0)
    searches = []
    def rejected(*args):
        searches.append(args)
        maneuver.plan_reason = "obstacle clearance rejects the arc"
        return False

    maneuver._choose_plan = rejected
    assert maneuver.step(_message(GearMode.DRIVE), _state(0, 25.0, 3.05), 0.1, goal)[0] is None
    assert maneuver.step(_message(GearMode.DRIVE), _state(0.5, 21.35, 3.05), 0.1, goal)[0] is None
    command, _ = maneuver.step(_message(GearMode.DRIVE, 0.017), _state(1, 17.35, 3.05), 0.1, goal)
    assert command.gear == GearMode.DRIVE and command.throttle == 0 and command.brake == 0.10
    maneuver.step(_message(GearMode.DRIVE, 0.017), _state(2, 16.8, 2.0), 0.1, goal)
    maneuver.step(_message(GearMode.DRIVE, brake=0.05), _state(3, 15.9, 1.0), 0.1, goal)
    command, _ = maneuver.step(_message(GearMode.DRIVE, brake=0.07), _state(4, 15.5, 0.0), 0.1, goal)
    assert command.gear == GearMode.PARKING and not searches
    maneuver.step(_message(GearMode.PARKING), _state(5, 15.5, 0.0), 0.1, goal)
    maneuver.step(_message(GearMode.DRIVE), _state(6, 15.5, 0.0), 0.1, goal)
    for t in (7, 8):
        maneuver.step(_message(GearMode.PARKING), _state(t, 15.5, 0.0), 0.1, goal)
    assert not searches
    command, done = maneuver.step(_message(GearMode.PARKING), _state(9, 15.5, 0.0), 0.1, goal)
    assert not done and command.gear == GearMode.PARKING and len(searches) == 1
    assert "obstacle clearance" in maneuver.failure
    maneuver.step(_message(GearMode.PARKING), _state(10, 15.5, 0.0), 0.1, goal)
    assert len(searches) == 1
    assert maneuver.acceptance["stationary_search"]["first_brake_feedback"]["t_s"] == 3


def test_rolling_starts_never_search_when_brake_feedback_is_missing():
    maneuver = StationaryParkingManeuver()
    goal = Data(x=0, y=0)
    maneuver.step(_message(GearMode.DRIVE), _state(1, 17.0, 3.0), 0.1, goal)
    for t in (2, 3, 4):
        command, done = maneuver.step(_message(GearMode.PARKING), _state(t, 15.5, 0.0), 0.1, goal)
    assert not done and command.gear == GearMode.PARKING
    assert "未确认行进中的制动反馈" in maneuver.failure
    assert maneuver.acceptance["stationary_search"]["search_attempts"] == 0


def test_stationary_candidate_is_opt_in_and_limited_to_irregular_scene():
    path = RoutePath([(15, 0), (0, 0)])
    goal = Data(x=0, y=0)
    scene = Data(sub_scenes=[Data(name="异形车道泊车")])
    for key in ("chunzhichedaoboche", "pingxingchedaoboche", "yixingchedaoboche", "xiepoboche"):
        assert type(build_task(key, path, goal, SceneParams(), static=scene)) is ParkTask
    task = build_task("park-stationary-audit", path, goal, SceneParams(), static=scene)
    assert isinstance(task, StationaryAuditParkTask) and task.irregular_scene
    other = build_task("park-stationary-audit", path, goal, SceneParams(), static=None)
    assert other.step(_message(GearMode.DRIVE), _state(0, 20, 0), 0.1).failure
