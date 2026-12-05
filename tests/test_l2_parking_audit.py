from dataclasses import replace
from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType
import pytest

import run_scene
from aic.continuous import L2_PARK_FRESH_KEY, ContinuousTask
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.l2_parking_audit import L2FreshParkingManeuver
from aic.params import SceneParams
from aic.scene import SceneSession


def _point(x, y=0):
    return Data(x=x, y=y)


def _object(identity, kind, x, y=0, length=4.0, width=1.8):
    return Data(id=identity, type=kind, pos_x=x, pos_y=y, length=length, width=width, ori_z=0.0, vel_x=0.0, vel_y=0.0)


def _car(gear=GearMode.PARKING, brake=1.0):
    return Data(gear=gear, brake=brake, throttle=0.0, length=4.814, width=2.18)


def test_fresh_l2_candidate_rejects_wrong_scene_before_process_cleanup_and_wrong_element(monkeypatch):
    monkeypatch.setattr(run_scene.sys, "argv", ["run_scene.py", "--scene", "lianxu3", "--task", L2_PARK_FRESH_KEY])

    def forbid_process_action(*args, **kwargs):
        raise AssertionError("process action should never run under an invalid scene binding")

    monkeypatch.setattr(run_scene.subprocess, "run", forbid_process_action)
    with pytest.raises(SystemExit) as error:
        run_scene.main()
    assert error.value.code == 2
    with pytest.raises(ValueError, match="lianxu2"):
        SceneSession("lianxu3", L2_PARK_FRESH_KEY).run()

    route = [(_x, 0) for _x in range(21)]
    element = Data(name="平行车道泊车", start_point=_point(0), end_point=_point(20))
    static = Data(route=[_point(*xy) for xy in route], roads=[], sub_scenes=[element])
    task = ContinuousTask(RoutePath(route), element.end_point, SceneParams(), static=static,
                          parking_profile=L2_PARK_FRESH_KEY)
    state = VehicleState(0, 0, 0, 0, 0, 0, 0, 0, 20, 0)
    status = Data(sub_scene_name="垂直车道泊车", end_point=element.end_point)
    result = task.step(Data(scene_status=status), state, 0.033)
    assert result.vc.gear is GearMode.PARKING and result.failure and task.parking_tasks == {}


def test_l2_obstacle_stop_observes_actual_departure_without_resuming(monkeypatch):
    clock = Data(now=0.0)
    monkeypatch.setattr("aic.l2_parking_audit.time", Data(monotonic=lambda: clock.now))
    goal = _point(70)
    maneuver = L2FreshParkingManeuver(goal)
    blocker = _object(8, ObstacleType.CAR, 13.0)
    slot = _object(12, ObstacleType.PARKING_SLOT, 70.0, length=5.5, width=2.5)
    msg = Data(main_vehicle=_car(GearMode.DRIVE, 0.0), obstacles=[blocker, slot])
    start = VehicleState(0, 0, 0, 0, 4.865, 0, 0, 0, 70, 0)
    response, _ = maneuver.step(msg, start, .1, goal)
    assert response.brake == .10 and response.throttle == 0

    msg.main_vehicle.brake = .10
    clock.now = .1
    maneuver.step(msg, replace(start, v=3, sim_t=.1), .1, goal)
    assert maneuver.stationary["first_brake_feedback_geometry"]["brake_feedback"] == .10
    initial = maneuver.stationary["brake_trigger_geometry"]
    assert initial["obstacle_envelope_active"] and not initial["staging_window_active"]
    assert initial["closest_obstacles_within_0_05m"][0]["id"] == 8

    msg.main_vehicle = _car()
    for step in range(2, 22):
        clock.now = step / 10
        blocker.pos_x = 13 + 12 * clock.now
        response, _ = maneuver.step(msg, replace(start, x=1.5, v=0, sim_t=clock.now), .1, goal)
        assert response.gear is GearMode.PARKING and response.throttle == 0

    observed = maneuver.stationary["planning_frame_geometry"]
    assert observed["trigger_track"]["status"] == "reported_beyond_local_filter"
    assert observed["trigger_track"]["displacement_m"] > 12
    assert observed["near_slot_vehicle_count"] == 0 and maneuver.stationary["search_attempts"] == 0
    assert "空场覆盖" in maneuver.failure


@pytest.mark.parametrize("keep_slot, expected_search", [(False, 0), (True, 1)])
def test_l2_search_uses_only_fresh_slot_and_waits_through_p_window(monkeypatch, keep_slot, expected_search):
    clock = Data(now=0.0)
    monkeypatch.setattr("aic.l2_parking_audit.time", Data(monotonic=lambda: clock.now))
    goal = _point(14)
    slot = _object(20, ObstacleType.PARKING_SLOT, 14.0, length=5.5, width=2.5)
    neighbor = _object(26, ObstacleType.CAR, 14.0, 5.0)
    msg = Data(main_vehicle=_car(), obstacles=[slot, neighbor])
    maneuver = L2FreshParkingManeuver(goal)
    searches = []

    def refuse(*args):
        searches.append(args)
        maneuver.plan_reason = "sweep rejected"
        return False

    monkeypatch.setattr(maneuver, "_choose_plan", refuse)
    state = VehicleState(0, 0, 0, 0, 0, 0, 0, 0, 14, 0)
    maneuver.step(msg, state, .1, goal)
    if not keep_slot:
        msg.obstacles = [neighbor]
    for i in range(1, 20):
        clock.now = i / 10
        maneuver.step(msg, replace(state, sim_t=clock.now), .1, goal)
        if i <= 12:
            assert not searches
    assert len(searches) == expected_search
    assert bool(maneuver.stationary["planning_frame_geometry"]["fresh_slot_corners"]) == keep_slot
