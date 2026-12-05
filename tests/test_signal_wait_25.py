from types import SimpleNamespace as Obj

from metacar import GearMode, ObstacleType

from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.tasks import build_task


def _points(*coordinates):
    return [Obj(x=x, y=y) for x, y in coordinates]


def _setup(phase="RED", blocker=False, connect_exit=True):
    border = Obj(type=Obj(name="DASH_LINE"), path_points=[])
    def lane(lid, points):
        return Obj(id=lid, width=3.75, path_points=points, left_border=border, right_border=border)
    motor = Obj(name="MOTOR_VEHICLE_ALLOWED")
    approach = Obj(id="approach", driving_type=motor, successor_ids=["exit"] if connect_exit else [], predecessor_ids=[],
                   lanes=[lane("east", _points((0, 0), (20, 0)))], stop_line=_points((20, -3), (20, 3)))
    exit_road = Obj(id="exit", driving_type=motor, successor_ids=[], predecessor_ids=[], stop_line=[],
                    lanes=[lane("receiving", _points((27, 0), (50, 0)))])
    route = _points((0, 0), (20, 0), (27, 0), (50, 0))
    task = build_task("signal-wait-25", RoutePath.from_route(route), Obj(x=50.0, y=0.0), SceneParams(),
                      static=Obj(route=route, roads=[approach, exit_road]))
    lights = [Obj(id="east", road_id="approach", straight_state=Obj(name=phase)),
              Obj(id="other", road_id="different-road", straight_state=Obj(name="GREEN"))]
    obstacles = [Obj(id=19, type=ObstacleType.ROAD_OBSTACLE, pos_x=30.0, pos_y=0.0,
                     length=1.0, width=1.0, ori_z=0.0)] if blocker else []
    msg = Obj(main_vehicle=Obj(length=4.8, width=2.18), traffic_light_groups=[Obj(traffic_lights=lights)],
              obstacles=obstacles)
    return task, msg


def _state(s, t, v=0.0):
    return VehicleState(s, 0.0, 0.0, 0.0, v, 0.0, s, 0.0, 50.0 - s, t)


def test_red_stop_is_based_on_bumper_and_never_signals_task_done():
    task, msg = _setup()
    task.step(msg, _state(9.0, 0.0, v=2.0), 0.1)
    assert task.target_s == 16.1
    for n in range(1, 9):
        out = task.step(msg, _state(16.1, n / 10.0), 0.1)
        assert not out.done
    assert out.vc.gear == GearMode.PARKING
    evidence = task.acceptance["signal_wait_25"]
    assert evidence["first_stop_by_phase"]["RED"]["front_to_line_m"] == 1.5
    assert evidence["target_stop_line_s_m"] == 20.0
    assert not task.acceptance["complete"]


def test_green_hold_with_blocker_or_without_verifiable_clearance():
    task, msg = _setup(phase="GREEN", blocker=True)
    task.step(msg, _state(9.0, 0.0), 0.1)
    task.step(msg, _state(16.1, 0.1), 0.1)
    assert task.acceptance["signal_wait_25"]["first_green_blocked"]["object"]["id"] == 19
    msg.obstacles = []
    out = task.step(msg, _state(16.1, 0.2), 0.1)
    assert out.vc.gear == GearMode.PARKING and out.vc.throttle == 0.0 and not out.done
    assert "clearance_unverified" in out.note
    assert not task.acceptance["signal_wait_25"]["exit_clearance_verified"]


def test_unlinked_road_is_not_guessed_to_be_the_receiving_lane():
    task, msg = _setup(phase="GREEN", blocker=True, connect_exit=False)
    out = task.step(msg, _state(16.1, 0.1), 0.1)
    assert out.vc.gear == GearMode.PARKING
    assert task.acceptance["signal_wait_25"]["receiving_lane"] is None
    assert task.acceptance["signal_wait_25"]["first_green_blocked"] is None
