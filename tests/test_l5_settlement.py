from types import SimpleNamespace as Data

from metacar import GearMode
from aic.controller import VehicleState
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _SkipTransition
from aic.l5_settlement import L5Settlement
from aic.tasks import TaskOutput


def test_receive_gap_hold_checks_actual_displacement_before_waiting_or_skipping():
    from dataclasses import replace
    from aic.geometry import RoutePath
    from aic.l4_skip_policy import Refusal
    from aic.l5_settlement import LowerLevelSettlement, _ReceivingLaneObservation
    from aic.route_epoch_recovery import ParkedWindow

    static = object()
    element = Data(name="车辆变道", end_point=Data(x=80., y=0.))
    task = Data(static=static, observed_index=0, elements=[element])
    api = Data(get_scene_static_data=lambda: static)
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE, throttle=0., brake=.13),
               scene_status=Data(used_time=0., sub_scene_name=element.name, end_point=element.end_point))
    origin = VehicleState(1., 0., 0., 0., .065, 0., 1., 0., 79., 10.)
    guard = Data(legal_footprint=lambda st: True, can_stop=lambda *args: True)
    drive = Data(controller=Data(path=RoutePath([(0., 0.), (85., 0.)])), guard=guard)
    def setup():
        candidate = LowerLevelSettlement("lianxu3")
        candidate.index = 0
        watch = _ReceivingLaneObservation(Data(left=True, clear=lambda *args: False))
        watch.park_origin, watch.park_window, watch.park_last = origin, ParkedWindow(), (10., 0., 100.)
        return candidate, watch

    candidate, watch = setup()
    for i in range(1, 94):
        t = i / 30.
        msg.scene_status.used_time = t
        state = replace(origin, v=-.062 if i == 1 else 0., x=1.001, sim_t=10. + t)
        if i >= 2:
            msg.main_vehicle.gear, msg.main_vehicle.brake = GearMode.PARKING, 1.
        out = candidate._wait_parked_gap(api, task, msg, state, 100. + t, True, drive, watch)
        assert out.vc.throttle == 0.
        if candidate.refusal:
            break
    assert candidate.refusal[0] == Refusal.STALLED and candidate.fatal is None
    candidate, watch = setup()
    msg.scene_status.used_time = .034
    candidate._wait_parked_gap(api, task, msg, replace(origin, sim_t=10.034, x=.95),
                               100.034, True, drive, watch)
    assert candidate.fatal and candidate.refusal is None


def test_unsigned_crossing_yields_to_observed_cross_traffic(monkeypatch):
    from metacar import ObstacleType
    from aic.lower_junction_turn import UnsignedJunctionDrive, L4RoadProfileDrive

    drive = UnsignedJunctionDrive.__new__(UnsignedJunctionDrive)
    drive.profile = Data(guard=Data(crossings=[(0., 0., 0., 42., 2.)]))
    car = Data(gear=GearMode.DRIVE)
    crossing = Data(type=ObstacleType.CAR, pos_x=16., pos_y=20., vel_x=0., vel_y=-3., width=2., length=4.5)
    msg = Data(main_vehicle=car, obstacles=[crossing])
    st = VehicleState(-7., 0., 0., 0., 1., 0., 0., 0., 100., 11.)
    monkeypatch.setattr(L4RoadProfileDrive, "step", lambda *args: "release")
    assert drive.step(msg, st, .04).vc.brake > 0
    msg.obstacles = []
    st.sim_t += .04
    assert drive.step(msg, st, .04).vc.brake > 0
    st.sim_t += 1.1
    assert drive.step(msg, st, .04) == "release"


def test_parallel_bay_brakes_for_an_obstacle_in_its_projected_approach():
    from metacar import ObstacleType
    from aic.geometry import RoutePath
    from aic.lower_parallel_road import BayEntranceRoad

    road = BayEntranceRoad.__new__(BayEntranceRoad)
    road.path = RoutePath([(0., 0.), (60., 0.)])
    st = Data(x=15., y=0., yaw=0., v=2.5)
    obj = Data(type=ObstacleType.CAR, pos_x=23., pos_y=0., width=2., length=4.5, ori_z=0.)
    msg = Data(main_vehicle=Data(length=4.814, width=2.18), obstacles=[obj])
    maneuver = Data(braking_decel=1.10, feedback_delay_s=.7)
    assert road.speed_before_parked_vehicles(msg, st, maneuver, 2.5) == 0.
    obj.pos_y = 4.2
    assert 0. < road.speed_before_parked_vehicles(msg, st, maneuver, 2.5) < 1.2
    msg.obstacles = []
    assert road.speed_before_parked_vehicles(msg, st, maneuver, 2.5) == 2.5


def test_l5_dispatch_uses_public_names_and_original_scene_for_relocation():
    candidate = L5Settlement()
    assert candidate.profile_drivers["环岛驶入、驶出"] is L4RoundaboutDrive
    assert "环形转弯" in candidate.profiled_roads
    assert "绿灯禁行" in candidate.junction_names
    assert candidate.road_tasks["上下坡驻车"] is L4Settlement.road_tasks["车辆紧急停止"]
    assert _SkipTransition(8, candidate.scene_key).scene == "lianxu5"
    assert _SkipTransition(8).scene == "lianxu4"


def test_l5_terminal_parking_receives_element_clock_and_preserves_sdk_completion():
    candidate = L5Settlement()
    seen = []
    def park_step(msg, state, dt):
        seen.append((state.sim_t, dt))
        return TaskOutput(Data(gear=GearMode.PARKING), done=True)
    candidate.parker = Data(step=park_step, state="hold", acceptance={"complete": True})
    candidate.park_times = 800., 805.
    goal = Data(x=1., y=0.)
    element = Data(name="垂直车道泊车", end_point=goal)
    task = Data(observed_index=0, elements=[element], static=object())
    api = Data(get_scene_static_data=lambda: task.static)
    status = Data(used_time=5.04, time_limit=200., end_point=goal, sub_scene_name=element.name)
    msg = Data(scene_status=status)
    state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 805.04)
    out = candidate.step(api, task, msg, state, None, now=600., sdk_running=True)
    assert abs(seen[0][0] - 5.04) < 1.e-8
    assert abs(seen[0][1] - .04) < 1.e-8
    assert not out.done


def test_shorter_road_binds_only_a_collinear_upstream_spawn_for_the_first_element():
    from aic.geometry import RoutePath
    from aic.l5_settlement import LowerLevelSettlement
    from aic.l4_settlement import _SkipTransition

    path = RoutePath([(0., 0.), (10., 0.), (30., 0.)])
    element = Data(start_point=Data(x=-5.6, y=0.), end_point=Data(x=30., y=0.))
    task = Data(elements=[element], sections=[Data(path=path)])
    for scene in LowerLevelSettlement.scenes:
        drive = LowerLevelSettlement(scene)
        drive.entry.bind(task)
        assert drive.entry._locate_route(task.sections, element) == (0, path, 0., 30.)
        assert _SkipTransition(0, scene).scene == scene
    element.start_point.y = 1.
    drive = LowerLevelSettlement("lianxu")
    drive.entry.bind(task)
    assert drive.entry._locate_route(task.sections, element) is None
