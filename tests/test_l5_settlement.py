import math
from types import SimpleNamespace as Data

from metacar import GearMode
from aic.controller import VehicleState
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _SkipTransition
from aic.l5_settlement import L5Settlement
from aic.tasks import TaskOutput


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


def test_l1_unsigned_turn_checks_the_stopped_handoff_on_the_connected_approach(monkeypatch):
    from aic import l5_settlement as settlement
    from aic.geometry import RoutePath
    from aic.l4_forward_envelope import ForwardEnvelope
    from aic.overtake_task import _project
    from aic.params import SceneParams

    path = RoutePath([(40., 0.), (20., 0.), (0., 0.)])
    straight = Data(name="车辆直行", start_point=Data(x=40., y=0.), end_point=Data(x=21., y=0.))
    turn = Data(name="连续转弯", start_point=Data(x=20., y=0.), end_point=Data(x=0., y=0.))
    task = Data(elements=[straight, turn], sections=[Data(path=path)], static=object(),
                sp=SceneParams(), later_road_profiles={0: Data(evidence={"planned_time_s": 2.})})
    monkeypatch.setattr(settlement.L5Settlement, "prepare", lambda *_: None)

    def without_unsigned_junction(*args, **kwargs):
        raise ValueError("Requires the unsigned crossing audit")

    def check_route(static, body, route, state, params):
        pose = VehicleState(20.471, 0., math.pi, 180., 0., 0., 0., 0., 20.471, 0.)
        station, _, _ = _project(route, pose.x, pose.y)
        predicted = ForwardEnvelope.route_pose(route, pose, station + .02)
        assert station > 0. and predicted.x < pose.x
        assert math.isclose(abs(predicted.yaw), pose.yaw)
        return Data(evidence={"planned_time_s": 5.})

    monkeypatch.setattr(settlement, "build_road_profile", without_unsigned_junction)
    monkeypatch.setattr(settlement, "unsigned_profile", check_route)
    drive = settlement.LowerLevelSettlement("lianxu")
    drive.prepare(task)
    assert drive.profile_drivers[turn.name] is settlement.UnsignedJunctionDrive


def test_l1_parking_alignment_preserves_the_full_approach_clearance(tmp_path):
    from aic.continuous_park23 import ContinuousSweptParking
    from aic.geometry import RoutePath
    from aic.park23_space import Space, approach, axle_pose
    from aic.parking_plan import VehicleFootprint

    geometry = {"roads": [{"lanes": [{"borders": [
        {"kind": "SIDE_LINE", "xy": [(-5., y), (90., y)]} for y in (-2.25, 2.25)
    ]}]}]}
    pose = (0., 0., math.radians(10.))
    stage = (80., 0., 0.)
    goal = Data(x=81., y=0.)
    path = RoutePath([(0., 0.), (90., 0.)])
    park = ContinuousSweptParking(geometry, goal, tmp_path, approach_route=path)
    park.space = Space(geometry, goal, pose, VehicleFootprint(4.814, 2.18), [])
    rear = axle_pose(pose)
    assert park.space.certificate(approach(rear, stage)) is None
    aligned = park._mapped_approach(rear, stage)
    assert aligned is not None and park.space.certificate(aligned) is not None
    park.space.objects = [(35., 0., 0., 4.5, 2.)]
    assert park._mapped_approach(rear, stage) is None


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
