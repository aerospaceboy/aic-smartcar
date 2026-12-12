from types import SimpleNamespace as Data

from metacar import GearMode
from aic.controller import VehicleState
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _SkipTransition
from aic.l5_settlement import L5Settlement
from aic.tasks import TaskOutput


def test_crossroad_exit_uses_a_visibly_clear_road_strip_when_the_only_car_is_in_the_near_adjacent_lane():
    import math
    import numpy as np
    from aic.l4_junction_release import _ContinuousExitTraffic, _L4StoppedCameraWitness
    from aic.l5_settlement import _L5CrossroadExitTraffic
    from aic.signal25_exit import Track

    camera = Data(id="front", fov=66.009, image_width=640, image_height=480,
                  orientation=Data(ori_x=0., ori_y=0., ori_z=0.),
                  position=Data(x=1.67, y=0., z=1.91),
                  intrinsic_matrix=[369.5041, 0., 320., 0., 369.5041, 240., 0., 0., 1.])
    ego = Data(width=2.18, length=4.814)
    fixture = Data(type=Data(name="STATIC"), pos_x=2990.33, pos_y=-520.22, ori_z=0., length=10.62, width=.42)
    car = Data(id=7, type=Data(name="CAR"), pos_x=2997.86, pos_y=-526.42, ori_z=89.22,
               length=4., width=1.81, height=1.53)
    msg = Data(sensor=Data(ego_rgb_cams=[camera]), main_vehicle=ego, obstacles=[fixture, car])
    state = VehicleState(2994.399, -475.986, -math.pi / 2, 90., .01, 0., 94.727, .019, 74.013, 691.455)
    optics = _L4StoppedCameraWitness()
    optics.established = optics.arm_clear = True
    optics.road_view = state.sim_t
    im = np.full((480, 640, 3), 176, dtype=np.uint8)
    im[330:352, 308:332] = 138
    im[246:254, 287:298] = 45
    args = msg, state, (2994.38, -520.), -math.pi / 2, -40., 3.75, 3.6, fixture, optics
    anchor = Track(car, car.pos_x, car.pos_y, state.sim_t, 0., 0., 1.)
    for probe, expected in ((_ContinuousExitTraffic(), "coverage_unverified"), (_L5CrossroadExitTraffic(), "clear")):
        probe.frames = [Data(id="front", frame=im)]
        probe.tracks = [anchor]
        result = probe.evaluate(*args)
        assert result["status"] == expected
    assert result["optical_depth_witness"]["road_strip_depth_m"] > result["storage"]
    im[251:256, 316:326] = 35
    assert probe.evaluate(*args)["status"] == "coverage_unverified"
    im[251:256, 316:326] = 176
    car.pos_x = 2994.4
    probe.tracks = [Track(car, car.pos_x, car.pos_y, state.sim_t, 0., 0., 1.)]
    assert probe.evaluate(*args)["status"] == "occupied"


def test_l5_crossroad_rechecks_obstacles_between_fresh_camera_frames(monkeypatch):
    import math
    from dataclasses import replace
    import numpy as np
    from aic.l4_junction_release import _L4StoppedCameraWitness
    from aic.l5_settlement import _L5CrossroadExitTraffic
    from aic.signal25_exit import Track

    traffic = _L5CrossroadExitTraffic()
    optics = _L4StoppedCameraWitness()
    optics.established = optics.arm_clear = True
    optics.road_view = 750.
    mast = Data(type=Data(name="STATIC"), pos_x=2990.33, pos_y=-520.22, ori_z=0., length=10.62, width=.42)
    anchor = Data(id=7, type=Data(name="CAR"), pos_x=2997.86, pos_y=-526.42, ori_z=89.22,
                  length=4., width=1.81, height=1.53)
    camera = Data(id="0", image_width=640, image_height=480)
    msg = Data(main_vehicle=Data(width=2.18, length=4.814), obstacles=[mast, anchor],
               sensor=Data(ego_rgb_cams=[camera]))
    st = VehicleState(2994.399, -475.986, -math.pi / 2., 90., .01, 0., 94.727, .019, 74.013, 750.)
    monkeypatch.setattr(traffic, "_visible_vehicle", lambda *args: {"camera_id": "0"})
    monkeypatch.setattr(traffic, "_visible_road_strip", lambda *args: {"road_strip_depth_m": 17.56})

    def check(seconds, *, camera=False, blocked=False, empty=False):
        state = replace(st, sim_t=st.sim_t + seconds)
        actor = Data(**vars(anchor))
        if blocked:
            actor.pos_x = 2994.40
        traffic.tracks = [Track(actor, actor.pos_x, actor.pos_y, state.sim_t, 0., 0., 2.)]
        traffic.frames = [Data(id="0", frame=np.zeros((480, 640, 3), dtype=np.uint8))] if camera else []
        if empty:
            traffic.frames = [Data(id="0", frame=np.empty((0,), dtype=np.uint8))]
        return traffic.evaluate(msg, state, (2994.38, -520.), -math.pi / 2., -40., 3.75, 3.6, mast, optics)

    assert check(0., camera=True)["status"] == "clear"
    assert check(.14)["optical_depth_witness"]["camera_sim_t"] == 750.
    assert check(.20, empty=True)["status"] == "clear"
    assert check(.32)["status"] == "clear"
    assert check(.36)["status"] == "coverage_unverified"
    assert check(.40, camera=True)["status"] == "clear"
    assert check(.42, blocked=True)["status"] == "occupied"
    assert check(.46)["status"] == "coverage_unverified"


def test_l5_ring_tracks_the_certified_rear_axle_through_a_tight_bend(monkeypatch):
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.l4_road_profile import L4RoadProfileDrive
    from aic.params import SceneParams
    from aic.path_tools import PathTools

    path = AxleCenterPath([(0., 0.), (4., 0.), (7., -1.), (9., -4.)])
    sp = SceneParams()
    tools = PathTools(path, sp.smooth_window)
    monkeypatch.setattr(tools, "max_curvature_ahead", lambda _s, _d: .074)
    axle_calls = []

    def axle_steer(st, **kwargs):
        axle_calls.append(st.s)
        return .25

    monkeypatch.setattr(path, "rear_axle_steering", axle_steer)
    profile = Data(path=path, geometry=tools, guard=Data(connections=[]), evidence={})
    ordinary = L4RoadProfileDrive(profile, Data(x=9., y=-4.), sp)
    assert ordinary.gentle_tracker is None
    profile.evidence["curved_ring_braking"] = True
    drive = L4RoadProfileDrive(profile, Data(x=9., y=-4.), sp)
    state = VehicleState(4., 0., 0., 0., 4.5, 0., 4., 0., 6.4, 1.)
    assert drive._steering(state, .04) == .10
    assert axle_calls == [4.]


def test_l5_ring_compensates_measured_understeer_with_a_bounded_steering_rate(monkeypatch):
    import math
    from aic.l5_settlement import _L5RingDrive
    from aic.lower_junction_turn import UnsignedJunctionDrive

    monkeypatch.setattr(UnsignedJunctionDrive, "_steering", lambda self, state, dt: -.24)
    drive = _L5RingDrive.__new__(_L5RingDrive)
    drive.last_steering = -.22
    state = VehicleState(*([0.] * 10))

    assert math.isclose(drive._steering(state, .04), -.264)
    assert math.isclose(drive._steering(state, .02), -.25)


def test_l5_ring_rechecks_park_and_drive_feedback_after_an_unsigned_yield(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic import l5_settlement
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.l4_road_profile import L4RoadProfileDrive
    from aic.params import SceneParams

    profile = Data(path=AxleCenterPath([(1470., -4.5), (1520., -5.8)]),
                   guard=Data(crossings=[(1479., -5.60, -.005, 38.74, 1.795)], connections=[]),
                   evidence={})
    drive = l5_settlement._L5RingDrive(profile, Data(x=1520., y=-5.8), SceneParams())
    drive.clear_since = 427.3
    drive.launch_complete = True
    drive.launch_pedal = .024
    state = VehicleState(1473.594, -4.52, -.405, 23.23, -.010, -.060, 1879.51, .01, 266.41, 428.551)
    car = Data(gear=GearMode.PARKING, throttle=0., brake=1.)
    msg = Data(main_vehicle=car, obstacles=[], scene_status=Data(used_time=101.348))

    def normal_launch(driver, current, st, dt):
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.002 if not driver.launch_complete else .12),
                          note="resume")

    monkeypatch.setattr(L4RoadProfileDrive, "step", normal_launch)
    commands = []
    for i in range(15):
        frame = replace(state, sim_t=state.sim_t + i * .04)
        msg.scene_status.used_time = 101.348 + i * .04
        if i >= 8:
            car.gear, car.brake = GearMode.DRIVE, .06
            frame = replace(frame, a=1.50 if i % 2 else -1.11)
        monkeypatch.setattr(l5_settlement, "monotonic", lambda: frame.sim_t)
        commands.append(drive.step(msg, frame, .04))

    assert commands[0].vc.gear == GearMode.PARKING and commands[0].vc.throttle == 0.
    assert commands[7].vc.gear == GearMode.DRIVE and commands[7].vc.brake >= .06
    assert all(command.vc.throttle == 0. for command in commands[:13])
    assert commands[-1].note == "resume" and commands[-1].vc.throttle == .002
    assert drive.launch_pedal == 0.

    # A measurable position drift must keep the brake applied.
    drive.yield_drive_requested = True
    drive.yield_drive = l5_settlement.ParkedWindow()
    for i in range(7):
        frame = replace(state, sim_t=state.sim_t + 1. + i * .04, x=state.x + .003 * i)
        msg.scene_status.used_time = 102.348 + i * .04
        monkeypatch.setattr(l5_settlement, "monotonic", lambda: frame.sim_t)
        out = drive.step(msg, frame, .04)
        assert out.vc.throttle == 0. and out.vc.brake == .06



def test_l5_ring_can_wait_on_the_service_brake_with_a_verified_stop_reserve(monkeypatch):
    from dataclasses import replace

    from metacar import VehicleControl
    from aic.l5_settlement import _L5RingDrive
    from aic.parking_plan import VehicleFootprint

    drive = _L5RingDrive.__new__(_L5RingDrive)
    drive.profile = Data(guard=Data(crossings=[(1479., -5.60, -.005, 38.74, 1.795)],
                                   body=VehicleFootprint(4.814, 2.18)))
    drive.clear_since = 92.2
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.10)
    msg = Data(main_vehicle=car, obstacles=[])
    state = VehicleState(1473.103, -4.303, -.405, 23.23, 2.361, -4.114, 0., 0., 0., 92.621)
    monkeypatch.setattr(_L5RingDrive, "_drive_after_yield",
                        lambda *_: TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.01)))

    rolling_yield = drive.step(msg, state, .04)
    assert rolling_yield.vc.throttle == 0. and rolling_yield.vc.brake == .06
    assert rolling_yield.vc.gear == GearMode.DRIVE
    assert drive.step(msg, replace(state, v=3.75), .04).vc.brake == .10
    assert drive.step(msg, replace(state, a=-.5), .04).vc.brake == .10
    assert drive.step(msg, replace(state, sim_t=93.19), .04).vc.throttle == 0.
    assert drive.step(msg, replace(state, sim_t=93.21), .04).vc.throttle == .01

    msg.obstacles = [Data(type=None, pos_x=1490., pos_y=-5.6, vel_x=0., vel_y=0., width=1.8, length=4.)]
    assert drive.step(msg, replace(state, sim_t=93.22), .04).vc.brake == .10
    assert drive.clear_since is None


def test_unsigned_ring_entry_checks_the_body_on_the_overlapping_mapped_lane():
    from dataclasses import replace
    from metacar import DrivingType, LineType
    from aic.geometry import RoutePath
    from aic.lower_junction_turn import UnsignedJunctionEnvelope
    from aic.parking_plan import VehicleFootprint

    def lane(identifier, begin, end):
        def border(y):
            return Data(type=LineType.SIDE_LINE, path_points=[Data(x=begin, y=y), Data(x=end, y=y)])

        return Data(id=identifier, width=3.59, path_points=[Data(x=begin, y=0.), Data(x=end, y=0.)],
                    left_border=border(1.795), right_border=border(-1.795))

    def road(identifier, lanes, predecessors=(), successors=()):
        return Data(id=identifier, lanes=lanes, driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
                    traffic_sign_type=Data(name="NO_SIGN"), stop_line=[],
                    predecessor_ids=predecessors, successor_ids=successors)

    source = road("1", [lane("10", 0., 28.206)], successors=("2", "3", "4"))
    target = road("2", [lane("20", 68., 100.)], predecessors=("1", "5", "6"))
    static = Data(roads=[source, target, *[road(str(i), []) for i in range(3, 7)]])
    route = RoutePath([(0., 0.), (100., 0.)])
    body = VehicleFootprint(4.814, 2.18)
    state = VehicleState(*([0.] * 10))
    original = UnsignedJunctionEnvelope(static, body, route, state)
    corrected = UnsignedJunctionEnvelope(static, body, route, state, mapped_entry_overlap=True)
    assert corrected.crossings == original.crossings
    x, y, yaw, _, _ = original.crossings[0]
    pose = replace(state, x=x, y=y + .16, yaw=yaw - .05)
    assert original.lane_at(pose) is None
    assert corrected.lane_at(pose) == ("1", "10")
    assert corrected.legal_footprint(pose)
    assert not corrected.legal_footprint(replace(pose, y=y + 1.5))


def test_l5_ring_budgets_curved_braking_only_after_an_axle_footprint_audit(monkeypatch):
    import numpy as np

    from aic import lower_junction_turn
    from aic.geometry import RoutePath
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.params import SceneParams

    route = RoutePath([(0., 0.), (9., 0.), (18., .5), (27., 2.)])
    state = VehicleState(*([0.] * 10))
    checked = []
    profile = Data(path=route, station=np.asarray(route.cum), evidence={},
                   guard=Data(audit_route=lambda path, _: checked.append(path) or 9.))
    monkeypatch.setattr(lower_junction_turn, "_repair_references", lambda path, *_: path)

    def make_envelope(params, baseline, pose, **settings):
        assert profile.path is checked[-1]
        assert isinstance(profile.path, AxleCenterPath)
        assert params.a_lat_max == 2.3
        ceilings = settings["curvature_speed_ceiling"](np.array([0., .02, .03, .07]))
        assert list(ceilings) == [14.5, 12., 9.5, 7.4]
        return ceilings

    profile._speed_envelope = make_envelope
    lower_junction_turn._use_curved_ring_braking(profile, state, SceneParams())
    assert profile.path is route
    profile.guard.audit_route = lambda path, _: checked.append(path)
    lower_junction_turn._use_curved_ring_braking(profile, state, SceneParams())
    assert profile.evidence["curved_ring_braking"]
    assert list(profile.speed) == [14.5, 12., 9.5, 7.4]



def test_l5_ring_raises_crossing_speed_only_after_the_checked_straight_entry(monkeypatch):
    import numpy as np

    from aic import lower_junction_turn as turn
    from aic.geometry import RoutePath
    from aic.parking_plan import VehicleFootprint

    route = RoutePath([(0., 0.), (100., 0.)])
    state = VehicleState(*([0.] * 10))
    body = VehicleFootprint(4.814, 2.18)
    stations = np.arange(101.)
    guard = Data(crossings=[(25., 0., 0., 38.744, 1.795)], audit_route=lambda *_: None)

    def make_profile(*_args, **_kwargs):
        speed = np.full_like(stations, 8.)
        speed[45] = 3.9
        return Data(path=route, station=stations, cumulative=stations, speed=speed, evidence={},
                    travel_time=turn_profile.travel_time)

    def audit_ring(profile, *_):
        profile.evidence["curved_ring_braking"] = True

    turn_profile = turn.L4TurnProfile
    monkeypatch.setattr(turn, "UnsignedJunctionEnvelope", lambda *_args, **_kwargs: guard)
    monkeypatch.setattr(turn, "_repair_references", lambda path, *_: path)
    monkeypatch.setattr(turn, "L4TurnProfile", make_profile)
    regular = turn.unsigned_profile(None, body, route, state, None)
    monkeypatch.setattr(turn, "_use_curved_ring_braking", lambda *_: None)
    unaudited = turn.unsigned_profile(None, body, route, state, None, curved_ring_braking=True)
    assert np.array_equal(unaudited.speed, regular.speed)
    monkeypatch.setattr(turn, "_use_curved_ring_braking", audit_ring)
    ring = turn.unsigned_profile(None, body, route, state, None, curved_ring_braking=True)
    assert np.array_equal(ring.speed[:33], regular.speed[:33])
    assert 3.3 < ring.speed[33] < 4.8
    assert ring.speed[44] == 4.8
    assert ring.speed[45] == 3.9
    assert np.array_equal(ring.speed[69:], regular.speed[69:])
    assert regular.evidence["planned_time_s"] - ring.evidence["planned_time_s"] > 2.7


def test_l5_service_road_resamples_a_short_gap_only_with_reciprocal_public_links():
    from dataclasses import replace
    import numpy as np
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.l4_road_profile import LinkedRoadEnvelope
    from aic.l5_settlement import _refine_service_road_links
    from aic.parking_plan import VehicleFootprint

    def road(key, start, end, preceding, following):
        def points(y):
            return [Data(x=start, y=y), Data(x=end, y=y)]

        edge = Data(name="SIDE_LINE")
        lane = Data(id=key, width=4., path_points=points(0.),
                    left_border=Data(type=edge, path_points=points(2.)),
                    right_border=Data(type=edge, path_points=points(-2.)))
        return Data(id=key, driving_type=Data(name="MOTOR_VEHICLE_ALLOWED"), lanes=[lane],
                    predecessor_ids=preceding, successor_ids=following, stop_line=[])

    axle_path = AxleCenterPath([(0., 0.), (4.12, 0.), (10., 0.)])
    body = VehicleFootprint(4.8, 2.18)
    state = VehicleState(4.12, 0., 0., 0., 0., 0., 4.12, 0., 5.88, 0.)
    first = road("entry", 0., 2., [], ["exit"])
    second = road("exit", 6.15, 10., ["entry"], [])
    static = Data(roads=[first, second])

    for is_reciprocal in (True, False):
        second.predecessor_ids = ["entry"] if is_reciprocal else []
        guard = LinkedRoadEnvelope(static, body, axle_path, state, alignment_overlap=True)
        assert not guard.legal_footprint(state)
        profile = Data(path=axle_path, guard=guard, cumulative=np.array(axle_path.cum),
                       speed=np.array([2., 0., 2.]), evidence={})
        _refine_service_road_links(static, profile, state)
        assert guard.legal_footprint(state) is is_reciprocal
        assert not guard.legal_footprint(replace(state, y=1.))


def test_ramp_tracks_the_rear_axle_through_verified_public_road_links(monkeypatch):
    from aic import l5_settlement
    from aic.geometry import RoutePath
    from aic.l4_axle_geometry import AxleCenterPath

    points = [(0., 0.), (10., 0.), (19., 1.), (28., 6.), (40., 10.)]
    route = RoutePath(points)
    link = RoutePath(points[1:4])
    source, target = ("approach", "through"), ("ramp", "in")
    profile = Data(path=AxleCenterPath(points), evidence={"planned_time_s": 20.}, guard=Data(
        connections=[(link, 1.8, (), source, target)]))

    def build(static, body, reference, state, params, **kwargs):
        assert reference.pts == route.pts
        assert kwargs == {"body_reference": AxleCenterPath, "alignment_overlap": True,
                          "limit_short_links": True}
        return profile

    monkeypatch.setattr(l5_settlement, "build_road_profile", build)
    monkeypatch.setattr(l5_settlement, "centered_receiving_lane", lambda static, body, route, state: route)
    task = Data(static=object(), sp=object(), sections=(), elements=[Data(name="匝道行驶")])
    settlement = L5Settlement()
    monkeypatch.setattr(settlement.entry, "bind", lambda _: None)
    monkeypatch.setattr(settlement.entry, "_locate_route", lambda *_: (0, route, 0., route.length))
    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", lambda *args, **kwargs: {})
    settlement.prepare(task)
    assert task.later_road_profiles[0] is profile
    entry = profile.evidence["rear_axle_links"][0]
    assert (entry["source"], entry["target"]) == (source, target)
    assert entry["steering_start_m"] == 6.
    assert profile.path.project(*points[3])[0] < entry["steering_end_m"] < route.length


def test_l5_ramp_centering_preserves_the_stopped_approach_clearance():
    from dataclasses import replace
    from metacar import DrivingType, LineType
    from aic.geometry import RoutePath
    from aic.l5_settlement import _l5_ramp_profile
    from aic.overtake_task import _project
    from aic.params import SceneParams

    def points(y):
        return [Data(x=x, y=y) for x in (0., 30., 60.)]

    lane = Data(id="receiving", width=3.5, path_points=points(0.), left_lane_id=None, right_lane_id=None,
                left_border=Data(type=LineType.SIDE_LINE, path_points=points(1.75)),
                right_border=Data(type=LineType.SIDE_LINE, path_points=points(-1.75)))
    road = Data(id="ramp", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED, lanes=[lane],
                predecessor_ids=[], successor_ids=[])
    task = Data(static=Data(roads=[road]), sp=SceneParams())
    route = RoutePath([(float(x), .25) for x in range(50)])
    profile = _l5_ramp_profile(task, route)
    assert profile.evidence["ramp_entry_center_shift_m"] == .25
    parked = VehicleState(2.142, -.25, 0., 0., 0., 0., 0., 0., 46.858, 1.45)
    s, e, _ = _project(profile.path, parked.x, parked.y)
    parked = replace(parked, s=s, e=e)
    assert abs(parked.e) < .3
    assert profile.guard.can_stop(Data(obstacles=()), parked, profile.path, .35, steering=0.)


def test_ramp_requires_fresh_rest_feedback_after_a_single_gear_engagement_spike(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L5TimedDrive

    def base_step(self, msg, state, now):
        car = msg.main_vehicle
        self._remember_motion(state, msg.scene_status.used_time, now)
        brake = VehicleControl(gear=GearMode.DRIVE, brake=.06)
        if car.gear == GearMode.PARKING:
            return TaskOutput(brake, note="Await Drive feedback"), None
        if abs(state.v) >= .06:
            return TaskOutput(brake, failure="Initial Drive feedback is not stationary"), None
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.007), note="Normal launch"), None

    monkeypatch.setattr(_L5TimedDrive, "step", base_step)
    path = RoutePath([(0., 0.), (40., 0.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *_: True)
    driver = L5Settlement.element_drivers["匝道行驶"]

    def verified_hold():
        drive = driver(Data(path=path), guard, 9.95, 9.95, 1.25)
        car = Data(gear=GearMode.PARKING, throttle=0., brake=1.)
        msg = Data(main_vehicle=car, scene_status=Data(used_time=1.30))
        stop = VehicleState(1., 0., 0., 0., -.003, 0., 1., 0., 39., 10.)
        drive.step(msg, stop, 10.)
        car.gear, car.brake = GearMode.DRIVE, .06
        msg.scene_status.used_time = 1.499
        spike = replace(stop, x=1.001, v=-.071, sim_t=10.199)
        out, refusal = drive.step(msg, spike, 10.21)
        assert refusal is None and not out.failure and out.vc.brake >= .06 and out.vc.throttle == 0.
        return drive, msg, stop

    drive, msg, stop = verified_hold()
    for sample in range(1, 8):
        raw = 1.499 + .033 * sample
        msg.scene_status.used_time = raw
        out, refusal = drive.step(msg, replace(stop, sim_t=raw + 8.7), raw + 8.711)
        assert refusal is None and not out.failure
        if sample < 7:
            assert out.vc.throttle == 0.
    assert out.note == "Normal launch"

    drive, msg, stop = verified_hold()
    msg.scene_status.used_time = 1.532
    out, _ = drive.step(msg, replace(stop, x=1.04, sim_t=10.232), 10.243)
    assert out.failure and out.vc.throttle == 0.


def test_l5_slope_keeps_moving_drive_feedback_when_the_previous_leader_has_expired(monkeypatch):
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _L4EmergencyStopDrive
    from aic.l5_settlement import _L5SlopeStopDrive
    from aic.params import SceneParams

    def begin_stop(self, msg, state, dt):
        self.fallback = Data(hold=None, ctrl=Data(lon=None), step=lambda *_: recovered)
        return original

    original = TaskOutput(VehicleControl(gear=GearMode.DRIVE), v_target=4.8)
    recovered = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.06), v_target=4.8)
    monkeypatch.setattr(_L4EmergencyStopDrive, "step", begin_stop)
    path = RoutePath([(0., 0.), (50., 0.)])
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE))
    state = VehicleState(36.05, .15, 0., 0., 2.509, -.684, 36.05, .15, 13.944, 66.176)

    for record in (None, (48., 0., 2., 0., 66.)):
        drive = _L5SlopeStopDrive(path, Data(x=50., y=0.), SceneParams())
        drive._seen_leader = True
        drive.tracker._last = record
        drive.ctrl.lon._launched = True
        out = drive.step(msg, state, 1. / 30.)
        if record is None:
            assert out is recovered and drive.fallback.ctrl.lon._launched
            assert drive.fallback.ctrl.lon is not drive.ctrl.lon
        else:
            assert out is original and drive.fallback.ctrl.lon is None


def test_l5_slope_adds_bounded_torque_only_while_the_measured_grade_needs_it():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L5SlopeStopDrive
    from aic.params import SceneParams

    path = RoutePath([(0., 0.), (50., 0.)])
    drive = _L5SlopeStopDrive(path, Data(x=50., y=0.), SceneParams())
    drive.ctrl.lon.mode = "gear2"
    drive.fallback = Data(hold=None, ctrl=drive.ctrl)
    car = Data(gear=GearMode.DRIVE, throttle=.107, brake=0.)
    msg = Data(main_vehicle=car, pose_gnss=Data(pos_z=2.621))
    first = VehicleState(35.8, 0., 0., 0., 2.58, -.51, 35.8, 0., 14.2, 60.)
    throttle = VehicleControl(gear=GearMode.DRIVE, throttle=.107)
    out = TaskOutput(throttle, v_target=4.8)
    drive._maintain_uphill_drive(msg, first, .033, out)
    assert out.vc.throttle == .107

    msg.pose_gnss.pos_z = 2.672
    rising = replace(first, x=36.08, s=36.08, v=2.51, sim_t=60.12)
    drive._maintain_uphill_drive(msg, rising, .033, out)
    assert .107 < out.vc.throttle < .115
    car.throttle, out.vc.throttle = .143, .107
    drive._maintain_uphill_drive(msg, replace(rising, x=36.15, s=36.15, sim_t=60.15), .033, out)
    assert out.vc.throttle == .145

    stop = TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), v_target=0.)
    drive._maintain_uphill_drive(msg, replace(rising, sim_t=60.18), .033, stop)
    assert stop.vc.throttle == 0. and stop.vc.brake == .06
    resumed = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.107), v_target=4.8)
    drive._maintain_uphill_drive(msg, replace(rising, x=36.37, s=36.37, sim_t=60.25), .033, resumed)
    assert resumed.vc.throttle == .107


def test_l5_slope_torque_compensation_can_start_before_terminal_stop_control():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L5SlopeStopDrive
    from aic.params import SceneParams

    path = RoutePath([(2112., -5.962), (2387.22, -5.962)])
    drive = _L5SlopeStopDrive(path, Data(x=2387.22, y=-5.962), SceneParams())
    drive.ctrl.lon.mode = "gear2"
    car = Data(gear=GearMode.DRIVE, throttle=.103, brake=0.)
    msg = Data(main_vehicle=car, pose_gnss=Data(pos_z=.77))
    origin = VehicleState(2361.82, -5.962, 0., 0., 4.32, -.45, 249.82, .148, 25.4, 65.274)
    base = VehicleControl(gear=GearMode.DRIVE, throttle=.103)
    out = TaskOutput(base, v_target=4.8)
    drive._maintain_uphill_drive(msg, origin, .033, out)
    assert out.vc.throttle == .103

    msg.pose_gnss.pos_z = .829
    climbing = replace(origin, x=2362.20, s=250.20, v=4.275, d_goal=25.02, sim_t=65.364)
    drive._maintain_uphill_drive(msg, climbing, .033, out)
    assert drive.fallback is None and .103 < out.vc.throttle < .115

    out.gap = 20.
    out.vc.throttle = .103
    drive._maintain_uphill_drive(msg, replace(climbing, sim_t=65.397), .033, out)
    assert out.vc.throttle == .103


def test_l5_slope_keeps_confirmed_pedal_through_the_terminal_speed_taper():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L5SlopeStopDrive
    from aic.params import SceneParams

    path = RoutePath([(2112., -5.958), (2387.22, -5.958)])
    drive = _L5SlopeStopDrive(path, Data(x=2387.22, y=-5.958), SceneParams())
    drive.ctrl.lon.mode = "gear2"
    drive.fallback = Data(hold=None, ctrl=drive.ctrl)
    car = Data(gear=GearMode.DRIVE, throttle=.145, brake=0.)
    msg = Data(main_vehicle=car, pose_gnss=Data(pos_z=4.852))
    origin = VehicleState(2385.29, -5.958, 0., 0., 1.375, -.21, 273.29, .152, 1.93, 74.148)
    drive.grade_origin = 273.02, 4.803, 74.
    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.1073), v_target=1.84)
    drive._maintain_uphill_drive(msg, origin, .033, out)
    assert out.vc.throttle == .145

    msg.pose_gnss.pos_z = 4.900
    next_sample = replace(origin, x=2385.554, s=273.554, v=1.286, a=-.48, d_goal=1.667, sim_t=74.348)
    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.1073), v_target=1.706)
    drive._maintain_uphill_drive(msg, next_sample, .033, out)
    assert out.vc.throttle == .145

    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), v_target=0.)
    drive._maintain_uphill_drive(msg, next_sample, .033, out)
    assert out.vc.throttle == 0. and out.vc.brake == .06


def test_l5_roundabout_accepts_a_verified_stop_within_the_measured_braking_capture(monkeypatch):
    import math
    from dataclasses import replace
    from aic.geometry import RoutePath

    candidate = L5Settlement()
    candidate.index = candidate.entry.target_index = 1
    path = RoutePath([(0., 0.), (10., 0.), (30., 0.)])
    candidate.entry.moved_route = (0, path, 10., 30.)
    candidate.natural_since, candidate.natural_source_pose = 5., (8.2, 0.)
    candidate.evidence["natural_advances"].append(
        {"to": 2, "sdk_pose": {"xy_m": [8.244, 0.], "speed_mps": 3.656}})
    candidate.stop = Data(ready=lambda *_: True, last=None)
    marker = Data(x=10., y=0.)
    elements = [Data(name="车辆直行", end_point=marker), Data(name="环岛驶入、驶出", start_point=marker)]
    task = Data(elements=elements, elements_completed={0}, later_road_profiles={1: object()},
                _distance=lambda x, y, pt: math.hypot(x - pt.x, y - pt.y))
    car = Data(length=4.814, width=2.18, gear=GearMode.PARKING, brake=1., throttle=0.)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=3.))
    stopped = VehicleState(13.565, .19, 0., 0., 0., 0., 13.565, .19, 16.435, 8.)
    lane = {"road": "approach", "lane": "through"}

    def entry_geometry(task, message, pose, *, start_limit_m):
        assert math.isclose(start_limit_m, car.length)
        return ((pose.s, pose.e, pose.yaw), lane), ""

    monkeypatch.setattr(candidate.entry, "_entry_geometry", entry_geometry)
    monkeypatch.setattr(candidate, "_activate", lambda *args: "activate")
    monkeypatch.setattr(L4Settlement, "_natural_entry", lambda *args: "original entry")
    assert candidate._natural_entry(None, task, msg, stopped, 8.) == "activate"
    assert candidate.evidence["parked_roundabout_entry"]["distance_past_marker_m"] == 3.565
    assert candidate._natural_entry(None, task, msg, replace(stopped, x=14.9), 8.) == "original entry"
    assert candidate._natural_entry(None, task, msg, replace(stopped, y=.8), 8.) == "original entry"
    monkeypatch.setattr(candidate.entry, "_entry_geometry", lambda *args, **kwargs: (None, "conflict"))
    assert candidate._natural_entry(None, task, msg, stopped, 8.) == "original entry"


def test_l5_parking_recovery_certifies_a_wider_lead_from_the_measured_skew(tmp_path):
    import math

    import pytest

    from aic.continuous_park23 import ContinuousSweptParking
    from aic.park23_space import ParkingPathNotFound, Space, axle_pose, plan
    from aic.parking_plan import Slot, VehicleFootprint

    # Relative coordinates and simplified curbs from the recorded approach.
    curbs = [
        [(-10., -2.24), (26.96, -2.24)],
        [(29.51, -2.41), (33.02, -2.44)],
        [(33.05, -2.28), (41., -2.29)],
        [(-10., 8.71), (41., 8.71)],
    ]
    borders = [{"kind": "SIDE_LINE", "xy": curb} for curb in curbs]
    geometry = {"roads": [{"lanes": [{"borders": borders}]}]}
    slot = Slot(26.301, .704, math.pi / 2., 5.5, 2.5)
    objects = [(22.801, .104, slot.psi, 4., 1.81), (29.801, .104, slot.psi, 4., 1.81),
               (-.699, 2.844, slot.psi, .26, .26), (-.699, 6.474, slot.psi, .26, .26)]
    start = (0., 0., -.28974)
    parking = ContinuousSweptParking(geometry, Data(x=slot.x, y=slot.y), tmp_path)
    parking.space = Space(geometry, slot, start, VehicleFootprint(4.814, 2.18), objects)

    with pytest.raises(ParkingPathNotFound):
        plan(parking.space, start)
    legs, design = parking._plan(start)
    assert design["split_lead_recovery"]
    assert [leg.gear for leg in legs] == [1, -1]
    assert legs[0].samples[0, :3] == pytest.approx(axle_pose(start))
    assert legs[0].samples[-1, :3] == pytest.approx(legs[1].samples[0, :3])
    assert min(min(parking.space.certificate(leg)) for leg in legs) >= .26


def test_l5_wider_reverse_parking_entry_requires_checked_braking_room(monkeypatch, tmp_path):
    import numpy as np
    from aic import continuous_park23
    from aic.park23_space import Leg

    lead = Leg.sampled(1, np.array([[0., 0., 0., 0.], [1., 0., 0., 0.]]))
    original = Leg.sampled(-1, np.array([[1., 0., 0., 0.], [0., 0., 0., 0.]]))
    wider = Leg.sampled(-1, np.array([[1., 0., 0., 0.], [.4, .2, 0., .1], [0., 0., 0., 0.]]))
    car = continuous_park23.ContinuousSweptParking({}, Data(x=0., y=0.), tmp_path)
    car.legs = [lead, original]
    car.acceptance["plan"] = {"certificates": [(0.40, 1.), (.152, 1.)]}
    car.space = Data(
        certificate=lambda leg: (.152 if leg is original else .323, 1.),
        clearances=lambda poses, _: (np.full(len(poses), .323), np.ones(len(poses))),
    )

    def find_wider(space, _):
        assert space.certificate(original) is None
        return [lead, wider], {"certificates": [space.certificate(lead), space.certificate(wider)]}

    monkeypatch.setattr(continuous_park23, "plan", find_wider)
    state = Data(x=0., y=0., yaw=0.)
    car.stop_corridor = lambda *_: (.134, 1.)
    assert not car._give_reverse_braking_room(state, [])
    assert car.legs[-1] is original

    car.stop_corridor = lambda *_: (.273, 1.)
    assert car._give_reverse_braking_room(state, [])
    assert car.legs[-1] is wider
    assert car.acceptance["plan"]["original_entry_certificate_m"] == (.152, 1.)
    assert np.allclose(car.entry_clearance, .25)


def test_unsigned_turn_yields_to_a_reported_signal_on_a_crossing_arm():
    from aic.geometry import RoutePath
    from aic.l5_settlement import _UnsignedApproachDrive

    drive = object.__new__(_UnsignedApproachDrive)
    drive.roads = {"approach", "exit"}
    drive.profile = Data(guard=Data(body=Data(length=4.9, width=2.1)))
    path = RoutePath([(0., 0.), (12., 0.)])
    join = (10., 22., path, None, None)
    state = Data(x=-2., y=0., s=8.)
    signal = Data(id="lamp", road_id="exit", position=Data(x=5., y=4.))
    public = Data(traffic_light_groups=[Data(traffic_lights=[signal])], obstacles=[])
    assert drive._yield_conflict(public, state, join)["reason"] == "signal_present_at_public_junction"
    assert drive._yield_conflict(Data(obstacles=[]), state, join)["reason"] == "missing_public_signal_groups"
    signal.position.x = 120.
    assert drive._yield_conflict(public, state, join) is None


def test_transfer_from_unsigned_approach_requires_continuous_motion_and_the_incoming_lane(monkeypatch):
    from dataclasses import replace
    from aic.geometry import RoutePath

    candidate = L5Settlement()
    candidate.index = candidate.prefix_running = 0
    path = RoutePath([(0., 0.), (100., 0.), (150., 0.)])
    lane = ("in", "lane")
    guard = Data(body=Data(length=4.8), lane_at=lambda st: lane,
                 can_stop=lambda *args: True, legal_footprint=lambda st: True)
    candidate.signal_prefixes[0] = Data(path=path, guard=guard), 50., lane
    candidate.entry.moved_route = (0, path, 0., 150.)
    previous = VehicleState(50., 0., 0., 0., 3., 0., 50., 0., 100., 1.)
    current = replace(previous, x=50.1, sim_t=1.033)
    candidate.active = Data(last_motion=previous, last_sim=1., last_clock=10., position_timing=None,
                            started=True, controller=Data(power=Data(gear2_confirmed=True)))
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE), scene_status=Data(used_time=10.033))
    calls = []
    def activate(task, message, state, now, readiness, *, rolling):
        calls.append((readiness, rolling, candidate.entry.moved_route))
        candidate.junction = Data(evidence={})
        return "transfer"
    monkeypatch.setattr(candidate, "_activate", activate)
    assert candidate._transfer_signal_prefix(None, msg, replace(current, x=55.), 2.) is None
    guard.lane_at = lambda st: ("other", "lane")
    assert candidate._transfer_signal_prefix(None, msg, current, 2.) is None
    guard.lane_at = lambda st: lane
    assert candidate._transfer_signal_prefix(None, msg, current, 2.) == "transfer"
    assert len(calls) == 1 and calls[0][1] and calls[0][2][2] > 0.
    assert candidate.entry.moved_route[2] == 0.
    assert candidate.junction.evidence["unsigned_approach_transfer"]["incoming_lane"] == list(lane)


def test_crossroad_prefix_preserves_the_checked_rolling_entry_before_the_published_start(monkeypatch):
    from aic.geometry import RoutePath
    from aic import l5_settlement

    candidate = L5Settlement()
    published = RoutePath([(0., 0.), (4., 0.), (200., 0.)])
    opening = Data(name="连续转弯")
    crossing = Data(name="十字路口通行")
    nominal = (0, published, 4., 200.)
    monkeypatch.setattr(l5_settlement.ConnectedRouteEntry, "_locate_route",
                        lambda self, sections, element: nominal if element is crossing else None)
    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", lambda *args, **kwargs: {})
    probe = Data(_find_site=lambda *args: (180., "incoming"), _receiving_lane=lambda *args: object())
    monkeypatch.setattr(l5_settlement.L5JunctionRelease, "signal_task_type", lambda *args, **kwargs: probe)
    guard = Data(route_pose=lambda *args: None, lane_at=lambda st: ("incoming", "lane"),
                 legal_footprint=lambda st: True)
    monkeypatch.setattr(l5_settlement, "_unsigned_approach_profile",
                        lambda task, path: Data(path=path, guard=guard, evidence={"planned_time_s": 40.}))
    task = Data(static=Data(roads=[]), sp=object(), sections=(), elements=[opening, crossing])
    crossing.end_point = Data(x=200., y=0.)
    candidate.prepare(task)
    section = candidate.entry._locate_route(task.sections, crossing)
    prefix, _, _ = candidate.signal_prefixes[1]
    assert section[2] < 2.123 < nominal[2]
    assert prefix.path.pts[0] == published.point_at(section[2])
    assert candidate.entry._locate_route(task.sections, opening) is None


def test_crossroad_aligns_with_the_published_receiving_axis_without_moving_its_entry(monkeypatch):
    from aic.geometry import RoutePath
    from aic import l5_settlement

    route = RoutePath([(float(x), .622) for x in range(151)])
    receiving = Data(path=RoutePath([(130., 0.), (160., 0.)]))
    lane = Data(path_points=[Data(x=80., y=0.), Data(x=90., y=0.)])
    probe = Data(_find_site=lambda *args: (90., "incoming"), _receiving_lane=lambda *args: receiving,
                 _roads={"incoming": Data(lanes=[lane])})
    monkeypatch.setattr(l5_settlement.L5JunctionRelease, "signal_task_type", lambda *args, **kwargs: probe)
    monkeypatch.setattr(l5_settlement, "ForwardEnvelope",
                        lambda *args: Data(audit_route=lambda path, st: None))
    task, element = Data(static=object(), sp=object()), Data(end_point=object())
    car = Data(length=4.814, width=2.18)
    state = VehicleState(8., .622, 0., 0., 7.9, 0., 0., 0., 150., 0.)
    section = 0, route, 0., route.length
    result, correction = l5_settlement._center_crossing_on_receiving_lane(task, element, section, state, car)
    adjusted = result[1]
    assert correction == .622
    assert adjusted.pts[0] == route.pts[0] and adjusted.pts[8] == route.pts[8]
    assert adjusted.pts[90] == (90., 0.) and adjusted.pts[-1] == (150., 0.)
    lane.path_points[-1].y = .3
    assert l5_settlement._center_crossing_on_receiving_lane(task, element, section, state, car) is None


def test_lane_change_waits_in_park_for_cross_traffic_before_requesting_drive():
    from dataclasses import replace
    from aic.geometry import RoutePath
    from aic.l5_settlement import _ParkedLaneChangeDrive

    path = RoutePath([(0.,0.),(4.,0.)])
    guard = Data(legal_footprint=lambda st: True, can_stop=lambda *args: True)
    change = Data(clear=lambda *args: False)
    drive = _ParkedLaneChangeDrive(Data(path=path),guard,0.,0.,0.,lane_change=change)
    car = Data(gear=GearMode.PARKING,throttle=0.,brake=1.)
    msg = Data(main_vehicle=car,scene_status=Data(used_time=.04))
    origin = VehicleState(0.,0.,0.,0.,0.,0.,0.,0.,4.,.04)
    for i in range(1,204):
        st = replace(origin,sim_t=.04*i)
        msg.scene_status.used_time = st.sim_t
        out,why = drive.step(msg,st,st.sim_t)
        assert out.vc.gear == GearMode.PARKING and out.vc.throttle == 0. and not out.failure
    assert why is not None and not drive.verified_departure


def test_l5_pose_clock_pairs_bounded_forward_motion_and_preserves_the_braking_veto():
    from dataclasses import replace
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L5TimedDrive

    path = RoutePath([(0., 0.), (40., 0.)])
    body = Data(length=4.814, width=2.18)
    car = Data(gear=GearMode.DRIVE, steering=0., brake=0., throttle=0.,
               length=body.length, width=body.width)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=1.), obstacles=[])
    start = VehicleState(1., 0., 0., 0., 4.783, 0., 1., 0., 39., 1.)
    late = replace(start, x=1.479, sim_t=1.034)
    caught_up = replace(late, x=1.638, sim_t=1.134)
    for obstructed in (False, True):
        guard = Data(body=body, legal_footprint=lambda state: True,
                     first_stop_conflict=lambda *args: {"kind": "obstacle"} if obstructed else None)
        driver = _L5TimedDrive(Data(path=path), guard, 0., 0., 0.)
        driver._remember_motion(replace(start, x=.839, sim_t=.965), .965, .873)
        driver._remember_motion(start, 1., 1.)
        assert driver._check_position_timing(msg, replace(late, x=3.), .034, .033) is None
        hold, refusal = driver.step(msg, late, 1.033)
        assert not hold.vc.throttle and hold.vc.brake > 0. and refusal is None
        if obstructed:
            assert driver.unverified_timing_stop and not hold.failure and driver.position_timing is None
        else:
            assert driver.position_timing is not None
            assert driver._check_position_timing(msg, caught_up, .10, .02) is None
            assert driver.position_timing is None



def test_l5_service_road_reconciles_two_late_receive_intervals_before_resuming():
    from dataclasses import replace
    from math import pi

    from aic.geometry import RoutePath
    from aic.l5_settlement import L5Settlement, _L5TimedDrive

    path = RoutePath([(2315., -1498.14), (2270., -1498.14)])
    footprint = Data(length=4.814, width=2.18)
    car = Data(gear=GearMode.DRIVE, steering=0., brake=0., throttle=0.,
               length=footprint.length, width=footprint.width)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=60.514), obstacles=[])
    start = VehicleState(2309.058, -1498.14, pi, 180., 14.447, .06, 0., 0., 515., 1238.541)
    previous = replace(start, x=2308.576, v=14.451, sim_t=1238.575)
    late = replace(previous, x=2307.276, v=14.480, sim_t=1238.608)
    second = replace(late, x=2306.524, v=14.499, sim_t=1238.698)
    third = replace(second, x=2306.042, v=14.487, sim_t=1238.750)
    sweeps = []
    guard = Data(body=footprint, legal_footprint=lambda state: sweeps.append(state.x) or True,
                 first_stop_conflict=lambda *args: None)
    driver = _L5TimedDrive(Data(path=path), guard, 0., 0., 0.)
    driver.pair_two_receive_gaps = True
    driver._remember_motion(start, 60.448, 1238.606)
    driver._remember_motion(previous, 60.481, 1238.690)
    assert driver._check_position_timing(msg, replace(late, x=2306.), .033, .063) is None
    hold, refusal = driver.step(msg, late, 1238.753)
    assert not hold.failure and refusal is None and hold.vc.throttle == 0.
    assert len(sweeps) >= 10 and driver.position_timing is not None
    msg.scene_status.used_time = 60.604
    hold, refusal = driver.step(msg, second, 1238.784)
    assert not hold.failure and refusal is None and hold.vc.throttle == 0.
    assert driver.position_timing is not None
    assert driver._check_position_timing(msg, third, .052, .034) is None
    assert driver.position_timing is None
    assert L5Settlement.element_drivers["辅路驶入、驶出"].pair_two_receive_gaps
    assert not L5Settlement.element_drivers["环形转弯"].pair_two_receive_gaps


def test_l5_clock_pair_waits_for_a_second_correction_inside_a_bounded_window():
    from dataclasses import replace
    from aic.l4_handoff_speed import MotionClockPair
    from aic.l5_settlement import _L5ClockPair

    first = VehicleState(.578, 0., 0., 0., 7.331, 0., 0., 0., 40., 1.)
    pair = _L5ClockPair(MotionClockPair(first, .578, .034, 7.415, .062), 1.)
    second = replace(first, v=7.211, sim_t=1.078)
    third = replace(second, v=7.119, sim_t=1.178)
    fourth = replace(third, v=7.05, sim_t=1.249)
    assert not pair.add(second, .725, .078, first.v)
    assert not pair.add(third, .505, .10, second.v)
    assert not pair.expired(third)
    assert pair.add(fourth, .235, .071, third.v)
    assert pair.expired(replace(fourth, sim_t=1.261))


def test_short_change_verifies_rear_static_clearance_and_keeps_real_conflicts():
    from dataclasses import replace
    from metacar import ObstacleType
    from aic.geometry import RoutePath
    from aic.l4_settlement import _LaneChangeTraffic
    from aic.l5_settlement import _ShortChangeTraffic
    from aic.params import SceneParams
    from aic.park23_space import approach, axle_pose
    from aic.parking_plan import VehicleFootprint

    start = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 15., 0.)
    end = replace(start, x=15., y=-3.62)
    lane = RoutePath([(-12., end.y), (35., end.y)])
    body = VehicleFootprint(4.814, 2.18)
    guard = Data(body=body, lanes=[("road", "target", 1.875, lane, None)])
    baseline = _LaneChangeTraffic(Data(roads=[]), guard, start, end, ("road", "target"), SceneParams())
    leg = approach(axle_pose((0., 0., 0.)), axle_pose((end.x, end.y, 0.)))
    evidence = {}
    survey = _ShortChangeTraffic(baseline, leg, body, evidence)

    def obstacle(x, y, kind=ObstacleType.STATIC, speed=0.):
        return Data(id=-1, type=kind, pos_x=x, pos_y=y, vel_x=speed, vel_y=0.,
                    ori_z=0., length=4., width=1.81)

    rear, ahead = obstacle(-2.14, -4.20), obstacle(14.06, -.10)
    msg = Data(obstacles=[rear, ahead])
    assert not baseline.clear(msg, start)
    for i in range(8):
        clear = survey.clear(msg, replace(start, sim_t=i / 10.))
        assert clear == (i >= 4)
    assert evidence["rear_static_clearance"]["minimum_swept_gap_m"] > .35
    closing_car = obstacle(-6., end.y, ObstacleType.CAR, speed=3.)
    msg.obstacles.append(closing_car)
    assert not survey.clear(msg, replace(start, sim_t=.8))
    # The public ID is shared. A different shape encroaching on the sweep
    # stays blocked even after enough frames to confirm that it is stationary.
    msg.obstacles[:] = [obstacle(-.3, -1.8), ahead]
    for i in range(9, 16):
        assert not survey.clear(msg, replace(start, sim_t=i / 10.))


def test_parked_lane_change_arrival_separates_lateral_offset_from_distance_before_marker():
    from dataclasses import replace
    from metacar import DrivingType, LineType
    from aic.geometry import RoutePath

    def point(x, y):
        return Data(x=x, y=y, z=0.)

    def line(y):
        return Data(type=LineType.SIDE_LINE, path_points=[point(-20., y), point(40., y)])

    lane = Data(id="lane", width=3.75, path_points=[point(-20., 0.), point(40., 0.)],
                left_border=line(1.875), right_border=line(-1.875))
    static = Data(roads=[Data(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
                              lanes=[lane], stop_line=[])])
    route = RoutePath([(0., -.62), (30., -.62)])
    origin = VehicleState(-1.166, .104, .058, 0., 0., 0., 0., 0., 29., 3.)
    car = Data(length=4.814, width=2.18)
    msg = Data(main_vehicle=car, obstacles=[],
               trajectory=[point(-1.95, -.08), point(-1.1, -.4), point(-.3, -.63)]
                          + [point(i, -.62) for i in range(1, 19)])
    candidate = L5Settlement()
    candidate.entry.moved_route = 0, route, 0., route.length
    arrival = candidate._parked_lane_change_arrival(Data(static=static), msg, origin)
    assert arrival == {"road_lane": ["road", "lane"], "before_marker_m": 1.166,
                       "lane_offset_m": .104, "parked_xy": [-1.166, .104]}
    assert candidate._parked_lane_change_arrival(Data(static=static), msg, replace(origin, x=-3.)) is None
    msg.trajectory.reverse()
    assert candidate._parked_lane_change_arrival(Data(static=static), msg, origin) is None


def test_l5_ring_can_arm_from_the_checked_lane_before_the_route_start(monkeypatch):
    from dataclasses import replace
    import numpy as np
    from aic.geometry import RoutePath
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.l4_turn_profile import L4TurnProfile
    from aic.params import SceneParams

    candidate = L5Settlement()
    raw = RoutePath([(-10., 0.), (30., 0.)])
    candidate.entry.moved_route = (0, raw, 10., 40.)
    origin = VehicleState(-1.09, .08, -.042, 2.44, 0., 0., 0., 0., 30., 1.5)
    msg = Data(main_vehicle=Data(length=4.814, width=2.18, steering=0.))
    arrival = {"road_lane": ["53", "120"]}
    audits = []
    checked_speeds = []
    def check_stop(message, state, route, speed, **kwargs):
        assert state.s == 0. and route.point_at(state.s) == (state.x, state.y)
        checked_speeds.append(speed)
        return True

    guard = Data(audit_route=lambda route, _: audits.append(route), can_stop=check_stop)
    positions = np.linspace(0., 30., 121)
    profile = Data(path=AxleCenterPath([(x, 0.) for x in positions]), guard=guard,
                   guarded=np.ones(len(positions), dtype=bool), speed=np.linspace(4., 6., len(positions)),
                   evidence={}, travel_time=L4TurnProfile.travel_time)
    task = Data(sp=SceneParams(), later_road_profiles={0: profile})
    ready = []

    def activate(task, message, state, now, readiness, *, rolling=False):
        extended = task.later_road_profiles[0]
        assert extended.speed[0] == 2.5 and np.array_equal(extended.speed[1:], profile.speed)
        if rolling:
            assert audits[-1].length < extended.path.length and checked_speeds[-1] == state.v
            assert extended.path.pts[-1] == profile.path.pts[-1]
        else:
            assert extended.path is audits[-1] and checked_speeds[-1] == .35
        ready.append(readiness)
        return "armed"

    monkeypatch.setattr(candidate, "_activate", activate)
    assert candidate._receive_profile_on_checked_lane(task, msg, origin, 1., profile, arrival,
                                                      rolling=False, arrival_key="parked_lane_change_arrivals") == "armed"
    assert task.later_road_profiles[0] is profile
    assert audits[0].pts[0] == (origin.x, origin.y)
    assert ready[0][0][0] < 10.
    assert ready[0][1] == {"road": "53", "lane": "120"}
    assert candidate._receive_profile_on_checked_lane(task, msg, replace(origin, y=.6), 1., profile, arrival,
                                                      rolling=False, arrival_key="parked_lane_change_arrivals") is None
    moving = replace(origin, v=2.399)
    assert candidate._receive_profile_on_checked_lane(task, msg, moving, 1., profile, arrival,
                                                      rolling=True, arrival_key="rolling_lane_change_arrivals") == "armed"
    assert task.later_road_profiles[0] is profile
    guard.can_stop = lambda *args, **kwargs: False
    assert candidate._receive_profile_on_checked_lane(task, msg, origin, 1., profile, arrival,
                                                      rolling=False, arrival_key="parked_lane_change_arrivals") is None
    assert candidate._receive_profile_on_checked_lane(task, msg, moving, 1., profile, arrival,
                                                      rolling=True, arrival_key="rolling_lane_change_arrivals") is None


def test_slope_handoff_reuses_the_published_preview_only_inside_the_observed_braking_range(monkeypatch):
    from dataclasses import replace
    from aic.geometry import RoutePath

    candidate = L5Settlement()
    path = RoutePath([(0., 0.), (60., 0.)])
    candidate.index = 1
    candidate.natural_source_pose = (3.3, .03)
    candidate.entry.moved_route = 0, path, 5., 60.
    candidate.evidence["natural_advances"] = [{"to": 2, "sdk_pose": {"speed_mps": 4.634, "xy_m": [3.35, .03]}}]
    msg = Data(main_vehicle=Data(length=4.814, width=2.18))
    task = Data(elements=[None, Data(start_point=Data(x=5., y=0.))],
                _distance=lambda x, y, p: abs(x - p.x))
    readiness = (None, {"road": "approach", "lane": "right"})
    calls = []

    def verify(task, msg, st, *, start_limit_m):
        calls.append(candidate.entry.moved_route[2])
        return readiness, ""

    def activate(*args):
        candidate.active = object()
        return "activate"

    monkeypatch.setattr(candidate.entry, "_entry_geometry", verify)
    monkeypatch.setattr(candidate, "_activate", activate)
    stopped = VehicleState(10.859, .073, .085, 0., 0., 0., 0., 0., 49., 7.)
    assert candidate._receive_parked_slope(task, msg, replace(stopped, x=21.), 8.) is None
    assert candidate._receive_parked_slope(task, msg, stopped, 8.) == "activate"
    assert calls == [7.859]
    assert candidate.entry.moved_route == (0, path, 5., 60.)
    assert candidate.evidence["parked_slope_entry"]["distance_past_marker_m"] == 5.859


def test_natural_slope_handoff_requires_a_verified_service_brake_hold_when_park_never_acks(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath

    candidate = L5Settlement()
    candidate.index = 1
    candidate.natural_since = 1.
    candidate.natural_source_pose = (1.2, -.08)
    path = RoutePath([(0., 0.), (40., 0.)])
    candidate.entry.moved_route = 0, path, 3., 40.
    candidate.evidence["natural_advances"] = [{"to": 2, "sdk_pose": {"speed_mps": 3.997, "xy_m": [1.25, -.08]}}]
    current = Data(name="上下坡驻车", start_point=Data(x=3., y=0.))
    task = Data(elements=[Data(name="绿灯禁行"), current], elements_completed={0},
                _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.01, steering=0., length=4.814, width=2.18)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=0.))
    state = VehicleState(3.928, .087, .0115, 0., .012, 1.44, 3.928, .167, 36., 1.)
    readiness = ((3.928, .087, 0.), {"road": "receiving", "lane": "right"})
    checked = []
    clear = False

    def verify(task, msg, st, *, start_limit_m):
        checked.append(st)
        return (readiness, "") if clear else (None, "unverified SDK preview")

    def activate(task, msg, st, now, ready, *, rolling):
        assert ready is readiness and rolling
        candidate.active = object()
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=car.brake))

    monkeypatch.setattr(L4Settlement, "_natural_entry",
                        lambda *args: TaskOutput(VehicleControl(gear=GearMode.PARKING)))
    monkeypatch.setattr(candidate.entry, "_entry_geometry", verify)
    monkeypatch.setattr(candidate, "_activate", activate)

    def step(t, state):
        msg.scene_status.used_time = t
        return candidate._natural_entry(None, task, msg, replace(state, sim_t=1. + t), 1. + t)

    for i in range(8):
        out = step(.05 * i, state)
        assert out.vc.gear == GearMode.DRIVE and out.vc.brake == .065 and out.vc.throttle == 0.
    assert not checked

    car.brake = .038
    for i in range(8, 15):
        step(.05 * i, state)
    displaced = replace(state, x=state.x + .020)
    step(.75, displaced)
    assert not candidate.slope_brake_stop.ready(.30, 5)
    for i in range(16, 23):
        step(.05 * i, displaced)
    assert checked and candidate.active is None
    assert candidate.evidence["slope_brake_entry_refusal"] == "unverified SDK preview"
    clear = True
    out = step(1.15, displaced)
    assert candidate.active is not None and out.vc.brake == .038 and out.vc.throttle == 0.
    assert candidate.evidence["parked_slope_entry"]["hold"] == "service_brake"


def test_slope_handoff_receives_a_braked_car_just_before_the_public_marker(monkeypatch):
    from dataclasses import replace
    from metacar import DrivingType, LineType, VehicleControl
    from aic.geometry import RoutePath

    def point(x, y):
        return Data(x=x, y=y, z=0.)

    lane = Data(id="220", width=3.75, path_points=[point(0., .46), point(290., .46)],
                left_border=Data(type=LineType.DASH_LINE, path_points=[point(0., 2.335), point(290., 2.335)]),
                right_border=Data(type=LineType.SIDE_LINE, path_points=[point(0., -1.415), point(290., -1.415)]))
    road = Data(id="97", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED, lanes=[lane], stop_line=[])
    path = RoutePath([(0., 0.), (10., 0.), (283.22, 0.)])
    source = Data(name="绿灯禁行", end_point=point(9., .08))
    slope = Data(name="上下坡驻车", start_point=point(10., .08), end_point=point(283.22, .08))
    task = Data(path=path, static=Data(roads=[road]), elements=[source, slope], elements_completed={0},
                _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    car = Data(length=4.814, width=2.18, gear=GearMode.DRIVE, throttle=0., brake=.065, steering=0.)
    msg = Data(main_vehicle=car, scene_status=Data(sub_scene_name=slope.name, end_point=slope.end_point,
                                                  used_time=1.5),
               trajectory=[point(9.083 + i, 0.) for i in range(20)], obstacles=[])
    st = VehicleState(9.083, .235, .0021, .12, .017, 1.069, 9.083, .235, 274.137, 2.5)
    candidate = L5Settlement()
    candidate.index = candidate.entry.target_index = 1
    candidate.natural_since, candidate.natural_budget = 1., 6.
    candidate.natural_source_pose = 8.016, .237
    section = candidate.entry.moved_route = 0, path, 10., path.length
    candidate.evidence["natural_advances"] = [{"to": 2, "sdk_pose": {"speed_mps": 1.728, "xy_m": [8.072, .237]}}]

    def activate(task, msg, current, now, ready, *, rolling):
        assert rolling and ready[0][0] < section[2] and ready[1]["lane"] == lane.id
        candidate.active = object()
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=car.brake))

    monkeypatch.setattr(candidate, "_activate", activate)
    assert candidate.entry._entry_geometry(task, msg, st)[1] == "当前姿态或方向与SDK路线不一致"
    msg.trajectory.reverse()
    assert candidate._receive_parked_slope(task, msg, st, 2.5, service_brake=True) is None
    msg.trajectory.reverse()
    for i in range(12):
        msg.scene_status.used_time = 1.5 + i / 30.
        out = candidate._natural_entry(None, task, msg, replace(st, sim_t=2.5 + i / 30.), 2.5 + i / 30.)
        if candidate.active is not None:
            break
    assert candidate.active is not None and out.vc.brake == .065 and out.vc.throttle == 0.
    assert candidate.entry.moved_route == section
    assert candidate.evidence["parked_slope_entry"]["distance_past_marker_m"] == -.917


def test_slope_braking_rollout_is_measured_from_the_same_sdk_frame_as_entry_speed(monkeypatch):
    from aic.geometry import RoutePath

    path = RoutePath([(0., 0.), (30., 0.), (60., 0.)])
    candidate = L5Settlement()
    candidate.index = 1
    candidate.natural_source_pose = 10.166, .655
    section = candidate.entry.moved_route = (0, path, 22., path.length)
    observed = {"xy_m": [20.196, .872], "speed_mps": 4.725}
    candidate.evidence["natural_advances"] = [{"to": 2, "sdk_pose": observed}]
    slope = Data(start_point=Data(x=22., y=.08))
    task = Data(elements=[None, slope], _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    msg = Data(main_vehicle=Data(length=4.814, width=2.18))
    stopped = VehicleState(29.681, .230, .0836, 4.79, .017, 1.069, 29.681, .230, 32., 7.)
    ready = ((29.681, .230, 0.), {"road": "97", "lane": "220"})
    checked = []

    def verify(*args, **kwargs):
        checked.append(candidate.entry.moved_route[2])
        return ready, ""

    def activate(*args, **kwargs):
        assert kwargs["rolling"]
        candidate.active = object()
        return "activate"

    monkeypatch.setattr(candidate.entry, "_entry_geometry", verify)
    monkeypatch.setattr(candidate, "_activate", activate)
    assert candidate._receive_parked_slope(task, msg, stopped, 8., service_brake=True) == "activate"
    assert checked == [26.681] and candidate.entry.moved_route == section
    assert candidate.evidence["parked_slope_entry"]["braking_travel_m"] == 9.507
    observed["xy_m"] = [28., .30]
    assert candidate._receive_parked_slope(task, msg, stopped, 8., service_brake=True) is None


def test_slope_handoff_checks_the_published_prefix_while_the_car_is_still_rolling(monkeypatch):
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic import l4_settlement

    candidate = L5Settlement()
    candidate.index = candidate.entry.target_index = 1
    candidate.natural_since, candidate.natural_budget = 1., 6.
    candidate.natural_source_pose = 8.009, .229
    path = RoutePath([(0., 0.), (10., 0.), (283.22, 0.)])
    section = candidate.entry.moved_route = 0, path, 10., path.length
    source = Data(name="绿灯禁行", end_point=Data(x=9., y=.08))
    slope = Data(name="上下坡驻车", start_point=Data(x=10., y=.08))
    task = Data(elements=[source, slope], elements_completed={0},
                _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    car = Data(length=4.814, width=2.18, gear=GearMode.DRIVE, throttle=0., brake=0., steering=0.)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=.034))
    st = VehicleState(8.082, .229, .0019, .11, 1.105, .12, 8.082, .229, 275.1, 2.034)

    def verify(task, msg, state):
        _, reference, start, end = candidate.entry.moved_route
        pose = candidate.entry._entry_pose(task, msg, state, reference, start, min(end, start + 6.))
        return (None, "outside published entry") if pose is None else ((pose, {"lane": "220"}), "")

    def activate(task, msg, state, now, ready, *, rolling):
        assert rolling and ready[0][0] < section[2]
        result = TaskOutput(VehicleControl(gear=GearMode.DRIVE), note="rolling")
        candidate.active = object()
        return result

    monkeypatch.setattr(l4_settlement, "handoff_corridor_clear", lambda *args, **kwargs: False)
    monkeypatch.setattr(candidate.entry, "_entry_geometry", verify)
    monkeypatch.setattr(candidate, "_activate", activate)
    assert candidate._natural_entry(None, task, msg, st, 1.034).note == "rolling"
    assert candidate.entry.moved_route == section


def test_slope_terminal_stop_keeps_the_moving_drive_controller_state():
    from dataclasses import replace
    from aic.geometry import RoutePath
    from aic.params import SceneParams

    path = RoutePath([(0., 0.), (100., 0.)])
    goal = Data(x=100., y=0.)
    slope = L5Settlement.road_tasks["上下坡驻车"](path, goal, SceneParams(v_cruise=4.8))
    drive = slope.ctrl.lon
    drive.mode = "gear2"
    drive._launched = True
    drive.sync_to(4.8)
    car = Data(gear=GearMode.DRIVE, throttle=.107, brake=0.)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=71.956), obstacles=[])
    before = VehicleState(85.976, .0, .0, .0, 2.542, -.51, 85.976, .0, 14.024, 71.956)
    current = replace(before, x=86.059, s=86.059, v=2.524, a=-.54, d_goal=13.941, sim_t=71.989)
    approach = slope.step(msg, before, 1. / 30.)
    assert approach.vc.throttle > .08 and slope.fallback is None
    msg.scene_status.used_time = current.sim_t
    stop = slope.step(msg, current, 1. / 30.)
    assert stop.v_target == 4.8 and stop.vc.throttle > .08 and stop.vc.brake == 0.
    assert slope.fallback.ctrl.lon is not drive
    assert slope.fallback.ctrl.lon._launched and slope.fallback.ctrl.lon.mode == "gear2"


def test_braked_spawn_pairs_one_displacement_with_the_next_sdk_clock():
    from copy import deepcopy
    from aic.geometry import RoutePath
    from aic.l5_braked_spawn import BrakedSpawn

    path = RoutePath([(0., 0.), (40., 0.)])
    car = Data(length=4.814, width=2.18, gear=GearMode.PARKING, throttle=0., brake=1.)
    task = Data(elements=[Data(name="丁字路口通行", start_point=Data(x=0., y=0.))])
    transition = Data(target_index=0, target_route=(0, path, 0., 40.),
                      evidence={"request_pose": {"xy_m": [-140., 0.]}, "mode": "retry_after_natural_advance"},
                      _park_feedback=lambda *args: False)
    msg = Data(main_vehicle=car)
    old = VehicleState(3.022, 0., 0., 0., 8.006, -1.792, 3.022, 0., 456., 573.187)
    delayed = VehicleState(3.668, 0., 0., 0., 5.543, -73.909, 3.668, 0., 456., 573.220)
    resumed = VehicleState(3.822, 0., 0., 0., 4.56, -9.83, 3.822, 0., 456., 573.320)
    probe = BrakedSpawn()
    probe.first, probe.last, probe.lane = (.517, 0.), old, ("71", "156")
    probe.guard = Data(lane_at=lambda st: ("71", "156"), legal_footprint=lambda st: True)
    unpaired = deepcopy(probe)

    assert probe.start_limit(task, msg, delayed, transition) == 3.
    assert not probe.invalid and "braked_spawn_clock_pair" not in transition.evidence
    assert probe.start_limit(task, msg, resumed, transition) == 3.
    assert not probe.invalid and "braked_spawn_clock_pair" in transition.evidence

    assert unpaired.start_limit(task, msg, delayed, transition) == 3.
    assert unpaired.start_limit(task, msg, old, transition) == 3.
    assert unpaired.invalid


def test_straight_handoff_finishes_the_existing_park_feedback_window(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath

    candidate = L5Settlement()
    candidate.index = candidate.entry.target_index = 1
    candidate.natural_since, candidate.natural_budget = 1., 6.
    candidate.natural_source_pose = 2.085, .117
    path = RoutePath([(0., 0.), (4., 0.), (60., 0.)])
    section = candidate.entry.moved_route = 0, path, 4., 60.
    source = Data(name="连续转弯", end_point=Data(x=3., y=0.))
    target = Data(name="车辆直行", start_point=Data(x=4., y=0.))
    task = Data(elements=[source, target], elements_completed={0}, sections=(),
                _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    car = Data(gear=GearMode.PARKING, throttle=0., brake=1.)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=5.965))
    st = VehicleState(3.963, .021, -.048, 2.77, 0., 0., 3.963, .021, 56.04, 10.)
    for index in range(15):
        candidate.stop.add(6.781 + index * .014, replace(st, sim_t=9.5 + index / 30.),
                           True, 5.465 + index / 30.)

    monkeypatch.setattr(candidate.entry, "_locate_route", lambda *args: section)
    monkeypatch.setattr(candidate.entry, "_entry_geometry", lambda *args: ((st.s, {}), ""))
    monkeypatch.setattr(candidate, "_activate", lambda *args: TaskOutput(VehicleControl(gear=GearMode.PARKING),
                                                                        note="parked controller armed"))
    first = candidate._natural_entry(None, task, msg, st, 7.001)
    assert not first.failure and first.vc.gear == GearMode.PARKING
    assert first.note != "parked controller armed"
    msg.scene_status.used_time = 6.065
    armed = candidate._natural_entry(None, task, msg, replace(st, sim_t=10.1), 7.101)
    assert armed.note == "parked controller armed"
    assert candidate.evidence["straight_park_feedback_extension"]["sdk_span_s"] >= .30



def test_l5_slope_receiving_pace_reserves_measured_telemetry_backlog(monkeypatch):
    from metacar import VehicleControl
    from aic.l4_junction_release import L4JunctionRelease
    from aic.l5_settlement import L5JunctionRelease

    state = VehicleState(2078.994, -5.820, .009, 359.50, 4.476, .39, 3075.429, .25, 34.006, 672.722)
    car = Data(gear=GearMode.DRIVE, brake=0., throttle=.035, length=4.814)
    release = Data(clock_floor=.06, body=car)
    monkeypatch.setattr(L5JunctionRelease, "_receiving_steering", lambda *_: 0.)
    monkeypatch.setattr(L4JunctionRelease, "_receiving_control",
                        lambda _self, _release, st, _dt, target: VehicleControl(
                            gear=GearMode.DRIVE, throttle=.035 if target > st.v else 0.,
                            brake=.03 if target < st.v else 0.))

    def advance(controller, *_args, **_kwargs):
        command = controller._receiving_control(release, state, .033, 5.3)
        return TaskOutput(command, v_target=5.3)

    monkeypatch.setattr(L4JunctionRelease, "step", advance)

    def run(now, slope=True):
        controller = L5JunctionRelease()
        controller.slope_successor = slope
        controller.handoff_pace = float("inf")
        controller.receiving_restart_pedal = 0.
        return controller.step(None, None, None, state, None, now=now, sdk_running=True)

    late = run(675.531)
    assert 3.10 < late.v_target < 3.20
    assert late.vc.throttle == 0. and late.vc.brake == .03
    assert run(672.840).v_target > 5.
    assert run(675.531, slope=False).v_target > 5.



def test_l5_meters_restart_after_a_backlog_stop_once_receiving_telemetry_is_fresh(monkeypatch):
    from dataclasses import replace

    from metacar import VehicleControl
    from aic.l5_settlement import L5JunctionRelease

    controller = L5JunctionRelease()
    controller.slope_successor = True
    controller.handoff_pace = float("inf")
    controller.receiving_restart_pedal = 0.
    car = Data(gear=GearMode.DRIVE, length=4.814, brake=0.)
    release = Data(clock_floor=.06, body=car,
                   _drive=lambda *_: VehicleControl(gear=GearMode.DRIVE, throttle=.0206))
    monkeypatch.setattr(controller, "_receiving_steering", lambda *_: 0.)
    delayed = VehicleState(2085.912, -5.833, .006, 359.67, 4.368, -.72, 3082.347, .237, 27.089, 684.624)
    controller.receiving_wall_time = 686.857
    controller._receiving_control(release, delayed, .033, 5.3)

    stopped = VehicleState(2091.302, -5.855, -.0066, .38, 0., -.028, 3087.737, .215, 21.698, 698.133)
    for i in range(45):
        frame = replace(stopped, sim_t=stopped.sim_t + i / 30.)
        controller.receiving_wall_time = frame.sim_t + .09
        out = controller._receiving_control(release, frame, 1. / 30., 5.3)
        assert .0206 <= out.throttle <= .034
    assert out.throttle == .034
    assert controller.evidence["slope_receiving_restart"]["goal_distance_m"] == 21.698

    controller.receiving_wall_time = frame.sim_t + .5
    assert controller._receiving_control(release, frame, .033, 5.3).throttle == .0206


def test_protected_crossing_meters_a_stalled_crawl_only_on_the_slope_receiving_lane(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.l5_settlement import L5JunctionRelease

    controller = L5JunctionRelease()
    controller.slope_successor = True
    controller.handoff_pace = 1.05
    controller.receiving_restart_pedal = 0.
    car = Data(gear=GearMode.DRIVE, length=4.814, brake=0.)
    release = Data(body=car, _drive=lambda *args:
                   VehicleControl(gear=GearMode.DRIVE, throttle=.0205))
    still = VehicleState(2106.048, -5.753, .0023, 0., .001, -.03, 3102.483, .327, 6.956, 520.)
    monkeypatch.setattr(controller, "_receiving_steering", lambda *args: 0.)
    for i in range(45):
        out = controller._receiving_control(release, replace(still, sim_t=520. + i / 30.), 1. / 30., 4.)
        assert .0205 <= out.throttle <= .034
    assert out.throttle == .034 and controller.receiving_target == 1.05
    assert controller.evidence["slope_receiving_restart"]["goal_distance_m"] == 6.956
    for measured_speed in (.052, .107, .068, .103):
        creeping = replace(still, v=measured_speed, a=-.12)
        assert controller._receiving_control(release, creeping, 1. / 30., 4.).throttle == .034
    assert controller._receiving_control(release, replace(still, v=.55), 1. / 30., 4.).throttle == .0205
    assert controller.receiving_restart_pedal == 0.
    for _ in range(45):
        controller._receiving_control(release, still, 1. / 30., 4.)
    out = controller._receiving_control(release, replace(still, a=1.), 1. / 30., 4.)
    assert out.throttle == .0205

    car.brake = .03
    for _ in range(45):
        assert controller._receiving_control(release, still, 1. / 30., 4.).throttle == .0205
    car.brake = 0.
    controller.slope_successor = False
    for _ in range(45):
        assert controller._receiving_control(release, still, 1. / 30., 4.).throttle == .0205


def test_l5_roundabout_selects_the_mapped_axle_fit_before_the_whole_body_audit(monkeypatch):
    from aic.geometry import RoutePath
    from aic import l4_roundabout_handoff, l5_settlement

    route = RoutePath([(0., 0.), (30., 0.), (60., 10.)])
    element = Data(name="环岛驶入、驶出")
    task = Data(elements=[element], sections=[], static=object(), sp=object())
    mapped_connector = {"source": ("entry", "lane"), "receiver": ("circle", "lane"),
                        "entry_xy": (6., 0.), "exit_xy": (30., 0.)}
    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", lambda *args, **kwargs: {})
    monkeypatch.setattr(l4_roundabout_handoff.ContinuousSkipRetryProbe, "_locate_route",
                        lambda *args: (0, route, 3., route.length))
    def refused(*args):
        raise ValueError("side line clearance")

    monkeypatch.setattr(l4_roundabout_handoff, "_ring_route", refused)
    monkeypatch.setattr(l4_roundabout_handoff, "_mapped_roundabout_route",
                        lambda *args: (route, [mapped_connector]), raising=False)

    def check(static, body, checked, state, params, *, body_reference, alignment_overlap, **kwargs):
        assert checked is route and alignment_overlap
        assert body_reference is l4_roundabout_handoff.AxleCenterPath
        return Data(path=checked, evidence={"planned_time_s": 20.})

    monkeypatch.setattr(l4_roundabout_handoff, "build_road_profile", check)
    assert l4_roundabout_handoff.prepare_roundabout_profile(task) == "side line clearance"
    l5_settlement.L5Settlement().prepare(task)
    evidence = task.later_road_profiles[0].evidence
    assert evidence["roundabout_connectors"] == [mapped_connector]
    assert evidence["rear_axle_links"][0]["target"] == ("circle", "lane")


def test_roundabout_exit_requires_a_confirmed_static_shape_and_a_clear_whole_body_sweep():
    from dataclasses import replace
    from metacar import ObstacleType
    from aic.geometry import RoutePath
    from aic.l4_forward_envelope import ForwardEnvelope
    from aic.l5_settlement import _L5RoundaboutDrive
    from aic.parking_plan import VehicleFootprint

    path = RoutePath([(0., 0.), (30., 0.)])
    body = VehicleFootprint(4.814, 2.18)
    guard = Data(body=body, route_pose=ForwardEnvelope.route_pose)
    drive = object.__new__(_L5RoundaboutDrive)
    drive.profile = Data(path=path, guard=guard, evidence={})
    drive.exit_static_since, drive.exit_static_gaps, drive.exit_static_time = {}, {}, None
    join = (12., 20., RoutePath([(12., 0.), (26., 0.)]), ("ring", "lane"), ("exit", "lane"))
    drive.joins = [join]
    state = VehicleState(8., 0., 0., 0., 0., 0., 8., 0., 22., 0.)
    cone = Data(id=-1, type=ObstacleType.STATIC, pos_x=19., pos_y=3.7, vel_x=0., vel_y=0.,
                ori_z=0., length=.26, width=.26)
    msg = Data(obstacles=[cone])
    for i in range(6):
        result = drive._yield_conflict(msg, replace(state, sim_t=i / 10.), join)
        assert (result is None) == (i >= 4)
    evidence = drive.profile.evidence["exit_static_sweep"]
    assert evidence["minimum_gap_m"] > evidence["required_gap_m"]
    assert msg.obstacles == [cone]
    cone.vel_x = .1
    assert drive._yield_conflict(msg, replace(state, sim_t=.6), join) is not None
    cone.vel_x, cone.pos_y = 0., 0.
    for i in range(7, 14):
        assert drive._yield_conflict(msg, replace(state, sim_t=i / 10.), join) is not None


def test_l5_dispatch_uses_public_names_and_original_scene_for_relocation():
    candidate = L5Settlement()
    assert issubclass(candidate.profile_drivers["环岛驶入、驶出"], L4RoundaboutDrive)
    assert "环形转弯" in candidate.profiled_roads
    assert "绿灯禁行" in candidate.junction_names
    assert issubclass(candidate.road_tasks["上下坡驻车"], L4Settlement.road_tasks["车辆紧急停止"])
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


def test_l5_first_public_route_sample_precedes_the_restart_marker():
    from aic.geometry import RoutePath
    from aic.l5_settlement import OpeningRouteEntry

    path = RoutePath([(0., 0.), (10., 0.), (30., 0.)])
    marker = Data(start_point=Data(x=14., y=0.), end_point=Data(x=30., y=0.))
    section = Data(path=path)
    task = Data(elements=[marker], sections=[section])
    entry = OpeningRouteEntry()
    entry.bind(task)
    assert entry._locate_route(task.sections, marker) == (0, path, 0., 30.)
    assert entry._distance_to_start(task, Data(x=0., y=.2), marker) == .2
    displaced = Data(start_point=Data(x=14., y=6.), end_point=marker.end_point)
    other = OpeningRouteEntry()
    other.bind(Data(elements=[displaced], sections=[section]))
    assert other.extended is None



def test_l5_service_road_rolls_from_a_confirmed_ramp_ratio_only_with_a_checked_prefix(monkeypatch):
    from dataclasses import replace

    import numpy as np

    from aic.geometry import RoutePath
    from aic.l4_axle_geometry import AxleCenterPath
    from aic.l4_turn_profile import L4TurnProfile
    from aic.params import SceneParams

    approach = Data(id="86", predecessor_ids=[], successor_ids=["82"])
    receiving = Data(id="82", predecessor_ids=["86"], successor_ids=[])
    ramp = Data(name="匝道行驶", end_point=Data(x=-.95, y=0.))
    service = Data(name="辅路驶入、驶出", end_point=Data(x=40., y=0.))
    route = RoutePath([(-5., 0.), (40., 0.)])
    path = AxleCenterPath([(i * .25, 0.) for i in range(161)])
    guard = Data(lane_at=lambda pose: ("86", "191") if pose.x < 0. else ("82", "183"),
                 route_pose=lambda path, st, station: replace(st, x=path.point_at(station)[0]),
                 legal_footprint=lambda _: True, audit_route=lambda *_: None, can_stop=lambda *_a, **_kw: True)
    profile = Data(guard=guard, path=path, station=np.array(path.cum), end=path.length,
                   guarded=np.full(len(path.pts), True), speed=np.full(len(path.pts), 3.0),
                   travel_time=L4TurnProfile.travel_time, evidence={"planned_time_s": 20.})
    task = Data(elements=[ramp, service], elements_completed={0}, later_road_profiles={1: profile},
                static=Data(roads=[approach, receiving]), sp=SceneParams())
    status = Data(used_time=.067, time_limit=200.)
    car = Data(gear=GearMode.DRIVE, brake=.026, throttle=0., steering=0., length=4.814)
    msg = Data(scene_status=status, main_vehicle=car, obstacles=[])
    st = VehicleState(-1.71, -.08, -.08, 4.73, 2.287, -1.243, 0., 0., 42., 1.067)

    def check(state, *, ratio):
        candidate = L5Settlement()
        candidate.index, candidate.natural_since = 1, 1.
        candidate.natural_source_pose, candidate.natural_source_gear2 = (-1.86, -.09), ratio
        candidate.entry.moved_route = 0, route, 5., route.length
        candidate.entry._matches = lambda *_: True

        def activate(task, msg, st, now, readiness, *, rolling):
            assert rolling and candidate.natural_source_gear2
            assert task.later_road_profiles[1].path.pts[0] == (st.x, st.y)
            assert readiness[1]["lane"] == "191"
            return "rolling"

        candidate._activate = activate
        return candidate._natural_entry(None, task, msg, state, 1.067)

    monkeypatch.setattr(L4Settlement, "_natural_entry", lambda *_: "parked")
    assert check(st, ratio=True) == "rolling"
    assert task.later_road_profiles[1] is profile
    assert check(st, ratio=False) == "parked"
    assert check(replace(st, y=.70), ratio=True) == "parked"
    guard.can_stop = lambda *_a, **_kw: False
    assert check(st, ratio=True) == "parked"


def test_l5_parked_service_entry_spans_public_ramp_successor():
    from metacar import DrivingType, LineType
    from aic.geometry import RoutePath
    from aic.l5_settlement import OpeningRouteEntry
    from aic.parking_plan import VehicleFootprint

    def road(name, x0, x1, previous=(), following=()):
        def points(y, start=x0, end=x1):
            return [Data(x=start, y=y), Data(x=end, y=y)]

        lane = Data(
            id=name, width=4., path_points=points(0.),
            left_border=Data(type=LineType.DASH_LINE, path_points=points(2., x1, x0)),
            right_border=Data(type=LineType.SIDE_LINE, path_points=points(-2.)),
        )
        return Data(
            id=name, lanes=[lane], driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
            predecessor_ids=previous, successor_ids=following,
        )

    ramp = road("ramp", 0., 9.95, following=["service"])
    service = road("service", 10., 50., previous=["ramp"])
    task = Data(
        static=Data(roads=[ramp, service]), path=RoutePath([(0., 0.), (50., 0.)]),
        elements=[Data(name="匝道行驶"), Data(name="辅路驶入、驶出")],
        elements_completed={0},
    )
    entry = OpeningRouteEntry()
    entry.target_index = 1
    state = VehicleState(10.5, .2, 0., 0., 0., 0., 0., 0., 0., 1.)
    body = VehicleFootprint()
    assert entry._entry_lane(task, state, body) == {
        "road": "service", "lane": "service", "min_border_clearance_m": .71,
        "verified_predecessor_lane": ["ramp", "ramp"],
    }
    service.predecessor_ids = []
    assert entry._entry_lane(task, state, body) is None



def test_l5_slope_pairs_a_short_receive_backlog_only_with_a_checked_stopping_corridor():
    from dataclasses import replace

    from aic.geometry import RoutePath
    from aic.l5_settlement import _SlopeReceiveDrive

    path = RoutePath([(2184., -5.937), (2387.22, -5.937)])
    footprint = Data(length=4.814, width=2.18)
    car = Data(gear=GearMode.DRIVE, steering=0., brake=0., throttle=0.,
               length=footprint.length, width=footprint.width)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=28.110), obstacles=[])
    first = VehicleState(2186.348, -5.937, 0., 0., 4.845, .120, 0., 0., 200., 723.083)
    previous = replace(first, x=2186.510, v=4.850, sim_t=723.117)
    late = replace(previous, x=2186.927, v=4.858, sim_t=723.150)
    paired = replace(late, x=2187.131, v=4.861, sim_t=723.236)
    verified = []
    guard = Data(body=footprint, legal_footprint=lambda pose: verified.append(pose.x) or True,
                 first_stop_conflict=lambda *_: None, can_stop=lambda *_: True)
    drive = _SlopeReceiveDrive(Data(path=path), guard, 0., 0., 0.)
    drive._remember_motion(first, 28.044, 723.167)
    drive._remember_motion(previous, 28.077, 723.263)
    guard.can_stop = lambda *_: False
    assert drive._check_position_timing(msg, late, .033, .031) is None
    assert drive.position_timing is None
    guard.can_stop = lambda *_: True
    out, refusal = drive.step(msg, late, 723.294)
    assert not out.failure and refusal is None and out.vc.throttle == 0. and out.vc.brake == .13
    assert len(verified) >= 3
    evidence = drive.position_timing.prior
    assert evidence["preceding_receive_gap_s"] == .096
    assert drive._check_position_timing(msg, paired, .086, .031) is None
    assert drive.position_timing is None and evidence["recovered_t"] == 723.236


def test_slope_endpoint_brakes_through_zero_but_fails_on_actual_drift(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _SlopeReceiveDrive

    origin = VehicleState(1., 0., 0., 0., .134, -4.7, 1., 0., .06, 1.)
    guard = Data(legal_footprint=lambda st: True, can_stop=lambda *args: True)
    fallback = Data(hold=object(), target_s=1.06, handover_d=.30)
    controller = Data(path=RoutePath([(0., 0.), (3., 0.)]), fallback=fallback)
    drive = _SlopeReceiveDrive(controller, guard, 1., 1., 1.)
    drive.last_motion = origin
    feedback = Data(gear=GearMode.DRIVE, throttle=0., brake=.08)
    msg = Data(main_vehicle=feedback)
    def base_step(self, msg, st, now):
        self.last_motion = st
        failure = "Unexpected reverse motion" if st.v < -.06 else None
        return TaskOutput(VehicleControl(gear=msg.main_vehicle.gear, brake=.13), failure=failure), None
    monkeypatch.setattr(_ElementDrive, "step", base_step)
    measured = replace(origin, x=.999, sim_t=1.034, v=-.079)
    out, _ = drive.step(msg, measured, 1.034)
    assert not out.failure and out.vc.gear == GearMode.DRIVE and out.vc.brake == .13
    out, _ = drive.step(msg, replace(measured, x=.998, sim_t=1.067, v=-.015), 1.067)
    assert not out.failure and out.vc.gear == GearMode.PARKING
    out, _ = drive.step(msg, replace(measured, x=.982, sim_t=1.1, v=-.035), 1.1)
    assert out.failure and out.vc.brake == .13
    drive.brake_origin = None
    drive.last_motion = replace(origin, v=.049)
    feedback.gear, feedback.brake = GearMode.PARKING, 1.
    out, _ = drive.step(msg, replace(measured, v=-.066), 1.034)
    assert not out.failure and out.vc.gear == GearMode.PARKING and out.vc.brake == .13
    drive.brake_origin = None
    drive.last_motion = replace(origin, v=.049)
    feedback.brake = .05
    out, _ = drive.step(msg, measured, 1.034)
    assert out.failure


def test_l5_receiving_steering_damps_yaw_before_the_route_error_changes_sign():
    import math
    from dataclasses import replace
    from aic.controller import VehicleState
    from aic.geometry import RoutePath
    from aic.l5_settlement import L5JunctionRelease
    from aic.path_tools import AdaptivePurePursuit, PathTools

    route = RoutePath([(0., -.44), (50., -.44), (100., -.44)])
    lane = RoutePath([(0., 0.), (50., 0.), (100., 0.)])
    release = Data(path=route, _downstream=Data(path=lane))
    junction = L5JunctionRelease()
    junction.receiving_geometry = PathTools(route, 5)
    junction.receiving_pursuit = AdaptivePurePursuit()
    junction.receiving_yaw_sample, junction.receiving_yaw_rate = None, 0.
    st = VehicleState(x=20., y=-.44, yaw=0., ori_z_deg=0., v=4.8, a=0., s=20., e=0., d_goal=80., sim_t=10.)
    assert junction._receiving_steering(release, st, .04) < 0.
    # The body starts rotating toward lane centre. Arrest that rotation
    # before the lateral error can overshoot the lane.
    for i in range(1, 10):
        st = replace(st, yaw=math.radians(.3 * i), sim_t=10. + .04 * i)
        command = junction._receiving_steering(release, st, .04)
    assert 0. < command < .12


def test_l5_natural_entry_extends_wall_budget_when_sim_clock_lags():
    from aic.geometry import RoutePath
    from aic.l5_settlement import L5Settlement

    candidate = L5Settlement()
    candidate.index = candidate.entry.target_index = 1
    candidate.natural_since, candidate.natural_budget = 1.0, 6.0
    candidate.natural_source_pose = (2.0, 0.0)
    path = RoutePath([(0., 0.), (4., 0.), (60., 0.)])
    candidate.entry.moved_route = (0, path, 4., 60.)
    task = Data(elements=[Data(name="连续转弯", end_point=Data(x=3., y=0.)),
                          Data(name="车辆直行", start_point=Data(x=4., y=0.))],
                elements_completed={0}, sections=(), static=Data(roads=[]),
                _distance=lambda x, y, p: ((x - p.x)**2 + (y - p.y)**2)**.5)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.035, steering=0., length=4.814, width=2.18)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=2.74, time_limit=100.), obstacles=[])
    st = VehicleState(3.98, 0.0, 0.0, 0.0, 0.009, 0.0, 3.98, 0.0, 56.0, 188.17)
    out = candidate._natural_entry(None, task, msg, st, now=7.01)
    assert not out.failure
    assert candidate.natural_budget == 8.0


def test_l5_slope_receiving_steering_corrects_the_measured_outward_drift_early():
    import math
    from aic.geometry import RoutePath
    from aic.l5_settlement import L5JunctionRelease
    from aic.path_tools import AdaptivePurePursuit, PathTools

    route = RoutePath([(0., -.46), (80., -.46)])
    lane = RoutePath([(0., 0.), (80., 0.)])
    release = Data(path=route, _downstream=Data(path=lane))
    junction = L5JunctionRelease()
    junction.receiving_geometry = PathTools(route, 5)
    junction.receiving_pursuit = AdaptivePurePursuit()
    junction.receiving_pursuit.prev_steer = .0596
    junction.receiving_yaw_sample, junction.receiving_yaw_rate = None, 0.
    junction.slope_successor = True
    state = VehicleState(27.096, -.089, math.radians(3.14), 356.86,
                         3.184, 0., 27.096, .371, 20.9, 482.566)

    assert .0596 < junction._receiving_steering(release, state, .033) <= .0596 + .42 * .033
