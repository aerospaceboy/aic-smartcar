from types import SimpleNamespace as Data

from metacar import GearMode
from aic.controller import VehicleState
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _SkipTransition
from aic.l5_settlement import L5Settlement
from aic.tasks import TaskOutput


def test_only_l3_uses_the_mapped_axle_roundabout_fit(monkeypatch):
    from types import SimpleNamespace
    from aic import l5_settlement

    calls = []

    def roundabout(task, *, fit_mapped_turns=False):
        calls.append(fit_mapped_turns)
        return SimpleNamespace(evidence={"planned_time_s": 106.})

    monkeypatch.setattr(l5_settlement, "prepare_roundabout_profile", roundabout)
    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", lambda *args, **kwargs: {})
    task = SimpleNamespace(elements=[SimpleNamespace(name="环岛驶入、驶出")])
    for scene in ("lianxu", "lianxu2", "lianxu3"):
        candidate = l5_settlement.LowerLevelSettlement(scene)
        monkeypatch.setattr(candidate.entry, "bind", lambda task, **kwargs: None)
        candidate.prepare(task)
        assert task.later_road_profiles[0].evidence["planned_time_s"] == 106.
    assert calls == [False, False, True]


def test_only_l3_tapers_the_ramp_speed_for_the_verified_stopping_envelope(monkeypatch):
    import numpy as np
    from aic import l5_settlement
    from aic.l4_turn_profile import L4TurnProfile

    station = np.array([0., 450., 493., 498., 503.])
    speeds = np.array([0.5, 9., 8.2, 5., 1.2])
    path = object()

    def prepare_profiles(*args, **kwargs):
        return {0: Data(path=path, cumulative=station, speed=speeds.copy(), straight_ceiling=9.,
                        evidence={"planned_time_s": 63.}, travel_time=L4TurnProfile.travel_time)}

    monkeypatch.setattr(l5_settlement, "prepare_road_profiles", prepare_profiles)
    task = Data(elements=[Data(name="匝道行驶")])
    for scene in ("lianxu2", "lianxu3"):
        settlement = l5_settlement.LowerLevelSettlement(scene)
        monkeypatch.setattr(settlement.entry, "bind", lambda *args, **kwargs: None)
        settlement.prepare(task)
        settlement.prepare(task)
        profile = task.later_road_profiles[0]
        assert profile.path is path
        if scene == "lianxu3":
            assert profile.straight_ceiling == 4.25
            assert profile.speed[1] == 4.25
            assert 2. < profile.speed[2] < 4.25 and profile.speed[3] == 2.
            assert profile.speed[-1] == 1.2
            assert settlement.evidence["profile_preflight"][0]["planned_time_s"] > 63.
        else:
            assert np.array_equal(profile.speed, speeds)


def test_l3_ramp_meters_the_observed_breakaway_before_the_delayed_torque_peak():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import _L3RampDrive
    from aic.params import SceneParams

    profile = Data(path=RoutePath([(1799., 3.9), (1850., 3.9)]), evidence={}, guard=Data(connections=[]))
    drive = _L3RampDrive(profile, Data(x=1850., y=3.9), SceneParams())
    car = Data(gear=GearMode.DRIVE, throttle=.017, brake=0.)
    msg = Data(main_vehicle=car)
    output = TaskOutput(VehicleControl(gear=GearMode.DRIVE, steering=.12))
    state = VehicleState(1800.748, 3.9, 0., 0., .017, .416, 1.748, 0., 49.252, 3.176)
    drive.launch_pedal = .0169
    drive._launch(msg, state, 4.25, 1. / 30, output)
    assert output.vc.throttle == output.vc.brake == 0.

    car.throttle = 0.
    drive._launch(msg, replace(state, v=.059, a=1.26), 4.25, 1. / 30, output)
    assert output.vc.brake == .024 and output.vc.throttle == 0. and output.vc.steering == .12

    drive._launch(msg, replace(state, v=0., a=0.), 4.25, 1. / 30, output)
    assert output.vc.throttle > 0. and output.vc.brake == 0.


def test_l3_checks_a_path_past_the_stationary_car_before_changing_lanes():
    from metacar import DrivingType, LineType, ObstacleType
    from aic.l5_settlement import _L3ReceivingLaneAlongPath, _l3_change_after_stationary_vehicle

    def points(y):
        return [Data(x=x, y=y, z=0.) for x in range(-10, 61, 2)]

    def border(y, kind):
        return Data(type=kind, path_points=points(y))

    divider = border(2., LineType.DASH_LINE)
    source = Data(id="source", width=4., path_points=points(0.),
                  left_lane_id="receiving", right_lane_id=None,
                  left_border=divider, right_border=border(-2., LineType.SIDE_LINE))
    receiver = Data(id="receiving", width=4., path_points=points(4.),
                    left_lane_id=None, right_lane_id="source",
                    left_border=border(6., LineType.SIDE_LINE), right_border=divider)
    task = Data(static=Data(roads=[Data(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
                                       lanes=[source, receiver], stop_line=[])]))
    obstacle = Data(id=1, type=ObstacleType.CAR, pos_x=14.5, pos_y=4.26, ori_z=0.,
                    vel_x=0., vel_y=0., length=4.8, width=2.16)
    msg = Data(main_vehicle=Data(length=4.814, width=2.18), obstacles=[obstacle])
    ego = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 40., 0.)
    goal = Data(x=40., y=4.)

    path, stationary, merge = _l3_change_after_stationary_vehicle(task, msg, ego, goal)
    assert merge[0] > obstacle.pos_x + 6.
    assert abs(path.point_at(obstacle.pos_x)[1]) < .1
    assert path.pts[-1][0] > goal.x and path.pts[-1][1] == goal.y
    receiving = _L3ReceivingLaneAlongPath(Data(left=True, clear=lambda msg, _: not msg.obstacles), stationary)
    assert receiving.clear(msg, ego)
    obstacle.vel_x = .2
    assert not receiving.clear(msg, ego)
    assert _l3_change_after_stationary_vehicle(task, msg, ego, goal) is None


def test_l3_lane_change_keeps_braking_and_rejects_displacement_before_park(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic import l5_settlement
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive

    settlement = l5_settlement.LowerLevelSettlement("lianxu3")
    path = RoutePath([(0., 0.), (50., 0.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *args: True)
    traffic = Data(clear=lambda *args: False)
    drive = _ElementDrive(Data(path=path), guard, 1., 1., 2., lane_change=traffic)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=2.033))
    state = VehicleState(15., .16, 0., 0., .011, .27, 15., .16, 31., 1.033)

    def wait_for_lane(self, message, st, now):
        self._remember_motion(st, message.scene_status.used_time, now)
        control = VehicleControl(gear=GearMode.DRIVE, brake=.13)
        return TaskOutput(control, note="Waiting for a clear receiving lane"), None

    def activate(self, *args, **kwargs):
        self.active = drive
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE))

    monkeypatch.setattr(_ElementDrive, "step", wait_for_lane)
    monkeypatch.setattr(l5_settlement.L5Settlement, "_activate", activate)
    settlement.index = 0
    settlement._activate(Data(elements=[Data(name="车辆变道")]), msg, state, 1.033, None)
    drive = settlement.active
    out, refused = drive.step(msg, state, 1.033)
    assert refused is None and out.vc.gear == GearMode.DRIVE and out.vc.brake == .13
    msg.scene_status.used_time = 2.066
    echoed = replace(state, sim_t=1.066, v=-.078)
    out, refused = drive.step(msg, echoed, 1.066)
    assert not out.failure and refused is None and out.vc.throttle == 0. and out.vc.brake == .13
    msg.scene_status.used_time = 2.099
    moved = replace(echoed, sim_t=1.099, x=14.95)
    out, refused = drive.step(msg, moved, 1.099)
    assert out.failure and refused is None and out.vc.brake == .13


def test_l3_keeps_park_when_a_receiving_lane_opening_is_transient(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _L3ReceivingLaneStop

    def parent_step(self, msg, st, now):
        self._remember_motion(st, msg.scene_status.used_time, now)
        control = VehicleControl(gear=GearMode.DRIVE, brake=.13)
        note = "Waiting for a clear receiving lane" if self.started else "Await Drive feedback"
        return TaskOutput(control, note=note), None

    monkeypatch.setattr(_ElementDrive, "step", parent_step)
    path = RoutePath([(0., 0.), (50., 0.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *_: True)
    lane_change = Data(clear=lambda msg, st: .66 <= st.sim_t - 10. < .88 or st.sim_t >= 11.10)
    base = _ElementDrive(Data(path=path), guard, 9.96, 9.96, 1.96, lane_change=lane_change)
    base.started = True
    drive = _L3ReceivingLaneStop(base)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=2.))
    stopped = VehicleState(15., .16, 0., 0., 0., 0., 15., .16, 31., 10.)
    assert drive.step(msg, stopped, 10.)[0].vc.gear == GearMode.DRIVE
    for sample in range(1, 9):
        elapsed = sample / 30.
        msg.scene_status.used_time = 2. + elapsed
        out, _ = drive.step(msg, replace(stopped, sim_t=10. + elapsed), 10. + elapsed)
    assert out.vc.gear == GearMode.PARKING
    car.gear, car.brake = GearMode.PARKING, 1.

    for sample in range(9, 66):
        elapsed = sample / 30.
        msg.scene_status.used_time = 2. + elapsed
        out, refusal = drive.step(msg, replace(stopped, sim_t=10. + elapsed), 10. + elapsed)
        assert out.vc.gear == GearMode.PARKING and not out.failure and refusal is None
        if not base.started:
            assert elapsed >= 2.10
            break
    assert not base.started
    elapsed = (sample + 1) / 30.
    msg.scene_status.used_time = 2. + elapsed
    out, _ = drive.step(msg, replace(stopped, sim_t=10. + elapsed), 10. + elapsed)
    assert out.note == "Await Drive feedback"


def test_l3_keeps_the_park_request_pending_across_the_drive_echo(monkeypatch):
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _L3ReceivingLaneStop

    def wait_for_lane(self, msg, st, now):
        self._remember_motion(st, msg.scene_status.used_time, now)
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13),
                          note="Waiting for a clear receiving lane"), None

    monkeypatch.setattr(_ElementDrive, "step", wait_for_lane)
    path = RoutePath([(0., 0.), (50., 0.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *_: True)
    base = _ElementDrive(Data(path=path), guard, 9.96, 9.96, 1.96, lane_change=Data(clear=lambda *_: False))
    drive = _L3ReceivingLaneStop(base)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=2.))
    state = VehicleState(15., .16, 0., 0., .035, 0., 15., .16, 31., 10.)
    assert drive.step(msg, state, 10.)[0].vc.gear == GearMode.DRIVE
    for sample in range(1, 9):
        t = sample / 30.
        msg.scene_status.used_time = 2. + t
        out, _ = drive.step(msg, replace(state, v=0., sim_t=10. + t), 10. + t)
    assert out.vc.gear == GearMode.PARKING
    for sample, speed in enumerate((.062, -.084, .088, -.092), 9):
        t = sample / 30.
        msg.scene_status.used_time = 2. + t
        out, refusal = drive.step(msg, replace(state, x=15.002, v=speed, sim_t=10. + t), 10. + t)
        assert refusal is None and not out.failure and out.vc.gear == GearMode.PARKING
        assert out.vc.throttle == 0. and out.vc.brake == .13
    msg.scene_status.used_time = 2. + 13. / 30.
    out, _ = drive.step(msg, replace(state, x=14.986, v=-.07, sim_t=10. + 13. / 30.), 10. + 13. / 30.)
    assert out.failure and out.vc.throttle == 0.


def test_l3_does_not_request_park_during_the_measured_braking_creep():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _L3ReceivingLaneStop

    path = RoutePath([(0., 0.), (0., 50.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *_: True)
    base = _ElementDrive(Data(path=path), guard, 599.9, 599.9, 34.6)
    drive = _L3ReceivingLaneStop(base)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=34.915))
    origin = VehicleState(0., 15., 1.50, 274.06, .048, .84, 15., 0., 31., 600.219)

    def wait_for_lane(msg, state, now):
        base._remember_motion(state, msg.scene_status.used_time, now)
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13),
                          note="Waiting for a clear receiving lane"), None

    base.step = wait_for_lane
    out, _ = drive.step(msg, origin, origin.sim_t)
    assert out.vc.gear == GearMode.DRIVE and out.vc.brake == .13

    speeds = (.079, .081, .03, *([0.] * 8))
    for i, speed in enumerate(speeds, 1):
        elapsed = i / 30.
        msg.scene_status.used_time = 34.915 + elapsed
        state = replace(origin, y=15. + min(i, 3) * .003, v=speed, a=0., sim_t=origin.sim_t + elapsed)
        out, _ = drive.step(msg, state, state.sim_t)
        assert not out.failure and out.vc.throttle == 0. and out.vc.brake == .13
        if out.vc.gear == GearMode.PARKING:
            assert i >= 10
            break
    assert out.vc.gear == GearMode.PARKING


def test_l3_braked_pose_confirms_standstill_during_alternating_speed_feedback():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _L3ReceivingLaneStop

    path = RoutePath([(2244.866, -190.), (2244.866, -100.)])
    guard = Data(legal_footprint=lambda _: True, can_stop=lambda *_: True)
    base = _ElementDrive(Data(path=path), guard, 591., 591., 21.)
    drive = _L3ReceivingLaneStop(base)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=21.567))
    origin = VehicleState(2244.866, -172.742, 1.523, 272.72, .017, 0., 18., 0., 31., 591.349)

    def wait_for_lane(msg, state, now):
        base._remember_motion(state, msg.scene_status.used_time, now)
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13),
                          note="Waiting for a clear receiving lane"), None

    base.step = wait_for_lane
    assert drive.step(msg, origin, origin.sim_t)[0].vc.gear == GearMode.DRIVE
    for i, speed in enumerate((-.016, .015, .051, -.051, .054, -.067, .065, -.062), 1):
        elapsed = i / 30.
        msg.scene_status.used_time = 21.567 + elapsed
        state = replace(origin, y=origin.y - .001 * (i % 2), v=speed, a=3.9, sim_t=origin.sim_t + elapsed)
        out, _ = drive.step(msg, state, state.sim_t)
        assert not out.failure and out.vc.throttle == 0. and out.vc.brake == .13
        if i < 7:
            assert out.vc.gear == GearMode.DRIVE
        if out.vc.gear == GearMode.PARKING:
            break
    assert out.vc.gear == GearMode.PARKING
    msg.scene_status.used_time += 1. / 30.
    moved = replace(state, y=origin.y - .02, v=-.065, sim_t=state.sim_t + 1. / 30.)
    assert drive.step(msg, moved, moved.sim_t)[0].failure


def test_l3_waits_for_drive_torque_to_subside_before_capturing_the_park_pose():
    from dataclasses import replace
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l4_settlement import _ElementDrive
    from aic.l5_settlement import _L3ReceivingLaneStop

    path = RoutePath([(2244.85, -160.), (2244.85, -200.)])
    base = _ElementDrive(Data(path=path), Data(), 570., 570., 31.)
    candidate = _L3ReceivingLaneStop(base)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.13)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=31.457))
    state = VehicleState(2244.85, -172.896, -1.493, 85.56, .049, 1.14, 12.896, 0., 31.38, 571.107)
    base.step = lambda *args: (
        TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13), note="Waiting for a clear receiving lane"), None)

    out, _ = candidate.step(msg, state, state.sim_t)
    assert out.vc.gear == GearMode.DRIVE and out.vc.brake == .13 and not out.failure
    assert candidate.park_window is None
    decelerating = replace(state, y=-172.913, v=.238, a=-.36, sim_t=571.207)
    assert candidate.step(msg, decelerating, decelerating.sim_t)[0].vc.brake == .13
    assert candidate.park_window is None
    stopped = replace(state, y=-172.928, v=.024, a=-.36, sim_t=571.306)
    out, _ = candidate.step(msg, stopped, stopped.sim_t)
    assert out.vc.gear == GearMode.DRIVE and out.vc.brake == .13 and not out.failure
    assert candidate.park_origin is stopped


def test_l3_following_entry_includes_the_completed_ramp_tail_on_the_same_section():
    import math
    from aic.geometry import RoutePath
    from aic.l5_settlement import _OpeningEntry
    from aic.params import VEH_LEN

    path = RoutePath([(0., 0.), (30., 0.), (90., 0.)])
    ramp = Data(name="匝道行驶", start_point=Data(x=0., y=0.), end_point=Data(x=30., y=0.))
    follow = Data(name="车辆跟随", start_point=Data(x=31., y=0.), end_point=Data(x=90., y=0.))
    task = Data(elements=[ramp, follow], sections=[Data(path=path)], elements_completed=set())
    entry = _OpeningEntry()
    entry.bind(task, following_approach=True)
    assert entry._locate_route(task.sections, follow)[2] == 31.
    task.elements_completed.add(0)
    _, reference, lo, hi = entry._locate_route(task.sections, follow)
    assert reference is path and math.isclose(lo, 30. - VEH_LEN / 2.) and hi == 90.
    assert lo < 29.5 < 31.
    entry.bind(task)
    assert entry._locate_route(task.sections, follow)[2] == 31.


def test_l3_following_retains_confirmed_ramp_response_and_acc_braking(monkeypatch):
    import math
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import LowerLevelSettlement
    from aic.params import SceneParams

    path = RoutePath([(2244.5, -105.), (2244.5, -165.)])
    goal = Data(x=2244.5, y=-165.)
    element = Data(name="车辆跟随")
    task = Data(elements=[element])
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE, brake=0., throttle=.017))
    state = VehicleState(2244.52, -112.28, -math.pi / 2., 90., 1.75, -.07, 7.28, .012, 52.72, 3.347)

    def activate(self, *args, **kwargs):
        controller = self.road_tasks[element.name](path, goal, SceneParams(v_cruise=4.8))
        self.active = Data(controller=controller)
        self.natural_source_gear2 = False
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE))

    monkeypatch.setattr(L5Settlement, "_activate", activate)
    settlement = LowerLevelSettlement("lianxu3")
    settlement.index = 0
    settlement.natural_source_gear2 = True
    settlement._activate(task, msg, state, state.sim_t, None, rolling=True)
    follow = settlement.active.controller
    assert follow.ctrl.lon.mode == "gear2"
    follow.tracker.update = lambda *_: (44.163, 4.8)
    assert follow.step(msg, state, .033).vc.throttle > .03
    follow.tracker.update = lambda *_: (1., 0.)
    out = follow.step(msg, state, .033)
    assert out.vc.brake >= .13 and out.vc.throttle == 0.


def test_l3_lane_change_can_inherit_confirmed_following_response(monkeypatch):
    from metacar import VehicleControl
    from aic.geometry import RoutePath
    from aic.l5_settlement import LowerLevelSettlement
    from aic.params import SceneParams

    following = Data(name="车辆跟随")
    goal = Data(x=2249., y=-204.)
    lane_change = Data(name="车辆变道", end_point=goal)
    task = Data(elements=[following, lane_change], observed_index=1)
    msg = Data(scene_status=Data(sub_scene_name=lane_change.name, end_point=goal))
    state = VehicleState(2244.512, -164.093, -1.57, 90., 1.92, 0., 0., .092, 40., 1.)
    candidate = LowerLevelSettlement("lianxu3")
    drive = candidate.road_tasks[following.name](
        RoutePath([(2244.5, -105.), (2244.5, -165.)]), Data(x=2244.5, y=-165.), SceneParams())
    drive.inherit_upper_response(state.v)
    candidate.active = Data(controller=drive, started=True)
    candidate.index = 0
    captured = []

    def consume_handoff(self, *args, **kwargs):
        captured.append(self.natural_source_gear2)
        self.natural_source_gear2 = False
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE))

    monkeypatch.setattr(L5Settlement, "step", consume_handoff)
    candidate.step(None, task, msg, state, None, now=1., sdk_running=True)
    msg.scene_status.sub_scene_name = following.name
    candidate.step(None, task, msg, state, None, now=1., sdk_running=True)
    drive.ctrl.lon.mode = "gear1"
    msg.scene_status.sub_scene_name = lane_change.name
    candidate.step(None, task, msg, state, None, now=1., sdk_running=True)
    assert captured == [True, False, False]


def test_l3_turn_uses_the_unsigned_crossing_audit_after_the_normal_profile_refuses(monkeypatch):
    from aic import l5_settlement as settlement
    from aic.geometry import RoutePath
    from aic.params import SceneParams

    path = RoutePath([(0., 0.), (38.99, 0.), (90., 0.)])
    turn = Data(name="连续转弯", start_point=Data(x=0., y=0.), end_point=Data(x=90., y=0.))
    task = Data(elements=[turn], sections=[Data(path=path)], static=object(), sp=SceneParams())
    profile = Data(evidence={"planned_time_s": 152.37})
    monkeypatch.setattr(settlement.L5Settlement, "prepare",
                        lambda self, task: setattr(task, "later_road_profiles", {}))

    def unlinked(*args, **kwargs):
        raise ValueError("No mapped lane through the intersection")

    def crossing(static, body, route, state, params):
        assert route.pts == path.pts
        return profile

    monkeypatch.setattr(settlement, "build_road_profile", unlinked)
    monkeypatch.setattr(settlement, "unsigned_profile", crossing)
    l3 = settlement.LowerLevelSettlement("lianxu3")
    l3.prepare(task)
    assert task.later_road_profiles[0] is profile
    assert l3.profile_drivers[turn.name] is settlement.UnsignedJunctionDrive
    settlement.LowerLevelSettlement("lianxu2").prepare(task)
    assert task.later_road_profiles[0] == "No mapped lane through the intersection"


def test_l3_ramp_handoff_can_apply_the_requested_brake_above_the_deadband(monkeypatch):
    from metacar import VehicleControl
    from aic.l5_settlement import LowerLevelSettlement

    def receive(*args, **kwargs):
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.0067), v_target=5.3,
                          note="L4 路口后接收车道")

    monkeypatch.setattr(L5Settlement, "step", receive)
    settlement = LowerLevelSettlement("lianxu3")
    settlement.index = 0
    task = Data(elements=[Data(name="十字路口通行"), Data(name="匝道行驶")])
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE, brake=0.))
    st = VehicleState(1780.4, 3.888, 0., 0., 5.533, .657, 0., 0., 18.6, 445.558)
    out = settlement.step(None, task, msg, st, None, now=st.sim_t, sdk_running=True)
    assert out.vc.throttle == 0. and out.vc.brake == .018
    task.elements[1].name = "车辆直行"
    assert settlement.step(None, task, msg, st, None, now=st.sim_t, sdk_running=True).vc.brake == .0067



def test_l3_junction_exit_does_not_request_the_shift_pulse_before_ramp(monkeypatch):
    from aic.geometry import RoutePath
    from aic.l4_junction_release import _DriveHoldSignal
    from aic.l5_settlement import L5JunctionRelease, LowerLevelSettlement
    from aic.params import SceneParams

    path = RoutePath([(1760., 3.9), (1800., 3.9)])
    static = Data(roads=[], route=[Data(x=1800., y=3.9)])
    target = Data(name="十字路口通行")
    ramp = Data(name="匝道行驶")
    task = Data(elements=[target, ramp])
    status = Data(used_time=131.505, time_limit=200.)
    car = Data(gear=GearMode.DRIVE, brake=0., throttle=.085, length=4.50)
    msg = Data(scene_status=status, main_vehicle=car, obstacles=[])
    state = VehicleState(1770.472, 3.895, 0., 359.90, 3.827, .770, 0., 0., 0., 131.505)

    def activate(settlement, *_args, **_kwargs):
        junction = L5JunctionRelease()
        signal = _DriveHoldSignal(path, static.route[-1], SceneParams(), static=static)
        signal._site = (3., 1)
        signal.rear_clearance = {"phase": "GREEN"}
        signal.cross_permitted = signal.launch.ready = signal.starting = True
        signal.power.regime, signal.power.upshift_cmd = "upshift", .762
        junction.signal = junction.release_task = signal
        junction.crossing_guard = Data(mouth_s=7., first_stop_conflict=lambda *_: None)
        junction.target_index = 0
        junction.drive_ack_at = 1.
        junction.last_state = Data(sim_t=131.471)
        junction._matches = lambda *_: True
        junction._obstacle_message = lambda message, _st: message
        settlement.junction = junction
        return TaskOutput(Data(gear=GearMode.DRIVE))

    monkeypatch.setattr(L5Settlement, "_activate", activate)

    def drive(scene, next_element):
        task.elements[1] = next_element
        settlement = LowerLevelSettlement(scene)
        settlement._activate(task, msg, state, 0., None)
        junction = settlement.junction
        junction._receiving_control = lambda release, local, dt, speed: release._drive(local, dt, speed)
        return junction.step(None, task, msg, state, None, now=0., sdk_running=True)

    l3_ramp = drive("lianxu3", ramp)
    assert l3_ramp.vc.throttle <= .034
    assert l3_ramp.v_target <= 5.2
    assert drive("lianxu3", Data(name="车辆直行")).vc.throttle > .77
    assert drive("lianxu2", ramp).vc.throttle > .77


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
