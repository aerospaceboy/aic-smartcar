import math
from types import SimpleNamespace as Data

from metacar import DrivingType, GearMode, LineType, ObstacleType, VehicleControl

from aic.continuous import ContinuousTask
from aic.controller import VehicleState
from aic.forward_envelope import ForwardEnvelope as LegacyForwardEnvelope
from aic.geometry import RoutePath
from aic.l4_axle_geometry import AxleCenterPath, STEERING_CURVATURE_GAIN
from aic.l4_follow_survey import _FollowEpoch
from aic.l4_forward_envelope import ForwardEnvelope, MarkedLaneChangeEnvelope
from aic.l4_junction_release import _DriveHoldSignal, _L4ApproachSignal, _L4StoppedCameraWitness
from aic.l4_handoff_speed import limit_cruise_overshoot
from aic.l4_roundabout_handoff import L4RoundaboutDrive
from aic.l4_settlement import L4Settlement, _ElementDrive, _LaneChangeTraffic, _stop_conflict
from aic.l4_road_profile import L4RoadProfileDrive, LinkedRoadEnvelope
from aic.l4_skip_policy import decide_skip, Refusal
from aic.params import SceneParams
from aic.signal18_release import StraightCrossingWitness
from aic.parking_parallel import ParallelPastTask
from aic.parking_plan import VehicleFootprint
from aic.tasks import TaskOutput, TurnTask
from aic.launch_stop import HoldStop


def _point(x, y=0):
    return Data(x=x, y=y, z=0)


def _fixture(*, parking_start=61, road_end=60):
    elements = [
        Data(name="十字路口通行", start_point=_point(0), end_point=_point(29)),
        Data(name="匝道行驶", start_point=_point(30), end_point=_point(road_end)),
        Data(name="平行车道泊车", start_point=_point(parking_start), end_point=_point(94)),
    ]
    border = lambda y: Data(type=LineType.SIDE_LINE, path_points=[_point(-5, y), _point(110, y)])
    lane = Data(id="lane", width=5.0, path_points=[_point(-5), _point(110)],
                left_lane_id="", right_lane_id="", left_border=border(2.5), right_border=border(-2.5))
    road = Data(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED, lanes=[lane],
                predecessor_ids=[], successor_ids=[], stop_line=[])
    points = [_point(x) for x in range(101)]
    static = Data(route=points, roads=[road], sub_scenes=elements)
    task = ContinuousTask(RoutePath.from_route(points), elements[0].end_point, SceneParams(), static=static)
    calls = []
    api = Data(skip_level=lambda: calls.append("skip"), retry_level=lambda: calls.append("retry"),
               get_scene_static_data=lambda: static)
    recovery = L4Settlement(0, Refusal.SIGNAL_UNVERIFIED, "Observed signal did not establish permission")

    def step(now, index, raw, x, *, v=0.0, gear=GearMode.PARKING, source=None, send=True, obstacles=(), sim_t=None, brake=1.):
        task.observed_index = task.element_index = index
        element = elements[index]
        car = Data(gear=gear, throttle=0., brake=brake, length=4.814, width=2.18, steering=0.)
        begin = x if source is None else source
        trajectory = [_point(begin + i) for i in range(16)]
        msg = Data(main_vehicle=car, scene_status=Data(used_time=raw, time_limit=200.,
                   sub_scene_name=element.name, end_point=element.end_point),
                   trajectory=trajectory, obstacles=obstacles, traffic_light_groups=[], pose_gnss=_point(x))
        st = VehicleState(x, 0, 0, 0, v, 0, x, 0, abs(element.end_point.x-x), now if sim_t is None else sim_t)
        result = recovery.step(api, task, msg, st, now=now, sdk_running=True)
        if send:
            recovery.record_control_sent()
        return result

    return recovery, task, calls, step


def test_policy_uses_public_evidence_and_preserves_gates():
    context = dict(current=("crossing", (-2617, -889)), successor=("overtake", (-2290, -888)),
                   refusal_reason=Refusal.SIGNAL_UNVERIFIED, used_s=139.401, limit_s=200.0,
                   parked_confirmed=True, next_route_verified=True, is_final=False)
    assert decide_skip(**context) == "skip_current"
    for unsupported in ({"parked_confirmed": False}, {"limit_s": float("inf")}, {"used_s": 196.0},
                        {"next_route_verified": False}, {"successor": context["current"]},
                        {"refusal_reason": "single_frame_conflict"}, {"successor": None}):
        assert decide_skip(**(context | unsupported)) == "hold"
    final = context | {"successor": None, "next_route_verified": False, "is_final": True}
    assert decide_skip(**final) == "hold"
    assert decide_skip(**(final | {"refusal_reason": Refusal.PARKING_FAILED})) == "skip_current"


def _skip_and_reenter(recovery, calls, step):
    for i in range(7):
        assert step(i * .08, 0, 15.0 + i * .08, 10, send=False).vc.throttle == 0
    assert calls == ["skip"]
    assert not step(.56, 1, 0., 10, send=False).failure
    assert recovery.pending.confirmed_at is None
    recovery.record_control_sent()
    assert step(.64, 1, .08, 10).vc.gear == GearMode.PARKING
    assert recovery.pending.confirmed_at is not None
    assert step(.72, 1, .16, 30, v=1.2, source=10).vc.throttle == 0
    for i in range(5):
        assert step(.80 + i * .08, 1, .24 + i * .08, 30, source=10).vc.throttle == 0
    assert recovery.active is None
    for i in range(6):
        assert step(1.20 + i * .08, 1, .64 + i * .08, 30).vc.throttle == 0
    assert recovery.active is not None
    assert recovery.evidence["entries"][0]["index"] == 2
    assert calls == ["skip"]


def test_full_local_protocol_reaches_later_controller_and_final_platform_end(monkeypatch):
    recovery, task, calls, step = _fixture()
    _skip_and_reenter(recovery, calls, step)
    assert step(1.68, 1, 1.12, 30).vc.gear == GearMode.DRIVE
    for i in range(121):
        now = 1.76 + i * .08
        output = step(now, 1, now - .56, 30 + i * .25, gear=GearMode.DRIVE, v=1.5 if i else 0.0)
        assert not output.failure and not output.done
    assert recovery.active.started
    assert step(now + .08, 2, 0, 60, v=1.0, gear=GearMode.DRIVE).vc.throttle == 0
    for i in range(6):
        out = step(now + .16 + i * .08, 2, .08 + i * .08, 61)
        assert out.vc.throttle == 0
    assert recovery.active is not None and recovery.evidence["entries"][-1]["index"] == 3
    monkeypatch.setattr(ParallelPastTask, "step",
                        lambda *_: TaskOutput(VehicleControl(gear=GearMode.PARKING), failure="No safe parking arc"))
    for i in range(11):
        out = step(now + .64 + i * .08, 2, .56 + i * .08, 61)
        assert out.vc.throttle == 0 and not out.done
        if len(calls) == 2:
            break
    assert calls == ["skip", "skip"]
    assert recovery.evidence["terminal_skip_frame_send_completed"]
    assert recovery.evidence["state"] != "terminal_platform_end_observed"
    delay = step(now + .64 + i * .08 + 4.5, 2, .56 + i * .08 + 4.5, 61)
    assert not delay.failure and delay.vc.gear == GearMode.PARKING and calls == ["skip", "skip"]
    recovery.record_stream_end("platform_end")
    assert recovery.evidence["state"] == "terminal_platform_end_observed"
    assert recovery.evidence["official_score"] is None and 0 not in task.elements_completed


def test_projected_cut_in_brakes_without_becoming_skip_evidence():
    recovery, _, calls, step = _fixture()
    _skip_and_reenter(recovery, calls, step)
    step(1.68, 1, 1.12, 30)
    step(1.76, 1, 1.20, 30, gear=GearMode.DRIVE)
    obj = Data(type=ObstacleType.CAR, pos_x=35., pos_y=1.8, vel_x=0., vel_y=-2.,
               ori_z=0., length=4.814, width=2.18)
    out = step(1.84, 1, 1.28, 30.16, v=1.6, gear=GearMode.DRIVE, obstacles=[obj])
    assert out.vc.brake > 0 and out.vc.throttle == 0
    assert recovery.refusal is None and calls == ["skip"]


def test_natural_advance_with_persistent_old_pose_retries_once():
    recovery, _, calls, step = _fixture(parking_start=75)
    _skip_and_reenter(recovery, calls, step)
    step(1.68, 1, 1.12, 30)
    for i in range(121):
        now = 1.76 + i * .08
        step(now, 1, now - .56, 30 + i * .25, gear=GearMode.DRIVE, v=1.5 if i else 0.0)
    for i in range(16):
        t = now + .08 + i * .08
        out = step(t, 2, i * .08, 60, source=60)
        assert out.vc.throttle == 0
    assert calls == ["skip", "retry"]
    assert recovery.pending.evidence["state"] == "waiting_for_retry_evidence"
    for i in range(6):
        out = step(t + .08 + i * .08, 2, .08 * i, 75)
        assert out.vc.throttle == 0
    assert calls == ["skip", "retry"]
    assert recovery.active is not None and recovery.evidence["entries"][-1]["index"] == 3



def test_stationary_refusal_does_not_unlock_an_unverified_trajectory():
    recovery, _, calls, step = _fixture()
    for i in range(7):
        step(i * .08, 0, 15.0 + i * .08, 10)
    assert calls == ["skip"]
    step(.56, 1, 0., 10)
    for i in range(1, 59):
        out = step(.56 + i * .08, 1, i * .08, 30., source=10)
        assert out.vc.throttle == 0
        if len(calls) == 2:
            break
    assert calls == ["skip", "skip"]
    assert recovery.active is None
    assert recovery.evidence["stationary_refusals"][0]["element"] == 2


def test_short_element_accepts_only_a_preview_on_the_connected_successor():
    recovery, _, calls, step = _fixture(road_end=42, parking_start=43)
    _skip_and_reenter(recovery, calls, step)
    assert calls == ["skip"]

    recovery, _, calls, step = _fixture(road_end=42, parking_start=47)
    for i in range(7):
        step(i * .08, 0, 15.0 + i * .08, 10)
    step(.56, 1, 0., 10)
    for i in range(1, 18):
        out = step(.56 + i * .08, 1, i * .08, 30.)
        assert out.vc.throttle == 0
    assert recovery.active is None and calls == ["skip"]


def test_lane_change_braking_rollout_covers_only_the_verified_dashed_seam():
    def border(y, kind):
        return Data(type=kind, path_points=[_point(0, y), _point(35, y)])

    main = Data(id="main", width=3.8, path_points=[_point(0), _point(35)],
                left_lane_id="target", right_lane_id="", left_border=border(1.94, LineType.DASH_LINE),
                right_border=border(-2., LineType.SIDE_LINE))
    target = Data(id="target", width=3.8, path_points=[_point(0, 3.9), _point(35, 3.9)],
                  left_lane_id="", right_lane_id="main", right_border=border(1.96, LineType.DASH_LINE),
                  left_border=border(5.9, LineType.MIDDLE_LINE))
    static = Data(roads=[Data(id="road", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
                             lanes=[main, target], stop_line=[])])
    st = VehicleState(17., 1.95, 0., 0., .35, 0., 17., 0., 18., 0.)
    path = RoutePath([(0., 1.95), (35., 1.95)])
    body = VehicleFootprint(4.814, 2.18)
    msg = Data(obstacles=[])
    assert not ForwardEnvelope(static, body).can_stop(msg, st, path, st.v)
    guard = MarkedLaneChangeEnvelope(static, body, ("road", "main"), ("road", "target"))
    assert guard.can_stop(msg, st, path, st.v)
    start = guard.route_pose(RoutePath([(0., 0.), (35., 0.)]), st, 10.)
    end = guard.route_pose(RoutePath([(0., 3.9), (35., 3.9)]), st, 25.)
    receiving = _LaneChangeTraffic(static, guard, start, end, ("road", "target"), SceneParams())
    assert receiving.left and receiving.clear(msg, st)
    target.right_border.type = LineType.SOLID_LINE
    guard = MarkedLaneChangeEnvelope(static, body, ("road", "main"), ("road", "target"))
    assert not guard.can_stop(msg, st, path, st.v)


def test_road_profile_corridor_requires_a_reciprocally_published_connection():
    def road(name, a, b, predecessors, successors):
        def border(y):
            return Data(type=LineType.SIDE_LINE, path_points=[_point(a, y), _point(b, y)])

        lane = Data(id=name, width=4., path_points=[_point(a), _point(b)],
                    left_border=border(2.), right_border=border(-2.))
        return Data(id=name, driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED, lanes=[lane], stop_line=[],
                    predecessor_ids=predecessors, successor_ids=successors)

    path = RoutePath([(0., 0.), (20., 0.), (30., 0.), (50., 0.)])
    st = VehicleState(25., 0., 0., 0., 1., 0., 25., 0., 25., 0.)
    static = Data(roads=[road("incoming", 0., 20., [], ["outgoing"]),
                         road("outgoing", 30., 50., ["incoming"], [])])
    body = VehicleFootprint(4.814, 2.18)
    msg = Data(obstacles=[])
    guard = LinkedRoadEnvelope(static, body, path, st)
    assert guard.can_stop(msg, st, path, st.v)
    static.roads[1].predecessor_ids.clear()
    guard = LinkedRoadEnvelope(static, body, path, st)
    assert not guard.can_stop(msg, st, path, st.v)


def test_position_discontinuity_brakes_before_a_stationary_refusal():
    recovery, _, calls, step = _fixture()
    _skip_and_reenter(recovery, calls, step)
    step(1.68, 1, 1.12, 30)
    step(1.76, 1, 1.20, 30, gear=GearMode.DRIVE)
    out = step(2.04, 1, 1.28, 30.40, gear=GearMode.DRIVE, v=1.8, sim_t=1.84)
    assert out.vc.throttle == 0 and out.vc.brake >= .13
    assert recovery.refusal[0] is Refusal.ROUTE_UNVERIFIED
    assert calls == ["skip"]


def test_axle_path_projects_the_center_but_exposes_body_heading_along_both_bends():
    points = [(i * .25, 4 * math.sin(i * .25 / 4.)) for i in range(101)]
    path = AxleCenterPath(points)
    plain = RoutePath(points)
    for point in ((6.5, 4.1), (19., -3.8)):
        station, error, tangent = path.project(*point)
        assert math.dist((station, error, tangent), plain.project(*point)) < 1e-9
        assert math.dist(path.point_at(station), plain.point_at(station)) < 1e-9
        assert abs(path.vehicle_heading_at(station) - tangent) > math.radians(10)


def test_legal_tracking_stop_waits_for_stationary_clearance_before_refusing():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (90., 0.)])
    seed = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 90., 0.)
    guard = LinkedRoadEnvelope(task.static, VehicleFootprint(4.814, 2.18), path, seed)
    profile = Data(path=path, guard=guard, evidence={})
    controller = L4RoadProfileDrive(profile, _point(90), SceneParams())
    drive = _ElementDrive(controller, guard, 1., 1., 1.)
    drive.started = True
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.04, length=4.814, width=2.18, steering=.12)
    msg = Data(main_vehicle=car, scene_status=Data(used_time=1.033, time_limit=200.), obstacles=[])
    pose = VehicleState(30., 0., math.radians(12.4), 0., 2., 0., 30., 0., 60., 1.033)
    out, refusal = drive.step(msg, pose, 1.033)
    assert refusal is None and not out.failure and 0. < out.vc.brake <= .038 and out.vc.steering == car.steering
    msg.scene_status.used_time = 1.066
    pose.sim_t = 1.066
    pose.v = 0.
    out, refusal = drive.step(msg, pose, 1.066)
    assert refusal is Refusal.ROUTE_UNVERIFIED and not out.failure and out.vc.throttle == 0.


def test_live_rolling_entry_seeds_longitudinal_and_steering_only_on_a_clear_path():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (90., 0.)])
    pose = VehicleState(30., 0., 0., 0., 9.661, 0., 30., 0., 60., 1.)
    guard = LinkedRoadEnvelope(task.static, VehicleFootprint(4.814, 2.18), path, pose)
    controller = L4RoadProfileDrive(Data(path=path, guard=guard, evidence={}), _point(90), SceneParams())
    drive = _ElementDrive(controller, guard, 1., 1., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=.01, brake=0., steering=-.12)
    hazard = Data(id="blocker", type=ObstacleType.CAR, length=4., width=1.8, pos_x=34.9, pos_y=0.,
                  vel_x=0., vel_y=0., ori_z=0.)
    assert not drive.arm_rolling(Data(main_vehicle=car, obstacles=[hazard]), pose, 1.)
    assert not drive.started
    sign = Data(type=ObstacleType.SPEED_LIMIT_SIGN, extra_info="SpeedLimit | 30")
    assert not drive.arm_rolling(Data(main_vehicle=car, obstacles=[sign]), pose, 1.)
    assert drive.arm_rolling(Data(main_vehicle=car, obstacles=[]), pose, 1.)
    assert drive.started and controller.launch_complete
    assert controller.ctrl.lon.v_ref_lim == pose.v and controller.last_steering == car.steering


def test_roundabout_connector_builds_torque_only_after_failed_breakaway():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (90., 0.)])
    pose = VehicleState(30., 0., 0., 0., 0., 0., 30., 0., 60., 1.)
    guard = LinkedRoadEnvelope(task.static, VehicleFootprint(4.814, 2.18), path, pose)
    control = L4RoundaboutDrive(Data(path=path, guard=guard, evidence={}, straight_ceiling=5.3),
                               _point(90), SceneParams())
    msg = Data(main_vehicle=Data(gear=GearMode.DRIVE, brake=0., throttle=.01, steering=0.))
    for frame in range(46):
        pose.sim_t = 1. + frame / 30
        output = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.0098, steering=.5), v_target=1.15)
        control._meter_connector_departure(msg, pose, 1 / 30, output)
    assert .0098 < output.vc.throttle <= .024 and abs(output.vc.steering) <= .26
    pose.a = 1.4
    control._meter_connector_departure(msg, pose, 1 / 30, output)
    assert output.vc.throttle == 0.


def test_protected_l4_signal_wait_holds_drive_with_zero_throttle():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (55., 0.)])
    signal = _DriveHoldSignal(path, _point(55), SceneParams(), static=task.static)
    signal.body = Data(gear=GearMode.DRIVE)
    pose = VehicleState(30., 0., 0., 0., 0., 0., 30., 0., 25., 1.)
    output = signal._wait(pose, 1 / 30)
    assert output.vc.gear == GearMode.DRIVE and .06 <= output.vc.brake <= .1 and output.vc.throttle == 0.


def test_roundabout_stop_sweep_uses_the_observed_steering_arc():
    angles = [i * .015 for i in range(155)]

    def points(radius):
        return [_point(radius * math.cos(a), radius * math.sin(a)) for a in angles]

    def border(radius):
        return Data(type=LineType.SIDE_LINE, path_points=points(radius))

    lane = Data(id="ring", width=3.6, path_points=points(16.), left_border=border(14.2), right_border=border(17.8))
    static = Data(roads=[Data(id="ring", driving_type=DrivingType.MOTOR_VEHICLE_ALLOWED,
                             lanes=[lane], stop_line=[])])
    path = AxleCenterPath([(p.x, p.y) for p in lane.path_points])
    guard = ForwardEnvelope(static, VehicleFootprint(4.814, 2.18))
    station = 15.
    x, y = path.point_at(station)
    st = VehicleState(x, y, path.vehicle_heading_at(station), 0., 4.8, 0., station, 0., 30., 0.)
    steering = path.braking_curvature_at(station) / STEERING_CURVATURE_GAIN
    empty = Data(obstacles=[])
    assert guard.first_stop_conflict(empty, st, path, st.v)["rollout"] == "measured_heading"
    assert guard.first_stop_conflict(empty, st, path, st.v, steering=steering) is None
    assert guard.first_stop_conflict(empty, st, path, st.v, steering=math.copysign(1., -steering))["rollout"] == "held_steering_arc"


def test_l4_junction_releases_a_temporary_hold_when_its_lane_is_clear():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (55., 0.)])
    signal = _L4ApproachSignal(path, _point(55), SceneParams(), static=task.static)
    signal._site = (48., "road")
    signal._site_checked = True
    signal.hold = HoldStop(hold_sec=5.)
    signal.ctrl.lon._launched = True
    car = Data(gear=GearMode.DRIVE, length=4.814, width=2.18)
    near_neighbor = Data(type=ObstacleType.CAR, pos_x=37., pos_y=1.83, vel_x=0., vel_y=0., length=4., width=1.81)
    msg = Data(main_vehicle=car, pose_gnss=Data(pos_x=30., pos_y=0.), obstacles=[near_neighbor], traffic_light_groups=[])
    pose = VehicleState(30., 0., 0., 0., 0., 0., 30., 0., 25., 1.)
    assert signal._approach_leader(msg, pose) is None
    signal.step(msg, pose, 1 / 30)
    assert signal.hold is None and signal.target_s > pose.s + 10. and not signal.ctrl.lon._launched
    near_neighbor.pos_y = .20
    assert signal._approach_leader(msg, pose)[2] is near_neighbor


def test_l4_approach_brake_uses_measured_stopping_travel_for_the_queue():
    body = VehicleFootprint(4.814, 2.18)
    vehicle = Data(id=-344300, track=1, offset=.37, half_width=.905, half_length=2.,
                   lateral_speed=0., speed=0., gap=47.67)
    check = _FollowEpoch._approach_braking_conflicts
    assert not check([vehicle], 0., 8.952, body)
    assert not check([vehicle], 0., 0., body)
    vehicle.gap = 18.
    assert check([vehicle], 0., 8.952, body) == [(-344300, 1)]
    vehicle.offset = 4.03
    assert not check([vehicle], 0., 8.952, body)


def test_l4_handoff_retries_when_prefix_arrives_on_second_frame():
    recovery, _, _, step = _fixture()
    recovery.index, recovery.refusal = 1, None
    recovery.natural_source_pose = (30., 0.)
    early = step(1., 1, .033, 30.5, v=5., gear=GearMode.DRIVE, source=4., brake=0.)
    assert early.vc.gear == GearMode.DRIVE and early.vc.throttle == early.vc.brake == 0.
    assert recovery.active is None
    late = step(1.066, 1, .099, 30.83, v=5., gear=GearMode.DRIVE, brake=0.)
    assert late.vc.gear == GearMode.DRIVE and recovery.active.started
    assert recovery.evidence["entries"][-1]["rolling"]


def test_follow_archive_peak_requests_only_ramped_service_brake():
    pose = VehicleState(30., 0., 0., 0., 9.661, .20, 30., 0., 60., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=.013, brake=0.)
    command = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.05), v_target=8.4)
    limit_cruise_overshoot(command, pose, car, 1 / 30)
    assert command.vc.gear == GearMode.DRIVE and command.vc.throttle == 0.
    assert 0. < command.vc.brake <= .007


def test_two_frame_sdk_delay_resumes_after_cumulative_travel_matches():
    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (90., 0.)])
    pose = VehicleState(30., 0., 0., 0., 10., 0., 30., 0., 60., 1.)
    guard = ForwardEnvelope(task.static, VehicleFootprint(4.814, 2.18))
    controller = TurnTask(path, _point(90), SceneParams())
    drive = _ElementDrive(controller, guard, 1., 1., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=0., steering=0., length=4.814, width=2.18)
    msg = Data(main_vehicle=car, obstacles=[], scene_status=Data(used_time=1., time_limit=200.))
    assert drive.arm_rolling(msg, pose, 1.)
    first = VehicleState(30.96, 0., 0., 0., 10., 0., 30.96, 0., 59.04, 1.066)
    msg.scene_status.used_time = 1.066
    output, refusal = drive.step(msg, first, 1.11)
    assert output.vc.throttle == 0. and not output.failure and refusal is None
    assert drive.position_timing is not None
    second = VehicleState(31.32, 0., 0., 0., 10., 0., 31.32, 0., 58.68, 1.132)
    msg.scene_status.used_time = 1.132
    output, refusal = drive.step(msg, second, 1.18)
    assert drive.position_timing is None
    assert drive.pose_timing_evidence[0]["recovered_t"] == 1.132
    assert not output.failure and refusal is None

def test_l4_camera_uses_held_position_to_tolerate_zero_speed_jitter(monkeypatch):
    observed = []
    monkeypatch.setattr(StraightCrossingWitness, "observe", lambda self, msg, st, *args: observed.append(st.v))
    witness = _L4StoppedCameraWitness()
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=.065)
    msg = Data(main_vehicle=car)
    for i in range(20):
        st = VehicleState(30. + i * .0001, 0., 0., 0., (-1)**i * .044, 2., 30., 0., 60., i / 30.)
        witness.observe(msg, st, (), None, None, (), (), (), 0.)
    assert witness.stopped_under_brake and observed[-1] == 0.
    assert st.v == -.044
    st.x += .040
    st.sim_t += 1. / 30
    witness.observe(msg, st, (), None, None, (), (), (), 0.)
    assert not witness.stopped_under_brake and observed[-1] == -.044


def test_l5_slope_backlogged_pose_requires_immediate_clock_confirmation():
    from dataclasses import replace
    from aic.l5_settlement import _SlopeReceiveDrive

    _, task, _, _ = _fixture()
    path = RoutePath([(0., 0.), (90., 0.)])
    start = VehicleState(30., 0., 0., 0., 4.783, 0., 30., 0., 60., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=.02, brake=0., steering=0., length=4.814, width=2.18)
    for next_dt, next_dx, lateral, recovered in ((.100, .162, 0., True), (.034, .162, 0., False),
                                                  (.100, .162, .22, False)):
        guard = ForwardEnvelope(task.static, VehicleFootprint(car.length, car.width))
        drive = _SlopeReceiveDrive(TurnTask(path, _point(90), SceneParams()), guard, 1., 1., 1.)
        msg = Data(main_vehicle=car, obstacles=[], scene_status=Data(used_time=1., time_limit=200.))
        assert drive.arm_rolling(msg, start, 1.)
        previous = replace(start, x=30.16, sim_t=1.036)
        msg.scene_status.used_time = previous.sim_t
        drive.step(msg, previous, 1.766)
        late = replace(previous, x=previous.x + .478, y=lateral, sim_t=1.070)
        msg.scene_status.used_time = late.sim_t
        out, _ = drive.step(msg, late, 1.776)
        assert out.vc.throttle == 0 and out.vc.brake >= .13
        if lateral:
            assert out.failure and drive.position_timing is None
            continue
        assert not out.failure and drive.position_timing is not None
        assert drive.position_timing.prior["receive_gap_s"] == .010
        following = replace(late, x=late.x + next_dx, sim_t=late.sim_t + next_dt)
        msg.scene_status.used_time = following.sim_t
        out, _ = drive.step(msg, following, 1.82)
        assert (not out.failure and drive.position_timing is None) == recovered
        if not recovered:
            assert out.failure and out.vc.throttle == 0 and out.vc.brake >= .13

def test_l4_stop_conflict_keeps_the_legacy_overtake_envelope_contract():
    _, task, _, _ = _fixture()
    route = RoutePath([(0., 0.), (99., 0.)])
    pose = VehicleState(30., 0., 0., 0., 6.103, 0., 30., 0., 69., 1.)
    guard = LegacyForwardEnvelope(task.static, VehicleFootprint(4.814, 2.18))
    assert _stop_conflict(guard, Data(obstacles=[]), pose, route, pose.v, steering=0.) is None


def test_l4_parking_road_approach_can_arm_above_its_target():
    _, task, _, _ = _fixture()
    route = RoutePath([(0., 0.), (99., 0.)])
    pose = VehicleState(30., 0., 0., 0., 4.8, 0., 30., 0., 69., 1.)
    controller = ParallelPastTask(route, _point(99), SceneParams(v_cruise=2.5), static=task.static)
    guard = ForwardEnvelope(task.static, VehicleFootprint(4.814, 2.18))
    drive = _ElementDrive(controller, guard, 1., 1., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=0., steering=0.)
    assert drive.arm_rolling(Data(main_vehicle=car, obstacles=[]), pose, 1.)
    assert controller.ctrl.lon.v_ref_lim == 4.8


def test_l4_emergency_stop_recovers_from_gear2_stall():
    from aic.l4_settlement import _L4EmergencyStopDrive

    route = RoutePath([(0., 0.), (80., 0.)])
    controller = _L4EmergencyStopDrive(route, _point(80), SceneParams(v_cruise=4.8))
    controller.ctrl.lon._launched = True
    car = Data(gear=GearMode.DRIVE, throttle=.017, brake=0.)
    for i in range(18):
        msg = Data(main_vehicle=car, obstacles=[], scene_status=Data(used_time=i / 30.))
        st = VehicleState(10., 0., 0., 0., 0., 0., 10., 0., 70., i / 30.)
        out = controller.step(msg, st, 1. / 30)
    assert controller.ctrl.lon.mode == "gear2"
    assert out.vc.throttle > .035


def test_l4_cutout_brakes_safely_on_12_deg_yaw_guard():
    from aic.l4_settlement import _ContinuousLaneChangeDrive

    _, task, _, _ = _fixture()
    route = RoutePath([(0., 0.), (40., 0.)])
    controller = _ContinuousLaneChangeDrive(route, _point(40), SceneParams(v_cruise=3.2))
    guard = ForwardEnvelope(task.static, VehicleFootprint(4.814, 2.18))
    drive = _ElementDrive(controller, guard, 1., 1., 1.)
    car = Data(gear=GearMode.DRIVE, throttle=0., brake=0., steering=0., length=4.814, width=2.18)
    drive.started = True
    drive.last_position = (13.34, -.205)
    drive.last_motion = VehicleState(13.34, -.205, math.radians(-12.25), 0., 2.78, 0., 13.34, -.205, 26., 1.)
    drive.last_frame_wall = 1.0
    pose = VehicleState(13.43, -.205, math.radians(-12.25), 0., 2.78, 0., 13.43, -.205, 26., 1. + 1. / 30)
    out, refusal = drive.step(Data(main_vehicle=car, obstacles=[], scene_status=Data(used_time=1. + 1. / 30)), pose, 1. + 1. / 30)
    assert refusal is None and not out.failure and out.vc.brake > 0.


def test_l4_overtake_accepts_compact_group_pass_before_road_end():
    from aic.l4_overtake_handoff import L4DynamicOvertake

    _, task, _, _ = _fixture()
    route = RoutePath([(0., 0.), (335.8, 0.)])
    ov = L4DynamicOvertake(route, _point(325.), SceneParams(v_cruise=8.7), static=task.static)
    ov.centers = (0., 3.5)
    ov.widths = (3.5, 3.5)
    ov.lane_ids = ("28", "29")
    ov.home = 0.
    ov.finish = 327.7
    ov.yaw = 0.
    ov.edges = (-1.75, 5.25)
    ov.road_end = 335.8
    ov.guard = Data(body=VehicleFootprint(4.814, 2.18))
    ov.static_clear = lambda r, st, s, e: r.end <= 335.8
    s0 = 250.
    st = VehicleState(s0, 0., 0., 0., 7., 0., s0, 0., 75., 10.)
    t2 = Data(id=-1, track=2, gap=282.8 - s0, offset=.29, speed=0., lateral_speed=0., half_length=2., half_width=.91, vehicle=True, length=4.)
    t4 = Data(id=-2, track=4, gap=307.8 - s0, offset=.28, speed=0., lateral_speed=0., half_length=2., half_width=.91, vehicle=True, length=4.)
    t3 = Data(id=-3, track=3, gap=297.8 - s0, offset=-3.72, speed=0., lateral_speed=0., half_length=2., half_width=.91, vehicle=True, length=4.)
    assert any(ov.search(st, s0, 0., [t2, t4, t3], t2, 8.7) for _ in range(8))
    assert ov.window_events[-1]["cause"] in {"clear_behind_group", "between_group"}


def test_l4_pass_recovers_implausible_new_track_speed_from_three_public_positions():
    from aic.l4_overtake_handoff import L4DynamicOvertake

    _, task, _, _ = _fixture()
    trial = L4DynamicOvertake(RoutePath([(0., 0.), (100., 0.)]), _point(100), SceneParams(), static=task.static)
    obj = Data(id=1, type=ObstacleType.CAR, pos_x=55., pos_y=0., vel_x=2099., vel_y=0.,
               ori_z=0., length=4., width=1.81)
    observed = []
    for elapsed in (0., .034, .068):
        obj.pos_x = 55. + 4. * elapsed
        packets = trial._traffic(Data(obstacles=[obj]), 0., elapsed)
        observed.append(packets[0])
        assert packets[0].gap >= 55.
    assert observed[0].track == observed[-1].track
    assert abs(observed[-1].speed - 4.) < .01

    # A new body under the same SDK ID must earn its own motion estimate.
    obj.pos_y = 4.
    unmatched = trial._traffic(Data(obstacles=[obj]), 0., .10)[0]
    assert unmatched.track != observed[-1].track
    assert abs(unmatched.speed) > 40.


def test_l4_junction_approach_holds_drive_brake_and_caches_far_obstacles():
    from aic.l4_junction_release import L4JunctionRelease
    from aic.path_tools import AdaptivePurePursuit, PathTools

    junction = L4JunctionRelease()
    path = RoutePath([(0., 0.), (300., 0.)])
    junction.signal = Data(path=path, _site=(260., "r0"), sp=SceneParams())
    junction.release_task = Data(_site=(260., "r0"), limit=5.3)
    junction.drive_ack_at = 1.0
    junction.body = VehicleFootprint(4.814, 2.18)
    junction.approach_geometry = PathTools(path, 5)
    junction.approach_pp = AdaptivePurePursuit()
    junction.last_state = VehicleState(40., 0.25, 0., 0., 8.5, 0., 40., 0.25, 220., 10.0)
    junction.last_clock = 10.0
    junction._matches = lambda el, status: True
    junction.marking = Data(stopping_envelope_safe=lambda *a, **kw: False)
    far_cone = Data(pos_x=50., pos_y=-6.2, ori_z=0., length=.26, width=.26, type=Data(name="STATIC"))
    msg = Data(sim_time=10.033, obstacles=[far_cone],
               main_vehicle=Data(gear=GearMode.DRIVE, throttle=0., brake=0., steering=0., length=4.814, width=2.18),
               scene_status=Data(used_time=10.033, time_limit=200.))
    st = VehicleState(40.3, 0.25, 0., 0., 8.7, 0., 40.3, 0.25, 219.7, 10.033)
    out = junction.step(None, Data(elements=[Data()]), msg, st, None, now=10.033, sdk_running=True)
    assert not out.failure and out.vc.gear == GearMode.DRIVE and out.vc.brake > 0.
    assert out.vc.steering > 0.  # e=+0.25 on eastbound path requires right (+steer) correction
    assert junction._envelope_cache is not None
    # Off-lane cone at lat=6.2m is filtered out; cached result returns False without re-sweeping
    assert junction._stopping_envelope_clear(msg, st, (st.x, st.y, st.yaw)) is False
    # Verify off-lane filtering passes empty obstacles when marking is safe
    junction.marking = Data(stopping_envelope_safe=lambda *a, **kw: True)
    junction.sweep = Data(_straight_path=lambda *a: None, path_collision_free=lambda *a, **kw: (True, None), min_clearance=.3)
    junction._envelope_cache = None
    assert junction._stopping_envelope_clear(msg, st, (st.x, st.y, st.yaw)) is True
