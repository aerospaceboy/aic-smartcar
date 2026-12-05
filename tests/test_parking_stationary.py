import math
from types import SimpleNamespace as Data

from metacar import GearMode, ObstacleType

from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.parking_maneuver import (
    MarkingPastParkingManeuver, MarkingStationaryParkingManeuver, ParkingManeuver, StationaryParkingManeuver,
)
from aic.parking_plan import PathSegment
from aic.tasks import MarkingStationaryParkTask, ParkTask, StationaryAuditParkTask, build_task


def _message(gear, throttle=0.0, brake=0.0):
    return Data(main_vehicle=Data(length=4.814, width=2.18, gear=gear, throttle=throttle, brake=brake),
                obstacles=[Data(type=ObstacleType.PARKING_SLOT, length=5.5, width=2.5,
                                pos_x=0, pos_y=0, ori_z=0)])


def _state(t, distance, speed):
    return Data(x=distance, y=0.0, yaw=0.0, v=speed, a=0.0, sim_t=t, d_goal=distance)


def test_checked_staging_only_joins_a_same_direction_forward_leg():
    from aic.parking_maneuver import CheckedLeadParking
    from aic.parking_plan import Slot

    for endpoint, expected in [((8., 0., 0.), 1), ((1., 0., 0.), 0)]:
        m = CheckedLeadParking()
        m.stationary = {"checked_lead_m": 4.0}
        m.slot = Slot(0., 0., 0., 5.5, 2.5)
        joint = (4., 0., 0.)
        m.plan = (m.planner._straight_path((0., 0., 0.), joint)
                  + m.planner._straight_path(joint, endpoint))
        m.endpoint = endpoint
        m._sample_plan()
        vc, _ = m.step(_message(GearMode.DRIVE), _state(1, 3.92 + m.axle_offset, .4),
                       .033, Data(x=0, y=0))
        assert m.index == expected
        assert vc.gear == GearMode.DRIVE
        if not expected:
            assert vc.brake > 0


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


def test_stationary_gear_interlock_waits_real_time_while_queued_frames_advance(monkeypatch):
    clock = Data(now=5.0)
    monkeypatch.setattr("aic.parking_maneuver.time", Data(monotonic=lambda: clock.now))
    maneuver = StationaryParkingManeuver()
    for frame in range(26):
        clock.now = 5.0 + frame * 0.0013
        handshaking = maneuver._gear_interlock(GearMode.DRIVE, GearMode.PARKING, 0.0, 0.033)
        assert handshaking.gear == GearMode.DRIVE and handshaking.throttle == 0 and handshaking.brake == 0.06
    assert maneuver.gear_wait > 0.8 and not maneuver.failure
    assert maneuver._gear_interlock(GearMode.DRIVE, GearMode.DRIVE, 0.0, 0.033) is None
    assert maneuver.acceptance["last_gear_feedback_wait"]["confirmed"]

    # A genuine failure still reaches the stop path, without sending throttle.
    maneuver._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.033)
    clock.now += 0.81
    assert maneuver._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.30).brake > 0
    assert not maneuver.failure
    late = maneuver._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.51)
    assert late.throttle == 0 and maneuver.failure


def test_legacy_gear_audit_keeps_simulation_time_timeout():
    legacy = ParkingManeuver(audit_variant=True)
    legacy._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.4)
    legacy._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.4)
    legacy._gear_interlock(GearMode.REVERSE, GearMode.PARKING, 0.0, 0.4)
    assert legacy.failure == "gear feedback not confirmed: REVERSE"


def test_sideways_park_stop_budget_projects_motion_and_checks_current_markings():
    scene = Data(sub_scenes=[Data(name="垂直车道泊车")])
    path = RoutePath([(15, 0), (0, 0)])
    goal = Data(x=-6.0, y=0.0)
    task = build_task("park-marking-stationary", path, goal, SceneParams(), static=scene)
    assert isinstance(task, MarkingStationaryParkTask)
    maneuver = task.maneuver
    pose = 0.0, 7.0, -math.pi / 2
    assert math.isclose(maneuver._staging_distance(pose, goal, math.hypot(6, 7), 1.0), math.hypot(6, 6))
    maneuver.marking = Data(stopping_envelope_safe=lambda *args, **kwargs: False, evidence={})
    command, done = maneuver.step(_message(GearMode.DRIVE), _state(1, 15, 0.5), 0.033, goal)
    assert command.throttle == 0 and command.brake > 0 and not done
    assert maneuver.marking.evidence["first_stop"]["on_approach"]
    assert "标线范围" in maneuver.failure and maneuver.stationary is None


def test_new_marking_candidate_brakes_if_vehicle_leaves_checked_arc():
    maneuver = MarkingStationaryParkingManeuver()
    start, end = (0.0, 0.0, 0.0), (10.0, 0.0, 0.0)
    line = PathSegment("D", math.inf, 10.0, start, end, 0.0)
    maneuver.samples = [[(0.0, start)]]
    command, _ = maneuver._track(_state(1, 0, 0.5), line, (0.0, 0.45, 0.0))
    assert command.throttle == 0 and command.brake > 0
    assert maneuver.acceptance["tracking_deviation_stop"]["position_error_m"] == 0.45


def test_past_stage_uses_forward_lane_progress_and_refuses_premature_parked_search():
    maneuver = MarkingPastParkingManeuver()
    maneuver.past_route = RoutePath([(20, 0), (0, 0), (-15, 0)])
    slot = Data(x=0.0, y=6.0)
    assert not maneuver._stage_trigger((4.0, 0.0, math.pi), slot, 7.2, 0.4)[0]
    reached, evidence = maneuver._stage_trigger((-4.2, 0.0, math.pi), slot, 7.2, 0.4)
    assert reached and evidence["predicted_past_slot_at_stop_m"] == 4.6
    maneuver.stationary = {}
    assert maneuver._planning_site_error((-3.9, 0.0, math.pi), slot, 7.2)
    assert maneuver._planning_site_error((-4.2, 0.0, math.pi), slot, 7.2) is None
