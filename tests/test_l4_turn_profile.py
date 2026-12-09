from types import SimpleNamespace

import numpy as np
from metacar import GearMode, VehicleControl

from aic.continuous import _Path
from aic.controller import VehicleState
from aic.l4_clean_turn_trial import _bounded_cruise_trim
from aic.l4_turn_profile import L4TurnProfile
from aic.params import SceneParams, THR_MAX
from aic.path_tools import PathTools
from aic.tasks import TaskOutput


class PublicCorridor:
    """A synthetic corridor with a short, intentionally unverified interval."""

    @staticmethod
    def route_pose(path, st, s):
        from dataclasses import replace

        x, y = path.point_at(s)
        return replace(st, x=x, y=y)

    @staticmethod
    def legal_footprint(st):
        return abs(st.y) < .25 and not 55.0 <= st.x <= 65.0

    @staticmethod
    def straight_sweep_clear(st, distance):
        return st.x + distance < 55. or st.x >= 65.


def test_profile_reduces_repeated_braking_without_changing_unverified_interval():
    raw = _Path([(x, (-1)**x * .08 if 0 < x < 120 else 0.) for x in range(121)])
    geometry = PathTools(raw, 2.)
    start = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 120., 0.)
    params = SceneParams(v_cruise=5.3, a_lat_max=1.5)

    def old_limit(s):
        curvature = max(abs(geometry.curvature_at(s, w)) for w in (1.35, 2., 3.6))
        return min(params.v_cruise, (params.a_lat_max / max(1e-9, curvature))**.5)

    plan = L4TurnProfile((0, raw, 0., raw.length), start, PublicCorridor(), params, old_limit)
    assert plan.evidence["planned_time_s"] < plan.evidence["baseline_command_time_s"]
    assert plan.path.pts[0] == raw.pts[0]
    assert plan.path.pts[-1] == raw.pts[-1]
    assert plan.path.length >= .98 * raw.length
    missing = [i for i, s in enumerate(plan.station) if 57 < raw.point_at(s)[0] < 63]
    assert missing and not np.any(plan.guarded[missing])
    for i in missing:
        s = plan.station[i]
        assert plan.path.pts[i] == raw.point_at(s)
        assert plan.speed[i] <= old_limit(s) + 1e-9


def test_checked_turn_speed_drops_before_the_approach_requires_hard_braking():
    plan = L4TurnProfile.__new__(L4TurnProfile)
    plan.path = _Path([(float(i), 0.) for i in range(81)])
    plan.cumulative = np.asarray(plan.path.cum)
    plan.guarded = np.ones(81, dtype=bool)
    plan.geometry = SimpleNamespace(curvature_at=lambda s, _window: .09 if 42 <= s <= 48 else 0.)
    plan.guard = SimpleNamespace(route_pose=PublicCorridor.route_pose, straight_sweep_clear=lambda *_: True)
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 80., 0.)
    params = SceneParams(v_cruise=5.3, a_lat_max=1.5)
    speeds = plan._speed_envelope(params, [5.3] * 81, st)

    assert speeds[22] == 5.65
    assert speeds[35] < st.v
    assert speeds[42]**2 * .09 <= params.a_lat_max
    slopes = np.diff(speeds**2) / 2.
    assert np.max(slopes) <= params.a_lim + 1e-9
    assert np.min(slopes) >= -params.a_dec - 1e-9


def test_curve_brake_catches_up_to_a_falling_cap_before_the_hard_guard():
    from aic.l4_clean_turn_trial import _curve_approach_brake
    from aic.params import A_LIM, K_BRK

    # At the archived approach the requested cap was falling but the pedal was
    # still released on the frame before the static stopping corridor rejected.
    st = VehicleState(0., 0., 0., 0., 4.784, .0, 361.987, .024, 433.011, 103.927)
    first = _curve_approach_brake(st, 4.762, 3.70, 0., .033)
    second = _curve_approach_brake(st, 4.762, 3.70, first, .033)
    assert 0. < first < second <= A_LIM / K_BRK
    assert _curve_approach_brake(st, 4.762, 4.762, second, .033) == 0.


def test_measured_pose_cap_allows_nonzero_speed_with_finite_braking_room():
    from aic.l4_forward_envelope import ForwardEnvelope

    guard = ForwardEnvelope.__new__(ForwardEnvelope)
    guard.straight_sweep_clear = lambda st, distance: st.x + distance <= 12.
    st = VehicleState(8., 0., 0., 0., 4.8, .0, 0., 0., 20., 0.)
    cap = guard.approach_speed_cap(st, 4.8)
    assert 2.3 < cap < 2.5
    assert .40 * cap + cap**2 / 2.0 <= 4.0
    assert guard.approach_speed_cap(st, 1.) == 1.


def test_straight_speed_trial_still_decels_before_a_certified_bend():
    from aic.l4_turn_profile import STRAIGHT_TRIAL_VELOCITY_MPS

    plan = L4TurnProfile.__new__(L4TurnProfile)
    plan.path = _Path([(float(i), 0.) for i in range(161)])
    plan.cumulative = np.asarray(plan.path.cum)
    plan.guarded = (plan.cumulative > 0.) & (plan.cumulative < 156.)
    plan.geometry = SimpleNamespace(curvature_at=lambda s, _window: .14 if 90 <= s <= 98 else 0.)
    plan.guard = SimpleNamespace(route_pose=PublicCorridor.route_pose, straight_sweep_clear=lambda *_: True)
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 160., 0.)
    params = SceneParams(v_cruise=5.3, a_lat_max=1.5)
    baseline = plan._speed_envelope(params, [5.3] * 161, st)
    trial = plan._speed_envelope(params, [5.3] * 161, st, straight_ceiling=STRAIGHT_TRIAL_VELOCITY_MPS)
    assert trial[50] >= 8.3
    assert trial[86] < 5.65 and trial[91] == baseline[91]
    assert np.all(trial[~plan.guarded] <= 5.3)


def test_pedal_probe_ends_after_unexpected_acceleration_and_cannot_repeat():
    from dataclasses import replace

    from aic.l4_clean_turn_trial import L4CleanTurnTrial

    task = L4CleanTurnTrial.__new__(L4CleanTurnTrial)
    task.straight_speed_trial = task.probe_straight_pedal = True
    task.steady_pedal_since = task.pedal_probe_started = None
    task.pedal_probe_cancelled = False
    task.route_trial = {}
    task.clearance_cap = 8.333
    task.profile = SimpleNamespace(geometry=SimpleNamespace(max_curvature_ahead=lambda *_: 0.))
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 80., 10.)
    car = VehicleControl(gear=GearMode.DRIVE, throttle=.034)
    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.026), v_target=8.333)

    assert task._straight_pedal_limit(out, st, st, car) == .034
    assert task._straight_pedal_limit(out, replace(st, sim_t=10.8), st, car) == .036
    assert task._straight_pedal_limit(out, replace(st, a=.9, sim_t=10.9), st, car) == THR_MAX
    assert task._straight_pedal_limit(out, replace(st, sim_t=11.1), st, car) == .034


def test_longitudinal_trace_keeps_baseline_output_and_records_the_limits():
    from aic.l4_longitudinal_trial import ObservedLongitudinal
    from aic.longitudinal import LongitudinalController

    normal = LongitudinalController(v_cruise=5.3)
    traced = ObservedLongitudinal(normal)
    for speed, target in [(0., 5.3)] * 30 + [(4.78, 8.333)] * 140 + [(4.5, 3.5)] * 50:
        assert traced.step(speed, 0., target, .033) == normal.step(speed, 0., target, .033)
    assert traced.trace["effective_target_mps"] == 3.5
    assert traced.trace["pid_integral_limit"] == normal.pid.i_lim
    assert traced.trace["inverse_throttle_cap"] == THR_MAX


def test_straight_calibration_advances_only_after_a_feedback_hold_and_yields_to_safety():
    from dataclasses import replace
    from aic.l4_longitudinal_trial import StraightDriveCalibration

    cal = StraightDriveCalibration()
    st = VehicleState(0., 0., 0., 0., 4.78, .0, 0., 0., 80., 0.)
    def update(at, pedal=.034, clear=True, a=0.):
        return cal.update(replace(st, sim_t=at, a=a), pedal, .033, clear=clear, speed_target=8.33)

    assert update(0.) is None and update(.64) is None
    assert update(.66) == .034
    assert update(2.20) == .034
    assert .034 < update(2.40) < .037
    assert update(2.433, clear=False) is None
    assert update(2.466) is None and cal.result == "safety_margin"


def test_extended_calibration_transits_the_measured_range_without_a_pedal_step():
    from dataclasses import replace
    from aic.l4_longitudinal_trial import StraightDriveCalibration

    cal = StraightDriveCalibration(extended=True)
    st = VehicleState(0., 0., 0., 0., 4.784, 0., 0., 0., 80., 0.)
    assert cal.target == .048
    assert cal.update(st, .034, .033, clear=True, speed_target=8.33) is None
    first = cal.update(replace(st, sim_t=.70), .034, .033, clear=True, speed_target=8.33)
    assert .034 < first < .0343
    assert cal.update(replace(st, sim_t=.733, a=1.9), .034, .033, clear=True, speed_target=8.33) is None
    assert cal.result == "safety_margin"


def test_drive_transition_freezes_on_gain_and_rolls_back_under_same_safety_gate():
    from dataclasses import replace
    from aic.l4_longitudinal_trial import StraightDriveCalibration

    cal = StraightDriveCalibration(transition=True)
    st = VehicleState(0., 0., 0., 0., 4.784, 0., 0., 0., 80., 0.)

    def update(at, pedal, v=4.784, clear=True):
        return cal.update(replace(st, sim_t=at, v=v), pedal, .033, clear=clear, speed_target=8.33)

    assert update(0., .034) is None
    command = update(.65, .034)
    assert .034 < command <= .03434
    assert cal.target == .068
    at = .65
    while command < .071 and at < 7.:
        at += .033
        previous, command = command, update(at, command)
        if previous >= .068:
            assert command - previous <= .0035 * .033 + 1e-12
    assert command >= .071 and cal.target == .075
    frozen = command
    for step in range(1, 50):
        assert update(at + .033 * step, frozen, v=5.08) == frozen
    assert cal.discovery["speed_mps"] == 5.08
    assert frozen - .00014 < update(at + 2.28, frozen, v=5.08) < frozen
    assert update(at + 2.31, frozen, v=5.08, clear=False) is None
    assert cal.result == "safety_margin"


def test_low_speed_drive_waits_through_the_observed_pedal_response_delay():
    from dataclasses import replace
    from aic.l4_longitudinal_trial import LowSpeedDrivePacing

    pacing = LowSpeedDrivePacing()
    st = VehicleState(0., 0., 0., 0., 1.74, .0, 0., 0., 80., 0.)
    assert pacing.limit(st, .014, enabled=True) == .014
    assert pacing.limit(replace(st, sim_t=.067), .014, enabled=True) == .014
    assert pacing.limit(replace(st, sim_t=.10), .014, enabled=True) < .012
    assert pacing.limit(replace(st, sim_t=.36), .014, enabled=True) < .012
    assert pacing.limit(replace(st, sim_t=.38), .014, enabled=True) == .014
    assert pacing.limit(replace(st, sim_t=.40), 0., enabled=False) == 0.


def test_reference_moves_away_from_a_tight_side_without_changing_unverified_route():
    raw = _Path([(float(i), 0.) for i in range(81)])
    plan = L4TurnProfile.__new__(L4TurnProfile)
    plan.guarded = np.array([10 <= s <= 50 for s in raw.cum])
    guard = SimpleNamespace(route_pose=PublicCorridor.route_pose,
                            legal_footprint=lambda st: -.15 <= st.y <= .45)
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 80., 0.)
    adjusted, shift = plan._with_tracking_room(raw, st, guard, 1., plan.guarded.astype(float))

    assert shift > 0.
    assert adjusted.pts[30][1] > .15
    assert np.all(plan._checked(adjusted, st, guard))
    assert all(adjusted.pts[i] == raw.pts[i] for i in np.flatnonzero(~plan.guarded))


def test_extra_cruise_trim_is_rate_limited_and_absent_under_braking_or_high_lateral_demand():
    st = VehicleState(0., 0., 0., 0., 4.784, 0., 0., .0, 80., 1.0)
    feedback = SimpleNamespace(gear=GearMode.DRIVE, brake=0.)
    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.026), v_target=5.5)
    first = _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=0., dt=.033)
    assert 0 < first <= .004 * .033
    steady = _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=.004, dt=.033)
    assert out.vc.throttle + steady <= THR_MAX
    assert _bounded_cruise_trim(out, st, feedback, curvature=.035, previous_trim=steady, dt=.033) == 0.
    feedback.brake = .08
    assert _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=steady, dt=.033) == 0.


def test_protective_stop_leaves_drive_and_finishes_parked_for_persistent_body_clearance():
    from dataclasses import replace

    from aic.l4_turn_pause import TurnGuardPause

    pause = TurnGuardPause(can_rearm=True)
    obstacle = {"kind": "predicted_obstacle_clearance", "prediction_s": .28}
    side_line = {"kind": "published_footprint_clearance", "prediction_s": 0.}
    st = VehicleState(-4064.816, -889.084, -.022, 1.27, 4.775, -.06, 100.184, -.024, 669.816, 31.132)
    drive = SimpleNamespace(gear=GearMode.DRIVE, throttle=0., brake=.13)
    first = pause.step(st, drive, obstacle, now=31.132)
    assert first.vc.gear == GearMode.DRIVE and first.vc.brake > 0 and first.vc.throttle == 0
    stopped = replace(st, x=-4059.828, y=-889.277, v=.031, a=2., sim_t=32.82)
    assert pause.step(stopped, drive, side_line, now=32.82).vc.gear == GearMode.PARKING
    assert pause.step(replace(stopped, v=.078, sim_t=32.9), drive, side_line, now=32.9).vc.gear == GearMode.PARKING

    parked = SimpleNamespace(gear=GearMode.PARKING, throttle=0., brake=1.)
    for i in range(5):
        now = 33. + .08 * i
        result = pause.step(replace(stopped, v=0., a=0., sim_t=now), parked, side_line, now=now)
        assert result.vc.gear == GearMode.PARKING and result.vc.throttle == 0
    assert result.failure == "turn_guard_incomplete_parked"


def test_transient_conflict_rearms_only_with_clear_corridor_and_drive_feedback():
    from dataclasses import replace

    from aic.l4_turn_pause import TurnGuardPause

    pause = TurnGuardPause(can_rearm=True)
    st = VehicleState(1., 0., 0., 0., 0., 0., 1., 0., 90., 1.)
    obstacle = {"kind": "predicted_obstacle_clearance", "prediction_s": .28}
    parked = SimpleNamespace(gear=GearMode.PARKING, throttle=0., brake=1.)
    for i in range(5):
        now = 1. + .08 * i
        out = pause.step(replace(st, sim_t=now), parked, obstacle, now=now)
        assert not out.failure and out.vc.gear == GearMode.PARKING
    rearm = pause.step(replace(st, sim_t=1.4), parked, None, now=1.4)
    assert rearm.vc.gear == GearMode.DRIVE and rearm.vc.throttle == 0 and rearm.vc.brake > 0
    no_feedback = pause.step(replace(st, sim_t=1.48), parked, None, now=1.48)
    assert no_feedback.vc.throttle == 0
    feedback = SimpleNamespace(gear=GearMode.DRIVE, throttle=0., brake=.06)
    assert pause.step(replace(st, sim_t=1.56), feedback, None, now=1.56) is None


def test_cached_lane_projection_matches_scalar_geometry():
    import math

    import pytest

    from aic.l4_forward_envelope import _LaneProjection

    path = _Path([(float(i), 0.03 * i * i) for i in range(21)])
    cached = _LaneProjection(path)
    for x, y in ((1.2, 1.5), (6.1, 2.9), (11.8, 4.3), (16.7, 9.4), (22., 16.)):
        _, signed_distance, heading = path.project(x, y)
        distance, actual_heading = cached.distance_heading(x, y)
        assert distance == pytest.approx(abs(signed_distance))
        assert math.isclose(actual_heading, heading, abs_tol=1e-10)


def test_sdk_backlog_detects_deterioration_before_observed_late_brake():
    from aic.l4_clean_turn_trial import FrameBacklog, MAX_FRAME_BACKLOG_S

    clock = FrameBacklog()
    # Sim and wall samples from the stopping approach in the archived retest.
    assert clock.observe(31.107, 31.178) == 0.
    assert clock.observe(32.109, 32.294) < MAX_FRAME_BACKLOG_S
    assert clock.observe(33.112, 33.827) > MAX_FRAME_BACKLOG_S
    assert clock.observe(35.117, 37.255) > 2.0
    assert clock.observe(37.457, 37.538) < MAX_FRAME_BACKLOG_S


def test_transient_sdk_backlog_can_clear_without_disabling_the_stop_interlock():
    from dataclasses import replace

    from aic.l4_clean_turn_trial import FrameBacklogRecovery

    recovery = FrameBacklogRecovery()
    assert not recovery.reject(.173, 34.941)
    st = VehicleState(-4063.688, -889.059, 0., 0., 0., 0., 101.312, 0., 668.688, 36.2)
    assert recovery.waiting(st, .095, 36.25)
    assert recovery.waiting(replace(st, sim_t=36.24), .058, 36.29)
    for i in range(5):
        t = 36.27 + i * .05
        waiting = recovery.waiting(replace(st, sim_t=t), .058, t + .05)
    assert not waiting
    assert recovery.since is None


def test_persistent_or_severe_queue_backlog_remains_terminal():
    from aic.l4_clean_turn_trial import FrameBacklogRecovery

    recurring = FrameBacklogRecovery()
    assert not recurring.reject(.17, 10.)
    assert recurring.reject(.22, 10.8)
    assert FrameBacklogRecovery().reject(.51, 10.)


def test_moving_recovery_requires_sustained_clear_fresh_drive_frames():
    from dataclasses import replace

    from aic.l4_clean_turn_trial import RollingFreshness

    st = VehicleState(0., 0., 0., 0., 3.5, 0., 0., 0., 30., 0.)
    feedback = VehicleControl(gear=GearMode.DRIVE, brake=.13)
    window = RollingFreshness()

    def sample(i, age=.04, *, shift=0.):
        now = i * .04
        distance = 3.5 * now
        return window.ready(replace(st, sim_t=now, x=distance + shift, s=distance), feedback, age, now)

    assert not any(sample(i) for i in range(5))
    assert sample(6)
    assert not sample(7, .10)
    assert not any(sample(i) for i in range(8, 12))
    assert not sample(12, shift=2.)
    assert not sample(13)


def test_rolling_recovery_refuses_a_speed_that_wont_survive_brake_release():
    from dataclasses import replace
    from aic.l4_clean_turn_trial import RollingFreshness

    window = RollingFreshness()
    brake = VehicleControl(gear=GearMode.DRIVE, brake=.13)
    st = VehicleState(0., 0., 0., 0., .984, -5.12, 0., 0., 30., 0.)
    assert not any(window.ready(replace(st, sim_t=i * .04, x=i * .03, s=i * .03), brake, .04, i * .04)
                   for i in range(8))


def test_fresh_brake_echo_bounds_frame_age_after_long_offset_drift():
    from aic.l4_clean_turn_trial import BacklogBrakeFeedback, FrameBacklog, MAX_FRAME_BACKLOG_S

    clock = FrameBacklog()
    clock.observe(0., .067)
    assert clock.observe(26.182, 26.426) > MAX_FRAME_BACKLOG_S
    release = VehicleControl(gear=GearMode.DRIVE, throttle=.026)
    brake = VehicleControl(gear=GearMode.DRIVE, brake=.13)
    probe = BacklogBrakeFeedback()
    probe.record_command(release, release, 25.6, 25.85, backlog_braking=False)
    probe.record_command(brake, release, 26.182, 26.426, backlog_braking=True)
    assert probe.confirmed_send_time(brake, 26.182, 26.441) is None
    sent = probe.confirmed_send_time(brake, 26.215, 26.466)
    assert sent == 26.426
    clock.bound_with_fresh_feedback(26.215, sent)
    assert 0.039 < clock.observe(26.215, 26.466) < .041

    probe.record_command(brake, release, 26.23, 26.48, backlog_braking=True)
    assert probe.confirmed_send_time(brake, 26.25, 26.5) is None
    probe.record_command(release, release, 26.3, 26.55, backlog_braking=False)
    probe.record_command(brake, release, 27., 27.25, backlog_braking=True)
    assert probe.confirmed_send_time(brake, 27.133, 27.39) is None


def test_fresh_service_brake_echo_rearms_the_l4_rolling_handoff():
    from aic.l4_clean_turn_trial import BacklogBrakeFeedback

    release = VehicleControl(gear=GearMode.DRIVE, throttle=.026)
    service = VehicleControl(gear=GearMode.DRIVE, brake=.058)
    wrong = VehicleControl(gear=GearMode.DRIVE, brake=.068)
    probe = BacklogBrakeFeedback()
    probe.record_command(release, release, 83.149, 83.25, backlog_braking=False)
    probe.record_command(service, release, 83.853, 84.07, backlog_braking=True)
    assert probe.confirmed_send_time(wrong, 83.967, 84.105) is None
    assert probe.confirmed_send_time(service, 83.967, 84.12) == 84.07


def test_coast_probe_reapplies_no_more_than_the_normal_controller():
    from dataclasses import replace
    from aic.l4_longitudinal_trial import StraightCoastProbe

    probe = StraightCoastProbe()
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 90., 0.)
    assert probe.limit(st, .034, .034, .033, clear=True) == .034
    command = probe.limit(replace(st, sim_t=.65), .034, .034, .033, clear=True)
    assert command < .034 and probe.phase == "coast"
    for i in range(1, 24):
        probe.limit(replace(st, sim_t=.65+i*.033), .034, .02, .033, clear=True)
    lower = replace(st, sim_t=1.50, v=4.43)
    assert probe.limit(lower, .034, 0., .033, clear=True) == 0.
    assert probe.phase == "reapply"
    command = probe.limit(replace(lower, sim_t=1.54), .034, 0., .033, clear=True)
    assert 0. < command < .001
    assert probe.limit(replace(lower, sim_t=1.57), 0., command, .033, clear=False) == 0.
    assert probe.phase == "done"


def test_preturn_freshness_probe_requires_a_sustained_pedal_and_a_new_echo():
    from aic.l4_clean_turn_trial import PRETURN_COAST_THROTTLE, PreturnThrottleFeedback

    st = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 20., 0.)
    drive = VehicleControl(gear=GearMode.DRIVE, throttle=.026)
    coast = VehicleControl(gear=GearMode.DRIVE, throttle=PRETURN_COAST_THROTTLE)
    probe = PreturnThrottleFeedback()
    out = TaskOutput(drive)
    probe.record(drive, drive, 17., 17.05, probe=False)
    assert not probe.coast_requested(out, drive, st, .370, 17.35)
    assert not probe.coast_requested(out, drive, st, .075, 17.60)
    assert probe.coast_requested(out, drive, st, .370, 17.60)
    probe.record(coast, drive, 17.48, 17.60, probe=True)
    assert probe.confirmed_send_time(coast, 17.48, 17.62) is None
    assert probe.confirmed_send_time(coast, 17.513, 17.641) == 17.60
    assert probe.confirmed_send_time(coast, 17.546, 17.661) is None


def test_restart_steers_gently_and_parks_if_drive_feedback_yields_no_progress():
    from dataclasses import replace

    from aic.l4_clean_turn_trial import L4CleanTurnTrial

    trial = L4CleanTurnTrial.__new__(L4CleanTurnTrial)
    trial.restart_progress = 262., 262., 92.
    trial.route_trial = {}
    trial.stop_reason = None
    trial.park_since = None
    trial.profile = SimpleNamespace(path=None, geometry=None)
    trial.restart_pp = SimpleNamespace(prev_steer=0., steering=lambda *args: 1.)
    trial.experimental_pp = SimpleNamespace(prev_steer=0.)
    st = VehicleState(0., 0., 0., 0., .03, 0., 262., 0., 508., 92.)
    msg = SimpleNamespace(main_vehicle=VehicleControl(gear=GearMode.DRIVE))

    def drive(state):
        requested = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.01))
        return trial._control_restart(requested, msg, state, state, .033)

    starting = drive(st)
    assert 0. < starting.vc.steering < 1.
    assert 0. < starting.vc.throttle <= .01
    assert trial.experimental_pp.prev_steer == starting.vc.steering
    stopped = drive(replace(st, sim_t=96., s=262.19))
    assert trial.stop_reason == "turn_restart_no_forward_progress"
    assert stopped.vc.gear == GearMode.PARKING and stopped.vc.throttle == 0.


def test_forward_obstacle_prefilter_retains_moving_obstacles_that_enter_stopping_corridor():
    from metacar import ObstacleType

    from aic.l4_forward_envelope import ForwardEnvelope
    from aic.parking_plan import VehicleFootprint

    guard = ForwardEnvelope.__new__(ForwardEnvelope)
    guard.body = VehicleFootprint()
    guard._rollout_lane_candidates = lambda st, distance: ()
    guard._rollout_line_candidates = lambda st, distance: ()
    guard.legal_footprint = lambda st, candidates, lines: True
    st = VehicleState(0., 0., 0., 0., 4., 0., 0., 0., 100., 0.)
    path = _Path([(0., 0.), (100., 0.)])
    crossing = SimpleNamespace(type=ObstacleType.CAR, pos_x=8., pos_y=5., vel_x=0., vel_y=0.,
                               ori_z=0., length=4.814, width=2.18)
    msg = SimpleNamespace(obstacles=[crossing])
    assert guard.first_stop_conflict(msg, st, path, st.v) is None
    crossing.vel_y = -4.0
    conflict = guard.first_stop_conflict(msg, st, path, st.v)
    assert conflict["kind"] == "predicted_obstacle_clearance"
    assert conflict["prediction_s"] > 0.


def test_prepared_rollout_geometry_keeps_line_and_lane_rejections():
    from dataclasses import replace
    from aic.l4_forward_envelope import ForwardEnvelope
    from aic.parking_plan import VehicleFootprint

    def points(y):
        return [SimpleNamespace(x=float(x), y=y) for x in range(50)]
    def border(y):
        return SimpleNamespace(type=SimpleNamespace(name="SIDE_LINE"), path_points=points(y))
    lane = SimpleNamespace(id="lane", width=4., left_border=border(2.), right_border=border(-2.),
                           path_points=points(0.))
    road = SimpleNamespace(id="road", driving_type=SimpleNamespace(name="MOTOR_VEHICLE_ALLOWED"),
                           lanes=[lane], stop_line=[])
    guard = ForwardEnvelope(SimpleNamespace(roads=[road]), VehicleFootprint())
    st = VehicleState(12., 0., 0., 0., 4., 0., 12., 0., 40., 0.)
    lanes = guard._rollout_lane_candidates(st, 5.)
    lines = guard._rollout_line_candidates(st, 5.)
    assert guard.legal_footprint(st, lanes, lines)
    for pose in (replace(st, x=15., y=1.25), replace(st, x=14., y=-1.25), replace(st, yaw=1.2),
                 replace(st, x=14., y=.65, yaw=.1)):
        assert guard.legal_footprint(pose, lanes, lines) == guard.legal_footprint(pose)
