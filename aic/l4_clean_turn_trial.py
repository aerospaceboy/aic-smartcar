"""Opt-in L4 stage-2 timing trial. The established settlement candidate is separate."""

from __future__ import annotations

import math
import time

from metacar import GearMode, VehicleControl

from . import params as P
from .continuous import _GOAL_TOL, ContinuousTask
from .continuous_recovery import ContinuousSkipRetryProbe
from .controller import VehicleState
from .drive_history_trial import DriveHistoryTrial
from .high_speed_cruise import ContinuousEchoFreshness, HighSpeedCruiseTrial, RouteTwoRegimeDriver, high_speed_straight_reserve
from .official_feedback_trial import OfficialFeedbackTrial, RollingFeedbackTrial, STAGE_SPEED_CEILING, straight_reserve
from dataclasses import replace
from .l4_forward_envelope import ForwardEnvelope
from .l4_handoff_speed import DEFAULT_ROAD_LIMIT, MEASURED_SPEED_MARGIN, road_limit
from .l4_axle_geometry import STEERING_CURVATURE_GAIN
from .l4_longitudinal_trial import LowSpeedDrivePacing, PedalOnsetTrial, ObservedLongitudinal, StraightCoastProbe, StraightDriveCalibration
from .l4_opening_straight import OpeningStraight
from .l4_turn_pause import TurnGuardPause
from .l4_turn_profile import L4TurnProfile, PLANNED_VELOCITY_MPS, STRAIGHT_TRIAL_VELOCITY_MPS
from .parking_plan import VehicleFootprint
from .parking_maneuver import NON_SOLID
from .path_tools import AdaptivePurePursuit
from .route_epoch_recovery import ParkedWindow
from .tasks import TaskOutput


TURN_NAME = "连续转弯"
MAX_FRAME_BACKLOG_S = .16
FRESH_FRAME_BACKLOG_S = .09
TURN_TRACKING_STEER_GAIN = 6.0
RESTART_SPEED_MPS = 1.2
RESTART_CREEP_TARGET_MPS = 1.35
RESTART_STEER_LIMIT = .35
PRETURN_COAST_THROTTLE = .014
PRETURN_AGE_WARNING_S = .10
ROUTE_MIN_TARGET_MPS = 3.3
STALL_RELAUNCH_AFTER_S = 1.5


class FrameBacklogRecovery:
    """Keep the stop latched until fresh SDK frames and a separate gear handoff."""

    def __init__(self):
        self.since = None
        self.fresh = ParkedWindow()

    def reject(self, age, now):
        if self.since is None:
            self.since = now
        self.fresh = ParkedWindow()
        return age >= .50 or now - self.since >= .75

    def waiting(self, st, age, now):
        if self.since is None:
            return False
        self.fresh.add(now, st, age <= FRESH_FRAME_BACKLOG_S, st.sim_t)
        if not self.fresh.ready(.20, 5):
            return True
        self.since = None
        return False


class RollingFreshness:
    """Confirm fresh forward motion before releasing a communications-only stop."""

    def __init__(self):
        self.first = self.last = None
        self.count = 0

    def ready(self, st, car, age, now):
        release_time = .08 + car.brake / .50
        estimated_rolling_speed = st.v + min(0., st.a) * release_time
        if (age > FRESH_FRAME_BACKLOG_S or car.gear != GearMode.DRIVE or st.v < .65
                or estimated_rolling_speed < .65
                or not 0 <= car.throttle <= .002 or car.brake < .02):
            self.first = self.last = None
            self.count = 0
            return False
        sample = now, st.sim_t, st.s, (st.x, st.y), st.v
        if self.last is not None:
            wall, sim, station, xy, speed = self.last
            dt = st.sim_t - sim
            continuous = (0 < now - wall <= .12 and 0 < dt <= .12 and st.s >= station - .025
                          and math.dist(sample[3], xy) <= max(st.v, speed) * dt + .10)
        else:
            continuous = False
        if not continuous:
            self.first = sample
            self.count = 0
        self.last = sample
        self.count += 1
        return self.count >= 5 and now - self.first[0] >= .20 and st.sim_t - self.first[1] >= .20


class FrameBacklog:
    """Estimate queued SDK time relative to the freshest frame in this run."""

    def __init__(self):
        self.best_offset = math.inf

    def observe(self, sim_t, received_at):
        offset = received_at - sim_t
        if not math.isfinite(offset):
            return math.inf
        self.best_offset = min(self.best_offset, offset)
        return offset - self.best_offset

    def bound_with_fresh_feedback(self, sim_t, sent_at):
        # The matching report can have been generated no earlier than the
        # command. Use the full wall-time exchange as its age upper bound.
        self.best_offset = sent_at - sim_t

    def advance_drift_floor(self, sim_t, sent_at):
        # Monotonic upward drift anchor: never lowers best_offset (so fresh frames
        # never gain an artificial positive age bias), while advancing past slow
        # sim_t clock drift when causal echo proves T_gen >= sent_at.
        candidate = sent_at - sim_t
        if not math.isfinite(self.best_offset) or candidate > self.best_offset:
            self.best_offset = candidate


class BacklogBrakeFeedback:
    """Use a new brake response only after a sustained released command."""

    def __init__(self):
        self.released_since = None
        self.request = None

    def record_command(self, control, car, sim_t, sent_at, *, backlog_braking):
        drive = control.gear == car.gear == GearMode.DRIVE
        if drive and control.brake < .01 and 0 <= car.brake < .01:
            if self.released_since is None:
                self.released_since = sent_at
            return
        if (backlog_braking and drive and control.brake in (.058, .068, .13) and 0 <= car.brake < .01
                and self.released_since is not None and sent_at - self.released_since >= .50):
            self.request = sim_t, sent_at, control.brake
        self.released_since = None

    def confirmed_send_time(self, car, sim_t, now):
        if self.request is None:
            return None
        prior_sim_t, sent_at, brake = self.request
        if not 0 <= now - sent_at <= FRESH_FRAME_BACKLOG_S:
            self.request = None
        elif (sim_t > prior_sim_t and car.gear == GearMode.DRIVE
                and abs(car.brake - brake) < .005 and 0 <= car.throttle <= .002):
            self.request = None
            return sent_at
        return None


class PreturnThrottleFeedback:
    """A short lift of an existing pedal command can confirm fresh feedback."""

    def __init__(self):
        self.held_since = None
        self.request = None

    def coast_requested(self, out, car, st, age, now):
        if (st.v < 2.5 or out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE
                or out.vc.brake > 0. or car.brake >= .01 or out.vc.throttle <= PRETURN_COAST_THROTTLE):
            return False
        return self.request is not None or (age >= PRETURN_AGE_WARNING_S and self.held_since is not None
                                            and now - self.held_since >= .40)

    def record(self, control, car, sim_t, now, *, probe):
        if probe and self.request is None:
            self.request = sim_t, now
        if min(control.throttle, car.throttle) >= .020 and max(control.brake, car.brake) < .01:
            if self.held_since is None:
                self.held_since = now
        else:
            self.held_since = None

    def confirmed_send_time(self, car, sim_t, now):
        if self.request is None:
            return None
        prior_sim_t, sent_at = self.request
        if not 0 <= now - sent_at <= FRESH_FRAME_BACKLOG_S:
            self.request = None
        elif (sim_t > prior_sim_t and car.gear == GearMode.DRIVE and car.brake < .01
                and abs(car.throttle - PRETURN_COAST_THROTTLE) < .0005):
            self.request = None
            return sent_at
        return None


def _bounded_cruise_trim(out, st, feedback, *, curvature, previous_trim, dt, actuator_limit=P.THR_MAX):
    cruise_eligible = (out.vc.gear == GearMode.DRIVE and feedback.gear == GearMode.DRIVE
                       and out.gap is None and out.vc.brake == 0. and feedback.brake < .01
                       and out.vc.throttle >= P.THR_DEAD and st.v >= 4.0 and abs(st.a) < 1.25
                       and abs(st.e) <= .20 and curvature <= .014)
    if not cruise_eligible:
        return 0.
    deficit = max(0., out.v_target - st.v - .12)
    desired = min(.004 + actuator_limit - P.THR_MAX, actuator_limit - out.vc.throttle, .012 * deficit)
    return max(0., min(desired, previous_trim + .004 * dt))


def _restart_steering(requested):
    return max(-RESTART_STEER_LIMIT, min(RESTART_STEER_LIMIT, requested))


def _curve_approach_brake(st, target, upcoming, previous, dt):
    """Track a falling spatial cap before the hard stopping envelope rejects it."""
    error = st.v - upcoming
    if (st.v < 2.0 or st.a < -2.5 or target - upcoming < .04
            or error <= (-.05 if previous > 0. else .10)):
        return 0.
    demand = min(P.A_LIM, .30 + 1.2 * max(0., error)) / P.K_BRK
    return min(demand, max(.012, previous + .16 * dt))


class L4CleanTurnTrial(ContinuousTask):
    """Evaluate a no-skip solution through the first continuous turn."""

    def __init__(self, path, goal, sp, *, static, track_speed_cap=False, track_clearance_cap=False,
                 rolling_backlog_recovery=False, verify_preturn_freshness=False, straight_speed_trial=False,
                 probe_straight_pedal=False, calibrate_straight_drive=False, pace_low_speed_drive=False,
                 probe_straight_coast=False, calibrate_high_drive=False, probe_drive_transition=False,
                 high_speed_trial="", high_speed_route=False, continue_after_turn=False, early_straight=False):
        super().__init__(path, goal, sp, static=static)
        self.ctrl.lon = ObservedLongitudinal(self.ctrl.lon)
        self.high_speed_trial = HighSpeedCruiseTrial.from_spec(high_speed_trial) if high_speed_trial else None
        self.high_speed_raw_prev = None
        self.route_driver = RouteTwoRegimeDriver() if high_speed_route and self.high_speed_trial is None else None
        self.opening_straight = None
        if early_straight and not (self.route_driver and track_clearance_cap and verify_preturn_freshness):
            raise ValueError("Opening straight requires the guarded high-speed route and preturn freshness")
        self.echo_freshness = ContinuousEchoFreshness() if self.route_driver is not None else None
        self.continue_after_turn = bool(continue_after_turn)
        self.stall_since = None
        self.last_turn_clock_s = 0.0
        self.smooth_hold_brk = 0.0
        self.drive_calibration = (StraightDriveCalibration(extended=calibrate_high_drive,
                                                            transition=probe_drive_transition)
                                  if (calibrate_straight_drive or calibrate_high_drive or probe_drive_transition)
                                  and self.high_speed_trial is None
                                  else None)
        if probe_drive_transition in ("onset-800", "onset-814"):
            self.drive_calibration = PedalOnsetTrial(.800 if probe_drive_transition == "onset-800" else .814)
        self.history_trial = None
        if probe_drive_transition in ("history-settled", "history-recovered", "history-capture"):
            self.history_trial = DriveHistoryTrial(probe_drive_transition.removeprefix("history-"))
            self.drive_calibration = None
        self.official_trial = None
        self.official_stop_since = None
        if probe_drive_transition in ("example-25-natural", "example-25-natural-wait"):
            from .natural_cruise_entry import NaturalCruiseEntry
            self.official_trial = NaturalCruiseEntry(wait_for_response=probe_drive_transition.endswith("-wait"))
            self.drive_calibration = None
        elif probe_drive_transition in ("example-25-rolling", "example-25-upper-coast"):
            self.official_trial = RollingFeedbackTrial(upper_coast=probe_drive_transition.endswith("upper-coast"))
            self.drive_calibration = None
        elif probe_drive_transition in ("example-25", "example-30"):
            self.official_trial = OfficialFeedbackTrial(int(probe_drive_transition.split("-")[1]))
            self.drive_calibration = None
        self.diagnostic_brake = 0.
        self.low_speed_pacing = LowSpeedDrivePacing() if (pace_low_speed_drive or self.route_driver is not None) else None
        self.coast_probe = StraightCoastProbe() if probe_straight_coast else None
        self.command_trace = {}
        self.track_speed_cap = track_speed_cap
        self.track_clearance_cap = track_clearance_cap
        self.rolling_backlog_recovery = rolling_backlog_recovery
        self.straight_speed_trial = straight_speed_trial
        self.probe_straight_pedal = probe_straight_pedal
        self.steady_pedal_since = None
        self.pedal_probe_started = None
        self.pedal_probe_cancelled = False
        self.preturn_freshness = PreturnThrottleFeedback() if verify_preturn_freshness else None
        self.rolling_fresh = None
        self.rolling_brake = None
        self.clearance_cap = math.inf
        self.route_trial = {"state": "profile_unavailable", "experimental": True,
                            "track_speed_cap": track_speed_cap, "track_clearance_cap": track_clearance_cap,
                            "rolling_backlog_recovery": rolling_backlog_recovery,
                            "verify_preturn_freshness": verify_preturn_freshness}
        self.profile = None
        self.local = None
        self.trim = 0.
        self.approach_brake = 0.
        self.stop_reason = None
        self.park_since = None
        self.guard_pause = None
        self.rearmed_station = None
        self.frame_backlog = FrameBacklog()
        self.backlog_recovery = FrameBacklogRecovery()
        self.backlog_brake_feedback = BacklogBrakeFeedback()
        self.experimental_pp = AdaptivePurePursuit(k_k=sp.k_k, k_steer=min(sp.k_steer, TURN_TRACKING_STEER_GAIN))
        self.route_trial["tracking_steer_gain"] = self.experimental_pp.k_steer
        self.restart_pp = AdaptivePurePursuit(k_k=sp.k_k, k_steer=sp.k_steer,
                                             ld_min=3.6, max_steer_rate=1.2)
        self.restart_progress = None
        turns = [(i, el) for i, el in enumerate(self.elements) if el.name == TURN_NAME]
        if len(turns) != 1:
            raise ValueError("L4 trial requires a unique public continuous-turn element")
        self.turn_index, self.turn = turns[0]
        section = ContinuousSkipRetryProbe._locate_route(self.sections, self.turn)
        if section is None or section[0] != 0:
            raise ValueError("The continuous-turn target does not resolve on the active route")
        _, raw, start, _ = section
        x, y = raw.point_at(start)
        initial = VehicleState(x, y, 0., 0., 0., 0., start, 0., 0., 0.)
        # Match these dimensions to current SDK feedback before using the profile.
        guard = ForwardEnvelope(static, VehicleFootprint(P.VEH_LEN, P.VEH_W))
        baseline_speed = super()._route_speed_command
        try:
            if self.high_speed_trial is not None:
                ceiling = self.high_speed_trial.ceiling_mps
            elif self.route_driver is not None:
                ceiling = 12.3 if continue_after_turn else 9.0
            else:
                ceiling = STRAIGHT_TRIAL_VELOCITY_MPS if straight_speed_trial else PLANNED_VELOCITY_MPS
            self.profile = L4TurnProfile(section, initial, guard, sp, lambda s: baseline_speed(0, s)[0],
                                         straight_ceiling=ceiling,
                                         high_speed_route=self.route_driver is not None,
                                         gentle_ceiling=10.9 if self.route_driver and continue_after_turn else 8.2,
                                         high_speed_lateral_accel=1.45 if self.route_driver and continue_after_turn else 1.35,
                                         axle_braking=bool(self.route_driver and continue_after_turn))
        except ValueError as exc:
            self.route_trial["refusal"] = str(exc)
        else:
            self.route_trial.update(self.profile.evidence, state="profile_ready", trim_frames=0)
            if early_straight and self.turn_index == 1 and self.elements[0].name == "车辆直行":
                opening = ContinuousSkipRetryProbe._locate_route(self.sections, self.elements[0])
                if opening and opening[1] is raw and 0 <= start - opening[3] <= _GOAL_TOL:
                    self.opening_straight = OpeningStraight(opening[3], guard, raw, self.geometry[0],
                                                            self.ctrl.lon.v_cruise,
                                                            turn_entry_speed=self.profile.limit_at(start))
                    self.route_trial["opening_straight"] = self.opening_straight.evidence

    @property
    def acceptance(self):
        return dict(super().acceptance, l4_clean_turn_trial=self.route_trial)

    def _route_speed_command(self, section, s):
        if self.opening_straight is not None and self.observed_index == 0 and section == 0:
            return self.opening_straight.speed_command(*super()._route_speed_command(section, s))
        if self.profile is None or self.observed_index != self.turn_index or self.local is None:
            return super()._route_speed_command(section, s)
        planned = self.profile.limit_at(s)
        if self.clearance_cap < planned:
            return self.clearance_cap, "l4_measured_pose_braking_room"
        return planned, "l4_verified_turn_profile"

    def _hold(self, msg, st, reason):
        self.stop_reason = self.stop_reason or reason
        car = msg.main_vehicle
        valid_park = (car.gear == GearMode.PARKING and abs(st.v) < .06 and abs(st.a) <= .2
                      and car.throttle <= .002 and car.brake >= .02)
        if not valid_park:
            self.park_since = None
        elif self.park_since is None:
            self.park_since = st.sim_t
        stable = self.park_since is not None and st.sim_t - self.park_since >= .30
        gear = car.gear if car.gear in (GearMode.DRIVE, GearMode.REVERSE, GearMode.PARKING) else GearMode.DRIVE
        if getattr(self, "route_driver", None) is not None and self.stop_reason == "turn_completed_checkpoint_observed":
            self.smooth_hold_brk = min(.065, max(.018, getattr(self, "smooth_hold_brk", 0.) + .006))
            hold_brk = self.smooth_hold_brk
        else:
            hold_brk = .13
        control = (VehicleControl(gear=gear, throttle=0., brake=hold_brk)
                   if abs(st.v) >= .06 else VehicleControl(gear=GearMode.PARKING))
        self.route_trial["state"] = self.stop_reason
        # A local research stop never claims an SDK settlement or a score.
        return TaskOutput(control, note=self.stop_reason, failure=self.stop_reason if stable else "")

    def step(self, msg, st, dt):
        self.local = None
        self.clearance_cap = math.inf
        self.frame_conflict = None
        self.preturn_coast = False
        self.ctrl.lon.trace = {}
        self.command_trace = {}
        index = self.observed_index
        now = time.monotonic()
        car = msg.main_vehicle
        sent_at = self.backlog_brake_feedback.confirmed_send_time(car, st.sim_t, now)
        if sent_at is not None and self.stop_reason in (None, "turn_sdk_frame_stale") and index == self.turn_index:
            self.frame_backlog.bound_with_fresh_feedback(st.sim_t, sent_at)
            self.route_trial.setdefault("backlog_brake_feedback", []).append(
                {"sim_t": round(st.sim_t, 3), "wall_response_ms": round((now - sent_at) * 1000, 3)})
            if self.stop_reason == "turn_sdk_frame_stale":
                self.stop_reason = None
                self.route_trial["late_frame_latch_released_by_brake_feedback"] = round(st.sim_t, 3)
        opening = self.opening_straight if index == 0 and self.blocked is None else None
        if getattr(self, "echo_freshness", None) is not None and (index == self.turn_index or opening is not None):
            echo_sent = self.echo_freshness.confirmed_send_time(car, st.sim_t, now, st=st)
            if echo_sent is not None and self.stop_reason in (None, "turn_sdk_frame_stale"):
                self.frame_backlog.advance_drift_floor(st.sim_t, echo_sent)
                self.route_trial["echo_freshness_updates"] = self.route_trial.get("echo_freshness_updates", 0) + 1
                if self.stop_reason == "turn_sdk_frame_stale":
                    self.stop_reason = None
        if self.preturn_freshness is not None:
            sent_at = self.preturn_freshness.confirmed_send_time(car, st.sim_t, now)
            if sent_at is not None and index is not None and index < self.turn_index:
                self.frame_backlog.bound_with_fresh_feedback(st.sim_t, sent_at)
                self.route_trial.setdefault("preturn_throttle_feedback", []).append(
                    {"sim_t": round(st.sim_t, 3), "wall_response_ms": round((now - sent_at) * 1000, 3)})
        age = self.frame_backlog.observe(st.sim_t, now)
        self.frame_age_s = age
        if age > MAX_FRAME_BACKLOG_S and (index == self.turn_index or self.stop_reason == "turn_sdk_frame_stale"):
            return self._brake_stale_frame(msg, st, age)
        if self.stop_reason:
            return self._hold(msg, st, self.stop_reason)
        if index == self.turn_index:
            self.last_turn_clock_s = float(msg.scene_status.used_time)
        if index is not None and index > self.turn_index:
            self.route_trial.setdefault("turn_checkpoint_completion", {
                "completed": self.turn_index in self.elements_completed,
                "sim_t": round(st.sim_t, 3),
                "s_m": round(st.s, 3),
                "turn_used_time_s": round(self.last_turn_clock_s, 3),
                "route_driver": self.route_driver.summary_dict() if self.route_driver is not None else None,
            })
            if not self.continue_after_turn or self.turn_index not in self.elements_completed:
                return self._hold(msg, st, "turn_completed_checkpoint_observed"
                                  if self.turn_index in self.elements_completed else "turn_transition_without_checkpoint")
        if index != self.turn_index:
            if opening is not None:
                opening.prepare(msg, st, dt, age, MAX_FRAME_BACKLOG_S)
            out = super().step(msg, st, dt)
            if (self.preturn_freshness is not None and index is not None and index < self.turn_index
                    and self.preturn_freshness.coast_requested(out, car, st, age, now)):
                self.ctrl.lon.thr = out.vc.throttle = PRETURN_COAST_THROTTLE
                self.preturn_coast = True
                out.note += " 入弯前核验踏板反馈"
            if opening is not None and self.blocked is None:
                opening.apply(self.route_driver, msg, st, dt, out, probe=self.preturn_coast,
                              backlog=self.frame_backlog, max_age=MAX_FRAME_BACKLOG_S)
                self.command_trace.update(opening_target_mps=opening.target, opening_reserve_m=opening.reserve,
                                          opening_regime=self.route_driver.controller.regime)
            return out
        if self.element_records[index].timeout_observed:
            return self._hold(msg, st, "turn_sdk_timeout")
        if self.profile is None:
            return self._hold(msg, st, "no_certified_turn_profile")

        car = msg.main_vehicle
        if not (math.isclose(car.length, self.profile.guard.body.length, abs_tol=.005)
                and math.isclose(car.width, self.profile.guard.body.width, abs_tol=.005)):
            return self._hold(msg, st, "turn_vehicle_dimensions_changed")
        if not all(map(math.isfinite, (st.s, st.x, st.y, st.yaw, st.v, st.a, dt))) or dt <= 0.:
            return self._hold(msg, st, "turn_pose_unavailable")
        guarded = self.profile.is_guarded_ahead(st)
        ceiling = self.profile.straight_ceiling if guarded else PLANNED_VELOCITY_MPS
        overspeed_tol = .90 if self.route_driver is not None else .20
        hard_limit = (
            road_limit(msg, self.speed_limit if self.speed_limit is not None else DEFAULT_ROAD_LIMIT)
            + MEASURED_SPEED_MARGIN if self.continue_after_turn else ceiling + overspeed_tol
        )
        if st.v > hard_limit:
            self.trim = 0.
            return TaskOutput(self.ctrl.brake_cmd(.13), note="连续转弯实速越过实验护栏")
        if (not guarded and self.guard_pause is None and self.backlog_recovery.since is None
                and self.restart_progress is None):
            self.trim = 0.
            out = super().step(msg, st, dt)
            if self.route_driver is not None:
                thr, brk = self.route_driver.step_unguarded(msg, st, car, out, dt)
                out.vc.throttle = thr
                out.vc.brake = brk
                self.route_trial["route_driver"] = self.route_driver.summary_dict()
            return out
        self.local = self.profile.state_on_profile(st) if guarded else None
        # Check a longer swept stopping corridor during a Park-to-Drive restart.
        rearming = self.restart_progress is not None or self.guard_pause is not None
        steering = car.steering if hasattr(self.profile.path, "braking_curvature_at") else None
        curvature = steering * STEERING_CURVATURE_GAIN if steering is not None else 0.
        restart_speed_cap = RESTART_CREEP_TARGET_MPS if self.route_driver is not None else RESTART_SPEED_MPS
        probe_speed = max(restart_speed_cap if rearming else .35, st.v)
        conflict = ({"kind": "unverified_local_projection"} if self.local is None else
                    self.profile.guard.first_stop_conflict(msg, self.local, self.profile.path, probe_speed,
                                                           steering=steering))
        if self.track_clearance_cap and self.local is not None and conflict is None and not rearming:
            if self.route_driver is not None:
                self.clearance_cap = self.profile.guard.approach_speed_cap(
                    self.local, self.profile.limit_at(st.s), decel_mps2=1.50, reaction_s=.32, curvature=curvature,
                    arc_reaction=steering is not None)
            else:
                self.clearance_cap = self.profile.guard.approach_speed_cap(self.local, self.profile.limit_at(st.s))
        now = time.monotonic()
        age = self.frame_backlog.observe(st.sim_t, now)
        self.frame_age_s = age
        if age > MAX_FRAME_BACKLOG_S:
            return self._brake_stale_frame(msg, st, age)
        if self.rolling_fresh is not None:
            if conflict is not None or self.guard_pause is None or self.guard_pause.park_requested:
                self.rolling_fresh = None
            elif self.rolling_fresh.ready(st, car, age, now):
                self.rolling_fresh = None
                self.backlog_recovery.since = None
                self.guard_pause = None
                self.rolling_brake = car.brake
                self.ctrl.lon.sync_to(st.v)
                self.route_trial.setdefault("rolling_backlog_rearms", []).append(
                    {"sim_t": round(st.sim_t, 3), "speed_mps": round(st.v, 3), "age_s": round(age, 3)})
        if self.backlog_recovery.waiting(st, age, now):
            # An actual footprint failure still takes precedence over telemetry jitter.
            conflict = conflict or {"kind": "awaiting_fresh_sdk_frames"}
        self.frame_conflict = conflict
        if conflict is not None or self.guard_pause is not None:
            paused = self._step_guard_pause(msg, st, conflict)
            if paused is not None:
                return paused

        out = super().step(msg, st, dt)
        if self.blocked is not None:
            self.trim = 0.
            return out
        local = self.local
        self.command_trace.update(profile_target_mps=self.profile.limit_at(st.s),
                                  route_clearance_cap_mps=self.clearance_cap if math.isfinite(self.clearance_cap) else None,
                                  normal_throttle=out.vc.throttle, normal_brake=out.vc.brake)
        self.route_trial["live_profile_frames"] += 1
        self.route_trial["state"] = "running_profile"
        if self.restart_progress is not None:
            return self._control_restart(out, msg, st, local, dt)
        if out.vc.gear == GearMode.DRIVE:
            out.vc.steering = self.experimental_pp.steering(self.profile.path, self.profile.geometry, local.s,
                                                            st.v, st.yaw, dt, st.x, st.y)
        if self.track_speed_cap and self.route_driver is None:
            self._track_falling_speed_cap(out, st, car, dt)
        if self.rolling_brake is not None:
            self._release_rolling_brake(out, car, dt)
        actuator_limit = self._straight_pedal_limit(out, st, local, car)
        self.trim = _bounded_cruise_trim(out, local, car, previous_trim=self.trim, dt=dt, actuator_limit=actuator_limit,
                                         curvature=self.profile.geometry.max_curvature_ahead(local.s, 7.0))
        if self.trim > 0.:
            self.route_trial["trim_frames"] += 1
            out.vc.throttle = min(actuator_limit, out.vc.throttle + self.trim)
        self.command_trace.update(local_throttle_cap=actuator_limit, cruise_trim=self.trim,
                                  pre_calibration_throttle=out.vc.throttle)
        if self.high_speed_trial is not None:
            return self._step_high_speed_trial(msg, st, local, dt, out)
        if self.route_driver is not None:
            upcoming = self.profile.braking_preview_at(st.s, st.v)
            if self.clearance_cap < upcoming:
                upcoming = self.clearance_cap
            thr, brk = self.route_driver.step(
                msg, st, local, car, out,
                upcoming_target=upcoming,
                geometry=self.profile.geometry,
                dt=dt,
            )
            out.vc.throttle = thr
            out.vc.brake = brk
            if self.low_speed_pacing is not None and self.route_driver.controller.regime == "gear1":
                self._pace_low_speed_drive(st, car, out)
            if out.vc.gear == car.gear == GearMode.DRIVE and age <= FRESH_FRAME_BACKLOG_S:
                self.last_clear_turn_command = (now, st.s, out.vc.steering)
            self.command_trace.update(
                route_driver_regime=self.route_driver.controller.regime,
                route_driver_upcoming_mps=round(upcoming, 3),
                route_driver_thr=round(thr, 4),
                route_driver_brk=round(brk, 4),
            )
            self.route_trial["route_driver"] = self.route_driver.summary_dict()
            return out
        if self.drive_calibration is not None:
            self._calibrate_straight_drive(msg, st, local, dt, out)
            if self.drive_calibration.transition and self.drive_calibration.result is not None:
                return self._finish_drive_diagnostic(msg, st, dt, out)
        if self.official_trial is not None:
            return self._official_feedback(msg, st, local, dt, out)
        if self.history_trial is not None:
            trial = self.history_trial
            command = trial.update(st, car.throttle, dt, clear=self._straight_calibration_clear(msg, st, local, out))
            self.command_trace.update(history_protocol=trial.history, history_phase=trial.phase,
                                      history_prediction=trial.prediction, history_command=command,
                                      history_capture=trial.capture)
            if trial.result is not None:
                self.route_trial["history_result"] = trial.result
                return self._finish_drive_diagnostic(msg, st, dt, out, trial.result)
            if command is not None:
                out.vc.throttle = command
        if self.low_speed_pacing is not None:
            self._pace_low_speed_drive(st, car, out)
        if self.coast_probe is not None:
            self.coast_probe_step = self._probe_straight_coast(msg, st, local, dt, out)
        return out

    def _step_high_speed_trial(self, msg, st, local, dt, out):
        trial, car = self.high_speed_trial, msg.main_vehicle
        clock = float(msg.scene_status.used_time)
        old = self.high_speed_raw_prev
        self.high_speed_raw_prev = clock, st.v
        raw_dt = clock - old[0] if old is not None else dt
        raw_a = (st.v - old[1]) / raw_dt if old is not None and raw_dt > 0. else st.a
        raw_st = replace(st, sim_t=clock, a=raw_a)
        permitted = min(60. / 3.6 if self.speed_limit is None else self.speed_limit,
                        out.v_target, self.clearance_cap)
        reason = ""
        reserve = None
        approaching_end = False
        if out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE:
            reason = "drive_gear_unconfirmed"
        elif out.gap is not None:
            reason = "headway_conflict"
        elif abs(local.e) > .28:
            reason = "outside_straight_tracking_corridor"
        else:
            reason, reserve = high_speed_straight_reserve(msg, local, self.profile.path, self.profile.guard)
            if not reason and trial.cruise_started_t is not None:
                preview_reason, _ = high_speed_straight_reserve(msg, local, self.profile.path,
                                                                self.profile.guard, preview_seconds=1.15)
                approaching_end = bool(preview_reason) or permitted < 7.2 or self.approach_brake > 0.
        self.frame_age_s = self.frame_backlog.observe(st.sim_t, time.monotonic())
        if self.frame_age_s > MAX_FRAME_BACKLOG_S:
            return self._brake_stale_frame(msg, st, self.frame_age_s)
        demand = trial.step(raw_st, car, raw_dt, raw_a=raw_a, reason=reason,
                            permitted_mps=permitted, approaching_end=approaching_end,
                            frame_age_s=self.frame_age_s)
        self.command_trace.update(
            hs_mode=trial.mode,
            hs_phase=trial.phase,
            hs_target_kmh=trial.target_kmh,
            hs_raw_thr=round(trial.raw_desired_thr, 4),
            hs_raw_brk=round(trial.raw_desired_brk, 4),
            hs_cmd=demand,
            hs_reason=reason,
            hs_reserve_m=round(reserve, 3) if reserve is not None else None,
            hs_approaching_end=approaching_end,
            hs_raw_a=round(raw_a, 4),
            hs_comfort_over_5=trial.comfort_over_5_frames,
        )
        self.route_trial["high_speed_cruise"] = trial.summary_dict()
        if trial.emergency:
            return self._hold(msg, st, "high_speed_guard_" + (trial.result or "fault"))
        if trial.phase == "stopped" or (trial.result is not None and demand is None):
            return self._hold(msg, st, "high_speed_trial_" + (trial.result or "complete"))
        if demand is not None:
            thr, brk = demand
            out.vc.throttle = thr
            out.vc.brake = max(out.vc.brake, brk) if brk > 0. else 0.
            out.note += f" 高速巡航实验({trial.mode}-{trial.target_kmh:.0f}km/h:{trial.phase})"
            self.route_trial["state"] = f"high_speed_{trial.phase}"
        return out

    def _official_feedback(self, msg, st, local, dt, out):
        trial, car = self.official_trial, msg.main_vehicle
        clock = float(msg.scene_status.used_time)
        old = trial.raw_previous
        trial.raw_previous = clock, st.v
        raw_dt = clock-old[0] if old is not None else dt
        raw_a = (st.v-old[1])/raw_dt if old is not None and raw_dt>0 else st.a
        raw = replace(st,sim_t=clock,a=raw_a)
        reserve = None
        approaching_end = False
        reason = ""
        permitted = min(60./3.6 if self.speed_limit is None else self.speed_limit, out.v_target, self.clearance_cap)
        if trial.result is None:
            if out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE:
                reason = "drive_gear_unconfirmed"
            elif out.gap is not None:
                reason = "normal_control_requires_headway"
            elif permitted < 7.50:
                reason = "available_speed_limit"
            elif abs(local.e) > .16:
                reason = "outside_straight_tracking_corridor"
            else:
                reason, reserve = straight_reserve(msg, local, self.profile.path, self.profile.guard)
                if not reason and trial.started is not None and self.frame_age_s <= FRESH_FRAME_BACKLOG_S:
                    preview, _ = straight_reserve(msg, local, self.profile.path,
                                                  self.profile.guard, preview_seconds=1.)
                    approaching_end = bool(preview)
                self.frame_age_s = self.frame_backlog.observe(st.sim_t, time.monotonic())
                if self.frame_age_s > MAX_FRAME_BACKLOG_S:
                    return self._brake_stale_frame(msg, st, self.frame_age_s)
                if not reason and self.frame_age_s > FRESH_FRAME_BACKLOG_S:
                    reason = "freshness_over_90ms_with_verified_reserve"
        demand = trial.step(raw,car,raw_dt,reason=reason,limit=permitted,approaching_end=approaching_end)
        self.command_trace.update(official_phase=trial.phase, official_goal_kmh=3.6*trial.target,
                                  official_raw_throttle=trial.raw_effort, official_condition=reason,
                                  official_braking_reserve_m=reserve, official_request=demand,
                                  official_approaching_end=approaching_end,
                                  official_raw_a=raw_a, comfort_over_5=trial.comfort_over_5)
        if isinstance(trial, RollingFeedbackTrial) and trial.crossing is not None:
            self.route_trial.setdefault("official_rolling_crossing", trial.crossing)
            if trial.upper_coast_enabled:
                self.command_trace.update(upper_coast_at=trial.upper_coast_at, upper_zero_echo_at=trial.zero_echo_at,
                                          upper_reengaged_at=trial.reengaged_at)
        if hasattr(trial, "coast_gaps"):
            self.command_trace.update(coast_pose_gaps=trial.coast_gaps, coast_awaiting_sync=trial.coast_gap_at,
                                      coast_last_sync=trial.coast_recovered_at)
        if hasattr(trial, "peak_mps") and trial.crossing is not None:
            self.route_trial.setdefault("ordinary_acceleration_entry", trial.crossing)
            self.command_trace.update(ordinary_entry_peak_mps=trial.peak_mps, ordinary_handoff_pedal=trial.handoff_pedal,
                                      ordinary_echo_at=trial.handoff_echo_at, ordinary_release_at=trial.handoff_released_at)
        if trial.started is not None:
            self.route_trial.setdefault("official_start_s",trial.started)
        if trial.result is not None:
            self.route_trial["official_result"] = trial.result
            if trial.emergency:
                return self._hold(msg,st,"official_guard_"+trial.result)
            if trial.started is not None and st.v >= .06:
                if self.official_stop_since is None:
                    self.official_stop_since = clock
                    self.diagnostic_brake = max(self.diagnostic_brake, trial.brake)
                stop_age = clock - self.official_stop_since
                condition, distance = straight_reserve(msg, local, self.profile.path, self.profile.guard)
                self.command_trace["official_exit_reserve_m"] = distance
                if not condition and (not 0. < raw_dt <= MAX_FRAME_BACKLOG_S
                                      or car.gear != GearMode.DRIVE or st.v > STAGE_SPEED_CEILING
                                      or raw_a > 2.7 or (stop_age > .12 and car.throttle > .002)
                                      or (stop_age > .30 and car.brake < .016)):
                    condition = "unconfirmed_service_stop"
                if condition:
                    self.route_trial.setdefault("official_exit_guard", condition)
                    return self._hold(msg, st, "official_exit_guard_" + condition)
                self.frame_age_s = self.frame_backlog.observe(st.sim_t, time.monotonic())
                if self.frame_age_s > MAX_FRAME_BACKLOG_S:
                    return self._brake_stale_frame(msg, st, self.frame_age_s)
            return self._finish_drive_diagnostic(msg,st,dt,out,trial.result)
        if demand is not None:
            throttle,brake=demand
            if throttle and out.vc.brake>0.:
                trial.stop("independent_brake_requested",True)
                return self._hold(msg,st,"official_guard_independent_brake")
            out.vc.throttle = throttle
            out.vc.brake = max(out.vc.brake,brake)
        return out

    def _pace_low_speed_drive(self, st, car, out):
        enabled = (out.vc.gear == car.gear == GearMode.DRIVE and 1.30 <= st.v <= 2.65
                   and out.vc.brake == 0. and car.brake < .01 and out.gap is None
                   and out.v_target > st.v and self.ctrl.lon.trace.get("mode") == "closed_loop")
        throttle = self.low_speed_pacing.limit(st, out.vc.throttle, enabled=enabled)
        if throttle < out.vc.throttle:
            self.ctrl.lon.thr = out.vc.throttle = throttle
            out.note += " 等待低速驱动力建立"
            self.command_trace["low_speed_drive_paced"] = True

    def _straight_calibration_clear(self, msg, st, local, out):
        car = msg.main_vehicle
        return (out.vc.gear == car.gear == GearMode.DRIVE and out.vc.brake == 0. and car.brake < .01
                and out.gap is None and self.frame_age_s <= FRESH_FRAME_BACKLOG_S
                and out.v_target >= 7.75 and self.clearance_cap >= 7.75 and abs(local.e) <= .16
                and self.profile.geometry.max_curvature_ahead(local.s, 18.) <= .005
                and not any(math.hypot(obj.pos_x - st.x, obj.pos_y - st.y) < 30. + 2. * math.hypot(obj.vel_x, obj.vel_y)
                            for obj in msg.obstacles if obj.type not in NON_SOLID))

    def _calibrate_straight_drive(self, msg, st, local, dt, out):
        cal = self.drive_calibration
        car = msg.main_vehicle
        clear = st.v >= 4.5 and self._straight_calibration_clear(msg, st, local, out)
        command = cal.update(st, car.throttle, dt, clear=clear, speed_target=out.v_target)
        if command is not None:
            self.route_trial.setdefault("straight_drive_calibration_entry", round(st.sim_t, 3))
            self.command_trace.update(calibration_throttle=command, calibration_target=cal.target)
            out.vc.throttle = max(out.vc.throttle, command)
            out.note += " 直道动力标定"
        if cal.discovery is not None:
            self.route_trial.setdefault("straight_drive_speed_gain", cal.discovery)
        if cal.rollback_started is not None:
            self.route_trial.setdefault("straight_drive_rollback_start", cal.rollback_started)
        if cal.result is not None:
            self.route_trial.setdefault("straight_drive_calibration_exit", {"sim_t": round(st.sim_t, 3),
                                                                             "reason": cal.result})

    def _finish_drive_diagnostic(self, msg, st, dt, out, reason=None):
        reason = "straight_drive_diagnostic_" + (reason or self.drive_calibration.result)
        if abs(st.v) < .06:
            return self._hold(msg, st, reason)
        # Do not alter the steering, or reduce braking requested by other guards.
        if out.vc.gear == msg.main_vehicle.gear == GearMode.DRIVE:
            self.diagnostic_brake = min(.035, self.diagnostic_brake + .08 * min(.05, dt))
            out.vc.throttle = 0.
            out.vc.brake = max(out.vc.brake, self.diagnostic_brake)
            out.note += " 直道动力标定结束，减速停车"
            self.route_trial["state"] = reason
        return out

    def _probe_straight_coast(self, msg, st, local, dt, out):
        probe = self.coast_probe
        clear = st.v >= 4.0 and self._straight_calibration_clear(msg, st, local, out)
        throttle = probe.limit(st, out.vc.throttle, msg.main_vehicle.throttle, dt, clear=clear)
        if probe.started is not None and probe.phase != "done":
            self.command_trace["straight_coast_phase"] = probe.phase
            out.vc.throttle = throttle
            out.note += " 直道回油复速标定"

    def _straight_pedal_limit(self, out, st, local, car):
        if (not self.straight_speed_trial or out.v_target <= PLANNED_VELOCITY_MPS + .1
                or out.v_target > self.clearance_cap or st.v < 4.4 or abs(st.a) >= .8
                or abs(local.e) > .20 or out.vc.throttle < P.THR_DEAD
                or self.profile.geometry.max_curvature_ahead(local.s, 15.) > .005):
            self.steady_pedal_since = None
            self.pedal_probe_cancelled |= self.pedal_probe_started is not None
            return P.THR_MAX
        if not self.probe_straight_pedal or self.pedal_probe_cancelled:
            return .034
        if self.pedal_probe_started is None:
            if (car.throttle < .033 or car.brake >= .01 or out.gap is not None
                    or out.vc.brake > 0. or st.v > 4.95 or abs(st.a) > .25):
                self.steady_pedal_since = None
                return .034
            if self.steady_pedal_since is None:
                self.steady_pedal_since = st.sim_t
            if st.sim_t - self.steady_pedal_since < .75:
                return .034
            self.pedal_probe_started = st.sim_t
            self.route_trial["straight_pedal_probe_start"] = {
                "sim_t": round(st.sim_t, 3), "speed_mps": round(st.v, 3), "throttle_feedback": car.throttle}
        if (st.sim_t - self.pedal_probe_started >= 4. or car.brake >= .01 or out.vc.brake > 0.
                or out.gap is not None or out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE):
            self.pedal_probe_cancelled = True
            return .034
        self.route_trial["straight_pedal_probe_frames"] = self.route_trial.get("straight_pedal_probe_frames", 0) + 1
        return .036

    def _track_falling_speed_cap(self, out, st, car, dt):
        previous = self.approach_brake
        self.approach_brake = 0.
        if (out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE
                or out.gap is not None or out.v_target <= 0.):
            return
        upcoming = self.profile.braking_preview_at(st.s, st.v)
        target = out.v_target
        if self.clearance_cap <= target:
            upcoming = min(upcoming, self.clearance_cap)
            target = self.profile.limit_at(st.s)
        self.approach_brake = _curve_approach_brake(st, target, upcoming, previous, dt)
        if out.vc.brake >= self.approach_brake:
            return
        if previous == 0.:
            self.ctrl.lon.sync_to(st.v)
        self.ctrl.lon.thr = out.vc.throttle = 0.
        self.ctrl.lon.brk = out.vc.brake = self.approach_brake
        out.note += " 弯前连续减速"
        self.route_trial["approach_brake_frames"] = self.route_trial.get("approach_brake_frames", 0) + 1

    def record_control_sent(self, control, car, sim_t, sent_at):
        self.backlog_brake_feedback.record_command(
            control, car, sim_t, sent_at, backlog_braking=self.backlog_recovery.since is not None)
        if getattr(self, "echo_freshness", None) is not None:
            self.echo_freshness.record(control, car, sim_t, sent_at)
        if self.preturn_freshness is not None and self.observed_index is not None and self.observed_index < self.turn_index:
            self.preturn_freshness.record(control, car, sim_t, sent_at, probe=self.preturn_coast)

    def _release_rolling_brake(self, out, car, dt):
        if out.vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE or out.v_target <= 0.:
            self.rolling_brake = None
            return
        self.rolling_brake = max(0., self.rolling_brake - .50 * dt)
        if self.rolling_brake == 0. and car.brake < .02:
            self.rolling_brake = None
            return
        self.ctrl.lon.thr = out.vc.throttle = 0.
        self.ctrl.lon.brk = out.vc.brake = max(out.vc.brake, self.rolling_brake)
        out.note += " 遥测恢复后缓释制动"

    def _control_restart(self, out, msg, st, local, dt):
        self.trim = 0.
        start, checkpoint, advanced_at = self.restart_progress
        if st.s - checkpoint >= .20:
            self.restart_progress = start, st.s, st.sim_t
        elif st.sim_t - advanced_at >= 4.0:
            self.restart_progress = None
            self.route_trial["restart_no_progress"] = {"sim_t": round(st.sim_t, 3), "s_m": round(st.s, 3)}
            return self._hold(msg, st, "turn_restart_no_forward_progress")

        self.route_trial["restart_frames"] = self.route_trial.get("restart_frames", 0) + 1
        if out.vc.gear != GearMode.DRIVE or msg.main_vehicle.gear != GearMode.DRIVE:
            return self._hold(msg, st, "turn_restart_drive_feedback_lost")
        if out.vc.brake == 0.:
            steer = self.restart_pp.steering(self.profile.path, self.profile.geometry, local.s, st.v,
                                             st.yaw, dt, st.x, st.y)
            out.vc.steering = _restart_steering(steer)
            out.note = "驻车恢复后低速导向"
        if getattr(self, "route_driver", None) is not None:
            target = min(RESTART_CREEP_TARGET_MPS, out.v_target, self.profile.braking_preview_at(st.s, st.v))
            out.vc.throttle = self.route_driver.metered_restart(
                st, msg.main_vehicle, target, out.vc.steering, out.vc.brake, dt)
            self.command_trace.update(turn_restart_target_mps=target, turn_restart_pedal=out.vc.throttle)
        self.restart_pp.prev_steer = out.vc.steering
        self.experimental_pp.prev_steer = out.vc.steering
        if st.s - start >= .45 and st.v >= RESTART_SPEED_MPS:
            self.restart_progress = None
        return out

    def _brake_stale_frame(self, msg, st, age):
        now = time.monotonic()
        terminal = self.backlog_recovery.reject(age, now)
        if terminal:
            self.stop_reason = "turn_sdk_frame_stale"
        self.route_trial["state"] = self.stop_reason or "braking_for_sdk_backlog"
        self.frame_conflict = {"kind": "stale_sdk_frame"}
        self.route_trial.setdefault("first_stale_frame", {"sim_t": round(st.sim_t, 3),
                                                          "backlog_s": round(age, 3) if math.isfinite(age) else None})
        self.route_trial["stale_brake_frames"] = self.route_trial.get("stale_brake_frames", 0) + 1
        self.trim = 0.
        self.approach_brake = 0.
        self.pedal_probe_cancelled |= self.pedal_probe_started is not None
        if getattr(self, "high_speed_trial", None) is not None:
            self.high_speed_trial.stop("stale_telemetry", True)
            self.route_trial["high_speed_cruise"] = self.high_speed_trial.summary_dict()
        if self.drive_calibration is not None:
            self.drive_calibration.stop("stale_telemetry")
        if getattr(self, "history_trial", None) is not None:
            self.history_trial.stop("stale_telemetry")
        if getattr(self, "official_trial", None) is not None:
            self.official_trial.stop("stale_telemetry",True)
        if self.coast_probe is not None and self.coast_probe.started is not None:
            self.coast_probe.phase = "done"
        self.rolling_brake = None
        self.rolling_fresh = RollingFreshness() if self.rolling_backlog_recovery and not terminal else None
        self.park_since = None
        self.guard_pause = TurnGuardPause(can_rearm=self.rearmed_station is None or st.s - self.rearmed_station > 2.)
        # Old speed samples are not a basis for shifting gears or resuming.
        gear = msg.main_vehicle.gear
        stale_brk = .068 if getattr(self, "route_driver", None) is not None else .13
        steering = 0.0
        clear = getattr(self, "last_clear_turn_command", None)
        if (not terminal and gear == GearMode.DRIVE and .16 < age <= .30 and clear is not None
                and 0.0 <= now - clear[0] <= .30
                and 0.0 <= st.s - clear[1] <= max(.30, st.v * .30)):
            # The preceding fresh frame verified the swept stopping corridor.
            # Still withhold throttle. Briefly preserve the checked steering
            # and start service braking without requesting a gear change.
            stale_brk = .058
            steering = clear[2]
            self.route_trial["brief_backlog_brake_frames"] = self.route_trial.get("brief_backlog_brake_frames", 0) + 1
        return TaskOutput(VehicleControl(gear=gear, throttle=0., brake=stale_brk, steering=steering),
                          note="遥测积压，保持当前档位安全制动")

    def _step_guard_pause(self, msg, st, conflict):
        self.trim = 0.
        self.approach_brake = 0.
        self.pedal_probe_cancelled |= self.pedal_probe_started is not None
        if getattr(self, "high_speed_trial", None) is not None:
            self.high_speed_trial.stop("safety_guard", True)
            self.route_trial["high_speed_cruise"] = self.high_speed_trial.summary_dict()
        if self.drive_calibration is not None:
            self.drive_calibration.stop("safety_guard")
        if self.history_trial is not None:
            self.history_trial.stop("safety_guard")
        if self.official_trial is not None:
            self.official_trial.stop("safety_guard",True)
        if self.coast_probe is not None and self.coast_probe.started is not None:
            self.coast_probe.phase = "done"
        self.rolling_brake = None
        if conflict is not None:
            self.route_trial["guarded_rollout_refusals"] = self.route_trial.get("guarded_rollout_refusals", 0) + 1
            record = dict(conflict, sim_t=round(st.sim_t, 3), s_m=round(st.s, 3),
                          xy=[round(st.x, 3), round(st.y, 3)], speed_mps=round(st.v, 3))
            self.route_trial.setdefault("first_guard_refusal", record)
            if conflict.get("prediction_s") == 0. and conflict["kind"] == "published_footprint_clearance":
                self.route_trial.setdefault("first_current_footprint_refusal", record)
        if self.guard_pause is None:
            self.guard_pause = TurnGuardPause(can_rearm=self.rearmed_station is None or st.s - self.rearmed_station > 2.)
        feedback = msg.main_vehicle
        steering = feedback.steering if hasattr(self.profile.path, "braking_curvature_at") else 0.
        if (self.local is not None and hasattr(self.profile.path, "braking_curvature_at")
                and self.frame_age_s <= FRESH_FRAME_BACKLOG_S and abs(st.v) >= .06):
            self.experimental_pp.prev_steer = steering
            local = self.local
            steering = self.experimental_pp.steering(self.profile.path, self.profile.geometry, local.s,
                                                     st.v, st.yaw, 1. / 30., st.x, st.y)
        paused = self.guard_pause.step(st, feedback, conflict, now=time.monotonic(), retained_steering=steering)
        if paused is None:
            self.rearmed_station = st.s
            self.guard_pause = None
            self.ctrl.lon.reset()
            if getattr(self, "route_driver", None) is not None:
                self.route_driver.reset_restart()
            self.experimental_pp.reset()
            self.restart_pp.reset()
            self.restart_progress = st.s, st.s, st.sim_t
            self.route_trial.setdefault("drive_rearm_events", []).append(
                {"sim_t": round(st.sim_t, 3), "route_s_m": round(st.s, 3),
                 "checkpoint_distance_m": round(st.d_goal, 3), "gear_feedback": msg.main_vehicle.gear.name})
        elif paused.failure:
            self.stop_reason = paused.failure
            self.route_trial["state"] = paused.failure
        else:
            self.route_trial["state"] = "waiting_guard_clearance"
        return paused
