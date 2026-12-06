"""Opt-in L4 stage-2 timing trial. The established settlement candidate is separate."""

from __future__ import annotations

import math
import time

from metacar import GearMode, VehicleControl

from . import params as P
from .continuous import _GOAL_TOL, ContinuousTask
from .continuous_recovery import ContinuousSkipRetryProbe
from .controller import VehicleState
from .l4_forward_envelope import ForwardEnvelope
from .l4_turn_pause import TurnGuardPause
from .l4_turn_profile import L4TurnProfile, PLANNED_VELOCITY_MPS
from .parking_plan import VehicleFootprint
from .path_tools import AdaptivePurePursuit
from .tasks import TaskOutput


TURN_NAME = "连续转弯"


def _original_steering_on_straight(path, s):
    start, end = max(0., s - 1.5), min(path.length, s + 9.0)
    ax, ay = path.point_at(start)
    bx, by = path.point_at(end)
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    if length < 3.:
        return True
    for i in range(1, 11):
        x, y = path.point_at(start + (end - start) * i / 11)
        if abs(dx * (y - ay) - dy * (x - ax)) > .09 * length:
            return False
    return True


def _bounded_cruise_trim(out, st, feedback, *, curvature, previous_trim, dt):
    cruise_eligible = (out.vc.gear == GearMode.DRIVE and feedback.gear == GearMode.DRIVE
                       and out.gap is None and out.vc.brake == 0. and feedback.brake < .01
                       and out.vc.throttle >= P.THR_DEAD and st.v >= 4.0 and abs(st.a) < 1.25
                       and abs(st.e) <= .20 and curvature <= .014)
    if not cruise_eligible:
        return 0.
    deficit = max(0., out.v_target - st.v - .12)
    desired = min(.004, P.THR_MAX - out.vc.throttle, .012 * deficit)
    return max(0., min(desired, previous_trim + .004 * dt))


class L4CleanTurnTrial(ContinuousTask):
    """Evaluate a no-skip solution through the first continuous turn."""

    def __init__(self, path, goal, sp, *, static):
        super().__init__(path, goal, sp, static=static)
        self.route_trial = {"state": "profile_unavailable", "experimental": True}
        self.profile = None
        self.local = None
        self.trim = 0.
        self.stop_reason = None
        self.park_since = None
        self.guard_pause = None
        self.rearmed_station = None
        self.experimental_pp = AdaptivePurePursuit(k_k=sp.k_k, k_steer=sp.k_steer)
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
            self.profile = L4TurnProfile(section, initial, guard, sp, lambda s: baseline_speed(0, s)[0])
        except ValueError as exc:
            self.route_trial["refusal"] = str(exc)
        else:
            self.route_trial.update(self.profile.evidence, state="profile_ready", trim_frames=0,
                                    baseline_steering_frames=0)

    @property
    def acceptance(self):
        return dict(super().acceptance, l4_clean_turn_trial=self.route_trial)

    def _route_speed_command(self, section, s):
        baseline, source = super()._route_speed_command(section, s)
        if self.profile is None or self.observed_index != self.turn_index or self.local is None:
            return baseline, source
        return self.profile.limit_at(s), "l4_verified_turn_profile"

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
        control = (VehicleControl(gear=gear, throttle=0., brake=.13)
                   if abs(st.v) >= .06 else VehicleControl(gear=GearMode.PARKING))
        self.route_trial["state"] = self.stop_reason
        # A local research stop never claims an SDK settlement or a score.
        return TaskOutput(control, note=self.stop_reason, failure=self.stop_reason if stable else "")

    def step(self, msg, st, dt):
        self.local = None
        if self.stop_reason:
            return self._hold(msg, st, self.stop_reason)
        index = self.observed_index
        if index is not None and index > self.turn_index:
            return self._hold(msg, st, "turn_completed_checkpoint_observed"
                              if self.turn_index in self.elements_completed else "turn_transition_without_checkpoint")
        if index != self.turn_index:
            return super().step(msg, st, dt)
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
        if st.v > PLANNED_VELOCITY_MPS + .20:
            self.trim = 0.
            return TaskOutput(self.ctrl.brake_cmd(.13), note="连续转弯实速越过实验护栏")
        guarded = self.profile.is_guarded_ahead(st)
        if not guarded and self.guard_pause is None:
            self.trim = 0.
            return super().step(msg, st, dt)
        self.local = self.profile.state_on_profile(st) if guarded else None
        original_steering = _original_steering_on_straight(self.path, st.s)
        if self.local is None:
            conflict = {"kind": "unverified_local_projection"}
        else:
            # Check the actual reference that will be used for steering. On a
            # published straight, smoothing should not create a lateral manoeuvre.
            reference, roll_state = (self.path, st) if original_steering else (self.profile.path, self.local)
            conflict = self.profile.guard.first_stop_conflict(msg, roll_state, reference, max(.35, st.v))
        if conflict is not None or self.guard_pause is not None:
            paused = self._step_guard_pause(msg, st, conflict)
            if paused is not None:
                return paused

        out = super().step(msg, st, dt)
        if self.blocked is not None:
            self.trim = 0.
            return out
        local = self.local
        self.route_trial["live_profile_frames"] += 1
        self.route_trial["state"] = "running_profile"
        if out.vc.gear == GearMode.DRIVE:
            if original_steering:
                self.experimental_pp.prev_steer = out.vc.steering
                self.route_trial["baseline_steering_frames"] += 1
                out.note += " steering_source=original_straight"
            else:
                out.vc.steering = self.experimental_pp.steering(self.profile.path, self.profile.geometry, local.s,
                                                                st.v, st.yaw, dt, st.x, st.y)
        self.trim = _bounded_cruise_trim(out, local, car, previous_trim=self.trim, dt=dt,
                                         curvature=self.profile.geometry.max_curvature_ahead(local.s, 7.0))
        if self.trim > 0.:
            self.route_trial["trim_frames"] += 1
            out.vc.throttle = min(P.THR_MAX, out.vc.throttle + self.trim)
        return out

    def _step_guard_pause(self, msg, st, conflict):
        self.trim = 0.
        if conflict is not None:
            self.route_trial["guarded_rollout_refusals"] = self.route_trial.get("guarded_rollout_refusals", 0) + 1
            record = dict(conflict, sim_t=round(st.sim_t, 3), s_m=round(st.s, 3),
                          xy=[round(st.x, 3), round(st.y, 3)], speed_mps=round(st.v, 3))
            self.route_trial.setdefault("first_guard_refusal", record)
            if conflict.get("prediction_s") == 0. and conflict["kind"] == "published_footprint_clearance":
                self.route_trial.setdefault("first_current_footprint_refusal", record)
        if self.guard_pause is None:
            self.guard_pause = TurnGuardPause(can_rearm=self.rearmed_station is None or st.s - self.rearmed_station > 2.)
        paused = self.guard_pause.step(st, msg.main_vehicle, conflict, now=time.monotonic())
        if paused is None:
            self.rearmed_station = st.s
            self.guard_pause = None
            self.ctrl.lon.reset()
            self.experimental_pp.reset()
        elif paused.failure:
            self.stop_reason = paused.failure
            self.route_trial["state"] = paused.failure
        else:
            self.route_trial["state"] = "waiting_guard_clearance"
        return paused
