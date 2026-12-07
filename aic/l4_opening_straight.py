"""Opt-in early upshift on the public L4 opening straight."""

import math
import time
from dataclasses import replace

from metacar import GearMode

from .continuous import _GOAL_TOL
from .high_speed_cruise import high_speed_straight_reserve


class OpeningStraight:
    ceiling_mps = 6.5
    handoff_decel_mps2 = 1.5

    def __init__(self, end_s, guard, path, geometry, cruise):
        self.end_s = end_s
        self.guard = guard
        self.path = path
        self.geometry = geometry
        self.cruise = cruise
        self.engaged = False
        self.retired = False
        self.target = None
        self.selected = False
        self.reserve = None
        self.reason = None
        self.evidence = {"ceiling_mps": self.ceiling_mps, "active_frames": 0, "veto_frames": {}}

    def prepare(self, msg, st, dt, age, max_age):
        self.target = self.reserve = self.reason = None
        self.selected = False
        if self.retired:
            return
        if not self.engaged and not (4.65 <= st.v <= 4.82 and abs(st.a) <= .45):
            return
        car = msg.main_vehicle
        if (not all(map(math.isfinite, (st.s, st.x, st.y, st.yaw, st.e, st.v, st.a, dt, age)))
                or dt <= 0 or age > max_age or car.gear != GearMode.DRIVE
                or not math.isclose(car.length, self.guard.body.length, abs_tol=.005)
                or not math.isclose(car.width, self.guard.body.width, abs_tol=.005)):
            self.reason = "pose_gear_or_freshness"
            return
        room = max(0., self.end_s - st.s - _GOAL_TOL - .45 * max(st.v, 0.))
        if not self.engaged and room < 2.4 * self.ceiling_mps:
            self.reason = "short_entry_window"
            return
        if abs(st.e) > .21 or self.geometry.max_curvature_ahead(st.s, 13.) > .013:
            self.reason = "alignment_or_curvature"
            return
        target = min(self.ceiling_mps, math.sqrt(self.cruise**2 + 2 * self.handoff_decel_mps2 * room))
        # Size both swept corridors and the moving-obstacle horizon for the proposed speed.
        self.reason, self.reserve = high_speed_straight_reserve(
            msg, replace(st, v=max(st.v, target)), self.path, self.guard)
        if not self.reason:
            self.target = target

    def speed_command(self, base, source):
        if self.target is not None and source == "configured_cruise" and self.target >= base:
            self.selected = True
            return self.target, "l4_guarded_opening_straight"
        return base, source

    def apply(self, driver, msg, st, dt, out, *, probe, backlog, max_age):
        if self.retired:
            return
        car = msg.main_vehicle
        reason = self.reason
        if self.selected:
            # Recheck freshness after the geometry sweep and the ordinary controller.
            if backlog.observe(st.sim_t, time.monotonic()) > max_age:
                reason = "late_after_sweep"
            elif (out.gap is not None or out.vc.gear != GearMode.DRIVE or out.vc.brake > 0.
                  or car.brake >= .01 or probe or out.v_target <= 0.):
                reason = "ordinary_control_or_feedback"
            elif not self.engaged and out.v_target < 5.55:
                reason = "low_effective_target"
            else:
                before = driver.controller.regime
                out.vc.throttle, out.vc.brake = driver.step(
                    msg, st, st, car, out, upcoming_target=out.v_target, geometry=self.geometry, dt=dt)
                self.engaged = True
                self.evidence["active_frames"] += 1
                if before == "gear1" and driver.controller.regime == "upshift":
                    self.evidence.setdefault("first_upshift", {
                        "sim_t": round(st.sim_t, 3), "s_m": round(st.s, 3),
                        "reserve_m": round(self.reserve, 3), "target_mps": round(out.v_target, 3)})
                return
        if reason:
            counts = self.evidence["veto_frames"]
            counts[reason] = counts.get(reason, 0) + 1
        if self.engaged:
            # Yield to the original controls for the rest of this element. Never resume
            # a partially issued high-pedal pulse after losing the verified corridor.
            self.retired = True
            # The next sample may be in a new SDK element with a reset clock.
            driver._prev_clock_v = None
            if driver.controller.regime == "upshift":
                driver.controller.reset()
            if not probe:
                out.vc.throttle = 0.
            if self.reason or reason == "late_after_sweep":
                out.vc.throttle = 0.
                out.vc.brake = max(out.vc.brake, .05)
            self.evidence["yielded"] = {"sim_t": round(st.sim_t, 3), "reason": reason or "route_constraint"}
