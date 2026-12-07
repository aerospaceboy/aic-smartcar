"""Independent high-speed longitudinal identification, control, and safety supervision.

Separates comfort bonus accounting (|a| <= 5 m/s^2, recorded truthfully without
filtering or aborting) from physical safety boundaries (swept braking corridor,
prohibited-line/obstacle clearance, stage speed cap, GNSS continuity, telemetry
freshness, and sustained runaway-acceleration protection).
"""

from __future__ import annotations

import math

from .official_feedback_trial import example_pedals, straight_reserve

COMFORT_ACCEL_LIMIT_MPS2 = 5.0
SERVICE_DECEL_MPS2 = 1.35
REACTION_BUDGET_S = 0.52
MAX_TELEMETRY_DT_S = 0.16
BASELINE_SPEED_MPS = 4.784
BASELINE_HOLD_S = 0.65
APPROACH_FAST_SLEW_PER_S = 0.50
APPROACH_FAST_UNTIL_PEDAL = 0.76
APPROACH_HIGH_SLEW_PER_S = 0.12
SERVICE_BRAKE_SLEW_PER_S = 0.18
SERVICE_BRAKE_MAX = 0.10
INSTANT_RUNAWAY_ACCEL_MPS2 = 16.0
SUSTAINED_RUNAWAY_ACCEL_MPS2 = 6.0
SUSTAINED_RUNAWAY_DURATION_S = 0.45
OVERSPEED_TORQUE_MARGIN_MPS = 1.05
OVERSPEED_TORQUE_DURATION_S = 0.28


def high_speed_stopping_reserve(speed_mps: float) -> tuple[float, float]:
    """Conservative straight-line service stopping distance at measured speed."""
    v = max(0.35, float(speed_mps))
    distance = max(12.0, REACTION_BUDGET_S * v + (v * v) / (2.0 * SERVICE_DECEL_MPS2) + 2.5)
    horizon = REACTION_BUDGET_S + v / SERVICE_DECEL_MPS2 + 0.5
    return distance, horizon


def high_speed_straight_reserve(msg, local, path, guard, *, preview_seconds: float = 0.0) -> tuple[str, float]:
    """Verify whole-vehicle swept lane/line/obstacle clearance over high-speed stopping distance."""
    # Reuse the validated swept-corridor geometry check, upgrading reserve distance if faster.
    reason, base_reserve = straight_reserve(msg, local, path, guard, preview_seconds=preview_seconds)
    req_dist, _ = high_speed_stopping_reserve(local.v)
    req_dist += max(0.35, local.v) * preview_seconds
    if reason or req_dist <= base_reserve:
        return reason, max(base_reserve, req_dist)
    # Check any extra distance beyond base_reserve along the route.
    if local.s + req_dist >= path.length:
        return "route_end_before_braking_reserve", req_dist
    step_m = 0.5
    s_probe = local.s + base_reserve
    while s_probe <= local.s + req_dist + 1e-6:
        pose = guard.route_pose(path, local, min(path.length, s_probe))
        if guard.lane_at(pose) is None or not guard._clear_lines(pose, guard.line_car):
            return "road_or_stop_line_in_reserve", req_dist
        s_probe += step_m
    return "", req_dist


class NonlinearHighSpeedController:
    """Piecewise gain-scheduled longitudinal controller for >17.22 km/h cruising.

    Addresses the plateau/threshold nonlinearity where throttle in [0.026, ~0.80]
    produces zero net acceleration above 4.784 m/s:
    - Below 4.85 m/s when target <= 4.90 m/s: delegates to normal low-speed regime.
    - When target > 4.95 m/s: uses high-regime feedforward + proportional error
      above a configurable hold floor, smoothly rolling off in a narrow band near
      target speed and applying gentle service braking only above target + deadband.
    """

    def __init__(
        self,
        *,
        engage_pedal: float = 0.825,
        hold_floor: float = 0.806,
        kp_up: float = 0.065,
        kp_near: float = 0.22,
        rolloff_band_mps: float = 0.45,
        brake_deadband_mps: float = 0.40,
        kp_brake: float = 0.08,
        pulse_smoothing: bool = False,
    ):
        self.engage_pedal = engage_pedal
        self.hold_floor = hold_floor
        self.kp_up = kp_up
        self.kp_near = kp_near
        self.rolloff_band_mps = rolloff_band_mps
        self.brake_deadband_mps = brake_deadband_mps
        self.kp_brake = kp_brake
        self.pulse_smoothing = pulse_smoothing
        self.engaged_upper = False

    def compute(self, v_mps: float, v_target_mps: float, a_mps2: float = 0.0) -> tuple[float, float]:
        err = v_target_mps - v_mps
        if v_target_mps <= 4.95:
            self.engaged_upper = False
            if err < -0.25:
                return 0.0, min(SERVICE_BRAKE_MAX, (-err - 0.20) * self.kp_brake)
            return min(0.036, max(0.0, 0.024 + 0.02 * err)), 0.0

        if v_mps >= 5.15:
            self.engaged_upper = True
        elif v_mps < 4.82:
            self.engaged_upper = False

        if err < -self.brake_deadband_mps:
            brk = min(SERVICE_BRAKE_MAX, (-err - self.brake_deadband_mps) * self.kp_brake)
            return 0.0, brk
        if err <= 0.0:
            # Inside [v_target, v_target + deadband]: coast or soft hold modulation
            frac = max(0.0, 1.0 + err / max(0.10, self.brake_deadband_mps))
            return self.hold_floor * frac if frac > 0.55 else 0.0, 0.0
        if err < self.rolloff_band_mps:
            # Smooth transition band approaching target speed from below
            ratio = err / self.rolloff_band_mps
            base = self.hold_floor if self.engaged_upper else self.engage_pedal
            thr = base * (0.85 + 0.15 * ratio) + self.kp_near * err * 0.15
            return min(0.96, max(0.0, thr)), 0.0

        base = self.hold_floor if self.engaged_upper else self.engage_pedal
        thr = base + self.kp_up * (err - self.rolloff_band_mps)
        if self.pulse_smoothing and not self.engaged_upper and a_mps2 > 3.2:
            # Optional transient damping during initial upper-regime engagement
            thr = min(thr, self.hold_floor)
        return min(0.96, max(0.0, thr)), 0.0


class HighSpeedCruiseTrial:
    """Straight-road sustained high-speed experiment with independent safety supervisor."""

    THRESHOLDS_KMH = (18.0, 20.0, 22.0, 24.0, 25.0, 28.0, 29.5)

    def __init__(
        self,
        mode: str = "official",
        target_kmh: float = 30.0,
        *,
        hold_duration_s: float = 14.5,
        engage_pedal: float = 0.825,
        hold_floor: float = 0.806,
        pulse_smoothing: bool = False,
    ):
        if mode not in ("official", "nonlinear", "constant_probe"):
            raise ValueError(f"Unsupported high-speed mode: {mode}")
        if not 19.0 <= target_kmh <= 35.0:
            raise ValueError(f"Unsupported target_kmh: {target_kmh}")
        self.mode = mode
        self.target_kmh = float(target_kmh)
        self.target_mps = self.target_kmh / 3.6
        self.ceiling_mps = min(12.5, max(30.0 / 3.6 + 1.05, self.target_mps + 1.15))
        self.stage_speed_cap_mps = min(13.0, self.target_mps + 1.35)
        self.hold_duration_s = float(hold_duration_s)
        self.nonlinear = NonlinearHighSpeedController(
            engage_pedal=engage_pedal,
            hold_floor=hold_floor,
            pulse_smoothing=pulse_smoothing,
        )

        self.phase = "waiting_baseline"
        self.first_seen_t = None
        self.baseline_ready_since = None
        self.cruise_started_t = None
        self.cruise_started_s = None
        self.service_stop_started_t = None
        self.result = None
        self.emergency = False

        self.command_thr = 0.0
        self.command_brk = 0.0
        self.raw_desired_thr = 0.0
        self.raw_desired_brk = 0.0

        # Independent comfort scoring metrics (never abort the experiment)
        self.comfort_over_5_frames = 0
        self.raw_a_min = 0.0
        self.raw_a_max = 0.0
        self.exceedances = []

        # Safety supervisor timers
        self._runaway_accel_since = None
        self._overspeed_torque_since = None
        self.last_pose = None  # (clock_s, x, y, v_mps, s_m)
        self.max_gnss_Step_mismatch_m = 0.0
        self.freshness_90ms_warnings = 0

        # Dynamical identification telemetry
        self.peak_sdk_mps = 0.0
        self.peak_gnss_mps = 0.0
        self._active_windows = {k: None for k in self.THRESHOLDS_KMH}
        self.best_windows = {str(k): None for k in self.THRESHOLDS_KMH}
        self.regime_events = []
        self._crossed_20_kmh = False
        self._dropped_below_19_after_20 = False

    @classmethod
    def from_spec(cls, spec: str) -> "HighSpeedCruiseTrial":
        """Parse spec strings like 'official-30', 'official-25', 'nonlinear-25', 'nonlinear-30-smooth'."""
        parts = spec.strip().split("-")
        if len(parts) < 2:
            raise ValueError(f"Invalid high-speed trial spec: {spec}")
        mode = parts[0]
        target_kmh = float(parts[1])
        smooth = "smooth" in parts[2:]
        hold_floor = 0.806
        engage_pedal = 0.825
        for token in parts[2:]:
            if token.startswith("floor"):
                hold_floor = float("0." + token.removeprefix("floor"))
            elif token.startswith("eng"):
                engage_pedal = float("0." + token.removeprefix("eng"))
        return cls(
            mode=mode,
            target_kmh=target_kmh,
            engage_pedal=engage_pedal,
            hold_floor=hold_floor,
            pulse_smoothing=smooth,
        )

    def stop(self, reason: str, emergency: bool = False) -> None:
        if self.result is None:
            self.result = reason
            self.emergency = bool(emergency)
        if emergency:
            self.command_thr = 0.0

    def _record_comfort_and_windows(self, st, car, raw_a: float, gnss_v: float) -> None:
        self.raw_a_min = min(self.raw_a_min, raw_a)
        self.raw_a_max = max(self.raw_a_max, raw_a)
        self.peak_sdk_mps = max(self.peak_sdk_mps, st.v)
        if math.isfinite(gnss_v):
            self.peak_gnss_mps = max(self.peak_gnss_mps, gnss_v)
        if abs(raw_a) > COMFORT_ACCEL_LIMIT_MPS2:
            self.comfort_over_5_frames += 1
            if len(self.exceedances) < 80:
                self.exceedances.append({
                    "sim_t": round(st.sim_t, 4),
                    "s_m": round(st.s, 3),
                    "v_mps": round(st.v, 3),
                    "raw_a_mps2": round(raw_a, 3),
                    "cmd_thr": round(self.command_thr, 4),
                    "echo_thr": round(float(car.throttle), 4),
                    "echo_brk": round(float(car.brake), 4),
                    "phase": self.phase,
                })

        v_kmh = st.v * 3.6
        if self.phase == "cruise":
            if not self._crossed_20_kmh and v_kmh >= 20.0:
                self._crossed_20_kmh = True
                self.regime_events.append({
                    "event": "crossed_20kmh",
                    "sim_t": round(st.sim_t, 4),
                    "s_m": round(st.s, 3),
                    "v_kmh": round(v_kmh, 3),
                    "raw_a_mps2": round(raw_a, 3),
                    "cmd_thr": round(self.command_thr, 4),
                    "echo_thr": round(float(car.throttle), 4),
                })
            elif self._crossed_20_kmh and not self._dropped_below_19_after_20 and v_kmh < 18.5:
                self._dropped_below_19_after_20 = True
                self.regime_events.append({
                    "event": "dropped_below_18_5kmh_after_20",
                    "sim_t": round(st.sim_t, 4),
                    "s_m": round(st.s, 3),
                    "v_kmh": round(v_kmh, 3),
                    "raw_a_mps2": round(raw_a, 3),
                    "cmd_thr": round(self.command_thr, 4),
                    "echo_thr": round(float(car.throttle), 4),
                })

        powered_clean = self.phase in ("cruise", "service_stop") and float(car.brake) <= 0.005
        for thr_kmh in self.THRESHOLDS_KMH:
            win = self._active_windows[thr_kmh]
            if powered_clean and v_kmh >= thr_kmh:
                if win is None:
                    self._active_windows[thr_kmh] = {
                        "start_t": st.sim_t,
                        "end_t": st.sim_t,
                        "start_x": st.x,
                        "start_y": st.y,
                        "end_x": st.x,
                        "end_y": st.y,
                        "frames": 1,
                        "speeds_kmh": [v_kmh],
                        "echo_min": float(car.throttle),
                        "echo_max": float(car.throttle),
                        "max_brk_echo": float(car.brake),
                        "a_min": raw_a,
                        "a_max": raw_a,
                    }
                else:
                    win["end_t"] = st.sim_t
                    win["end_x"] = st.x
                    win["end_y"] = st.y
                    win["frames"] += 1
                    win["speeds_kmh"].append(v_kmh)
                    win["echo_min"] = min(win["echo_min"], float(car.throttle))
                    win["echo_max"] = max(win["echo_max"], float(car.throttle))
                    win["max_brk_echo"] = max(win["max_brk_echo"], float(car.brake))
                    win["a_min"] = min(win["a_min"], raw_a)
                    win["a_max"] = max(win["a_max"], raw_a)
            elif win is not None:
                self._finalize_window(thr_kmh, win)
                self._active_windows[thr_kmh] = None

    def _finalize_window(self, thr_kmh: float, win: dict) -> None:
        dur = win["end_t"] - win["start_t"]
        dist = math.hypot(win["end_x"] - win["start_x"], win["end_y"] - win["start_y"])
        speeds = sorted(win["speeds_kmh"])
        med = speeds[len(speeds) // 2]
        gnss_kmh = (dist / dur * 3.6) if dur > 0.05 else med
        summary = {
            "duration_s": round(dur, 4),
            "distance_m": round(dist, 3),
            "frames": win["frames"],
            "sdk_median_kmh": round(med, 3),
            "sdk_min_kmh": round(speeds[0], 3),
            "sdk_max_kmh": round(speeds[-1], 3),
            "gnss_mean_kmh": round(gnss_kmh, 3),
            "echo_thr_range": [round(win["echo_min"], 4), round(win["echo_max"], 4)],
            "max_brake_echo": round(win["max_brk_echo"], 4),
            "raw_a_range": [round(win["a_min"], 3), round(win["a_max"], 3)],
        }
        key = str(thr_kmh)
        prev = self.best_windows[key]
        if prev is None or summary["duration_s"] > prev["duration_s"]:
            self.best_windows[key] = summary

    def flush_windows(self) -> None:
        for thr_kmh, win in list(self._active_windows.items()):
            if win is not None:
                self._finalize_window(thr_kmh, win)
                self._active_windows[thr_kmh] = None

    def summary_dict(self) -> dict:
        self.flush_windows()
        return {
            "mode": self.mode,
            "target_kmh": self.target_kmh,
            "phase": self.phase,
            "result": self.result,
            "emergency": self.emergency,
            "cruise_started_t": round(self.cruise_started_t, 3) if self.cruise_started_t is not None else None,
            "cruise_started_s_m": round(self.cruise_started_s, 3) if self.cruise_started_s is not None else None,
            "peak_sdk_kmh": round(self.peak_sdk_mps * 3.6, 3),
            "peak_gnss_kmh": round(self.peak_gnss_mps * 3.6, 3),
            "comfort_over_5_frames": self.comfort_over_5_frames,
            "raw_a_range_mps2": [round(self.raw_a_min, 3), round(self.raw_a_max, 3)],
            "exceedances": self.exceedances,
            "best_sustained_windows_by_kmh": self.best_windows,
            "regime_events": self.regime_events,
            "max_gnss_step_mismatch_m": round(self.max_gnss_Step_mismatch_m, 4),
            "freshness_90ms_warnings": self.freshness_90ms_warnings,
        }

    def step(
        self,
        st,
        car,
        raw_dt: float,
        *,
        raw_a: float,
        reason: str,
        permitted_mps: float,
        approaching_end: bool = False,
        frame_age_s: float = 0.0,
    ) -> tuple[float, float] | None:
        """Advance one control tick.

        Returns `(throttle, brake)` during active cruise/service_stop, `None` while
        waiting for baseline 17.22 km/h entry or after stopping.
        """
        if self.first_seen_t is None:
            self.first_seen_t = st.sim_t

        gnss_v = st.v
        if self.last_pose is not None and raw_dt > 0.0:
            _, px, py, pv, _ = self.last_pose
            dist = math.hypot(st.x - px, st.y - py)
            gnss_v = dist / raw_dt
            expected = 0.5 * (pv + st.v) * raw_dt
            mismatch = abs(dist - expected)
            self.max_gnss_Step_mismatch_m = max(self.max_gnss_Step_mismatch_m, mismatch)
            # Guard against relocation/teleport (>0.65m jump) while allowing discrete tick jitter.
            if self.cruise_started_t is not None and mismatch > max(0.65, 0.40 * expected + 0.28):
                self.stop("gnss_teleport_or_discontinuity", emergency=True)
        self.last_pose = (st.sim_t, st.x, st.y, st.v, st.s)

        if frame_age_s > 0.09:
            self.freshness_90ms_warnings += 1

        if self.cruise_started_t is not None:
            self._record_comfort_and_windows(st, car, raw_a, gnss_v)

        if self.result is not None and self.phase != "service_stop":
            return None

        # Hard physical safety checks while active
        if self.cruise_started_t is not None:
            if not (0.0 < raw_dt <= MAX_TELEMETRY_DT_S) or frame_age_s > MAX_TELEMETRY_DT_S:
                self.stop("stale_telemetry_over_160ms", emergency=True)
                return None
            if reason:
                self.stop(reason, emergency=True)
                return None
            hard_cap = min(self.stage_speed_cap_mps, permitted_mps + 1.20)
            if st.v > hard_cap:
                self.stop("stage_speed_cap_exceeded", emergency=True)
                return None
            if raw_a > INSTANT_RUNAWAY_ACCEL_MPS2:
                self.stop("instant_runaway_acceleration", emergency=True)
                return None
            if raw_a > SUSTAINED_RUNAWAY_ACCEL_MPS2:
                if self._runaway_accel_since is None:
                    self._runaway_accel_since = st.sim_t
                elif st.sim_t - self._runaway_accel_since > SUSTAINED_RUNAWAY_DURATION_S:
                    self.stop("sustained_runaway_acceleration", emergency=True)
                    return None
            else:
                self._runaway_accel_since = None

            if st.v > self.target_mps + OVERSPEED_TORQUE_MARGIN_MPS and float(car.throttle) > 0.05:
                if self._overspeed_torque_since is None:
                    self._overspeed_torque_since = st.sim_t
                elif st.sim_t - self._overspeed_torque_since > OVERSPEED_TORQUE_DURATION_S:
                    self.stop("overspeed_with_unwithdrawn_torque", emergency=True)
                    return None
            else:
                self._overspeed_torque_since = None

        # Phase 1: Reach normal steady 17.22 km/h plateau first
        if self.phase == "waiting_baseline":
            if st.sim_t - self.first_seen_t > 40.0:
                self.stop("no_qualified_baseline_entry", emergency=False)
                return None
            qualifies = (
                not reason
                and not approaching_end
                and 0.0 < raw_dt <= MAX_TELEMETRY_DT_S
                and frame_age_s <= 0.10
                and permitted_mps >= 7.5
                and 4.66 <= st.v <= 4.90
                and abs(raw_a) <= 0.45
                and float(car.throttle) >= 0.032
                and float(car.brake) <= 0.005
            )
            if not qualifies:
                self.baseline_ready_since = None
                return None
            if self.baseline_ready_since is None:
                self.baseline_ready_since = st.sim_t
            if st.sim_t - self.baseline_ready_since < BASELINE_HOLD_S:
                return None
            self.phase = "cruise"
            self.cruise_started_t = st.sim_t
            self.cruise_started_s = st.s
            self.command_thr = float(car.throttle)
            self.command_brk = 0.0
            self.regime_events.append({
                "event": "baseline_17_verified_cruise_start",
                "sim_t": round(st.sim_t, 4),
                "s_m": round(st.s, 3),
                "v_kmh": round(st.v * 3.6, 3),
                "echo_thr": round(float(car.throttle), 4),
            })

        # Phase 2: Sustained high-speed control evaluation on verified straight
        if self.phase == "cruise":
            elapsed = st.sim_t - self.cruise_started_t
            if approaching_end or elapsed >= self.hold_duration_s:
                self.phase = "service_stop"
                self.service_stop_started_t = st.sim_t
                self.result = (
                    "approaching_end_of_verified_straight"
                    if approaching_end
                    else "sustained_hold_window_complete"
                )
                self.emergency = False
                self.command_thr = 0.0
            else:
                eff_target = min(self.target_mps, permitted_mps)
                if self.mode == "official":
                    des_thr, des_brk = example_pedals(st.v, eff_target)
                    # Only apply feedback braking if meaningfully above target speed
                    if st.v <= eff_target + 0.35:
                        des_brk = 0.0
                    else:
                        des_brk = min(SERVICE_BRAKE_MAX, des_brk)
                elif self.mode == "nonlinear":
                    des_thr, des_brk = self.nonlinear.compute(st.v, eff_target, raw_a)
                else:
                    des_thr, des_brk = (0.0, 0.0)

                self.raw_desired_thr = des_thr
                self.raw_desired_brk = des_brk

                if des_brk > 0.0:
                    self.command_thr = 0.0
                    self.command_brk = min(des_brk, self.command_brk + SERVICE_BRAKE_SLEW_PER_S * min(0.05, raw_dt))
                else:
                    self.command_brk = max(0.0, self.command_brk - 0.35 * min(0.05, raw_dt))
                    if des_thr >= self.command_thr:
                        slew = (
                            APPROACH_FAST_SLEW_PER_S
                            if self.command_thr < APPROACH_FAST_UNTIL_PEDAL and st.v < 5.05
                            else APPROACH_HIGH_SLEW_PER_S
                            if st.v < 5.05
                            else 0.85
                        )
                        self.command_thr = min(des_thr, self.command_thr + slew * min(0.05, raw_dt))
                    else:
                        # Follow closed-loop rolloff without artificial floor clamping in official mode
                        self.command_thr = des_thr
                return self.command_thr, self.command_brk

        # Phase 3: Smooth service braking inside verified straight reserve
        if self.phase == "service_stop":
            self.command_thr = 0.0
            if st.v < 0.06:
                self.phase = "stopped"
                self.flush_windows()
                return None
            # Ramp brake gently (<= 0.10 -> ~ -2.7 m/s^2) to avoid artificial -5 m/s^2 exceedances
            target_brk = SERVICE_BRAKE_MAX if st.v > 1.2 else 0.055
            self.command_brk = min(target_brk, self.command_brk + SERVICE_BRAKE_SLEW_PER_S * min(0.05, raw_dt))
            return 0.0, self.command_brk

        return None
