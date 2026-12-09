"""Independent high-speed longitudinal identification, control, and safety supervision.

Separates comfort bonus accounting (|a| <= 5 m/s^2, recorded truthfully without
filtering or aborting) from physical safety boundaries (swept braking corridor,
prohibited-line/obstacle clearance, stage speed cap, GNSS continuity, telemetry
freshness, and sustained runaway-acceleration protection).
"""

from __future__ import annotations

from collections import deque
import copy
import math

from metacar import GearMode

from .longitudinal import LongitudinalController
from .official_feedback_trial import example_pedals, straight_reserve

COMFORT_ACCEL_LIMIT_MPS2 = 5.0
SERVICE_DECEL_MPS2 = 1.35
REACTION_BUDGET_S = 0.52
MAX_TELEMETRY_DT_S = 0.16
BASELINE_SPEED_MPS = 4.784
BASELINE_HOLD_S = 0.65
GEAR_PLATEAU_HOLD_S = .50
GEAR_RETRY_COOLDOWN_S = 2.75
GEAR2_ONSET_MPS = 4.88
APPROACH_FAST_SLEW_PER_S = 0.55
APPROACH_FAST_UNTIL_PEDAL = 0.78
APPROACH_HIGH_SLEW_PER_S = 0.12
SERVICE_BRAKE_SLEW_PER_S = 0.16
SERVICE_BRAKE_MAX = 0.065  # Measured in Run 102941: brake=0.10 gave -5.55 m/s^2; 0.065 gives ~ -3.5 m/s^2 (<5.0)
INSTANT_RUNAWAY_ACCEL_MPS2 = 16.0
SUSTAINED_RUNAWAY_ACCEL_MPS2 = 6.0
SUSTAINED_RUNAWAY_DURATION_S = 0.45
OVERSPEED_TORQUE_MARGIN_MPS = 1.25
OVERSPEED_TORQUE_DURATION_S = 0.35


def high_speed_stopping_reserve(speed_mps: float) -> tuple[float, float]:
    """Conservative straight-line service stopping distance at measured speed."""
    v = max(0.35, float(speed_mps))
    distance = max(12.0, REACTION_BUDGET_S * v + (v * v) / (2.0 * SERVICE_DECEL_MPS2) + 2.5)
    horizon = REACTION_BUDGET_S + v / SERVICE_DECEL_MPS2 + 0.5
    return distance, horizon


def high_speed_straight_reserve(msg, local, path, guard, *, preview_seconds: float = 0.0) -> tuple[str, float]:
    """Verify whole-vehicle swept lane/line/obstacle clearance over high-speed stopping distance."""
    reason, base_reserve = straight_reserve(msg, local, path, guard, preview_seconds=preview_seconds)
    req_dist, _ = high_speed_stopping_reserve(local.v)
    req_dist += max(0.35, local.v) * preview_seconds
    if reason or req_dist <= base_reserve:
        return reason, max(base_reserve, req_dist)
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
    """Two-regime gain-scheduled longitudinal controller identified from live powertrain data.

    Physical regime structure verified in Run 102941 & archived runs:
    - Regime 1 (v <= 4.784 m/s = 17.22 km/h): active linear throttle band [0.012, 0.025],
      flat speed plateau across [0.026, ~0.802], upshift to Regime 2 near ~0.82-0.84.
    - Upshift pulse: ramps rapidly across dead plateau [0.034, 0.795], then gently
      (0.042/s) across [0.795, 0.855], withdrawing to 0.014 on the first frame of
      upper-regime engagement (v >= 4.84 m/s or raw_a >= 0.58 m/s^2) to minimize
      transient acceleration impulse.
    - Regime 2 (18.5 - 33.6 km/h, full hysteresis down to ~16.8 km/h): equilibrium
      throttle thr_eq ~= 0.014, smooth proportional + integral modulation in [0.0, 0.125]
      keeping |a| <= 3.0 m/s^2 with zero brake oscillation near target speed.
    """

    def __init__(
        self,
        *,
        upshift_start_pedal: float = 0.795,
        upshift_ceiling_pedal: float = 0.855,
        upshift_slew_per_s: float = 0.045,
        eq_pedal_g2: float = 0.022,
        inv_gain_g2: float = 18.0,
        max_pedal_g2: float = 0.175,
        brake_deadband_mps: float = 0.28,
        kp_brake: float = 0.075,
        pulse_smoothing: bool = True,
    ):
        self.upshift_start_pedal = upshift_start_pedal
        self.upshift_ceiling_pedal = upshift_ceiling_pedal
        self.upshift_slew_per_s = upshift_slew_per_s
        self.eq_pedal_g2 = eq_pedal_g2
        self.inv_gain_g2 = inv_gain_g2
        self.max_pedal_g2 = max_pedal_g2
        self.brake_deadband_mps = brake_deadband_mps
        self.kp_brake = kp_brake
        self.pulse_smoothing = pulse_smoothing

        self.regime = "gear1"  # gear1 | upshift | settle | gear2
        self.upshift_cmd = 0.034
        self.settle_elapsed_s = 0.0
        self.upshift_attempts = 0
        self.retry_delay_s = 0.
        self.i_trim = 0.0
        self.last_thr = 0.0

    def reset(self) -> None:
        self.regime = "gear1"
        self.upshift_cmd = 0.034
        self.settle_elapsed_s = 0.0
        self.upshift_attempts = 0
        self.retry_delay_s = 0.
        self.i_trim = 0.0
        self.last_thr = 0.0

    def step(
        self,
        v_mps: float,
        v_target_mps: float,
        raw_a_mps2: float = 0.0,
        dt: float = 1 / 30,
        *,
        steer_abs: float = 0.0,
        allow_upshift: bool = True,
        detect_downshift: bool = True,
    ) -> tuple[float, float]:
        dt_c = min(0.05, max(1e-3, float(dt)))
        err = v_target_mps - v_mps
        self.retry_delay_s = max(0., self.retry_delay_s - dt_c)
        allow_upshift = allow_upshift and self.retry_delay_s == 0.

        # Detect if transmission ever returned to Gear 1 (K_THR ~= 186 vs Gear 2's ~18)
        if (detect_downshift and self.regime == "gear2" and v_mps < 4.40
                and 0.015 < self.last_thr < 0.055 and raw_a_mps2 > 3.8):
            self.reset()

        # Once above Gear-1 ceiling (4.784 m/s), transmission is physically in Gear 2 and latches there in DRIVE
        if v_mps >= 5.05:
            self.regime = "gear2"

        # Before upshifting: stay in Gear 1 if target is low or upshift is gated off
        if self.regime == "gear1" and (v_target_mps <= 4.92 or not allow_upshift):
            if err < -0.22:
                brk = min(SERVICE_BRAKE_MAX, (-err - 0.18) * self.kp_brake)
                self.last_thr = 0.0
                return 0.0, brk
            a_des = max(-1.5, min(1.6, 1.5 * err))
            thr = 0.012 + max(0.0, a_des + 0.15 * max(0.0, v_mps)) / 186.0 if a_des > -0.05 else 0.0
            self.last_thr = min(0.034, max(0.0, thr))
            return self.last_thr, 0.0

        if self.regime == "gear1":
            if v_mps < 4.65:
                self.last_thr = 0.034
                return 0.034, 0.0
            self.regime = "upshift"
            self.upshift_cmd = max(0.034, self.upshift_cmd)

        if self.regime == "upshift":
            if not allow_upshift or v_target_mps <= 4.92:
                self.regime = "gear1"
                self.upshift_cmd = 0.034
                self.last_thr = 0.034
                return 0.034, 0.0
            pulse_cap = (0.810, 0.819, 0.828, self.upshift_ceiling_pedal)[min(3, self.upshift_attempts)]
            onset = (
                (v_mps >= 4.83 and raw_a_mps2 >= .48)
                or (self.upshift_cmd >= 0.800 and raw_a_mps2 >= 0.48)
                or (self.pulse_smoothing and self.upshift_attempts < 3 and self.last_thr >= pulse_cap - 1e-6)
            )
            if onset:
                self.regime = "settle"
                self.settle_elapsed_s = 0.0
                self.upshift_attempts += 1
                self.i_trim = 0.0
                self.last_thr = 0.0 if self.pulse_smoothing else self.eq_pedal_g2
                return self.last_thr, 0.0
            if self.upshift_cmd < self.upshift_start_pedal:
                self.upshift_cmd = min(self.upshift_start_pedal, self.upshift_cmd + 0.65 * dt_c)
            else:
                self.upshift_cmd = min(pulse_cap, self.upshift_cmd + 0.030 * dt_c)
            self.last_thr = self.upshift_cmd
            return self.upshift_cmd, 0.0

        if self.regime == "settle":
            self.settle_elapsed_s += dt_c
            if v_mps >= 5.05 or (self.settle_elapsed_s >= 0.12 and raw_a_mps2 <= 3.0 and v_mps >= GEAR2_ONSET_MPS):
                self.regime = "gear2"
            elif self.settle_elapsed_s >= 0.28:
                if self.upshift_attempts < 4 and allow_upshift and v_target_mps > 4.92:
                    self.regime = "upshift"
                    self.upshift_cmd = (0.804, 0.812, 0.820, 0.822)[max(0, min(3, self.upshift_attempts - 1))]
                    self.last_thr = self.upshift_cmd
                    return self.last_thr, 0.0
                exhausted = self.upshift_attempts >= 4
                self.reset()
                if exhausted:
                    self.retry_delay_s = GEAR_RETRY_COOLDOWN_S
                return 0., 0.
            else:
                self.last_thr = 0.0 if self.settle_elapsed_s < 0.11 else self.eq_pedal_g2
                return self.last_thr, 0.0

        # Regime == "gear2": latched across all speeds [0, 33.6 km/h] (K_THR_G2 ~= 18.0)
        if self.pulse_smoothing and raw_a_mps2 > 2.2:
            self.last_thr = 0.0
            return 0.0, 0.0
        if err < -self.brake_deadband_mps:
            self.i_trim = max(0.0, self.i_trim - 0.12 * dt_c)
            brk = min(SERVICE_BRAKE_MAX, (-err - self.brake_deadband_mps) * self.kp_brake)
            self.last_thr = 0.0
            return 0.0, brk

        if err <= 0.02:
            # Never push positive acceleration above target speed; bleed integral windup cleanly
            self.i_trim = max(0.0, self.i_trim - 0.08 * dt_c)
            thr = 0.0 if err < -0.02 else self.eq_pedal_g2 * 0.6
            self.last_thr = thr
            return thr, 0.0

        a_des = min(2.15, 1.80 * err)
        if err < 2.5 and raw_a_mps2 < 3.2:
            self.i_trim = max(0.0, min(0.075, self.i_trim + 0.035 * err * dt_c))

        ff = self.eq_pedal_g2 + 0.055 * min(1.0, abs(steer_abs))
        thr = ff + self.i_trim + a_des / self.inv_gain_g2
        self.last_thr = min(self.max_pedal_g2, max(0.0, thr))
        return self.last_thr, 0.0

    def compute(self, v_mps: float, v_target_mps: float, a_mps2: float = 0.0) -> tuple[float, float]:
        return self.step(v_mps, v_target_mps, a_mps2, 1 / 30)


class HighSpeedCruiseTrial:
    """Straight-road sustained high-speed experiment with independent safety supervisor."""

    THRESHOLDS_KMH = (18.0, 20.0, 22.0, 24.0, 25.0, 28.0, 29.5)

    def __init__(
        self,
        mode: str = "official",
        target_kmh: float = 30.0,
        *,
        hold_duration_s: float = 14.5,
        pulse_smoothing: bool = True,
    ):
        if mode not in ("official", "nonlinear"):
            raise ValueError(f"Unsupported high-speed mode: {mode}")
        if not 19.0 <= target_kmh <= 35.0:
            raise ValueError(f"Unsupported target_kmh: {target_kmh}")
        self.mode = mode
        self.target_kmh = float(target_kmh)
        self.target_mps = self.target_kmh / 3.6
        self.ceiling_mps = min(12.5, max(30.0 / 3.6 + 1.15, self.target_mps + 1.15))
        self.stage_speed_cap_mps = min(13.0, max(9.6, self.target_mps + 1.40))
        self.hold_duration_s = float(hold_duration_s)
        self.nonlinear = NonlinearHighSpeedController(pulse_smoothing=pulse_smoothing)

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
        self.last_pose = None
        self.max_gnss_step_mismatch_m = 0.0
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
        """Parse spec strings like 'official-30', 'nonlinear-24', 'nonlinear-30', 'nonlinear-30-nosmooth'."""
        parts = spec.strip().split("-")
        if len(parts) < 2:
            raise ValueError(f"Invalid high-speed trial spec: {spec}")
        mode = parts[0]
        target_kmh = float(parts[1])
        smooth = "nosmooth" not in parts[2:]
        return cls(mode=mode, target_kmh=target_kmh, pulse_smoothing=smooth)

    def stop(self, reason: str, emergency: bool = False) -> None:
        if self.result is None:
            self.result = reason
            self.emergency = bool(emergency)
        if emergency:
            self.command_thr = 0.0
            self.flush_windows()

    def _record_comfort_and_windows(self, st, car, raw_a: float, gnss_v: float) -> None:
        self.raw_a_min = min(self.raw_a_min, raw_a)
        self.raw_a_max = max(self.raw_a_max, raw_a)
        self.peak_sdk_mps = max(self.peak_sdk_mps, st.v)
        if math.isfinite(gnss_v) and gnss_v < 25.0:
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

    @staticmethod
    def _window_to_summary(win: dict) -> dict:
        dur = win["end_t"] - win["start_t"]
        dist = math.hypot(win["end_x"] - win["start_x"], win["end_y"] - win["start_y"])
        speeds = sorted(win["speeds_kmh"])
        med = speeds[len(speeds) // 2]
        gnss_kmh = (dist / dur * 3.6) if dur > 0.05 else med
        return {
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

    def _finalize_window(self, thr_kmh: float, win: dict) -> None:
        summary = self._window_to_summary(win)
        key = str(thr_kmh)
        prev = self.best_windows[key]
        if prev is None or summary["frames"] > prev["frames"]:
            self.best_windows[key] = summary

    def flush_windows(self) -> None:
        for thr_kmh, win in list(self._active_windows.items()):
            if win is not None:
                self._finalize_window(thr_kmh, win)
                self._active_windows[thr_kmh] = None

    def summary_dict(self) -> dict:
        # Non-destructive snapshot so per-frame logging never resets active windows!
        merged = copy.deepcopy(self.best_windows)
        for thr_kmh, win in self._active_windows.items():
            if win is not None:
                cand = self._window_to_summary(win)
                key = str(thr_kmh)
                if merged[key] is None or cand["frames"] > merged[key]["frames"]:
                    merged[key] = cand
        return {
            "mode": self.mode,
            "target_kmh": self.target_kmh,
            "nonlinear_regime": self.nonlinear.regime if self.mode == "nonlinear" else None,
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
            "best_sustained_windows_by_kmh": merged,
            "regime_events": self.regime_events,
            "max_gnss_step_mismatch_m": round(self.max_gnss_step_mismatch_m, 4),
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
        if self.first_seen_t is None:
            self.first_seen_t = st.sim_t

        gnss_v = st.v
        if self.last_pose is not None and raw_dt > 0.0:
            _, px, py, pv, _ = self.last_pose
            dist = math.hypot(st.x - px, st.y - py)
            gnss_v = dist / raw_dt
            expected = 0.5 * (pv + st.v) * raw_dt
            mismatch = abs(dist - expected)
            self.max_gnss_step_mismatch_m = max(self.max_gnss_step_mismatch_m, mismatch)
            if self.cruise_started_t is not None and mismatch > max(0.65, 0.40 * expected + 0.28):
                self.stop("gnss_teleport_or_discontinuity", emergency=True)
        self.last_pose = (st.sim_t, st.x, st.y, st.v, st.s)

        if frame_age_s > 0.09:
            self.freshness_90ms_warnings += 1

        if self.cruise_started_t is not None:
            self._record_comfort_and_windows(st, car, raw_a, gnss_v)

        if self.result is not None and self.phase != "service_stop":
            return None

        if self.cruise_started_t is not None:
            if not (0.0 < raw_dt <= MAX_TELEMETRY_DT_S) or frame_age_s > MAX_TELEMETRY_DT_S:
                self.stop("stale_telemetry_over_160ms", emergency=True)
                return None
            if reason:
                self.stop(reason, emergency=True)
                return None
            hard_cap = min(self.stage_speed_cap_mps, permitted_mps + 1.35)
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

        if self.phase == "waiting_baseline":
            if st.sim_t - self.first_seen_t > 40.0:
                self.phase = "service_stop"
                self.service_stop_started_t = st.sim_t
                self.stop("no_qualified_baseline_entry", emergency=False)
                self.command_thr = 0.0
                return 0.0, 0.02
            qualifies = (
                not reason
                and not approaching_end
                and 0.0 < raw_dt <= 0.065
                and frame_age_s <= MAX_TELEMETRY_DT_S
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
            self.nonlinear.upshift_cmd = float(car.throttle)
            self.regime_events.append({
                "event": "baseline_17_verified_cruise_start",
                "sim_t": round(st.sim_t, 4),
                "s_m": round(st.s, 3),
                "v_kmh": round(st.v * 3.6, 3),
                "echo_thr": round(float(car.throttle), 4),
            })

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
                    if st.v <= eff_target + 0.35:
                        des_brk = 0.0
                    else:
                        des_brk = min(SERVICE_BRAKE_MAX, des_brk)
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
                            self.command_thr = des_thr
                else:
                    des_thr, des_brk = self.nonlinear.step(st.v, eff_target, raw_a, raw_dt)
                    self.raw_desired_thr = des_thr
                    self.raw_desired_brk = des_brk
                    if des_brk > 0.0:
                        self.command_thr = 0.0
                        self.command_brk = min(des_brk, self.command_brk + SERVICE_BRAKE_SLEW_PER_S * min(0.05, raw_dt))
                    else:
                        self.command_brk = max(0.0, self.command_brk - 0.35 * min(0.05, raw_dt))
                        self.command_thr = des_thr
                return self.command_thr, self.command_brk

        if self.phase == "service_stop":
            self.command_thr = 0.0
            if st.v < 0.06:
                self.phase = "stopped"
                self.flush_windows()
                return None
            target_brk = SERVICE_BRAKE_MAX if st.v > 1.4 else 0.045
            self.command_brk = min(target_brk, self.command_brk + SERVICE_BRAKE_SLEW_PER_S * min(0.05, raw_dt))
            return 0.0, self.command_brk

        return None


class GearOnePlateau:
    """Detect sustained loss of tractive response in a verified high-demand straight."""

    def __init__(self, throttle_min=.09):
        self.throttle_min = throttle_min
        self.since = self.last = None
        self.recoveries = []

    def observe(self, st, car, eligible):
        now = getattr(st, "sim_t", math.nan)
        if not (eligible and car.gear == GearMode.DRIVE and math.isfinite(now)
                and 4.70 <= st.v <= 4.85 and abs(st.a) <= .35
                and car.throttle >= self.throttle_min and car.brake < .01):
            self.since = self.last = None
            return False
        if self.last is None or not 0. < now - self.last <= .10:
            self.since = now
        self.last = now
        if now - self.since < GEAR_PLATEAU_HOLD_S:
            return False
        if self.recoveries and now - self.recoveries[-1]["sim_t"] < GEAR_RETRY_COOLDOWN_S:
            return False
        self.recoveries.append({"sim_t": now, "v_mps": st.v, "a_mps2": st.a, "echoed_throttle": car.throttle})
        self.since = self.last = None
        return True


class RouteTwoRegimeDriver:
    """Route-integrated two-regime high-speed longitudinal driver for L4 continuous turns.

    Enforces curvature/corridor/preview gating before initiating Gear-1 -> Gear-2
    upshifts, tracks spatial speed caps smoothly in Gear 2, and uses <=0.068
    service braking ahead of bends to avoid -5 m/s^2 braking exceedances.
    """

    def __init__(self):
        self.controller = NonlinearHighSpeedController(pulse_smoothing=True)
        self.brk_cmd = 0.0
        self.upshift_entries = 0
        self.gear2_frames = 0
        self.gear2_confirmed = False
        self.gear2_samples = 0
        self.plateau = GearOnePlateau()
        self.restart_pedal = 0.0
        self.restart_accel = 0.0
        self.comfort_over_5_frames = 0
        self.raw_a_min = 0.0
        self.raw_a_max = 0.0
        self.exceedances = []
        self._prev_clock_v = None

    def reset_on_non_drive(self) -> None:
        # Run 113741 proved Gear-2 ratio stays latched even across PARKING -> DRIVE within an episode;
        # only clear transient brake/integral windup unless Gear-1 high-gain is later detected.
        self.controller.i_trim = 0.0
        self.brk_cmd = 0.0

    def sync_low(self, v_mps: float) -> None:
        self.brk_cmd = 0.0

    def summary_dict(self) -> dict:
        return {
            "regime": self.controller.regime,
            "upshift_entries": self.upshift_entries,
            "gear2_frames": self.gear2_frames,
            "gear2_confirmed": self.gear2_confirmed,
            "gear1_plateau_recoveries": self.plateau.recoveries,
            "comfort_over_5_frames": self.comfort_over_5_frames,
            "raw_a_range_mps2": [round(self.raw_a_min, 3), round(self.raw_a_max, 3)],
            "exceedances": self.exceedances,
        }

    def _observe_raw_a(self, msg, st, car, dt: float) -> tuple[float, float]:
        clock = float(msg.scene_status.used_time)
        old = self._prev_clock_v
        self._prev_clock_v = (clock, st.v)
        raw_dt = clock - old[0] if old is not None and clock > old[0] else dt
        raw_a = (st.v - old[1]) / raw_dt if old is not None and raw_dt > 0.0 else st.a
        self.raw_a_min = min(self.raw_a_min, raw_a)
        self.raw_a_max = max(self.raw_a_max, raw_a)
        if abs(raw_a) > COMFORT_ACCEL_LIMIT_MPS2:
            self.comfort_over_5_frames += 1
            if len(self.exceedances) < 60:
                self.exceedances.append({
                    "sim_t": round(clock, 3),
                    "s_m": round(st.s, 2),
                    "v_kmh": round(st.v * 3.6, 2),
                    "raw_a_mps2": round(raw_a, 3),
                    "regime": self.controller.regime,
                })
        if not self.gear2_confirmed:
            if car.gear == GearMode.DRIVE and st.v >= 5.05 and 0.0 < raw_dt <= 0.10 and abs(raw_a) <= 4.5:
                self.gear2_samples += 1
                if self.gear2_samples >= 3:
                    self.gear2_confirmed = True
                    self.controller.regime = "gear2"
            else:
                self.gear2_samples = 0
        return raw_dt, raw_a

    def clear_gear2(self):
        self.gear2_confirmed = False
        self.gear2_samples = 0
        self.controller.reset()
        self.reset_restart()

    def reset_restart(self):
        self.restart_pedal = self.restart_accel = 0.0
        self.controller.last_thr = self.controller.i_trim = 0.0
        self._prev_clock_v = None

    def metered_restart(self, st, car, target, steering, brake, dt):
        growth = max(0.0, st.a - self.restart_accel)
        self.restart_accel = st.a
        if brake > 0.0 or car.brake >= .015 or target <= st.v:
            self.restart_pedal = 0.0
        elif st.a > 1.45 or st.a + 1.5 * growth > 2.0:
            self.restart_pedal = min(self.restart_pedal, .014)
        else:
            if self.gear2_confirmed:
                ceiling = min(.058, .022 + .055 * abs(steering) + .018 * (target - st.v))
            else:
                ceiling = .023
            self.restart_pedal = min(ceiling, self.restart_pedal + .055 * min(.05, dt))
        self.controller.last_thr = self.restart_pedal
        return self.restart_pedal

    def step_unguarded(self, msg, st, car, out, dt: float) -> tuple[float, float]:
        """Maintain smooth Gear-2 drive across baseline-speed unguarded intervals without upshifting."""
        from metacar import GearMode

        raw_dt, raw_a = self._observe_raw_a(msg, st, car, dt)
        self.plateau.observe(st, car, False)
        if car.gear != GearMode.DRIVE or out.vc.gear != GearMode.DRIVE:
            self.reset_on_non_drive()
            return out.vc.throttle, out.vc.brake
        if out.gap is not None or self.controller.regime != "gear2":
            self.brk_cmd = 0.0
            return out.vc.throttle, out.vc.brake

        eff_target = min(float(out.v_target), 5.30)
        dt_c = min(0.05, max(1e-3, float(raw_dt)))
        if st.v > eff_target + 0.24 or out.vc.brake > 0.01:
            a_req = min(3.2, 0.35 + 1.40 * max(0.0, st.v - eff_target))
            brk_des = min(0.068, a_req / 50.0)
            self.brk_cmd = min(brk_des, max(0.012, self.brk_cmd + 0.22 * dt_c))
            return 0.0, max(out.vc.brake, self.brk_cmd)

        self.brk_cmd = 0.0
        thr, brk = self.controller.step(
            st.v,
            eff_target,
            raw_a,
            dt_c,
            steer_abs=abs(float(getattr(out.vc, "steering", 0.0))),
            allow_upshift=False,
            detect_downshift=not self.gear2_confirmed,
        )
        self.gear2_frames += 1
        if brk > 0.0:
            return 0.0, brk
        return thr, 0.0

    def step(self, msg, st, local, car, out, *, upcoming_target: float, geometry, dt: float) -> tuple[float, float]:
        from metacar import GearMode

        raw_dt, raw_a = self._observe_raw_a(msg, st, car, dt)
        both_drive = car.gear == out.vc.gear == GearMode.DRIVE
        eff_target = min(float(out.v_target), float(upcoming_target))
        upshift_safe = (both_drive and out.gap is None and car.brake < .01 and out.vc.brake <= 0.
                        and eff_target >= 5.55 and abs(local.e) <= .21
                        and geometry.max_curvature_ahead(local.s, 13.) <= .013)
        eligible = upshift_safe and self.controller.regime == "gear2" and 0. < raw_dt <= .10
        if self.plateau.observe(st, car, eligible):
            self.clear_gear2()
        if not both_drive:
            self.reset_on_non_drive()
            return out.vc.throttle, out.vc.brake
        if out.gap is not None:
            self.brk_cmd = 0.0
            return out.vc.throttle, out.vc.brake

        dt_c = min(0.05, max(1e-3, float(raw_dt)))

        # Tighter speed tracking when clearance_cap is actively constraining approach to a bend
        tight_margin = 0.05 if eff_target < 4.20 else 0.18
        if st.v > eff_target + tight_margin:
            self.controller.i_trim = 0.0
            a_req = min(3.4, 0.42 + 1.65 * (st.v - eff_target))
            brk_des = min(0.068, a_req / 48.0)
            self.brk_cmd = min(brk_des, max(0.014, self.brk_cmd + 0.26 * dt_c))
            return 0.0, max(out.vc.brake, self.brk_cmd)

        self.brk_cmd = max(0.0, self.brk_cmd - 0.35 * dt_c)
        if car.brake >= .015:
            self.controller.last_thr = 0.0
            return 0.0, out.vc.brake

        prev_regime = self.controller.regime
        if prev_regime == "gear1" and not upshift_safe:
            if out.vc.brake > 0.0:
                return 0.0, out.vc.brake
            return min(0.034, out.vc.throttle), 0.0

        thr, brk = self.controller.step(
            st.v,
            eff_target,
            raw_a,
            dt_c,
            steer_abs=abs(float(getattr(out.vc, "steering", 0.0))),
            allow_upshift=upshift_safe,
            detect_downshift=not self.gear2_confirmed,
        )
        if prev_regime != "upshift" and self.controller.regime == "upshift":
            self.upshift_entries += 1
        if self.controller.regime == "gear2":
            self.gear2_frames += 1
        if brk > 0.0:
            return 0.0, brk
        return thr, 0.0


class ContinuousEchoFreshness:
    """Causality-based clock drift anchor from unique echoed step changes in throttle or brake.

    Hardened against repeated/oscillating pedal values, genuine telemetry backlog,
    clock rollback, disconnects, and platform relocations:
    - Requires the newly commanded pedal to differ by >=0.024 from ALL commanded and
      echoed values observed in the preceding 0.45 s history window.
    - Only confirms when wall-time round-trip is within (0, 80 ms] and sim_t advances
      monotonically within (0, 100 ms].
    - Paired with FrameBacklog.advance_drift_floor (monotonic upward bound T_gen >= sent_at),
      which mathematically can never mask genuine telemetry backlog.
    """

    def __init__(self):
        self.history = deque(maxlen=24)  # (wall_t, cmd_thr, cmd_brk, echo_thr, echo_brk)
        self.pending_thr = None
        self.pending_brk = None
        self.last_pose = None

    def reset(self) -> None:
        self.history.clear()
        self.pending_thr = None
        self.pending_brk = None
        self.last_pose = None

    def record(self, control, car, sim_t: float, sent_at: float) -> None:
        from metacar import GearMode

        if not (math.isfinite(sim_t) and math.isfinite(sent_at)):
            self.reset()
            return
        if control.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE:
            self.pending_thr = None
            self.pending_brk = None
            return
        thr = float(control.throttle)
        brk = float(control.brake)
        echo_thr = float(car.throttle)
        echo_brk = float(car.brake)
        recent = [h for h in self.history if 0.0 <= sent_at - h[0] <= 0.45]
        if all(abs(thr - h[1]) >= 0.024 and abs(thr - h[3]) >= 0.024 for h in recent) and abs(thr - echo_thr) >= 0.024:
            self.pending_thr = (sim_t, sent_at, thr)
        if all(abs(brk - h[2]) >= 0.024 and abs(brk - h[4]) >= 0.024 for h in recent) and abs(brk - echo_brk) >= 0.024:
            self.pending_brk = (sim_t, sent_at, brk)
        self.history.append((sent_at, thr, brk, echo_thr, echo_brk))

    def confirmed_send_time(self, car, sim_t: float, now: float, st=None) -> float | None:
        from metacar import GearMode

        if not (math.isfinite(sim_t) and math.isfinite(now)):
            self.reset()
            return None
        if st is not None:
            if not all(map(math.isfinite, (st.x, st.y, st.v))):
                self.reset()
                return None
            if self.last_pose is not None:
                prev_sim, px, py = self.last_pose
                dt = sim_t - prev_sim
                if dt <= 0.0 or dt > MAX_TELEMETRY_DT_S or math.hypot(st.x - px, st.y - py) > max(0.85, abs(st.v) * dt + 0.45):
                    self.reset()
                    self.last_pose = (sim_t, st.x, st.y)
                    return None
            self.last_pose = (sim_t, st.x, st.y)

        best = None
        if self.pending_thr is not None:
            p_sim, sent_at, target = self.pending_thr
            if not (0.0 < now - sent_at <= 0.080):
                self.pending_thr = None
            elif 0.0 < sim_t - p_sim <= 0.10 and car.gear == GearMode.DRIVE and abs(float(car.throttle) - target) <= 0.004:
                self.pending_thr = None
                best = sent_at
        if self.pending_brk is not None:
            p_sim, sent_at, target = self.pending_brk
            if not (0.0 < now - sent_at <= 0.080):
                self.pending_brk = None
            elif 0.0 < sim_t - p_sim <= 0.10 and car.gear == GearMode.DRIVE and abs(float(car.brake) - target) <= 0.004:
                self.pending_brk = None
                best = sent_at if best is None else max(best, sent_at)
        return best


class RegimeAdaptiveLongitudinal(LongitudinalController):
    """Use the ordinary pulse launch until DRIVE feedback identifies the response."""

    def __init__(self, base: LongitudinalController):
        super().__init__(v_cruise=base.v_cruise, a_lim=base.a_lim, v_end=base.v_end, a_dec=base.a_dec)
        self.mode = "detect"  # detect | gear1 | gear2
        self.brk_slew = 0.0

    def reset(self) -> None:
        super().reset()
        self.mode = "detect"
        self.brk_slew = 0.0

    def sync_to(self, v: float) -> None:
        super().sync_to(v)
        if abs(v) < 0.15:
            self.mode = "detect"

    def observe_drive_feedback(self, car, v: float, a_meas: float) -> None:
        from metacar import GearMode

        if car.gear != GearMode.DRIVE or not all(map(math.isfinite, (v, a_meas, car.throttle, car.brake))):
            return
        if v >= 5.05:
            self.mode = "gear2"
        elif car.brake <= .002 and v < 4.40:
            if self.mode == "detect" and .012 < car.throttle <= .036 and a_meas >= .75:
                self.mode = "gear1"
            elif self.mode == "gear2" and .020 < car.throttle < .065 and a_meas > 3.5:
                self.mode = "gear1"

    def step(self, v: float, a_meas: float, v_target: float, dt: float) -> tuple[float, float, float]:
        base_thr, base_brk, a_cmd = super().step(v, a_meas, v_target, dt)
        if self.mode != "gear2":
            return base_thr, base_brk, a_cmd

        # Latched Gear-2 low/mid-speed control (K_THR_G2 ~= 18.0)
        dt_c = min(0.05, max(1e-3, float(dt)))
        if base_brk > 0.0 or v_target <= 0.04 or a_cmd < -0.22 or v > v_target + 0.14:
            req_b = max(
                base_brk,
                max(0.0, -a_cmd - 0.15) / 48.0,
                (v - v_target) * 0.08 if v > v_target + 0.14 else 0.0,
            )
            self.brk_slew = min(SERVICE_BRAKE_MAX, max(0.012, self.brk_slew + 0.24 * dt_c)) if req_b > 0.0 else 0.0
            out_b = min(SERVICE_BRAKE_MAX, max(req_b, self.brk_slew)) if req_b > 0.0 else 0.0
            self.thr = 0.0
            self.brk = out_b
            return 0.0, out_b, a_cmd

        self.brk_slew = 0.0
        if v >= v_target - 0.02:
            self.thr = 0.0
            self.brk = 0.0
            return 0.0, 0.0, a_cmd

        a_pos = min(1.55, max(0.25, a_cmd if a_cmd > 0.1 else 1.35 * (v_target - v)))
        thr = min(0.145, 0.024 + a_pos / 18.0)
        self.thr = thr
        self.brk = 0.0
        return thr, 0.0, a_cmd
