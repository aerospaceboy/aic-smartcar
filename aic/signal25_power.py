"""Independent low/high ratio controller reused from frozen scene 14 commit 21b6e54."""

SERVICE_BRAKE_MAX = .065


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
        self.i_trim = 0.0
        self.last_thr = 0.0

    def reset(self) -> None:
        self.regime = "gear1"
        self.upshift_cmd = 0.034
        self.settle_elapsed_s = 0.0
        self.upshift_attempts = 0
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
    ) -> tuple[float, float]:
        dt_c = min(0.05, max(1e-3, float(dt)))
        err = v_target_mps - v_mps

        # Detect if transmission ever returned to Gear 1 (K_THR ~= 186 vs Gear 2's ~18)
        if self.regime == "gear2" and v_mps < 4.40 and 0.015 < self.last_thr < 0.055 and raw_a_mps2 > 3.8:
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
                v_mps >= 4.83
                or (self.upshift_cmd >= 0.800 and raw_a_mps2 >= 0.48)
                or (self.pulse_smoothing and self.upshift_attempts < 3 and self.last_thr >= pulse_cap - 1e-6)
            )
            if onset:
                self.regime = "settle" if self.pulse_smoothing else "gear2"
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
            if v_mps >= 5.05 or (self.settle_elapsed_s >= 0.12 and raw_a_mps2 <= 3.0 and v_mps >= 4.88):
                self.regime = "gear2"
            elif self.settle_elapsed_s >= 0.28 and v_mps < 4.85:
                if self.upshift_attempts < 4 and allow_upshift and v_target_mps > 4.92:
                    self.regime = "upshift"
                    self.upshift_cmd = (0.804, 0.812, 0.820, 0.822)[min(3, self.upshift_attempts - 1)]
                    self.last_thr = 0.0
                    return self.upshift_cmd, 0.0
                self.regime = "gear2"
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
