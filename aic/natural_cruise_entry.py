"""Isolated normal-acceleration entry, with public SDK feedback and straight-line guards."""
import math

from .official_feedback_trial import OfficialFeedbackTrial, IMPULSE_RESERVE_MPS


class NaturalCruiseEntry(OfficialFeedbackTrial):
    """Compare ascending entry from normal road speed with the archived shallow recovery."""

    def __init__(self, *, wait_for_response=False):
        super().__init__(25)
        self.pedal_ceiling = .634
        self.hold_min_speed = 19./3.6
        self.last_pose = None
        self.recovery_start = None
        self.crossing = None
        self.peak_mps = None
        self.wait_for_response = wait_for_response
        self.handoff_pedal = self.handoff_echo_at = self.handoff_released_at = None

    def _drive_demand(self, st, car, desired):
        if not self.wait_for_response or self.phase != "feedback" or self.handoff_released_at is not None:
            return desired
        if self.handoff_pedal is None:
            # Both normal approaches 112416/113301 had ~0.023 echo near their
            # upper side. In 214503 effort rose from .025 to .031 before the
            # ordinary acceleration response had peaked, causing withdrawal.
            self.handoff_pedal = min(.023, car.throttle, self.command)
        if abs(car.throttle-self.handoff_pedal) <= .0006:
            if self.handoff_echo_at is None:
                self.handoff_echo_at = st.sim_t
        else:
            self.handoff_echo_at = None
        if (self.handoff_echo_at is not None and st.sim_t-self.handoff_echo_at >= .14
                and abs(st.a) <= .65):
            self.handoff_released_at = st.sim_t
            return desired
        return min(self.handoff_pedal, desired)

    def step(self, st, car, dt, *, reason, limit, approaching_end=False):
        if self.result is not None:
            return None
        t, v, a = st.sim_t, st.v, st.a
        if self.first is None:
            self.first = t
        previous = self.last_pose
        self.last_pose = (t, st.x, st.y, v)
        finite = all(map(math.isfinite, (t, v, a, dt, st.x, st.y, car.throttle, car.brake, limit)))
        contiguous = False
        if previous and finite:
            sample_dt = t - previous[0]
            distance = math.hypot(st.x - previous[1], st.y - previous[2])
            contiguous = (0. < sample_dt <= .16 and abs(sample_dt-dt) < .001
                          and abs(distance - .5*(previous[3]+v)*sample_dt) <= .075)
        if self.started is None:
            if t-self.first > 42.:
                self.result = "no_verified_natural_entry"
                return None
            ready = (contiguous and not reason and not approaching_end and car.brake == 0.
                     and 4.75 <= v <= 4.81 and .020 <= car.throttle <= .036 and abs(a) <= .35
                     and v + IMPULSE_RESERVE_MPS <= limit)
            if not ready:
                self.ready = None
                return None
            if self.ready is None:
                self.ready = t
            if t-self.ready < .55:
                return None
            self.started, self.phase = t, "deep_coast"

        if not contiguous:
            # A small clock/pose disagreement during verified zero-torque coasting
            # ends the experiment. Use the checked service stop only within the
            # existing stopping corridor and unchanged 160 ms physical envelope.
            safe_exit = (previous is not None and finite and not reason and not approaching_end
                         and self.phase == "deep_coast" and self.command == car.throttle == car.brake == 0.
                         and .0 < dt <= .16 and .0 < sample_dt <= .16 and abs(dt-sample_dt)<.001
                         and 3.45 <= v <= 4.83 and abs(a) <= .65 and v+IMPULSE_RESERVE_MPS <= limit
                         and distance <= max(v, previous[3])*.16)
            self.stop("coast_clock_mismatch_service_exit" if safe_exit else "entry_clock_or_gnss_discontinuity",
                      emergency=not safe_exit)
            return None
        if self.crossing is not None:
            self.peak_mps = max(self.peak_mps, v)
            # One attempt at the natural rising branch. A return to the old band
            # ends this experiment before another moderate-pedal plateau dwell.
            demand = super().step(st, car, dt, reason=reason, limit=limit, approaching_end=approaching_end)
            if (self.result is None and self.phase == "feedback" and t-self.crossing["clock"] > 2.5 and v < 19./3.6
                    and not reason and not approaching_end and abs(a) < .65):
                self.stop("natural_entry_decayed_below_19")
                return None
            return demand

        if reason or approaching_end or not 3.45 <= v <= 5.20 or v+IMPULSE_RESERVE_MPS > limit:
            self.stop(reason or "entry_corridor_or_speed", emergency=bool(reason) or v > 5.20)
            return None
        if car.brake != 0. or not 0. <= car.throttle <= .037 or abs(a) > 2.7:
            self.stop("entry_pedal_or_acceleration_guard", emergency=True)
            return None
        if t-self.started > 16.:
            self.stop("normal_recovery_window_ended")
            return None
        if self.phase == "deep_coast":
            if t-self.started > .16 and car.throttle > .001:
                self.stop("coast_pedal_echo_missing", emergency=True)
                return None
            if v > 3.65 or car.throttle != 0.:
                return 0., 0.
            self.recovery_start, self.phase = t, "normal_recovery"
        if 4.70 <= v <= 4.95 and .35 <= a <= 2.7 and car.throttle > .002:
            self.crossing = {"clock": t, "speed_mps": v, "accel_mps2": a,
                             "throttle_feedback": car.throttle, "brake_feedback": car.brake}
            self.peak_mps, self.phase, self.previous_speed = v, "feedback", previous[3]
            return super().step(st, car, dt, reason=reason, limit=limit, approaching_end=approaching_end)
        if t-self.recovery_start > 4. or v > 4.95:
            self.stop("normal_ascending_branch_not_observed")
            return None
        # Ordinary effort already observed in 112416/113301 and in matched
        # straight tests. Require pedal echo and acceleration margin before rising.
        if a < 1.8 and self.command-car.throttle <= .006:
            self.command = min(.026, self.command+(.026/.70)*min(.05, dt))
        return self.command, 0.

