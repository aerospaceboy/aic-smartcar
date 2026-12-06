"""Observe and calibrate the isolated L4 longitudinal control path."""

from . import params as P
from .longitudinal import LongitudinalController
from .pid import PID


class ObservedPID(PID):
    def step(self, err, dt):
        previous = self._prev
        result = super().step(err, dt)
        self.terms = {
            "p": self.kp * err,
            "i": self.ki * self._i,
            "d": 0. if previous is None or dt <= 0 else self.kd * (err - previous) / dt,
            "pid_output": result,
            "pid_integral_state": self._i,
        }
        return result


class ObservedLongitudinal(LongitudinalController):
    """Run the normal controller and retain its inputs, limits and outputs."""

    def __init__(self, controller):
        super().__init__(v_cruise=controller.v_cruise, a_lim=controller.a_lim,
                         v_end=controller.v_end, a_dec=controller.a_dec)
        pid = self.pid
        self.pid = ObservedPID(pid.kp, pid.ki, pid.kd, pid.out_lim, pid.i_lim)
        self.trace = {}

    def step(self, v, a_meas, v_target, dt):
        self.pid.terms = {}
        throttle, brake, a_cmd = super().step(v, a_meas, v_target, dt)
        self.trace = dict(effective_target_mps=v_target, pid_reference_mps=self.v_ref_lim,
                          requested_acceleration_mps2=a_cmd, measured_accel_used=self.a_f,
                          pid_accel_limit_mps2=self.pid.out_lim, pid_integral_limit=self.pid.i_lim,
                          mode="closed_loop" if self._launched else "launch",
                          base_throttle=throttle, base_brake=brake, inverse_trim=self.trim,
                          **self.pid.terms)
        if self.pid.terms:
            net = a_cmd + P.DRAG_PER_MPS * max(v, 0.) + self.trim
            limit = P.THR_MID_CAP if v < P.V_MID else P.THR_MAX
            requested = P.THR_DEAD + net / P.K_THR if net > 0. else 0.
            self.trace.update(inverse_net_mps2=net, inverse_throttle_unclipped=requested,
                              inverse_throttle_cap=limit, inverse_throttle_clipped=min(limit, requested),
                              inverse_brake_request=min(P.BRK_MAX, -net / P.K_BRK) if net < 0. else 0.)
        return throttle, brake, a_cmd


class StraightDriveCalibration:
    """One bounded ramp with measured holds, using only a certified straight."""

    LEVELS = (.034, .037, .040, .043, .046, .048)
    EXTENDED_LEVELS = (.048, .052, .056, .060, .064, .068)
    TRANSITION_LEVELS = (.068, .075, .084, .094, .104)
    WIDE_TRANSITION_LEVELS = (.104, .115, .129, .142)
    RISE_PER_SECOND = .0025
    HOLD_SECONDS = 1.7

    def __init__(self, *, extended=False, transition=False):
        self.extended = extended or bool(transition)
        self.transition = bool(transition)
        self.wide_transition = transition == "wide"
        if self.wide_transition:
            self.levels = self.WIDE_TRANSITION_LEVELS
        elif self.transition:
            self.levels = self.TRANSITION_LEVELS
        else:
            self.levels = self.EXTENDED_LEVELS if extended else self.LEVELS
        self.level = 0
        self.command = self.LEVELS[0]
        self.ready_since = None
        self.started = None
        self.echo_since = None
        self.result = None
        self.entry_speed = None
        self.gain_since = None
        self.discovery = None
        self.rollback_started = None

    @property
    def target(self):
        return self.levels[self.level]

    def stop(self, reason):
        self.ready_since = None
        if self.started is not None and self.result is None:
            self.result = reason

    def update(self, st, pedal, dt, *, clear, speed_target):
        if self.result is not None:
            return None
        velocity_limit = min(speed_target, 25. / 3.6) if self.extended else speed_target
        acceleration_limit = 1.8 if self.extended else 2.5
        if not clear or abs(st.a) >= acceleration_limit or st.v >= velocity_limit - .65:
            self.stop("safety_margin")
            return None
        if self.started is None:
            if pedal < .0335 or abs(st.a) > .25:
                self.ready_since = None
                return None
            if self.ready_since is None:
                self.ready_since = st.sim_t
            if st.sim_t - self.ready_since < .65:
                return None
            self.started = st.sim_t
            self.entry_speed = st.v
        if st.sim_t - self.started >= (26. if self.transition else 24.):
            self.stop("duration_limit")
            return None
        if self.transition:
            self._observe_gain(st, pedal)
            if self.gain_since is not None:
                return self._hold_or_roll_back(st, pedal, dt)
        if abs(pedal - self.target) < .0006 and self.command == self.target:
            if self.echo_since is None:
                self.echo_since = st.sim_t
            elif st.sim_t - self.echo_since >= self._dwell_seconds():
                if self.level == len(self.levels) - 1:
                    self.stop("last_hold_complete")
                    return None
                if abs(st.a) < .45:
                    self.level += 1
                    self.echo_since = None
        else:
            self.echo_since = None
        if abs(st.a) < .65:
            self.command = min(self.target, self.command + self._rise_rate() * min(.05, dt))
        return self.command

    def _dwell_seconds(self):
        if self.transition:
            return .85
        return 1.15 if self.extended else self.HOLD_SECONDS

    def _rise_rate(self):
        if self.transition:
            known_ramp = .014 if self.wide_transition else .010
            return known_ramp if self.level == 0 else .0035
        return .006 if self.extended and self.level == 0 else self.RISE_PER_SECOND

    def _observe_gain(self, st, pedal):
        if self.discovery is not None:
            return
        if st.v < self.entry_speed + .25:
            self.gain_since = None
        elif self.gain_since is None:
            self.gain_since = st.sim_t
        elif st.sim_t - self.gain_since >= .20:
            self.discovery = {"sim_t": st.sim_t, "speed_mps": st.v, "command": self.command,
                              "pedal_feedback": pedal, "acceleration_mps2": st.a}

    def _hold_or_roll_back(self, st, pedal, dt):
        # Freeze the ramp on the first candidate frame. Confirm its duration
        # before calling it a gain. GNSS is checked separately from the raw log.
        if self.discovery is None or st.sim_t - self.discovery["sim_t"] < 2.:
            return self.command
        if self.rollback_started is None:
            self.rollback_started = st.sim_t
        if st.sim_t - self.rollback_started >= 2.:
            self.stop("gain_hold_and_rollback_complete")
            return None
        if pedal >= self.command - .0012:
            self.command = max(self.LEVELS[0], self.command - .004 * min(.05, dt))
        return self.command


class PedalOnsetTrial(StraightDriveCalibration):
    """Training-only observation below the archived abrupt torque transition."""

    def __init__(self, ceiling):
        super().__init__(transition=True)
        if ceiling not in (.800, .814):
            raise ValueError("Unsupported onset experiment")
        self.ceiling = ceiling
        self.phase = "approach"

    @property
    def target(self):
        return self.ceiling

    def update(self, st, pedal, dt, *, clear, speed_target):
        if self.result is not None:
            return None
        if (not clear or not 0. < dt <= .16 or abs(st.a) >= 1.8
                or st.v >= min(speed_target, 25. / 3.6) - .65):
            self.stop("safety_margin")
            return None
        if self.started is None:
            if pedal < .0335 or abs(st.a) > .25:
                self.ready_since = None
                return None
            if self.ready_since is None:
                self.ready_since = st.sim_t
            if st.sim_t - self.ready_since < .65:
                return None
            self.started, self.entry_speed = st.sim_t, st.v
        if st.sim_t - self.started > 45.:
            self.stop("observation_timeout")
            return None

        # The archived pre-onset raw acceleration reached +0.55. An early
        # departure from that band ends high effort, even below the speed ceiling.
        if self.phase != "rollback" and (st.a > .72 or st.v > self.entry_speed + .045):
            self.phase = "rollback"
            self.rollback_started = st.sim_t
            self.discovery = dict(sim_t=st.sim_t, speed_mps=st.v, pedal_feedback=pedal,
                                  acceleration_mps2=st.a, preceding_command=self.command)
        if self.phase == "rollback":
            self.command = .034
            if st.sim_t - self.rollback_started >= 3.:
                self.stop("rollback_observed")
                return None
            return self.command
        if self.command >= self.ceiling and abs(pedal - self.ceiling) <= .0006:
            if self.echo_since is None:
                self.echo_since = st.sim_t
            if st.sim_t - self.echo_since >= 3.:
                self.stop("subthreshold_hold_complete")
                return None
        else:
            self.echo_since = None
        # Run 192235 verified the approach through 0.778. Use the archived
        # 185945 rise rate only below that verified band to leave straight
        # distance for the slow approach and measured hold.
        rate = .058 if self.command < .770 else .008
        # Allow for delayed pedal echo. The upper envelope is independent of dt.
        if abs(st.a) < .60 and self.command - pedal <= .004:
            self.command = min(self.ceiling, self.command + rate * min(dt, .05))
        return self.command


class LowSpeedDrivePacing:
    """Let a low-speed torque request settle before extending it."""

    def __init__(self):
        self.effort_started = None
        self.wait_until = None

    def limit(self, st, throttle, *, enabled):
        if not enabled:
            self.effort_started = self.wait_until = None
            return throttle
        if self.wait_until is not None:
            if st.sim_t < self.wait_until or st.a > .8:
                return min(throttle, .008)
            self.wait_until = None
        if throttle < P.THR_DEAD:
            self.effort_started = None
            return throttle
        if self.effort_started is None:
            self.effort_started = st.sim_t
        if st.sim_t - self.effort_started >= .085 or st.a >= 1.2:
            self.effort_started = None
            self.wait_until = st.sim_t + .27
            return min(throttle, .008)
        return throttle


class StraightCoastProbe:
    """Observe speed recovery below the plateau without increasing normal effort."""

    def __init__(self):
        self.phase = "waiting"
        self.held_since = None
        self.initial_speed = None
        self.started = None
        self.reapply_started = None
        self.command = 0.

    def limit(self, st, throttle, feedback, dt, *, clear):
        if self.phase == "done":
            return throttle
        if not clear:
            self.held_since = None
            if self.phase != "waiting":
                self.phase = "done"
            return throttle
        if self.phase == "waiting":
            if feedback < .0335 or st.v < 4.65 or abs(st.a) > .20:
                self.held_since = None
                return throttle
            if self.held_since is None:
                self.held_since = st.sim_t
            if st.sim_t - self.held_since < .60:
                return throttle
            self.initial_speed = st.v
            self.started = st.sim_t
            self.command = throttle
            self.phase = "coast"
        if self.phase == "coast":
            self.command = max(0., self.command - .05 * min(dt, .05))
            if st.v <= self.initial_speed - .32 or st.sim_t - self.started >= 2.6:
                self.phase = "reapply"
                self.reapply_started = st.sim_t
        elif self.phase == "reapply":
            self.command += .018 * min(dt, .05) if st.a < 1.3 else 0.
            if self.command >= throttle and st.sim_t - self.reapply_started >= 2.0:
                self.phase = "done"
        return min(throttle, self.command)
