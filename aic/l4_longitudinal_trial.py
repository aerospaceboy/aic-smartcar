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
    RISE_PER_SECOND = .0025
    HOLD_SECONDS = 1.7

    def __init__(self):
        self.level = 0
        self.command = self.LEVELS[0]
        self.ready_since = None
        self.started = None
        self.echo_since = None
        self.result = None

    @property
    def target(self):
        return self.LEVELS[self.level]

    def stop(self, reason):
        self.ready_since = None
        if self.started is not None and self.result is None:
            self.result = reason

    def update(self, st, pedal, dt, *, clear, speed_target):
        if self.result is not None:
            return None
        if not clear or abs(st.a) >= 2.5 or st.v >= speed_target - .65:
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
        if st.sim_t - self.started >= 24.:
            self.stop("duration_limit")
            return None
        if abs(pedal - self.target) < .0006 and self.command == self.target:
            if self.echo_since is None:
                self.echo_since = st.sim_t
            elif st.sim_t - self.echo_since >= self.HOLD_SECONDS:
                if self.level == len(self.LEVELS) - 1:
                    self.stop("last_hold_complete")
                    return None
                if abs(st.a) < .45:
                    self.level += 1
                    self.echo_since = None
        else:
            self.echo_since = None
        if abs(st.a) < .65:
            self.command = min(self.target, self.command + self.RISE_PER_SECOND * min(.05, dt))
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
