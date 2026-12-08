"""Scene 02 candidate with feedback-controlled departure and observed hold."""
from metacar import GearMode, VehicleControl

from .signal20_release import RightTurnStart
from .tasks import StopTask


class ServiceStop02Task(StopTask):
    title = "02 车辆停止 · 平顺起步与驻车计时"
    manages_completion = True

    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        self.departure = RightTurnStart()
        self.body = None
        self.last = None
        self.strict_since = None
        self.park_since = None
        self.longest_strict = 0.
        self.longest_park = 0.
        self.position = None

    def _drive(self, st, dt, v_target):
        if self.departure.ready:
            return super()._drive(st, dt, v_target)
        throttle, brake = self.departure.step(st, self.body, dt)
        if self.departure.ready:
            self.ctrl.lon._launched = True
            self.ctrl.lon.sync_to(st.v)
            self.ctrl.lon.thr = min(throttle, self.body.throttle)
        steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
        return VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steering)

    def step(self, msg, st, dt):
        self.body = msg.main_vehicle
        out = super().step(msg, st, dt)
        if out.vc.gear == GearMode.PARKING and abs(st.v) > .05:
            out.vc = VehicleControl(gear=GearMode.DRIVE, brake=.045, steering=out.vc.steering)
        near = st.d_goal <= self.sp.stop_tol
        parked = near and self.body.gear == GearMode.PARKING
        strict = near and abs(st.v) <= 1e-6 and abs(st.a) <= 1e-6
        continuous = self.last is not None and 0. < st.sim_t - self.last <= .10
        self.last = st.sim_t
        if strict:
            if not continuous or self.strict_since is None:
                self.strict_since = st.sim_t
            self.longest_strict = max(self.longest_strict, st.sim_t - self.strict_since)
        else:
            self.strict_since = None
        if parked:
            if not continuous or self.park_since is None:
                self.park_since = st.sim_t
            self.longest_park = max(self.longest_park, st.sim_t - self.park_since)
            self.position = {"t": st.sim_t, "distance_m": st.d_goal, "speed_mps": st.v}
        else:
            self.park_since = None
        # Leave the run under SDK control even after the local timer is met.
        out.done = False
        return out

    @property
    def acceptance(self):
        return {"complete": self.position is not None and self.longest_strict >= self.sp.hold_sec,
                "service_stop_02": {"latest_parked_pose": self.position, "goal_tolerance_m": self.sp.stop_tol,
                                    "longest_strict_stationary_s": self.longest_strict,
                                    "longest_park_feedback_s": self.longest_park,
                                    "required_stationary_s": self.sp.hold_sec}}
