"""Protected straight crossing for the versioned scene 18 training resource."""
import math

from .signal25_camera import HeadWitness
from .signal25_release import SignalRelease25Task


class Junction18Witness(HeadWitness):
    # Published intrinsics match the archived mast bearings for this camera.
    expected_fov = 66.009
    horizontal_scale = 1.0
    focal_y = 369.5041


class SignalRelease18Task(SignalRelease25Task):
    scene_number = "18"
    title = "18 十字路口通行 · 灯态确认与出口净空"
    witness_type = Junction18Witness

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.plateau_above_since = None
        self.rear_clearance = None
        self.first_non_green_after_entry = None

    def _drive(self, st, dt, v_target):
        # A measured speed slightly above the lower-ratio plateau used to
        # prevent the calibrated controller from even inspecting the shift.
        # Confirm the response over multiple frames, then use the existing
        # low-torque probe and upper-ratio confirmation.
        near_ceiling = (self.starting and self.launch.ready and self.power.regime == "gear1"
                        and self.frame_age <= .075 and v_target > 5.2
                        and 4.88 <= st.v <= 5.12 and -.9 <= st.a <= .50
                        and self.body.brake < .010)
        if near_ceiling:
            if self.plateau_above_since is None:
                self.plateau_above_since = st.sim_t
            elif st.sim_t - self.plateau_above_since >= .12:
                self.power.regime = "gear2"
                self.upper_confirmed = False
        else:
            self.plateau_above_since = None
        command = super()._drive(st, dt, v_target)
        if (self.starting and self.launch.ready and self.power.regime == "gear1"
                and self.frame_age <= .075 and v_target > 5.2 and st.v >= 4.20):
            # Meter the last part of the lower ratio so the vehicle enters
            # the measured shift band without coasting back from an overshoot.
            forecast = st.v + .18 * max(0.0, st.a)
            pedal_ceiling = max(.0085, .0185 - .035 * max(0.0, forecast - 4.55))
            command.throttle = min(command.throttle, pedal_ceiling)
            self.ctrl.lon.thr = min(self.ctrl.lon.thr, command.throttle)
        return command

    def step_with_camera(self, msg, st, dt, frames):
        output = super().step_with_camera(msg, st, dt, frames)
        if self.cross is not None and self.pending is not None:
            phase = self.pending[0]["phase"]
            rear = st.s - msg.main_vehicle.length / 2
            if self.first_non_green_after_entry is None and phase != "GREEN":
                self.first_non_green_after_entry = {"t": st.sim_t, "phase": phase,
                                                    "rear_m": rear, "last_cross_lane_edge_m": self.conflict_end}
            if self.rear_clearance is None and rear >= self.conflict_end:
                self.rear_clearance = {"t": st.sim_t, "phase": phase, "rear_m": rear,
                                       "last_cross_lane_edge_m": self.conflict_end}
        return output

    @property
    def acceptance(self):
        result = super().acceptance
        result["signal18_release"].update(
            rear_clearance=self.rear_clearance,
            first_non_green_after_entry=self.first_non_green_after_entry,
        )
        return result

    def _awaiting_exit_image(self, st, front, phase, observation):
        # Hold propulsion before the line for a brief camera gap. Fresh
        # public traffic observations and an already verified signal remain
        # necessary, and crossing still requires a new clear image.
        stopping_distance = .45 * st.v + st.v**2 / (2 * 1.4)
        return (self.starting and self.clear_since is not None and phase == "GREEN"
                and self.optics.established and self.frame_age <= .075
                and observation["status"] == "coverage_unverified" and bool(observation["observed_beyond"])
                and st.sim_t - self.optics.road_view <= .70
                and 0.0 <= st.v <= .35 and front > .70 + stopping_distance)

    def _receiving_speed(self, speed):
        return min(speed, 3.6)

    def _downstream_speed_cap(self, station, velocity, mouth_s, speed):
        # The front bumper reaches the receiving lane before the GNSS reference.
        # Reserve measured response time before beginning comfortable deceleration.
        receiving_speed = self._receiving_speed(speed)
        space = max(0.0, mouth_s - station - self.body.length / 2 - .45 * max(0.0, velocity))
        return min(speed, math.sqrt(receiving_speed**2 + 2 * 1.4 * space))
