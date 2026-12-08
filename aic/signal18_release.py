"""Protected straight crossing for the versioned scene 18 training resource."""
import math

from .signal25_camera import RegisteredPhaseWitness
from .signal25_release import SignalRelease25Task


class Junction18Witness(RegisteredPhaseWitness):
    # Published intrinsics match the archived mast bearings for this camera.
    expected_fov = 66.009
    horizontal_scale = 1.0
    focal_y = 369.5041

    search_neighbor_centers = False


class StraightCrossingWitness(Junction18Witness):
    search_neighbor_centers = True


class SignalRelease18Task(SignalRelease25Task):
    scene_number = "18"
    title = "18 十字路口通行 · 灯态确认与出口净空"
    witness_type = StraightCrossingWitness
    front_stop_buffer_m = 1.0

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.rear_clearance = None
        self.first_non_green_after_entry = None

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
