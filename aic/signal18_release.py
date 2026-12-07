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

    def _receiving_speed(self, speed):
        return min(speed, 3.6)

    def _downstream_speed_cap(self, station, velocity, mouth_s, speed):
        # The front bumper reaches the receiving lane before the GNSS reference.
        # Reserve measured response time before beginning comfortable deceleration.
        receiving_speed = self._receiving_speed(speed)
        space = max(0.0, mouth_s - station - self.body.length / 2 - .45 * max(0.0, velocity))
        return min(speed, math.sqrt(receiving_speed**2 + 2 * 1.4 * space))
