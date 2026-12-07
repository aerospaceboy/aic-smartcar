"""Slope parking candidate using measured chassis grade and guarded low-speed actuation."""
import math

from .park21_service import ContinuousForwardDrive, clip
from .park22_service import SmoothParallelManeuver, SmoothParallelTask
from .parking_parallel import SlopeParallelPastTask


class ParkingGrade:
    def __init__(self):
        self.anchor = None
        self.value = 0.0

    def observe(self, st, height):
        pose = (st.x, st.y, height, st.yaw)
        if self.anchor is None:
            self.anchor = pose
            return
        x, y, z, yaw = self.anchor
        distance = (st.x - x) * math.cos(yaw) + (st.y - y) * math.sin(yaw)
        if abs(distance) >= 0.24:
            self.value += 0.52 * (clip((height - z) / distance, -0.24, 0.24) - self.value)
            self.anchor = pose


class InclineForwardDrive(ContinuousForwardDrive):
    def __init__(self, grade):
        super().__init__()
        self.grade = grade

    def launch_limits(self):
        allowance = 0.040 * max(0.0, self.grade.value)
        return min(0.020, 0.0098 + allowance), 0.0050 + allowance

    def cruise_ceiling(self, speed):
        # Grant continuous traction authority for observed uphill grade.
        # The measured acceleration still closes the loop on the actual pedal.
        allowance = 0.046 * max(0.0, self.grade.value)
        return min(0.022, super().cruise_ceiling(speed) + allowance)


class SmoothSlopeParkingManeuver(SmoothParallelManeuver):
    max_lane_offset_m = 0.05

    def __init__(self, grade):
        super().__init__()
        self.stop_past_m = 4.15
        self.grade = grade

    def _gear_interlock(self, gear, observed, speed, dt):
        changing_direction = gear != self.travel_gear
        control = super()._gear_interlock(gear, observed, speed, dt)
        if changing_direction:
            self.forward = InclineForwardDrive(self.grade)
        if control is not None and observed != gear and abs(self.grade.value) >= 0.08:
            control.brake = max(control.brake, 0.055)
        return control


class SmoothSlopeParkingTask(SmoothParallelTask):
    title = "24 斜坡泊车坡度反馈控制"
    scene_names = SlopeParallelPastTask.scene_names
    approach_cruise = 0.84
    trace_filename = "park24-motion.jsonl"

    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.grade = ParkingGrade()
        self.approach = InclineForwardDrive(self.grade)
        self.maneuver = SmoothSlopeParkingManeuver(self.grade)

    def step(self, msg, st, dt):
        self.grade.observe(st, msg.pose_gnss.pos_z)
        self.maneuver.acceptance["observed_grade"] = self.grade.value
        return super().step(msg, st, dt)
