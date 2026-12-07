"""Slope parking candidate using measured chassis grade and guarded low-speed actuation."""
import math

from metacar import GearMode, VehicleControl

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
        self.on_incline = False
        self.filtered_incline_a = 0.0
        self.rollback = None
        self.reverse_start = None
        self.hill_start = None
        self.hill_pressure = 0.0
        self.hill_torque_since = None

    def step(self, st, car, dt, target):
        grade = self.grade.value
        if self.rollback is not None:
            return 0.0, 0.12
        if car.gear != GearMode.DRIVE:
            self.on_incline = False
            return super().step(st, car, dt, target)
        if st.v < -0.05:
            if self.reverse_start is None:
                self.reverse_start = (st.x, st.y)
            lost = math.dist(self.reverse_start, (st.x, st.y))
            if st.v <= -0.21 or lost >= 0.080:
                self.rollback = (st.sim_t, st.v, lost)
                return 0.0, 0.12
        elif st.v >= 0.035:
            self.reverse_start = None

        if grade < (0.042 if self.on_incline else 0.055):
            self.on_incline = False
            return super().step(st, car, dt, target)

        dt = min(0.055, dt)
        # The feedforward provides the torque needed just to stay in motion.
        # Feedback corrects the grade model without repeatedly dropping the clutch.
        holding = 0.004 + 9.81 * grade / 151.0
        if not self.on_incline:
            self.on_incline = True
            self.engaged = self.feedback_confirmed = True
            self.pedal = max(car.throttle, holding - 0.0015) if st.v < 0.17 else car.throttle
            self.filtered_incline_a = st.a
        if self.hill_start is None and car.brake >= 0.065 and abs(st.v) <= 0.055:
            self.hill_start = st.sim_t
            self.hill_pressure = min(0.17, car.brake)
        if self.hill_start is not None and self.hill_pressure > 0.0:
            # Stationary hill hold only. Establish uphill torque before releasing
            # service pressure, then return to exclusive pedal commands.
            torque = clip(holding + 0.0008, 0.0, 0.021)
            if car.throttle >= torque - 0.001:
                if self.hill_torque_since is None:
                    self.hill_torque_since = st.sim_t
                if st.sim_t - self.hill_torque_since >= 0.15:
                    self.hill_pressure = max(0.0, self.hill_pressure - 0.46 * dt)
            else:
                self.hill_torque_since = None
            if st.sim_t - self.hill_start >= 0.95 and self.hill_pressure > 0.0:
                self.rollback = (st.sim_t, st.v, 0.0)
                return 0.0, 0.12
            self.pedal = torque
            return torque, self.hill_pressure
        self.filtered_incline_a += (1.0 - math.exp(-dt / 0.11)) * (st.a - self.filtered_incline_a)
        predicted_speed = st.v + 0.16 * self.filtered_incline_a
        desired_a = clip(1.30 * (target - predicted_speed), -0.90, 0.82)
        demand = clip(holding + (desired_a - 0.62 * self.filtered_incline_a) / 174.0, 0.0, 0.022)
        self.pedal += clip(demand - self.pedal, -0.045 * dt, 0.022 * dt)
        if st.v > target + 0.31:
            brake = clip(0.075 * (st.v - target - 0.17), 0.0, 0.052)
            return 0.0, brake
        return (self.pedal if car.brake < 0.012 else 0.0), 0.0


class SmoothSlopeParkingManeuver(SmoothParallelManeuver):
    max_lane_offset_m = 0.05

    def __init__(self, grade):
        super().__init__()
        self.stop_past_m = 4.15
        self.grade = grade
        self.staging_hold_since = None
        self.rest_pose = None

    def _staging_needs_braking(self, car, st):
        if self.staging_hold_since is None and abs(st.v) <= 0.14 and car.throttle <= 0.002:
            self.staging_hold_since = st.sim_t
        return self.staging_hold_since is None

    def _staging_hold_command(self):
        return VehicleControl(gear=GearMode.DRIVE, brake=0.17)

    def _staging_hold_confirmed(self, car, st):
        # Wheel speed can oscillate at rest on the slope. Require displacement,
        # wheel speed and the service-brake acknowledgement to agree.
        if car.gear != GearMode.DRIVE or car.brake < 0.15 or car.throttle > 0.002 or abs(st.v) > 0.075:
            self.rest_pose = None
        elif self.rest_pose is None or math.dist(self.rest_pose[:2], (st.x, st.y)) > 0.006:
            self.rest_pose = (st.x, st.y, st.sim_t)
        return self.rest_pose is not None and st.sim_t - self.rest_pose[2] >= 0.35

    def _pause_before_search(self, msg, st):
        return False

    def step(self, msg, st, dt, goal):
        control, done = super().step(msg, st, dt, goal)
        if control is not None and control.gear == GearMode.DRIVE and control.brake >= 0.16 and self.plan is None:
            elapsed = st.sim_t - self.staging_hold_since
            self.note = "坡道预对齐：持续保持服务制动并核验车身静止"
            if elapsed > 4.0:
                self.failure = "坡道服务驻停未获得稳定车身反馈"
                if abs(st.v) <= 0.045:
                    control.gear = GearMode.PARKING
        return control, done

    def _gear_interlock(self, gear, observed, speed, dt):
        changing_direction = gear != self.travel_gear
        control = super()._gear_interlock(gear, observed, speed, dt)
        if changing_direction:
            self.forward = InclineForwardDrive(self.grade)
        if control is not None and abs(self.grade.value) >= 0.08:
            control.brake = max(control.brake, 0.076)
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
        output = super().step(msg, st, dt)
        rollback = self.approach.rollback or getattr(self.maneuver.forward, "rollback", None)
        if rollback is not None:
            self.maneuver.acceptance["rollback_stop"] = {
                "t_s": rollback[0], "speed_mps": rollback[1], "distance_m": rollback[2],
            }
            output.vc.throttle = 0.0
            output.vc.brake = 0.12
            if abs(st.v) <= 0.045:
                output.vc.gear = GearMode.PARKING
            if msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) <= 0.045:
                output.failure = "坡道持续后溜，已制动并确认 P 挡"
        return output
