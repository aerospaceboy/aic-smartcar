"""Apply the tested low-speed actuators to the parallel slot geometry."""
import math

from .park21_service import (
    ContinuousForwardDrive,
    ParkingDrive,
    SmoothVerticalManeuver,
    SmoothVerticalTask,
    clip,
)
from .parking_parallel import ParallelAdjustment, ParallelPastTask
from .parking_plan import wrap


class SmoothParallelManeuver(SmoothVerticalManeuver, ParallelAdjustment):
    def __init__(self):
        super().__init__()
        self.travel_gear = None
        self.reverse_reference = None
        self.reverse_motion = 0.0
        self.curvature_residual = 0.0
        self.curvature_bias = 0.0

    def step(self, msg, st, dt, goal):
        control, done = super().step(msg, st, dt, goal)
        if (control is None or control.brake != 0.10 or self.plan is not None
                or not self.stationary or self.failure or self.marking_stopped):
            return control, done
        gap = self.stationary["last_feedback"]["closest_obstacle_m"]
        speed = abs(st.v)
        # Keep the original sweep reserve and reserve room for the measured
        # brake delay before requesting service pressure.
        service_need = 1.25 + 0.35 * speed + speed**2 / (2 * 0.95) + 0.08
        if gap is not None and gap > service_need:
            control.brake = clip(0.026 + 0.040 * speed, 0.026, 0.068)
        return control, done

    @staticmethod
    def _signed_curvature(steering):
        magnitude = abs(steering)
        return -math.copysign(0.262 * min(magnitude, 0.60) + 0.36 * max(0.0, magnitude - 0.60), steering)

    def _track(self, st, segment, pose):
        control, at_end = super()._track(st, segment, pose)
        if (self.failure or at_end or segment.gear != "R" or self.index + 2 != len(self.plan)
                or self.plan[-1].gear != "D" or abs(segment.curvature) > 0.16):
            self.reverse_reference = None
            return control, at_end

        station, reference = min(self.samples[self.index],
                                 key=lambda sample: math.dist(pose[:2], sample[1][:2]))
        previous = self.reverse_reference
        self.reverse_reference = pose
        if previous is not None and station > 0.45 and st.v < -0.035:
            progress = (pose[0] - previous[0]) * math.cos(previous[2])
            progress += (pose[1] - previous[1]) * math.sin(previous[2])
            if progress < -0.0005:
                self.reverse_motion += progress
                feedback = self._signed_curvature(self.feedback.steering)
                self.curvature_residual += wrap(pose[2] - previous[2]) - feedback * progress
            if self.reverse_motion <= -0.40:
                bias = clip(self.curvature_residual / self.reverse_motion, -0.020, 0.020)
                self.curvature_bias += 0.45 * (bias - self.curvature_bias)
                self.reverse_motion = self.curvature_residual = 0.0

        lateral = (pose[1] - reference[1]) * math.cos(reference[2])
        lateral -= (pose[0] - reference[0]) * math.sin(reference[2])
        reference_curvature = self._signed_curvature(control.steering)
        correction = clip(-self.curvature_bias - 0.50 * lateral, -0.031, 0.031)
        curvature = reference_curvature + correction
        magnitude = abs(curvature)
        steer = magnitude / 0.262 if magnitude <= 0.157 else 0.60 + (magnitude - 0.157) / 0.36
        control.steering = -math.copysign(min(1.0, steer), curvature)
        self.acceptance["seat_alignment"] = {
            "station_m": station, "lateral_m": lateral, "curvature_bias_m_inv": self.curvature_bias,
            "heading_error_deg": math.degrees(wrap(pose[2] - reference[2])),
        }
        return control, at_end

    def _gear_interlock(self, gear, observed, speed, dt):
        if gear != self.travel_gear:
            self.travel_gear = gear
            self.forward = ContinuousForwardDrive()
            self.motion = ParkingDrive()
        return super()._gear_interlock(gear, observed, speed, dt)


class SmoothParallelTask(SmoothVerticalTask, ParallelPastTask):
    title = "22 平行泊车连续低速控制"
    # Preserve the guarded pre-alignment region with the longer swept approach.
    approach_cruise = 0.96
    trace_filename = "park22-motion.jsonl"

    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.maneuver = SmoothParallelManeuver()
