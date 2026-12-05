"""Bounded training-only camera approach outside published regions."""

from __future__ import annotations

import math

import cv2
import numpy as np
from metacar import GearMode, RegionType, VehicleControl

from . import params as P
from .launch_stop import HoldStop, PulseCreep
from .longitudinal import LongitudinalController
from .vla import yellow_board_candidates


def region_forward_clearance(x: float, y: float, yaw: float, region, padding_m: float = 0.0) -> float | None:
    """Intersect the forward ray with a public rectangular region boundary."""
    angle = -math.radians(region.ori_z)
    dx, dy = x - region.pos_x, y - region.pos_y
    cosine, sine = math.cos(angle), math.sin(angle)
    local_start = (cosine * dx + sine * dy, -sine * dx + cosine * dy)
    direction = (math.cos(yaw - angle), math.sin(yaw - angle))
    near, far = -math.inf, math.inf
    for point, rate, half in zip(local_start, direction, (region.length / 2, region.width / 2)):
        half += padding_m
        if abs(rate) < 1e-8:
            if abs(point) > half:
                return None
            continue
        a, b = sorted(((-half - point) / rate, (half - point) / rate))
        near, far = max(near, a), min(far, b)
    return max(0.0, near) if far >= max(0.0, near) else None


def inspect_corridor(image: np.ndarray) -> dict:
    """Check the observed near-field pavement in the training aperture."""
    height, width = image.shape[:2]
    aperture = image[round(height * 0.595):round(height * 0.86), round(width * 0.35):round(width * 0.65)]
    ground = cv2.inRange(cv2.cvtColor(aperture, cv2.COLOR_BGR2HSV), (8, 10, 55), (45, 175, 255))
    _, _, stats, _ = cv2.connectedComponentsWithStats(cv2.bitwise_not(ground))
    area = cv2.countNonZero(ground) / ground.size
    obstruction = int(max(stats[1:, cv2.CC_STAT_AREA], default=0)) / ground.size
    boards = yellow_board_candidates(image)
    return {"pavement_fraction": round(area, 4), "other_max_area_fraction": round(obstruction, 4),
            "board_px": list(boards[0]) if boards else None, "clear": area >= 0.97 and obstruction < 0.02}


class ObservationPulse:
    """One stationary-gear-acknowledged pulse, followed only by motion observation and braking."""

    throttle = 0.016

    def __init__(self) -> None:
        self.arm_t = None
        self.drive_since = None
        self.pulse_t = None
        self.start_distance = 0.0
        self.first_feedback = None
        self.brake = 0.0
        self.reason = None
        self.still_since = None

    def step(self, main, now: float, dt: float, distance: float) -> VehicleControl:
        speed = abs(main.speed)
        if self.arm_t is None:
            self.arm_t = now
        if self.pulse_t is None:
            if now - self.arm_t >= 2.0:
                self.reason = "未收到稳定前进挡反馈，未给油"
                return VehicleControl(gear=GearMode.DRIVE)
            if main.gear is GearMode.DRIVE and speed <= 0.05:
                if self.drive_since is None:
                    self.drive_since = now
                if now - self.drive_since >= 0.15:
                    self.pulse_t, self.start_distance = now, distance
                    return VehicleControl(gear=GearMode.DRIVE, throttle=self.throttle)
            else:
                self.drive_since = None
            return VehicleControl(gear=GearMode.DRIVE)

        elapsed = now - self.pulse_t
        displacement = distance - self.start_distance
        if self.first_feedback is None and (main.speed >= 0.06 or displacement >= 0.015):
            self.first_feedback = {"sim_t": now, "signed_speed_mps": main.speed,
                                   "displacement_m": round(displacement, 3)}

        demand = 0.06 if speed > 0.35 else 0.0
        increment = 0.25 * min(dt, 0.05)
        self.brake += min(increment, max(-increment, demand - self.brake))
        if speed <= 0.05 and self.brake <= 0.001:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None

        settled = self.still_since is not None and now - self.still_since >= 0.2
        if self.first_feedback is not None and elapsed >= 0.7 and settled:
            self.reason = "单帧给油的车辆反馈已完成观察"
        elif self.first_feedback is None and elapsed >= 1.8:
            self.reason = "单帧给油后未观察到可核实的前移响应"
        elif elapsed >= 2.5:
            self.reason = "达到单帧给油后的观察预算"
        return VehicleControl(gear=GearMode.DRIVE, brake=self.brake)

    def evidence(self) -> dict:
        return {"pulse_count": int(self.pulse_t is not None), "pulse_sim_t": self.pulse_t,
                "throttle": self.throttle, "drive_ack_since_sim_t": self.drive_since,
                "first_feedback": self.first_feedback, "reason": self.reason}


class PlainLaunchObservation:
    """Exercise one existing plain launch ramp under the camera approach guards."""

    throttle_cap = 0.0165
    speed_cut_mps = 0.40
    launch_budget_s = 8.0

    def __init__(self) -> None:
        self.controller = LongitudinalController(v_cruise=self.speed_cut_mps)
        self.armed_at = None
        self.drive_since = None
        self.first_command = None
        self.first_feedback = None
        self.peak_command = 0.0
        self.reason = None

    def step(self, main, now: float, acceleration: float, dt: float) -> VehicleControl:
        if self.reason is not None:
            return VehicleControl(gear=GearMode.DRIVE)
        if self.armed_at is None:
            self.armed_at = now
        if main.gear is not GearMode.DRIVE or self.drive_since is None:
            if self.first_command is not None:
                self.reason = "平滑起步后前进挡失去确认"
            elif now - self.armed_at >= 2.0:
                self.reason = "未收到稳定前进挡反馈，未给油"
            self.drive_since = now if main.gear is GearMode.DRIVE and abs(main.speed) <= 0.05 else None
            return VehicleControl(gear=GearMode.DRIVE)
        if main.throttle > 0.002 and self.first_feedback is None and self.first_command is not None:
            self.first_feedback = {"sim_t": now, "throttle": main.throttle, "speed_mps": main.speed}
        if main.speed < -0.05:
            self.reason = "平滑起步时出现反向移动"
        elif abs(main.speed) >= self.speed_cut_mps:
            self.reason = "达到平滑起步观察速度，结束给油"
        elif now - self.drive_since >= self.launch_budget_s:
            self.reason = "达到单次平滑起步观察预算"
        if self.reason or now - self.drive_since < 0.15:
            return VehicleControl(gear=GearMode.DRIVE)

        prior = P.LAUNCH_STRATEGY, P.PLAIN_LAUNCH_THR
        try:
            P.LAUNCH_STRATEGY, P.PLAIN_LAUNCH_THR = "plain", self.throttle_cap
            throttle, _, _ = self.controller.step(main.speed, acceleration, self.speed_cut_mps, dt)
        finally:
            P.LAUNCH_STRATEGY, P.PLAIN_LAUNCH_THR = prior
        self.peak_command = max(self.peak_command, throttle)
        if throttle > 0.0 and self.first_command is None:
            self.first_command = {"sim_t": now, "throttle": throttle}
        return VehicleControl(gear=GearMode.DRIVE, throttle=throttle)

    def evidence(self) -> dict:
        return {"throttle_cap": self.throttle_cap, "speed_cut_mps": self.speed_cut_mps,
                "launch_budget_s": self.launch_budget_s, "drive_since_sim_t": self.drive_since,
                "first_command": self.first_command, "first_feedback": self.first_feedback,
                "peak_command": self.peak_command, "reason": self.reason}


class BoardApproach:
    """Capture a closer view while remaining outside the published zone."""

    def __init__(self, distance: float, regions, *, parking_area: bool = False,
                 gentle: bool = False, feedback: bool = False, plain: bool = False):
        self.requested = distance
        self.parking_area = parking_area
        types = ({RegionType.NORMAL_PARKING, RegionType.RESTRICTED_PARKING} if parking_area
                 else {RegionType.FUNCTION_ZONE})
        self.regions = [region for region in regions if region.type in types]
        self.pose = None
        self.travel_limit = 0.0
        self.start_clearance = None
        self.start_parking_edges = []
        self.distance = 0.0
        self.max_speed = 0.0
        self.max_abs_acceleration = 0.0
        self.phase = "wait_visual"
        self.reason = ""
        self.first_stop = None
        self.visual = None
        self.last_frame = -math.inf
        self.valid_frames = 0
        self.creep = PulseCreep(thr=0.016, on=1) if gentle else PulseCreep(on=2)
        self.feedback = ObservationPulse() if feedback else None
        self.plain = PlainLaunchObservation() if plain else None
        self.stopper = HoldStop(hold_sec=0.7)
        self.last_t = None
        self.last_speed = None

    def stop(self, reason: str) -> None:
        if self.phase not in {"stopping", "parked"}:
            self.phase, self.reason = "stopping", reason
            self.first_stop = {"sim_t": self.last_t, "distance_m": round(self.distance, 3),
                               "signed_speed_mps": self.last_speed,
                               "max_frame_speed_derivative_mps2": round(self.max_abs_acceleration, 3)}

    def step(self, message, frames, now: float) -> VehicleControl:
        pose, main = message.pose_gnss, message.main_vehicle
        yaw = -math.radians(pose.ori_z)
        speed = abs(main.speed)
        self.max_speed = max(speed, self.max_speed)
        dt = 1 / 30 if self.last_t is None else max(0.0, now - self.last_t)
        acceleration = 0.0
        if self.last_speed is not None and dt >= 0.015:
            acceleration = (main.speed - self.last_speed) / dt
            self.max_abs_acceleration = max(self.max_abs_acceleration, abs(acceleration))
        self.last_speed = main.speed
        self.last_t = now
        image = next((frame.frame for frame in frames if str(frame.id) == "0" and frame.frame is not None
                      and min(frame.frame.shape[:2]) >= 64), None)
        if image is not None and self.phase in {"wait_visual", "approach"}:
            self.last_frame = now
            self.visual = inspect_corridor(image)
            visual_ok = self.visual["clear"] and (self.parking_area or self.visual["board_px"])
            self.valid_frames = self.valid_frames + 1 if visual_ok else 0

        if self.phase == "wait_visual" and self.valid_frames >= 3 and now >= 0.5:
            distances = [region_forward_clearance(pose.pos_x, pose.pos_y, yaw, region) for region in self.regions]
            self.start_clearance = min((distance for distance in distances if distance is not None), default=None)
            if self.start_clearance is not None:
                self.travel_limit = min(self.requested, self.start_clearance - main.length / 2 - 2.0)
            if self.parking_area:
                padding = math.hypot(main.length, main.width) / 2 + 2.0
                guarded = [region_forward_clearance(pose.pos_x, pose.pos_y, yaw, region, padding)
                           for region in self.regions]
                self.start_parking_edges = [
                    {"id": region.id, "type": region.type.name, "forward_clearance_m": raw,
                     "footprint_guarded_clearance_m": reserved}
                    for region, raw, reserved in zip(self.regions, distances, guarded)
                ]
                self.travel_limit = min(self.travel_limit, min((d for d in guarded if d is not None), default=0.0))
            if self.travel_limit < 0.75:
                self.stop("公开区域边界未证实足够接近空间")
            else:
                self.pose = (pose.pos_x, pose.pos_y, yaw)
                self.phase = "approach"
        if self.phase == "wait_visual" and now > 4.0:
            self.stop("未持续看到清晰近地通道" if self.parking_area else "未持续看到说明牌与清晰近地通道")

        if self.pose is not None:
            x0, y0, yaw0 = self.pose
            dx, dy = pose.pos_x - x0, pose.pos_y - y0
            self.distance = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            cross = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
            yaw_error = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        if self.phase == "approach":
            parking_edges = []
            if self.parking_area:
                padding = math.hypot(main.length, main.width) / 2 + 2.0
                parking_edges = [region_forward_clearance(pose.pos_x, pose.pos_y, yaw, region, padding)
                                 for region in self.regions]
            if speed > 0.9:
                self.stop("车速超出观测窗口")
            elif abs(cross) > 0.22 or yaw_error > math.radians(4):
                self.stop("位姿超出观测窗口")
            elif self.max_abs_acceleration > 5.0:
                self.stop("帧间速度变化超出加速度观测窗口")
            elif now - self.last_frame > 0.45 or not self.visual["clear"]:
                self.stop("相机失新或疑似近地遮挡")
            elif not self.parking_area and not self.visual["board_px"]:
                self.stop("说明牌失去观测")
            elif any(edge is not None and edge <= 0.25 for edge in parking_edges):
                self.stop("达到停车区域车身安全边界")
            elif self.distance >= self.travel_limit - 0.25:
                self.stop("达到接近采样距离")
            elif self.feedback is not None:
                control = self.feedback.step(main, now, dt, self.distance)
                if self.feedback.reason is None:
                    return control
                self.stop(self.feedback.reason)
            elif self.plain is not None:
                control = self.plain.step(main, now, acceleration, dt)
                if self.plain.reason is None:
                    return control
                self.stop(self.plain.reason)
            else:
                if speed > 0.40:
                    return VehicleControl(gear=GearMode.DRIVE, brake=0.06, throttle=0.0, steering=0.0)
                return self.creep.step()

        if self.phase == "stopping":
            control, parked = self.stopper.step(speed, dt)
            if parked:
                self.phase = "parked"
            return control
        return VehicleControl(gear=GearMode.PARKING, brake=0.0, throttle=0.0, steering=0.0)

    def evidence(self) -> dict:
        evidence = {"phase": self.phase, "reason": self.reason, "requested_m": self.requested,
                "travel_limit_m": round(self.travel_limit, 3), "distance_m": round(self.distance, 3),
                "start_region_clearance_m": self.start_clearance, "max_speed_mps": round(self.max_speed, 3),
                "max_frame_speed_derivative_mps2": round(self.max_abs_acceleration, 3),
                "last_visual": self.visual, "first_stop": self.first_stop,
                "pulse": {"throttle": self.creep.thr, "energized_frames": self.creep.on}}
        if self.parking_area:
            evidence["parking_region_edges"] = self.start_parking_edges
        if self.feedback is not None:
            evidence.pop("pulse")
            evidence["feedback_pulse"] = self.feedback.evidence()
        if self.plain is not None:
            evidence.pop("pulse")
            evidence["plain_launch_observation"] = self.plain.evidence()
        return evidence
