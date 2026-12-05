"""A stationary training comparison using the public SDK front-light feedback."""

from __future__ import annotations

import math

from metacar import GearMode, VehicleControl


class StationaryLightProbe:
    phases = (("off_before", False), ("on", True), ("off_after", False))
    phase_seconds = 3.0
    stationary_seconds = 0.5
    feedback_seconds = 0.25
    pose_tolerance_m = .02
    orientation_tolerance_deg = .25
    expected_cameras = frozenset({"0", "1", "2", "3"})

    def __init__(self):
        self.anchor = None
        self.still_since = None
        self.started = None
        self.phase = None
        self.capture_phase = None
        self.feedback_since = None
        self.reason = None
        self.sequence_completed = False
        self.phase_evidence: dict[str, dict] = {}

    @staticmethod
    def _pose(gnss):
        return ((gnss.pos_x, gnss.pos_y, gnss.pos_z), (gnss.ori_x, gnss.ori_y, gnss.ori_z))

    @classmethod
    def _same_pose(cls, first, second) -> bool:
        distance = math.dist(first[0], second[0])
        angle = max(abs((a - b + 180.0) % 360.0 - 180.0) for a, b in zip(first[1], second[1]))
        return distance <= cls.pose_tolerance_m and angle <= cls.orientation_tolerance_deg

    def stop(self, reason: str) -> None:
        self.capture_phase = None
        if self.reason is None:
            self.reason = reason

    def step(self, message, wall_s: float, sim_t: float) -> VehicleControl:
        self.capture_phase = None
        control = VehicleControl(gear=GearMode.PARKING)
        if self.reason is not None:
            return control
        car = message.main_vehicle
        feedback = getattr(car, "headlights_on", None)
        if not isinstance(feedback, bool):
            self.stop("SDK 未提供可核实的前灯反馈")
            return control
        pose = self._pose(message.pose_gnss)
        stationary = (car.gear is GearMode.PARKING and abs(car.speed) <= .05
                      and all(math.isfinite(value) for part in pose for value in part))
        if self.started is None:
            if not stationary:
                self.still_since = self.anchor = None
                return control
            if self.anchor is None or not self._same_pose(self.anchor, pose):
                self.still_since, self.anchor = wall_s, pose
                return control
            if wall_s - self.still_since < self.stationary_seconds:
                return control
            self.started = wall_s
        elif not stationary or not self._same_pose(self.anchor, pose):
            self.stop("驻车反馈或同位姿条件失效，结束照度对照")
            return control

        index = int((wall_s - self.started) / self.phase_seconds)
        if index >= len(self.phases):
            self.sequence_completed = True
            self.stop("完成关开关照度采样时段")
            return control
        phase, requested = self.phases[index]
        if phase != self.phase:
            self.phase = phase
            self.feedback_since = None
            self.phase_evidence[phase] = {"headlights_requested": requested, "requested_wall_s": round(wall_s, 3),
                                          "requested_sim_t": sim_t, "paired_camera_sets": []}
        if feedback != requested:
            self.feedback_since = None
        elif self.feedback_since is None:
            self.feedback_since = wall_s
        elif wall_s - self.feedback_since >= self.feedback_seconds:
            record = self.phase_evidence[phase]
            record.setdefault("confirmed_feedback_wall_s", round(wall_s, 3))
            record.setdefault("confirmed_feedback_sim_t", sim_t)
            self.capture_phase = phase
        return VehicleControl(gear=GearMode.PARKING, headlights_on=requested)

    def record_camera_set(self, images: dict[str, str], sim_t: float, wall_s: float) -> None:
        if self.capture_phase is not None and images.keys() == self.expected_cameras:
            self.phase_evidence[self.capture_phase]["paired_camera_sets"].append(
                {"sim_t": sim_t, "wall_s": round(wall_s, 3), "images_by_camera": images})

    def evidence(self) -> dict:
        all_phases_valid = all(len(self.phase_evidence.get(phase, {}).get("paired_camera_sets", [])) >= 2
                               for phase, _ in self.phases)
        return {"reason": self.reason, "sequence_completed": self.sequence_completed,
                "confirmed_paired_comparison": self.sequence_completed and all_phases_valid,
                "stationary_anchor_pose": self.anchor if self.started is not None else None,
                "pose_tolerance_m": self.pose_tolerance_m,
                "orientation_tolerance_deg": self.orientation_tolerance_deg,
                "started_wall_s": self.started, "phases": self.phase_evidence,
                "controls": "P with zero throttle and steering; only the public headlights field varies"}
