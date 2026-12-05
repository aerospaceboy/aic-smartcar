"""Passive observations for reviewing the existing training overtake candidate."""

from __future__ import annotations

import math

from .parking_plan import VehicleFootprint, to_local


class OvertakeReview:
    """Check sampled published obstacle geometry without changing decisions."""

    def __init__(self):
        self.eligible_frames = 0
        self.sampled_frames = 0
        self.missing_geometry = 0
        self.overlap_frames = 0
        self.nearest = None
        self.first_overlap = None
        self.first_left_conflict = None
        self.first_return_conflict = None

    def observe(self, msg, st, physical_types, traffic, left_conflicts, return_conflicts) -> bool:
        pose = st.x, st.y, st.yaw
        car = msg.main_vehicle
        if not all(math.isfinite(v) for v in (*pose, car.length, car.width)) or min(car.length, car.width) <= 0.0:
            return False
        ego = VehicleFootprint(car.length, car.width)
        sampled = overlapping = eligible = False
        physical_obstacles = (obj for obj in msg.obstacles if obj.type in physical_types)
        for obj, tracked in zip(physical_obstacles, traffic, strict=True):
            if math.hypot(obj.pos_x - st.x, obj.pos_y - st.y) > 25.0:
                continue
            eligible = True
            if (not all(math.isfinite(v) for v in (obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width))
                    or min(obj.length, obj.width) <= 0.0):
                self.missing_geometry += 1
                continue
            yaw = -math.radians(obj.ori_z)
            obstacle = VehicleFootprint(obj.length, obj.width)
            corners = obstacle.corners(obj.pos_x, obj.pos_y, yaw)
            clearance = ego.aabb_overlap(to_local(pose, corners))
            sampled = True
            overlap = clearance < -1e-6
            overlapping |= overlap
            if (self.nearest is None or clearance < self.nearest["signed_clearance_m"]
                    or (overlap and self.first_overlap is None)):
                sample = {
                    "t_s": st.sim_t, "ego_pose_xy_yaw_rad": list(pose),
                    "ego_length_width_m": [car.length, car.width],
                    "obstacle_track": tracked.track, "sdk_obstacle_id": obj.id,
                    "obstacle_type": obj.type.name, "obstacle_pose_xy_yaw_rad": [obj.pos_x, obj.pos_y, yaw],
                    "obstacle_length_width_m": [obj.length, obj.width],
                    "signed_clearance_m": clearance,
                }
                if self.nearest is None or clearance < self.nearest["signed_clearance_m"]:
                    self.nearest = sample
                if overlap and self.first_overlap is None:
                    self.first_overlap = sample
        self.eligible_frames += eligible
        self.sampled_frames += sampled
        self.overlap_frames += overlapping
        if left_conflicts and self.first_left_conflict is None:
            self.first_left_conflict = {"t_s": st.sim_t, "tracks": left_conflicts, "ego_speed_mps": st.v}
        if return_conflicts and self.first_return_conflict is None:
            self.first_return_conflict = {"t_s": st.sim_t, "tracks": return_conflicts, "ego_speed_mps": st.v}
        return overlapping

    def evidence(self) -> dict:
        return {
            "source": "sampled_SDK_pose_and_footprint_dimensions_XY_both_participants",
            "radius_m": 25.0,
            "frames_with_nearby_published_objects": self.eligible_frames,
            "frames_with_measurable_footprints": self.sampled_frames,
            "objects_missing_geometry": self.missing_geometry,
            "sampled_footprint_overlap_frames": self.overlap_frames,
            "minimum_signed_clearance_sample": self.nearest,
            "first_sampled_footprint_overlap": self.first_overlap,
            "first_projected_left_conflict": self.first_left_conflict,
            "first_projected_return_conflict": self.first_return_conflict,
        }
