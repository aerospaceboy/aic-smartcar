"""Passive SDK observations for the scene 25 signal-line trial."""

from __future__ import annotations

import json
import math
from collections import Counter


class Signal25Diagnostics:
    def __init__(self, directory, geometry, save_image):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "geometry.json").write_text(json.dumps(geometry, ensure_ascii=False), encoding="utf-8")
        self.timeline = directory / "observations.jsonl"
        self.save_image = save_image
        self.counts = Counter()
        self.camera_counts = Counter()
        self.last_signature = None
        self.last_sample = -math.inf
        self.last_image = -math.inf
        self.samples = 0
        self.images = 0
        self.first_error = None

    def observe(self, msg, state, frames, stop_context):
        road_id, front_m = stop_context
        groups = msg.traffic_light_groups
        lights = [light for group in groups for light in group.traffic_lights]
        matching = [light for light in lights if road_id is not None and light.road_id == road_id]
        if not groups:
            status = "no_light_groups"
        elif not lights:
            status = "groups_without_lights"
        elif road_id is None:
            status = "approach_road_unassociated"
        elif not matching:
            status = "lights_on_other_roads"
        elif len(matching) != 1:
            status = "multiple_light_records_for_approach_road"
        elif front_m is None:
            status = "approach_light_outside_geometric_match"
        else:
            status = f"matched_{matching[0].straight_state.name}"

        stopped = front_m is not None and 0.0 <= front_m <= 3.0 and abs(state.v) <= 0.08
        self.counts[status] += 1
        if stopped:
            self.counts[f"stop_window_{status}"] += 1
            if not msg.sensor.ego_rgb_cams:
                self.camera_counts["no_ego_camera_metadata"] += 1
            elif not frames:
                self.camera_counts["no_ego_camera_frames"] += 1
            else:
                self.camera_counts["ego_camera_frames_received"] += 1
        signature = (status, stopped, tuple((group.id, tuple(
            (light.id, light.road_id, light.left_state.name, light.straight_state.name, light.right_state.name)
            for light in group.traffic_lights)) for group in groups))
        due_image = stopped and state.sim_t - self.last_image >= 3.0 and self.images < 80
        if signature == self.last_signature and state.sim_t - self.last_sample < 2.0 and not due_image:
            return

        sensors = {cam.id: cam for cam in msg.sensor.ego_rgb_cams}
        images = []
        if due_image:
            self.last_image = state.sim_t
            for index, camera_frame in enumerate(frames):
                image = camera_frame.frame
                if (camera_frame.id not in sensors or image is None or image.ndim < 2
                        or min(image.shape[:2]) < 64 or self.images >= 80):
                    continue
                name = f"stop_{self.samples:04d}_{index}.jpg"
                target = self.directory / name
                self.save_image(target, image)
                if target.is_file():
                    self.images += 1
                    images.append({"camera_id": camera_frame.id, "file": name, "shape": list(image.shape)})

        record = {
            "sim_t": state.sim_t, "ego_xy": [state.x, state.y], "ego_yaw_rad": state.yaw,
            "ego_speed_mps": state.v, "route_s_m": state.s, "front_to_stop_line_m": front_m,
            "approach_road_id": road_id, "stationary_in_stop_window": stopped, "light_match_status": status,
            "traffic_light_groups": [group.model_dump(mode="json") for group in groups],
            "obstacles_within_55m": [dict(obj.model_dump(mode="json"), type_name=obj.type.name) for obj in msg.obstacles
                                     if math.hypot(obj.pos_x - state.x, obj.pos_y - state.y) <= 55.0],
            "ego_cameras": [cam.model_dump(mode="json") for cam in sensors.values()],
            "received_camera_ids": [frame.id for frame in frames], "images": images,
        }
        with self.timeline.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
        self.last_signature = signature
        self.last_sample = state.sim_t
        self.samples += 1

    @property
    def evidence(self):
        return {"phase_publication_frames": dict(self.counts), "samples": self.samples,
                "stationary_camera_frames": dict(self.camera_counts),
                "stationary_ego_images": self.images, "first_error": self.first_error}
