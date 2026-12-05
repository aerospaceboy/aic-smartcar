"""Optional full-frame phase-transition capture through the public SDK callback."""

from __future__ import annotations

import json
from collections import deque

import cv2
import numpy as np

from .signal_diagnostics_25 import sdk_camera, sdk_light_groups, sdk_obstacle


PRE_TRANSITION_FRAMES = 3
POST_TRANSITION_FRAMES = 4
CAPTURE_COOLDOWN_S = 0.5
CAPTURE_SPAN_S = 1.5


class Signal25PhaseCapture:
    def __init__(self, directory, *, approach_views=False):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.timeline = directory / "frames.jsonl"
        self.index = directory / "images.jsonl"
        self.events = directory / "transitions.jsonl"
        self.frames = self.images = self.transitions = self.bursts = 0
        self._phase = None
        self._post_left = 0
        self._post_expires = float("-inf")
        self._last_burst_t = float("-inf")
        self._before = deque(maxlen=PRE_TRANSITION_FRAMES)
        self._saved_frames = set()
        # The stop-line observer exposes front distance only inside its 10 m window.
        self._approach_bands = [(8.0, 10.0), (5.0, 7.0), (2.2, 3.0)] if approach_views else []
        self._approach_samples = []

    @staticmethod
    def _append(path, row):
        with path.open("a", encoding="utf-8") as output:
            output.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")

    def _save(self, frame_id, sim_t, cameras):
        if frame_id in self._saved_frames:
            return
        for number, (camera_id, image) in enumerate(cameras):
            if image.dtype not in (np.uint8, np.uint16) or (image.ndim == 3 and image.shape[2] not in (3, 4)):
                raise ValueError("SDK pixel layout cannot be archived as PNG without conversion")
            ok, encoded = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if not ok:
                raise ValueError("SDK decoded camera frame could not be archived as PNG")
            name = f"frame_{frame_id:06d}_{number}.png"
            (self.directory / name).write_bytes(encoded.tobytes())
            self._append(self.index, {"frame_id": frame_id, "sim_t": sim_t, "camera_id": camera_id,
                                      "file": name, "shape": list(image.shape), "dtype": str(image.dtype)})
            self.images += 1
        self._saved_frames.add(frame_id)

    def observe(self, msg, state, frames, road_id, front_m, stopped, phase):
        frame_id = self.frames
        self.frames += 1
        sensors = {camera.id: camera for camera in msg.sensor.ego_rgb_cams}
        band = next((bounds for bounds in self._approach_bands
                     if front_m is not None and bounds[0] <= front_m <= bounds[1]), None)
        # Use SDK-paired arrays directly. CameraFrame has no encoded payload field.
        camera_arrays, received_shapes = [], []
        for frame in frames:
            image, camera = frame.frame, sensors.get(frame.id)
            shape = list(image.shape) if image is not None else None
            full_size = bool(camera is not None and shape and shape[:2] == [camera.image_height, camera.image_width])
            received_shapes.append({"camera_id": frame.id, "shape": shape, "matches_published_resolution": full_size})
            if (stopped or band is not None) and full_size and image.ndim in (2, 3):
                camera_arrays.append((frame.id, image.copy()))
        pose, body = msg.pose_gnss, msg.main_vehicle
        self._append(self.timeline, {
            "frame_id": frame_id, "sim_t": state.sim_t, "route_s_m": state.s, "ego_speed_mps": state.v,
            "ego_xy": [state.x, state.y], "ego_yaw_rad": state.yaw,
            "pose_gnss": {"pos_x": pose.pos_x, "pos_y": pose.pos_y, "pos_z": pose.pos_z,
                          "vel_x": pose.vel_x, "vel_y": pose.vel_y, "vel_z": pose.vel_z,
                          "ori_x": pose.ori_x, "ori_y": pose.ori_y, "ori_z": pose.ori_z},
            "main_vehicle": {"length": body.length, "width": body.width, "height": body.height,
                             "speed": body.speed, "gear": body.gear.name},
            "approach_road_id": road_id, "front_to_line_m": front_m, "stationary_in_stop_window": stopped,
            "traffic_light_groups": sdk_light_groups(msg.traffic_light_groups),
            "obstacles": [sdk_obstacle(obj) for obj in msg.obstacles],
            "camera_metadata": [sdk_camera(camera) for camera in sensors.values()],
            "received_camera_ids": [frame.id for frame in frames],
            "received_camera_shapes": received_shapes,
        })
        capture = (frame_id, state.sim_t, camera_arrays)
        if band is not None and camera_arrays:
            self._save(*capture)
            self._approach_bands.remove(band)
            sample = {"frame_id": frame_id, "sim_t": state.sim_t, "front_to_line_m": front_m,
                      "band_m": band, "camera_ids": [camera_id for camera_id, _ in camera_arrays]}
            self._approach_samples.append(sample)
            self._append(self.directory / "approach_views.jsonl", sample)
        changed = self._phase is not None and phase != self._phase
        if changed:
            self.transitions += 1
            burst = stopped and state.sim_t - self._last_burst_t >= CAPTURE_COOLDOWN_S
            self._append(self.events, {"frame_id": frame_id, "sim_t": state.sim_t, "stationary": stopped,
                                       "previous": self._phase, "current": phase, "image_burst_requested": burst})
            if burst:
                self.bursts += 1
                for previous in self._before:
                    if state.sim_t - previous[1] <= CAPTURE_SPAN_S:
                        self._save(*previous)
                self._post_left = POST_TRANSITION_FRAMES + bool(camera_arrays)
                self._post_expires = state.sim_t + CAPTURE_SPAN_S
                self._last_burst_t = state.sim_t
        if stopped:
            if self._post_left and state.sim_t <= self._post_expires and camera_arrays:
                self._save(*capture)
                self._post_left -= 1
            if camera_arrays:
                self._before.append(capture)
        else:
            self._before.clear()
            self._post_left = 0
        self._phase = phase

    @property
    def evidence(self):
        return {"directory": self.directory.name, "sdk_frames": self.frames, "phase_transitions": self.transitions,
                "stationary_image_bursts": self.bursts, "images": self.images,
                "approach_views": self._approach_samples,
                "image_encoding": "PNG preserving decoded public SDK pixels",
                "original_encoded_bytes_available": False, "authorizes_release": False}
