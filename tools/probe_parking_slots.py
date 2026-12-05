"""Collect scene 23 SDK parking spaces from the original spawn, holding P and brake."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from metacar import GearMode, ObstacleType, SceneAPI, VehicleControl

from aic.parking_plan import VehicleFootprint, _point_seg_dist, to_local
from aic.scene import ROOT, _graceful_close, _sdk_geometry, code_snapshot, launch_scene
from aic.tasks import VEHICLE_TYPES


SCENE = "yixingchedaoboche"
EXPECTED_ELEMENT = "异形车道泊车"


def obstacle_geometry(obj):
    dims = (obj.length, obj.width, obj.height)
    xy = (obj.pos_x, obj.pos_y)
    yaw = -math.radians(obj.ori_z)
    usable = min(dims[:2]) > 0 and all(math.isfinite(v) for v in (*xy, *dims[:2], yaw))
    corners = VehicleFootprint(*dims[:2]).corners(*xy, yaw) if usable else None
    return {"id": obj.id, "type": obj.type.name, "position_xyz": [*xy, obj.pos_z],
            "orientation_deg": [obj.ori_x, obj.ori_y, obj.ori_z], "velocity_xyz_mps": [obj.vel_x, obj.vel_y, obj.vel_z],
            "length_width_height_m": dims, "corners_xy": corners}


def associate(slot, checkpoint, geometry):
    xy = slot["position_xyz"][:2]
    yaw = -math.radians(slot["orientation_deg"][2])
    distance, within = None, None
    if checkpoint is not None:
        distance = math.dist(xy, checkpoint[:2])
        if slot["corners_xy"] is not None:
            x, y = to_local((*xy, yaw), [checkpoint[:2]])[0]
            length, width = slot["length_width_height_m"][:2]
            within = abs(x) <= length / 2 and abs(y) <= width / 2
    lines = []
    for road in geometry["roads"]:
        points = road["stop_line"]
        if len(points) > 1:
            gap = min(_point_seg_dist(xy, a, b) for a, b in zip(points, points[1:]))
            lines.append((gap, road["id"]))
    line = min(lines, default=None)
    return {"checkpoint_center_distance_m": distance, "published_checkpoint_inside_slot_rectangle": within,
            "geometrically_nearest_stop_line": {"road_id": line[1], "center_distance_m": line[0]} if line else None,
            "assigned_stop_line_verified": False}


def observe(scene_seconds):
    out = ROOT / "logs" / "parking_slot_probe" / f"{datetime.now():%Y%m%d_%H%M%S_%f}_{SCENE}"
    out.mkdir(parents=True)
    version = code_snapshot("tools/probe_parking_slots.py")
    result = {"scene": SCENE, "code_revision": version["revision"], "code_file_sha256": version["file_sha256"],
              "official_score": None, "scene_completion_claimed": False, "samples": 0, "park_ack_samples": 0,
              "max_abs_speed_mps": 0.0, "max_displacement_from_first_sdk_pose_m": 0.0,
              "max_slots_in_single_sdk_frame": 0, "capture_scope": "Only public observations at the stationary spawn."}
    process = api = stream = None
    geometry = None
    checkpoint = None
    first_xy = None
    slots = {}
    neighbors = {}
    try:
        subprocess.run(["taskkill", "/IM", "SmartCar.exe", "/F"], capture_output=True, check=False)
        api = SceneAPI()
        for channel in (api._model_socket, api._streaming_socket):
            channel._raw_socket._sock.settimeout(25.0)
        process = launch_scene(SCENE)
        print(f"场景23 原位驻车采集 {out}", flush=True)
        api.connect()
        for channel in (api._model_socket, api._streaming_socket):
            channel._raw_socket._conn.settimeout(10.0)
        static = api.get_scene_static_data()
        if [element.name for element in static.sub_scenes] != [EXPECTED_ELEMENT]:
            raise ValueError("SDK returned an unexpected scene element")
        geometry = _sdk_geometry(static)
        checkpoint = geometry["sub_scenes"][0]["end_xyz"]
        (out / "geometry.json").write_text(json.dumps(geometry, ensure_ascii=False), encoding="utf-8")
        stream = api.main_loop()
        wall_deadline = time.monotonic() + 20.0
        clock_start = None
        with (out / "frames.jsonl").open("w", encoding="utf-8") as log:
            for msg, _ in stream:
                car, pose, state = msg.main_vehicle, msg.pose_gnss, msg.scene_status
                sim_t = state.used_time
                speed = abs(car.speed)
                gear = GearMode.PARKING if speed <= 0.05 else car.gear
                control = VehicleControl(gear=gear, throttle=0.0, brake=1.0, steering=0.0)
                api.set_vehicle_control(control)
                frame_slots = [obstacle_geometry(obj) for obj in msg.obstacles if obj.type == ObstacleType.PARKING_SLOT]
                frame_vehicles = [obstacle_geometry(obj) for obj in msg.obstacles if obj.type in VEHICLE_TYPES]
                for slot in frame_slots:
                    key = (slot["id"], *slot["position_xyz"], *slot["orientation_deg"], *slot["length_width_height_m"])
                    slots.setdefault(key, dict(slot, first_seen_sim_s=sim_t, **associate(slot, checkpoint, geometry)))
                for vehicle in frame_vehicles:
                    key = (vehicle["id"], *vehicle["position_xyz"], *vehicle["length_width_height_m"])
                    neighbors.setdefault(key, vehicle)
                position = (pose.pos_x, pose.pos_y)
                first_xy = position if first_xy is None else first_xy
                result["samples"] += 1
                result["park_ack_samples"] += car.gear == GearMode.PARKING and speed <= 0.05
                result["max_abs_speed_mps"] = max(speed, result["max_abs_speed_mps"])
                result["max_displacement_from_first_sdk_pose_m"] = max(
                    math.dist(position, first_xy), result["max_displacement_from_first_sdk_pose_m"])
                result["max_slots_in_single_sdk_frame"] = max(len(frame_slots), result["max_slots_in_single_sdk_frame"])
                log.write(json.dumps({"sim_t": sim_t, "pose_xyz": [*position, pose.pos_z], "yaw_sdk_deg": pose.ori_z,
                                      "ego_size_m": [car.length, car.width, car.height], "speed_mps": car.speed,
                                      "gear_feedback": car.gear.name, "command": {"gear": gear.name, "throttle": 0.0,
                                                                                 "brake": 1.0, "steering": 0.0},
                                      "slots": frame_slots, "neighbor_vehicles": frame_vehicles}, ensure_ascii=False) + "\n")
                clock_start = sim_t if clock_start is None else clock_start
                if sim_t - clock_start >= scene_seconds or time.monotonic() >= wall_deadline:
                    result["stop_reason"] = "stationary_capture_window_complete"
                    break
            else:
                result["stop_reason"] = "sdk_stream_ended"
    except (OSError, ValueError, RuntimeError, AttributeError) as error:
        result["stop_reason"] = f"{type(error).__name__}: {error}"
    finally:
        if stream is not None:
            stream.close()
        if api is not None:
            api._model_socket.close()
            api._streaming_socket.close()
        result["process"] = {}
        result["scene_exited"] = _graceful_close(process, wait_natural=4.0, evidence=result["process"])
        result["published_checkpoint_xyz"] = checkpoint
        result["published_stop_line_roads"] = [road["id"] for road in geometry["roads"] if len(road["stop_line"]) > 1] if geometry else []
        result["distinct_slot_observations"] = list(slots.values())
        result["neighbor_vehicle_footprint_examples"] = list(neighbors.values())[:12]
        (out / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"场景23 采集 {result['samples']} 帧，SDK确认P挡 {result['park_ack_samples']} 帧，观察到 {len(slots)} 个不同车位矩形。")
    return int(not result["samples"] or not result["park_ack_samples"] or not result["scene_exited"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=4.0)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 12:
        parser.error("--seconds must be between 1 and 12")
    raise SystemExit(observe(args.seconds))
