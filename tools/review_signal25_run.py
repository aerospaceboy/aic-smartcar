"""Reconstruct a scene 25 run from the public SDK stream and its local evidence archive."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.geometry import RoutePath
from aic.parking_plan import VehicleFootprint, to_local


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def signed_progress(route, corner):
    """Continue the route tangent beyond the last waypoint for the vehicle corners."""
    progress, _, heading = route.project(*corner)
    x, y = route.point_at(progress)
    return progress + (corner[0] - x) * math.cos(heading) + (corner[1] - y) * math.sin(heading)


def obstacle_clearance(obstacle, lights, body, pose):
    kind = obstacle["type_name"]
    length, width = obstacle["length"], obstacle["width"]
    if min(length, width) <= 0:
        raise ValueError(f"Missing dimensions for public obstacle {kind}")
    x, y = obstacle["pos_x"], obstacle["pos_y"]
    if kind == "STATIC" and obstacle["height"] > 3.5 and min(length, width) < 1:
        # The public object covers an overhead arm and a ground post. Compare the
        # car with the post at the lamp base including its 0.15 m radial allowance.
        if any(math.hypot(light["position"]["x"] - x, light["position"]["y"] - y) < 0.1 for light in lights):
            kind = "signal_support"
            length = width = min(length, width) + 0.3
    corners = VehicleFootprint(length, width).corners(x, y, -math.radians(obstacle["ori_z"]))
    return kind, body.aabb_overlap(to_local(pose, corners))


def review_camera(index, expected):
    if not index.is_file():
        return None, None  # Earlier candidates only archived selected camera views.
    with index.open(encoding="utf-8") as stream:
        captures = [json.loads(line) for line in stream]
    manifest = hashlib.sha256()
    for capture, (frame, camera, size) in zip(captures, expected, strict=True):
        if (capture["frame"], capture["camera"]) != (frame, camera):
            raise ValueError("Camera archive differs from the SDK frame sequence")
        filename = capture["file"]
        photo = index.parent / filename
        with Image.open(photo) as image:
            if image.format != "PNG" or image.size != size:
                raise ValueError(f"Wrong format or dimensions for camera frame {filename}")
        manifest.update(f"{filename} {digest(photo)}\n".encode())
    return len(captures), manifest.hexdigest()


def review(run):
    run = Path(run).resolve(strict=True)
    geometry_file = run / "signal25_diagnostics/geometry.json"
    raw_file = run / "signal25_diagnostics/phase_capture/frames.jsonl"
    decision_dir = run / "signal25_release"
    decision_file = decision_dir / "decisions.jsonl"
    summary = json.loads((run / "summary.json").read_bytes())
    geometry = json.loads(geometry_file.read_bytes())
    audit = summary["acceptance"]["signal25_release"]
    route = RoutePath(geometry["route_xy"])
    road_id, lane_id = audit["lane"]
    road, = (road for road in geometry["roads"] if road["id"] == road_id)
    lane, = (lane for lane in road["lanes"] if lane["id"] == lane_id)
    mouth_progress = route.project(*lane["center"][0])[0]
    stop_progress = audit["approach"][0]

    nearest = {}
    expected_images = []
    first_red_stop = crossing = cleared_time = exit_phase = None
    previous = None
    over_limit = touching_frames = stationary_inside = stop_frames = frames = 0
    max_accel, min_accel, max_dt = -math.inf, math.inf, 0.0
    entry_evidence = False
    with raw_file.open(encoding="utf-8") as sdk, decision_file.open(encoding="utf-8") as controls:
        for sample, control in zip(sdk, controls, strict=True):
            row, cmd = json.loads(sample), json.loads(control)
            time, speed = row["sim_t"], row["ego_speed_mps"]
            if abs(time - cmd["t"]) > 0.0006:
                raise ValueError("SDK and control records have different timestamps")
            for camera in row["received_camera_shapes"]:
                if camera["matches_published_resolution"]:
                    height, width = camera["shape"][:2]
                    expected_images.append((row["frame_id"], camera["camera_id"], (width, height)))

            pose = (*row["ego_xy"], row["ego_yaw_rad"])
            body = VehicleFootprint(row["main_vehicle"]["length"], row["main_vehicle"]["width"])
            corners = [signed_progress(route, corner) for corner in body.corners(*pose)]
            rear, front = min(corners), max(corners)
            lights = [light for group in row["traffic_light_groups"] for light in group["traffic_lights"]]
            light = next((item for item in lights if item["road_id"] == road_id and item["id"] == cmd["light_id"]), None)
            phase = light["straight_state"] if light else None

            if previous is not None:
                prior_speed, prior_time, prior_front, prior_phase, prior_cmd = previous
                dt = time - prior_time
                if dt <= 0:
                    raise ValueError("Non-increasing public SDK timestamps")
                accel = (speed - prior_speed) / dt
                max_accel = max(max_accel, accel)
                min_accel = min(min_accel, accel)
                max_dt = max(max_dt, dt)
                over_limit += abs(accel) > 5
                if crossing is None and prior_front <= stop_progress < front:
                    crossing = {
                        "t": round(time, 3),
                        "phase_before": prior_phase,
                        "phase_after": phase,
                        "remaining_green_s": light["straight_remaining_time"] if phase == 2 else None,
                        "exit": cmd["status"],
                        "stop_room_m": cmd["storage"],
                        "observed_to_m": cmd["observed_beyond"],
                    }
                    observed = prior_cmd["observed_beyond"]
                    entry_evidence = bool(
                        prior_phase == 2 and prior_cmd["verified"] and prior_cmd["status"] == "clear"
                        and observed and min(observed) >= prior_cmd["storage"]
                        and not prior_cmd["blockers"] and not prior_cmd["occluders"] and not prior_cmd["uncertain"]
                    )

            if phase == 1 and 0 <= stop_progress - front <= 3 and abs(speed) <= 0.025:
                stop_frames += 1
                if first_red_stop is None:
                    first_red_stop = [round(time, 3), round(stop_progress - front, 3)]
            if cleared_time is None and rear >= mouth_progress:
                cleared_time = round(time, 3)
                exit_phase = phase
            if front > stop_progress and rear < mouth_progress and abs(speed) <= 0.025:
                stationary_inside += 1
            touching = False
            for obstacle in row["obstacles"]:
                if obstacle["type_name"] in {"PARKING_SLOT", "ROAD_MARK"}:
                    continue
                kind, gap = obstacle_clearance(obstacle, lights, body, pose)
                nearest[kind] = min(nearest.get(kind, math.inf), gap)
                touching |= gap <= 0
            touching_frames += touching
            previous = speed, time, front, phase, cmd
            frames += 1
    if frames < 2:
        raise ValueError("At least two SDK frames are required for an acceleration audit")

    files = [run / "summary.json", run / "frames.csv", geometry_file, raw_file, decision_file,
             *sorted(run.glob("original-window-*.png"))]
    hud = decision_dir / "hud-index.json"
    if hud.exists():
        files.extend([hud, *sorted(decision_dir.glob("hud-*.png"))])
    camera_index = decision_dir / "camera/images.jsonl"
    image_count, image_digest = review_camera(camera_index, expected_images)
    if camera_index.is_file():
        files.append(camera_index)
    return {
        "run": run.name, "revision": summary["code_revision"],
        "sdk_event": summary["settlement"]["sdk_event"], "local_break": summary["settlement"]["local_break"],
        "time": round(time, 3), "frames": frames,
        "raw_a_min": round(min_accel, 3), "raw_a_max": round(max_accel, 3),
        "raw_over_5": over_limit, "max_dt": round(max_dt, 4),
        "initial_queue": audit["queue"], "green_queue_hold": audit["green_queue_hold"],
        "red_stop_frames": stop_frames, "first_red_stop": first_red_stop, "restart": audit["release"],
        "front_crossing": crossing, "whole_body_out_s": cleared_time, "phase_at_whole_body_exit": exit_phase,
        "stationary_inside_frames": stationary_inside, "nearest_body_m": {k: round(v, 3) for k, v in nearest.items()},
        "footprint_contact_frames": touching_frames,
        "prohibited_line_frames": summary["acceptance"]["full_footprint_line_overlap_frames"],
        "remaining_to_subscene_point_m": summary["min_dist_to_goal_m"], "goal_front": front >= route.length,
        "crossing_authorized_at_previous_command": bool(audit["crossing"] and audit["crossing"]["certified_prior_command"]),
        "previous_frame_green_clear_visible": entry_evidence,
        "full_size_camera_frames": image_count, "camera_manifest_sha256": image_digest,
        "config_sha256": digest(run.parents[1] / "config.json"),
        "artifacts": [{"path": path.relative_to(run).as_posix(), "sha256": digest(path)} for path in files],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(review(args.run), ensure_ascii=False, indent=2))
