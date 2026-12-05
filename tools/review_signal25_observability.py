"""Reconstruct the signal, receiving lane and crossing evidence from an SDK archive."""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic import params
from aic.geometry import RoutePath
from aic.parking_maneuver import VehicleFootprint
from aic.parking_plan import to_local
from aic.signal25_phase_capture import CAPTURE_SPAN_S
from aic.signal_wait_25 import APPROACH_SPEED_CAP_MPS, FRONT_STOP_BUFFER_M


PARTICIPANTS = {"CAR", "TRUCK", "BUS", "SPECIAL_VEHICLE", "MOTORCYCLE", "BICYCLE", "RIDER", "PEDESTRIAN", "DYNAMIC"}


def _circle_distance(a, b):
    return math.hypot(a["x"] - b["pos_x"], a["y"] - b["pos_y"])


def _zone(a, b, width):
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    return (x, y, yaw), VehicleFootprint(math.dist(a, b), width)


def _gap(zone, corners):
    return zone[1].aabb_overlap(to_local(zone[0], corners))


def _observed_shape(obj):
    length, width = obj["length"], obj["width"]
    if length <= 0 or width <= 0 or not all(math.isfinite(obj[k]) for k in ("pos_x", "pos_y", "ori_z", "length", "width")):
        return None
    return VehicleFootprint(length, width).corners(obj["pos_x"], obj["pos_y"], -math.radians(obj["ori_z"]))


def _records(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()] if path.exists() else []


def _image_pairs(capture):
    frames = {}
    for image in _records(capture / "images.jsonl"):
        if (capture / image["file"]).is_file():
            frames.setdefault(image["camera_id"], {})[image["frame_id"]] = image
    pairs = []
    for event in _records(capture / "transitions.jsonl"):
        if not event["image_burst_requested"]:
            continue
        frame_id = event["frame_id"]
        cameras = {}
        for camera_id, images in frames.items():
            nearby = [index for index, image in images.items() if min(image["shape"][:2]) >= 64
                      and abs(image["sim_t"] - event["sim_t"]) <= CAPTURE_SPAN_S]
            before = [index for index in nearby if index < frame_id]
            after = [index for index in nearby if index > frame_id]
            if before or after or frame_id in images:
                cameras[camera_id] = {"before": before, "at_transition": frame_id in nearby, "after": after,
                                      "shape_at_transition": images[frame_id]["shape"] if frame_id in images else None}
        pairs.append({"sim_t": event["sim_t"], "frame_id": frame_id, "cameras": cameras})
    return pairs


def review(run):
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))["acceptance"]
    status = summary["signal_wait_25"]
    directory = run / "signal25_diagnostics"
    geometry = json.loads((directory / "geometry.json").read_text(encoding="utf-8"))
    capture = directory / "phase_capture"
    dense_rows = _records(capture / "frames.jsonl")
    sparse_rows = _records(directory / "observations.jsonl")
    rows = dense_rows or sparse_rows
    if not rows or not status["receiving_lane"]:
        raise ValueError("Archive lacks a uniquely associated receiving lane or SDK timeline")
    roads = {road["id"]: road for road in geometry["roads"]}
    approach = roads[status["approach_road_id"]]
    receiving = roads[status["receiving_lane"]["road_id"]]
    if receiving["id"] not in approach["successor_ids"] and approach["id"] not in receiving["predecessor_ids"]:
        raise ValueError("Recorded association is missing explicit SDK connectivity")
    lane, = [lane for lane in receiving["lanes"] if lane["id"] == status["receiving_lane"]["lane_id"]]
    route = RoutePath(geometry["route_xy"])
    receive_path = RoutePath(lane["center"])
    entry = route.point_at(status["target_stop_line_s_m"])
    exit = receive_path.pts[0]
    receiving_zone = _zone(exit, receive_path.point_at(params.VEH_LEN + FRONT_STOP_BUFFER_M), lane["width"])
    crossing_zone = _zone(entry, exit, lane["width"])
    # The connected approaches and exits publish a rectangular outer extent here.
    junction_corners = [point for road_id in [approach["id"], *approach["successor_ids"]]
                        for point in roads[road_id]["stop_line"]]
    (west, east), (south, north) = [(min(p[i] for p in junction_corners), max(p[i] for p in junction_corners)) for i in (0, 1)]
    junction = ((west + east) / 2, (south + north) / 2, 0.0), VehicleFootprint(east - west, north - south)

    inbound_signal = candidate_signal = 0
    candidate_phases = Counter()
    candidate_transitions = []
    receipt_occupancy = Counter()
    exit_sample_times = defaultdict(list)
    occupancy_objects = {}
    crossing_hits = junction_presence = 0
    nearest_crossing = closest_junction_actor = None
    moving_actor_observations = 0
    for row in rows:
        t = row["sim_t"]
        lights = [light for group in row["traffic_light_groups"] for light in group["traffic_lights"]]
        inbound_signal += sum(light["road_id"] == approach["id"] for light in lights) == 1
        candidates = [light for light in lights if light["road_id"] == receiving["id"]]
        if len(candidates) == 1:
            candidate_signal += 1
            light = candidates[0]
            phase = light["straight_state"]
            candidate_phases[phase] += 1
            if not candidate_transitions or phase != candidate_transitions[-1]["state"]:
                candidate_transitions.append({"t_s": t, "state": phase, "remaining_s": light["straight_remaining_time"],
                                              "position": light["position"], "light_id": light["id"]})

        for obstacle in row.get("obstacles", row.get("obstacles_within_55m", [])):
            corners = _observed_shape(obstacle)
            if corners is None:
                continue
            kind = obstacle["type_name"]
            same_pole = kind == "STATIC" and any(_circle_distance(light["position"], obstacle) <= 0.05 for light in lights)
            sample = {"t_s": t, "id": obstacle["id"], "type": kind, "position_xy": [obstacle["pos_x"], obstacle["pos_y"]],
                      "velocity_xy": [obstacle["vel_x"], obstacle["vel_y"]]}
            exit_gap = _gap(receiving_zone, corners)
            if exit_gap <= 0.0:
                group = "collocated_with_light" if same_pole else kind
                receipt_occupancy[group] += 1
                if not exit_sample_times[group] or exit_sample_times[group][-1] != t:
                    exit_sample_times[group].append(t)
                occupancy_objects.setdefault((group, obstacle["id"]), dict(sample, footprint_clearance_m=exit_gap))
            if kind not in PARTICIPANTS:
                continue
            moving_actor_observations += math.hypot(*sample["velocity_xy"]) > 0.10
            cross_gap = _gap(crossing_zone, corners)
            crossing_hits += cross_gap <= 0.0
            inside = _gap(junction, corners) <= 0.0
            junction_presence += inside
            if nearest_crossing is None or cross_gap < nearest_crossing["footprint_clearance_m"]:
                nearest_crossing = dict(sample, footprint_clearance_m=cross_gap, in_junction=inside)
            if inside and (closest_junction_actor is None or cross_gap < closest_junction_actor["footprint_clearance_m"]):
                closest_junction_actor = dict(sample, footprint_clearance_m=cross_gap)

    return {
        "run": run.name, "samples": len(rows), "sample_time_s": [rows[0]["sim_t"], rows[-1]["sim_t"]],
        "dense_public_sdk_trace": bool(dense_rows),
        "maximum_sample_interval_s": max((b["sim_t"] - a["sim_t"] for a, b in zip(rows, rows[1:])), default=None),
        "signal": {"approach_road_id": approach["id"], "samples_with_unique_approach_light": inbound_signal,
                   "receiving_road_id": receiving["id"], "samples_with_unique_receiving_light": candidate_signal,
                   "receiving_light_state_samples": candidate_phases, "receiving_light_transitions": candidate_transitions,
                   "signal_facing_published": False, "ego_phase_confirmed": False},
        "exit": {"lane_id": lane["id"], "entry_xy": exit, "receiving_length_m": params.VEH_LEN + FRONT_STOP_BUFFER_M,
                 "occupied_object_samples": receipt_occupancy, "first_by_published_object": list(occupancy_objects.values()),
                 "occupied_snapshot_span_by_class": {
                     kind: {"frames": len(times), "first_t_s": times[0], "last_t_s": times[-1]}
                     for kind, times in exit_sample_times.items()},
                 "positive_clearance_verified": False},
        "crossing": {"entry_xy": entry, "exit_xy": exit,
                     "route_strip_length_m": math.dist(entry, exit),
                     "optimistic_full_body_transit_s_at_approach_cap": (math.dist(entry, exit) + params.VEH_LEN)
                     / APPROACH_SPEED_CAP_MPS,
                     "participant_snapshots_in_junction_box": junction_presence,
                     "participant_overlap_samples_in_route_corridor": crossing_hits,
                     "participant_motion_samples": moving_actor_observations,
                     "nearest_seen": nearest_crossing, "nearest_seen_while_in_junction_box": closest_junction_actor,
                     "future_clearance_verified": False},
        "sparse_stationary_camera_images": sum(len(row["images"]) for row in sparse_rows),
        "phase_transition_cameras": _image_pairs(capture),
        "scope": "Observed samples and known footprints only. No sensor coverage guarantee; no actor-gap or green-release decision.",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(review(args.run), ensure_ascii=False, indent=2))
