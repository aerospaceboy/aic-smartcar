"""Offline geometry checks for the archived 23 terminal and L2 staging observation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.acceptance import _segment_hits_box
from aic.parking_plan import VehicleFootprint, _seg_seg_dist, to_local


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def terminal_witness(folder):
    summary, geometry = folder / "summary.json", folder / "parking_geometry.json"
    raw = json.loads(summary.read_bytes())["acceptance"]["last_planning_geometry"]
    corners = raw["slot_corners"]
    center = [sum(p[i] for p in corners) / 4 for i in range(2)]
    yaw = math.atan2(corners[1][1] - corners[2][1], corners[1][0] - corners[2][0])
    length, width = math.dist(corners[1], corners[2]), math.dist(corners[0], corners[1])
    # Single static counterexample to a physical non-fit, 195 mm inward from the
    # west edge direction of this archived site. Never sent to the simulator.
    pose = (center[0] + 0.195, center[1], yaw)
    body = VehicleFootprint(raw["body_length_m"], raw["body_width_m"])
    footprint = body.corners(*pose)
    local = to_local((*center, yaw), footprint)
    slot_margin = min(min(length / 2 - abs(x), width / 2 - abs(y)) for x, y in local)
    nearest = {}
    for road in json.loads(geometry.read_bytes())["roads"]:
        for lane in road["lanes"]:
            for border in lane["borders"]:
                kind = border["kind"]
                if kind not in {"SIDE_LINE", "SOLID_LINE", "MIDDLE_LINE"}:
                    continue
                points = to_local(pose, border["xy"])
                for a, b in zip(points, points[1:]):
                    if math.dist(a, b) < 1e-8:
                        continue
                    if _segment_hits_box((*a, *b), body.length / 2, body.width / 2):
                        distance = 0.0
                    else:
                        box = body.corners(0, 0, 0)
                        distance = min(_seg_seg_dist(a, b, u, v) for u, v in zip(box, box[1:] + box[:1]))
                    nearest[kind] = min(nearest.get(kind, math.inf), distance)
    neighbor = min(body.aabb_overlap(to_local(pose, polygon)) for polygon in raw["obstacle_corners"])
    return {"run": folder.name, "input_sha256": {p.name: digest(p) for p in (geometry, summary)},
            "hypothetical_static_pose_xy_yaw": pose, "local_center_error_m": math.dist(center, pose[:2]),
            "local_heading_error_deg": 0, "body_m": [body.length, body.width], "slot_margin_m": slot_margin,
            "actual_body_to_published_line_m": nearest, "actual_body_to_observed_neighbor_m": neighbor,
            "scope": "Proves only static non-contact with published zero-width polylines at this pose. "
                     "Physical paint widths and observation errors are unspecified. Existing planning reserves, "
                     "arrival path, hold and training score have not been satisfied by this witness."}


def staging(folder):
    path = folder / "summary.json"
    items = json.loads(path.read_bytes())["acceptance"]["parking_elements"]
    record, = [p["stationary_search"] for p in items.values() if "stationary_search" in p]
    samples = record["parked_obstacle_samples"]
    initial = sorted(samples[0]["nearest_local_obstacles"], key=lambda o: o["xy_m"])
    jitter = 0.0
    for sample in samples:
        observations = sorted(sample["nearest_local_obstacles"], key=lambda o: o["xy_m"])
        if len(observations) != len(initial):
            raise ValueError("Observation set changed; cannot compare stationary neighbors by spatial order")
        for prior, current in zip(initial, observations):
            jitter = max(jitter, *(math.dist(a, b) for a, b in zip(prior["corners"], current["corners"], strict=True)))
    return {"run": folder.name, "summary_sha256": digest(path), "samples": len(samples),
            "sample_span_s": samples[-1]["t_s"] - samples[0]["t_s"],
            "same_id_neighbors": len(initial) > len({x["id"] for x in initial}),
            "max_corner_change_from_first_observation_m": jitter,
            "empty_area_verified_in_all_samples": all(s["empty_area_coverage_verified"] for s in samples),
            "first_candidate_refusal": record["first_sweep_rejection"],
            "scope": "Repeatability of visible stationary polygons. No independent truth for bias, unseen "
                     "obstacles or tracking during the rejected maneuver. No runtime guard was changed."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asymmetric_parking", type=Path)
    parser.add_argument("continuous_parking", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    report = {"terminal_witness": terminal_witness(args.asymmetric_parking), "staging": staging(args.continuous_parking)}
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
