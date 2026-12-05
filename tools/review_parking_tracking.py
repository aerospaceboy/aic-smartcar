"""Compare archived parking poses with the active planned arc and its full vehicle footprint."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.parking_plan import PathSegment, VehicleFootprint, to_local, wrap


def review(folder):
    metadata = folder / "summary.json"
    telemetry = folder / "frames.csv"
    summary = json.loads(metadata.read_bytes())
    a = summary["acceptance"]
    g = a["last_planning_geometry"]
    body = VehicleFootprint(g["body_length_m"], g["body_width_m"])
    offset = a["tracking_axle_offset_m"]
    arcs = []
    for recorded in a["segments"]:
        segment = PathSegment(recorded["gear"], recorded["radius_m"] or math.inf, recorded["length_m"],
                              recorded["start_pose"], recorded["end_pose"], recorded["curvature_per_m"])
        samples = np.array([segment.pose_at(s) for s in np.linspace(
            0, segment.arc_len, 1 + math.ceil(segment.arc_len / 0.002))])
        arcs.append((segment.gear, samples, cKDTree(samples[:, :2])))
    corner_errors, lateral, heading, times = [], [], [], []
    worst_frame = None
    min_clearance = math.inf
    with telemetry.open(encoding="utf-8-sig", newline="") as f:
        for frame in csv.DictReader(f):
            match = re.match(r"park (\d+)/(\d+) ([DR]) segment_error=", frame["note"])
            if not match:
                continue
            gear, sampled, tree = arcs[int(match[1]) - 1]
            if int(match[2]) != len(arcs) or gear != match[3]:
                raise ValueError("Frame segment and the recorded plan disagree")
            if frame["gear_feedback"] != {"D": "DRIVE", "R": "REVERSE"}[gear]:
                continue
            x, y = float(frame["x"]), float(frame["y"])
            yaw = -math.radians(float(frame["yaw_deg"]))
            axle = x - offset * math.cos(yaw), y - offset * math.sin(yaw)
            _, index = tree.query(axle)
            ax, ay, ref_yaw = sampled[index]
            ref = ax + offset * math.cos(ref_yaw), ay + offset * math.sin(ref_yaw), ref_yaw
            actual = x, y, yaw
            corners = body.corners(*actual)
            distance = max(math.dist(u, v) for u, v in zip(corners, body.corners(*ref)))
            cross = abs((axle[0] - ax) * math.sin(ref_yaw) - (axle[1] - ay) * math.cos(ref_yaw))
            if not corner_errors or distance > max_corner:
                max_corner = distance
                worst_frame = {"sim_t": float(frame["sim_t"]), "segment": int(match[1]), "gear": gear}
            corner_errors.append(distance)
            lateral.append(cross)
            heading.append(abs(math.degrees(wrap(yaw - ref_yaw))))
            times.append(float(frame["sim_t"]))
            for obstacle in g["obstacle_corners"]:
                min_clearance = min(min_clearance, body.aabb_overlap(to_local(actual, obstacle)))
    if not corner_errors:
        raise ValueError(f"No active segment with acknowledged gear in {folder.name}")
    def distribution(values):
        return {"p50": round(float(np.median(values)), 5), "p95": round(float(np.percentile(values, 95)), 5),
                "max": round(max(values), 5)}
    return {"run": folder.name, "source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                                   for p in (metadata, telemetry)},
            "gear_matched_frames": len(times), "sim_interval_s": [min(times), max(times)], "axle_offset_m": offset,
            "body_m": [body.length, body.width], "axle_cross_track_m": distribution(lateral),
            "heading_error_deg": distribution(heading), "corresponding_corner_distance_m": distribution(corner_errors),
            "worst_corner_frame": worst_frame, "sampled_static_neighbor_clearance_m": min_clearance,
            "recorded_terminal_slot_margin_m": a["footprint_margin_m"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    report = {"scope": "Active segment + matching gear feedback only. Reference is nearest rear-axle sample on "
              "that segment (maximum sample step 2 mm). Centers and headings come from rounded frame telemetry. "
              "Corresponding corner distance includes yaw and endpoint lag. Static neighbors use the planning "
              "snapshot. These sample statistics do not bound unseen tracking or obstacle error, establish contact "
              "between frames, or certify the 23 or L2 trajectory.",
              "runs": [review(run) for run in args.runs]}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
