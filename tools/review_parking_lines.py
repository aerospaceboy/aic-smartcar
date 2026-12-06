"""Read-only full-map check of recorded vehicle rectangles against SDK lines."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.parking_plan import PathSegment, VehicleFootprint, to_local


def review(folder):
    load = lambda name: json.loads((folder / name).read_text(encoding="utf8"))
    geometry = load("parking_geometry.json")
    s = load("summary.json")
    body = s["acceptance"]["last_planning_geometry"]
    length, width = body["body_length_m"] / 2, body["body_width_m"] / 2
    with (folder / "frames.csv").open(encoding="utf-8-sig") as f:
        poses = np.array([[float(r[k]) for k in ("x", "y", "yaw_deg", "sim_t")] for r in csv.DictReader(f)])
    assert len(poses) == s["frames"] and np.isfinite(poses).all()
    return line_clearances(geometry, poses, length, width, folder.name)


def line_clearances(geometry, poses, length, width, label):
    """Evaluate centre poses with SDK yaw and body half-extents in metres."""
    xy, yaw = poses[:, :2], np.unwrap(-np.deg2rad(poses[:, 2]))
    forward = np.column_stack([np.cos(yaw), np.sin(yaw)])
    side = np.column_stack([-np.sin(yaw), np.cos(yaw)])
    # Bound corner displacement to the closer endpoint for linear pose interpolation.
    displacement = (np.linalg.norm(np.diff(xy, axis=0), axis=1)
                    + np.hypot(length, width)*np.abs(np.diff(yaw))) / 2
    result = dict(run=label, frames=len(xy), body_m=[length*2, width*2], lines={},
                  method="SAT lower bounds against all SDK segments, using recorded GNSS body centers. "
                         "Between-sample bound assumes linear position and unwrapped yaw, plus 0.01 m "
                         "rounding reserve. Marking widths and true inter-frame poses are unknown.")
    for kind in ("MIDDLE_LINE", "SIDE_LINE", "SOLID_LINE"):
        gap = np.full(len(xy), np.inf)
        count = 0
        for road in geometry["roads"]:
            for lane in road["lanes"]:
                for border in lane["borders"]:
                    if border["kind"] != kind:
                        continue
                    pts = np.asarray(border["xy"], dtype=float)
                    for a, b in zip(pts, pts[1:]):
                        half = (b-a)/2
                        size = np.linalg.norm(half)
                        if size < 1e-8:
                            continue
                        normal = np.array([-half[1], half[0]]) / size
                        delta = (a+b)/2 - xy
                        along = np.abs((delta*forward).sum(1)) - np.abs(forward @ half) - length
                        across = np.abs((delta*side).sum(1)) - np.abs(side @ half) - width
                        perp = np.abs(delta @ normal) - length*np.abs(forward @ normal) - width*np.abs(side @ normal)
                        gap = np.minimum(gap, np.maximum(np.maximum(along, across), perp))
                        count += 1
        if count:
            bound = np.minimum(gap[:-1], gap[1:]) - displacement - .01
            hits = np.flatnonzero(gap <= 0)
            result["lines"][kind] = dict(segments=count, overlap_frames=int((gap<=0).sum()),
                first_overlap_sample=int(hits[0]) if len(hits) else None,
                sampled_min_lower_bound_m=float(gap.min()), nearest_sim_t=float(poses[gap.argmin(),3]),
                interpolated_min_lower_bound_m=float(bound.min()))
    return result


def review_arcs(folder, candidate=None):
    """Check existing or participant-supplied rear-axle arcs without running a planner."""
    raw = {name: (folder / name).read_bytes() for name in ("summary.json", "parking_geometry.json")}
    summary = json.loads(raw["summary.json"])["acceptance"]
    geometry = json.loads(raw["parking_geometry.json"])
    dims = summary["last_planning_geometry"]
    body = VehicleFootprint(dims["body_length_m"], dims["body_width_m"])
    axle_offset = summary["tracking_axle_offset_m"]
    rows = summary["segments"] if candidate is None else candidate
    if not rows:
        raise ValueError("A candidate must include at least one arc")
    results, previous = [], None
    for index, row in enumerate(rows, 1):
        if row["gear"] not in {"D", "R"} or row["length_m"] <= 0 or not all(map(math.isfinite, (
                row["length_m"], row["curvature_per_m"], *row["start_pose"], *row["end_pose"]))):
            raise ValueError(f"Invalid data in arc {index}")
        arc = PathSegment(row["gear"], row["radius_m"] or math.inf, row["length_m"],
                          row["start_pose"], row["end_pose"], row["curvature_per_m"])
        end = arc.pose_at(arc.arc_len)
        pairs = [(end, arc.end_pose)] if previous is None else [(end, arc.end_pose), (previous, arc.start_pose)]
        if any(math.dist(a[:2], b[:2]) > .002 or abs(math.remainder(a[2] - b[2], 2 * math.pi)) > .002 for a, b in pairs):
            raise ValueError(f"Discontinuous or inaccurate endpoint in arc {index}")
        previous = end
        distances = np.linspace(0, arc.arc_len, 1 + math.ceil(arc.arc_len / .025))
        centers = []
        for station in distances:
            x, y, yaw = arc.pose_at(station)
            centers.append((x + axle_offset * math.cos(yaw), y + axle_offset * math.sin(yaw), yaw))
        poses = np.array([(x, y, -math.degrees(yaw), s) for (x, y, yaw), s in zip(centers, distances, strict=True)])
        lines = line_clearances(geometry, poses, body.length / 2, body.width / 2, folder.name)["lines"]
        # Bound motion of every body point from its nearest sampled rear-axle station.
        axle_radius = math.hypot(body.length / 2 + abs(axle_offset), body.width / 2)
        arc_reserve = (distances[1] - distances[0]) / 2 * (1 + abs(arc.curvature) * axle_radius)
        for line in lines.values():
            first = line["first_overlap_sample"]
            line["first_overlap_station_m"] = float(distances[first]) if first is not None else None
            line["first_overlap_center_xy_m"] = centers[first][:2] if first is not None else None
            line["nearest_sample_station_m"] = line.pop("nearest_sim_t")
            line.pop("interpolated_min_lower_bound_m")
            line["swept_min_lower_bound_m"] = line["sampled_min_lower_bound_m"] - arc_reserve
        static_gap = min((body.aabb_overlap(to_local(pose, obstacle))
                          for pose in centers for obstacle in dims["obstacle_corners"]), default=None)
        results.append({"arc": index, "gear": arc.gear, "length_m": arc.arc_len, "lines": lines,
                        "sampled_min_visible_obstacle_gap_m": static_gap,
                        "swept_visible_obstacle_gap_lower_bound_m": static_gap - arc_reserve
                        if static_gap is not None else None})
    return {"run": folder.name, "archive_sha256": {name: hashlib.sha256(data).hexdigest() for name, data in raw.items()},
            "arc_input_sha256": hashlib.sha256(json.dumps(rows, sort_keys=True, separators=(",", ":")).encode()).hexdigest(),
            "rear_axle_to_body_center_m": axle_offset, "arcs": results,
            "scope": "The sweep bounds apply to the supplied constant-curvature arcs and archived static shapes. "
                     "Marking widths, tracking and perception errors, surface contact and unobserved objects remain unverified."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--planned-arcs", action="store_true", help="Check the archived rear-axle arcs")
    source.add_argument("--candidate-arcs", type=Path, help="JSON list using the archived segments schema")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    path = args.run_directory
    candidate = json.loads(args.candidate_arcs.read_bytes()) if args.candidate_arcs else None
    arcs = args.planned_arcs or args.candidate_arcs is not None
    data = review_arcs(path, candidate) if arcs else review(path)
    output = args.output or path / ("arc_sweep_review.json" if arcs else "line_review.json")
    output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(output if arcs else data["lines"])
