"""Read-only full-map check of recorded vehicle rectangles against SDK lines."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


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
            result["lines"][kind] = dict(segments=count, overlap_frames=int((gap<=0).sum()),
                sampled_min_lower_bound_m=float(gap.min()), nearest_sim_t=float(poses[gap.argmin(),3]),
                interpolated_min_lower_bound_m=float(bound.min()))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    path = parser.parse_args().run_directory
    data = review(path)
    (path / "line_review.json").write_text(json.dumps(data, indent=2), encoding="utf8")
    print(data["lines"])
