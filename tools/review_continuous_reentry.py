"""Read-only review of a continuous-road probe's public SDK re-entry evidence."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aic import params
from aic.acceptance import HARD_LINES, _segment_hits_box
from aic.geometry import RoutePath
from aic.parking_marking import _oriented_border, _signed_clearance
from aic.parking_plan import VehicleFootprint, to_local, wrap
from aic.path_tools import project_segment


ROUTE_ONLY_HANDLERS = {"车辆直行", "直角转弯", "U型弯", "U 型弯", "连续转弯", "环形转弯", "限速行驶"}


def _archived_border(border):
    return SimpleNamespace(path_points=[SimpleNamespace(x=x, y=y) for x, y in border["xy"]])


def assess_footprint(roads, position, yaw):
    """Check both sides of the selected whole lane and nearby published hard lines."""
    body = VehicleFootprint(params.VEH_LEN, params.VEH_W)
    center = *position, yaw
    corners = body.corners(*center)
    min_x, max_x = min(p[0] for p in corners) - .15, max(p[0] for p in corners) + .15
    min_y, max_y = min(p[1] for p in corners) - .15, max(p[1] for p in corners) + .15
    compatible, line_hits = [], []
    for road in roads:
        for lane in road["lanes"]:
            for border in lane["borders"]:
                if border["kind"] not in HARD_LINES:
                    continue
                for a, b in zip(border["xy"], border["xy"][1:]):
                    if (max(a[0], b[0]) < min_x or min(a[0], b[0]) > max_x or
                            max(a[1], b[1]) < min_y or min(a[1], b[1]) > max_y):
                        continue
                    p, q = to_local(center, (a, b))
                    if _segment_hits_box((*p, *q), body.length / 2 + .15, body.width / 2 + .15):
                        line_hits.append({"road": road["id"], "lane": lane["id"], "kind": border["kind"]})
            if road["driving_type"] != "MOTOR_VEHICLE_ALLOWED" or len(lane["center"]) < 2:
                continue
            centerline = RoutePath(lane["center"])
            _, lateral, heading = centerline.project(*position)
            if abs(lateral) > lane["width"] / 2 or abs(wrap(yaw - heading)) > math.radians(12):
                continue
            sides = [list(_oriented_border(_archived_border(border), centerline)) for border in lane["borders"]]
            clearances = [_signed_clearance(corner, side) for corner in corners for side in sides]
            if clearances and all(margin is not None and margin >= .15 for margin in clearances):
                compatible.append({"road": road["id"], "lane": lane["id"],
                                   "min_clearance_m": round(min(clearances), 3)})
    return {"two_boundary_lane_matches": compatible, "hard_line_reserve_hits": line_hits,
            "footprint_m": [body.length, body.width], "footprint_source": "configured vehicle dimensions"}


def _stable_after_sample(frames, sample):
    begin = previous = None
    longest = 0.0
    for row in frames:
        time = float(row["sim_t"])
        if time < sample["elapsed_s"] or row["element"] != sample["sdk_element"]:
            continue
        parked = (row["gear_feedback"] == "PARKING" and abs(float(row["v"])) < .06
                  and abs(float(row["a"])) <= .2 and float(row["throttle_feedback"]) <= .002
                  and float(row["brake_feedback"]) >= .02
                  and math.dist(sample["xy_m"], (float(row["x"]), float(row["y"]))) <= .30)
        if parked:
            if begin is None or previous is None or not 0 < time - previous <= .12:
                begin = time
            longest = max(longest, time - begin)
        else:
            begin = None
        previous = time
    return round(longest, 3)


def _recommended_prefix(trajectory, route_xy, span, sample):
    if len(trajectory) < 3 or len(route_xy) < 2 or span.get("section") != 1:
        return None
    path = RoutePath(route_xy)
    lo, hi = max(0.0, span["start_s_m"] - 0.5), span["end_s_m"]
    projections = [project_segment(path, x, y, lo, hi) for x, y, *_ in trajectory]
    if any(p is None for p in projections):
        return None
    x, y, *_ = trajectory[0]
    last_x, last_y, *_ = trajectory[-1]
    heading = math.degrees(math.atan2(last_y - y, last_x - x))
    deltas = [q[0] - p[0] for p, q in zip(projections, projections[1:])]
    return {
        "first_point_distance_m": round(math.dist((x, y), sample["xy_m"]), 3),
        "max_distance_to_sdk_route_m": round(max(abs(p[1]) for p in projections), 3),
        "forward_progress_m": round(sum(deltas), 3),
        "backward_projection_steps": sum(delta < -0.1 for delta in deltas),
        "prefix_heading_error_deg": round(abs(math.degrees(wrap(math.radians(heading - sample["yaw_deg"])))), 3),
    }


def review(summary, geometry, frames=()):
    probe = summary.get("acceptance", {}).get("continuous_recovery_probe", {})
    report = {"scene": summary["scene"], "probe_state": probe.get("state"),
              "sdk_request_count": probe.get("sdk_calls", 0), "driving_resumed": probe.get("driving_resumed", False),
              "evidence_scope": "stationary geometry only; dynamic right of way and driving acceptance require separate evidence"}
    stopped = next((sample for sample in probe.get("route_samples", [])
                    if sample["label"] == "parked_after_retry"), None)
    route_basis = "retry clock, start and sustained P feedback"
    if stopped is None and probe.get("state") == "skip_confirmed_no_retry" and probe.get("sdk_calls") == 1:
        stopped = next((sample for sample in reversed(probe.get("route_samples", []))
                        if sample["label"] == "observe_after_skip" and sample["start_distance_m"] <= 2.5), None)
        route_basis = "delayed relocation after one skip, checked against raw P feedback"
    if not stopped:
        report.update(stationary_reentry_supported=False, missing="no verified transition to a new SDK start")
        return report
    span = probe.get("directed_sdk_route_section", {})
    footprint = assess_footprint(geometry["roads"], stopped["xy_m"], math.radians(stopped["yaw_deg"]))
    digest = stopped.get("trajectory_sha256")
    trajectory = probe.get("trajectory_snapshots", {}).get(digest, [])
    trajectory_record_verified = bool(digest and len(trajectory) >= 2 and
                                      hashlib.sha256(json.dumps(trajectory, separators=(",", ":")).encode()).hexdigest() == digest)
    prefix = _recommended_prefix(trajectory, geometry.get("route_xy", []), span, stopped) if trajectory_record_verified else None
    stable_for = _stable_after_sample(frames, stopped)
    checks = {
        "first_verified_route_section": span.get("section") == 1,
        "inside_sdk_start_window": stopped["start_distance_m"] <= 2.5,
        "directed_route_pose": stopped.get("next_route_distance_m") is not None
        and stopped["next_route_distance_m"] <= .75 and stopped["next_route_heading_error_deg"] <= 12,
        "park_feedback": stopped["gear_feedback"] == "PARKING" and abs(stopped["speed_mps"]) < .06
        and stopped["throttle_feedback"] <= .002 and stopped["brake_feedback"] >= .02
        and abs(stopped["acceleration_mps2"]) <= .2 and stable_for >= .12,
        "footprint_inside_sdk_lane": len(footprint["two_boundary_lane_matches"]) == 1
        and not footprint["hard_line_reserve_hits"],
    }
    report.update(stationary_reentry_supported=all(checks.values()), checks=checks, footprint=footprint,
                  parked_sample=stopped, directed_sdk_route_section=span,
                  stationary_raw_duration_s=stable_for, transition_basis=route_basis,
                  live_trajectory_present=bool(stopped.get("trajectory_point_count")),
                  live_trajectory_record_verified=trajectory_record_verified, live_trajectory_prefix=prefix,
                  continuous_route_only_handler_in_scope=stopped["sdk_element"] in ROUTE_ONLY_HANDLERS)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Archived run directory")
    args = parser.parse_args()
    summary = json.loads((args.run / "summary.json").read_text(encoding="utf-8-sig"))
    geometry = json.loads((args.run / "continuous_geometry.json").read_text(encoding="utf-8-sig"))
    with (args.run / "frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        report = review(summary, geometry, csv.DictReader(stream))
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
