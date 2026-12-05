"""Read-only terminal feasible-region check for an archived west-side SDK boundary."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic.acceptance import _segment_hits_box
from aic.parking_marking import ParkingMarkingAudit
from aic.parking_plan import VehicleFootprint, _seg_seg_dist, to_local


def _west_border(geometry, road_id, lane_id, slot_corners, min_body_span, margin):
    lane, = [lane for road in geometry["roads"] if road["id"] == road_id for lane in road["lanes"]
             if lane["id"] == lane_id]
    border, = [border["xy"] for border in lane["borders"] if border["kind"] == "SIDE_LINE"]
    reach = math.sqrt(2.0) * margin
    ymin = min(p[1] for p in slot_corners) - reach
    ymax = max(p[1] for p in slot_corners) + reach
    segments = [tuple(sorted((tuple(a), tuple(b)), key=lambda p: p[1]))
                for a, b in zip(border, border[1:]) if min(a[1], b[1]) < ymax and max(a[1], b[1]) > ymin]
    segments.sort(key=lambda segment: segment[0][1])
    covered = ymin
    for a, b in segments:
        if a[1] > covered + 1e-8 or b[1] <= a[1] or abs(b[0] - a[0]) > 0.1 * (b[1] - a[1]):
            raise ValueError("SDK side line is not a continuous near-vertical west boundary")
        covered = max(covered, b[1])
    # A contained rectangle starts at least at the slot's minimum x and
    # has a projected width of at least min_body_span at every angle.
    edge_x = min(p[0] for a, b in segments for p in (a, b))
    far_bound_x = min(p[0] for p in slot_corners) + min_body_span
    if covered < ymax or max(p[0] for a, b in segments for p in (a, b)) >= far_bound_x:
        raise ValueError("SDK side line does not cover the relevant west-side strip")
    return segments, edge_x


def review(run, road_id, lane_id):
    raw = json.loads((run / "summary.json").read_text(encoding="utf-8"))["acceptance"]["last_planning_geometry"]
    geometry = json.loads((run / "parking_geometry.json").read_text(encoding="utf-8"))
    corners = raw["slot_corners"]
    cx, cy = (sum(p[k] for p in corners) / 4 for k in (0, 1))
    ux, uy = (corners[1][k] - corners[2][k] for k in (0, 1))
    length, width = math.hypot(ux, uy), math.dist(corners[0], corners[1])
    ux, uy = ux / length, uy / length
    yaw = math.atan2(uy, ux)
    body = VehicleFootprint(raw["body_length_m"], raw["body_width_m"])
    hl, hw = body.length / 2, body.width / 2
    slot_margin, neighbor_margin = 0.025, 0.180
    margin = ParkingMarkingAudit.plan_margin
    segments, edge_x = _west_border(geometry, road_id, lane_id, corners, min(body.length, body.width), margin)

    # Any feasible orientation within half a turn is covered. Support functions
    # vary by at most the adjacent sample's half-step times the given Lipschitz bound.
    angle_step = math.radians(0.02)
    support_lipschitz = (abs(ux) + abs(uy)) * (hl + hw) + hl + hw + 2 * margin
    yaw_samples = []
    for index in range(-4500, 4501):
        angle = index * angle_step
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        u = length / 2 - slot_margin - (c * hl + s * hw)
        v = width / 2 - slot_margin - (s * hl + c * hw)
        # Keep samples up to half a step outside the feasible yaw set for a bound.
        if min(u, v) < -(hl + hw) * angle_step / 2:
            continue
        dx, dy = abs(math.cos(yaw + angle)), abs(math.sin(yaw + angle))
        max_west_x = cx + abs(ux) * u + abs(uy) * v - hl * dx - hw * dy
        yaw_samples.append((angle, max_west_x - edge_x, max_west_x - edge_x - margin * (dx + dy)))
    if not yaw_samples:
        raise ValueError("The vehicle does not fit the observed slot with the requested reserve")
    robust_upper = max(row[2] for row in yaw_samples) + support_lipschitz * angle_step / 2

    witness = None
    limit_u, limit_v = length / 2 - slot_margin - hl, width / 2 - slot_margin - hw
    if min(limit_u, limit_v) >= 0:
        for i in range(101):
            for j in range(101):
                u = limit_u * (2 * i / 100 - 1)
                v = limit_v * (2 * j / 100 - 1)
                pose = (cx + ux * u - uy * v, cy + uy * u + ux * v, yaw)
                vehicle = body.corners(*pose)
                if min(p[0] for p in vehicle) < edge_x + margin:
                    continue
                side_clearance = min(_seg_seg_dist(a, b, c, d)
                                     for a, b in segments for c, d in zip(vehicle, vehicle[1:] + vehicle[:1]))
                obstacle_clearance = min((body.aabb_overlap(to_local(pose, obs))
                                          for obs in raw["obstacle_corners"]), default=math.inf)
                inside = min(length / 2 - hl - abs(u), width / 2 - hw - abs(v))
                slack = min(side_clearance - margin, obstacle_clearance - neighbor_margin, inside - slot_margin)
                if slack >= 0 and (witness is None or slack > witness[0]):
                    native_overlap = any(_segment_hits_box((*a, *b), hl + margin, hw + margin)
                                         for a, b in (to_local(pose, segment) for segment in segments))
                    witness = slack, {"pose_xy_yaw": pose, "position_offset_m": math.hypot(u, v),
                                      "side_line_euclidean_clearance_m": side_clearance,
                                      "neighbor_clearance_m": obstacle_clearance if math.isfinite(obstacle_clearance) else None,
                                      "slot_containment_margin_m": inside, "native_guard_rejects": native_overlap}
    return {"run": run.name, "boundary": [road_id, lane_id, "SIDE_LINE"],
            "body_m": [body.length, body.width], "slot_center_xy_yaw": [cx, cy, yaw],
            "slot_containment_min_m": slot_margin, "obstacle_min_m": neighbor_margin,
            "native_planning_axis_inflation_m": margin,
            "native_expanded_west_edge_clearance_upper_m": robust_upper,
            "native_terminal_excluded": robust_upper < 0,
            "native_exclusion_method": "Support bound over all orientations and contained centers. A negative value places "
            "the inflated west edge upstream of even the westernmost boundary x. Angular sampling reserve is included.",
            "euclidean_terminal_only_witness": witness[1] if witness else None,
            "scope": "Static pose check. No searched path, change of runtime guard, parking hold, or official score."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--road", required=True)
    parser.add_argument("--lane", required=True)
    args = parser.parse_args()
    print(json.dumps(review(args.run, args.road, args.lane), ensure_ascii=False, indent=2))
