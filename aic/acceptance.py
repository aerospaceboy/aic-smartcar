"""Acceptance observations derived from published SDK lane geometry and signals."""

from collections import Counter
import math

import numpy as np


REQUIRED = {
    "cheliangbiandao": "safe_lane_change",
    "huandaoshirushichu": "roundabout_entry_and_exit",
    "dingzilukoutongxing": "junction_clearance",
    "shizilukoutongxing": "signal_and_junction_clearance",
    "wubaohuzuozhuan": "yield_to_oncoming_traffic",
    "youxingrenyouzhuan": "yield_to_pedestrian",
    "lvdengjinxing": "signal_specific_stop",
    "chelianghuiru": "merge_gap",
    "cheliangqiechu": "exit_lane_change",
}
HARD_LINES = {"MIDDLE_LINE", "SIDE_LINE", "SOLID_LINE"}


def _segment_hits_box(segment, half_length, half_width):
    ax, ay, bx, by = segment
    lower, upper = 0.0, 1.0
    for start, direction, half in ((ax, bx - ax, half_length), (ay, by - ay, half_width)):
        if abs(direction) < 1e-8:
            if abs(start) > half:
                return False
            continue
        a, b = sorted(((-half - start) / direction, (half - start) / direction))
        lower, upper = max(lower, a), min(upper, b)
        if lower > upper:
            return False
    return True


def _lines(points):
    return [(a.x, a.y, b.x, b.y) for a, b in zip(points, points[1:])
            if math.hypot(b.x - a.x, b.y - a.y) > 0.01]


class RoadObservations:
    """Checks full footprint overlaps of provided lines, without inferring missing lanes."""

    def __init__(self, static, key):
        self.required = REQUIRED.get(key)
        self.signal_checks = "signal" in (self.required or "")
        by_segment = {}
        self.stops = {}
        for road in static.roads:
            for lane in road.lanes:
                for side, border in (("left", lane.left_border), ("right", lane.right_border)):
                    kind = border.type.name
                    if kind in HARD_LINES:
                        for segment in _lines(border.path_points):
                            entry = by_segment.setdefault(segment, (kind, []))
                            entry[1].append({
                                "road": getattr(road, "id", None), "lane": getattr(lane, "id", None),
                                "side": side, "type": kind,
                            })
            if self.signal_checks and len(road.stop_line) >= 2:
                self.stops[road.id] = _lines(road.stop_line)
        self.lines = np.array(list(by_segment), dtype=float).reshape((-1, 4))
        self.kinds = [kind for kind, _ in by_segment.values()]
        self.sources = [sources for _, sources in by_segment.values()]
        self.first_line_hits = {}
        self.counts = Counter()
        self.signal_observations = Counter()
        self.frames = 0
        self.geometry_near_frames = 0

    def observe(self, msg, st):
        car = msg.main_vehicle
        if car.length <= 0 or car.width <= 0:
            return ()
        self.frames += 1
        c, s = math.cos(st.yaw), math.sin(st.yaw)

        def intersects(segment):
            ax, ay, bx, by = segment
            x, y, u, v = ax - st.x, ay - st.y, bx - st.x, by - st.y
            local = (c*x + s*y, -s*x + c*y, c*u + s*v, -s*u + c*v)
            return _segment_hits_box(local, car.length / 2, car.width / 2)

        overlap = set()
        if len(self.lines):
            bounds = max(car.length, car.width)
            x0, y0, x1, y1 = self.lines.T
            near = ((np.minimum(x0, x1) <= st.x + bounds) & (np.maximum(x0, x1) >= st.x - bounds)
                    & (np.minimum(y0, y1) <= st.y + bounds) & (np.maximum(y0, y1) >= st.y - bounds))
            self.geometry_near_frames += bool(near.any())
            for i in np.flatnonzero(near):
                if not intersects(self.lines[i]):
                    continue
                kind = self.kinds[i]
                overlap.add(kind)
                if kind not in self.first_line_hits:
                    self.first_line_hits[kind] = {
                        "sim_t": getattr(st, "sim_t", None), "vehicle_xy": [st.x, st.y],
                        "line_segment_xy": self.lines[i].tolist(), "published_lane_borders": self.sources[i],
                    }
            self.counts.update(overlap)
        if self.signal_checks:
            for group in msg.traffic_light_groups:
                for light in group.traffic_lights:
                    if any(intersects(line) for line in self.stops.get(light.road_id, ())):
                        self.signal_observations[light.straight_state.name] += 1
        return tuple(sorted(overlap))

    def evidence(self):
        result = {
            "full_footprint_lane_geometry_available": bool(len(self.lines) and self.frames),
            "frames_with_nearby_lane_geometry": self.geometry_near_frames,
            "footprint_frames": self.frames,
            "full_footprint_line_overlap_frames": dict(self.counts),
            "first_line_overlap": self.first_line_hits,
        }
        if self.required:
            result.update(required_traffic_evidence=self.required, traffic_rules_verified=False)
        if self.signal_checks:
            result["straight_signal_stop_line_overlaps"] = dict(self.signal_observations)
        return result
