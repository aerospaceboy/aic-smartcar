"""Acceptance observations derived from published SDK lane geometry and signals."""

from collections import Counter
import math

import numpy as np

from .geometry import RoutePath
from .parking_plan import VehicleFootprint, to_local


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
JUNCTION_TASKS = {
    "dingzilukoutongxing", "shizilukoutongxing", "wubaohuzuozhuan", "youxingrenyouzhuan", "lvdengjinxing",
}
PARTICIPANT_TYPES = {"CAR", "TRUCK", "BUS", "SPECIAL_VEHICLE", "MOTORCYCLE", "BICYCLE", "RIDER", "PEDESTRIAN", "DYNAMIC"}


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
        self.key = key
        self.participant_checks = key in JUNCTION_TASKS
        self.signal_checks = "signal" in (self.required or "")
        points = getattr(static, "route", ())
        self.route = RoutePath.from_route(points) if self.signal_checks and len(points) >= 2 else None
        by_segment = {}
        self.stops = {}
        self.approach_lanes = {}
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
                self.approach_lanes[road.id] = [
                    (RoutePath.from_route(lane.path_points), lane.width)
                    for lane in road.lanes if len(getattr(lane, "path_points", ())) >= 2 and lane.width > 0.0
                ]
        self.lines = np.array(list(by_segment), dtype=float).reshape((-1, 4))
        self.kinds = [kind for kind, _ in by_segment.values()]
        self.sources = [sources for _, sources in by_segment.values()]
        self.first_line_hits = {}
        self.counts = Counter()
        self.signal_observations = Counter()
        self.participant_samples = Counter()
        self.participant_footprints = Counter()
        self.participant_overlaps = Counter()
        self.participant_nearest = {}
        self.participant_first_overlap = {}
        self.matched_signal_phases = Counter()
        self.signal_crossings = Counter()
        self.signal_ambiguous_frames = 0
        self.red_stop_frames = 0
        self.first_red_stop = None
        self.longest_red_stop_s = 0.0
        self._last_signal = None
        self._red_stop_start = None
        self.frames = 0
        self.geometry_near_frames = 0

    def _observe_participants(self, msg, st, car):
        ego = VehicleFootprint(car.length, car.width)
        pose = st.x, st.y, st.yaw
        overlapping = set()
        for obj in getattr(msg, "obstacles", ()):
            kind = obj.type.name
            if kind not in PARTICIPANT_TYPES:
                continue
            center_gap = math.hypot(obj.pos_x - st.x, obj.pos_y - st.y)
            if not math.isfinite(center_gap) or center_gap > 15.0:
                continue
            self.participant_samples[kind] += 1
            obs = {"sim_t": st.sim_t, "id": obj.id, "center_gap_m": round(center_gap, 3),
                   "position_xy": [obj.pos_x, obj.pos_y], "ego_speed_mps": st.v,
                   "footprint_clearance_m": None}
            valid_box = all(math.isfinite(v) for v in (obj.length, obj.width, obj.ori_z))
            if valid_box and obj.length > 0.0 and obj.width > 0.0:
                self.participant_footprints[kind] += 1
                corners = VehicleFootprint(obj.length, obj.width).corners(
                    obj.pos_x, obj.pos_y, -math.radians(obj.ori_z),
                )
                clearance = ego.aabb_overlap(to_local(pose, corners))
                obs["footprint_clearance_m"] = round(max(0.0, clearance), 3)
                if clearance < -1e-6:
                    overlapping.add(kind)
                    self.participant_first_overlap.setdefault(kind, obs)
            old = self.participant_nearest.get(kind)
            def order(item):
                gap = item["footprint_clearance_m"]
                return gap is None, item["center_gap_m"] if gap is None else gap
            if old is None or order(obs) < order(old):
                self.participant_nearest[kind] = obs
        self.participant_overlaps.update(overlapping)

    def _approach_distance(self, st, car, road_id):
        if self.route is None:
            return None
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        aligned_lane = any(
            abs(error) <= width / 2 and math.cos(yaw - st.yaw) >= 0.87
            for lane, width in self.approach_lanes.get(road_id, ())
            for _, error, yaw in (lane.project(st.x, st.y),)
        )
        if not aligned_lane:
            return None
        distances = []
        for ax, ay, bx, by in self.stops.get(road_id, ()):
            ux, uy = ax - st.x, ay - st.y
            dx, dy = bx - ax, by - ay
            local_dy = -s * dx + c * dy
            if abs(local_dy) < 0.8 * math.hypot(dx, dy):
                continue
            fraction = (s * ux - c * uy) / local_dy
            if not 0.0 <= fraction <= 1.0:
                continue
            x, y = ax + fraction * dx, ay + fraction * dy
            route_s, route_error, route_yaw = self.route.project(x, y)
            route_x, route_y = self.route.point_at(route_s)
            target = self.route.point_at(route_s + 5.0)
            if (abs(route_error) > 0.75 or math.cos(route_yaw - st.yaw) < 0.87
                    or math.dist(target, (route_x, route_y)) < 1.0
                    or math.cos(math.atan2(target[1] - route_y, target[0] - route_x) - st.yaw) < 0.87):
                continue
            front_m = (x - st.x) * c + (y - st.y) * s - car.length / 2
            if -3.0 <= front_m <= 10.0:
                distances.append(front_m)
        return min(distances, key=abs) if distances else None

    def _observe_signal(self, st, car, lights):
        matches = {}
        for light in lights:
            distance = self._approach_distance(st, car, light.road_id)
            if distance is not None:
                matches[light.road_id, light.id] = (distance, light.straight_state.name)
        if len(matches) != 1:
            self.signal_ambiguous_frames += len(matches) > 1
            self._last_signal = self._red_stop_start = None
            return
        (road_id, light_id), (distance, phase) = next(iter(matches.items()))
        self.matched_signal_phases[phase] += 1
        previous = self._last_signal
        continuous = (previous and previous[:3] == (road_id, light_id, phase)
                      and 0.0 < st.sim_t - previous[4] <= 0.25)
        if continuous and previous[3] >= 0.0 > distance:
            self.signal_crossings[phase] += 1
        self._last_signal = (road_id, light_id, phase, distance, st.sim_t)
        stopped_under_red = phase == "RED" and 0.0 <= distance <= 3.0 and abs(st.v) <= 0.08
        if not stopped_under_red:
            self._red_stop_start = None
            return
        self.red_stop_frames += 1
        if self._red_stop_start is None or not continuous:
            self._red_stop_start = st.sim_t
        duration = st.sim_t - self._red_stop_start
        self.longest_red_stop_s = max(self.longest_red_stop_s, duration)
        if duration >= 0.5 and self.first_red_stop is None:
            self.first_red_stop = {"road_id": road_id, "light_id": light_id, "sim_t": st.sim_t,
                                   "front_to_line_m": round(distance, 3), "speed_mps": st.v}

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
            lights = [light for group in msg.traffic_light_groups for light in group.traffic_lights]
            for light in lights:
                if any(intersects(line) for line in self.stops.get(light.road_id, ())):
                    self.signal_observations[light.straight_state.name] += 1
            self._observe_signal(st, car, lights)
        if self.participant_checks:
            self._observe_participants(msg, st, car)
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
            result["straight_signal_approach_observations"] = {
                "matched_phase_frames": dict(self.matched_signal_phases),
                "ambiguous_match_frames": self.signal_ambiguous_frames,
                "front_crossings_by_unchanged_phase": dict(self.signal_crossings),
                "red_stationary_0_to_3m_frames": self.red_stop_frames,
                "longest_red_stationary_0_to_3m_s": round(self.longest_red_stop_s, 3),
                "first_red_stationary_0_to_3m_observation": self.first_red_stop,
            }
            if self.key == "lvdengjinxing":
                result["exit_blockage_associated"] = False
        if self.participant_checks:
            result["nearby_traffic_observations"] = {
                "ego_radius_m": 15.0,
                "observed_samples_by_type": dict(self.participant_samples),
                "footprint_samples_by_type": dict(self.participant_footprints),
                "footprint_overlap_frames_by_type": dict(self.participant_overlaps),
                "closest_by_type": self.participant_nearest,
                "first_overlap_by_type": self.participant_first_overlap,
            }
        return result
