"""Full-vehicle safety checks for the isolated L4 forward-driving candidate."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from .acceptance import _lines, _segment_hits_box, RoadObservations
from .continuous import _angle_difference
from .geometry import RoutePath
from .parking_maneuver import NON_SOLID
from .parking_plan import VehicleFootprint, to_local


LINE_MARGIN_M = .15
OBSTACLE_MARGIN_M = .26
REACTION_S = .16
STOP_DECEL_MPS2 = 2.0


class _LaneProjection:
    """Cache the exact segment projection for repeated whole-vehicle sweep samples."""

    def __init__(self, path):
        points = np.asarray(path.pts)
        self.origins = points[:-1]
        self.deltas = np.diff(points, axis=0)
        squared = np.sum(self.deltas**2, axis=1)
        self.reciprocal = np.divide(1., squared, out=np.zeros_like(squared), where=squared > 1e-12)
        self.heading = np.arctan2(self.deltas[:, 1], self.deltas[:, 0])

    def distance_heading(self, x, y):
        offsets = (x, y) - self.origins
        fraction = np.clip(np.einsum("ij,ij->i", offsets, self.deltas) * self.reciprocal, 0., 1.)
        error = offsets - fraction[:, None] * self.deltas
        squared = np.einsum("ij,ij->i", error, error)
        best = int(np.argmin(squared))
        return math.sqrt(float(squared[best])), float(self.heading[best])


class ForwardEnvelope:
    def __init__(self, static, body):
        self.body = body
        self.lines = RoadObservations(static, "lianxu4")
        self.line_car = SimpleNamespace(length=body.length + 2 * LINE_MARGIN_M,
                                        width=body.width + 2 * LINE_MARGIN_M)
        self.lanes = []
        self._lane_projections = []
        self.stop_lines = []
        for road in static.roads:
            self.stop_lines.extend(_lines(getattr(road, "stop_line", ())))
            if road.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
                continue
            for lane in road.lanes:
                if (len(lane.path_points) < 2 or not math.isfinite(lane.width) or lane.width <= 0
                        or min(len(lane.left_border.path_points), len(lane.right_border.path_points)) < 2):
                    continue
                path = RoutePath.from_route(lane.path_points)
                xs, ys = zip(*path.pts)
                self.lanes.append((road.id, lane.id, lane.width / 2, path,
                                   (min(xs), min(ys), max(xs), max(ys))))
                self._lane_projections.append(_LaneProjection(path) if len(path.pts) >= 16 else None)

    def lane_at(self, st):
        matches = []
        for lane, projection in zip(self.lanes, self._lane_projections):
            road_id, lane_id, half, path, bounds = lane
            x0, y0, x1, y1 = bounds
            if not (x0 - half <= st.x <= x1 + half and y0 - half <= st.y <= y1 + half):
                continue
            if projection is None:
                _, distance, yaw = path.project(st.x, st.y)
            else:
                distance, yaw = projection.distance_heading(st.x, st.y)
            if abs(distance) <= half and abs(_angle_difference(st.yaw, yaw)) <= math.radians(35):
                matches.append((abs(distance), road_id, lane_id))
        return min(matches)[1:] if matches else None

    def legal_footprint(self, st):
        return self.lane_at(st) is not None and self._clear_lines(st, self.line_car)

    def straight_sweep_clear(self, st, distance):
        forward_x, forward_y = math.cos(st.yaw), math.sin(st.yaw)
        end = replace(st, x=st.x + distance * forward_x, y=st.y + distance * forward_y)
        if self.lane_at(end) is None:
            return False
        center = replace(st, x=st.x + .5 * distance * forward_x, y=st.y + .5 * distance * forward_y)
        body = SimpleNamespace(length=self.line_car.length + distance, width=self.line_car.width)
        return self._clear_lines(center, body)

    def approach_speed_cap(self, st, upper):
        """Reserve room for ordinary braking from the measured pose."""
        def room(speed):
            return self.straight_sweep_clear(st, .40 * speed + speed**2 / 2.0)

        if room(upper):
            return upper
        lower = 0.
        for _ in range(6):
            middle = (lower + upper) / 2.0
            if room(middle):
                lower = middle
            else:
                upper = middle
        return lower

    def _clear_lines(self, st, footprint):
        # Prospective checks have their own observer, separate from actual telemetry.
        if self.lines.observe(SimpleNamespace(main_vehicle=footprint), st):
            return False
        pose = st.x, st.y, st.yaw
        radius = math.hypot(footprint.length / 2, footprint.width / 2)
        for ax, ay, bx, by in self.stop_lines:
            if (not min(ax, bx) - radius <= st.x <= max(ax, bx) + radius
                    or not min(ay, by) - radius <= st.y <= max(ay, by) + radius):
                continue
            first, last = to_local(pose, ((ax, ay), (bx, by)))
            if _segment_hits_box((*first, *last), footprint.length / 2, footprint.width / 2):
                return False
        return True

    @staticmethod
    def route_pose(path, st, s):
        a, b = path.point_at(s - .25), path.point_at(s + .25)
        x, y = path.point_at(s)
        return replace(st, x=x, y=y, yaw=math.atan2(b[1] - a[1], b[0] - a[0]))

    def audit_route(self, path, st):
        steps = max(1, math.ceil(path.length / .25))
        for i in range(steps + 1):
            s = path.length * i / steps
            if not self.legal_footprint(self.route_pose(path, st, s)):
                return s
        return None

    def can_stop(self, msg, st, path, speed):
        return self.first_stop_conflict(msg, st, path, speed) is None

    def first_stop_conflict(self, msg, st, path, speed):
        """Report the first rejected footprint or public obstacle in either stopping rollout."""
        horizon = REACTION_S + speed / STOP_DECEL_MPS2
        distance = REACTION_S * speed + speed**2 / (2 * STOP_DECEL_MPS2)
        objects = []
        ego_radius = math.hypot(self.body.length, self.body.width) / 2
        for obj in msg.obstacles:
            if obj.type in NON_SOLID:
                continue
            fields = (obj.pos_x, obj.pos_y, obj.vel_x, obj.vel_y, obj.ori_z, obj.length, obj.width)
            if not all(map(math.isfinite, fields)) or min(obj.length, obj.width) <= 0:
                return {"kind": "invalid_obstacle_geometry", "obstacle_id": getattr(obj, "id", None),
                        "obstacle_type": obj.type.name}
            if math.hypot(st.x - obj.pos_x, st.y - obj.pos_y) <= 24 + horizon * math.hypot(obj.vel_x, obj.vel_y):
                obstacle_radius = math.hypot(obj.length, obj.width) / 2
                clearance_radius_sq = (ego_radius + obstacle_radius + OBSTACLE_MARGIN_M)**2
                objects.append((obj, VehicleFootprint(obj.length, obj.width),
                                -math.radians(obj.ori_z), clearance_radius_sq))

        center_x, center_y = path.point_at(st.s)
        samples = max(1, math.ceil(distance / .18), math.ceil(horizon / .06))
        for i in range(samples + 1):
            t = i * horizon / samples
            braking_t = max(0.0, t - REACTION_S)
            travel = speed * t - .5 * STOP_DECEL_MPS2 * braking_t**2
            straight = replace(st, x=st.x + travel * math.cos(st.yaw), y=st.y + travel * math.sin(st.yaw))
            # A braking rollout follows the reference with the current XY
            # tracking error. Also retain the measured-heading rollout.
            target = self.route_pose(path, st, st.s + travel)
            target.x += st.x - center_x
            target.y += st.y - center_y
            poses = (("measured_heading", straight), ("reference_with_error", target)) if travel > 0 else (("current", st),)
            for rollout, pose in poses:
                if not self.legal_footprint(pose):
                    return {"kind": "published_footprint_clearance", "prediction_s": round(t, 3),
                            "rollout": rollout,
                            "predicted_xy": [round(pose.x, 3), round(pose.y, 3)]}
                ego = pose.x, pose.y, pose.yaw
                for obj, body, heading, clearance_radius_sq in objects:
                    for offset in (0.0, t) if t > 0 else (0.0,):
                        x, y = obj.pos_x + obj.vel_x * offset, obj.pos_y + obj.vel_y * offset
                        # Disjoint enclosing discs beyond the same clearance
                        # guarantee that the exact rectangles cannot conflict.
                        if (x - pose.x)**2 + (y - pose.y)**2 > clearance_radius_sq:
                            continue
                        points = body.corners(x, y, heading)
                        clearance = self.body.aabb_overlap(to_local(ego, points))
                        if clearance < OBSTACLE_MARGIN_M:
                            return {"kind": "predicted_obstacle_clearance", "obstacle_id": getattr(obj, "id", None),
                                    "obstacle_type": obj.type.name, "prediction_s": round(t, 3),
                                    "rollout": rollout,
                                    "clearance_m": round(clearance, 3)}
        return None
