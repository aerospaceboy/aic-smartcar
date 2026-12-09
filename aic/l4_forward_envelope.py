"""Full-vehicle safety checks for the isolated L4 forward-driving candidate."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from .acceptance import _lines, _segment_hits_box, RoadObservations
from .continuous import _angle_difference
from .geometry import RoutePath
from .l4_axle_geometry import GNSS_FROM_REAR_AXLE_M, STEERING_CURVATURE_GAIN
from .parking_maneuver import NON_SOLID
from .parking_plan import VehicleFootprint, to_local


LINE_MARGIN_M = .15
OBSTACLE_MARGIN_M = .26
REACTION_S = .16
STOP_DECEL_MPS2 = 2.0


def braking_pose(st, distance, curvature):
    if abs(curvature) < 1e-5:
        return replace(st, x=st.x + distance * math.cos(st.yaw), y=st.y + distance * math.sin(st.yaw))
    offset = GNSS_FROM_REAR_AXLE_M
    rear_distance = distance / math.hypot(1., offset * curvature)
    yaw = st.yaw + rear_distance * curvature
    c0, s0 = math.cos(st.yaw), math.sin(st.yaw)
    c1, s1 = math.cos(yaw), math.sin(yaw)
    return replace(st, x=st.x + (s1 - s0) / curvature + offset * (c1 - c0),
                   y=st.y + (c0 - c1) / curvature + offset * (s1 - s0), yaw=yaw)


class _LaneProjection:
    """Cache the exact segment projection for repeated whole-vehicle sweep samples."""

    def __init__(self, path):
        points = np.asarray(path.pts)
        self.origins = points[:-1]
        self.deltas = np.diff(points, axis=0)
        squared = np.sum(self.deltas**2, axis=1)
        self.reciprocal = np.divide(1., squared, out=np.zeros_like(squared), where=squared > 1e-12)
        self.heading = np.arctan2(self.deltas[:, 1], self.deltas[:, 0])
        self.lower = np.minimum(points[:-1], points[1:])
        self.upper = np.maximum(points[:-1], points[1:])

    def segments_in_square(self, x, y, radius):
        selected = ((self.lower[:, 0] <= x + radius) & (self.upper[:, 0] >= x - radius)
                    & (self.lower[:, 1] <= y + radius) & (self.upper[:, 1] >= y - radius))
        if not np.any(selected):
            return None
        return self.origins[selected], self.deltas[selected], self.reciprocal[selected], self.heading[selected]

    def distance_heading(self, x, y, segments=None):
        origins, deltas, reciprocal, heading = ((self.origins, self.deltas, self.reciprocal, self.heading)
                                               if segments is None else segments)
        offsets = (x, y) - origins
        fraction = np.clip(np.einsum("ij,ij->i", offsets, deltas) * reciprocal, 0., 1.)
        error = offsets - fraction[:, None] * deltas
        squared = np.einsum("ij,ij->i", error, error)
        best = int(np.argmin(squared))
        return math.sqrt(float(squared[best])), float(heading[best])

    def matching_poses(self, poses, half_width, segments):
        origins, deltas, reciprocal, headings = segments
        offsets = poses[:, None, :2] - origins
        fractions = np.clip(np.einsum("nmi,mi->nm", offsets, deltas) * reciprocal, 0., 1.)
        error = offsets - fractions[:, :, None] * deltas
        squared = np.einsum("nmi,nmi->nm", error, error)
        rows = np.arange(len(poses))
        nearest = np.argmin(squared, axis=1)
        error_yaw = (poses[:, 2] - headings[nearest] + math.pi) % (2. * math.pi) - math.pi
        return (np.sqrt(squared[rows, nearest]) <= half_width) & (abs(error_yaw) <= math.radians(35.))


class ForwardEnvelope:
    def __init__(self, static, body, *, permitted_stop_roads=()):
        self.body = body
        self.lines = RoadObservations(static, "lianxu4")
        self.line_car = SimpleNamespace(length=body.length + 2 * LINE_MARGIN_M,
                                        width=body.width + 2 * LINE_MARGIN_M)
        self.lanes = []
        self._lane_projections = []
        self.stop_lines = []
        for road in static.roads:
            if road.id not in permitted_stop_roads:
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
        self._rollout_lines = np.concatenate((self.lines.lines, np.asarray(self.stop_lines).reshape(-1, 4)))
        first, last = self._rollout_lines[:, :2], self._rollout_lines[:, 2:]
        self._rollout_line_lower = np.minimum(first, last)
        self._rollout_line_upper = np.maximum(first, last)
        self._line_radius = math.hypot(self.line_car.length / 2., self.line_car.width / 2.)

    def _rollout_lane_candidates(self, st, distance):
        candidates = []
        for lane, projection in zip(self.lanes, self._lane_projections):
            half, (x0, y0, x1, y1) = lane[2], lane[4]
            radius = distance + half + 1e-6
            if not (x0 - radius <= st.x <= x1 + radius and y0 - radius <= st.y <= y1 + radius):
                continue
            segments = None if projection is None else projection.segments_in_square(st.x, st.y, radius)
            if projection is None or segments is not None:
                candidates.append((lane, projection, segments))
        return candidates

    def lane_at(self, st, candidates=None):
        matches = []
        if candidates is None:
            candidates = ((lane, projection, None) for lane, projection in zip(self.lanes, self._lane_projections))
        for lane, projection, segments in candidates:
            road_id, lane_id, half, path, bounds = lane
            x0, y0, x1, y1 = bounds
            if not (x0 - half <= st.x <= x1 + half and y0 - half <= st.y <= y1 + half):
                continue
            if projection is None:
                _, distance, yaw = path.project(st.x, st.y)
            else:
                distance, yaw = projection.distance_heading(st.x, st.y, segments)
            if abs(distance) <= half and abs(_angle_difference(st.yaw, yaw)) <= math.radians(35):
                matches.append((abs(distance), road_id, lane_id))
        return min(matches)[1:] if matches else None

    def legal_footprint(self, st, candidates=None, lines=None):
        if self.lane_at(st, candidates) is None:
            return False
        if lines is None:
            return self._clear_lines(st, self.line_car)
        segments, lower, upper = lines
        position = np.array((st.x, st.y))
        near = ((lower <= position + self._line_radius + 1e-6)
                & (upper >= position - self._line_radius - 1e-6)).all(axis=1)
        pose = st.x, st.y, st.yaw
        for ax, ay, bx, by in segments[near]:
            first, last = to_local(pose, ((ax, ay), (bx, by)))
            if _segment_hits_box((*first, *last), self.line_car.length / 2, self.line_car.width / 2):
                return False
        return True

    def _checked_footprints(self, poses, lanes, lines):
        """Apply the scalar lane and line rules to the same prediction samples."""
        if not poses:
            return ()
        if (getattr(self.lane_at, "__func__", None) is not ForwardEnvelope.lane_at
                or getattr(self.legal_footprint, "__func__", None) is not ForwardEnvelope.legal_footprint):
            return (self.legal_footprint(pose, lanes, lines) for pose in poses)
        positions = np.asarray([(p.x, p.y, p.yaw) for p in poses])
        valid = np.zeros(len(poses), dtype=bool)
        for lane, projection, segments in lanes:
            _, _, half_width, path, (x0, y0, x1, y1) = lane
            selected = np.flatnonzero(~valid & (x0 - half_width <= positions[:, 0])
                                     & (positions[:, 0] <= x1 + half_width)
                                     & (y0 - half_width <= positions[:, 1]) & (positions[:, 1] <= y1 + half_width))
            if len(selected) == 0:
                continue
            if projection is not None:
                valid[selected] = projection.matching_poses(positions[selected], half_width, segments)
                continue
            for index in selected:
                x, y, yaw = positions[index]
                _, distance, path_yaw = path.project(x, y)
                valid[index] = abs(distance) <= half_width and abs(_angle_difference(yaw, path_yaw)) <= math.radians(35.)
        segments, lower, upper = lines
        position = positions[:, None, :2]
        radius = self._line_radius + 1e-6
        nearby = ((lower <= position + radius) & (upper >= position - radius)).all(axis=2)
        for index, line_index in zip(*np.nonzero(nearby & valid[:, None])):
            if not valid[index]:
                continue
            ax, ay, bx, by = segments[line_index]
            first, last = to_local(positions[index], ((ax, ay), (bx, by)))
            valid[index] = not _segment_hits_box((*first, *last), self.line_car.length / 2, self.line_car.width / 2)
        return valid

    def _rollout_line_candidates(self, st, distance):
        # The expanded rectangle stays inside a disc around its centre.
        edge = distance + self._line_radius + 1e-6
        position = np.array((st.x, st.y))
        selected = ((self._rollout_line_lower <= position + edge)
                    & (self._rollout_line_upper >= position - edge)).all(axis=1)
        return self._rollout_lines[selected], self._rollout_line_lower[selected], self._rollout_line_upper[selected]

    def straight_sweep_clear(self, st, distance):
        forward_x, forward_y = math.cos(st.yaw), math.sin(st.yaw)
        end = replace(st, x=st.x + distance * forward_x, y=st.y + distance * forward_y)
        if self.lane_at(end) is None:
            return False
        center = replace(st, x=st.x + .5 * distance * forward_x, y=st.y + .5 * distance * forward_y)
        body = SimpleNamespace(length=self.line_car.length + distance, width=self.line_car.width)
        return self._clear_lines(center, body)

    def approach_speed_cap(self, st, upper, *, decel_mps2=1.0, reaction_s=.40, curvature=0., arc_reaction=False):
        """Reserve room for ordinary braking from the measured pose."""
        denom = 2.0 * max(.25, float(decel_mps2))
        react = max(.10, float(reaction_s))
        if arc_reaction:
            # The rest of the stopping corridor is checked on the tracked path.
            # Reserve the full service response interval at held curvature.
            return min(upper, self.arc_clear_distance(st, react * upper, curvature) / react)
        if abs(curvature) >= .004:
            distance = react * upper + upper**2 / denom
            clear = self.arc_clear_distance(st, distance, curvature)
            return min(upper, (math.sqrt((denom * react)**2 + 4. * denom * clear) - denom * react) / 2.)
        def room(speed):
            return self.straight_sweep_clear(st, react * speed + speed**2 / denom)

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

    def arc_clear_distance(self, st, distance, curvature):
        if distance <= 0.:
            return 0.
        # Keep the same spatial sampling as the live stopping rollout. Check
        # the checked arc only once when solving for the highest fitting speed.
        lanes = self._rollout_lane_candidates(st, distance)
        lines = self._rollout_line_candidates(st, distance)
        count = math.ceil(distance / .18)
        positions = [distance * i / count for i in range(count + 1)]
        poses = [braking_pose(st, actual, curvature) for actual in positions]
        for actual, legal in zip(positions, self._checked_footprints(poses, lanes, lines)):
            if not legal:
                return max(0., actual - distance / count)
        return distance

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
        x, y = path.point_at(s)
        orientation = getattr(path, "vehicle_heading_at", None)
        if orientation is not None:
            return replace(st, x=x, y=y, yaw=orientation(s))
        a, b = path.point_at(s - .25), path.point_at(s + .25)
        return replace(st, x=x, y=y, yaw=math.atan2(b[1] - a[1], b[0] - a[0]))

    def audit_route(self, path, st):
        steps = max(1, math.ceil(path.length / .25))
        for i in range(steps + 1):
            s = path.length * i / steps
            if not self.legal_footprint(self.route_pose(path, st, s)):
                return s
        return None

    def can_stop(self, msg, st, path, speed, **rollout):
        return self.first_stop_conflict(msg, st, path, speed, **rollout) is None

    def first_stop_conflict(self, msg, st, path, speed, *, steering=None,
                            reaction_s=REACTION_S, decel=STOP_DECEL_MPS2):
        """Report the first rejected footprint or public obstacle in either stopping rollout."""
        horizon = reaction_s + speed / decel
        distance = reaction_s * speed + speed**2 / (2 * decel)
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
        controlled_curve = steering is not None and hasattr(path, "braking_curvature_at")
        curvature = steering * STEERING_CURVATURE_GAIN if controlled_curve else 0.
        source_yaw = self.route_pose(path, st, st.s).yaw if controlled_curve else st.yaw
        reaction_distance = speed * reaction_s
        if controlled_curve:
            after_reaction = braking_pose(st, reaction_distance, curvature)
            reference = self.route_pose(path, st, st.s + reaction_distance)
            rejoin = (after_reaction.x - reference.x, after_reaction.y - reference.y,
                      _angle_difference(after_reaction.yaw, reference.yaw))
        # Both rollouts move by at most this arclength from the measured pose.
        # Farther segments cannot be the nearest segment of any in-lane sample.
        lanes = self._rollout_lane_candidates(st, distance)
        lines = self._rollout_line_candidates(st, distance)
        samples = max(1, math.ceil(distance / .18), math.ceil(horizon / .06))
        checks = []
        rejoin_failure = None
        for i in range(samples + 1):
            t = i * horizon / samples
            braking_t = max(0.0, t - reaction_s)
            travel = speed * t - .5 * decel * braking_t**2
            measured = braking_pose(st, travel, curvature)
            target = self.route_pose(path, st, st.s + travel)
            if controlled_curve and t > reaction_s:
                if math.hypot(*rejoin[:2]) > .45 or abs(rejoin[2]) > math.radians(9.):
                    rejoin_failure = {
                        "kind": "published_footprint_clearance", "prediction_s": round(reaction_s, 3),
                        "rollout": "held_steering_arc",
                        "predicted_xy": [round(after_reaction.x, 3), round(after_reaction.y, 3)],
                    }
                    break
                weight = math.exp(-max(0., travel - reaction_distance) / 4.)
                target.x += weight * rejoin[0]
                target.y += weight * rejoin[1]
                target.yaw += weight * rejoin[2]
            else:
                target.x += st.x - center_x
                target.y += st.y - center_y
                target.yaw += _angle_difference(st.yaw, source_yaw)
            if travel <= 0.:
                poses = (("current", st),)
            elif not controlled_curve or t <= reaction_s:
                measured_kind = "held_steering_arc" if controlled_curve and abs(curvature) >= .004 else "measured_heading"
                poses = ((measured_kind, measured), ("reference_with_error", target))
            else:
                poses = (("reference_with_error", target),)
            checks.extend((t, rollout, pose) for rollout, pose in poses)
        checked = self._checked_footprints([pose for _, _, pose in checks], lanes, lines)
        for (t, rollout, pose), legal in zip(checks, checked):
            if not legal:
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
        return rejoin_failure


class MarkedLaneChangeEnvelope(ForwardEnvelope):
    """Treat the seam between the two authorized lanes as a dashed divider."""

    def __init__(self, static, body, source, destination):
        super().__init__(static, body)
        self.dividers = None
        if source is None or destination is None or source[0] != destination[0] or source == destination:
            return
        road = next(road for road in static.roads if road.id == source[0])
        outgoing = next(lane for lane in road.lanes if lane.id == source[1])
        receiving = next(lane for lane in road.lanes if lane.id == destination[1])
        for a, b in (("left", "right"), ("right", "left")):
            if getattr(outgoing, f"{a}_lane_id") != receiving.id or getattr(receiving, f"{b}_lane_id") != outgoing.id:
                continue
            borders = getattr(outgoing, f"{a}_border"), getattr(receiving, f"{b}_border")
            if all(border.type.name == "DASH_LINE" and len(border.path_points) >= 2 for border in borders):
                self.dividers = tuple(RoutePath.from_route(border.path_points) for border in borders)
                self.receiving = destination

    def lane_at(self, st, candidates=None):
        lane = super().lane_at(st, candidates)
        if lane is not None or self.dividers is None:
            return lane
        matches = [border.project(st.x, st.y) for border in self.dividers]
        if all(abs(error) <= .16 and abs(math.cos(yaw - st.yaw)) >= math.cos(math.radians(25))
               and .25 <= station <= border.length - .25
               for (station, error, yaw), border in zip(matches, self.dividers)):
            return self.receiving
        return None
