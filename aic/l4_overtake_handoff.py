"""Reuse the trained dynamic pass over a measured continuation of both lanes."""

from dataclasses import replace
import math

from metacar import DrivingType, LineType

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .overtake import LaneGraph
from .overtake15_trial import DynamicPass15
from .overtake_task import _project


def _parallel_pair(graph, right):
    left = graph.left_lane(right)
    if left is None or graph.right_lane(left) != right:
        return None
    a, b = graph.lanes[right], graph.lanes[left]
    if (a["road_id"] == b["road_id"] and a["left_border"] == b["right_border"] == LineType.DASH_LINE
            and a["driving_type"] == b["driving_type"] == DrivingType.MOTOR_VEHICLE_ALLOWED):
        return right, left
    return None


def _forward_seam(current, target):
    a, b = current.pts[-2:]
    c, d = target.pts[:2]
    old = math.atan2(b[1] - a[1], b[0] - a[0])
    new = math.atan2(d[1] - c[1], d[0] - c[0])
    along = (c[0] - b[0]) * math.cos(old) + (c[1] - b[1]) * math.sin(old)
    return math.dist(b, c) <= .50 and along >= -.05 and abs(_angle_difference(new, old)) <= math.radians(5)


class L4DynamicOvertake(DynamicPass15):
    def __init__(self, route, goal, sp, *, static):
        start = route.pts[0]
        # Preserve the checked lane geometry and use a straight reference axis
        # for the existing polynomial maneuver and space-time rollout.
        path = RoutePath([start, (goal.x, goal.y)])
        if any(abs(_project(path, *xy)[1]) > .50 for xy in route.pts):
            raise ValueError("The published passing road is not straight")
        super().__init__(path, goal, sp, static=static)
        self.published_seam = None
        self.public_route = route

    def _setup(self, st, car):
        graph = self.graph
        start = _parallel_pair(graph, graph.lane_of_point(st.x, st.y))
        if start is None:
            return "missing_public_passing_lane_pair"
        start_paths = tuple(graph.lane_path(lane) for lane in start)
        if any(path is None for path in start_paths):
            return "missing_public_passing_lane_path"
        if _project(start_paths[0], self.goal.x, self.goal.y)[0] > start_paths[0].length:
            target_roads = []
            for right in graph.lanes:
                target = _parallel_pair(graph, right)
                if target is None or graph.lanes[right]["road_id"] == graph.lanes[start[0]]["road_id"]:
                    continue
                paths = tuple(graph.lane_path(lane) for lane in target)
                if all(b is not None and _forward_seam(a, b) for a, b in zip(start_paths, paths)):
                    target_roads.append((target, paths))
            if len(target_roads) != 1:
                return "ambiguous_public_passing_lane_continuation"
            target, paths = target_roads[0]
            lanes = {lane: dict(info) for lane, info in graph.lanes.items()}
            for old, new, current, following in zip(start, target, start_paths, paths):
                start_s = max(0., current.project(st.x, st.y)[0] - 7.)
                end = min(following.length, following.project(self.goal.x, self.goal.y)[0] + 8.)
                lanes[old]["center_points"] = _slice(current, start_s, current.length) + _slice(following, 0., end)
                lanes[old]["width"] = min(lanes[old]["width"], lanes[new]["width"])
            self.graph = LaneGraph(lanes)
            x0, y0 = self.path.pts[0]
            first, last = start_paths[0].pts[0], start_paths[0].pts[-1]
            yaw = math.atan2(last[1] - first[1], last[0] - first[0])
            x, y = math.cos(yaw), math.sin(yaw)
            road_offset = sum((b.pts[0][1] - a.pts[-1][1]) * x - (b.pts[0][0] - a.pts[-1][0]) * y
                              for a, b in zip(start_paths, paths)) / 2
            distance = (self.goal.x - x0) * x + (self.goal.y - y0) * y
            reference = RoutePath([(x0, y0), (x0 + distance * x - road_offset * y,
                                               y0 + distance * y + road_offset * x)])
            if any(abs(_project(reference, *xy)[1]) > .50 for xy in self.public_route.pts):
                return "connected_passing_axis_outside_public_route"
            self.ctrl.path = self.path = reference
            self._checkpoint_s = self.path.project(self.goal.x, self.goal.y)[0]
            self.published_seam = {"source": start, "receiver": target,
                                   "gaps_m": [round(math.dist(a.pts[-1], b.pts[0]), 3)
                                              for a, b in zip(start_paths, paths)]}
        local = replace(st, s=self.path.project(st.x, st.y)[0])
        return super()._setup(local, car)

    def maneuver_evidence(self):
        details = super().maneuver_evidence()
        details["published_lane_seam"] = self.published_seam
        return details
