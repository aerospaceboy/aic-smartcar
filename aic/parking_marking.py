"""Read-only lane constraints for the explicit vertical-parking training run."""

from dataclasses import dataclass
import math

from .acceptance import _segment_hits_box
from .geometry import RoutePath
from .parking_plan import iter_poses, to_local, wrap


@dataclass(frozen=True)
class _Lane:
    road: object
    lane: object
    path: RoutePath


def _line_points(points):
    return [(float(p.x), float(p.y)) for p in points]


def _connected(current, candidate):
    if (candidate.road.id not in current.road.successor_ids and
            current.road.id not in candidate.road.predecessor_ids):
        return False
    a, b = current.path.pts[-2:]
    c, d = candidate.path.pts[:2]
    return (math.dist(b, c) <= 0.25 and
            abs(wrap(math.atan2(b[1] - a[1], b[0] - a[0]) -
                     math.atan2(d[1] - c[1], d[0] - c[0]))) <= math.radians(25))


def _oriented_border(border, path):
    points = _line_points(border.path_points)
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length <= 1e-3:
            continue
        m = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        center = path.point_at(path.project(*m)[0])
        side = dx * (center[1] - a[1]) - dy * (center[0] - a[0])
        if abs(side / length) > 0.20:
            yield a, b, math.copysign(1.0, side) / length


def _signed_clearance(point, border):
    nearest = None
    for a, b, inward in border:
        dx, dy = b[0] - a[0], b[1] - a[1]
        x, y = point[0] - a[0], point[1] - a[1]
        t = (x * dx + y * dy) / (dx * dx + dy * dy)
        offset = abs(t - max(0.0, min(1.0, t))) / abs(inward)
        if offset > 0.25:
            continue
        t = max(0.0, min(1.0, t))
        distance = math.hypot(x - t * dx, y - t * dy)
        if nearest is None or distance < nearest[0]:
            nearest = distance, (dx * y - dy * x) * inward
    return None if nearest is None else nearest[1]


class ParkingMarkingAudit:
    """Choose one forward SDK lane chain and check its own boundaries."""

    plan_margin = 0.15
    runtime_margin = 0.05
    connects = staticmethod(_connected)

    def __init__(self, path, chain):
        self.path = path
        self._chain = tuple(chain)
        self.left, self.right, self.middle, self.solid = [], [], [], []
        self.side_edges = []
        for item in chain:
            for border, dest in ((item.lane.left_border, self.left), (item.lane.right_border, self.right)):
                sections = list(_oriented_border(border, item.path))
                dest.extend(sections)
                if border.type.name == "MIDDLE_LINE":
                    self.middle.extend(sections)
                if border.type.name == "SOLID_LINE":
                    self.solid.extend((a, b) for a, b, _ in sections)
        self.evidence = {
            "source": "SDK current directed lane chain",
            "road_lane_ids": [[item.road.id, item.lane.id] for item in chain],
            "middle_segments": len(self.middle), "solid_segments": len(self.solid),
            "path_checks": 0, "line_safe_paths": 0,
        }

    def include_same_direction_side_edges(self, goal):
        """Retain nearby published roadside markings from the assigned roads."""
        edges = set()
        sources = set()
        for item in self._chain:
            start, end = item.path.pts[0], item.path.pts[-1]
            direction = math.atan2(end[1] - start[1], end[0] - start[0])
            for lane in item.road.lanes:
                points = _line_points(lane.path_points)
                if len(points) < 2:
                    continue
                a, b = points[0], points[-1]
                heading = math.atan2(b[1] - a[1], b[0] - a[0])
                if abs(wrap(heading - direction)) > math.radians(25):
                    continue
                for border in (lane.left_border, lane.right_border):
                    if border.type.name != "SIDE_LINE":
                        continue
                    vertices = _line_points(border.path_points)
                    for a, b in zip(vertices, vertices[1:]):
                        if min(math.dist(a, (goal.x, goal.y)), math.dist(b, (goal.x, goal.y))) <= 20.0:
                            edges.add(tuple(sorted((a, b))))
                            sources.add((item.road.id, lane.id))
        if not edges:
            raise ValueError("车位附近缺少可核验的同向道路边线")
        self.side_edges = sorted(edges)
        self.evidence.update(parking_side_segments=len(edges), parking_side_sources=sorted(sources))

    @classmethod
    def bind(cls, static, pose, goal, footprint):
        lanes = []
        for road in static.roads:
            if road.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
                continue
            for lane in road.lanes:
                points = _line_points(lane.path_points)
                if len(points) >= 2:
                    lanes.append(_Lane(road, lane, RoutePath(points)))
        matches = []
        for item in lanes:
            s, err, yaw = item.path.project(*pose[:2])
            if abs(err) <= item.lane.width / 2 and abs(wrap(yaw - pose[2])) < math.radians(25):
                matches.append((abs(err), -min(s, item.path.length - s), item))
        if not matches:
            raise ValueError("当前车辆四角未找到同向且有双侧边界的合法 SDK 车道")
        matches.sort(key=lambda row: row[:2])
        current = matches[0][2]
        if len(matches) >= 2 and abs(matches[0][0] - matches[1][0]) < 0.05:
            alternatives = matches[1][2]
            if not (cls.connects(current, alternatives) or cls.connects(alternatives, current)):
                raise ValueError("当前 SDK 同向车道不唯一")
            if cls.connects(current, alternatives):
                current = alternatives
        chain = [current]
        path = current.path
        head_s = path.project(*pose[:2])[0]
        for _ in range(4):
            if head_s >= footprint.length / 2 + 0.15:
                break
            previous = [item for item in lanes if item not in chain and cls.connects(item, chain[0])]
            if len(previous) != 1:
                break
            item = previous[0]
            chain.insert(0, item)
            end = -1 if math.dist(item.path.pts[-1], path.pts[0]) < 1e-4 else len(item.path.pts)
            path = RoutePath(item.path.pts[:end] + path.pts)
            head_s = path.project(*pose[:2])[0]
        desired = head_s + math.dist(pose[:2], (goal.x, goal.y)) + 10.0
        for _ in range(20):
            if path.length >= desired:
                break
            following = [item for item in lanes if item not in chain and cls.connects(chain[-1], item)]
            if len(following) != 1:
                raise ValueError("接近泊车区前 SDK 同向后继车道缺失或不唯一")
            item = following[0]
            if not (item.lane.left_border.path_points and item.lane.right_border.path_points):
                raise ValueError("SDK 后继车道缺少双侧边界")
            chain.append(item)
            start = 1 if math.dist(path.pts[-1], item.path.pts[0]) < 1e-4 else 0
            path = RoutePath(path.pts + item.path.pts[start:])
        closest_s, lateral, _ = path.project(goal.x, goal.y)
        if abs(lateral) > 12.0 or path.length - closest_s < 4.0:
            raise ValueError("已验证 SDK 车道链未覆盖泊车区前后的行驶范围")
        result = cls(path, chain)
        if not result.middle:
            raise ValueError("当前同向车道链没有可核验的对应中线")
        if not result.pose_safe(footprint.corners(*pose), footprint, pose, on_approach=True):
            raise ValueError("已验证 SDK 车道链未覆盖当前整车双侧边界")
        return result

    def pose_safe(self, corners, footprint, center, *, on_approach, margin=None):
        margin = self.runtime_margin if margin is None else margin
        borders = (self.left, self.right) if on_approach else (self.middle,)
        for border in borders:
            for corner in corners:
                clearance = _signed_clearance(corner, border)
                if clearance is None or clearance < margin:
                    return False
        bounds = math.hypot(footprint.length / 2 + margin, footprint.width / 2 + margin)
        for a, b in (*self.solid, *self.side_edges):
            if (min(a[0], b[0]) > center[0] + bounds or max(a[0], b[0]) < center[0] - bounds or
                    min(a[1], b[1]) > center[1] + bounds or max(a[1], b[1]) < center[1] - bounds):
                continue
            local_a, local_b = to_local(center, (a, b))
            if _segment_hits_box((*local_a, *local_b), footprint.length / 2 + margin,
                                 footprint.width / 2 + margin):
                return False
        return True

    def path_safe(self, segments, axle_body):
        self.evidence["path_checks"] += 1
        for _, _, (x, y, yaw) in iter_poses(segments, step=0.06):
            center = (x + axle_body.offset * math.cos(yaw), y + axle_body.offset * math.sin(yaw), yaw)
            if not self.pose_safe(axle_body.corners(x, y, yaw), axle_body, center,
                                  on_approach=False, margin=self.plan_margin):
                return False
        self.evidence["line_safe_paths"] += 1
        return True

    def stopping_envelope_safe(self, footprint, center, speed, direction, *, on_approach):
        x, y, yaw = center
        distance = abs(speed) * 0.16 + speed**2 / 4.0
        for share in (0.0, 0.34, 0.67, 1.0):
            d = share * distance * direction
            pose = x + d * math.cos(yaw), y + d * math.sin(yaw), yaw
            if not self.pose_safe(footprint.corners(*pose), footprint, pose, on_approach=on_approach):
                return False
        return True
