"""Opt-in training adapter. Combines the existing straight and reverse arcs.

Approach uses the published directed lane chain. Dashed lane dividers are
not road edges. Hard boundaries and the original parking slot remain intact.
"""
import math

from .parking_maneuver import CheckedLeadParking, _axle_pose
from .parking_marking import ParkingMarkingAudit, _line_points, _oriented_border
from .parking_plan import wrap
from .tasks import MarkingPastParkTask


class ParallelRoad(ParkingMarkingAudit):
    def __init__(self, path, chain):
        super().__init__(path, chain)
        self.middle, self.solid, outside = [], [], []
        for item in chain:
            a, b = item.path.pts[0], item.path.pts[-1]
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            before = len(self.middle), len(outside)
            for lane in item.road.lanes:
                points = _line_points(lane.path_points)
                if len(points) < 2:
                    continue
                a, b = points[0], points[-1]
                if abs(wrap(math.atan2(b[1]-a[1], b[0]-a[0]) - yaw)) > math.radians(10):
                    continue
                for border in (lane.left_border, lane.right_border):
                    kind = border.type.name
                    if kind == "SOLID_LINE":
                        vertices = _line_points(border.path_points)
                        self.solid.extend(zip(vertices, vertices[1:]))
                    elif kind in {"MIDDLE_LINE", "SIDE_LINE"}:
                        edge = self.middle if kind == "MIDDLE_LINE" else outside
                        edge.extend(_oriented_border(border, item.path))
                    elif kind != "DASH_LINE":
                        raise ValueError("平行泊车同向道路存在未分类边界")
            if len(self.middle) == before[0] or len(outside) == before[1]:
                raise ValueError("平行泊车同向道路缺中线或外侧边线")
        self.left, self.right = self.middle, outside
        self.evidence.update(middle_segments=len(self.middle), solid_segments=len(self.solid),
                             approach_scope="same-direction carriageway, hard boundaries retained")


class ParallelAdjustment(CheckedLeadParking):
    max_early_m = 13.0
    join_reverse_arcs = True
    max_lane_offset_m = .134
    adjustment_lengths_m = ((3.5, 1.85),)

    def checked_adjustment(self, pose, footprint, accepted):
        slot = self.slot
        yaw = slot.psi if abs(wrap(slot.psi - pose[2])) < math.pi/2 else wrap(slot.psi + math.pi)
        ux, uy = math.cos(yaw), math.sin(yaw)
        side = math.copysign(1.0, (pose[1]-slot.y)*ux - (pose[0]-slot.x)*uy)
        offset = min(self.max_lane_offset_m, (slot.width - footprint.width)/2 - .026)
        if offset <= 0 or abs(wrap(pose[2] - yaw)) > math.radians(3):
            return None
        # Entry point remains subject to the original slot and obstacle checks.
        final = _axle_pose((slot.x - side*uy*offset, slot.y + side*ux*offset, yaw),
                           self.axle_offset)
        for advance, forward_seat in self.adjustment_lengths_m:
            entry = (final[0] - ux * forward_seat, final[1] - uy * forward_seat, yaw)
            ahead = (pose[0] + advance * math.cos(pose[2]),
                     pose[1] + advance * math.sin(pose[2]), pose[2])
            lead = self.planner._straight_path(pose, ahead)
            adjust = self.planner._straight_path(entry, final)
            if not lead or not adjust:
                continue
            arcs = self.planner._solve_two_arc(ahead, entry, self.min_radius, "R", "R",
                                              accept=lambda path: accepted(lead + path + adjust))
            if arcs:
                return lead + arcs + adjust
        return None


class ParallelPastTask(MarkingPastParkTask):
    title = "平行泊车同向多段调整候选"
    scene_names = ("平行车道泊车", "平行泊车")

    def __init__(self, path, goal, sp, *, static=None):
        super().__init__(path, goal, sp, static=static)
        self.maneuver = ParallelAdjustment()

    def _bind_marking(self, pose, body):
        return ParallelRoad.bind(self.static, pose, self.goal, body)


class SlopeParallelPastTask(ParallelPastTask):
    title = "斜坡泊车同向多段调整候选"
    scene_names = ("斜坡泊车",)

    def __init__(self, path, goal, sp, *, static=None):
        super().__init__(path, goal, sp, static=static)
        # 155644: shorter alignment passed the unchanged full-length/sweep
        # checks in the recorded geometry. Recheck with each fresh P pose.
        self.maneuver.stop_past_m = 4.15
        # Reuse the measured P acknowledgment at direction changes. Keep
        # the separate slope throttle experiment disabled.
        self.maneuver.confirm_cusp_park = True
        # The uphill slot has more side-line clearance than the level slot.
        self.maneuver.max_lane_offset_m = .05
