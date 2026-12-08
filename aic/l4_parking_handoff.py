"""A checked transfer from the slot lane to a parallel parking approach."""

import math

from metacar import GearMode, VehicleControl
import numpy as np
from scipy.interpolate import CubicHermiteSpline

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .l4_forward_envelope import MarkedLaneChangeEnvelope
from .park21_service import ContinuousForwardDrive
from .park22_service import SmoothParallelManeuver
from .parking_marking import _connected
from .parking_maneuver import obstacle_shapes
from .parking_parallel import ParallelPastTask, ParallelRoad
from .parking_plan import to_local
from .path_tools import PathTools
from .tasks import TaskOutput


def _directed_gap(a, b, c, d):
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    following = math.atan2(d[1] - c[1], d[0] - c[0])
    dx, dy = c[0] - b[0], c[1] - b[1]
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    across = dy * math.cos(yaw) - dx * math.sin(yaw)
    return (-.05 <= along <= 3.5 and abs(across) <= .25
            and abs(_angle_difference(yaw, following)) <= math.radians(15))


class _ConnectedParallelRoad(ParallelRoad):
    @staticmethod
    def connects(current, candidate):
        if _connected(current, candidate):
            return True
        linked = (candidate.road.id in current.road.successor_ids
                  or current.road.id in candidate.road.predecessor_ids)
        return linked and _directed_gap(*current.path.pts[-2:], *candidate.path.pts[:2])

    def __init__(self, path, chain):
        super().__init__(path, chain)
        # Continue each outer safety boundary across a verified short collinear seam.
        for border in (self.left, self.right):
            additions = []
            for a, b, inward in border:
                if any(math.dist(b, c) <= .05 for c, _, _ in border):
                    continue
                for c, d, other_inward in border:
                    dist = math.dist(b, c)
                    if dist > .05 and inward * other_inward > 0 and _directed_gap(a, b, c, d):
                        additions.append((b, c, math.copysign(1. / dist, inward)))
            border.extend(additions)


class _L4ParkingManeuver(SmoothParallelManeuver):
    adjustment_depths = (1.85, 1.60, 1.40, 1.20)
    # The simulator ended the first 1160-point run with the body 4 cm
    # outside the local slot margin. Retain more room for tracking error.
    max_lane_offset_m = .06


class L4ParallelHandoff(ParallelPastTask):
    def __init__(self, path, goal, sp, *, static, active_element, guard, msg, st, source):
        super().__init__(path, goal, sp, static=static)
        self.active_element = active_element
        self.maneuver = _L4ParkingManeuver()
        self.forward = ContinuousForwardDrive()
        (self.entry_path, self.entry_stop_path, self.entry_lane, self.entry_left,
         self.entry_guard, self.entry_target) = self._build_entry(guard, msg, st, source)
        self.entry_tools = PathTools(self.entry_stop_path, sp.smooth_window)
        self.entry_active = True
        self.maneuver.acceptance["entry_plan"] = {
            "source": source, "approach_lane": self.entry_lane, "length_m": self.entry_path.length,
            "route_xy": self.entry_path.pts,
            "forward_check_m": self.entry_stop_path.length - self.entry_path.length,
        }

    def _bind_marking(self, pose, body):
        return _ConnectedParallelRoad.bind(self.static, pose, self.goal, body)

    def _build_entry(self, guard, msg, st, source):
        road = next(road for road in self.static.roads if road.id == source[0])
        lane = next(lane for lane in road.lanes if lane.id == source[1])
        origin = RoutePath.from_route(lane.path_points)
        station, _, yaw = origin.project(st.x, st.y)
        ahead = np.array([math.cos(yaw), math.sin(yaw)])
        left = np.array([-ahead[1], ahead[0]])
        start = np.array([st.x, st.y])
        lane_offset = float((np.array(origin.point_at(station)) - start) @ left)
        slot_offset = float((np.array([self.goal.x, self.goal.y]) - start) @ left) - lane_offset
        if abs(slot_offset) > lane.width / 2:
            raise ValueError("公开车位不在当前车道的延伸范围内")
        neighbors = [(lane.left_lane_id, lane.left_border, True), (lane.right_lane_id, lane.right_border, False)]
        obstacles = obstacle_shapes(msg, (st.x, st.y, st.yaw))
        for lane_id, boundary, left_signal in neighbors:
            if boundary.type.name != "DASH_LINE":
                continue
            adjoining = next((item for item in road.lanes if item.id == lane_id), None)
            if adjoining is None:
                continue
            lane_guard = MarkedLaneChangeEnvelope(self.static, guard.body, source, (road.id, lane_id))
            if lane_guard.dividers is None:
                continue
            receiving = RoutePath.from_route(adjoining.path_points)
            s, _, direction = receiving.project(st.x, st.y)
            if abs(_angle_difference(direction, yaw)) > math.radians(6):
                continue
            lateral = float((np.array(receiving.point_at(s)) - start) @ left)
            limit = min(32.0, origin.length - station - 4.0)
            for straight in (8.0, 10.0, 6.0):
                if limit < straight + 16.0:
                    continue
                curve = CubicHermiteSpline([0., straight, limit], [0., lane_offset, lateral],
                                          [math.tan(_angle_difference(st.yaw, yaw)), 0., 0.])
                places = np.linspace(0., limit, math.ceil(limit / .20) + 1)
                xy = start + places[:, None] * ahead + curve(places)[:, None] * left
                candidate = RoutePath(xy.tolist())
                if lane_guard.audit_route(candidate, st) is not None:
                    continue
                poses = [guard.route_pose(candidate, st, s) for s in candidate.cum]
                if any(guard.body.aabb_overlap(to_local((pose.x, pose.y, pose.yaw), obj)) < .40
                       for pose in poses for obj in obstacles):
                    continue
                end = poses[-1]
                try:
                    marking = self._bind_marking((end.x, end.y, end.yaw), guard.body)
                except ValueError:
                    continue
                if marking.evidence["road_lane_ids"][0] == [road.id, lane_id]:
                    receiving_s = marking.path.project(end.x, end.y)[0]
                    tail = min(marking.path.length, receiving_s + 7.0)
                    if tail - receiving_s < 6.0:
                        continue
                    extension = _slice(marking.path, receiving_s + .25, tail)
                    if lane_guard.audit_route(RoutePath([candidate.pts[-1], *extension]), st) is not None:
                        continue
                    stop_path = RoutePath([*candidate.pts, *extension])
                    return candidate, stop_path, (road.id, lane_id), left_signal, lane_guard, receiving
        raise ValueError("没有通过扫掠检查的相邻泊车接近车道")

    def approaching_receiving_lane(self, st):
        station = self.entry_path.project(st.x, st.y)[0]
        horizon = 3.0 * max(.35, st.v) + self.entry_guard.body.length / 2
        future = self.entry_path.point_at(station + horizon)
        offset = abs(self.entry_target.project(*future)[1])
        return offset <= self.entry_guard.body.width / 2 + 2.2

    def step(self, msg, st, dt):
        if self.entry_active:
            s, error, heading = self.entry_stop_path.project(st.x, st.y)
            self.entry_active = (s < self.entry_path.length - .60 or abs(error) > .40
                                 or abs(_angle_difference(st.yaw, heading)) > math.radians(8))
            if self.entry_active:
                if s > self.entry_path.length + 2.8:
                    self.maneuver.acceptance.setdefault("transfer_alignment_stop", {
                        "sim_t": st.sim_t, "error_m": error, "heading_error_rad": _angle_difference(st.yaw, heading),
                    })
                    control = VehicleControl(gear=GearMode.DRIVE, brake=.08, steering=self.pp2.prev_steer)
                    return TaskOutput(control, note="Parking transfer could not align within the checked distance",
                                      failure="Parking transfer alignment unverified" if abs(st.v) < .10 else "")
                target = min(1.60, .95 + .16 * max(0., self.entry_path.length - s))
                throttle, brake = self.forward.step(st, msg.main_vehicle, dt, target)
                steering = self.pp2.steering(self.entry_stop_path, self.entry_tools, s, st.v, st.yaw, dt, st.x, st.y)
                control = VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steering,
                                         left_blinker_on=self.entry_left, right_blinker_on=not self.entry_left)
                return TaskOutput(control, v_target=target, note="Checked transfer to the parallel parking approach lane")
            self.forward = ContinuousForwardDrive()
            self.maneuver.acceptance["entry_completed"] = {"xy_m": [st.x, st.y], "sim_t": st.sim_t}
        output = super().step(msg, st, dt)
        if output.note == "park SDK lane-center approach" and not output.failure:
            target = min(1.30, output.v_target)
            output.vc.throttle, output.vc.brake = self.forward.step(st, msg.main_vehicle, dt, target)
            output.v_target = target
        return output
