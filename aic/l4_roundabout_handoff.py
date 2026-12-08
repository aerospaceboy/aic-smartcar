"""Build a continuous L4 roundabout path from public directed-road geometry."""

from dataclasses import replace
from itertools import groupby, product
import math

from metacar import GearMode, VehicleControl
import numpy as np
from scipy.interpolate import BPoly

from .continuous import _angle_difference, _slice
from .continuous_recovery import ContinuousSkipRetryProbe
from .controller import VehicleState
from .geometry import RoutePath
from .l4_forward_envelope import ForwardEnvelope
from .l4_road_profile import L4RoadProfileDrive, LinkedRoadEnvelope, build_road_profile
from .park21_service import ContinuousForwardDrive
from .parking_maneuver import NON_SOLID
from .params import VEH_LEN, VEH_W
from .parking_plan import VehicleFootprint
from .tasks import TaskOutput


_AXLE_OFFSET_M = 1.44


class _AxleCenterPath(RoutePath):
    """Give the center trajectory a physically consistent vehicle orientation."""

    def __init__(self, points):
        super().__init__(points)
        self.stations = np.asarray(self.cum)
        xy = np.asarray(self.pts)
        headings = np.unwrap(np.arctan2(np.gradient(xy[:, 1]), np.gradient(xy[:, 0])))
        self.yaw = headings.copy()
        for i, step in enumerate(np.diff(self.stations), 1):
            tangent = (headings[i - 1] + headings[i]) / 2.
            previous = self.yaw[i - 1]
            midpoint = previous + .5 * step * math.sin(tangent - previous) / _AXLE_OFFSET_M
            self.yaw[i] = previous + step * math.sin(tangent - midpoint) / _AXLE_OFFSET_M
        self.curvature = np.tan(headings - self.yaw) / _AXLE_OFFSET_M
        self.rear = xy - _AXLE_OFFSET_M * np.column_stack((np.cos(self.yaw), np.sin(self.yaw)))

    def vehicle_heading_at(self, station):
        return float(np.interp(station, self.stations, self.yaw))

    def rear_axle_steering(self, st):
        heading = self.vehicle_heading_at(st.s)
        reference_x, reference_y = (float(np.interp(st.s, self.stations, self.rear[:, column])) for column in (0, 1))
        dx = st.x - _AXLE_OFFSET_M * math.cos(st.yaw) - reference_x
        dy = st.y - _AXLE_OFFSET_M * math.sin(st.yaw) - reference_y
        lateral = dy * math.cos(heading) - dx * math.sin(heading)
        error = _angle_difference(heading, st.yaw) - math.atan2(lateral, 1.35)
        curvature = float(np.interp(st.s + .25, self.stations, self.curvature))
        return max(-1., min(1., -(curvature + error / 1.45) / .25))


def _smooth_link(static, path, guard, state, begin, end):
    solutions = []
    lengths = product((1., 1.8, 2.8, 4.), (3.6, 5.), (1.30, 1.0, .75), (.80, 1.15, 1.48))
    for lead, tail, start_gain, finish_gain in lengths:
        lo, hi = begin - lead, end + tail
        if lo <= 0. or hi >= path.length:
            continue
        start, finish = (guard.route_pose(path, state, s) for s in (lo, hi))
        first, last = (np.array((math.cos(p.yaw), math.sin(p.yaw))) for p in (start, finish))
        a = np.array((start.x, start.y)) - _AXLE_OFFSET_M * first
        b = np.array((finish.x, finish.y)) - _AXLE_OFFSET_M * last
        chord = float(np.linalg.norm(b - a))
        curve = BPoly.from_derivatives([0., 1.], [[a, chord * start_gain * first, np.zeros(2)],
                                                [b, chord * finish_gain * last, np.zeros(2)]])
        t = np.linspace(0., 1., math.ceil((hi - lo) / .13) + 1)
        velocity, acceleration = curve.derivative(1)(t), curve.derivative(2)(t)
        speed = np.linalg.norm(velocity, axis=1)
        if np.min(speed) < 1.:
            continue
        curvature = (velocity[:, 0] * acceleration[:, 1] - velocity[:, 1] * acceleration[:, 0]) / speed**3
        peak = float(np.max(np.abs(curvature)))
        if peak > .20:
            continue
        centers = curve(t) + _AXLE_OFFSET_M * velocity / speed[:, None]
        shift = max(abs(path.project(*point)[1]) for point in centers)
        if shift > 1.8:
            continue
        poses = [replace(state, x=x, y=y, yaw=math.atan2(dy, dx))
                 for (x, y), (dx, dy) in zip(centers, velocity)]
        if all(guard._clear_lines(pose, guard.line_car) for pose in poses):
            solutions.append((peak, shift, lo, hi, centers.tolist(), poses))

    best = None
    for peak, shift, lo, hi, centers, poses in sorted(solutions, key=lambda item: item[:2]):
        local = RoutePath([*_slice(path, max(0., lo - 5.), lo), *centers[1:-1],
                           *_slice(path, hi, min(path.length, hi + 5.))])
        checked = LinkedRoadEnvelope(static, guard.body, local, state)
        if all(checked.legal_footprint(pose) for pose in poses):
            slow_refusals = sum(not checked.straight_sweep_clear(pose, .20) for pose in poses[::4])
            fast_refusals = sum(not checked.straight_sweep_clear(pose, .52) for pose in poses[::4])
            merit = slow_refusals, fast_refusals, peak, shift
            if best is None or merit < best[0]:
                best = merit, (shift, lo, hi, RoutePath(centers))
            if not slow_refusals and not fast_refusals:
                break
    return None if best is None else best[1]


def _ring_route(static, body, path, state):
    baseline = ForwardEnvelope(static, body)
    linked = LinkedRoadEnvelope(static, body, path, state)
    roads = {road.id: road for road in static.roads}
    stations = np.linspace(0., path.length, math.ceil(path.length / .25) + 1)
    poses = [(s, baseline.route_pose(path, state, s)) for s in stations]
    groups = [list(group) for _, group in groupby(poses, key=lambda item: baseline.lane_at(item[1]))]
    cursor = 0.
    points, changes = [], []
    for incoming, gap, outgoing in zip(groups, groups[1:], groups[2:]):
        before, after = incoming[-1], outgoing[0]
        source, target = baseline.lane_at(before[1]), baseline.lane_at(after[1])
        if (baseline.lane_at(gap[0][1]) is not None or source is None or target is None
                or source[0] == target[0] or all(linked.legal_footprint(pose) for _, pose in gap)):
            continue
        if (target[0] not in roads[source[0]].successor_ids or source[0] not in roads[target[0]].predecessor_ids
                or after[0] - before[0] > 18.):
            raise ValueError("Roundabout connector lacks reciprocal public road geometry")
        candidate = _smooth_link(static, path, baseline, state, before[0], after[0])
        if candidate is None or candidate[1] < cursor:
            raise ValueError("No smooth roundabout connector passed the hard-line sweep")
        shift, lo, hi, curve = candidate
        points.extend([*_slice(path, cursor, lo), *curve.pts[1:-1]])
        changes.append({"source": source, "receiver": target, "start_m": round(float(lo), 3), "end_m": round(float(hi), 3),
                        "route_deviation_m": round(shift, 3)})
        cursor = hi
    points.extend(_slice(path, cursor, path.length))
    checked = RoutePath(points)
    if LinkedRoadEnvelope(static, body, checked, state).audit_route(checked, state) is not None:
        raise ValueError("Roundabout center path failed the full-vehicle road coverage check")
    return checked, changes


def prepare_roundabout_profile(task):
    ring = next((element for element in task.elements if element.name == "环岛驶入、驶出"), None)
    section = ContinuousSkipRetryProbe._locate_route(task.sections, ring) if ring is not None else None
    if section is None:
        return "Roundabout checkpoints do not define a unique public section"
    _, path, lo, hi = section
    state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
    body = VehicleFootprint(VEH_LEN, VEH_W)
    # Preserve the short, directed overlap needed when the preceding bend ends
    # before the SDK spawn point and the vehicle brakes in the new element.
    route = RoutePath(_slice(path, max(0., lo - 3.0), hi))
    try:
        route, connectors = _ring_route(task.static, body, route, state)
        profile = build_road_profile(task.static, body, route, state, task.sp, straight_ceiling=5.3,
                                     curved_link_speed=1.15, body_reference=_AxleCenterPath)
    except ValueError as error:
        return str(error)
    profile.evidence["roundabout_connectors"] = connectors
    return profile


class L4RoundaboutDrive(L4RoadProfileDrive):
    """Yield on the approach to each join while the common rollout checks stopping room."""

    def __init__(self, profile, goal, params):
        super().__init__(profile, goal, replace(params, v_cruise=profile.straight_ceiling, k_steer=6.0))
        self.joins = []
        for connection, _, _, source, target in profile.guard.connections:
            begin, end = (profile.path.project(*point)[0] for point in (connection.pts[0], connection.pts[-1]))
            conflict_path = RoutePath(_slice(profile.path, begin, min(profile.path.length, end + 6.)))
            self.joins.append((begin, end, conflict_path, source, target))
        self.clear_since = None
        self.active_join = None
        self.connector_drive = None

    def _yield_conflict(self, msg, st, join):
        begin, end, conflict_path, _, _ = join
        horizon = min(18., 1.5 + (max(0., end - st.s) + self.profile.guard.body.length) / 2.)
        for obj in msg.obstacles:
            if obj.type in NON_SOLID:
                continue
            values = (obj.pos_x, obj.pos_y, obj.vel_x, obj.vel_y, obj.length, obj.width)
            if not all(map(math.isfinite, values)) or min(obj.length, obj.width) <= 0.:
                return {"id": obj.id, "reason": "invalid_public_obstacle_geometry"}
            x, y, vx, vy, length, width = values
            object_radius = math.hypot(length, width) / 2.
            ego_radius = math.hypot(self.profile.guard.body.length, self.profile.guard.body.width) / 2.
            if math.hypot(x - st.x, y - st.y) > 30. + horizon * math.hypot(vx, vy):
                continue
            for t in np.linspace(0., horizon, math.ceil(horizon / .25) + 1):
                point = (x + vx * t, y + vy * t)
                station = conflict_path.project(*point)[0]
                gap = math.dist(point, conflict_path.point_at(station))
                if gap < ego_radius + object_radius + .6 + min(2., t * .20):
                    return {"id": obj.id, "reason": "occupied_roundabout_yield_window", "arrival_s": round(float(t), 3),
                            "gap_m": round(gap, 3), "join_m": round(begin, 3)}
        return None

    def step(self, msg, st, dt):
        output = super().step(msg, st, dt)
        join = next((item for item in self.joins if item[0] - 16. <= st.s <= item[1] + 5.), None)
        if join is None:
            self.active_join = self.clear_since = None
            self.connector_drive = None
            return output
        if self.active_join != join[0]:
            self.active_join, self.clear_since = join[0], None
        conflict = self._yield_conflict(msg, st, join)
        if conflict is not None:
            self.clear_since = None
            self.profile.evidence["last_roundabout_conflict"] = {**conflict, "sim_t": st.sim_t}
        elif output.note.startswith("Road telemetry age"):
            self.clear_since = None
            return output
        elif self.clear_since is None:
            self.clear_since = st.sim_t
        if self.clear_since is not None and st.sim_t - self.clear_since >= .35:
            if .35 <= output.v_target <= 1.55:
                if self.connector_drive is None:
                    self.connector_drive = ContinuousForwardDrive()
                throttle, brake = self.connector_drive.step(st, msg.main_vehicle, dt, output.v_target)
                output.vc.brake = max(output.vc.brake, brake)
                output.vc.throttle = throttle if output.vc.brake == 0. else 0.
            else:
                self.connector_drive = None
            return output
        room = join[0] - st.s - self.profile.guard.body.length / 2. - .45
        if room > .70 * max(0., st.v) + st.v**2 / 2.4 + 1.5:
            return output
        control = VehicleControl(gear=msg.main_vehicle.gear, brake=max(.065, output.vc.brake), steering=output.vc.steering)
        return TaskOutput(control, note="Yielding before a roundabout connection until the traffic window is clear")
