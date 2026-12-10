"""Build a continuous L4 roundabout path from public directed-road geometry."""

from dataclasses import replace
from itertools import groupby
import math

from metacar import GearMode, VehicleControl
import numpy as np

from .continuous import _slice
from .continuous_recovery import ContinuousSkipRetryProbe
from .controller import VehicleState
from .geometry import RoutePath
from .l4_axle_geometry import AxleCenterPath, smooth_axle_link
from .l4_forward_envelope import ForwardEnvelope
from .l4_road_profile import L4RoadProfileDrive, LinkedRoadEnvelope, _repair_references, build_road_profile
from .park21_service import ContinuousForwardDrive
from .parking_maneuver import NON_SOLID
from .params import VEH_LEN, VEH_W
from .parking_plan import VehicleFootprint
from .tasks import TaskOutput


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
        candidate = smooth_axle_link(static, path, baseline, state, before[0], after[0])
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


def _mapped_roundabout_route(static, body, route, state):
    """Fit the axle across the mapped joins and keep the published hard boundaries."""
    guard = LinkedRoadEnvelope(static, body, route, state, alignment_overlap=True)
    route = _repair_references(route, state, guard)
    guard = LinkedRoadEnvelope(static, body, route, state, alignment_overlap=True)
    points, changes = [], []
    cursor = 0.
    for link, _, _, source, receiver in guard.connections:
        begin, end = (route.project(*xy)[0] for xy in (link.pts[0], link.pts[-1]))
        entry, exit_pose = (guard.route_pose(route, state, s) for s in (begin, end))
        start, finish = max(0., begin - 13.), min(route.length, end + 15.)
        local = RoutePath(_slice(route, start, finish))
        angle = abs(math.remainder(exit_pose.yaw - entry.yaw, 2. * math.pi))
        if angle < math.radians(16.) and guard.audit_route(local, state) is None:
            continue
        fit = smooth_axle_link(static, local, guard, state, begin - start, end - start,
                               alignment_overlap=True)
        if fit is None:
            continue
        shift, lo, hi, curve = fit
        if start + lo < cursor:
            raise ValueError("Overlapping axle fits at successive roundabout joins")
        points.extend([*_slice(route, cursor, start + lo), *curve.pts[1:-1]])
        cursor = start + hi
        changes.append({"source": source, "receiver": receiver, "route_deviation_m": round(shift, 3),
                        "entry_xy": curve.pts[0], "exit_xy": curve.pts[-1]})
    points.extend(_slice(route, cursor, route.length))
    return RoutePath(points), changes


def prepare_roundabout_profile(task, *, fit_mapped_turns=False):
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
        fit = _mapped_roundabout_route if fit_mapped_turns else _ring_route
        route, connectors = fit(task.static, body, route, state)
        profile = build_road_profile(task.static, body, route, state, task.sp, straight_ceiling=7.2,
                                     body_reference=AxleCenterPath, alignment_overlap=True, limit_short_links=False)
    except ValueError as error:
        return str(error)
    profile.evidence["roundabout_connectors"] = connectors
    if fit_mapped_turns:
        profile.evidence["rear_axle_links"] = [
            {"source": link["source"], "target": link["receiver"],
             "steering_start_m": round(max(0., profile.path.project(*link["entry_xy"])[0] - 3.5), 3),
             "steering_end_m": round(min(profile.path.length, profile.path.project(*link["exit_xy"])[0] + 2.), 3)}
            for link in connectors]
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
        self.join_clear_since = {}
        self.recently_occupied_joins = set()
        self.coast_brief_backlog = True
        self.connector_drive = None
        self.connector_stall_since = None
        self.connector_pedal = 0.
        self.connector_previous_accel = 0.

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
        nearby = [item for item in self.joins if item[0] - 30. <= st.s <= item[1] + 5.]
        if output.note.startswith("Road telemetry age"):
            for item in nearby:
                self.join_clear_since.pop(item[0], None)
            return output
        conflicts = {}
        for item in nearby:
            begin = item[0]
            conflict = self._yield_conflict(msg, st, item)
            if conflict is None:
                clear_since = self.join_clear_since.setdefault(begin, st.sim_t)
                if st.sim_t - clear_since >= .35:
                    self.recently_occupied_joins.discard(begin)
            else:
                conflicts[begin] = conflict
                self.join_clear_since.pop(begin, None)
                self.recently_occupied_joins.add(begin)
        join = next((item for item in nearby if item[0] - 16. <= st.s), None)
        if join is None:
            self.connector_drive = None
            self.connector_stall_since = None
            self.connector_pedal = 0.
            return output
        conflict = conflicts.get(join[0])
        if conflict is not None:
            self.connector_stall_since = None
            self.connector_pedal = 0.
            self.profile.evidence["last_roundabout_conflict"] = {**conflict, "sim_t": st.sim_t}
        first_entry = join is self.joins[0] and st.s < join[0]
        proven_clear = st.sim_t - self.join_clear_since.get(join[0], math.inf) >= .35
        if conflict is None and join[0] not in self.recently_occupied_joins and (not first_entry or proven_clear):
            if .35 <= output.v_target <= 1.55:
                if self.connector_drive is None:
                    self.connector_drive = ContinuousForwardDrive()
                throttle, brake = self.connector_drive.step(st, msg.main_vehicle, dt, output.v_target)
                output.vc.brake = max(output.vc.brake, brake)
                output.vc.throttle = throttle if output.vc.brake == 0. else 0.
                rising = st.a + 2.8 * max(0., st.a - self.connector_previous_accel)
                self._meter_connector_departure(msg, st, dt, output)
                if self.power.gear2_confirmed and not output.vc.brake and msg.main_vehicle.brake < .009:
                    cap = self.power.metered_restart(st, msg.main_vehicle, output.v_target, output.vc.steering, 0., dt)
                    if st.a < .85 and rising < 1.25:
                        output.vc.throttle = max(output.vc.throttle, cap)
                else:
                    self.power.restart_pedal = 0.
            else:
                self.connector_drive = None
            return output
        room = join[0] - st.s - self.profile.guard.body.length / 2. - .45
        if room > .70 * max(0., st.v) + st.v**2 / 2.4 + 1.5:
            return output
        control = VehicleControl(gear=msg.main_vehicle.gear, brake=max(.065, output.vc.brake), steering=output.vc.steering)
        return TaskOutput(control, note="Yielding before a roundabout connection until the traffic window is clear")

    def _meter_connector_departure(self, msg, st, dt, output):
        car = msg.main_vehicle
        rising_accel = st.a + 2.8 * max(0., st.a - self.connector_previous_accel)
        self.connector_previous_accel = st.a
        if (st.v >= .45 or car.gear != GearMode.DRIVE or car.brake >= .009 or output.vc.brake > 0.):
            self.connector_stall_since = None
            self.connector_pedal = 0.
            return
        steering_limit = min(1., .26 + 2.2 * max(0., st.v))
        steering = max(-steering_limit, min(steering_limit, output.vc.steering))
        max_change = 2.5 * dt
        steering = car.steering + max(-max_change, min(max_change, steering - car.steering))
        output.vc.steering = self.last_steering = self.pp2.prev_steer = steering
        if st.a > .85 or rising_accel > 1.25:
            self.connector_stall_since = None
            self.connector_pedal = 0.
            output.vc.throttle = 0.
            return
        if car.throttle >= .007 and abs(st.a) <= .25 and st.v < .25:
            if self.connector_stall_since is None:
                self.connector_stall_since = st.sim_t
            elif st.sim_t - self.connector_stall_since >= .35:
                self.connector_pedal = min(.024, max(output.vc.throttle, self.connector_pedal) + .010 * min(dt, .055))
                output.vc.throttle = self.connector_pedal
                self.profile.evidence.setdefault("connector_breakaway", {"sim_t": st.sim_t, "s_m": st.s})
        else:
            self.connector_stall_since = None
            self.connector_pedal = 0.
