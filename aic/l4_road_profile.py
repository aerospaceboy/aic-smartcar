"""Route geometry and two-regime speed planning for later L4 roads."""

from dataclasses import replace
import math
import time
from types import SimpleNamespace

from metacar import GearMode, VehicleControl
import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter1d

from .continuous import _Path, _angle_difference, _slice
from .continuous_recovery import ContinuousSkipRetryProbe
from .controller import VehicleState
from .high_speed_cruise import ContinuousEchoFreshness, RouteTwoRegimeDriver
from .l4_axle_geometry import AxleCenterPath, smooth_axle_link
from .l4_clean_turn_trial import FrameBacklog
from .l4_forward_envelope import ForwardEnvelope, LINE_MARGIN_M
from .l4_turn_profile import L4TurnProfile
from .parking_plan import VehicleFootprint
from .params import VEH_LEN, VEH_W
from .path_tools import AdaptivePurePursuit, PathTools
from .tasks import TaskOutput, TurnTask


PROFILED_ROADS = frozenset({"匝道行驶", "辅路驶入、驶出"})


class LinkedRoadEnvelope(ForwardEnvelope):
    """Check the published route between explicit directed road links."""

    def __init__(self, static, body, path, state, *, alignment_overlap=False):
        super().__init__(static, body)
        self.connections = []
        self.link_coverage = []
        roads = {road.id: road for road in static.roads}
        widths = {(road, lane): half for road, lane, half, _, _ in self.lanes}
        stations = np.linspace(0., path.length, math.ceil(path.length / .25) + 1)
        poses = [self.route_pose(path, state, s) for s in stations]
        lanes = [ForwardEnvelope.lane_at(self, pose) for pose in poses]
        present = np.array([lane is not None for lane in lanes])
        gaps = zip(np.flatnonzero(~present & np.r_[True, present[:-1]]),
                   np.flatnonzero(~present & np.r_[present[1:], True]))
        for start, end in gaps:
            if start == 0 or end + 1 >= len(lanes) or stations[end] - stations[start] > 34.0:
                continue
            source, target = lanes[start - 1], lanes[end + 1]
            a, b = roads[source[0]], roads[target[0]]
            if a.id == b.id or b.id not in a.successor_ids or a.id not in b.predecessor_ids:
                continue
            if not all(self._clear_lines(pose, self.line_car) for pose in poses[start - 1:end + 2]):
                continue
            overlap = _Path(_slice(path, stations[start - 1], stations[end + 1]))
            bounds = (min(p[0] for p in overlap.pts), max(p[0] for p in overlap.pts),
                      min(p[1] for p in overlap.pts), max(p[1] for p in overlap.pts))
            width = min(widths[source], widths[target])
            self.connections.append((overlap, width, bounds, source, target))
            if not alignment_overlap:
                self.link_coverage.append((overlap, width, bounds, overlap.length / 2., source, target))
                continue
            # A turning chassis can reach the end of the gap before it aligns
            # with the receiving lane. Check the adjacent route samples on
            # both sides where the same lane and hard-line clearance hold.
            first, last = start - 1, end + 1
            while (first > 0 and lanes[first - 1] == source
                   and stations[start - 1] - stations[first - 1] <= body.length / 2.
                   and self._clear_lines(poses[first - 1], self.line_car)):
                first -= 1
            while (last + 1 < len(lanes) and lanes[last + 1] == target
                   and stations[last + 1] - stations[end + 1] <= body.length / 2.
                   and self._clear_lines(poses[last + 1], self.line_car)):
                last += 1
            coverage = _Path(_slice(path, stations[first], stations[last]))
            bounds = (min(p[0] for p in coverage.pts), max(p[0] for p in coverage.pts),
                      min(p[1] for p in coverage.pts), max(p[1] for p in coverage.pts))
            split = coverage.project(*overlap.point_at(overlap.length / 2.))[0]
            self.link_coverage.append((coverage, width, bounds, split, source, target))

    def lane_at(self, st, candidates=None):
        lane = super().lane_at(st, candidates)
        if lane is not None:
            return lane
        for path, width, (x0, x1, y0, y1), split, source, target in self.link_coverage:
            if not (x0 - width <= st.x <= x1 + width and y0 - width <= st.y <= y1 + width):
                continue
            station, offset, yaw = path.project(st.x, st.y)
            error = _angle_difference(st.yaw, yaw)
            extent = (self.body.width * abs(math.cos(error)) + self.body.length * abs(math.sin(error))) / 2
            if 0. < station < path.length and abs(error) <= math.radians(18) and abs(offset) + extent + LINE_MARGIN_M <= width:
                return source if station < split else target
        return None


def _repair_references(route, state, guard):
    """Blend a locally unsafe reference toward the actual mapped lane center."""
    station = np.linspace(0., route.length, math.ceil(route.length / .25) + 1)
    step = float(station[1] - station[0])
    geometry = {(road, lane): path for road, lane, _, path, _ in guard.lanes}
    poses = [guard.route_pose(route, state, s) for s in station]
    lanes = [ForwardEnvelope.lane_at(guard, pose) for pose in poses]
    bad = [lane is not None and not guard.legal_footprint(pose) for pose, lane in zip(poses, lanes)]
    if not any(bad):
        return route
    distance = distance_transform_edt(~np.asarray(bad)) * step
    corrected = []
    for pose, lane, d in zip(poses, lanes, distance):
        reference = geometry.get(lane)
        xy = np.array([pose.x, pose.y])
        if d < 6.0 and reference is not None:
            s, _, yaw = reference.project(*xy)
            center = np.array(reference.point_at(s))
            right = np.array([-math.sin(yaw), math.cos(yaw)])
            shift = float(np.clip((center - xy) @ right, -1.4, 1.4))
            blend = .5 + .5 * math.cos(math.pi * d / 6.)
            xy += blend * shift * right
        corrected.append(xy)
    base = np.array([(p.x, p.y) for p in poses])
    offsets = gaussian_filter1d(np.array(corrected) - base, 1.0 / step, axis=0, mode="nearest")
    weight = np.minimum.reduce((station / 5., (route.length - station) / 5., np.ones(len(station))))
    return _Path((base + offsets * weight[:, None]).tolist())


def _tracking_room(path, guard, state, lo, hi):
    for station in np.linspace(lo, hi, math.ceil((hi - lo) / .20) + 1):
        center = guard.route_pose(path, state, station)
        nx, ny = -math.sin(center.yaw), math.cos(center.yaw)
        for lateral in (0., -.12, .12):
            for rotation in (0., -.055, .055):
                pose = replace(center, x=center.x + lateral * nx, y=center.y + lateral * ny,
                               yaw=center.yaw + rotation)
                if not guard.legal_footprint(pose):
                    return False
    return True


def _align_tight_link(path, link, state, guard, smooth_window):
    begin, end = (path.project(*point)[0] for point in (link.pts[0], link.pts[-1]))
    if begin >= end or _tracking_room(path, guard, state, begin - 4., end + 4.):
        return path, None
    first, last = link.pts[0], link.pts[-1]
    heading = math.atan2(last[1] - first[1], last[0] - first[0])
    stations = np.asarray(path.cum)
    best = None
    for padding in (3.5, 5.5, 7.0, 8.5):
        lo, hi = begin - padding, end + padding
        if lo <= 1. or hi >= path.length - 1.:
            continue
        a, b = guard.route_pose(path, state, lo), guard.route_pose(path, state, hi)
        for anchors in ((.25, .75), (.50,)):
            knots = [lo, *[begin + part * (end - begin) for part in anchors], hi]
            points = [(a.x, a.y), *[link.point_at(part * link.length) for part in anchors], (b.x, b.y)]
            directions = [(math.cos(yaw), math.sin(yaw)) for yaw in (a.yaw, *[heading for _ in anchors], b.yaw)]
            sample = (stations > lo) & (stations < hi)
            xy = np.asarray(path.pts).copy()
            xy[sample] = CubicHermiteSpline(knots, points, directions)(stations[sample])
            shift = float(np.max(np.linalg.norm(xy[sample] - np.asarray(path.pts)[sample], axis=1)))
            if shift > .55:
                continue
            candidate = _Path(xy.tolist())
            start, finish = (candidate.project(*point)[0] for point in ((a.x, a.y), (b.x, b.y)))
            if not _tracking_room(candidate, guard, state, start, finish):
                continue
            geometry = PathTools(candidate, smooth_window)
            curvature = geometry.max_curvature_ahead(start, finish - start)
            if best is None or (curvature, shift) < best[0]:
                best = (curvature, shift), candidate, {
                    "start_m": round(start, 3), "end_m": round(finish, 3),
                    "offset_m": round(shift, 3), "curvature": round(curvature, 4),
                }
    return (path, None) if best is None else best[1:]


def _side_road_body_reference(static, profile, state, alignments):
    body = profile.guard.body
    baseline = ForwardEnvelope(static, body)
    path, regions = profile.path, []
    for connection, _, _, source, target in profile.guard.connections:
        if not any(row["source"] == source and row["target"] == target for row in alignments):
            continue
        lo, hi = (path.project(*point)[0] for point in (connection.pts[0], connection.pts[-1]))
        fit = smooth_axle_link(static, path, baseline, state, lo, hi)
        if fit is None:
            continue
        shift, start, finish, curve = fit
        path = _Path([*_slice(path, 0., start), *curve.pts[1:-1], *_slice(path, finish, path.length)])
        regions.append((curve.pts[0], curve.pts[-1]))
        profile.evidence.setdefault("rear_axle_links", []).append({
            "source": source, "target": target, "maximum_offset_m": round(shift, 3),
        })
    if not regions:
        return None
    guard = LinkedRoadEnvelope(static, body, path, state)
    station = np.linspace(0., path.length, len(profile.station))
    center = AxleCenterPath([path.point_at(s) for s in station])
    if guard.audit_route(center, state) is not None:
        profile.evidence.pop("rear_axle_links", None)
        return None
    for record, (first, last) in zip(profile.evidence["rear_axle_links"], regions):
        record.update(steering_start_m=round(center.project(*first)[0] - 3.5, 3),
                      steering_end_m=round(center.project(*last)[0] + 2., 3))
    return center, guard, station


def build_road_profile(static, body, route, state, params, *, straight_ceiling=9.0, curved_link_speed=None,
                       body_reference=None, side_link_geometry=False, alignment_overlap=False,
                       gentle_ceiling=8.20, open_link_speed=None, first_curve_approach_speed=None):
    guard = LinkedRoadEnvelope(static, body, route, state)
    adjusted = _repair_references(route, state, guard)
    guard = LinkedRoadEnvelope(static, body, adjusted, state, alignment_overlap=alignment_overlap)
    profile = L4TurnProfile((0, adjusted, 0., adjusted.length), state, guard, params, lambda _: 4.8,
                            straight_ceiling=straight_ceiling, high_speed_route=True, gentle_ceiling=gentle_ceiling)
    alignments = []
    for connection, _, _, source, target in guard.connections:
        if connection.length >= 6.0:
            continue
        path, evidence = _align_tight_link(profile.path, connection, state, guard, params.smooth_window)
        if evidence is not None:
            alignments.append({**evidence, "source": source, "target": target})
            profile.path = path
    if body_reference is not None:
        profile.path = body_reference([adjusted.point_at(s) for s in profile.station])
    if side_link_geometry:
        fitted = _side_road_body_reference(static, profile, state, alignments)
        if fitted is not None:
            profile.path, profile.guard, profile.station = fitted
            guard = profile.guard
            profile.end = float(profile.station[-1])
            adjusted = profile.path
        else:
            raise ValueError("The side-road path did not pass a full rear-axle footprint audit")
    if alignments or body_reference is not None:
        profile.evidence["tight_link_alignments"] = alignments
        profile.geometry = PathTools(profile.path, params.smooth_window)
        profile.cumulative = np.asarray(profile.path.cum)
        profile.speed = profile._speed_envelope(params, [4.8] * len(profile.station), state,
                                                straight_ceiling=profile.straight_ceiling, high_speed_route=True,
                                                gentle_ceiling=gentle_ceiling)
    first_bad = guard.audit_route(profile.path, state)
    if first_bad is not None:
        raise ValueError(f"The connected road still lacks full-vehicle clearance at {first_bad:.2f} m")
    preserve_approach = first_curve_approach_speed is not None
    for connection, *_ in guard.connections:
        begin = adjusted.project(*connection.pts[0])[0]
        end = adjusted.project(*connection.pts[-1])[0]
        tight = connection.length < 6.0
        bend = profile.geometry.max_curvature_ahead(begin - 3.0, connection.length + 6.0) > .065
        padding = 4.0 if tight and bend else 1.2 if tight else 0.
        cap = 1.65 if tight and bend else 2.8 if tight else 4.8
        if bend and curved_link_speed is not None:
            padding, cap = 6.0, curved_link_speed
        within = (profile.station >= begin - padding) & (profile.station <= end + padding)
        if bend and preserve_approach:
            approach = profile.station <= end + padding
            profile.speed[approach] = np.minimum(profile.speed[approach], first_curve_approach_speed)
            profile.speed[within] = np.minimum(profile.speed[within], cap)
            preserve_approach = False
        elif bend and open_link_speed is not None:
            for i in np.flatnonzero(within & (profile.speed > cap)):
                station = profile.cumulative[i]
                pose = replace(guard.route_pose(profile.path, state, station), s=station)
                faster = min(profile.speed[i], open_link_speed)
                limit = faster if guard.can_stop(SimpleNamespace(obstacles=()), pose, profile.path, faster) else cap
                profile.speed[i] = min(profile.speed[i], limit)
        else:
            profile.speed[within] = np.minimum(profile.speed[within], cap)
    ds = np.diff(profile.cumulative)
    squares = profile.speed**2
    for i, distance in enumerate(ds, 1):
        squares[i] = min(squares[i], squares[i - 1] + 2 * params.a_lim * distance)
    for i in range(len(ds) - 1, -1, -1):
        squares[i] = min(squares[i], squares[i + 1] + 2 * 1.85 * ds[i])
    profile.speed = np.sqrt(squares)
    profile.evidence["planned_time_s"] = round(profile.travel_time(profile.cumulative, profile.speed), 3)
    profile.evidence["planned_speed_ceiling_mps"] = round(float(max(profile.speed)), 3)
    profile.evidence["linked_road_spans_m"] = [round(p.length, 3) for p, *_ in guard.connections]
    return profile


def prepare_road_profiles(task):
    body = VehicleFootprint(VEH_LEN, VEH_W)
    initial = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
    results = {}
    for index, item in enumerate(task.elements):
        if item.name not in PROFILED_ROADS:
            continue
        section = ContinuousSkipRetryProbe._locate_route(task.sections, item)
        if section is None:
            continue
        _, path, lo, hi = section
        route = _Path(_slice(path, lo, hi))
        try:
            side_road = item.name == "辅路驶入、驶出"
            results[index] = build_road_profile(task.static, body, route, initial, task.sp,
                                               side_link_geometry=side_road,
                                               straight_ceiling=14.5 if side_road else 9.0,
                                               gentle_ceiling=12.0 if side_road else 8.2)
        except ValueError as error:
            results[index] = str(error)
    return results


class L4RoadProfileDrive(TurnTask):
    def __init__(self, profile, goal, sp):
        super().__init__(profile.path, goal, sp)
        self.profile = profile
        curved_pairs = {(tuple(item["source"]), tuple(item["receiver"]))
                        for item in profile.evidence.get("roundabout_connectors", ())}
        curved_pairs.update((tuple(item["source"]), tuple(item["target"]))
                            for item in profile.evidence.get("tight_link_alignments", ()))
        self.link_steering_spans = [(item["steering_start_m"], item["steering_end_m"])
                                    for item in profile.evidence.get("rear_axle_links", ())]
        for connection, _, _, source, target in profile.guard.connections:
            if (source, target) in curved_pairs:
                begin, end = (profile.path.project(*point)[0] for point in (connection.pts[0], connection.pts[-1]))
                self.link_steering_spans.append((begin - 8., end + 4.0))
        self.power = RouteTwoRegimeDriver()
        self.freshness = ContinuousEchoFreshness()
        self.backlog = FrameBacklog()
        self.plateau_since = None
        self.plateau_rearmed = False
        self.last_steering = 0.0
        self.gentle_tracker = (AdaptivePurePursuit(k_v=1.05, ld_min=4.5, ld_max=11., k_steer=4.2,
                                                  max_steer_rate=1.5)
                               if profile.evidence.get("rear_axle_links") else None)
        self.launch_pedal = 0.
        self.launch_complete = False

    def record_control_sent(self, control, car, sim_t, sent_at):
        self.freshness.record(control, car, sim_t, sent_at)

    def _verify_plateau(self, st, car, target):
        if self.plateau_rearmed:
            return
        eligible = (self.power.controller.regime == "gear2" and car.gear == GearMode.DRIVE
                    and 4.72 <= st.v <= 4.84 and abs(st.a) <= .40 and abs(st.e) <= .18
                    and car.brake < .01 and car.throttle > .09 and target >= 5.85
                    and self.profile.geometry.max_curvature_ahead(st.s, 13.0) <= .010)
        if not eligible:
            self.plateau_since = None
            return
        if self.plateau_since is None:
            self.plateau_since = st.sim_t
        elif st.sim_t - self.plateau_since >= .55:
            self.power.gear2_confirmed = False
            self.power.gear2_samples = 0
            self.power.controller.reset()
            self.power.controller.upshift_cmd = .795
            self.plateau_rearmed = True
            self.profile.evidence["plateau_rearmed"] = {"sim_t": st.sim_t, "v_mps": st.v,
                                                        "echoed_throttle": car.throttle}

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        now = time.monotonic()
        anchor = self.freshness.confirmed_send_time(car, st.sim_t, now, st)
        if anchor is not None:
            self.backlog.advance_drift_floor(st.sim_t, anchor)
        age = self.backlog.observe(st.sim_t, now)
        if age > .16:
            self.plateau_since = None
            steering = self.last_steering if age <= .30 and car.gear == GearMode.DRIVE else 0.0
            return TaskOutput(VehicleControl(gear=car.gear, brake=.058, steering=steering),
                              note=f"Road telemetry age {age:.3f} s")

        profile = self.profile
        station = float(np.interp(st.s, profile.cumulative, profile.station))
        preview = profile.braking_preview_at(station, max(0., st.v))
        clearance = profile.guard.approach_speed_cap(st, profile.limit_at(station), decel_mps2=1.5, reaction_s=.32)
        speed = min(preview, clearance, self.ctrl.lon.v_cruise, self.ctrl.taper_speed(st.d_goal))
        steer = self._steering(st, dt)
        self.last_steering = steer
        throttle, brake, _ = self.ctrl.lon.step(st.v, st.a, speed, dt)
        output = TaskOutput(VehicleControl(gear=GearMode.DRIVE, steering=steer, throttle=throttle, brake=brake),
                            v_target=speed)
        if not self.launch_complete:
            self.launch_complete = st.v >= .45
            if not self.launch_complete:
                self._launch(msg, st, speed, dt, output)
                return output
            self.ctrl.lon.sync_to(st.v)
        self._verify_plateau(st, car, speed)
        if abs(st.e) > .25 or not profile.start + .75 <= station <= profile.end - 5.0:
            throttle, brake = self.power.step_unguarded(msg, st, car, output, dt)
        else:
            throttle, brake = self.power.step(msg, st, st, car, output, upcoming_target=speed,
                                              geometry=profile.geometry, dt=dt)
        if self.power.controller.regime == "gear1" and st.v < 4.6:
            throttle = 0.0 if st.a > 1.45 else min(throttle, .024)
        output.vc.throttle, output.vc.brake = throttle, brake
        profile.evidence["live_profile_frames"] += 1
        profile.evidence["power"] = self.power.summary_dict()
        output.note = f"L4 road profile target={speed:.2f} clearance={clearance:.2f} ratio={self.power.controller.regime}"
        return output

    def _steering(self, st, dt):
        region = next(((a, b) for a, b in self.link_steering_spans if a <= st.s <= b), None)
        self.pp2.prev_steer = self.last_steering
        pursuit = self.pp2.steering(self.path, self.profile.geometry, st.s, st.v, st.yaw, dt, st.x, st.y)
        if region is None:
            if self.gentle_tracker is not None:
                tracker = self.gentle_tracker
                tracker.prev_steer = self.last_steering
                gentle = tracker.steering(self.path, self.profile.geometry, st.s, st.v, st.yaw, dt, st.x, st.y)
                curvature = self.profile.geometry.max_curvature_ahead(st.s, 8.)
                blend = max(0., min(1., (.040 - curvature) / .022))
                response = max(1.45, .60 * st.v)
                feed = self.path.rear_axle_steering(st, response_length=response, preview=max(.25, .18 * st.v))
                limit = 2.5 * dt
                feed = self.last_steering + max(-limit, min(limit, feed - self.last_steering))
                pursuit = blend * gentle + (1. - blend) * feed
            return pursuit
        begin, end = region
        if hasattr(self.path, "rear_axle_steering"):
            feed = self.path.rear_axle_steering(st)
        else:
            tangent = self.profile.guard.route_pose(self.path, st, st.s + 1.0).yaw
            heading = tangent - math.atan2(st.e, 2.9)
            error = _angle_difference(heading, st.yaw)
            feed = max(-1., min(1., -error / (.25 * .9)))
        blend = min(1., (st.s - begin) / 2., (end - st.s) / 2.)
        request = blend * feed + (1. - blend) * pursuit
        limit = 2.5 * dt
        self.pp2.prev_steer = self.last_steering + max(-limit, min(limit, request - self.last_steering))
        return self.pp2.prev_steer

    def _launch(self, msg, st, target, dt, output):
        car = msg.main_vehicle
        if car.gear != GearMode.DRIVE or car.brake >= .015 or target < .35:
            self.launch_pedal = 0.
        elif st.a > .8:
            self.launch_pedal = max(.0, self.launch_pedal - .015)
        else:
            # Expand only after observing a low response to the lighter pedal.
            cap = .052 if st.v < .06 else .025
            self.launch_pedal = min(cap, self.launch_pedal + .030 * min(dt, .05))
        output.vc.throttle = self.launch_pedal
        output.vc.brake = 0.0
        output.note = f"L4 road verified low-speed launch, pedal={self.launch_pedal:.3f}"
