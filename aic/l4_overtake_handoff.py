"""Reuse the trained dynamic pass over a measured continuation of both lanes."""

from dataclasses import replace
from itertools import zip_longest
import math

from metacar import DrivingType, GearMode, LineType

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .high_speed_cruise import GearOnePlateau, NonlinearHighSpeedController
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import ForwardEnvelope
from .parking_plan import VehicleFootprint
from .overtake import LaneGraph
from .overtake14_trial import LateralPath
from .overtake15_trial import DynamicPass15, PassingRoute
from .overtake_task import LANE_GAP_BUFFER_M, _project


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
        self.compact_search_index = 0
        self.compact_window_vetoes = {"between_group": {}, "clear_behind_group": {}}
        self.first_target = None
        self.sensor_evidence = None
        self.pose_timing_evidence = []
        self.driver = NonlinearHighSpeedController(pulse_smoothing=True, max_pedal_g2=.085)
        self.drive_plateau = GearOnePlateau(throttle_min=.080)
        self.rolling_upper_launch = False

    def pedals(self, st, car, dt, target, steer, yaw_error):
        if (self.rolling_upper_launch and not self.launch_complete and self.driver.regime == "gear2"
                and car.gear == GearMode.DRIVE and target >= 3.):
            if car.brake >= .01:
                return 0., 0.
            # The handoff already confirmed the upper ratio. Meter the
            # established drive controller through the remaining brake release.
            throttle, brake = self._upper_drive(st, target, dt, steer, False)
            throttle = min(throttle, car.throttle + .15 * min(dt, .05))
            self.driver.last_thr = throttle
            self.launch_complete = st.v >= 2.55
            return throttle, brake
        eligible = (self.driver.regime == "gear2" and car.gear == GearMode.DRIVE
                    and self.clock_age < .12 and 0. < dt <= .10 and target >= 5.55
                    and abs(steer) <= .065 and abs(yaw_error) <= math.radians(5.))
        if self.drive_plateau.observe(st, car, eligible):
            self.driver.reset()
            self.upper_confirmed = False
            self.shift_probe_start = self.unresponsive_since = None
        return super().pedals(st, car, dt, target, steer, yaw_error)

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
        refusal = super()._setup(local, car)
        if not refusal:
            self.entry_stop_path = AxleCenterPath(self.public_route.pts)
            self.entry_guard = ForwardEnvelope(self.static, VehicleFootprint(car.length, car.width))
        return refusal

    def _object_motion(self, obj, sim_t, used_tracks):
        track, vx, vy = super()._object_motion(obj, sim_t, used_tracks)
        if math.isfinite(vx) and math.isfinite(vy) and math.hypot(vx, vy) <= 40.:
            return track, vx, vy
        history = self._motion_history[(obj.id, track)]
        if len(history) < 3:
            return track, vx, vy
        a, b, c = history[-3], history[-2], history[-1]
        dt1, dt2 = b[0] - a[0], c[0] - b[0]
        if not (.015 <= dt1 <= .12 and .015 <= dt2 <= .12 and c[0] == sim_t):
            return track, vx, vy
        v1 = ((b[1] - a[1]) / dt1, (b[2] - a[2]) / dt1)
        v2 = ((c[1] - b[1]) / dt2, (c[2] - b[2]) / dt2)
        if max(math.hypot(*v1), math.hypot(*v2)) <= 40. and math.dist(v1, v2) <= 1.5:
            elapsed = dt1 + dt2
            return track, (c[1] - a[1]) / elapsed, (c[2] - a[2]) / elapsed
        return track, vx, vy

    def _track_target(self, traffic, home_e):
        if self._target_track is not None:
            return super()._track_target(traffic, home_e)
        candidates = sorted((obj for obj in traffic if obj.vehicle and .0 < obj.gap <= 100.
                             and abs(obj.offset - home_e) + obj.half_width <= self.widths[0] / 2
                             and .0 <= obj.speed <= (self.speed_limit or 60. / 3.6)
                             and abs(obj.lateral_speed) <= .6), key=lambda obj: obj.gap)
        if not candidates:
            return None
        leader = candidates[0]
        history = self._motion_history.get((leader.id, leader.track), ())
        if len(history) < 2 or history[-1][0] - history[0][0] < .25:
            return None
        self.target_id, self._target_track = leader.id, leader.track
        self.first_target = {"track": leader.track, "gap_m": round(leader.gap, 3), "t_s": history[-1][0]}
        return leader

    def compact_route(self, st, s, e, anchor, pace, offset, outward_scale, return_scale):
        """Two heading-continuous legs with no fixed straight dwell after leaving the home lane."""
        angle = _angle_difference(st.yaw, self.yaw)
        closing_speed = pace - max(0., anchor.speed)
        if abs(angle) > .30 or closing_speed < .5:
            return None
        target_lane = self.centers[1]
        body = self.guard.body
        body_half_width = (abs(math.cos(angle)) * body.width + abs(math.sin(angle)) * body.length) / 2.
        in_left_lane = (self.phase in {"out", "pass"}
                        and abs(target_lane - e) + body_half_width <= self.widths[1] / 2. - .10)
        outward_end = s
        legs = []
        if not in_left_lane:
            if target_lane - e < .38:
                return None
            outward_length = max(12., outward_scale * pace * math.sqrt(5.8 * abs(target_lane - e) / 3.15))
            legs.append(LateralPath(s, outward_length, e, target_lane, math.tan(angle)))
            outward_end += outward_length
        lateral_start = e if in_left_lane else target_lane
        lateral_scale = math.sqrt(5.8 * abs(lateral_start - self.home) / 3.15)
        return_length = max(11., return_scale * pace * lateral_scale)
        body_gap = self.guard.body.length / 2 + anchor.half_length + LANE_GAP_BUFFER_M
        catch_time = max(0., anchor.gap + body_gap) / closing_speed
        return_start = max(outward_end, s + anchor.gap + max(0., anchor.speed) * catch_time + offset)
        return_end = return_start + return_length
        if return_end > self.finish:
            return None
        immediate_slope = math.tan(angle) if not legs and return_start <= s + 1.e-6 else 0.
        legs.append(LateralPath(return_start, return_length, lateral_start, self.home, immediate_slope))
        return PassingRoute(tuple(legs), 1, return_start, return_end, pace, outward_end, pace)

    def compact_windows(self, st, s, e, traffic, leader, cap):
        """Generate both return goals using current lane membership and reachable pace."""
        if self.phase not in {"home", "out", "pass"}:
            return
        ahead = sorted((obj for obj in traffic if obj.vehicle and obj.track != leader.track
                        and self.finish > s + obj.gap > s + max(0., leader.gap)
                        and abs(obj.offset - self.home) + obj.half_width <= self.widths[0] / 2),
                       key=lambda obj: obj.gap)
        if not ahead:
            return
        front = ahead[0]
        gap_speeds = tuple(dict.fromkeys(min(v, cap) for v in (4.8, 5.0, 5.3, 5.55, 5.8) if cap >= 4.8))
        group_speeds = tuple(dict.fromkeys(min(v, cap) for v in (5.4, 5.8, 6.2, 6.8, 7.4, cap) if cap >= 5.4))
        beyond_shapes = ((6.5, .90, .85), (7.2, .90, .85), (8.0, .90, .88),
                         (5., .90, .90), (7., .90, 1.02), (3., 1.0, 1.05))
        gap_shapes = ((8., 1.3, 1.12), (7., 1.1, 1.1), (6., 1.2, 1.18),
                      (5., 1.06, 1.0), (3., 1.14, .97), (0., .95, .92))
        beyond = (("clear_behind_group", anchor, front, pace, *shape)
                  for pace in group_speeds for anchor in ahead[:2] for shape in beyond_shapes)
        between = (("between_group", leader, front, pace, *shape)
                   for pace in gap_speeds for shape in gap_shapes)
        # Allocate the search budget to both alternatives even during short traffic openings.
        for whole_group, one_car in zip_longest(beyond, between):
            if whole_group is not None:
                yield whole_group
            if one_car is not None:
                yield one_car

    def compact_window_veto(self, mode, route, st, s, e, traffic, leader, anchor, front):
        veto = self.assess(route, st, s, e, traffic, leader)
        if veto:
            return veto
        if not self.static_clear(route, st, s, e):
            return "future_hard_line"
        if mode == "clear_behind_group":
            # The second car is also fully behind at the latest forecast time.
            foremost = s + anchor.gap + max(0., anchor.speed) * self.rollout["latest_s"]
            separation = self.guard.body.length / 2 + anchor.half_length + LANE_GAP_BUFFER_M
            if route.end < foremost + separation:
                return "incomplete_group_pass"
        else:
            # The second car must remain in front of the merged vehicle.
            earliest = max(0., route.end - s) / max(.2, st.v, route.cap)
            front_rear = s + front.gap - front.half_length
            front_rear += min(0., front.speed) * self.rollout["latest_s"] + max(0., front.speed) * earliest
            if route.end + self.guard.body.length / 2 > front_rear:
                return "return_not_between_group"
        return None

    def search(self, st, s, e, traffic, leader, cap):
        if any(not math.isfinite(obj.speed) or not math.isfinite(obj.lateral_speed)
               or abs(obj.speed) > 40. or abs(obj.lateral_speed) > 15.
               for obj in traffic):
            self.last_veto = "unconfirmed_public_vehicle_motion"
            return False
        windows = tuple(self.compact_windows(st, s, e, traffic, leader, cap))
        for _ in range(min(18, len(windows))):
            mode, anchor, front, pace, offset, outward_scale, return_scale = windows[self.compact_search_index % len(windows)]
            self.compact_search_index += 1
            route = self.compact_route(st, s, e, anchor, pace, offset, outward_scale, return_scale)
            if route is None:
                veto = "compact_geometry_or_time_budget"
            else:
                veto = self.compact_window_veto(mode, route, st, s, e, traffic, leader, anchor, front)
            if veto:
                counts = self.compact_window_vetoes[mode]
                counts[veto] = counts.get(veto, 0) + 1
                continue
            self.accept_window(route, st, s, traffic, self.rollout, mode)
            self.window_events[-1]["return_anchor_track"] = anchor.track
            if self.phase == "home":
                self._event("out", st, s, e, leader)
            return True
        return super().search(st, s, e, traffic, leader, cap)

    def approach_speed(self, st, s, e, traffic, cap, half_width):
        base = super().approach_speed(st, s, e, traffic, cap, half_width)
        yaw_error = _angle_difference(st.yaw, self.yaw)
        if self.phase != "home" or abs(e - self.home) > .35 or abs(yaw_error) > math.radians(5.):
            return base
        # Begin slowing before reaching the preparation distance of any body
        # that currently occupies the home lane or is moving into it.
        room = max(0., self.finish - s - 25.)
        for vehicle in traffic:
            if vehicle.gap <= 0.:
                continue
            predicted = vehicle.offset + 3. * vehicle.lateral_speed
            if (min(vehicle.offset, predicted) - vehicle.half_width > e + half_width + .35
                    or max(vehicle.offset, predicted) + vehicle.half_width < e - half_width - .35):
                continue
            room = min(room, max(0., vehicle.gap - vehicle.half_length - self.guard.body.length / 2 - 27.))
        target = min(cap, 8.15, math.sqrt(base**2 + 1.9 * room))
        stopping_distance = .33 * target + target**2 / 5. + .55
        return target if self.guard.straight_sweep_clear(st, stopping_distance) else base

    def step(self, msg, st, dt):
        if self.sensor_evidence is None:
            self.sensor_evidence = {
                name: [camera.model_dump(include={"id", "position", "orientation", "fov"}, mode="json")
                       for camera in getattr(msg.sensor, name)]
                for name in ("ego_rgb_cams", "v2x_cams")
            }
            self.sensor_evidence["initial_vehicle_metadata"] = [
                {"id": obj.id, "xy_m": [obj.pos_x, obj.pos_y], "details": obj.extra_info}
                for obj in msg.obstacles if obj.type.name in {"CAR", "TRUCK", "BUS"}
            ]
        return super().step(msg, st, dt)

    def maneuver_evidence(self):
        details = super().maneuver_evidence()
        details["published_lane_seam"] = self.published_seam
        details["initial_passing_target"] = self.first_target
        details["sensor_geometry"] = self.sensor_evidence
        details["sdk_pose_timing"] = self.pose_timing_evidence
        details["gear1_plateau_recoveries"] = self.drive_plateau.recoveries
        details["compact_window_vetoes"] = self.compact_window_vetoes
        return details
