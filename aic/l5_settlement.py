"""Candidate L5 training dispatch using public element identity and verified route handoffs."""

import math
from dataclasses import replace

from metacar import GearMode, VehicleControl

from .continuous import _GOAL_TOL, _VERTICAL_PARKING_NAMES, _angle_difference, _slice
from .geometry import RoutePath
from .controller import VehicleState
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import ForwardEnvelope, MarkedLaneChangeEnvelope
from .l4_junction_release import L4JunctionRelease
from .lower_parallel_road import BayEntranceRoad
from .lower_junction_turn import UnsignedJunctionDrive, unsigned_profile
from .l4_road_profile import PROFILED_ROADS, build_road_profile, prepare_road_profiles
from .l4_roundabout_handoff import L4RoundaboutDrive, prepare_roundabout_profile
from .l4_settlement import ConnectedRouteEntry, L4Settlement, ROAD_TASKS, _ElementDrive, _NaturalRetry, rolling_control
from .l4_skip_policy import Refusal
from .params import VEH_LEN, VEH_W
from .continuous_park23 import ContinuousSweptParking
from .parking_maneuver import obstacle_shapes
from .parking_parallel import ParallelPastTask
from .parking_plan import VehicleFootprint, to_local
from .path_tools import AdaptivePurePursuit, PathTools, project_segment
from .route_epoch_recovery import ParkedWindow, RouteEpochRecovery
from .tasks import FollowTask, TaskOutput
from .park23_space import AXLE_OFFSET, approach, axle_pose


class L5JunctionRelease(L4JunctionRelease):
    def _bind(self, task, msg, st):
        reason = super()._bind(task, msg, st)
        if not reason and self.release_task is not None:
            self.receiving_geometry = PathTools(self.release_task.path, task.sp.smooth_window)
            self.receiving_pursuit = AdaptivePurePursuit(k_v=.8, ld_min=7., ld_max=15., k_steer=6., max_steer_rate=.65)
        return reason

    def _receiving_control(self, release, local, dt, target):
        control = super()._receiving_control(release, local, dt, target)
        control.steering = self.receiving_pursuit.steering(
            release.path, self.receiving_geometry, local.s, local.v, local.yaw, dt, x=local.x, y=local.y)
        return control


class L5Settlement(L4Settlement):
    scene_key = "lianxu5"
    mode = "guarded-l5-settlement-research"
    owns_control = True
    road_tasks = {**L4Settlement.road_tasks, "上下坡驻车": ROAD_TASKS["车辆紧急停止"]}
    vertical_parking = frozenset(_VERTICAL_PARKING_NAMES)
    profile_drivers = {"环岛驶入、驶出": L4RoundaboutDrive}
    profiled_roads = PROFILED_ROADS | {"连续转弯", "车辆直行", "环形转弯"}
    junction_names = {"绿灯禁行", "丁字路口通行", "十字路口通行"}

    def __init__(self):
        super().__init__(0)
        self.evidence.update(mode=self.mode)
        self.junction = None
        self.last_junction = None
        self.capture_settings = None
        self.camera_frames = ()
        self.parker = None
        self.park_times = None
        self.park_readiness = None

    def prepare(self, task):
        profiles = prepare_road_profiles(task, roads=self.profiled_roads)
        for index, element in enumerate(task.elements):
            if element.name in self.profile_drivers:
                profiles[index] = prepare_roundabout_profile(task)
            elif element.name == "辅路驶入、驶出" and isinstance(profiles.get(index), str):
                # Some legal ramps admit a rear-axle reference directly, without a side-road alignment.
                section = self.entry._locate_route(task.sections, element)
                if section is not None:
                    _, path, lo, hi = section
                    try:
                        profiles[index] = build_road_profile(
                            task.static, VehicleFootprint(VEH_LEN, VEH_W), RoutePath(_slice(path, lo, hi)),
                            VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.), task.sp,
                            body_reference=AxleCenterPath, alignment_overlap=True, straight_ceiling=14.5,
                            gentle_ceiling=12., limit_short_links=False)
                    except ValueError as error:
                        profiles[index] = str(error)
        task.later_road_profiles = profiles
        self.evidence["profile_preflight"] = [
            {"element": index + 1, "name": task.elements[index].name,
             **({"refusal": result} if isinstance(result, str) else {"planned_time_s": result.evidence["planned_time_s"]})}
            for index, result in sorted(profiles.items())]

    def configure_capture(self, directory, geometry, save_image):
        self.capture_settings = directory, geometry, save_image

    @property
    def capture(self):
        return self.last_junction.capture if self.last_junction is not None else None

    @property
    def signal(self):
        return self.last_junction.signal if self.last_junction is not None else None

    def receive_camera(self, frames):
        self.camera_frames = frames
        if self.junction is not None:
            self.junction.receive_camera(frames)

    def observe_camera(self, msg, frames):
        if self.junction is not None:
            self.junction.observe_camera(msg, frames)

    def _natural_entry(self, api, task, msg, st, now):
        current = task.elements[self.index]
        if (self.natural_since is not None and current.name in self.vertical_parking
                and self.natural_source_pose is not None and self.index > 0 and self.index - 1 in task.elements_completed
                and self.entry._matches(current, msg.scene_status) and self.entry.moved_route is not None
                and self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st)):
            previous = task.elements[self.index - 1].end_point
            xy = st.x, st.y
            at_previous = (task._distance(*self.natural_source_pose, previous) <= _GOAL_TOL
                           and task._distance(*xy, previous) <= _GOAL_TOL)
            car = msg.main_vehicle
            gap = task._distance(*xy, current.start_point)
            if at_previous and gap <= 2. * car.length:
                ready = self._connected_parking_pose(task, msg, st)
                if ready is not None:
                    self.evidence["parking_connected_entry"] = {"origin": self.natural_source_pose, "stopped_xy": xy,
                                                               "distance_to_marker_m": gap, "lane":ready[1]}
                    return self._activate(task, msg, st, now, ready)
                clock = msg.scene_status.used_time
                if 3. < gap and self.stop.ready(1., 6) and 1. <= clock < msg.scene_status.time_limit - 4.:
                    self.pending = _NaturalRetry(task, self.index, self.entry.moved_route, msg, st, now, self.scene_key)
                    self.evidence["transitions"].append(self.pending.evidence)
                    api.retry_level()
                    return self._park(msg, st, "waiting_for_retry_evidence", "Previous checkpoint retained after parking handoff")
        return super()._natural_entry(api, task, msg, st, now)

    def _connected_parking_pose(self, task, msg, st):
        _, path, lo, hi = self.entry.moved_route
        car = msg.main_vehicle
        if not all(math.isfinite(v) and v > 0 for v in (car.length, car.width)):
            return None
        start = max(0., lo - 2. * car.length)
        pose = project_segment(path, st.x, st.y, start, lo)
        if (pose is None or abs(pose[1]) > .60 or abs(_angle_difference(st.yaw, pose[2])) > math.radians(20)
                or len(msg.trajectory) < 3 or math.dist((st.x, st.y), (msg.trajectory[0].x, msg.trajectory[0].y)) > 3.):
            return None
        prefix = [project_segment(path, p.x, p.y, start, hi) for p in msg.trajectory[:20]]
        if (any(p is None or abs(p[1]) > .60 for p in prefix) or prefix[-1][0] < lo + 2.
                or any(b[0] < a[0] - .05 for a, b in zip(prefix, prefix[1:]))):
            return None
        body = VehicleFootprint(car.length, car.width)
        guard = ForwardEnvelope(task.static, body)
        lane = guard.lane_at(st)
        position = (st.x, st.y, st.yaw)
        if (lane is None or not guard.legal_footprint(st)
                or any(body.aabb_overlap(to_local(position, obj)) < .26 for obj in obstacle_shapes(msg, position))):
            return None
        return pose, {"road": lane[0], "lane": lane[1], "continued_public_preview": True}

    def _activate(self, task, msg, st, now, readiness, *, rolling=False):
        element = task.elements[self.index]
        if element.name in self.vertical_parking:
            if rolling:
                return None
            directory, geometry, _ = self.capture_settings
            self.parker = ContinuousSweptParking(geometry, element.end_point, directory)
            self.park_readiness = readiness
            self.park_times = st.sim_t, st.sim_t
            self.entry._rebase(task, st, readiness[0])
            task.parking_tasks[self.index] = self.parker
            self.evidence["swept_parking"] = self.parker.acceptance
            self.evidence["entries"].append({"index": self.index + 1, "rolling": False, "lane": readiness[1],
                                             "pose": self.entry._pose(st, msg)})
            self.refusal = self.natural_since = self.natural_source_pose = None
            return self._park(msg, st, "parking_armed", "Stationary parking handoff verified")
        if element.name not in self.junction_names:
            return super()._activate(task, msg, st, now, readiness, rolling=rolling)
        controller = L5JunctionRelease()
        controller.target_index = controller.entry.target_index = self.index
        controller.target_route = controller.entry.moved_route = self.entry.moved_route
        directory, geometry, save_image = self.capture_settings
        controller.configure_capture(directory / f"element-{self.index + 1:02d}", geometry, save_image)
        controller.receive_camera(self.camera_frames)
        control = self.entry._safe_control(msg, st)
        if rolling:
            if not controller.arm_rolling(task, msg, st, control, readiness, now, gear2=self.natural_source_gear2):
                return self._activation_refusal(msg, st, Refusal.SIGNAL_UNVERIFIED,
                                                "No verified rolling entry into the protected crossing", True)
            action = rolling_control(msg.main_vehicle, "Protected intersection handoff verified")
        else:
            action = controller._start_stop_line_survey(task, msg, st, control, readiness)
            if action.failure or controller.signal is None:
                return self._refuse(msg, st, Refusal.SIGNAL_UNVERIFIED, action.failure or action.note)
        self.entry._rebase(task, st, readiness[0])
        self.junction = self.last_junction = controller
        self.evidence.setdefault("junctions", {})[self.index + 1] = controller.evidence
        self.evidence["entries"].append({"index": self.index + 1, "lane": readiness[1], "rolling": rolling,
                                         "pose": self.entry._pose(st, msg)})
        self.refusal = self.active = self.natural_since = self.natural_source_pose = self.final_hold_since = None
        self.natural_source_gear2 = False
        return action

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.parker is not None:
            start, previous = self.park_times
            status = msg.scene_status
            if (not sdk_running or api.get_scene_static_data() is not task.static or task.observed_index != self.index
                    or not self.entry._matches(task.elements[self.index], status)):
                return self._park(msg, st, "parking_identity_lost", "Parking session identity lost", failure=True)
            if not 0. < st.sim_t - previous <= .20 or not math.isfinite(status.used_time):
                return self._park(msg, st, "parking_feedback_lost", "Parking clock discontinuity", failure=True)
            self.park_times = start, st.sim_t
            out = self.parker.step(msg, replace(st, sim_t=st.sim_t - start), st.sim_t - previous)
            self.evidence["state"] = self.parker.state
            if out.failure:
                fallback = (not self.parker.legs and msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) <= .05
                            and out.failure in ("no swept-safe approach and insertion in either direction",
                                                "no published parking slot", "no whole-body terminal with road and obstacle margins"))
                self.parker = None
                if fallback:
                    return super()._activate(task, msg, st, now, self.park_readiness)
                return self._refuse(msg, st, Refusal.PARKING_FAILED, out.failure)
            if status.time_limit - status.used_time < 7. and not self.parker.acceptance.get("complete"):
                self.parker = None
                return self._refuse(msg, st, Refusal.PARKING_FAILED, "Measured time budget expired during parking")
            return replace(out, done=False)
        controller = self.junction
        if controller is not None:
            observed = task.observed_index
            if not sdk_running or api.get_scene_static_data() is not task.static:
                return self._park(msg, st, "session_unavailable", "SDK stream or public map identity lost", failure=True)
            if observed == self.index + 1 and self.entry._matches(task.elements[observed], msg.scene_status):
                previous = controller.last_state
                self.natural_source_pose = (previous.x, previous.y) if previous is not None else None
                self.natural_source_gear2 = bool(controller.approach_power and controller.approach_power.gear2_confirmed)
                self.index = observed
                self.junction = None
            elif observed == self.index and self.entry._matches(task.elements[self.index], msg.scene_status):
                output = controller.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
                if output.failure:
                    self.junction = None
                    return self._refuse(msg, st, Refusal.SIGNAL_UNVERIFIED, output.failure)
                self.evidence["state"] = controller.evidence["state"]
                return replace(output, done=False)
            else:
                return self._park(msg, st, "identity_unverified", "Protected crossing element identity lost", failure=True)
        return super().step(api, task, msg, st, now=now, sdk_running=sdk_running)


class _OpeningEntry(ConnectedRouteEntry):
    def _project_entry_prefix(self, task, points, path, lo, hi):
        limited = super()._project_entry_prefix(task, points, path, lo, hi)
        index = self.target_index
        if (all(p is not None and abs(p[1]) <= .60 for p in limited) or index is None or index == 0
                or index - 1 not in task.elements_completed or task.elements[index].name != "连续转弯"):
            return limited
        # The SDK includes a short tail of the just-completed road in some
        # fresh previews. Verify the entire tail on the same directed section.
        previous = self._locate_route(task.sections, task.elements[index - 1])
        if previous is None or previous[1] is not path or abs(previous[3] - lo) > 3.:
            return limited
        samples = points[:20]
        if len(samples) < 5 or any(not .05 < math.hypot(b.x - a.x, b.y - a.y) <= 1.8
                                   for a, b in zip(samples, samples[1:])):
            return limited
        start = max(previous[2], lo - VEH_LEN / 2.)
        result = [project_segment(path, p.x, p.y, start, min(hi, lo + 28.)) for p in samples]
        if (any(p is None or abs(p[1]) > .35 for p in result)
                or not start < result[0][0] < lo < result[-1][0] - 2.
                or any(b[0] <= a[0] for a, b in zip(result, result[1:]))):
            return limited
        return result

    """Accept a first route sample ahead of the spawn marker on the same directed line."""

    opening = None
    section = None

    def bind(self, task):
        self.straight_prefixes = {}
        for previous, current in zip(task.elements, task.elements[1:]):
            if (current.name != "车辆直行" or previous.end_point is None or current.start_point is None
                    or current.end_point is None or math.hypot(previous.end_point.x - current.start_point.x,
                                                               previous.end_point.y - current.start_point.y) > 3.):
                continue
            section = super()._locate_route(task.sections, current)
            if section is None:
                continue
            index, path, lo, hi = section
            before = path.project(previous.end_point.x, previous.end_point.y)[0]
            if 0. <= lo - before <= 3. and math.dist(path.point_at(before), (previous.end_point.x, previous.end_point.y)) <= .45:
                self.straight_prefixes[id(current)] = index, path, max(0., before - VEH_LEN / 2), hi
        self.opening = task.elements[0]
        if super()._locate_route(task.sections, self.opening) is not None or not task.sections:
            return
        path = task.sections[0].path
        point, forward = path.pts[:2]
        start, end = self.opening.start_point, self.opening.end_point
        dx, dy = point[0] - start.x, point[1] - start.y
        yaw = math.atan2(forward[1] - point[1], forward[0] - point[0])
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        hi = path.project(end.x, end.y)[0]
        if (0. < along <= 2. * VEH_LEN and abs(dy * math.cos(yaw) - dx * math.sin(yaw)) <= .25
                and hi > 3. and math.dist(path.point_at(hi), (end.x, end.y)) <= 2.):
            self.section = 0, path, 0., hi

    def _locate_route(self, sections, element):
        if self.section is not None and element is self.opening:
            return self.section
        if id(element) in getattr(self, "straight_prefixes", {}):
            return self.straight_prefixes[id(element)]
        return super()._locate_route(sections, element)

    def _distance_to_start(self, task, st, element):
        if self.section is not None and element is self.opening:
            return math.dist((st.x, st.y), self.section[1].pts[0])
        return super()._distance_to_start(task, st, element)

    def _entry_lane(self, task, st, body):
        lane = super()._entry_lane(task, st, body)
        element = task.elements[self.target_index]
        if (lane is not None or element is not self.opening or element.name != "连续转弯"
                or abs(st.v) > .035 or task._distance(st.x,st.y,element.start_point) > .50):
            return lane
        guard = ForwardEnvelope(task.static,body)
        current = guard.lane_at(st)
        if current is None or not guard.legal_footprint(st):
            return None
        road = next(r for r in task.static.roads if r.id==current[0])
        lanes = {item.id:item for item in road.lanes}
        source = lanes[current[1]]
        permitted = {current}
        for side, opposite in (("left","right"),("right","left")):
            neighbor = lanes.get(getattr(source,side+"_lane_id"))
            if (neighbor and getattr(source,side+"_border").type.name=="DASH_LINE"
                    and getattr(neighbor,opposite+"_lane_id")==source.id
                    and getattr(neighbor,opposite+"_border").type.name=="DASH_LINE"):
                permitted.add((road.id,neighbor.id))
        corners = body.corners(st.x,st.y,st.yaw)
        if all(guard.lane_at(replace(st,x=x,y=y)) in permitted for x,y in corners):
            return {"road":current[0],"lane":current[1],"same_direction_dashed_spawn":True}
        return None


class _ParkedLaneChangeDrive(_ElementDrive):
    """Observe the requested receiving lane under a parking lock before asking for Drive."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.survey_start = self.clear_since = None
        self.verified_departure = False

    def step(self, msg, st, now):
        if (self.verified_departure or self.started or self.lane_change is None
                or (self.survey_start is None and msg.main_vehicle.gear != GearMode.PARKING)):
            return super().step(msg, st, now)
        raw = float(msg.scene_status.used_time)
        dt = st.sim_t-self.last_sim
        car = msg.main_vehicle
        if (not 0. < dt <= .20 or raw < self.last_clock or not math.isfinite(raw)
                or not all(map(math.isfinite,(st.x,st.y,st.yaw,st.v,st.a,car.brake,car.throttle)))
                or car.gear != GearMode.PARKING or car.throttle > .002 or car.brake < .02 or abs(st.v) >= .06
                or (self.last_position is not None and math.dist(self.last_position,(st.x,st.y)) > .025)):
            return TaskOutput(VehicleControl(gear=msg.main_vehicle.gear,brake=.13),
                              failure="Parking lock or pose changed during lane observation"), None
        if self.survey_start is None:
            self.survey_start = st.sim_t
        path = self.controller.path
        local = replace(st,s=path.project(st.x,st.y)[0])
        if (RouteEpochRecovery._park_feedback(msg,st) and self.guard.legal_footprint(local) and self.guard.can_stop(msg,local,path,0.)
                and self.lane_change.clear(msg,local)):
            if self.clear_since is None:
                self.clear_since = st.sim_t
            if st.sim_t-self.clear_since >= .40:
                self.verified_departure = True
                self.drive_at = now
                return super().step(msg, st, now)
        else:
            self.clear_since = None
        self._remember_motion(st,raw,now)
        held = TaskOutput(VehicleControl(gear=GearMode.PARKING), note="Survey the receiving lane with the parking lock engaged")
        return held, Refusal.ROUTE_UNVERIFIED if st.sim_t-self.survey_start >= 8. else None


class _ReceivingLaneObservation:
    def __init__(self, traffic):
        self.traffic, self.left = traffic, traffic.left
        self.clear_since = None
        self.obstructed = False
        self.stationary = None
        self.park_window = None

    def clear(self, msg, state):
        if self.traffic.clear(msg,state):
            if not self.obstructed:
                return True
            if self.clear_since is None:
                self.clear_since = state.sim_t
            if state.sim_t - self.clear_since >= 1.:
                self.obstructed = False
                self.stationary = None
                return True
        else:
            self.obstructed = True
            self.clear_since = None
        xy = (state.x,state.y)
        if abs(state.v) > .11:
            self.stationary = None
        elif self.stationary is None or math.dist(xy,self.stationary[0]) > .07:
            self.stationary = xy,state.sim_t
        return False


class LowerLevelSettlement(L5Settlement):
    """Use measured public elements for the three original shorter continuous roads."""

    mode = "guarded-continuous-settlement"
    scenes = frozenset({"lianxu", "lianxu2", "lianxu3"})
    passing_tasks = L5Settlement.passing_tasks | {"左侧车道超车"}
    profiled_roads = L5Settlement.profiled_roads | {"直角转弯"}
    road_tasks = {**L5Settlement.road_tasks, "车辆跟随": FollowTask}

    def __init__(self, scene):
        if scene not in self.scenes:
            raise ValueError("Unsupported continuous road")
        self.scene_key = scene
        super().__init__()
        self.entry = _OpeningEntry()
        self.evidence.update(scene=scene)

    def _short_dashed_approach(self, task, msg, st):
        if not RouteEpochRecovery._park_feedback(msg, st):
            return None
        _, path, lo, hi = self.entry.moved_route
        car = msg.main_vehicle
        if not 2. * car.length < hi - lo < 8. * car.length:
            return None
        route = RoutePath(_slice(path, lo, hi))
        body = VehicleFootprint(car.length, car.width)
        lanes = ForwardEnvelope(task.static, body)
        target = lanes.route_pose(route, st, route.length)
        source = lanes.lane_at(st)
        destination = lanes.lane_at(target)
        if source is None or destination is None or source == destination:
            return None
        guard = MarkedLaneChangeEnvelope(task.static, body, source, destination)
        if guard.dividers is None or guard.audit_route(route, st) is None:
            return None
        lane = next(item[3] for item in guard.lanes if item[:2] == destination)
        goal = task.elements[self.index].end_point
        station, _, _ = lane.project(goal.x, goal.y)
        # Match the receiving lane heading before braking at the checkpoint.
        # The SDK checkpoint remains the goal for the controller.
        stop = guard.route_pose(lane, st, min(lane.length, station + car.width / 2.))
        if math.dist((stop.x, stop.y), (goal.x, goal.y)) >= _GOAL_TOL:
            return None
        leg = approach(axle_pose((st.x, st.y, st.yaw)), axle_pose((stop.x, stop.y, stop.yaw)))
        if leg is None:
            return None
        points = [(x + AXLE_OFFSET * math.cos(yaw), y + AXLE_OFFSET * math.sin(yaw))
                  for x, y, yaw, _ in leg.samples]
        adjusted = AxleCenterPath(points)
        reference = RoutePath(points)
        nearest = reference.point_at(reference.project(goal.x, goal.y)[0])
        if (math.dist(nearest, (goal.x, goal.y)) > .65 or guard.audit_route(adjusted, st) is not None
                or guard.audit_route(reference, st) is not None
                or not guard.can_stop(msg, replace(st, s=0.), reference, 0.)):
            return None
        self.evidence.setdefault("short_dashed_approaches", {})[self.index + 1] = {
            "published_source": source, "published_destination": destination,
            "parking_origin_xy": [st.x, st.y], "length_m": round(reference.length, 3),
            "closest_checkpoint_m": round(math.dist(nearest, (goal.x, goal.y)), 3)}
        return reference

    def _activate(self, task, msg, st, now, readiness, *, rolling=False):
        parked_change = not rolling and task.elements[self.index].name == "车辆变道"
        path = self._short_dashed_approach(task, msg, st) if parked_change else None
        published = self.entry.moved_route
        if path is not None:
            self.entry.moved_route = 0, path, 0., path.length
        try:
            result = super()._activate(task, msg, st, now, readiness, rolling=rolling)
        finally:
            self.entry.moved_route = published
        if parked_change and self.active is not None and self.refusal is None and self.active.lane_change is not None:
            drive = self.active
            if path is not None:
                drive.controller.sp = replace(drive.controller.sp, v_cruise=min(2.2, drive.controller.sp.v_cruise))
                drive.controller.ctrl.lon.v_cruise = min(2.2, drive.controller.ctrl.lon.v_cruise)
            self.active = _ParkedLaneChangeDrive(drive.controller, drive.guard, now, st.sim_t,
                                                float(msg.scene_status.used_time), lane_change=drive.lane_change)
        controller = self.active.controller if self.active is not None else None
        if (self.active is not None and task.elements[self.index].name in {"车辆变道","车辆切出"}
                and self.active.lane_change is not None and not isinstance(self.active.lane_change,_ReceivingLaneObservation)):
            self.active.lane_change = _ReceivingLaneObservation(self.active.lane_change)
        if type(controller) is not ParallelPastTask or not controller._scene_matches(msg):
            return result
        car = msg.main_vehicle
        pose = st.x, st.y, st.yaw
        body = VehicleFootprint(car.length,car.width)
        try:
            marking = BayEntranceRoad.bind(task.static,pose,controller.goal,body)
            marking.include_same_direction_side_edges(controller.goal)
            controller._configure_marking(marking)
        except ValueError:
            return result
        controller.maneuver.marking = marking
        controller.maneuver.acceptance["marking_audit"] = marking.evidence
        controller.lane_tools = PathTools(marking.path,smooth_window=controller.sp.smooth_window)
        controller.lane_goal_s = marking.path.project(controller.goal.x,controller.goal.y)[0]
        controller.unrestricted_parking_approach = controller.ctrl.lon.v_cruise
        return result

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        drive = self.active
        watch = drive.lane_change if drive is not None else None
        if isinstance(watch, _ReceivingLaneObservation) and watch.park_window is not None:
            return self._wait_parked_gap(api, task, msg, st, now, sdk_running, drive, watch)
        controller = self.active.controller if self.active is not None else None
        if (isinstance(controller, ParallelPastTask) and isinstance(controller.maneuver.marking, BayEntranceRoad)
                and controller.maneuver.plan is None and controller.maneuver.stationary is None):
            controller.ctrl.lon.v_cruise = controller.maneuver.marking.speed_before_parked_vehicles(
                msg, st, controller.maneuver, controller.unrestricted_parking_approach)
        action = super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        watch = self.active.lane_change if self.active is not None else None
        if (isinstance(watch, _ReceivingLaneObservation) and watch.obstructed
                and action.note == "Waiting for a clear receiving lane" and 0. <= st.v <= .11
                and msg.main_vehicle.gear == GearMode.DRIVE and msg.main_vehicle.brake >= .08
                and msg.main_vehicle.throttle <= .002 and self.active.guard.legal_footprint(st)):
            watch.park_window = ParkedWindow()
            watch.park_origin = st
            watch.park_last = st.sim_t, float(msg.scene_status.used_time), now
            self.evidence.setdefault("receiving_lane_stops", []).append({"t": st.sim_t, "xy": [st.x, st.y]})
            return self._park(msg, st, "braking_for_receiving_lane", "Keep brake applied until Park is confirmed")
        if (not action.failure and self.fatal is None and self.refusal is None
                and isinstance(watch,_ReceivingLaneObservation) and watch.obstructed
                and watch.stationary is not None and st.sim_t-watch.stationary[1]>=3.0 and abs(st.v)<.04
                and msg.main_vehicle.throttle<=.002 and msg.main_vehicle.brake>=.04
                and self.active.guard.legal_footprint(st)):
            path = self.active.controller.path
            local = replace(st,s=path.project(st.x,st.y)[0])
            if self.active.guard.can_stop(msg,local,path,0.):
                return self._refuse(msg,st,Refusal.STALLED,"Stopped after repeated unconfirmed receiving-lane gaps")
        return action

    def _wait_parked_gap(self, api, task, msg, st, now, sdk_running, drive, watch):
        origin = watch.park_origin
        previous, clock, received = watch.park_last
        raw = float(msg.scene_status.used_time)
        car = msg.main_vehicle
        valid = (sdk_running and api.get_scene_static_data() is task.static and task.observed_index == self.index
                 and self.entry._matches(task.elements[self.index], msg.scene_status)
                 and 0. < st.sim_t - previous <= .20 and 0. < raw - clock <= .20 and 0. < now - received <= .25
                 and math.dist((st.x, st.y), (origin.x, origin.y)) <= .025 and -.085 <= st.v <= .12
                 and abs(_angle_difference(st.yaw, origin.yaw)) <= math.radians(1.)
                 and car.gear in (GearMode.DRIVE, GearMode.PARKING) and car.throttle <= .002 and car.brake >= .02)
        path = drive.controller.path
        state = replace(st, s=path.project(st.x, st.y)[0]) if valid else st
        if (not valid or not drive.guard.legal_footprint(state)
                or not drive.guard.can_stop(msg, state, path, abs(st.v))):
            watch.park_window = None
            self.fatal = "Receiving-lane stop lost measured pose, clearance or brake feedback"
            self.stop = ParkedWindow()
            return self._park(msg, st, "safety_stop", self.fatal)
        watch.park_last = st.sim_t, raw, now
        parked = RouteEpochRecovery._park_feedback(msg, st)
        watch.park_window.add(now, st, parked, raw)
        clear = watch.clear(msg, state)
        if watch.park_window.ready(.60, 8):
            if clear:
                watch.park_window = None
                self.active = _ElementDrive(drive.controller, drive.guard, now, st.sim_t, raw, lane_change=watch)
                self.evidence["receiving_lane_stops"][-1]["cleared_at"] = st.sim_t
            elif st.sim_t - origin.sim_t >= 3.:
                watch.park_window = None
                return self._refuse(msg, st, Refusal.STALLED, "Receiving lane stayed obstructed after a verified stop")
        elif st.sim_t - origin.sim_t >= 2. and not parked:
            watch.park_window = None
            self.fatal = "Park feedback was not established at the receiving-lane stop"
            self.stop = ParkedWindow()
            return self._park(msg, st, "safety_stop", self.fatal)
        return self._park(msg, st, "waiting_for_receiving_lane", "Hold at measured stop while checking receiving traffic")

    def _natural_entry(self, api, task, msg, st, now):
        current = task.elements[self.index]
        if (self.index > 0 and self.index - 1 in task.elements_completed and self.natural_since is not None
                and self.natural_source_pose is not None and self.entry.moved_route is not None
                and self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st)):
            source = task.elements[self.index - 1].end_point
            car = msg.main_vehicle
            gap = task._distance(st.x, st.y, current.start_point)
            if (3. < gap <= 2. * car.length and task._distance(*self.natural_source_pose, source) <= _GOAL_TOL
                    and task._distance(source.x, source.y, current.start_point) <= 3.
                    and math.dist(self.natural_source_pose, (st.x, st.y)) <= 2. * car.length):
                ready, _ = self.entry._entry_geometry(task, msg, st, start_limit_m=2. * car.length)
                if ready is not None:
                    self.evidence["stopped_receiving_lane"] = {"distance_to_start_m": gap, "lane": ready[1]}
                    return self._activate(task, msg, st, now, ready)
        return super()._natural_entry(api, task, msg, st, now)

    def prepare(self, task):
        self.entry.bind(task)
        super().prepare(task)
        state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
        for index, element in enumerate(task.elements):
            if element.name not in self.profiled_roads:
                continue
            profiles = task.later_road_profiles
            if (index in profiles and not isinstance(profiles[index], str)
                    and id(element) not in self.entry.straight_prefixes):
                continue
            section = self.entry._locate_route(task.sections, element)
            if section is None:
                continue
            _, path, lo, hi = section
            try:
                profiles[index] = build_road_profile(
                    task.static, VehicleFootprint(VEH_LEN, VEH_W), RoutePath(_slice(path, lo, hi)), state, task.sp,
                    body_reference=AxleCenterPath, alignment_overlap=True, limit_short_links=False)
            except ValueError as error:
                profiles[index] = str(error)
            if element.name == "连续转弯" and isinstance(profiles[index], str):
                try:
                    profiles[index] = unsigned_profile(task.static,VehicleFootprint(VEH_LEN,VEH_W),
                                                       RoutePath(_slice(path,lo,hi)),state,task.sp)
                except ValueError as error:
                    profiles[index] += f"; {error}"
                else:
                    self.profile_drivers = {**self.profile_drivers, element.name: UnsignedJunctionDrive}
        self.evidence["profile_preflight"] = [
            {"element": index + 1, "name": task.elements[index].name,
             **({"refusal": p} if isinstance(p, str) else {"planned_time_s": p.evidence["planned_time_s"]})}
            for index, p in sorted(task.later_road_profiles.items())]
