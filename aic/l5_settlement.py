"""Candidate L5 training dispatch using public element identity and verified route handoffs."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
from metacar import GearMode, VehicleControl

from .continuous import _GOAL_TOL, _VERTICAL_PARKING_NAMES, _angle_difference, _slice
from .geometry import RoutePath
from .controller import VehicleState
from .high_speed_cruise import RegimeAdaptiveLongitudinal
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import REACTION_S, ForwardEnvelope, MarkedLaneChangeEnvelope
from .l4_handoff_speed import comfortable_brake
from .l4_junction_release import L4JunctionRelease
from .l4_road_profile import PROFILED_ROADS, L4RoadProfileDrive, build_road_profile, prepare_road_profiles
from .l4_roundabout_handoff import L4RoundaboutDrive, prepare_roundabout_profile
from .l4_settlement import ConnectedRouteEntry, L4Settlement, ROAD_TASKS, _NaturalRetry, rolling_control
from .l4_skip_policy import Refusal
from .lower_junction_turn import UnsignedJunctionDrive, unsigned_profile
from .overtake_task import LANE_GAP_BUFFER_M
from .params import VEH_LEN, VEH_W
from .park23_space import AXLE_OFFSET, approach, axle_pose
from .park23_trial import SweptParking23
from .parking_maneuver import obstacle_shapes
from .parking_plan import VehicleFootprint, to_local
from .path_tools import AdaptivePurePursuit, PathTools, project_segment
from .route_epoch_recovery import ParkedWindow, RouteEpochRecovery
from .tasks import FollowTask, TaskOutput, VEHICLE_TYPES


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
            if element.name == "环岛驶入、驶出":
                profiles[index] = prepare_roundabout_profile(task, fit_mapped_turns=self.scene_key == "lianxu3")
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
            if at_previous and 3. < gap <= 2. * car.length:
                ready = self._connected_parking_pose(task, msg, st)
                if ready is not None:
                    self.evidence["parking_connected_entry"] = {"origin": self.natural_source_pose, "stopped_xy": xy,
                                                               "distance_to_marker_m": gap, "lane":ready[1]}
                    return self._activate(task, msg, st, now, ready)
                clock = msg.scene_status.used_time
                if self.stop.ready(1., 6) and 1. <= clock < msg.scene_status.time_limit - 4.:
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
            self.parker = SweptParking23(geometry, element.end_point, directory)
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
    """Accept a first route sample ahead of the spawn marker on the same directed line."""

    opening = None
    section = None
    following_prefix = None

    def bind(self, task, *, following_approach=False):
        self.following_prefix = None
        if following_approach:
            self.task = task
            for index, current in enumerate(task.elements[1:], 1):
                previous = task.elements[index - 1]
                if current.name != "车辆跟随" or previous.name != "匝道行驶":
                    continue
                source = super()._locate_route(task.sections, previous)
                receiving = super()._locate_route(task.sections, current)
                if source is None or receiving is None or source[1] is not receiving[1]:
                    continue
                number, path, lo, hi = receiving
                if 0. <= lo - source[3] <= 3.:
                    begin = max(source[2], source[3] - VEH_LEN / 2.)
                    self.following_prefix = current, index - 1, (number, path, begin, hi)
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
        if self.following_prefix is not None:
            target, previous, approach = self.following_prefix
            if element is target and previous in self.task.elements_completed:
                return approach
        return super()._locate_route(sections, element)

    def _distance_to_start(self, task, st, element):
        if self.section is not None and element is self.opening:
            return math.dist((st.x, st.y), self.section[1].pts[0])
        return super()._distance_to_start(task, st, element)


class _L3ReceivingLaneStop:
    """Require a sustained receiving gap during a yield and verify Park from rest."""

    def __init__(self, drive, *, task=None, evidence=None):
        self.drive = drive
        self.park_window = None
        self.yielding = False
        self.clear_since = None
        self.task = task
        self.evidence = evidence

    def __getattr__(self, name):
        return getattr(self.drive, name)

    def step(self, msg, st, now):
        car = msg.main_vehicle
        if self.park_window is None:
            raw = float(msg.scene_status.used_time)
            dt = st.sim_t - self.last_sim
            fresh = (self.last_position is not None and 0. < dt <= .20 and 0. < raw - self.last_clock <= .20
                     and 0. < now - self.last_frame_wall <= .25)
            out, refusal = self.drive.step(msg, st, now)
            if out.failure or out.done or refusal is not None:
                self.clear_since = None
                return out, refusal
            waiting = out.note == "Waiting for a clear receiving lane"
            self.yielding |= waiting and st.v >= .06 and car.gear == GearMode.DRIVE
            if ((waiting or self.yielding) and abs(st.v) < .06
                    and st.a <= .30
                    and car.gear == GearMode.DRIVE and car.brake >= .08 and car.throttle <= .002):
                self.yielding = False
                self.clear_since = None
                self.park_origin = st
                self.service_stop = ParkedWindow()
                self.park_window = ParkedWindow()
                self.receiving_window = ParkedWindow()
                control = VehicleControl(gear=GearMode.DRIVE, brake=.13)
                return TaskOutput(control, note="Settling on the service brake before Park"), None
            if self.yielding:
                return self._rolling_yield(msg, st, now, raw, dt, fresh, waiting, out), None
            return out, refusal

        raw = float(msg.scene_status.used_time)
        origin = self.park_origin
        control = VehicleControl(gear=car.gear, brake=.13)
        dx, dy = st.x - origin.x, st.y - origin.y
        along = dx * math.cos(origin.yaw) + dy * math.sin(origin.yaw)
        valid = (0. < st.sim_t - self.last_sim <= .20 and 0. < raw - self.last_clock <= .20
                 and 0. < now - self.last_frame_wall <= .25
                 and math.hypot(dx, dy) <= .025 and along >= -.012
                 and abs(_angle_difference(st.yaw, origin.yaw)) <= math.radians(1.)
                 and abs(st.v) <= .12 and car.throttle <= .002 and car.brake >= .02
                 and car.gear in (GearMode.DRIVE, GearMode.PARKING))
        path = self.controller.path
        local = replace(st, s=path.project(st.x, st.y)[0]) if valid else st
        if not valid or not self.guard.legal_footprint(local) or not self.guard.can_stop(msg, local, path, abs(st.v)):
            return TaskOutput(control, failure="Receiving-lane stop lost confirmed pose, brake or clearance"), None
        previous_pose = self.last_position
        dt = st.sim_t - self.last_sim
        self.drive._remember_motion(st, raw, now)
        if self.service_stop is not None:
            xy = st.x, st.y
            first = self.service_stop.first
            stationary = (car.gear == GearMode.DRIVE and car.brake >= .08
                          and math.dist(xy, previous_pose) <= min(.0025, .075 * dt)
                          and (first is None or math.dist(xy, first[2]) <= .004))
            self.service_stop.add(now, st, stationary, raw)
            if self.service_stop.ready(.20, 6):
                self.service_stop = None
                request = VehicleControl(gear=GearMode.PARKING, brake=.13)
                return TaskOutput(request, note="Confirm Park while the receiving lane is occupied"), None
            if st.sim_t - origin.sim_t >= 1.2:
                return TaskOutput(control, failure="Service-brake standstill was not confirmed before Park"), None
            return TaskOutput(control, note="Settling on the service brake before Park"), None
        self.park_window.add(now, st, RouteEpochRecovery._park_feedback(msg, st), raw)
        # Keep the Park request pending through the Drive echo. Countermanding
        # it before the actual gear changes causes repeated brake engagement.
        control = VehicleControl(gear=GearMode.PARKING, brake=.13 if abs(st.v) >= .06 else 0.)
        parked = self.park_window.ready(.60, 8)
        if parked and self.task is not None:
            task, self.task = self.task, None
            plan = _l3_change_after_stationary_vehicle(task, msg, st, self.controller.goal)
            if plan is not None:
                path, stationary, merge = plan
                params = replace(self.controller.sp, v_cruise=min(2.5, self.controller.sp.v_cruise))
                self.drive.controller = type(self.controller)(path, self.controller.goal, params)
                self.drive.lane_change = _L3ReceivingLaneAlongPath(self.lane_change, stationary)
                self.drive.started = False
                self.drive.drive_at = now
                self.drive.since_progress = st.sim_t
                self.drive.anchor = 0.
                self.park_window = None
                self.evidence["l3_change_after_stationary_vehicle"] = {"obstacle": stationary, "merge_xy": merge}
                return TaskOutput(control, note="Verified parked start for a lane change after the stationary vehicle"), None
        self.receiving_window.add(now, st, parked and self.lane_change.clear(msg, local), raw)
        if parked:
            if self.receiving_window.ready(1., 20):
                self.park_window = None
                self.drive.started = False
                self.drive.drive_at = now
            elif st.sim_t - origin.sim_t >= 5.:
                return TaskOutput(control, note="Receiving lane stayed obstructed after a verified stop"), Refusal.STALLED
        elif st.sim_t - origin.sim_t >= 4.:
            return TaskOutput(control, failure="Park feedback was not confirmed at the receiving-lane stop"), None
        return TaskOutput(control, note="Stay stopped while checking receiving traffic"), None

    def _rolling_yield(self, msg, st, now, raw, dt, fresh, waiting, out):
        car = msg.main_vehicle
        clear = (fresh and not waiting and out.v_target > 0. and st.v >= .06
                 and car.gear == out.vc.gear == GearMode.DRIVE)
        if clear:
            if self.clear_since is None:
                self.clear_since = now, st.sim_t, raw
            wall, sim, used = self.clear_since
            if min(now - wall, st.sim_t - sim, raw - used) >= 1.:
                self.yielding = False
                self.clear_since = None
                return out
        else:
            self.clear_since = None
            if not waiting and (out.v_target <= 0. or out.vc.gear != GearMode.DRIVE):
                return out

        brake = .13
        if fresh and .06 <= st.v <= 3.2 and car.brake < .06 and car.gear == GearMode.DRIVE:
            path = self.controller.path
            local = replace(st, s=path.project(st.x, st.y)[0])
            if self.guard.can_stop(msg, local, path, st.v, reaction_s=REACTION_S + .20, decel=1.2):
                brake = max(.020, comfortable_brake(st, car, 0., dt))
        control = VehicleControl(gear=car.gear, brake=brake, left_blinker_on=out.vc.left_blinker_on,
                                 right_blinker_on=out.vc.right_blinker_on)
        return TaskOutput(control, note="Yield until the receiving gap is sustained")


class _L3RampDrive(L4RoadProfileDrive):
    """Release the pedal when movement first confirms the ramp's drive torque."""

    def __init__(self, profile, goal, sp):
        super().__init__(profile, goal, sp)
        self.breakaway = False

    def _launch(self, msg, st, target, dt, output):
        car = msg.main_vehicle
        self.breakaway = (car.gear == GearMode.DRIVE and target >= .35
                          and st.v > .012 and st.a > .30
                          and (self.breakaway or car.throttle >= .012))
        if not self.breakaway:
            return super()._launch(msg, st, target, dt, output)
        self.launch_pedal = 0.
        output.vc.throttle = 0.
        output.vc.brake = .024 if st.v >= .04 and st.a > 1. else 0.
        output.note = "Meter the L3 ramp breakaway torque"


class _L3FollowingDrive(FollowTask):
    """Keep the observed drive response across a verified rolling handoff."""

    def inherit_upper_response(self, speed):
        self.ctrl.lon = RegimeAdaptiveLongitudinal(self.ctrl.lon)
        self.ctrl.lon.sync_to(speed)
        self.ctrl.lon._launched = speed >= .45
        self.ctrl.lon.mode = "gear2"

    def step(self, msg, st, dt):
        if isinstance(self.ctrl.lon, RegimeAdaptiveLongitudinal):
            self.ctrl.lon.observe_drive_feedback(msg.main_vehicle, st.v, st.a)
        return super().step(msg, st, dt)


def _stationary_vehicle(obj):
    shape = (obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width)
    if (obj.type in VEHICLE_TYPES and obj.vel_x == obj.vel_y == 0.
            and all(map(math.isfinite, shape)) and min(shape[3:]) > 0.):
        return obj.id, *shape
    return None


class _L3ReceivingLaneAlongPath:
    def __init__(self, receiving, stationary):
        self.receiving = receiving
        self.stationary = stationary
        self.left = receiving.left

    def clear(self, msg, local):
        # The certified path passes this stationary footprint before changing lanes.
        # The live stopping sweep still receives every SDK object.
        nearby = [obj for obj in msg.obstacles if _stationary_vehicle(obj) != self.stationary]
        return self.receiving.clear(SimpleNamespace(obstacles=nearby), local)


def _l3_change_after_stationary_vehicle(task, msg, st, goal):
    car = msg.main_vehicle
    if not all(math.isfinite(v) and v > 0. for v in (car.length, car.width)) or not -.06 <= st.v <= 2.6:
        return None
    body = VehicleFootprint(car.length, car.width)
    road = ForwardEnvelope(task.static, body)
    source = road.lane_at(st)
    destination = road.lane_at(replace(st, x=goal.x, y=goal.y))
    guard = MarkedLaneChangeEnvelope(task.static, body, source, destination)
    if guard.dividers is None:
        return None
    source_axis = next(item[3] for item in guard.lanes if item[:2] == source)
    _, _, receiving_width, receiving_axis, _ = next(item for item in guard.lanes if item[:2] == destination)
    start_s = source_axis.project(st.x, st.y)[0]
    start_on_receiver = receiving_axis.project(st.x, st.y)[0]
    finish_s = receiving_axis.project(goal.x, goal.y)[0]
    if finish_s + body.length > receiving_axis.length:
        return None
    blocked = []
    for obj in msg.obstacles:
        signature = _stationary_vehicle(obj)
        if signature is None:
            continue
        station, lateral, heading = receiving_axis.project(obj.pos_x, obj.pos_y)
        angle = _angle_difference(-math.radians(obj.ori_z), heading)
        half_length = (obj.length * abs(math.cos(angle)) + obj.width * abs(math.sin(angle))) / 2.
        half_width = (obj.width * abs(math.cos(angle)) + obj.length * abs(math.sin(angle))) / 2.
        if start_on_receiver < station < finish_s and abs(lateral) + half_width <= receiving_width:
            blocked.append((obj, signature, half_length))
    if len(blocked) != 1:
        return None
    obj, stationary, half_length = blocked[0]
    merge_s = source_axis.project(obj.pos_x, obj.pos_y)[0] + half_length + body.length / 2. + LANE_GAP_BUFFER_M
    if not start_s < merge_s < source_axis.length:
        return None
    merge = guard.route_pose(source_axis, st, merge_s)
    finish = guard.route_pose(receiving_axis, st, finish_s)
    legs = (approach(axle_pose((st.x, st.y, st.yaw)), axle_pose((merge.x, merge.y, merge.yaw))),
            approach(axle_pose((merge.x, merge.y, merge.yaw)), axle_pose((finish.x, finish.y, finish.yaw))))
    if any(leg is None for leg in legs):
        return None
    samples = [sample for leg in legs for sample in leg.samples[:-1:3]] + [legs[-1].samples[-1]]
    points = [(x + AXLE_OFFSET * math.cos(yaw), y + AXLE_OFFSET * math.sin(yaw)) for x, y, yaw, _ in samples]
    # Keep a verified receiver tangent through the stopping distance beyond the checkpoint.
    path = RoutePath(points + _slice(receiving_axis, finish_s, finish_s + body.length)[1:])
    if guard.audit_route(path, st) is not None:
        return None
    checkpoint = path.project(goal.x, goal.y)[0]
    steps = math.ceil(checkpoint)
    for i in range(steps + 1):
        station = checkpoint * i / steps
        pose = replace(guard.route_pose(path, st, station), s=station, e=0.)
        if not guard.can_stop(msg, pose, path, 2.6):
            return None
    return path, stationary, (merge.x, merge.y)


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
        if scene == "lianxu3":
            self.road_tasks = {**self.road_tasks, "车辆跟随": _L3FollowingDrive}
        self.entry = _OpeningEntry()
        self.evidence.update(scene=scene)

    def _activate(self, task, msg, st, now, readiness, *, rolling=False):
        upper_response = rolling and self.natural_source_gear2
        out = super()._activate(task, msg, st, now, readiness, rolling=rolling)
        if self.scene_key == "lianxu3" and self.active is not None and self.refusal is None:
            if task.elements[self.index].name == "车辆变道":
                self.active = _L3ReceivingLaneStop(self.active, task=task, evidence=self.evidence)
            elif upper_response and isinstance(self.active.controller, _L3FollowingDrive):
                self.active.controller.inherit_upper_response(st.v)
        return out

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        source = self.active
        if (self.scene_key == "lianxu3" and sdk_running and source is not None and source.started
                and isinstance(source.controller, _L3FollowingDrive) and self.pending is None
                and self.refusal is None and self.fatal is None and task.observed_index == self.index + 1
                and task.observed_index < len(task.elements)):
            target = task.elements[task.observed_index]
            if target.name == "车辆变道" and self.entry._matches(target, msg.scene_status):
                drivetrain = source.controller.ctrl.lon
                self.natural_source_gear2 = (
                    isinstance(drivetrain, RegimeAdaptiveLongitudinal) and drivetrain.mode == "gear2")
        out = super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        current = self.index
        if (self.scene_key == "lianxu3" and out.note == "L4 路口后接收车道" and not out.failure
                and current + 1 < len(task.elements) and task.elements[current + 1].name == "匝道行驶"
                and out.vc.gear == msg.main_vehicle.gear == GearMode.DRIVE
                and out.vc.throttle == 0. and 0. < out.vc.brake < .018
                and msg.main_vehicle.brake <= .002 and st.v > out.v_target + .15 and st.a > .15):
            # The requested service brake is still below the actuator deadband.
            out.vc.brake = .018
        return out

    def prepare(self, task):
        self.entry.bind(task, following_approach=self.scene_key == "lianxu3")
        super().prepare(task)
        state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
        for index, element in enumerate(task.elements):
            if element.name not in self.profiled_roads:
                continue
            profiles = task.later_road_profiles
            if index in profiles and not isinstance(profiles[index], str):
                if self.scene_key == "lianxu3" and element.name == "匝道行驶":
                    profile = profiles[index]
                    # Archived stop sweeps cleared the mapped bends at 4.25
                    # and the clipped checkpoint at 2.0.
                    profile.straight_ceiling = 4.25
                    distance = np.maximum(0., profile.cumulative[-1] - profile.cumulative - 6.)
                    terminal_cap = np.sqrt(2.0**2 + 2. * .65 * distance)
                    profile.speed = np.minimum(profile.speed, np.minimum(profile.straight_ceiling, terminal_cap))
                    profile.evidence.update(
                        straight_speed_ceiling_mps=profile.straight_ceiling,
                        planned_speed_ceiling_mps=round(float(max(profile.speed)), 3),
                        planned_time_s=round(profile.travel_time(profile.cumulative, profile.speed), 3),
                    )
                    self.profile_drivers = {**self.profile_drivers, element.name: _L3RampDrive}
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
            if (self.scene_key == "lianxu3" and element.name == "连续转弯"
                    and isinstance(profiles[index], str)):
                try:
                    profiles[index] = unsigned_profile(task.static, VehicleFootprint(VEH_LEN, VEH_W),
                                                       RoutePath(_slice(path, lo, hi)), state, task.sp)
                except ValueError as error:
                    profiles[index] += f"; {error}"
                else:
                    self.profile_drivers = {**self.profile_drivers, element.name: UnsignedJunctionDrive}
        self.evidence["profile_preflight"] = [
            {"element": index + 1, "name": task.elements[index].name,
             **({"refusal": p} if isinstance(p, str) else {"planned_time_s": p.evidence["planned_time_s"]})}
            for index, p in sorted(task.later_road_profiles.items())]
