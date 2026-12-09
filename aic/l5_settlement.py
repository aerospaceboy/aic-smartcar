"""Candidate L5 training dispatch using public element identity and verified route handoffs."""

import math
from dataclasses import replace

from metacar import GearMode

from .continuous import _VERTICAL_PARKING_NAMES, _slice
from .geometry import RoutePath
from .controller import VehicleState
from .l4_axle_geometry import AxleCenterPath
from .l4_junction_release import L4JunctionRelease
from .l4_road_profile import PROFILED_ROADS, build_road_profile, prepare_road_profiles
from .l4_roundabout_handoff import L4RoundaboutDrive, prepare_roundabout_profile
from .l4_settlement import ConnectedRouteEntry, L4Settlement, ROAD_TASKS, rolling_control
from .l4_skip_policy import Refusal
from .params import VEH_LEN, VEH_W
from .park23_trial import SweptParking23
from .parking_plan import VehicleFootprint
from .tasks import FollowTask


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
        controller = L4JunctionRelease()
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

    def bind(self, task):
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
        return super()._locate_route(sections, element)

    def _distance_to_start(self, task, st, element):
        if self.section is not None and element is self.opening:
            return math.dist((st.x, st.y), self.section[1].pts[0])
        return super()._distance_to_start(task, st, element)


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

    def prepare(self, task):
        self.entry.bind(task)
        super().prepare(task)
        state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
        for index, element in enumerate(task.elements):
            if element.name not in self.profiled_roads:
                continue
            profiles = task.later_road_profiles
            if index in profiles and not isinstance(profiles[index], str):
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
        self.evidence["profile_preflight"] = [
            {"element": index + 1, "name": task.elements[index].name,
             **({"refusal": p} if isinstance(p, str) else {"planned_time_s": p.evidence["planned_time_s"]})}
            for index, p in sorted(task.later_road_profiles.items())]
