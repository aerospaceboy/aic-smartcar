"""Opt-in L5 handoff to the existing stop-line observer after an actual failed element."""

from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

from metacar import GearMode, Vector3, VehicleControl

from .continuous import _angle_difference, _slice
from .continuous_recovery import ContinuousSkipRetryProbe
from .geometry import RoutePath
from .l3_recovery import L3GuardedRecovery
from .parking_maneuver import obstacle_shapes
from .parking_parallel import ParallelRoad
from .parking_plan import GeometricPlanner, VehicleFootprint, to_local
from .signal_diagnostics_25 import Signal25Diagnostics
from .signal_wait_25 import FRONT_STOP_BUFFER_M, SignalWait25Task
from .tasks import TaskOutput, read_speed_limit


L5_JUNCTION_SURVEY = "l5-junction-survey"
_FAILED_INDEX, _JUNCTION_INDEX = 4, 5
_OBSERVATION_SECONDS = 25.0


class L5GuardedJunctionSurvey(ContinuousSkipRetryProbe):
    """Observe one acknowledged skip, then stop before the verified L5 junction."""

    signal_task_type = SignalWait25Task

    def __init__(self, *, wide_signal_view=False):
        super().__init__()
        self.evidence.update(mode=L5_JUNCTION_SURVEY, junction_crossing_authorized=False, driving_resumed=False)
        self.front_stop_buffer_m = 9.4 if wide_signal_view else FRONT_STOP_BUFFER_M
        self.stationary_window = (8.0, 10.0) if wide_signal_view else (0.0, 3.0)
        self.observation_seconds = 42.0 if wide_signal_view else _OBSERVATION_SECONDS
        if wide_signal_view:
            self.evidence["wide_signal_view"] = {
                "requested_front_buffer_m": self.front_stop_buffer_m,
                "observation_window_m": self.stationary_window,
                "observation_seconds": self.observation_seconds,
                "purpose": "compare lamp visibility at the more distant stationary viewpoint",
            }
        self.entry = L3GuardedRecovery()
        self.signal = self.marking = self.capture = self._capture_input = None
        self.last_state = self.last_clock = self.stop_since = self.refusal = None
        self.stationary_sdk_since = None
        self.drive_request_at = self.drive_ack_at = None
        self.body = self.base_cruise = None
        self.sweep = GeometricPlanner(min_clearance=.26)

    @property
    def owns_control(self):
        # The continuous controller's old projection and failure remain in its evidence.
        # Only the separately verified stop task drives the junction approach.
        return self.failure_at is not None

    def configure_capture(self, out, geometry, save_image):
        self._capture_input = out / "signal25_diagnostics", geometry, save_image

    def record_stream_end(self, event):
        self.evidence["last_sdk_stream_event"] = event
        super().record_stream_end(event)

    def observe_camera(self, msg, frames):
        if self.capture is not None and self.last_state is not None:
            try:
                _, road = self.signal._site
                front_m = self.signal._observer._approach_distance(self.last_state, msg.main_vehicle, road)
                self.capture.observe(msg, self.last_state, frames, (road, front_m))
            except (AttributeError, TypeError, ValueError) as error:
                if self.capture.first_error is None:
                    self.capture.first_error = f"{type(error).__name__}: {error}"
            self.evidence["junction_diagnostics"] = self.capture.evidence

    def _prepare(self, task, msg, st):
        if (self.current_index != _FAILED_INDEX or len(task.elements) <= _JUNCTION_INDEX
                or task.elements[_FAILED_INDEX].name != "环形转弯"
                or task.elements[_JUNCTION_INDEX].name != "绿灯禁行"
                or not set(range(_FAILED_INDEX)).issubset(task.elements_completed)
                or not task.element_records[_FAILED_INDEX].timeout_observed):
            return "L5仅在前四个检查点有证据及第5环形转弯真实超时后启用"
        return super()._prepare(task, msg, st)

    def _after_confirmation(self, api, task, msg, st, control, parked, now):
        if self.target_route is None:
            if api.get_scene_static_data() is not task.static:
                return self._finish(control, "next_static_unverified", "跳关后未保持已核验的SDK公开地图对象")
            self.target_route = self._locate_route(task.sections, task.elements[self.target_index])
            if self.target_route is None:
                return self._finish(control, "junction_route_unverified", "缺少第6元素唯一合法SDK路线段")
            self.entry.moved_route = self.target_route
            self.entry.target_index = self.target_index
            self._sample("junction_skip_observed", task, msg, st)
            self.evidence["observed_skipped_element"] = {"index": 5, "rule_points": 0}

        if now - self.confirmed_at >= self.entry.timeout_s:
            return self._finish(control, "junction_entry_unverified", self.evidence.get("last_entry_refusal", "第6起点未稳定"))
        if self.parked_since is None or now - self.parked_since < .30 or msg.scene_status.used_time < .35:
            return TaskOutput(control, note="等待第6路口真实定位和连续P反馈")
        readiness, reason = self.entry._entry_geometry(task, msg, st)
        if readiness is None:
            self.evidence["last_entry_refusal"] = reason
            return TaskOutput(control, note=reason)
        return self._start_stop_line_survey(task, msg, st, control, readiness)

    def _start_stop_line_survey(self, task, msg, st, control, readiness):
        refusal = self._bind(task, msg, st)
        if refusal:
            self.signal = None
            return self._finish(control, "junction_binding_refused", refusal)

        try:
            if self._capture_input is None:
                raise ValueError("未配置第6元素本地公开证据归档")
            directory, geometry, save_image = self._capture_input
            self.capture = Signal25Diagnostics(directory, dict(geometry, route_xy=self.signal.path.pts), save_image,
                                               stationary_window=self.stationary_window)
        except (OSError, ValueError) as error:
            self.signal = None
            return self._finish(control, "junction_capture_unavailable", str(error))
        self._sample("verified_junction_stationary_entry", task, msg, st)
        self.evidence.update(state="junction_stop_line_survey", driving_resumed=True,
                             verified_entry_lane=readiness[1], marking=self.marking.evidence)
        return TaskOutput(control, note="第6路线、驻车和开放边界已核验；下一帧仅接近停止线")

    def _bind(self, task, msg, st):
        _, global_path, lo, hi = self.target_route
        path = RoutePath(_slice(global_path, lo, hi))
        local_static = SimpleNamespace(route=[Vector3(x, y, 0.0) for x, y in path.pts], roads=task.static.roads)
        self.signal = self.signal_task_type(path, task.elements[self.target_index].end_point, task.sp, static=local_static,
                                            front_stop_buffer_m=self.front_stop_buffer_m)
        local = self._state(st)
        car = msg.main_vehicle
        self.body = VehicleFootprint(car.length, car.width)
        site = self.signal._find_site(local, car)
        lane = self.signal._receiving_lane(*site) if site else None
        if site is None or lane is None or site[0] <= local.s + 15.0:
            return "第6停止线或同向接收车道无法唯一匹配，保持P挡"
        goal = Vector3(*path.point_at(site[0] - 12.0), 0.0)
        try:
            self.marking = ParallelRoad.bind(local_static, (st.x, st.y, st.yaw), goal, self.body)
        except ValueError as error:
            return str(error)
        xy = path.point_at(site[0])
        audit_s = self.marking.path.project(*xy)[0]
        if math.dist(xy, self.marking.path.point_at(audit_s)) > .75:
            return "按公开车道连接无法覆盖到第6进向停止线"
        self.signal._site = site
        self.signal._site_checked = True
        self.signal._downstream = lane
        self.base_cruise = self.signal.ctrl.lon.v_cruise
        self.evidence["junction_site"] = {"s_m": site[0], "xy": xy, "road_id": site[1],
                                          "receiving_road_lane": [lane.road_id, lane.lane_id]}
        return ""

    def _state(self, st):
        s, e, _ = self.signal.path.project(st.x, st.y)
        return replace(st, s=s, e=e, d_goal=max(0.0, self.signal.path.length - s))

    def _stopping_envelope_clear(self, msg, st, pose):
        distance = abs(st.v) * .16 + st.v**2 / 4.0  # existing parking stopping envelope
        ahead = st.x + distance * math.cos(st.yaw), st.y + distance * math.sin(st.yaw), st.yaw
        line_s = self.signal._site[0]
        furthest_corner = max(self.signal.path.project(*point)[0] for point in self.body.corners(*ahead))
        if (line_s - furthest_corner <= .30
                or not self.marking.stopping_envelope_safe(self.body, pose, st.v, 1.0, on_approach=True)):
            return False
        obstacles = obstacle_shapes(msg, pose)
        if not obstacles:
            return True
        prefix = self.sweep._straight_path(pose, ahead)
        if prefix:
            return self.sweep.path_collision_free(prefix, obstacles, self.body, step=.06)[0]
        return all(self.body.aabb_overlap(to_local(pose, shape)) >= self.sweep.min_clearance for shape in obstacles)

    def _hold_after_refusal(self, task, msg, st, now, reason):
        if self.refusal is None:
            self.refusal = reason
            self.stop_since = None
            self.evidence["junction_refusal"] = {"reason": reason, "pose": self._pose(st, msg)}
        control = self._safe_control(msg, st)
        if not self.entry._stopped(msg, st):
            self.stop_since = None
        elif self.stop_since is None:
            self.stop_since = now
        if self.stop_since is not None and now - self.stop_since >= .25:
            task.element_records[self.target_index].failure = self.refusal
            return self._finish(control, "junction_parked_after_refusal", self.refusal)
        return TaskOutput(control, note=self.refusal)

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.signal is None:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        local = self._state(st)
        previous = self.last_state
        dt = 1 / 30 if previous is None else max(.001, local.sim_t - previous.sim_t)
        self.last_state = local
        status = msg.scene_status
        raw = status.used_time
        if self.capture.first_error is not None:
            return self._hold_after_refusal(task, msg, st, now, "第6公开动态取证异常，驻车退出")
        if (self.refusal or not sdk_running or not self._matches(task.elements[self.target_index], status)
                or (self.last_clock is not None and raw < self.last_clock - .1)
                or (previous is not None and math.hypot(local.x - previous.x, local.y - previous.y) > 5.0)
                or (status.time_limit > 0 and status.time_limit - raw <= 4.0)):
            return self._hold_after_refusal(task, msg, st, now, self.refusal or "第6元素证据中断或临近时限")
        self.last_clock = raw
        pose = local.x, local.y, local.yaw
        direction = self.signal.path.project(*pose[:2])[2]
        if (abs(local.e) > .75 or abs(_angle_difference(local.yaw, direction)) > math.radians(12)
                or local.v < -.06 or not self._stopping_envelope_clear(msg, local, pose)):
            return self._hold_after_refusal(task, msg, st, now, "第6接近走廊、整车停止线或制动包络保护触发")

        if self.drive_ack_at is None:
            if self.drive_request_at is None:
                self.drive_request_at = now
            elif (msg.main_vehicle.gear == GearMode.DRIVE and abs(local.v) < .06
                  and msg.main_vehicle.throttle <= .002):
                self.drive_ack_at = now
                self.evidence["junction_drive_feedback"] = self._pose(st, msg)
            elif now - self.drive_request_at >= 2.0:
                return self._hold_after_refusal(task, msg, st, now, "第6接近未确认D挡反馈")
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="等待D挡反馈，制动且零油门")

        sign = read_speed_limit(msg)
        if sign is not None:
            self.signal.speed_limit = sign
        cap = self.signal.speed_limit * self.signal.sp.speed_ratio if self.signal.speed_limit is not None else self.base_cruise
        self.signal.ctrl.lon.v_cruise = min(cap, self.base_cruise)
        output = self.signal.step(msg, local, dt)
        if output.vc.throttle > 0 and msg.main_vehicle.gear != GearMode.DRIVE:
            return self._hold_after_refusal(task, msg, st, now, "接近过程中D挡反馈丢失")
        self.evidence["junction_stop_observation"] = self.signal.acceptance["signal_wait_25"]
        _, distance = self.signal.signal_context
        if self.entry._stopped(msg, st) and output.vc.gear == GearMode.PARKING:
            if self.stationary_sdk_since is None:
                self.stationary_sdk_since = local.sim_t
            stationary_duration = local.sim_t - self.stationary_sdk_since
            lower, upper = self.stationary_window
            in_stop_window = distance is not None and lower <= distance <= upper
            if stationary_duration >= 1.0 and not in_stop_window:
                return self._hold_after_refusal(task, msg, st, now, f"前车或保护使车辆在{lower:g}–{upper:g}米观测窗口之外停稳")
            if stationary_duration >= self.observation_seconds:
                self.evidence["stationary_dynamic_evidence_complete"] = True
                return self._hold_after_refusal(task, msg, st, now, "第6动态观测窗口结束，未取得通行授权")
        else:
            self.stationary_sdk_since = None
        return output
