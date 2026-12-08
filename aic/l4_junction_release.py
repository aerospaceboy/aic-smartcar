"""Isolated L4 straight-junction handoff to the verified scene 18 controller."""

from dataclasses import replace
import math
from types import SimpleNamespace

from metacar import GearMode, VehicleControl

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .l4_forward_envelope import ForwardEnvelope, LINE_MARGIN_M
from .l5_junction_survey import L5GuardedJunctionSurvey
from .signal18_release import SignalRelease18Task
from .signal25_camera import signal_mount
from .tasks import TaskOutput, read_speed_limit


class _ProtectedCrossing(ForwardEnvelope):
    def __init__(self, static, body, signal):
        self.path = signal.path
        self.line_s, approach = signal._site
        receiving = signal._downstream
        self.mouth_s = self.path.project(*receiving.path.pts[0])[0]
        self.width = receiving.width
        origin = self.path.point_at(self.line_s)
        end = self.path.point_at(self.mouth_s)
        self.heading = math.atan2(end[1] - origin[1], end[0] - origin[0])
        candidates = [lane for lane in signal._roads[approach].lanes if lane.width > 0 and lane.path_points
                      and math.dist((lane.path_points[-1].x, lane.path_points[-1].y), origin) <= .75]
        if len(candidates) != 1 or not self.line_s < self.mouth_s <= self.line_s + 60.0:
            raise ValueError("停止线和接收车道之间缺少唯一的直行连接")
        self.width = min(self.width, candidates[0].width)
        side_limit = self.width / 2 - body.width / 2 - LINE_MARGIN_M
        span = self.mouth_s - self.line_s
        if side_limit <= 0 or any(
            abs((x - origin[0]) * math.sin(self.heading) - (y - origin[1]) * math.cos(self.heading)) > side_limit
            for i in range(math.ceil(span) + 1)
            for x, y in (self.path.point_at(self.line_s + min(i, span)),)
        ):
            raise ValueError("公开连接路径没有足够的直行整车净空")
        super().__init__(static, body, permitted_stop_roads=(approach, receiving.road_id))

    def lane_at(self, st, candidates=None):
        s, e, _ = self.path.project(st.x, st.y)
        if self.line_s <= s <= self.mouth_s:
            yaw_error = _angle_difference(st.yaw, self.heading)
            half_width = (self.body.width * abs(math.cos(yaw_error))
                          + self.body.length * abs(math.sin(yaw_error))) / 2
            if abs(yaw_error) <= math.radians(12) and abs(e) + half_width + LINE_MARGIN_M <= self.width / 2:
                return "junction", "protected_straight"
            return None
        return super().lane_at(st, candidates)


class L4JunctionRelease(L5GuardedJunctionSurvey):
    def __init__(self):
        super().__init__()
        self.front_stop_buffer_m = SignalRelease18Task.front_stop_buffer_m
        self.release_task = self.crossing_guard = self.approach_guard = None
        self.camera_frames = ()
        self.evidence["mode"] = "l4-protected-junction-release"

    def receive_camera(self, frames):
        self.camera_frames = frames

    def in_release_zone(self, local):
        release = self.release_task
        return release is not None and self.drive_ack_at is not None and local.s >= release._site[0] - 18.0

    def _bind(self, task, msg, st):
        refusal = super()._bind(task, msg, st)
        if refusal:
            return refusal
        probe = self.signal
        limit = min(5.3, task.sp.v_cruise)
        static = SimpleNamespace(route=[SimpleNamespace(x=x, y=y) for x, y in probe.path.pts],
                                 roads=task.static.roads)
        self.release_task = SignalRelease18Task(probe.path, probe.goal, replace(task.sp, v_cruise=limit), static=static)
        self.release_task._site = probe._site
        self.release_task._downstream = probe._downstream
        try:
            self.crossing_guard = _ProtectedCrossing(task.static, self.body, self.release_task)
            crossing = RoutePath(_slice(probe.path, probe._site[0] - self.body.length,
                                        self.crossing_guard.mouth_s + self.body.length))
            bad_station = self.crossing_guard.audit_route(crossing, st)
            if bad_station is not None:
                raise ValueError(f"直行连接中整车标线检查未通过，局部 {bad_station:.2f} 米")
        except ValueError as error:
            self.evidence["crossing_geometry_refusal"] = str(error)
            self.release_task = None
            return ""
        self.approach_guard = ForwardEnvelope(task.static, self.body)
        return ""

    def _obstacle_message(self, msg, local):
        release = self.release_task
        lane = release._downstream
        _, mast = signal_mount(msg, lane, *lane.path.pts[0], self.crossing_guard.heading)
        if mast is None or not release.optics.arm_clear or local.sim_t - release.optics.last_assembly > .55:
            return msg
        # The calibrated camera verified the overhead clearance. The roadside
        # post still participates in the full-body stopping envelope.
        pole = min(mast.length, mast.width) + .30
        obstacles = [obj.model_copy(update={"length": pole, "width": pole}) if obj is mast else obj
                     for obj in msg.obstacles]
        return msg.model_copy(update={"obstacles": obstacles})

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        release = self.release_task
        if release is None:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        local = self._state(st)
        if not self.in_release_zone(local):
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)

        previous = self.last_state
        dt = local.sim_t - previous.sim_t if previous is not None else 1 / 30
        status = msg.scene_status
        if (self.refusal or not sdk_running or not self._matches(task.elements[self.target_index], status)
                or not 0 < dt <= .20 or not math.isfinite(status.used_time)
                or self.last_clock is not None and status.used_time < self.last_clock
                or status.used_time + 4.0 >= status.time_limit
                or not -.06 <= local.v <= release.limit + .35 or abs(local.e) > .65):
            return self._hold_after_refusal(task, msg, st, now, self.refusal or "路口定位、速度或时钟保护触发")
        self.last_state, self.last_clock = local, status.used_time
        car = msg.main_vehicle
        posted = read_speed_limit(msg)
        if posted is not None:
            release.limit = min(release.limit, posted * release.sp.speed_ratio)
        if release.rear_clearance is not None and local.s - car.length / 2 >= self.crossing_guard.mouth_s:
            target = min(3.6, release.limit, release.ctrl.taper_speed(local.d_goal))
            output = TaskOutput(release._drive(local, dt, target), v_target=target, note="L4 路口后接收车道")
        else:
            output = release.step_with_camera(msg, local, dt, self.camera_frames)
        self.signal.signal_context = release.signal_context
        current = release.pending[0] if release.pending is not None else {}
        report = release.acceptance["signal18_release"]
        self.evidence.update(junction_release=report, last_release_sample=current,
                             junction_crossing_authorized=bool(report["crossing"] and
                                                               report["crossing"]["certified_prior_command"] and
                                                               report["crossing"]["phase"] == "GREEN"))
        permitted = release.cross_permitted or self.evidence["junction_crossing_authorized"]
        guard = self.crossing_guard if permitted else self.approach_guard
        conflict = guard.first_stop_conflict(self._obstacle_message(msg, local), local, release.path, max(local.v, .35))
        if conflict is not None:
            self.evidence["stopping_guard"] = conflict
            release.cross_permitted = False
            output = TaskOutput(VehicleControl(gear=car.gear, brake=.13), note="L4 路口整车制动保护")
        if self.entry._stopped(msg, st) and output.vc.gear == GearMode.PARKING:
            if self.stationary_sdk_since is None:
                self.stationary_sdk_since = local.sim_t
            elif local.sim_t - self.stationary_sdk_since >= self.observation_seconds:
                self.evidence["stationary_dynamic_evidence_complete"] = True
                return self._hold_after_refusal(task, msg, st, now, "完整观测窗内未取得路口通行授权")
        else:
            self.stationary_sdk_since = None
        return output
