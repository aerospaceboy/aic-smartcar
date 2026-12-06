"""Stationary training probe for the public skip and retry transition."""

from __future__ import annotations

import hashlib
import json
import math

from .continuous import _GOAL_TOL, ContinuousRecoveryProbe, _angle_difference
from .path_tools import project_segment
from .tasks import TaskOutput


class ContinuousSkipRetryProbe(ContinuousRecoveryProbe):
    """One skip, then at most one retry of the acknowledged next element."""

    def __init__(self):
        super().__init__("skip")
        self.evidence.update(mode="skip-retry-route", route_samples=[])
        self.target_route = None
        self.next_sample_at = None
        self.skip_hold_since = None
        self.retry_at = None
        self.retry_clock = None
        self.retry_confirmed_at = None
        self.retry_stop_since = None

    def record_control_sent(self):
        super().record_control_sent()
        if self.evidence["state"] == "waiting_for_retry_evidence":
            self.evidence["retry_frame_send_completed"] = True

    def record_stream_end(self, event):
        if self.evidence["state"] in {"requesting_retry", "waiting_for_retry_evidence", "retry_pose_observed"}:
            self.evidence.update(state="stream_ended_during_retry_probe", sdk_end=event)
        else:
            super().record_stream_end(event)

    @staticmethod
    def _locate_route(sections, element):
        start = element.start_point.x, element.start_point.y
        end = element.end_point.x, element.end_point.y
        entries = []
        for index, section in enumerate(sections):
            path = section.path
            start_s, end_s = path.project(*start)[0], path.project(*end)[0]
            if (end_s > start_s + _GOAL_TOL and math.dist(path.point_at(start_s), start) <= _GOAL_TOL and
                    math.dist(path.point_at(end_s), end) <= _GOAL_TOL):
                entries.append((index, path, start_s, end_s))
        return entries[0] if len(entries) == 1 else None

    def _sample(self, label, task, msg, st):
        points = [[p.x, p.y, p.z] for p in msg.trajectory]
        target = task.elements[self.target_index]
        row = self._pose(st, msg)
        row.update(label=label, start_distance_m=round(task._distance(st.x, st.y, target.start_point), 3),
                   yaw_deg=round(math.degrees(st.yaw) % 360, 3), acceleration_mps2=round(st.a, 3),
                   trajectory_point_count=len(points), next_route_distance_m=None)
        if self.target_route is not None:
            _, path, start_s, end_s = self.target_route
            projected = project_segment(path, st.x, st.y, start_s, end_s)
            if projected is not None:
                s, _, heading = projected
                row.update(next_route_s_m=round(s, 3), next_route_distance_m=round(math.dist(path.point_at(s), (st.x, st.y)), 3),
                           next_route_heading_error_deg=round(abs(math.degrees(_angle_difference(st.yaw, heading))), 3))
        if points:
            row["trajectory_sha256"] = hashlib.sha256(json.dumps(points, separators=(",", ":")).encode()).hexdigest()
            row["trajectory_bounds_xyz"] = [points[0], points[-1]]
            row["trajectory_max_step_m"] = round(max((math.dist(a, b) for a, b in zip(points, points[1:])),
                                                     default=0.0), 3)
            archive = self.evidence.setdefault("trajectory_snapshots", {})
            if len(archive) < 5:
                archive.setdefault(row["trajectory_sha256"], points)
        self.evidence["route_samples"].append(row)
        return row

    def _after_confirmation(self, api, task, msg, st, control, parked, now):
        if self.retry_at is not None:
            return self._wait_for_retry(task, msg, st, control, parked, now)
        if self.next_sample_at is None:
            static = api.get_scene_static_data()
            target = task.elements[self.target_index]
            if static is task.static:
                self.target_route = self._locate_route(task.sections, target)
            if self.target_route is not None:
                index, _, start_s, end_s = self.target_route
                self.evidence["directed_sdk_route_section"] = {
                    "section": index + 1, "start_s_m": round(start_s, 3), "end_s_m": round(end_s, 3),
                }
            self.evidence["static_map_is_initial_sdk_object"] = static is task.static
            self._sample("skip_acknowledged", task, msg, st)
            self.next_sample_at = now + 0.3
        elif now >= self.next_sample_at and len(self.evidence["route_samples"]) < 4:
            self._sample("observe_after_skip", task, msg, st)
            self.next_sample_at = now + 0.3

        status = msg.scene_status
        target = task.elements[self.target_index]
        if not self._matches(target, status):
            return self._finish(control, "next_element_changed", "跳关后的SDK元素未保持一致，继续制动并退出")
        raw = float(status.used_time)
        parked_at_previous_pose = (parked and
                                   math.dist(self.evidence["request_pose"]["xy_m"], (st.x, st.y)) <= 0.30)
        if parked_at_previous_pose:
            if self.skip_hold_since is None:
                self.skip_hold_since = now
        else:
            self.skip_hold_since = None
        if now - self.confirmed_at >= 2.5:
            return self._finish(control, "skip_confirmed_no_retry", "已记录跳关，没有成立的原地错位证据")
        if self.skip_hold_since is None or now - self.skip_hold_since < 0.60 or raw < 0.35:
            return TaskOutput(control, note="已跳关，停车核对下一元素的SDK路线和位姿")
        sample = self._sample("before_possible_retry", task, msg, st)
        distance = sample["next_route_distance_m"]
        if distance is None or distance <= 5.0 or sample["start_distance_m"] <= 5.0:
            return self._finish(control, "skip_confirmed_no_retry", "缺少下一元素与当前位置明确错位的公开证据")
        deadline = float(status.time_limit)
        if 0 < deadline <= raw + 3.0:
            return self._finish(control, "skip_confirmed_no_retry", "下一元素接近自动重开时限")
        self.retry_at, self.retry_clock = now, raw
        self.evidence.update(state="requesting_retry", sdk_calls=2, retry_request=sample)
        api.retry_level()
        self.evidence["state"] = "waiting_for_retry_evidence"
        return TaskOutput(control, note="下一元素原地错位已核验，单次公开重开请求已排入本帧")

    def _wait_for_retry(self, task, msg, st, control, parked, now):
        target = task.elements[self.target_index]
        status = msg.scene_status
        if not self._matches(target, status):
            return self._finish(control, "retry_element_changed", "重开后SDK元素与请求不符，继续制动并退出")
        if self.retry_confirmed_at is None:
            raw = float(status.used_time)
            if (self.evidence.get("retry_frame_send_completed") and
                    raw <= 1.5 and raw + 0.10 < self.retry_clock and
                    task._distance(st.x, st.y, target.start_point) <= _GOAL_TOL):
                self.retry_confirmed_at = now
                first = self._sample("retry_clock_and_start_confirmed", task, msg, st)
                self.evidence.update(state="retry_pose_observed", retry_confirmation=first)
            elif now - self.retry_at >= 3.0:
                return self._finish(control, "retry_unconfirmed", "重开后未同时观测到SDK时钟回退和公开起点")
        if self.retry_confirmed_at is not None:
            confirmed_xy = self.evidence["retry_confirmation"]["xy_m"]
            if parked and math.dist(confirmed_xy, (st.x, st.y)) <= 0.30:
                if self.retry_stop_since is None:
                    self.retry_stop_since = now
            else:
                self.retry_stop_since = None
            if self.retry_stop_since is not None and now - self.retry_stop_since >= 0.12:
                self._sample("parked_after_retry", task, msg, st)
                return self._finish(control, "retry_confirmed_parked", "公开重开已核验，完整保留总时钟，驻车结束取证")
            if now - self.retry_confirmed_at >= 3.0:
                return self._finish(control, "retry_stop_unconfirmed", "已核验重开位姿，未观察到持续P挡反馈")
        return TaskOutput(control, note="保持停车，等待公开重开的时钟与起点")
