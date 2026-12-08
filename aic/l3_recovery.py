"""Opt-in L3 training handoff. Existing controller, twice-bounded public skipping."""

import math
from dataclasses import replace

from metacar import GearMode, ObstacleType, VehicleControl

from .acceptance import RoadObservations
from .continuous import _angle_difference, _slice
from .continuous_recovery import ContinuousSkipRetryProbe
from .parking_marking import _oriented_border, _signed_clearance
from .parking_parallel import ParallelRoad
from .overtake import LaneGraph, lane_change_duration
from .overtake_task import OvertakeTask
from .parking_maneuver import StationaryParkingManeuver, obstacle_shapes, observed_slot
from .parking_plan import VehicleFootprint, to_local
from .path_tools import project_segment
from .signal_wait_25 import SignalWait25Task
from .tasks import AuditedParkTask, TaskOutput



class _L3VerticalManeuver(StationaryParkingManeuver):
    stop_target_m = 10.0

    def __init__(self, static):
        super().__init__()
        self.static = static

    def step(self, msg, st, dt, goal):
        if self.plan is not None or self.failure:
            return super().step(msg, st, dt, goal)
        self.slot = None
        self.fresh_slot = observed_slot(msg, goal)
        self.frame_slot_count = sum(o.type == ObstacleType.PARKING_SLOT and min(o.length, o.width) > 0 and
                                    math.hypot(o.pos_x - goal.x, o.pos_y - goal.y) <= 1.0 for o in msg.obstacles)
        car = msg.main_vehicle
        self.body = VehicleFootprint(car.length, car.width) if min(car.length, car.width) > 0 else None
        pose = st.x, st.y, st.yaw
        self.fresh_obstacles = obstacle_shapes(msg, pose)
        output = super().step(msg, st, dt, goal)
        if self.stationary and "park_confirmed" in self.stationary:
            self.stationary.setdefault("planning_frame_geometry", {
                "center_xy_yaw": pose,
                "matching_fresh_slots": self.frame_slot_count,
                "fresh_slot_corners": self.fresh_slot.slot_corners() if self.fresh_slot is not None else None,
                "obstacle_corners": self.fresh_obstacles,
            })
        return output

    def _planning_site_error(self, pose, target, distance):
        if self.frame_slot_count != 1:
            return "当前SDK帧没有唯一匹配的泊车矩形，保持停车"
        if self.body is None or not self.fresh_obstacles:
            return "驻车后邻障覆盖或车身数据未核验，保留停车"
        try:
            marking = ParallelRoad.bind(self.static, pose, target, self.body)
            marking.include_same_direction_side_edges(target)
        except ValueError as exc:
            return str(exc)
        self.marking = marking
        self.acceptance["marking_audit"] = marking.evidence
        return None


class _L3StationaryParkTask(AuditedParkTask):
    def __init__(self, path, goal, sp, static):
        super().__init__(path, goal, sp)
        self.maneuver = _L3VerticalManeuver(static)


class L3GuardedRecovery(ContinuousSkipRetryProbe):
    timeout_s = 4.0

    def __init__(self):
        super().__init__()
        self.evidence.update(mode="l3-guarded-recovery", skipped_elements=[])
        self.entry_since = None
        self.second_at = None
        self.second_ack = None
        self.moved_route = None
        self.lane_hold_at = None
        self.lane_still_at = None
        self.lane_request_at = None
        self.lane_ack_at = None
        self.final_resumed = False
        self.terminal_wait_at = None
        self.terminal_still_at = None
        self.terminal_failure_at = None

    @property
    def owns_control(self):
        return (super().owns_control or (self.lane_hold_at is not None and not self.final_resumed)
                or self.terminal_wait_at is not None)

    def _prepare(self, task, msg, st):
        if (self.current_index != 2 or len(task.elements) != 8 or
                task.elements[2].name != "连续转弯" or task.elements[3].name != "十字路口通行" or
                task.elements[4].name != "匝道行驶" or task.elements[5].name != "车辆跟随" or
                task.elements[6].name != "车辆变道" or "垂直" not in task.elements[7].name or {0, 1} - task.elements_completed or
                not task.element_records[2].timeout_observed):
            return "L3仅在前两检查点有实证及第3连续转弯实际超时后启用"
        return super()._prepare(task, msg, st)

    def record_control_sent(self):
        super().record_control_sent()
        if self.evidence["state"] == "second_skip_requested":
            self.evidence["second_skip_frame_send_completed"] = True
        elif self.evidence["state"] == "lane_change_skip_requested":
            self.evidence["lane_skip_frame_send_completed"] = True
        elif self.evidence["state"] == "terminal_skip_requested":
            self.evidence["terminal_skip_frame_send_completed"] = True

    def record_stream_end(self, event):
        self.evidence["last_sdk_stream_event"] = event
        if (self.evidence["state"] == "terminal_skip_requested" and event == "platform_end" and
                self.evidence.get("terminal_skip_frame_send_completed")):
            self.evidence.update(state="terminal_platform_end_observed", official_score=None)
        else:
            super().record_stream_end(event)

    def _record_skip(self, index, task, msg, st):
        previous, active = task.elements[index], task.elements[index + 1]
        if not any(row["element_index"] == index + 1 for row in self.evidence["skipped_elements"]):
            self.evidence["skipped_elements"].append({
                "element_index": index + 1, "sdk_name": previous.name, "next_sdk_name": active.name,
                "observed_advance": self._pose(st, msg), "rule_points": 0,
            })
        self.evidence["continuous_time_bonus_eligible"] = False

    @staticmethod
    def _covered_lane(task, pose, body):
        corners = body.corners(*pose)
        candidates = []
        for road in task.static.roads:
            if road.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
                continue
            for lane in road.lanes:
                if len(lane.path_points) < 2:
                    continue
                a, b = lane.path_points[0], lane.path_points[-1]
                if (min(a.x, b.x) > pose[0] + 25.0 or max(a.x, b.x) < pose[0] - 25.0 or
                        min(a.y, b.y) > pose[1] + 25.0 or max(a.y, b.y) < pose[1] - 25.0):
                    continue
                path = task.path.__class__([(p.x, p.y) for p in lane.path_points])
                s, e, yaw = path.project(*pose[:2])
                if (abs(e) > lane.width / 2 or math.dist(path.point_at(s), pose[:2]) > lane.width / 2 or
                        abs(_angle_difference(pose[2], yaw)) > math.radians(12)):
                    continue
                borders = [list(_oriented_border(border, path)) for border in (lane.left_border, lane.right_border)]
                gaps = [_signed_clearance(corner, sides) for sides in borders for corner in corners]
                if all(gap is not None and gap >= .15 for gap in gaps):
                    candidates.append({"road": road.id, "lane": lane.id, "min_border_clearance_m": round(min(gaps), 3)})
        return candidates[0] if len(candidates) == 1 else None

    def _project_entry_prefix(self, task, points, path, lo, hi):
        return [project_segment(path, p.x, p.y, max(0.0, lo - .50), hi) for p in points[:20]]

    def _entry_start(self, element, lo):
        return lo

    def _entry_lane(self, task, st, body):
        return self._covered_lane(task, (st.x, st.y, st.yaw), body)

    def _entry_pose(self, task, msg, st, path, start, end):
        pos = project_segment(path, st.x, st.y, start, end)
        if pos is None or abs(pos[1]) > .75 or abs(_angle_difference(st.yaw, pos[2])) > math.radians(12):
            return None
        return pos

    def _entry_geometry(self, task, msg, st, *, start_limit_m=3.0):
        element = task.elements[self.target_index]
        if self.moved_route is None or not self._matches(element, msg.scene_status):
            return None, "未核验目标元素的公开路线"
        index, path, lo, hi = self.moved_route
        if index != 0 or self._distance_to_start(task, st, element) > start_limit_m:
            return None, "当前真实位姿仍未落在公开起点"
        start = self._entry_start(element, lo)
        pos = self._entry_pose(task, msg, st, path, start, min(hi, lo + 6.0))
        if pos is None:
            return None, "当前姿态或方向与SDK路线不一致"
        points = msg.trajectory
        if len(points) < 3 or math.hypot(points[0].x - st.x, points[0].y - st.y) > 3.0:
            return None, "动态SDK轨迹仍缺失或尚在上一元素"
        projections = self._project_entry_prefix(task, points, path, start, hi)
        if (any(p is None or abs(p[1]) > .60 for p in projections) or
                any(b[0] < a[0] - .05 for a, b in zip(projections, projections[1:])) or
                projections[-1][0] - projections[0][0] < 2.0):
            return None, "动态轨迹与目标公开道路方向不合"
        car = msg.main_vehicle
        if min(car.length, car.width) <= 0.0:
            return None, "缺少当前SDK车身尺寸"
        body = VehicleFootprint(car.length, car.width)
        pose = st.x, st.y, st.yaw
        lane = self._entry_lane(task, st, body)
        if lane is None:
            return None, "整车双侧边界的许可车道无法唯一确认"
        observer = RoadObservations(task.static, "lianxu3")
        if observer.observe(msg, st):
            return None, "整车与SDK硬标线重叠"
        obstacles = obstacle_shapes(msg, pose)
        if min((body.aabb_overlap(to_local(pose, o)) for o in obstacles), default=math.inf) < .26:
            return None, "当前车身邻障净空不足"
        return (pos, lane), ""

    @staticmethod
    def _distance_to_start(task, st, element):
        return task._distance(st.x, st.y, element.start_point)

    def _after_confirmation(self, api, task, msg, st, control, parked, now):
        if self.second_at is None:
            self._record_skip(2, task, msg, st)
            if self.moved_route is None:
                self.moved_route = self._locate_route(task.sections, task.elements[3])
            return self._verify_destination(api, task, msg, st, control, parked, now, self.confirmed_at)
        if self.second_ack is None:
            target = task.elements[4]
            if self.evidence.get("second_skip_frame_send_completed") and self._matches(target, msg.scene_status):
                self._record_skip(3, task, msg, st)
                self.second_ack = now
                self.target_index = 4
                self.entry_since = None
                self.moved_route = self._locate_route(task.sections, target)
            elif now - self.second_at > self.timeout_s:
                return self._finish(control, "second_skip_unconfirmed", "第4项跳关未观测到公开下一元素")
            else:
                return TaskOutput(control, note="保持P，等待第4项跳关后的SDK元素")
        return self._verify_destination(api, task, msg, st, control, parked, now, self.second_ack)

    def _verify_destination(self, api, task, msg, st, control, parked, now, event_at):
        if not parked:
            self.entry_since = None
        elif self.entry_since is None:
            self.entry_since = now
        if now - event_at > self.timeout_s:
            return self._finish(control, "reentry_unconfirmed", self.evidence.get("last_route_refusal", "新元素未稳定"))
        if self.entry_since is None or now - self.entry_since < .30 or msg.scene_status.used_time < .35:
            return TaskOutput(control, note="等待新元素实际到位和持续驻车")
        readiness, reason = self._entry_geometry(task, msg, st)
        if reason:
            self.evidence["last_route_refusal"] = reason
            return TaskOutput(control, note=reason)
        pos, lane = readiness
        self.target_route = self.moved_route
        self._sample("verified_stationary_element_entry", task, msg, st)
        if self.second_at is None:
            target = task.elements[3]
            observer = SignalWait25Task(task.path, target.end_point, task.sp, static=task.static)
            site = observer._find_site(replace(st, s=pos[0]), msg.main_vehicle)
            linked = site is not None and self.moved_route[2] <= site[0] <= self.moved_route[3]
            group_ids = [light.id for group in msg.traffic_light_groups for light in group.traffic_lights
                         if linked and light.road_id == site[1]]
            if 0 < msg.scene_status.time_limit <= msg.scene_status.used_time + self.timeout_s:
                return self._finish(control, "intersection_timeout_ambiguity", "十字路口接近元素时限")
            self.evidence["intersection_local_refusal"] = {
                "reason": "现有信号等待处理仅支持停车，未建立本元素通行交互，驻车拒绝进入",
                "site_bound_within_element": linked, "sdk_stop_line": site, "applicable_signal_ids": group_ids,
                "observed_lane": lane, "pose": self._pose(st, msg),
            }
            task.element_records[3].failure = self.evidence["intersection_local_refusal"]["reason"]
            self.second_at = now
            self.evidence.update(state="second_skip_requested", sdk_calls=2)
            api.skip_level()
            return TaskOutput(control, note="十字路口安全拒绝已记录；只跳过当前已核验元素")
        self.evidence["resume_pose"] = self._pose(st, msg)
        self.evidence["resume_lane"] = lane
        self.evidence.update(state="ramp_handoff", driving_resumed=True)
        self._rebase(task, st, pos)
        return TaskOutput(control, note="匝道路线、位姿与标线已核验，下一帧交还原控制")

    @staticmethod
    def _rebase(task, st, pos):
        task.projection, task.last_lateral_error, task.last_heading = pos
        task.last_pose = st.x, st.y
        task.blocked = task.blocked_at = None
        task.off_route_for = task.no_progress_for = 0.0
        task.progress_anchor = pos[0]
        task.pp.reset()
        task.ctrl.lon.reset()

    @staticmethod
    def _crossed_borders(task, section):
        _, path, lo, hi = section
        route = _slice(path, lo, hi)
        xmin, xmax = min(x for x, _ in route), max(x for x, _ in route)
        ymin, ymax = min(y for _, y in route), max(y for _, y in route)

        def cross(a, b, c, d):
            ax, ay = b[0] - a[0], b[1] - a[1]
            bx, by = d.x - c.x, d.y - c.y
            dx, dy = c.x - a[0], c.y - a[1]
            den = ax * by - ay * bx
            return (abs(den) > 1e-8 and 0 <= (dx * by - dy * bx) / den <= 1
                    and 0 <= (dx * ay - dy * ax) / den <= 1)

        hits = set()
        for road in task.static.roads:
            for lane in road.lanes:
                for boundary in (lane.left_border, lane.right_border):
                    for a, b in zip(boundary.path_points, boundary.path_points[1:]):
                        if (max(a.x, b.x) < xmin or min(a.x, b.x) > xmax or
                                max(a.y, b.y) < ymin or min(a.y, b.y) > ymax):
                            continue
                        if any(cross(x, y, a, b) for x, y in zip(route, route[1:])):
                            hits.add((road.id, lane.id, boundary.type.name))
                            break
        return sorted(hits)

    def _lane_context(self, task, msg, st):
        element = task.elements[6]
        route = self._locate_route(task.sections, element)
        if route is None:
            return None
        graph = LaneGraph.from_static(task.static)
        source = graph.lane_of_point(st.x, st.y)
        dest = graph.lane_of_point(element.end_point.x, element.end_point.y)
        if not source or not dest or source == dest:
            return None
        source_meta, dest_meta = graph.lanes[source], graph.lanes[dest]
        adjacent = ((source_meta.get("left_id") == dest and dest_meta.get("right_id") == source) or
                    (source_meta.get("right_id") == dest and dest_meta.get("left_id") == source))
        types = self._crossed_borders(task, route)
        probe = OvertakeTask(task.path, element.end_point, task.sp, static=task.static)
        traffic = probe._traffic(msg, st.s, st.sim_t)
        center = probe._center_offset(dest, st.s)
        car = msg.main_vehicle
        clear, _, hits = probe._lane_conflicts(traffic, center, abs(st.v), car.length / 2, car.width / 2,
                                               lane_change_duration(max(1.0, abs(st.v))))
        return {"source_lane": source, "target_lane": dest, "reciprocal_neighbors": adjacent,
                "crossed_route_borders": types, "published_traffic_samples": len(traffic),
                "instantaneous_predicted_clear": clear, "instantaneous_conflicts": hits,
                "full_maneuver_observation_coverage": "unverified"}

    @staticmethod
    def _stopped(msg, st):
        car = msg.main_vehicle
        return (car.gear == GearMode.PARKING and abs(st.v) < .06 and abs(st.a) <= .2
                and car.throttle <= .002 and car.brake >= .02)

    def _park_before_lane_change(self, api, task, msg, st, control, now):
        if self.lane_hold_at is None:
            self.lane_hold_at = now
        if not self._matches(task.elements[6], msg.scene_status) or 6 in task.elements_completed:
            return self._finish(control, "lane_change_transition_unknown", "未核验实际进入第7项，保持制动")
        if now - self.lane_hold_at > self.timeout_s:
            return self._finish(control, "lane_change_stop_unconfirmed", "第7项驻车反馈未稳定")
        if not self._stopped(msg, st):
            self.lane_still_at = None
        elif self.lane_still_at is None:
            self.lane_still_at = now
        if self.lane_still_at is None or now - self.lane_still_at < .25:
            return TaskOutput(control, note="第7项停车后核对合法边线和目标道冲突")
        evidence = self._lane_context(task, msg, st)
        if evidence is None:
            return self._finish(control, "lane_change_route_unverified", "缺少可核验的第7项当前及目标车道")
        self.evidence["lane_change_local_refusal"] = {
            "details": evidence, "pose": self._pose(st, msg),
            "reason": "当前仅有单帧冲突观测，缺少该指定变道的全程目标道通行确认",
        }
        task.element_records[6].failure = self.evidence["lane_change_local_refusal"]["reason"]
        if 0 < msg.scene_status.time_limit <= msg.scene_status.used_time + self.timeout_s:
            return self._finish(control, "lane_change_timeout_ambiguity", "第7项接近自动重开时限")
        self.lane_request_at = now
        self.evidence.update(state="lane_change_skip_requested", sdk_calls=3)
        api.skip_level()
        return TaskOutput(control, note="第7项安全拒绝已留证，单次跳当前元素")

    def _reenter_final_parking(self, task, msg, st, control, now):
        target = task.elements[7]
        if self.lane_ack_at is None:
            if not self.evidence.get("lane_skip_frame_send_completed") or not self._matches(target, msg.scene_status):
                if now - self.lane_request_at > self.timeout_s:
                    return self._finish(control, "lane_change_skip_unconfirmed", "未观测到SDK已跳至第8项")
                return TaskOutput(control, note="等待SDK确认第8项泊车")
            self._record_skip(6, task, msg, st)
            self.target_index = 7
            self.moved_route = self._locate_route(task.sections, target)
            self.lane_ack_at = now
            self.lane_still_at = None
        if now - self.lane_ack_at > self.timeout_s:
            return self._finish(control, "parking_entry_unconfirmed", self.evidence.get("parking_entry_refusal", "未看到第8项实际稳定"))
        if not self._stopped(msg, st):
            self.lane_still_at = None
        elif self.lane_still_at is None:
            self.lane_still_at = now
        if self.lane_still_at is None or now - self.lane_still_at < .30 or msg.scene_status.used_time < .35:
            return TaskOutput(control, note="等待第8项真实定位与静止")
        ready, reason = self._entry_geometry(task, msg, st)
        if reason:
            self.evidence["parking_entry_refusal"] = reason
            return TaskOutput(control, note=reason)
        pos, lane = ready
        self.target_route = self.moved_route
        self._sample("verified_stationary_parking_entry", task, msg, st)
        self.evidence.update(state="parking_handoff", parking_approach_lane=lane)
        task.parking_tasks[7] = _L3StationaryParkTask(task.path, target.end_point, replace(task.sp, v_cruise=2.5),
                                                    task.static)
        self._rebase(task, st, pos)
        self.final_resumed = True
        return TaskOutput(control, note="末项路线已核验，下一帧交还现有驻车搜弧")

    def _try_terminal_settlement(self, api, task, msg, st, normal, now):
        control = self._safe_control(msg, st)
        if self.terminal_wait_at is not None:
            if now - self.terminal_wait_at > self.timeout_s:
                return self._finish(control, "terminal_skip_unconfirmed", "末项跳关后尚无SDK结束")
            return TaskOutput(control, note="末项等待SDK自然结算")
        if self.terminal_failure_at is None:
            self.terminal_failure_at = now
        if now - self.terminal_failure_at > self.timeout_s:
            return self._finish(control, "terminal_stop_unconfirmed", "末项失败后未稳定驻车")
        target = task.elements[7]
        if not self._matches(target, msg.scene_status):
            return self._finish(control, "parking_current_element_unverified", "不能关联最终停车元素")
        stationary = task.parking_tasks[7].acceptance.get("stationary_search", {})
        if not stationary.get("park_confirmed") or not stationary.get("outcome"):
            return self._finish(control, "parking_attempt_unverified", "无末项驻车搜弧或几何拒绝证据")
        if not self._stopped(msg, st):
            self.terminal_still_at = None
        elif self.terminal_still_at is None:
            self.terminal_still_at = now
        if self.terminal_still_at is None or now - self.terminal_still_at < .15:
            return TaskOutput(control, note="末项停车失败后等待P与实际制动")
        if ({0, 1, 4, 5} - task.elements_completed or 7 in task.elements_completed or
                task._distance(st.x, st.y, target.end_point) <= 2.5 or
                (0 < msg.scene_status.time_limit <= msg.scene_status.used_time + self.timeout_s)):
            return self._finish(control, "terminal_skip_ineligible", "末项失败条件未可靠区分自然结算")
        self.terminal_wait_at = now
        self.evidence.update(state="terminal_skip_requested", sdk_calls=4, terminal_failure=normal.failure,
                             terminal_request=self._pose(st, msg),
                             terminal_rule_if_applied={"element_index": 8, "points": 0, "time_bonus_eligible": False})
        api.skip_level()
        return TaskOutput(control, note="末项真实停车故障，单次公开跳关并等待结算")

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if not self.evidence["driving_resumed"]:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        if not sdk_running:
            return self._finish(self._safe_control(msg, st), "session_ended", "SDK会话已结束")
        index = task.observed_index
        if self.final_resumed and (normal.failure or self.terminal_wait_at is not None):
            return self._try_terminal_settlement(api, task, msg, st, normal, now)
        if self.final_resumed and index == 7:
            return normal
        if self.lane_request_at is not None:
            return self._reenter_final_parking(task, msg, st, self._safe_control(msg, st), now)
        if index == 6 or self.lane_hold_at is not None:
            return self._park_before_lane_change(api, task, msg, st, self._safe_control(msg, st), now)
        if index in (4, 5) and self._matches(task.elements[index], msg.scene_status):
            return normal
        return self._finish(self._safe_control(msg, st), "post_resume_element_unknown", "后续SDK元素不连续，保持制动")
