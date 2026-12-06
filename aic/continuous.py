"""连续道路仿真候选。仅从 MetaCar SDK 的路线、道路、车道和子场景报文取数据。"""

from __future__ import annotations

import math
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass, field, replace

from metacar import GearMode, SceneStaticData, SimCarMsg, Vector3, VehicleControl

from .controller import VehicleState
from .geometry import RoutePath
from .params import SceneParams
from .path_tools import AdaptivePurePursuit, PathTools, project_segment
from .parking_maneuver import StationaryParkingManeuver
from .tasks import AuditedParkTask, ParkTask, TaskBase, TaskOutput, find_leader, read_speed_limit


CONTINUOUS_KEYS = frozenset(("lianxu", "lianxu2", "lianxu3", "lianxu4", "lianxu5"))
L1_PARK_AUDIT_KEY = "continuous-l1-park-audit"
L1_PARK_SLOW_KEY = "continuous-l1-park-slow"
L2_PARK_AUDIT_KEY = "continuous-l2-park-audit"
L2_PARK_FRESH_KEY = "continuous-l2-park-fresh"
CONTINUOUS_PARK_AUDIT_SCENES = {
    L1_PARK_AUDIT_KEY: "lianxu", L1_PARK_SLOW_KEY: "lianxu",
    L2_PARK_AUDIT_KEY: "lianxu2", L2_PARK_FRESH_KEY: "lianxu2",
}
_VERTICAL_PARKING_NAMES = ("垂直车道泊车", "垂直泊车")
_PARALLEL_PARKING_NAMES = ("平行车道泊车", "平行泊车")
_ROUTE_GAP = 5.0
_ALIGN_TOL = 1.4
_GOAL_TOL = 2.5
_OFF_ROUTE_LIMIT = 2.0
_OFF_ROUTE_SECONDS = 1.5
_STALL_SECONDS = 20.0
_BRAKE_TIMEOUT = 4.0


class _Path(RoutePath):
    """保留 RoutePath 的几何接口并以二分定位长路线上的采样点。"""

    def point_at(self, s: float) -> tuple[float, float]:
        s = max(0.0, min(self.length, s))
        end = bisect_right(self.cum, s)
        if end >= len(self.pts):
            return self.pts[-1]
        ax, ay = self.pts[end - 1]
        bx, by = self.pts[end]
        weight = (s - self.cum[end - 1]) / (self.cum[end] - self.cum[end - 1])
        return ax + weight * (bx - ax), ay + weight * (by - ay)


def _points(values) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for p in values:
        point = float(p.x), float(p.y)
        if not all(map(math.isfinite, point)):
            raise ValueError("SDK 路线含非有限坐标")
        if not points or math.dist(points[-1], point) > 1e-4:
            points.append(point)
    return points


@dataclass(frozen=True)
class RouteSection:
    path: RoutePath
    unverified_gap: float | None
    bridged_gaps: int


def _coordinates(point):
    return None if point is None else [round(point.x, 3), round(point.y, 3)]


@dataclass
class _ElementEvidence:
    name: str
    start: Vector3 | None
    checkpoint: Vector3 | None
    enter: dict | None = None
    last: dict | None = None
    nearest: dict | None = None
    exit: dict | None = None
    first_reset: dict | None = None
    resets: int = 0
    deadline_s: float | None = None
    timeout_observed: bool = False
    failure: str | None = None
    pose_frames: int = 0
    line_frames: Counter = field(default_factory=Counter)
    line_coverage_frames: int = 0
    speed_constraint_frames: Counter = field(default_factory=Counter)
    first_speed_constraint: dict = field(default_factory=dict)
    speed_sign_observed_frames: int = 0
    lead_observed_frames: int = 0

    def report(self, index: int, checkpoint_observed: bool, parking: dict | None) -> dict:
        if self.exit is not None:
            outcome = self.exit["outcome"]
        elif parking and parking.get("complete"):
            outcome = "parking_hold_observed"
        elif checkpoint_observed:
            outcome = "checkpoint_proximity_observed"
        elif self.timeout_observed:
            outcome = "timeout_reset_observed"
        elif self.failure is not None:
            outcome = "candidate_stopped"
        elif self.enter is not None:
            outcome = "incomplete"
        else:
            outcome = "not_observed"
        duration_s = None
        if self.enter and self.last:
            ending = self.exit or self.last
            duration_s = round(ending["elapsed_s"] - self.enter["elapsed_s"], 3)
        return {
            "index": index + 1,
            "sdk_name": self.name,
            "sdk_start_xy": _coordinates(self.start),
            "sdk_checkpoint_xy": _coordinates(self.checkpoint),
            "entry": self.enter,
            "last_pose": self.last,
            "closest_checkpoint_pose": self.nearest,
            "exit": self.exit,
            "elapsed_s": duration_s,
            "outcome": outcome,
            "sdk_time_limit_s": self.deadline_s,
            "clock_resets_in_element": self.resets,
            "first_clock_reset": self.first_reset,
            "timeout_observed": self.timeout_observed,
            "candidate_failure": self.failure,
            "pose_frames": self.pose_frames,
            "hard_line_evidence": "observed" if self.line_coverage_frames else "unavailable",
            "frames_with_nearby_lane_geometry": self.line_coverage_frames,
            "hard_line_overlap_frames": dict(self.line_frames) if self.line_coverage_frames else None,
            "speed_constraint_frames": dict(self.speed_constraint_frames),
            "first_speed_constraint": self.first_speed_constraint,
            "speed_sign_observed_frames": self.speed_sign_observed_frames,
            "lead_observed_frames": self.lead_observed_frames,
            "official_element_score": None,
        }


@dataclass(frozen=True)
class _Lane:
    road_id: str
    predecessors: frozenset[str]
    successors: frozenset[str]
    path: RoutePath


def _lanes(static: SceneStaticData):
    lanes = []
    for road in static.roads:
        if road.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
            continue
        for lane in road.lanes:
            pts = _points(lane.path_points)
            if len(pts) > 1:
                lanes.append(_Lane(road.id, frozenset(road.predecessor_ids),
                                   frozenset(road.successor_ids), _Path(pts)))
    return lanes


def _angle_difference(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def _aligned_lanes(lanes: list[_Lane], p: tuple[float, float], heading: float):
    matches = []
    for lane in lanes:
        s, e, yaw = lane.path.project(*p)
        if abs(e) <= _ALIGN_TOL and abs(_angle_difference(yaw, heading)) < math.radians(45):
            matches.append((lane, s))
    return matches


def _slice(path: RoutePath, start: float, end: float):
    return [path.point_at(start),
            *(p for p, s in zip(path.pts, path.cum) if start < s < end),
            path.point_at(end)]


def _bridge_gap(points, right, lanes):
    """仅接受同一车道中心线或 SDK 明确登记的直连后继道路。"""
    a, b = points[right - 1:right + 1]
    if right < 2 or right + 1 >= len(points):
        return None
    preceding, following = points[right - 2], points[right + 1]
    if max(math.dist(preceding, a), math.dist(b, following)) > _ROUTE_GAP:
        return None
    before = math.atan2(a[1] - preceding[1], a[0] - preceding[0])
    after = math.atan2(following[1] - b[1], following[0] - b[0])
    candidates = {}
    for source, s0 in _aligned_lanes(lanes, a, before):
        for target, s1 in _aligned_lanes(lanes, b, after):
            if source is target and s0 < s1:
                middle = _slice(source.path, s0, s1)
            elif (source.road_id != target.road_id and
                  (target.road_id in source.successors or source.road_id in target.predecessors) and
                  math.dist(source.path.pts[-1], target.path.pts[0]) <= _ALIGN_TOL):
                middle = _slice(source.path, s0, source.path.length) + _slice(target.path, 0.0, s1)
            else:
                continue
            geometry = [a, *middle, b]
            intervals = [math.dist(p, q) for p, q in zip(geometry, geometry[1:])]
            direct = math.dist(a, b)
            if max(intervals) > _ROUTE_GAP or sum(intervals) > max(direct + 12.0, direct * 1.7):
                continue
            rounded = [(round(x, 2), round(y, 2)) for x, y in middle]
            key = tuple(p for i, p in enumerate(rounded) if i == 0 or p != rounded[i - 1])
            candidates[key] = middle
    return next(iter(candidates.values())) if len(candidates) == 1 else None


def plan_route(static: SceneStaticData) -> list[RouteSection]:
    """只用有记录的连续中心线修补间断，保留无法证实的间断作控制边界。"""
    points = _points(static.route)
    if len(points) < 2:
        raise ValueError("SDK 连续道路路线缺少足够点位")
    lanes = None
    parts = []
    part = [points[0]]
    bridges = 0
    for i, p in enumerate(points[1:], 1):
        gap = math.dist(points[i - 1], p)
        if gap > _ROUTE_GAP:
            if lanes is None:
                lanes = _lanes(static)
            connection = _bridge_gap(points, i, lanes)
            if connection is None:
                parts.append(RouteSection(_Path(part), gap, bridges))
                part, bridges = [], 0
            else:
                bridges += 1
                for q in connection:
                    if math.dist(part[-1], q) > 1e-4 and math.dist(p, q) > 1e-4:
                        part.append(q)
        part.append(p)
    parts.append(RouteSection(_Path(part), None, bridges))
    return parts


class _StationaryParallelManeuver(StationaryParkingManeuver):
    # Run 132039 checked the parallel arcs at about 16 m from the slot.
    stop_target_m = 16.0


class _StationaryParallelParkTask(AuditedParkTask):
    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        self.maneuver = _StationaryParallelManeuver()


class ContinuousTask(TaskBase):
    """将已验证的几何连接交给曲率限速和现有自适应 Pure Pursuit。"""

    key = "continuous"
    title = "连续道路"

    def __init__(self, path, goal, sp: SceneParams, *, static: SceneStaticData,
                 parking_profile: str | None = None):
        if parking_profile is not None and parking_profile not in CONTINUOUS_PARK_AUDIT_SCENES:
            raise ValueError(f"未知的连续泊车候选 {parking_profile}")
        self.sections = plan_route(static)
        super().__init__(self.sections[0].path, goal, sp)
        self.geometry = [PathTools(section.path, smooth_window=sp.smooth_window) for section in self.sections]
        self.pp = AdaptivePurePursuit(k_k=sp.k_k, k_steer=sp.k_steer)
        self.travel_length = sum(section.path.length for section in self.sections)
        self.elements = static.sub_scenes
        self.static = static
        self.parking_profile = parking_profile
        self.element_records = [_ElementEvidence(item.name, item.start_point, item.end_point)
                                for item in self.elements]
        self.element_index = 0
        self.observed_index: int | None = None
        self.elements_completed: set[int] = set()
        self.observed_elements: list[str] = []
        self.raw_time = None
        self.elapsed = 0.0
        self.projection = 0.0
        self.restarts = 0
        self.first_anomaly = None
        self.blocked = None
        self.blocked_at = None
        self.off_route_for = 0.0
        self.no_progress_for = 0.0
        self.progress_anchor = 0.0
        self.last_pose = None
        self.previous_name = None
        self.last_heading = 0.0
        self.last_lateral_error = 0.0
        self.pose_discontinuity = None
        self.done = False
        self.parking_tasks: dict[int, ParkTask] = {}

    @property
    def acceptance(self) -> dict:
        parking = {str(index + 1): task.acceptance for index, task in self.parking_tasks.items()}
        return {
            "status": "geometric_sequence_complete" if self.done else "incomplete",
            "route_length_m": round(self.travel_length, 3),
            "route_sections": len(self.sections),
            "verified_lane_bridges": sum(part.bridged_gaps for part in self.sections),
            "unverified_gaps_m": [round(part.unverified_gap, 3) for part in self.sections
                                  if part.unverified_gap is not None],
            "elements_expected": len(self.elements),
            "elements_completed": len(self.elements_completed),
            "elements_observed": self.observed_elements,
            "time_resets": self.restarts,
            "first_anomaly": self.first_anomaly,
            "blocked": self.blocked,
            "pose_discontinuity": self.pose_discontinuity,
            "traffic_rules_verified": False,
            "parking_profile": self.parking_profile or "default",
            "parking_elements": parking,
            "element_evidence": [result.report(index, index in self.elements_completed,
                                               parking.get(str(index + 1)))
                                 for index, result in enumerate(self.element_records)],
        }

    def observe_boundary(self, overlap, *, nearby_geometry: bool) -> None:
        if self.observed_index is not None and nearby_geometry:
            record = self.element_records[self.observed_index]
            record.line_coverage_frames += 1
            record.line_frames.update(overlap)

    def planned_speed(self, section: int, s: float) -> float:
        """对前方局部弯速作反向制动包络，预留达到弯速所需的减速距离。"""
        return self._route_speed_command(section, s)[0]

    def _route_speed_command(self, section: int, s: float) -> tuple[float, str]:
        tools = self.geometry[section]
        tail = max(0.0, tools.path.length - s)
        stopping = self.sections[section].unverified_gap is not None
        decel = max(0.1, self.sp.a_dec)
        cap = self.ctrl.lon.v_cruise
        horizon = min(tail, max(self.sp.turn_lookahead, cap**2 / (2.0 * decel) + 2.0))
        n = max(1, math.ceil(horizon / 0.65))
        for i in range(n + 1):
            distance = horizon * i / n
            kappa = max(abs(tools.curvature_at(s + distance, window))
                        for window in (1.35, self.sp.smooth_window, 3.6))
            if kappa > 1e-7:
                braking_distance = max(0.0, distance - 1.25)
                cap = min(cap, math.sqrt(self.sp.a_lat_max / kappa + 2.0 * decel * braking_distance))
        end_cap = (math.sqrt(2.0 * decel * max(0.0, tail - 1.0)) if stopping else
                   self.ctrl.taper_speed(tail))
        if end_cap < cap:
            return end_cap, "unverified_gap_stop" if stopping else "route_endpoint_taper"
        return cap, "curve_braking_envelope" if cap < self.ctrl.lon.v_cruise else "configured_cruise"

    def _record_speed_command(self, source, speed, st, *, speed_sign, gap):
        if self.observed_index is None:
            return
        record = self.element_records[self.observed_index]
        record.speed_constraint_frames[source] += 1
        record.first_speed_constraint.setdefault(source, {
            "elapsed_s": round(st.sim_t, 3), "route_s_m": round(st.s, 3),
            "command_mps": round(speed, 3), "measured_mps": round(st.v, 3),
        })
        record.speed_sign_observed_frames += speed_sign is not None
        record.lead_observed_frames += gap is not None

    @staticmethod
    def _distance(x: float, y: float, point: Vector3 | None) -> float:
        return math.inf if point is None else math.hypot(x - point.x, y - point.y)

    def _matches(self, index: int, name: str, goal: Vector3 | None) -> bool:
        if index >= len(self.elements) or self.elements[index].name != name:
            return False
        expected = self.elements[index].end_point
        return goal is None or expected is None or self._distance(goal.x, goal.y, expected) < 1.0

    def _record_advance(self, name: str, reset: bool) -> None:
        old = self.element_records[self.element_index]
        checkpoint_observed = self.element_index in self.elements_completed
        outcome = "sdk_advanced_without_local_completion_evidence"
        if checkpoint_observed:
            outcome = ("sdk_advanced_after_parking_hold" if self.element_index in self.parking_tasks
                       else "sdk_advanced_after_checkpoint_proximity")
        old.exit = {
            "elapsed_s": round(self.elapsed, 3),
            "next_sdk_name": name,
            "next_clock_reset": reset,
            "outcome": outcome,
        }
        self.element_index += 1
        self.off_route_for = self.no_progress_for = 0.0
        self.progress_anchor = self.projection

    def _record_element(self, st: VehicleState, status, *, reset: bool, previous_raw: float | None) -> None:
        self.observed_index = None
        if not self._matches(self.element_index, status.sub_scene_name, status.end_point):
            return
        self.observed_index = self.element_index
        record = self.element_records[self.element_index]
        pose = {
            "elapsed_s": round(st.sim_t, 3),
            "sdk_element_time_s": round(float(status.used_time), 3),
            "xy_m": [round(st.x, 3), round(st.y, 3)],
            "yaw_deg": round(math.degrees(st.yaw) % 360, 3),
            "route_s_m": round(st.s, 3),
            "route_lateral_error_m": round(st.e, 3),
            "speed_mps": round(st.v, 3),
            "checkpoint_distance_m": round(st.d_goal, 3) if status.end_point or record.checkpoint else None,
        }
        if reset:
            record.resets += 1
            timeout = bool(record.deadline_s is not None and previous_raw is not None and
                           previous_raw >= record.deadline_s - 0.15)
            record.timeout_observed |= timeout
            if record.first_reset is None:
                record.first_reset = {"pose": pose, "sdk_time_before_s": previous_raw,
                                      "reason": "sdk_timeout_near_deadline" if timeout else "unknown"}
            # 平台重置同一元素时，重置前的本地证据不能作为新一轮的完成依据。
            self.elements_completed.discard(self.element_index)
            if timeout and self.blocked is None:
                self.blocked = "到达 SDK 元素时限后发生同元素回退"
        deadline = float(getattr(status, "time_limit", 0.0) or 0.0)
        if deadline > 0:
            record.deadline_s = deadline
        if record.enter is None:
            record.enter = pose
        record.last = pose
        record.pose_frames += 1
        if (self.blocked is None and pose["checkpoint_distance_m"] is not None and
                (record.nearest is None or pose["checkpoint_distance_m"] < record.nearest["checkpoint_distance_m"])):
            record.nearest = pose

    def frame_state(self, msg: SimCarMsg, prev: tuple[float, float] | None) -> VehicleState:
        """子场景时钟回退时保留累计时长，投影搜索受上一帧约束。"""
        status = msg.scene_status
        raw = float(status.used_time)
        pose = msg.pose_gnss
        x, y, yaw = pose.pos_x, pose.pos_y, -math.radians(pose.ori_z)
        speed = float(msg.main_vehicle.speed)
        name = status.sub_scene_name
        previous_raw = self.raw_time
        reset = previous_raw is not None and raw + 0.01 < previous_raw
        transitioned = (self.previous_name is not None and (name != self.previous_name or reset) and
                        not self._matches(self.element_index, name, status.end_point) and
                        self._matches(self.element_index + 1, name, status.end_point))
        if not self.observed_elements or name != self.observed_elements[-1]:
            self.observed_elements.append(name)
        if reset:
            self.restarts += 1
        comparable = self.raw_time is not None and not reset
        dt = max(0.0, raw - self.raw_time) if comparable else (1.0 / 30.0 if reset else raw)
        self.elapsed += dt
        self.raw_time = raw
        self.previous_name = name
        if transitioned:
            self._record_advance(name, reset)

        jump = math.dist(self.last_pose, (x, y)) if self.last_pose is not None else 0.0
        if jump > 5.0 and self.blocked is None:
            start = self.elements[self.element_index].start_point if self.elements else None
            if transitioned and self._distance(x, y, start) <= _GOAL_TOL:
                local = project_segment(self.path, x, y, self.projection - 3.0, self.projection + 12.0)
                if local is not None and abs(local[1]) <= _GOAL_TOL:
                    self.projection = local[0]
                else:
                    self.blocked = "SDK 切换后的起点未与已验证路线衔接"
            else:
                self.blocked = "检测到非连续位姿，停止自动前进"
            if self.blocked is not None:
                self.pose_discontinuity = {
                    "element": name, "jump_m": round(jump, 3), "trusted_s_m": round(self.projection, 3),
                    "previous_element_time_s": previous_raw, "new_element_time_s": raw,
                    "clock_reset": reset, "total_elapsed_s": round(self.elapsed, 3),
                }
        self.last_pose = x, y

        # 位姿跳变后保留最后可信投影，原始 GNSS 仍逐帧记录。
        if self.blocked is None:
            local = project_segment(self.path, x, y, self.projection - 2.0, self.projection + 4.0)
            if local is not None:
                self.projection, self.last_lateral_error, self.last_heading = local
        e = self.last_lateral_error
        active_goal = status.end_point
        if active_goal is None and self.element_index < len(self.elements):
            active_goal = self.elements[self.element_index].end_point
        remain = self._distance(x, y, active_goal)
        if remain == math.inf:
            remain = self.path.length - self.projection
        acceleration = (speed - prev[0]) / dt if prev and comparable and dt > 1e-3 else 0.0
        st = VehicleState(x, y, yaw, pose.ori_z, speed, acceleration,
                          self.projection, e, remain, self.elapsed)
        same_element_reset = reset and not transitioned
        self._record_element(st, status, reset=same_element_reset, previous_raw=previous_raw)
        if (not same_element_reset and self.blocked is None and active_goal is not None and remain <= _GOAL_TOL and
                "泊车" not in name and self._matches(self.element_index, name, active_goal)):
            self.elements_completed.add(self.element_index)
        return st

    def _blocked_output(self, st: VehicleState) -> TaskOutput:
        if self.blocked_at is None:
            self.blocked_at = st.sim_t
        if self.observed_index is not None:
            self.element_records[self.observed_index].failure = self.blocked
        if abs(st.v) < 0.06:
            return TaskOutput(VehicleControl(gear=GearMode.PARKING), note=self.blocked,
                              failure=self.blocked)
        control = self.ctrl.brake_cmd(0.13)
        if st.sim_t - self.blocked_at >= _BRAKE_TIMEOUT:
            return TaskOutput(control, note=self.blocked, failure=self.blocked)
        return TaskOutput(control, note=self.blocked)

    def _check_driving_progress(self, st: VehicleState, dt: float, desired_speed: float) -> None:
        sample = min(0.25, max(0.0, dt))
        if abs(st.e) > _OFF_ROUTE_LIMIT:
            self.off_route_for += sample
        else:
            self.off_route_for = 0.0
        if st.s >= self.progress_anchor + 0.25:
            self.progress_anchor = st.s
            self.no_progress_for = 0.0
        elif desired_speed >= 0.75 and abs(st.v) < 0.25:
            self.no_progress_for += sample
        else:
            self.no_progress_for = 0.0
        if self.off_route_for >= _OFF_ROUTE_SECONDS:
            self.blocked = "车辆持续偏离已核验的参考路线"
        elif self.no_progress_for >= _STALL_SECONDS:
            self.blocked = "持续请求行驶但车辆未取得可核验进展"

    def step(self, msg: SimCarMsg, st: VehicleState, dt: float) -> TaskOutput:
        tail = max(0.0, self.path.length - st.s)
        approach_gap = self.sections[0].unverified_gap is not None
        if approach_gap and tail <= 1.2:
            self.blocked = "前方路线断点没有可验证的车道拓扑"
        if self.first_anomaly is None and abs(st.e) > 1.0:
            self.first_anomaly = {"s": round(st.s, 3), "t": round(st.sim_t, 3),
                                  "e": round(st.e, 3), "speed": round(st.v, 3),
                                  "element": msg.scene_status.sub_scene_name}
        if self.blocked is not None:
            return self._blocked_output(st)

        name = msg.scene_status.sub_scene_name
        active_goal = msg.scene_status.end_point
        final_element = self.element_index + 1 == len(self.elements)
        audit_final = final_element and self.parking_profile is not None
        l1_candidate = self.parking_profile in (L1_PARK_AUDIT_KEY, L1_PARK_SLOW_KEY)
        audit_names = _VERTICAL_PARKING_NAMES if l1_candidate else _PARALLEL_PARKING_NAMES
        if audit_final and (name not in audit_names or active_goal is None or
                            self.elements[self.element_index].end_point is None or
                            not self._matches(self.element_index, name, active_goal)):
            self.blocked = "驻车搜弧候选未核验最终泊车元素和 SDK 检查点"
            return self._blocked_output(st)
        if "泊车" in name:
            if not self._matches(self.element_index, name, active_goal):
                failure = "泊车子场景与官方路线顺序不一致"
                if abs(st.v) < 0.06:
                    return TaskOutput(VehicleControl(gear=GearMode.PARKING), note=failure, failure=failure)
                return TaskOutput(self.ctrl.brake_cmd(0.13), note=failure)
            if self.element_index not in self.parking_tasks:
                goal = active_goal or self.elements[self.element_index].end_point
                sp = replace(self.sp, v_cruise=3.2)
                if audit_final and l1_candidate:
                    from .continuous_parking import L1VerticalParkTask

                    self.parking_tasks[self.element_index] = L1VerticalParkTask(
                        self.path, goal, sp, static=self.static, active_element=self.elements[self.element_index],
                        slow_approach=self.parking_profile == L1_PARK_SLOW_KEY)
                elif audit_final and self.parking_profile == L2_PARK_FRESH_KEY:
                    from .l2_parking_audit import L2FreshParkingTask

                    self.parking_tasks[self.element_index] = L2FreshParkingTask(self.path, goal, sp)
                else:
                    task_type = _StationaryParallelParkTask if audit_final else ParkTask
                    self.parking_tasks[self.element_index] = task_type(self.path, goal, sp)
            parking = self.parking_tasks[self.element_index].step(msg, st, dt)
            if parking.failure:
                self.element_records[self.element_index].failure = parking.failure
            if parking.done:
                self.elements_completed.add(self.element_index)
                self.done = len(self.elements_completed) == len(self.elements) and not approach_gap
            return replace(parking, done=False, note=f"元素={name} {self.element_index + 1}/{len(self.elements)} {parking.note}")

        tools = self.geometry[0]
        speed, speed_source = self._route_speed_command(0, st.s)
        measured_limit = read_speed_limit(msg)
        if measured_limit is not None:
            self.speed_limit = measured_limit
        if self.speed_limit is not None:
            sign_cap = self.speed_limit * self.sp.speed_ratio
            if sign_cap < speed:
                speed, speed_source = sign_cap, "sdk_speed_sign"
        if abs(st.e) > self.sp.lane_half and speed > 1.5:
            speed, speed_source = 1.5, "lateral_error_cap"
        steer = self.pp.steering(self.path, tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        # 复用现有前车识别，交给制动保持的近距离保护，不以此代表交通规则验收。
        lead = find_leader(msg, self.path, st.s)
        gap = None
        if lead is not None:
            gap, lead_speed, _ = lead
            lead_cap = max(0.0, lead_speed + 0.65 * (gap - self.sp.gap_target))
            if lead_cap < speed:
                speed, speed_source = lead_cap, "lead_gap"
            if gap < self.sp.gap_min:
                self._record_speed_command("lead_emergency_brake", 0.0, st, speed_sign=measured_limit, gap=gap)
                return TaskOutput(self.ctrl.brake_cmd(0.15, steer), note="本车道前车间距不足",
                                  gap=gap, speed_limit=self.speed_limit)
        self._check_driving_progress(st, dt, speed)
        if self.blocked is not None:
            return self._blocked_output(st)
        self._record_speed_command(speed_source, speed, st, speed_sign=measured_limit, gap=gap)
        self.done = bool(self.elements and len(self.elements_completed) == len(self.elements) and
                         not approach_gap and tail <= _GOAL_TOL and st.d_goal <= _GOAL_TOL)
        if st.v > speed + 0.6:
            control = self.ctrl.brake_cmd(min(0.14, 0.035 + 0.03 * (st.v - speed)), steer)
        else:
            throttle, brake, _ = self.ctrl.lon.step(st.v, st.a, speed, dt)
            control = VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steer)
        name = msg.scene_status.sub_scene_name
        note = (f"元素={name} {self.element_index + 1}/{len(self.elements)} κ={tools.curvature_at(st.s):+.3f} "
                f"speed_constraint={speed_source}")
        # 仅记录几何与子场景证据，继续等待平台正常结束和实际结算。
        return TaskOutput(control, note=note, v_target=speed, gap=gap, speed_limit=self.speed_limit)


class ContinuousRecoveryProbe:
    """One documented SDK control request with stationary evidence only."""

    def __init__(self, action: str):
        if action not in {"retry", "skip"}:
            raise ValueError("未知连续道路恢复诊断动作")
        self.action = action
        self.evidence = {"action": action, "state": "not_triggered", "sdk_calls": 0,
                         "driving_resumed": False}
        self.failure_at = None
        self.parked_since = None
        self.brake_sent = False
        self.brake_observed = False
        self.request_at = None
        self.confirmed_at = None
        self.current_index = None
        self.target_index = None
        self.request_clock = None

    @property
    def owns_control(self):
        return self.failure_at is not None and not self.evidence["driving_resumed"]

    @staticmethod
    def _matches(element, status):
        goal, reported = element.end_point, status.end_point
        return bool(goal is not None and reported is not None and
                    element.name == status.sub_scene_name and
                    math.hypot(goal.x - reported.x, goal.y - reported.y) <= 1.0)

    @staticmethod
    def _pose(st, msg):
        car, status = msg.main_vehicle, msg.scene_status
        return {"sdk_element": status.sub_scene_name, "sdk_checkpoint_xy": _coordinates(status.end_point),
                "sdk_element_time_s": round(float(status.used_time), 3), "elapsed_s": round(st.sim_t, 3),
                "xy_m": [round(st.x, 3), round(st.y, 3)], "speed_mps": round(st.v, 3),
                "gear_feedback": car.gear.name, "throttle_feedback": round(car.throttle, 3),
                "brake_feedback": round(car.brake, 3)}

    def _safe_control(self, msg, st):
        car = msg.main_vehicle
        if self.brake_sent and car.brake >= 0.02 and car.throttle <= 0.002:
            self.brake_observed = True
            self.evidence.setdefault("first_brake_feedback", self._pose(st, msg))
        if abs(st.v) >= 0.06 or car.throttle > 0.002:
            gear = car.gear if car.gear in (GearMode.DRIVE, GearMode.REVERSE, GearMode.PARKING) else GearMode.DRIVE
            self.brake_sent = True
            return VehicleControl(gear=gear, brake=0.13)
        return VehicleControl(gear=GearMode.PARKING)

    def _finish(self, control, state, reason):
        self.evidence.update(state=state, end_detail=reason)
        return TaskOutput(control, note=reason, failure=reason)

    def record_control_sent(self):
        if self.evidence["state"] == "waiting_for_sdk_evidence":
            self.evidence.setdefault("request_frame_send_completed", True)

    def record_stream_end(self, event):
        if self.evidence["state"] in {"requesting", "waiting_for_sdk_evidence"}:
            self.evidence.update(state="stream_ended_unconfirmed", sdk_end=event)
        elif self.evidence["state"] == "sdk_evidence_observed":
            self.evidence.update(state="stream_ended_stop_unverified", sdk_end=event)

    def _prepare(self, task, msg, st):
        status = msg.scene_status
        if self.current_index is None or self.current_index >= len(task.elements):
            return "本地失败未能关联公开子场景"
        self.target_index = self.current_index + (self.action == "skip")
        if self.target_index >= len(task.elements):
            return "无下一公开元素，拒绝跳关诊断"
        current, target = task.elements[self.current_index], task.elements[self.target_index]
        if not self._matches(current, status):
            return "请求前SDK元素或检查点已变化"
        deadline = float(status.time_limit)
        self.request_clock = float(status.used_time)
        if 0 < deadline <= self.request_clock + 3.0:
            return "SDK元素临近自动超时回退，无法区分请求效果"
        if target.start_point is None or target.end_point is None:
            return "目标元素缺少SDK公开起点或检查点"
        if self.action == "skip" and self._matches(target, status):
            return "相邻元素无法用SDK名称和检查点区分"
        if self.action == "skip" and task._distance(st.x, st.y, current.end_point) <= _GOAL_TOL:
            return "车辆已在当前检查点附近，无法排除SDK自然推进"
        projected = task.path.project(target.start_point.x, target.start_point.y)
        if task.path.length <= 0 or abs(projected[1]) > _GOAL_TOL:
            return "目标公开起点不在已核验路线范围内"
        if self.action == "retry" and self.request_clock <= 0.15:
            return "当前SDK时钟过小，无法可靠对照回退"
        self.evidence.update(element_index=self.current_index + 1, target_index=self.target_index + 1,
                             target_sdk_name=target.name, target_start_xy=_coordinates(target.start_point),
                             target_checkpoint_xy=_coordinates(target.end_point), request_pose=self._pose(st, msg))
        return None

    def _acknowledged(self, task, msg, st):
        status = msg.scene_status
        target = task.elements[self.target_index]
        if not self.evidence.get("request_frame_send_completed") or not self._matches(target, status):
            return False
        if self.action == "retry":
            raw = float(status.used_time)
            return (raw <= 1.5 and raw + 0.10 < self.request_clock and
                    task._distance(st.x, st.y, target.start_point) <= _GOAL_TOL)
        return True

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.failure_at is None:
            if not normal.failure:
                return normal
            self.failure_at = now
            self.current_index = task.observed_index
            self.evidence.update(state="waiting_for_park", original_failure=normal.failure,
                                 failure_pose=self._pose(st, msg))

        control = self._safe_control(msg, st)
        parked = (msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) < 0.06 and
                  msg.main_vehicle.throttle <= 0.002 and abs(st.a) <= 0.2)
        if not parked:
            self.parked_since = None
        elif self.parked_since is None:
            self.parked_since = now
        if not sdk_running:
            return self._finish(control, "session_ended", "SDK会话已结束或达到运行时限")

        if self.request_at is None:
            if now - self.failure_at >= 4.0:
                return self._finish(control, "park_unconfirmed", "未在诊断时限内确认制动及驻车反馈")
            if (self.parked_since is None or now - self.parked_since < 0.12 or
                    (self.brake_sent and not self.brake_observed)):
                return TaskOutput(control, note="单次恢复诊断等待停稳与执行器反馈")
            reason = self._prepare(task, msg, st)
            if reason:
                return self._finish(control, "ineligible", reason)
            self.request_at = now
            self.evidence.update(state="requesting", sdk_calls=1)
            command = api.retry_level if self.action == "retry" else api.skip_level
            command()
            self.evidence["state"] = "waiting_for_sdk_evidence"
            return TaskOutput(control, note="单次SDK诊断请求已排入本帧控制报文")

        if self.confirmed_at is None:
            if now - self.request_at >= 3.0:
                return self._finish(control, "unconfirmed", "未在诊断时限内观察到请求对应的SDK证据，保持停止")
            if not self._acknowledged(task, msg, st):
                return TaskOutput(control, note="等待SDK确认，保持停止")
            self.confirmed_at = now
            self.evidence.update(state="sdk_evidence_observed", confirmation_pose=self._pose(st, msg))
            if self.action == "skip":
                self.evidence.update(confirmed_skip_rule_element_points=0, continuous_time_bonus_eligible=False)
        return self._after_confirmation(api, task, msg, st, control, parked, now)

    def _after_confirmation(self, api, task, msg, st, control, parked, now):
        if parked:
            return self._finish(control, "confirmed_parked", "SDK恢复诊断证据已记录，驻车退出")
        if now - self.confirmed_at >= 3.0:
            return self._finish(control, "confirmed_stop_unverified", "已观察SDK确认，继续制动并结束诊断")
        return TaskOutput(control, note="已观察SDK确认，等待实际驻车反馈")


class ContinuousTerminalSkipProbe(ContinuousRecoveryProbe):
    """Wait for a reported platform end after a verified final parking refusal."""

    def __init__(self):
        super().__init__("skip")
        self.evidence["mode"] = "terminal-skip"

    def _prepare(self, task, msg, st):
        index = self.current_index
        if (task.parking_profile != L2_PARK_AUDIT_KEY or index is None or index != len(task.elements) - 1 or
                not set(range(index)).issubset(task.elements_completed) or index in task.elements_completed):
            return "只在 L2 已核验所有前置检查点且最终停车未完成时请求跳关"
        current = task.elements[index]
        if current.name not in _PARALLEL_PARKING_NAMES or not self._matches(current, msg.scene_status):
            return "终末 SDK 泊车元素或检查点未核验"
        parking = task.parking_tasks.get(index)
        stationary = parking.acceptance.get("stationary_search", {}) if parking is not None else {}
        if not stationary.get("park_confirmed") or not stationary.get("outcome"):
            return "未观测到末段停车候选在确认P挡后的真实规划结果"
        if task._distance(st.x, st.y, current.end_point) <= _GOAL_TOL:
            return "车辆位于末段检查点附近，无法排除自然结算"
        status = msg.scene_status
        raw, deadline = float(status.used_time), float(status.time_limit)
        if 0 < deadline <= raw + 3.0:
            return "SDK元素临近自动超时回退，无法区分请求效果"
        self.evidence.update(element_index=index + 1, preceding_checkpoints=sorted(i + 1 for i in range(index)),
                             request_pose=self._pose(st, msg), parking_outcome=stationary["outcome"],
                             rule_if_applied={"skipped_element_points": 0, "time_bonus_eligible": False})
        return None

    def _acknowledged(self, task, msg, st):
        # There is no next element. Continue sending P until Code5 or timeout.
        return False

    def record_stream_end(self, event):
        if (event == "platform_end" and self.evidence["state"] == "waiting_for_sdk_evidence" and
                self.evidence.get("request_frame_send_completed")):
            self.evidence.update(state="terminal_platform_end_observed", sdk_end=event,
                                 skip_acceptance="no separate SDK acknowledgement",
                                 official_score=None)
        else:
            super().record_stream_end(event)
