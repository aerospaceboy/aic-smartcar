"""连续道路仿真候选。仅从 MetaCar SDK 的路线、道路、车道和子场景报文取数据。"""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, replace

from metacar import GearMode, SceneStaticData, SimCarMsg, Vector3, VehicleControl

from .controller import VehicleState
from .geometry import RoutePath
from .params import SceneParams
from .path_tools import AdaptivePurePursuit, PathTools, project_segment
from .tasks import ParkTask, TaskBase, TaskOutput, find_leader, read_speed_limit


CONTINUOUS_KEYS = frozenset(("lianxu", "lianxu2", "lianxu3", "lianxu4", "lianxu5"))
_ROUTE_GAP = 5.0
_ALIGN_TOL = 1.4
_GOAL_TOL = 2.5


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


class ContinuousTask(TaskBase):
    """将已验证的几何连接交给曲率限速和现有自适应 Pure Pursuit。"""

    key = "continuous"
    title = "连续道路"

    def __init__(self, path, goal, sp: SceneParams, *, static: SceneStaticData):
        self.sections = plan_route(static)
        super().__init__(self.sections[0].path, goal, sp)
        self.geometry = [PathTools(section.path, smooth_window=sp.smooth_window) for section in self.sections]
        self.pp = AdaptivePurePursuit(k_k=sp.k_k, k_steer=sp.k_steer)
        self.travel_length = sum(section.path.length for section in self.sections)
        self.elements = static.sub_scenes
        self.element_index = 0
        self.elements_completed: set[int] = set()
        self.observed_elements: list[str] = []
        self.raw_time = None
        self.elapsed = 0.0
        self.projection = 0.0
        self.restarts = 0
        self.first_anomaly = None
        self.blocked = None
        self.last_pose = None
        self.previous_name = None
        self.last_heading = 0.0
        self.last_lateral_error = 0.0
        self.pose_discontinuity = None
        self.done = False
        self.parking_tasks: dict[int, ParkTask] = {}

    @property
    def acceptance(self) -> dict:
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
            "parking_elements": {str(index + 1): task.acceptance for index, task in self.parking_tasks.items()},
        }

    def planned_speed(self, section: int, s: float) -> float:
        """对前方局部弯速作反向制动包络，预留达到弯速所需的减速距离。"""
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
        if stopping:
            cap = min(cap, math.sqrt(2.0 * decel * max(0.0, tail - 1.0)))
        else:
            cap = min(cap, self.ctrl.taper_speed(tail))
        return cap

    @staticmethod
    def _distance(x: float, y: float, point: Vector3 | None) -> float:
        return math.inf if point is None else math.hypot(x - point.x, y - point.y)

    def _matches(self, index: int, name: str, goal: Vector3 | None) -> bool:
        if index >= len(self.elements) or self.elements[index].name != name:
            return False
        expected = self.elements[index].end_point
        return goal is None or expected is None or self._distance(goal.x, goal.y, expected) < 1.0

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
        if transitioned:
            self.element_index += 1
        if not self.observed_elements or name != self.observed_elements[-1]:
            self.observed_elements.append(name)
        if reset:
            self.restarts += 1
        comparable = self.raw_time is not None and not reset
        dt = max(0.0, raw - self.raw_time) if comparable else (1.0 / 30.0 if reset else raw)
        self.elapsed += dt
        self.raw_time = raw
        self.previous_name = name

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
        if (self.blocked is None and active_goal is not None and remain <= _GOAL_TOL and
                "泊车" not in name and self._matches(self.element_index, name, active_goal)):
            self.elements_completed.add(self.element_index)
        acceleration = (speed - prev[0]) / dt if prev and comparable and dt > 1e-3 else 0.0
        return VehicleState(x, y, yaw, pose.ori_z, speed, acceleration,
                            self.projection, e, remain, self.elapsed)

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
            if abs(st.v) < 0.06:
                return TaskOutput(VehicleControl(gear=GearMode.PARKING), note=self.blocked,
                                  failure=self.blocked)
            return TaskOutput(self.ctrl.brake_cmd(0.13), note=self.blocked)

        name = msg.scene_status.sub_scene_name
        if "泊车" in name:
            active_goal = msg.scene_status.end_point
            if not self._matches(self.element_index, name, active_goal):
                failure = "泊车子场景与官方路线顺序不一致"
                if abs(st.v) < 0.06:
                    return TaskOutput(VehicleControl(gear=GearMode.PARKING), note=failure, failure=failure)
                return TaskOutput(self.ctrl.brake_cmd(0.13), note=failure)
            if self.element_index not in self.parking_tasks:
                goal = active_goal or self.elements[self.element_index].end_point
                self.parking_tasks[self.element_index] = ParkTask(self.path, goal, replace(self.sp, v_cruise=3.2))
            parking = self.parking_tasks[self.element_index].step(msg, st, dt)
            if parking.done:
                self.elements_completed.add(self.element_index)
                self.done = len(self.elements_completed) == len(self.elements) and not approach_gap
            return replace(parking, done=False, note=f"元素={name} {self.element_index + 1}/{len(self.elements)} {parking.note}")

        tools = self.geometry[0]
        speed = self.planned_speed(0, st.s)
        measured_limit = read_speed_limit(msg)
        if measured_limit is not None:
            self.speed_limit = measured_limit
        if self.speed_limit is not None:
            speed = min(speed, self.speed_limit * self.sp.speed_ratio)
        if abs(st.e) > self.sp.lane_half:
            speed = min(speed, 1.5)
        steer = self.pp.steering(self.path, tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        # 复用现有前车识别，交给制动保持的近距离保护，不以此代表交通规则验收。
        lead = find_leader(msg, self.path, st.s)
        if lead is not None:
            gap, lead_speed, _ = lead
            speed = min(speed, max(0.0, lead_speed + 0.65 * (gap - self.sp.gap_target)))
            if gap < self.sp.gap_min:
                return TaskOutput(self.ctrl.brake_cmd(0.15, steer), note="本车道前车间距不足", gap=gap)
        self.done = bool(self.elements and len(self.elements_completed) == len(self.elements) and
                         not approach_gap and tail <= _GOAL_TOL and st.d_goal <= _GOAL_TOL)
        if st.v > speed + 0.6:
            control = self.ctrl.brake_cmd(min(0.14, 0.035 + 0.03 * (st.v - speed)), steer)
        else:
            throttle, brake, _ = self.ctrl.lon.step(st.v, st.a, speed, dt)
            control = VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steer)
        name = msg.scene_status.sub_scene_name
        note = f"元素={name} {self.element_index + 1}/{len(self.elements)} κ={tools.curvature_at(st.s):+.3f}"
        # 仅记录几何与子场景证据，继续等待平台正常结束和实际结算。
        return TaskOutput(control, note=note, v_target=speed, speed_limit=self.speed_limit)
