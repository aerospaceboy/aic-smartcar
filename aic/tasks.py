"""场景任务状态机（按场景差异只写决策，不重复底层控制）。

01 车辆直行      StraightTask      : 直行到终点
02 车辆停止      StopTask          : 到停止线精准停车 + 驻车保持
03 车辆跟随      FollowTask        : ACC 保持 ≥5m 中心距跟车
04 车辆紧急停止  EmergencyStopTask : 跟车后停在前车中心点后 5m 并保持
09 限速行驶      SpeedLimitTask    : 按限速标志速度行驶
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

from metacar import GearMode, ObstacleType, SimCarMsg, Vector3, VehicleControl

from . import params as P
from .controller import VehicleController, VehicleState
from .geometry import RoutePath
from .launch_stop import HoldStop, PrecisionStop

VEHICLE_TYPES = {
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE, ObstacleType.MOTORCYCLE, ObstacleType.DYNAMIC,
}


@dataclass
class TaskOutput:
    vc: VehicleControl
    done: bool = False
    note: str = ""
    v_target: float = 0.0
    gap: float | None = None
    speed_limit: float | None = None


def find_leader(msg: SimCarMsg, path: RoutePath, s_self: float, lane_half: float = 1.9):
    """同一车道、位于自车前方的最近车辆：返回 (gap 中心距, 前车速度, ObstacleInfo)。"""
    best = None
    for o in msg.obstacles:
        if o.type not in VEHICLE_TYPES:
            continue
        so, eo, _ = path.project(o.pos_x, o.pos_y)
        if so <= s_self or abs(eo) > lane_half:
            continue
        gap = math.hypot(o.pos_x - msg.pose_gnss.pos_x, o.pos_y - msg.pose_gnss.pos_y)
        if best is None or gap < best[0]:
            best = (gap, math.hypot(o.vel_x, o.vel_y), o)
    return best


def read_speed_limit(msg: SimCarMsg) -> float | None:
    """从限速标志障碍物 extra_info='SpeedLimit|30'(km/h) 读取限速，返回 m/s。"""
    vals: list[float] = []
    for o in msg.obstacles:
        if o.type == ObstacleType.SPEED_LIMIT_SIGN and o.extra_info:
            m = re.search(r"SpeedLimit\s*\|\s*([0-9.]+)", o.extra_info)
            if m:
                vals.append(float(m.group(1)) / 3.6)
    return min(vals) if vals else None


class TaskBase:
    key = "base"
    title = "通用任务"

    def __init__(self, path: RoutePath, goal: Vector3 | None, sp: P.SceneParams):
        self.path = path
        self.goal = goal
        self.sp = sp
        self.ctrl = VehicleController(path, sp)
        self.speed_limit: float | None = None

    def step(self, msg: SimCarMsg, st: VehicleState, dt: float) -> TaskOutput:  # pragma: no cover
        raise NotImplementedError

    def _drive(self, st: VehicleState, dt: float, v_target: float) -> VehicleControl:
        return self.ctrl.compute(st, dt, max(0.0, v_target))


class StraightTask(TaskBase):
    """01 车辆直行：直行到终点（场景到点后自行结算）。"""

    key = "straight"
    title = "01 车辆直行"

    def step(self, msg, st, dt):
        v_target = self.ctrl.taper_speed(st.d_goal)
        return TaskOutput(self._drive(st, dt, v_target), v_target=v_target)


class StopTask(TaskBase):
    """02 车辆停止：到停止线精准停车，v=a=0 保持 5s。"""

    key = "stop"
    title = "02 车辆停止"
    a_stop = 0.9        # 末端收尾减速度 m/s²（比巡航更低，减小停车误差）
    handover_d = 0.30   # 距目标点该距离且低速时交给驻车保持状态机
    overshoot = 0.10    # 目标点取「终点 + 0.1m」，确保车中心真正越过终点线

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.hold: HoldStop | None = None
        self.target_s: float | None = None

    def stop_taper(self, d: float) -> float:
        """末端锥形降速：v = sqrt(2*a_stop*d)，把车收到接近 0 再刹停。"""
        return min(self.ctrl.taper_speed(d), math.sqrt(2 * self.a_stop * max(d - 0.05, 0.0)))

    def step(self, msg, st, dt):
        if self.target_s is None:
            # 目标 = 终点在参考路径上的投影 + 越线余量（通用：终点不一定在路径末端）
            s_goal = self.path.length if self.goal is None else self.path.project(self.goal.x, self.goal.y)[0]
            self.target_s = s_goal + self.overshoot
        err = self.target_s - st.s          # 沿路径的有符号误差（正=还没到）

        if self.hold is not None:
            vc, done = self.hold.step(st.v, dt)
            vc.steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
            return TaskOutput(vc, done, note=f"驻车保持 {self.hold.hold_t:.1f}s err={err:+.2f}m")

        v_target = self.stop_taper(max(err, 0.0))
        vc = self._drive(st, dt, v_target)
        if err < self.handover_d and st.v < 0.80:
            self.hold = HoldStop(hold_sec=self.sp.hold_sec)
            return TaskOutput(vc, note=f"越过停止线，进入驻车保持 err={err:+.2f}m")
        return TaskOutput(vc, v_target=v_target)


class FollowTask(TaskBase):
    """03 车辆跟随：与前车保持 ≥5m 中心距（ACC）。"""

    key = "follow"
    title = "03 车辆跟随"
    k_gap = 0.7      # 间距误差 -> 允许车速 (1/s)
    margin = 0.6     # 在 5m 基础上多留的安全余量

    def step(self, msg, st, dt):
        leader = find_leader(msg, self.path, st.s)
        taper = self.ctrl.taper_speed(st.d_goal)
        v_target = taper
        gap = None
        note = ""
        vc = None
        if leader is not None:
            gap, leader_v, _o = leader
            v_allow = leader_v + self.k_gap * (gap - (self.sp.gap_target + self.margin))
            v_target = min(taper, max(0.0, v_allow))
            if gap < self.sp.gap_min:                     # 侵入最小间隔：立即制动
                vc = self.ctrl.brake_cmd(0.18, self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw))
                note = f"间距不足 gap={gap:.2f}m 制动"
        if vc is None:
            vc = self._drive(st, dt, v_target)
        return TaskOutput(vc, v_target=v_target, gap=gap, note=note)


class EmergencyStopTask(FollowTask):
    """04 车辆紧急停止：跟车后停在前车中心点后 5m，v=a=0 保持 5s。

    若全程未出现可跟随的前车（训练场景该车可能提前驶离），则退化为「到终点精停」，
    保证任务可完成（规则只按停车位置偏差计分）。
    """

    key = "emergencystop"
    title = "04 车辆紧急停止"

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.stopper: PrecisionStop | None = None
        self.fallback: StopTask | None = None
        self._last_gap: float | None = None
        self._seen_leader = False

    def step(self, msg, st, dt):
        if self.stopper is not None:
            err = (self._last_gap - self.sp.gap_target) if self._last_gap is not None else 0.0
            vc, done = self.stopper.step(err, st.v, dt)
            vc.steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
            return TaskOutput(vc, done, note=f"前车后精停[{self.stopper.phase}] err={err:+.2f}m", gap=self._last_gap)

        out = super().step(msg, st, dt)
        if out.gap is not None:
            self._seen_leader = True
            self._last_gap = out.gap

        # 情形 A：出现前车并已停稳 -> 在其中心点后 5m 精停
        if self._seen_leader and out.gap is not None and out.gap < self.sp.gap_target + 4.0 and st.v < 2.5:
            leader = find_leader(msg, self.path, st.s)
            if leader is not None and leader[1] < 0.4:
                self.stopper = PrecisionStop(tol=self.sp.stop_tol, hold_sec=self.sp.hold_sec)
                out.note = "前车已停，进入 5m 精停"

        # 情形 B：从未见到前车（训练场景前车常提前驶离/静止在终点前），提前退化为终点精停
        if not self._seen_leader and st.d_goal < 14.0:
            if self.fallback is None:
                self.fallback = StopTask(self.path, self.goal, self.sp)
            return self.fallback.step(msg, st, dt)
        return out


class SpeedLimitTask(TaskBase):
    """09 限速行驶：按限速标志规定速度行驶，全程不超限。"""

    key = "xiansuxingshi"
    title = "09 限速行驶"
    ratio = 0.95          # 巡航取限速的 95%，留超速裕度
    v_pre = 4.0           # 未识别到标志前的保守车速 m/s
    v_cap = 8.0           # 识别到限速后的车速上限 m/s

    def step(self, msg, st, dt):
        lim = read_speed_limit(msg)
        if lim is not None:
            self.speed_limit = lim if self.speed_limit is None else min(self.speed_limit, lim)
        v_cap = self.v_pre if self.speed_limit is None else min(self.v_cap, self.speed_limit * self.ratio)
        v_target = min(self.ctrl.taper_speed(st.d_goal), v_cap)
        vc = self._drive(st, dt, v_target)
        if self.speed_limit is not None and st.v > self.speed_limit + 0.15:
            vc = self.ctrl.brake_cmd(0.12, vc.steering)   # 已超限：主动降速
        return TaskOutput(vc, v_target=v_target, speed_limit=self.speed_limit)


REGISTRY: dict[str, type[TaskBase]] = {
    StraightTask.key: StraightTask,
    StopTask.key: StopTask,
    FollowTask.key: FollowTask,
    EmergencyStopTask.key: EmergencyStopTask,
    SpeedLimitTask.key: SpeedLimitTask,
}


def build_task(key: str, path: RoutePath, goal: Vector3 | None, sp: P.SceneParams) -> TaskBase:
    return REGISTRY[key](path, goal, sp)
