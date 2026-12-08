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
    failure: str = ""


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


@dataclass
class LeaderTracker:
    """前车跟踪：正常从 obstacles 取；短时丢失时用最后观测 + 匀速外推（≤hold_sec），超时判为无前车。

    实测：03 的前车速度约 5.5 m/s 高于自车巡航 4 m/s，会驶出场景的障碍物发布范围（~60m）后消失；
    因此需要历史外推，否则 ACC 会直接断链变成定速巡航。
    """

    hold_sec: float = 2.0
    lane_half: float = 1.9
    _last: tuple[float, float, float, float, float] | None = None   # x,y,vx,vy,t
    mode: str = "none"

    def update(self, msg, path, s_self: float) -> tuple[float, float] | None:
        found = find_leader(msg, path, s_self, self.lane_half)
        now = float(msg.scene_status.used_time)
        if found is not None:
            gap, lv, o = found
            self._last = (o.pos_x, o.pos_y, o.vel_x, o.vel_y, now)
            self.mode = "观测"
            return gap, lv
        if self._last is None:
            self.mode = "无前车"
            return None
        x, y, vx, vy, t0 = self._last
        dt = now - t0
        if dt > self.hold_sec:
            self._last = None
            self.mode = "丢失超时"
            return None
        px, py = x + vx * dt, y + vy * dt
        gap = math.hypot(px - msg.pose_gnss.pos_x, py - msg.pose_gnss.pos_y)
        self.mode = f"外推{dt:.1f}s"
        return gap, math.hypot(vx, vy)


def read_speed_limit(msg: SimCarMsg) -> float | None:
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
    v_cruise_hint: float | None = None   # 场景默认巡航车速（未显式指定时生效）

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

    def __init__(self, *a, target_s: float | None = None, overshoot: float | None = None, **kw):
        super().__init__(*a, **kw)
        self.hold: HoldStop | None = None
        self.target_s: float | None = target_s
        if overshoot is not None:
            self.overshoot = overshoot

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
        if err < self.handover_d:
            # 只看距离门限（不再要求低速）：切换时同步参考车速，避免 PID 滞后把车带着越过目标点
            self.hold = HoldStop(hold_sec=self.sp.hold_sec)
            self.ctrl.lon.sync_to(st.v)
            return TaskOutput(vc, note=f"进入驻车保持 err={err:+.2f}m v={st.v:.2f}")
        return TaskOutput(vc, v_target=v_target)


class FollowTask(TaskBase):
    """03 车辆跟随：与前车保持 ≥5m 中心距（ACC）。"""

    key = "follow"
    title = "03 车辆跟随"
    k_gap = 0.7      # 间距误差 -> 允许车速 (1/s)
    margin = 0.6     # 在 5m 基础上多留的安全余量
    v_cruise_hint = 6.5   # 高于实测前车速度(≈5.5m/s)，用于真正闭合 ACC 环

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        if self.v_cruise_hint and abs(self.sp.v_cruise - 4.0) < 1e-6:
            self.ctrl.lon.v_cruise = self.v_cruise_hint
        self.tracker = LeaderTracker()

    def step(self, msg, st, dt):
        lead = self.tracker.update(msg, self.path, st.s)
        taper = self.ctrl.taper_speed(st.d_goal)
        v_target = taper
        gap = None
        note = ""
        vc = None
        if lead is not None:
            gap, leader_v = lead
            v_allow = leader_v + self.k_gap * (gap - (self.sp.gap_target + self.margin))
            v_target = min(taper, max(0.0, v_allow))
            if gap < self.sp.gap_min:                     # 侵入最小间隔：立即制动
                vc = self.ctrl.brake_cmd(0.18, self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw))
                note = f"间距不足 gap={gap:.2f}m 制动"
            elif self.tracker.mode != "观测" and gap < 12.0:   # 前车外推中且较近 -> 保守降速
                v_target = min(v_target, max(0.0, leader_v - 0.5))
                note = f"前车{self.tracker.mode}，保守减速"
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

        # 情形 B：前车不在 obstacles 里时用「最后观测的前车位置 − 目标间距」作为停点，
        # 而不是终点精停（终点可能比 5m 停点更靠近前车，实测会把车顶到前车尾部）。
        if st.d_goal < 14.0:
            if self.fallback is None:
                target_s = None
                if self.tracker._last is not None:
                    lx, ly, _vx, _vy, _t = self.tracker._last
                    s_lead = self.path.project(lx, ly)[0]
                    target_s = s_lead - self.sp.gap_target
                self.fallback = StopTask(self.path, self.goal, self.sp,
                                         target_s=target_s, overshoot=0.0)
            return self.fallback.step(msg, st, dt)
        return out


class TurnTask(TaskBase):
    """05/06/07/08 弯道通用任务：曲率限速 + 自适应前视 Pure Pursuit + 转向速率限制。

    与直行/停车共用同一套纵向控制、执行器逆模型与安全限幅，仅决策层不同：
      v_target = min(锥形降速(剩余), 基于前方最大曲率的限速)
      steer    = AdaptivePurePursuit(...)
    """

    key = "turn"
    title = "弯道通用任务"
    a_lat_max = 1.8        # 允许横向加速度 m/s²（舒适且远低于 |a|≤5 判罚线）
    lookahead = 14.0       # 弯前预判距离 m
    v_cruise_hint = 5.0    # 实测车辆极速约 5 m/s

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        from .path_tools import AdaptivePurePursuit, PathTools, boundary_margin

        self._margin = boundary_margin
        self.tools = PathTools(self.path, smooth_window=self.sp.smooth_window)
        self.pp2 = AdaptivePurePursuit(k_k=self.sp.k_k, k_steer=self.sp.k_steer, max_steer_rate=2.5)
        if self.v_cruise_hint and abs(self.sp.v_cruise - 4.0) < 1e-6:
            self.ctrl.lon.v_cruise = self.v_cruise_hint

    def step(self, msg, st, dt):
        v_curve = self.tools.speed_for_curvature(st.s, self.ctrl.lon.v_cruise, self.sp.a_lat_max,
                                                 self.sp.turn_lookahead)
        v_target = min(self.ctrl.taper_speed(st.d_goal), v_curve)
        thr, brk, _a = self.ctrl.lon.step(st.v, st.a, max(0.0, v_target), dt)
        steer = self.pp2.steering(self.path, self.tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        vc = VehicleControl(gear=GearMode.DRIVE, throttle=thr, brake=brk, steering=steer)
        margin = self._margin(self.path, st.x, st.y, self.sp.lane_half)
        note = f"kappa={self.tools.curvature_at(st.s):+.3f} margin={margin:+.2f}m"
        if margin < 0.10:                     # 接近车道边界：限速而非制动（避免低速死锁）
            v_target = min(v_target, 1.5)
            note += " 边界限速"
        return TaskOutput(vc, v_target=v_target, note=note)


class RightAngleTurnTask(TurnTask):
    key = "rightangleturn"
    title = "05 直角转弯"
    a_lat_max = 1.5        # 半径 3m：v=√(1.5*3)=2.1 m/s


class UTurnTask(TurnTask):
    key = "uxingwan"
    title = "06 U 型弯"
    a_lat_max = 2.0        # 半径 50m：v 基本由巡航限幅决定


class ContinuousTurnTask(TurnTask):
    key = "lianxuzhuanwan"
    title = "07 连续转弯"
    a_lat_max = 1.6


class RingTurnTask(TurnTask):
    key = "huanxingzhuanwan"
    title = "08 环形转弯"
    a_lat_max = 1.6



class ParkTask(TurnTask):
    """Approach on the published route and execute a checked parking trajectory."""

    key = "park"
    title = "泊车任务"
    v_cruise_hint = 3.0
    manages_completion = True
    audit_variant = False
    slope_trial = False

    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        from .parking_maneuver import ParkingManeuver

        self.maneuver = ParkingManeuver(audit_variant=self.audit_variant, slope_trial=self.slope_trial)

    @property
    def acceptance(self):
        return self.maneuver.acceptance

    def step(self, msg, st, dt):
        control, done = self.maneuver.step(msg, st, dt, self.goal)
        if control is not None:
            failure = self.maneuver.failure if abs(st.v) < 0.06 else ""
            return TaskOutput(control, done, note=self.maneuver.note, failure=failure)
        cap = self.tools.speed_for_curvature(st.s, self.ctrl.lon.v_cruise, 1.2,
                                             self.sp.turn_lookahead)
        v_target = min(cap, self.ctrl.taper_speed(st.d_goal))
        if st.d_goal < 12.0:
            v_target = min(v_target, 1.1)
        vc = self._drive(st, dt, v_target)
        vc.steering = self.pp2.steering(self.path, self.tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        return TaskOutput(vc, v_target=v_target, note=f"park approach {self.maneuver.note}")


class AuditedParkTask(ParkTask):
    audit_variant = True


class MarkingAuditParkTask(AuditedParkTask):
    """Explicit vertical-parking trial using a published lane-center approach."""

    title = "垂直泊车标线核查候选"
    scene_names = ("垂直车道泊车", "垂直泊车")

    def __init__(self, path, goal, sp, *, static=None, active_element=None):
        super().__init__(path, goal, sp)
        self.static = static
        self.active_element = active_element
        self.marking_failure = None
        self.lane_tools = None
        self.lane_goal_s = None
        self.approach_moving = False
        self.pp2.ld_min = max(self.pp2.ld_min, 3.0)

    def _stop_for_marking(self, msg, st):
        reason = self.marking_failure
        self.maneuver.acceptance["marking_audit_error"] = reason
        gear = GearMode.REVERSE if msg.main_vehicle.gear == GearMode.REVERSE else GearMode.DRIVE
        control = VehicleControl(gear=gear, brake=0.12)
        return TaskOutput(control, note=reason, failure=reason if abs(st.v) < 0.06 else "")

    def _bind_marking(self, pose, body):
        from .parking_marking import ParkingMarkingAudit

        return ParkingMarkingAudit.bind(self.static, pose, self.goal, body)

    def _configure_marking(self, marking):
        pass

    def _scene_matches(self, msg):
        if self.static is None or self.goal is None:
            return False
        if self.active_element is None:
            return len(self.static.sub_scenes) == 1 and self.static.sub_scenes[0].name in self.scene_names
        status = msg.scene_status
        expected = self.active_element.end_point
        actual = status.end_point
        return (self.active_element in self.static.sub_scenes and status.sub_scene_name == self.active_element.name and
                self.active_element.name in self.scene_names and expected is not None and actual is not None and
                math.hypot(expected.x - actual.x, expected.y - actual.y) <= 1.0 and
                math.hypot(expected.x - self.goal.x, expected.y - self.goal.y) <= 1.0)

    def step(self, msg, st, dt):
        from .parking_plan import VehicleFootprint
        from .path_tools import PathTools

        if self.maneuver.marking is None and self.marking_failure is None:
            if not self._scene_matches(msg):
                self.marking_failure = "标线候选未核验当前泊车元素及SDK公开终点"
            else:
                body = VehicleFootprint(msg.main_vehicle.length or P.VEH_LEN, msg.main_vehicle.width or P.VEH_W)
                try:
                    marking = self._bind_marking((st.x, st.y, st.yaw), body)
                    self._configure_marking(marking)
                except ValueError as exc:
                    self.marking_failure = str(exc)
                else:
                    self.maneuver.marking = marking
                    self.maneuver.acceptance["marking_audit"] = marking.evidence
                    self.lane_tools = PathTools(marking.path, smooth_window=self.sp.smooth_window)
                    self.lane_goal_s = marking.path.project(self.goal.x, self.goal.y)[0]
        if self.marking_failure is not None:
            return self._stop_for_marking(msg, st)

        lane = self.maneuver.marking.path
        progress, _, _ = lane.project(st.x, st.y)
        if self.maneuver.plan is None and progress > self.lane_goal_s + 6.0:
            self.marking_failure = "已驶过限定预对齐范围，未找到满足标线和障碍净空的弧族"
            return self._stop_for_marking(msg, st)
        control, done = self.maneuver.step(msg, st, dt, self.goal)
        if control is not None:
            failure = self.maneuver.failure if abs(st.v) < 0.06 else ""
            return TaskOutput(control, done, note=self.maneuver.note, failure=failure)
        cap = self.lane_tools.speed_for_curvature(progress, self.ctrl.lon.v_cruise, 1.2,
                                                  self.sp.turn_lookahead)
        v_target = min(cap, self.ctrl.taper_speed(st.d_goal))
        if st.d_goal < 12.0:
            v_target = min(v_target, 1.1)
        control = self._drive(st, dt, v_target)
        self.approach_moving = self.approach_moving or st.v >= 0.35
        if self.approach_moving:
            control.steering = self.pp2.steering(lane, self.lane_tools, progress, st.v, st.yaw, dt, st.x, st.y)
        else:
            control.steering = 0.0
        return TaskOutput(control, v_target=v_target, note="park SDK lane-center approach")


class SlopeTorqueTest(AuditedParkTask):
    slope_trial = True


class MarkingStationaryParkTask(MarkingAuditParkTask):
    """Explicit vertical-parking trial: legal approach and one parked search."""

    title = "垂直泊车标线与驻车搜弧候选"

    def __init__(self, path, goal, sp, *, static=None):
        super().__init__(path, goal, sp, static=static)
        from .parking_maneuver import MarkingStationaryParkingManeuver

        self.maneuver = MarkingStationaryParkingManeuver()


class MarkingPastParkTask(MarkingAuditParkTask):
    """Train one marked parking approach using a lane-relative stop."""

    title = "垂直泊车车道超位驻车候选"

    def __init__(self, path, goal, sp, *, static=None, active_element=None, stop_past_m=None):
        super().__init__(path, goal, sp, static=static, active_element=active_element)
        from .parking_maneuver import MarkingPastParkingManeuver

        self.maneuver = MarkingPastParkingManeuver()
        if active_element is not None and stop_past_m is None:
            self.marking_failure = "连续泊车元素需独立核验车道超位目标"
        if stop_past_m is not None:
            if not 0.0 < stop_past_m < 6.0:
                raise ValueError("泊车超位目标必须位于已有限定预对齐范围内")
            self.maneuver.stop_past_m = stop_past_m

    def _configure_marking(self, marking):
        marking.include_same_direction_side_edges(self.goal)
        self.maneuver.past_route = marking.path


class StationaryAuditParkTask(AuditedParkTask):
    """Explicit irregular-parking trial with verified stationary planning."""

    title = "异形泊车驻车搜弧核查候选"

    def __init__(self, path, goal, sp, *, static=None):
        super().__init__(path, goal, sp)
        from .parking_maneuver import StationaryParkingManeuver

        self.maneuver = StationaryParkingManeuver()
        self.irregular_scene = (static is not None and
                                [s.name for s in static.sub_scenes] == ["异形车道泊车"] and
                                goal is not None)

    def step(self, msg, st, dt):
        if self.irregular_scene:
            return super().step(msg, st, dt)
        reason = "驻车搜弧候选仅接受带SDK终点的独立异形车道泊车场景"
        self.maneuver.acceptance["stationary_audit_error"] = reason
        control = self.maneuver._brake(msg.main_vehicle.gear)
        return TaskOutput(control, note=reason, failure=reason if abs(st.v) < 0.06 else "")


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
    "park-audit": AuditedParkTask,
    "park-slope-probe": SlopeTorqueTest,
    StraightTask.key: StraightTask,
    StopTask.key: StopTask,
    FollowTask.key: FollowTask,
    EmergencyStopTask.key: EmergencyStopTask,
    SpeedLimitTask.key: SpeedLimitTask,
    RightAngleTurnTask.key: RightAngleTurnTask,
    UTurnTask.key: UTurnTask,
    ContinuousTurnTask.key: ContinuousTurnTask,
    RingTurnTask.key: RingTurnTask,
    # 先用通用任务类型覆盖已下载的新场景（广度优先：先拿到真实基础分，再逐题细化决策层）
    "zadaoxingshi": TurnTask,          # 10 匝道行驶（有曲率）
    "cheliangbiandao": TurnTask,       # 11 车辆变道（待车道拓扑决策）
    "fulushirushichu": TurnTask,       # 12 辅路驶入驶出
    "huandaoshirushichu": TurnTask,    # 13 环岛驶入驶出
    "zuocechedaochaoche": TurnTask,    # 14 左侧车道超车（需超车状态机，见 KNOWN_ISSUES#10）
    "fuzalukuangchaoche": TurnTask,    # 15 复杂路况超车（同上）
    "chelianghuiru": TurnTask,         # 26 车辆汇入
    "cheliangqiechu": TurnTask,        # 27 车辆切出
    "shangxiapotingche": StopTask,     # 16 上下坡驻车
    "dingzilukoutongxing": TurnTask,   # 17 丁字路口
    "shizilukoutongxing": TurnTask,    # 18 十字路口
    "wubaohuzuozhuan": TurnTask,       # 19 无保护左转
    "youxingrenyouzhuan": TurnTask,    # 20 有行人右转
    "lvdengjinxing": StopTask,         # 25 绿灯禁行
    "chunzhichedaoboche": ParkTask,    # 21 垂直泊车
    "pingxingchedaoboche": ParkTask,   # 22 平行泊车
    "yixingchedaoboche": ParkTask,     # 23 异形泊车
    "xiepoboche": ParkTask,            # 24 斜坡泊车
}


def build_task(key: str, path: RoutePath, goal: Vector3 | None, sp: P.SceneParams, *, static=None) -> TaskBase:
    """未注册的场景先按直行任务跑（保证全部场景可运行，广度优先拿基础分）。"""
    if key == "follow-service-03" and static is not None:
        from .follow03_service import Follow03ServiceTask

        return Follow03ServiceTask(path, goal, sp, static=static)
    if key == "stop-service-02":
        from .stop02_service import ServiceStop02Task

        return ServiceStop02Task(path, goal, sp)
    if key == "stop-service-02-continuous":
        from .stop02_service import ContinuousPowerStop02Task

        return ContinuousPowerStop02Task(path, goal, sp)
    if key == "park-marking-audit":
        return MarkingAuditParkTask(path, goal, sp, static=static)
    if key == "park-marking-stationary":
        return MarkingStationaryParkTask(path, goal, sp, static=static)
    if key == "park-marking-past":
        return MarkingPastParkTask(path, goal, sp, static=static)
    if key == "park-marking-lead":
        from .parking_maneuver import CheckedLeadParking

        trial = MarkingPastParkTask(path, goal, sp, static=static)
        trial.maneuver = CheckedLeadParking()
        return trial
    if key in {"park-parallel-adjust", "park-slope-parallel-adjust"}:
        from .parking_parallel import ParallelPastTask, SlopeParallelPastTask

        trial = SlopeParallelPastTask if key == "park-slope-parallel-adjust" else ParallelPastTask
        return trial(path, goal, sp, static=static)
    if key == "park-stationary-audit":
        return StationaryAuditParkTask(path, goal, sp, static=static)
    if static is not None:
        if key == "signal-wait-25":
            from .signal_wait_25 import SignalWait25Task

            return SignalWait25Task(path, goal, sp, static=static)
        if key in {"zuocechedaochaoche", "fuzalukuangchaoche", "overtake-retry-15", "overtake-safety-review"}:
            from .overtake_task import OvertakeTask

            return OvertakeTask(
                path, goal, sp, static=static,
                retry_after_yield=(key == "overtake-retry-15"), review_footprints=(key == "overtake-safety-review"),
            )
        from .continuous import CONTINUOUS_KEYS, ContinuousTask

        if key in CONTINUOUS_KEYS:
            return ContinuousTask(path, goal, sp, static=static)
    return REGISTRY.get(key, StraightTask)(path, goal, sp)
