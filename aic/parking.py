"""泊车任务框架（21/22/23/24 共用）。

数据来源（全部为合法接口字段）：
  - 车位：`SimCarMsg.obstacles` 中 `ObstacleType.PARKING_SLOT(30)` 的
    `pos_x/pos_y/ori_z/length/width`（实测 21 号场景：中心 (-7.8,-0.12)、L=5.5、W=2.5、ori_z=0）
  - 参考路线：`SceneStaticData.route`（实测终点即车位中心）
  - 自车：`pose_gnss` + `main_vehicle.length/width`（4.814 / 2.18）

控制策略（先简后繁，不做 Hybrid A*）：
  1. APPROACH：沿参考路线行驶，速度同时受「曲率限速」「终点锥形降速」「泊车减速段」约束；
  2. ALIGN：d_goal < 6 m 时降到 ≤2.0 m/s，前视缩短（ld_min=1.2）以提高末段跟踪精度；
  3. INSERT：d_goal < 1.2 m 时降到 ≤0.8 m/s，若航向误差 >10° 先原地修正（前进/倒车最小半径内摆动）；
  4. HOLD：位置误差 ≤0.30 m 且航向误差 ≤6° 且 v<0.08 → 驻车保持 3 s → 完成。
安全：与相邻停放车辆包围盒净空 <0.30 m 时轻制动；不满足入位容差则原地重试一次，仍失败则驻车并记录原因。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from metacar import GearMode, ObstacleType, VehicleControl

from . import params as P


@dataclass
class SlotInfo:
    x: float
    y: float
    psi: float          # 车位朝向（与车辆 yaw 同一约定：-radians(ori_z)）
    length: float
    width: float


def find_slot(msg, d_goal: float = 0.0) -> SlotInfo | None:
    """取离自车/终点最近的停车位障碍物。"""
    best = None
    for o in msg.obstacles:
        if o.type != ObstacleType.PARKING_SLOT:
            continue
        d = math.hypot(o.pos_x - msg.pose_gnss.pos_x, o.pos_y - msg.pose_gnss.pos_y)
        if best is None or d < best[0]:
            best = (d, SlotInfo(o.pos_x, o.pos_y, -math.radians(o.ori_z), o.length, o.width))
    return None if best is None else best[1]


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def car_clearance(msg, ego_len: float = P.VEH_LEN, ego_w: float = P.VEH_W) -> float:
    """自车与最近停放车辆的包围盒净空（负值=重叠）。用轴对齐近似，斜向停放略保守。"""
    ex, ey = msg.pose_gnss.pos_x, msg.pose_gnss.pos_y
    eyaw = -math.radians(msg.pose_gnss.ori_z)
    best = 1e9
    for o in msg.obstacles:
        if o.type == ObstacleType.PARKING_SLOT:
            continue
        dx, dy = o.pos_x - ex, o.pos_y - ey
        c, s = math.cos(eyaw), math.sin(eyaw)
        # 转到自车坐标系
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        half_sum_x = (ego_len + o.length) / 2
        half_sum_y = (ego_w + o.width) / 2
        gap_x = abs(lx) - half_sum_x
        gap_y = abs(ly) - half_sum_y
        best = min(best, max(gap_x, gap_y))
    return best


@dataclass
class ParkPlanner:
    """泊车阶段机与目标计算。"""

    tol_pos: float = 0.30        # 位置容差 m
    tol_yaw_deg: float = 6.0     # 航向容差
    hold_sec: float = 3.0
    phase: str = "APPROACH"
    hold_t: float = 0.0
    done: bool = False
    retried: bool = False
    note: str = ""

    def target_heading(self, slot: SlotInfo, ego_yaw: float) -> float:
        """车位长轴方向两个候选里，取与自车当前航向夹角更小的那个（前进入位/倒车入位均可）。"""
        a = slot.psi
        b = wrap(slot.psi + math.pi)
        return a if abs(wrap(a - ego_yaw)) <= abs(wrap(b - ego_yaw)) else b

    def step(self, slot: SlotInfo, d_goal: float, ego_yaw: float, v: float,
             clearance: float, dt: float, v_cap: float) -> tuple[str, float, float, bool]:
        """返回 (阶段, 目标车速上限, 制动指令(0=不制动), 是否完成)。"""
        heading_err = abs(wrap(self.target_heading(slot, ego_yaw) - ego_yaw))
        self.note = (f"{self.phase} d={d_goal:.2f} hd={math.degrees(heading_err):.0f}° "
                     f"clr={clearance:.2f}")

        if self.done:
            return "HOLD", 0.0, 0.0, True

        # 安全：贴车过近先轻制动（不进入碰撞）
        if clearance < 0.30:
            return self.phase, 0.0, 0.18, False

        if self.phase == "APPROACH" and d_goal < 6.0:
            self.phase = "ALIGN"
        if self.phase == "ALIGN" and d_goal < 1.2:
            self.phase = "INSERT"

        if self.phase == "APPROACH":
            return self.phase, v_cap, 0.0, False
        if self.phase == "ALIGN":
            return self.phase, min(v_cap, 2.0), 0.0, False

        # INSERT：低速贴入；满足容差即驻车保持
        arrived = d_goal <= self.tol_pos and math.degrees(heading_err) <= self.tol_yaw_deg
        if arrived and v < 0.08:
            self.hold_t += dt
            if self.hold_t >= self.hold_sec:
                self.done = True
                return "HOLD", 0.0, 0.0, True
            return "HOLD", 0.0, 0.0, False
        if d_goal <= self.tol_pos and v >= 0.08:
            return "INSERT", 0.0, 0.12, False      # 已到位但还在动 -> 收速
        return "INSERT", 0.6, 0.0, False


def dock_command(ego_x: float, ego_y: float, ego_yaw: float, target: SlotInfo,
                 target_yaw: float, v: float) -> tuple[float, float, float, bool]:
    """低速入位（前进）P 控制：返回 (转向, 目标车速, 制动, 是否到位)。

    坐标变换到自车系：fx 前向、fy 左向。
      横向/方位误差角 = heading_err + atan2(fy, fx)
      steer = clip(-(k_psi*heading_err + k_lat*atan2(fy, fx)))     # steer=+1 为右转
    目标在车后（fx<0）时不自作主张倒车，返回制动让上层决定（当前场景为前进入位）。
    """
    ex, ey = target.x - ego_x, target.y - ego_y
    c, s = math.cos(ego_yaw), math.sin(ego_yaw)
    fx = c * ex + s * ey
    fy = -s * ex + c * ey
    dist = math.hypot(ex, ey)
    heading_err = wrap(target_yaw - ego_yaw)
    k_psi, k_lat = 2.2, 1.6
    steer = max(-1.0, min(1.0, -(k_psi * heading_err + k_lat * math.atan2(fy, max(abs(fx), 0.4)))))
    arrived = dist <= 0.22 and abs(heading_err) <= math.radians(4.0) and v < 0.06
    if fx < -0.15 or dist > 8.0:
        return steer, 0.0, 0.12, False           # 目标在后方/过远：先停，交由上层调整
    v_t = max(0.18, min(0.85, 0.9 * dist))
    if dist < 0.45:
        v_t = 0.22
    return steer, v_t, 0.0, arrived
