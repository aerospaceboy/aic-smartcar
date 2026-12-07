"""车辆状态解析 + 纵向/横向组合控制器。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from metacar import GearMode, SceneStaticData, SimCarMsg, Vector3, VehicleControl

from . import params as P
from .geometry import RoutePath
from .lateral import PurePursuit
from .longitudinal import LongitudinalController


@dataclass
class VehicleState:
    """一帧车辆状态（全部来自许可报文）。"""

    x: float
    y: float
    yaw: float          # 与路点航向同一约定：-radians(ori_z)
    ori_z_deg: float
    v: float            # m/s
    a: float            # m/s²（30Hz 差分）
    s: float            # 路线弧长进度
    e: float            # 横向偏差（左正）
    d_goal: float       # 到任务终点直线距离
    sim_t: float


@dataclass
class VehicleController:
    """纵向 + 横向组合；v_target 由场景任务决定，底层控制律保持与基线一致。"""

    path: RoutePath
    sp: SceneParams = field(default_factory=P.SceneParams)
    lon: LongitudinalController | None = None
    pp: PurePursuit = field(default_factory=PurePursuit)

    def __post_init__(self) -> None:
        if self.lon is None:
            self.lon = LongitudinalController(
                v_cruise=self.sp.v_cruise, a_lim=self.sp.a_lim, v_end=self.sp.v_end, a_dec=self.sp.a_dec
            )

    def taper_speed(self, d_goal: float) -> float:
        """运动学锥形降速：到点前把车速收到 v_end -> 0。"""
        return self.lon.v_ref(d_goal)

    def compute(self, st: VehicleState, dt: float, v_target: float) -> VehicleControl:
        thr, brk, _a = self.lon.step(st.v, st.a, v_target, dt)
        steer = self.pp.steering(self.path, st.s, st.v, st.yaw)
        return VehicleControl(gear=GearMode.DRIVE, throttle=thr, brake=brk, steering=steer)

    def brake_cmd(self, level: float, steering: float = 0.0) -> VehicleControl:
        self.lon.thr = 0.0
        self.lon.brk = max(0.0, min(P.BRK_MAX, level))
        return VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=self.lon.brk, steering=steering)


def parse_state(msg: SimCarMsg, path: RoutePath, goal: Vector3 | None, prev: tuple[float, float] | None) -> VehicleState:
    """把报文解析成 VehicleState；a 由相邻帧车速差分得到。"""
    pose = msg.pose_gnss
    v = float(msg.main_vehicle.speed)
    sim_t = float(msg.scene_status.used_time)
    a = 0.0
    if prev is not None and sim_t > prev[1]:
        a = (v - prev[0]) / (sim_t - prev[1])
    s, e, _psi = path.project(pose.pos_x, pose.pos_y)
    if goal is not None:
        d_goal = math.hypot(pose.pos_x - goal.x, pose.pos_y - goal.y)
    else:
        d_goal = max(0.0, path.length - s)
    return VehicleState(
        x=pose.pos_x, y=pose.pos_y, yaw=-math.radians(pose.ori_z), ori_z_deg=pose.ori_z,
        v=v, a=a, s=s, e=e, d_goal=d_goal, sim_t=sim_t,
    )


def build_path(static: SceneStaticData, goal: Vector3 | None = None) -> RoutePath:
    """构建参考折线；若终点在路线末端之外，补上终点，避免末端前视点被截断导致横向失权。"""
    pts = [(p.x, p.y) for p in static.route]
    # 只有终点就在路线末端附近时才补点（避免连续道路等「终点不在本条路线末端」的场景
    # 被追加一条数百米的虚假直线段：L1 实测因此产生 886 m 假路段并导致偏出参考路线）。
    if goal is not None and pts and 0.3 < math.dist(pts[-1], (goal.x, goal.y)) < 20.0:
        pts.append((goal.x, goal.y))
    return RoutePath(pts)
