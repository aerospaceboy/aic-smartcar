"""AIC 智能驾驶仿真 - 通用车辆控制模块。

设计目标：只依赖比赛许可的 `metacar` 接口数据（route / trajectory / pose_gnss / main_vehicle），
不读取任何裁判保留字段。纵向与横向控制解耦，可被「车辆停止/跟车/转弯」等场景复用。

一、行驶进度（RoutePath.project）
  参考路线 route = [P0..Pn] 为折线。对自车位置 p=(x,y) 逐段做垂足投影，取最近段：
      s  = 已行驶弧长 = cum[k] + t*|P(k+1)-P(k)|,  t∈[0,1]
      e  = 横向偏差 = ±|p - proj|（左正右负，由段方向叉积定号）
      ψ  = 参考航向 = atan2(Δy, Δx)（弧度，车体系用 -radians(ori_z) 对齐）
  剩余里程 d = L - s，用于任务完成判定与末端降速。

二、纵向：PID + 加速度限幅（速率环）
  参考车速 v_ref 由"巡航目标 + 末端降速"给：
      v_ref = min(v_cruise, sqrt(2*a_dec*max(d - d_stop, 0) + v_end^2))
  加速度指令（P 主导，I 消除稳态误差，D 抑制超调）：
      a_cmd = clip(Kp*ev + Ki*∫ev dt + Kd*dev/dt, ±a_lim)
  实测加速度由 30Hz 车速差分并一阶低通得到 a_meas，增量式修正执行器：
      thr ← clip(thr + Kt*(a_cmd - a_meas)*dt, 0, thr_max)
  这样执行器增益再大也不会因稳态误差累积成阶跃（实测该车 K_thr≈110 m/s²/单位）。

三、横向：Pure Pursuit
  在参考折线上取前视点 Ld = clamp(k_ld*v + ld_min, ld_min, ld_max)：
      α = ψ_target - ψ_self ，κ = 2*sin(α) / Ld ，steering = clip(k_steer*κ, -1, 1)

四、执行器安全约束（对应竞赛扣分项）
  1) 油门与刹车互斥：同一帧只输出其中一个，另一个恒为 0；
  2) 刹车只用线性区（≤0.22），严禁 full-brake 抱死（实测 ±15 m/s² 抖动）；
  3) 起步阶段油门限幅 ≤0.02（实测 0.03 会在离合接合瞬间冲出 14 m/s²）；
  4) 实测 |a| 超阈值时立即回退执行器（保护加分项 |a|≤5 m/s²）。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field

from metacar import GearMode, VehicleControl

# ----------------------------------------------------------------------------
# 实车标定参数（来源：tools/calib_probe.py 在真实「车辆直行」场景的 455 帧实测）
# ----------------------------------------------------------------------------
K_THR = 186.0          # 油门静态增益 m/s²/单位：a ≈ (thr-0.012)*186，同时拟合 thr0.02→+1.53、thr0.03→+3.15
K_BRK = 27.0           # 制动增益 m/s²/单位（brk0.05/0.10/0.20 -> -1.54/-2.73/-5.40）
DRAG_PER_MPS = 0.05    # 滑行阻力系数 m/s² per (m/s)
THR_DEAD = 0.012       # 油门死区（≤0.01 实测无运动）
THR_LAUNCH_MAX = 0.020 # 起步阶段油门上限（实测 0.02 起步峰值 +4.17）
THR_MAX = 0.030        # 行驶阶段油门上限（实测 0.03 -> +3.15 m/s²）
BRK_MAX = 0.22         # 制动线性区上限（对应约 -5.4 m/s²）

V_LAUNCH = 1.0         # 起步低速区判定 m/s
A_LAUNCH = 1.2         # 起步阶段加速度指令上限 m/s²（压住离合接合冲击）
A_LIM = 1.5            # 加速度指令限幅 m/s²（留足 |a|≤5 的判罚裕度）
A_MEAS_TRIP = 3.6      # 实测加速度保护阈值 m/s²

# --- 脉冲起步（实测：连续给油接合冲击 8.2~9.1 m/s²，与油门大小几乎无关；
#     冲击在 4~5 帧内爬升，故用 2 帧通电 + 9 帧断电的脉冲，在爬升前切断扭矩）---
V_PULSE_END = 1.8      # 低于该速度使用脉冲起步 m/s
THR_PULSE = 0.020      # 脉冲通电油门
PULSE_ON = 2           # 通电帧数 @30Hz ≈ 66 ms
PULSE_OFF = 9          # 断电帧数 @30Hz ≈ 300 ms
THR_MID_CAP = 0.017    # 中速段（<V_MID）油门上限，抑制二次接合冲击
V_MID = 2.5            # 中速段结束速度 m/s


@dataclass
class PID:
    """标准 PID，带积分限幅与输出限幅（抗积分饱和）。"""

    kp: float
    ki: float
    kd: float
    out_lim: float
    i_lim: float = 2.0
    _i: float = 0.0
    _prev: float | None = field(default=None, repr=False)

    def reset(self) -> None:
        self._i = 0.0
        self._prev = None

    def step(self, err: float, dt: float) -> float:
        if dt <= 0:
            return 0.0
        self._i = max(-self.i_lim, min(self.i_lim, self._i + err * dt))
        d = 0.0 if self._prev is None else (err - self._prev) / dt
        self._prev = err
        u = self.kp * err + self.ki * self._i + self.kd * d
        return max(-self.out_lim, min(self.out_lim, u))


class RoutePath:
    """参考折线：弧长进度 / 横向偏差 / 航向查询。"""

    def __init__(self, points: list[tuple[float, float]]):
        self.pts = [(float(x), float(y)) for x, y in points]
        self.cum = [0.0]
        for i in range(1, len(self.pts)):
            self.cum.append(self.cum[-1] + math.dist(self.pts[i - 1], self.pts[i]))

    @classmethod
    def from_route(cls, route) -> "RoutePath":
        return cls([(p.x, p.y) for p in route])

    @property
    def length(self) -> float:
        return self.cum[-1] if self.cum else 0.0

    def project(self, x: float, y: float) -> tuple[float, float, float]:
        """返回 (进度 s, 横向偏差 e[左正], 参考航向 ψ[rad])。"""
        best = (float("inf"), 0.0, 0.0, 0.0)
        for i in range(len(self.pts) - 1):
            ax, ay = self.pts[i]
            bx, by = self.pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 <= 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
            px, py = ax + t * dx, ay + t * dy
            dist = math.hypot(x - px, y - py)
            if dist < best[0]:
                sign = 1.0 if (dx * (y - ay) - dy * (x - ax)) >= 0 else -1.0
                best = (dist, self.cum[i] + t * math.sqrt(seg2), sign * dist, math.atan2(dy, dx))
        return best[1], best[2], best[3]

    def point_at(self, s: float) -> tuple[float, float]:
        s = max(0.0, min(self.length, s))
        for i in range(len(self.pts) - 1):
            if self.cum[i + 1] >= s:
                seg = self.cum[i + 1] - self.cum[i]
                t = 0.0 if seg <= 1e-9 else (s - self.cum[i]) / seg
                ax, ay = self.pts[i]
                bx, by = self.pts[i + 1]
                return ax + t * (bx - ax), ay + t * (by - ay)
        return self.pts[-1]


class LongitudinalController:
    """PID 速度闭环 + 加速度限幅 + 增量式执行器修正。"""

    def __init__(self, v_cruise: float = 4.0, a_lim: float = A_LIM, v_end: float = 1.2):
        self.v_cruise = v_cruise
        self.a_lim = a_lim
        self.v_end = v_end
        self.pid = PID(kp=1.8, ki=0.4, kd=0.03, out_lim=a_lim)
        self.trim = 0.0      # 加速度积分补偿（吸收模型偏差/阻力）
        self.v_ref_lim = 0.0 # 参考车速（受加速度限幅后的斜坡）
        self.thr = 0.0
        self.brk = 0.0
        self.a_f = 0.0
        self._cyc = 0
        self._launched = False

    def reset(self) -> None:
        self.pid.reset()
        self.trim = 0.0
        self.v_ref_lim = 0.0
        self.thr = 0.0
        self.brk = 0.0
        self.a_f = 0.0
        self._cyc = 0
        self._launched = False

    def v_ref(self, remaining: float) -> float:
        """巡航 + 末端按运动学降速 v=sqrt(2*a*d + v_end^2)，避免冲出终点。"""
        d = max(0.0, remaining - 0.3)
        if d <= (self.v_end**2) / (2 * 1.2):
            return self.v_end
        return min(self.v_cruise, math.sqrt(2 * 1.2 * d + self.v_end**2))

    def step(self, v: float, a_meas: float, remaining: float, dt: float) -> tuple[float, float, float]:
        """返回 (throttle, brake, a_cmd)。执行器保证互斥。"""
        self.a_f = 0.6 * self.a_f + 0.4 * a_meas

        # 阶段一：脉冲起步（v < V_PULSE_END）——避开固定接合扭矩造成的 8+ m/s² 冲击
        if not self._launched:
            self._cyc += 1
            if v >= V_PULSE_END:
                self._launched = True                 # 已建立车速，切换到闭环
                self.pid.reset()
                self.v_ref_lim = v
            else:
                on = (self._cyc % (PULSE_ON + PULSE_OFF)) < PULSE_ON
                self.thr = THR_PULSE if on else 0.0
                self.brk = 0.0
                return self.thr, self.brk, 0.0

        # 阶段二/三：参考车速斜坡限幅 + PID + 加速度限幅
        target = self.v_ref(remaining)
        self.v_ref_lim += max(-self.a_lim * dt, min(self.a_lim * dt, target - self.v_ref_lim))

        a_cmd = self.pid.step(self.v_ref_lim - v, dt)
        if v < V_LAUNCH:
            a_cmd = min(a_cmd, A_LAUNCH)  # 低速段限幅，压住离合接合冲击

        # 实测加速度越界 → 立即反向回退，保护 |a|≤5 m/s² 加分项
        if self.a_f > A_MEAS_TRIP:
            a_cmd = min(a_cmd, -0.3)
        elif self.a_f < -A_MEAS_TRIP:
            a_cmd = max(a_cmd, 0.3)

        # 加速度误差积分补偿（修正 K_thr/K_brk 标定残差）
        self.trim += 0.25 * (a_cmd - self.a_f) * dt
        self.trim = max(-0.8, min(0.8, self.trim))

        net = a_cmd + DRAG_PER_MPS * max(v, 0.0) + self.trim   # 阻力补偿前馈
        # ponytail: 巡航段 net≈0.2，thr_t 落在死区 0.012 附近，0.003/帧的速率限幅会让油门在
        # 0/0.012~0.02 之间轻微抖动（加速度纹波 ±1 m/s²，实测峰值仍 ≤3.6，远低于 5 的判罚线）。
        # 若后续要更平滑：给 thr_t 加 ±0.002 滞环，或把 trim 增益下调到 0.1。
        if net > 0:
            cap = THR_MID_CAP if v < V_MID else THR_MAX   # 中速段限幅抑制二次接合
            thr_t = min(cap, THR_DEAD + net / K_THR)   # 死区偏置 + 静态逆模型
            self.thr += max(-0.003, min(0.003, thr_t - self.thr))
            self.brk = 0.0
        else:
            brk_t = min(BRK_MAX, -net / K_BRK)
            self.brk += max(-0.02, min(0.02, brk_t - self.brk))
            self.thr = 0.0
        if 0 < self.brk < 0.01:
            self.brk = 0.0
        return self.thr, self.brk, a_cmd


class PurePursuit:
    """横向 Pure Pursuit：前视点曲率 -> 归一化转向。"""

    def __init__(self, k_ld: float = 0.55, ld_min: float = 3.0, ld_max: float = 12.0, k_steer: float = 9.0):
        self.k_ld = k_ld
        self.ld_min = ld_min
        self.ld_max = ld_max
        self.k_steer = k_steer

    def steering(self, path: RoutePath, s: float, v: float, yaw: float) -> float:
        ld = max(self.ld_min, min(self.ld_max, self.k_ld * max(v, 0.0) + self.ld_min))
        tx, ty = path.point_at(s + ld)
        alpha = math.atan2(ty - path.point_at(s)[1], tx - path.point_at(s)[0]) - yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        kappa = 2.0 * math.sin(alpha) / ld
        # 符号约定：本 SDK 中 steering=+1 为右转，因此取负号（与官方 examples/main.py
        # 的 `steering = degrees(-steering_angle)/45` 一致）。
        return max(-1.0, min(1.0, -self.k_steer * kappa))


@dataclass
class Controller:
    """纵向 + 横向组合，输出 VehicleControl。"""

    path: RoutePath
    v_cruise: float = 4.0
    a_lim: float = A_LIM
    lon: LongitudinalController = None  # type: ignore[assignment]
    pp: PurePursuit = field(default_factory=PurePursuit)

    def __post_init__(self) -> None:
        if self.lon is None:
            self.lon = LongitudinalController(v_cruise=self.v_cruise, a_lim=self.a_lim)

    def step(self, x: float, y: float, yaw: float, v: float, a_meas: float, dt: float, d_goal: float | None = None):
        """返回 (VehicleControl, 进度 s, 横向偏差 e, 剩余 d)。

        d_goal: 到任务终点的直线距离（场景 end_point）；缺省时用参考路线剩余里程。
        """
        s, e, _psi = self.path.project(x, y)
        remaining = self.path.length - s if d_goal is None else d_goal
        thr, brk, _a = self.lon.step(v, a_meas, remaining, dt)
        steer = self.pp.steering(self.path, s, v, yaw)
        vc = VehicleControl(gear=GearMode.DRIVE, throttle=thr, brake=brk, steering=steer)
        return vc, s, e, remaining


def _selftest() -> None:
    """最小可运行自检：python aic_control.py --selftest"""
    from metacar import Vector3

    route = [Vector3(x=-1.88, y=-2.07 + 0.0, z=0.0), Vector3(x=-1.88, y=-27.07, z=0.0), Vector3(x=-1.88, y=-52.07, z=0.0)]
    p = RoutePath.from_route(route)
    assert abs(p.length - 50.0) < 1e-6, p.length
    s, e, psi = p.project(-1.88, -27.07)
    assert abs(s - 25.0) < 1e-6 and abs(e) < 1e-9, (s, e)
    s2, e2, _ = p.project(-1.38, -27.07)
    assert abs(s2 - 25.0) < 1e-6 and abs(e2 - 0.5) < 1e-6, (s2, e2)  # +x 侧为左偏
    assert abs(psi + math.pi / 2) < 1e-9
    px, py = p.point_at(40.0)
    assert abs(px + 1.88) < 1e-6 and abs(py + 42.07) < 1e-6, (px, py)

    pid = PID(kp=1.8, ki=0.5, kd=0.05, out_lim=1.5)
    assert pid.step(10.0, 1 / 30) == 1.5  # 输出限幅
    assert pid.step(-10.0, 1 / 30) == -1.5

    lon = LongitudinalController(v_cruise=4.0)
    assert lon.v_ref(50.0) == 4.0
    assert lon.v_ref(0.5) < 2.0  # 末端降速
    for v, a, rem in ((0.0, 0.0, 50), (0.5, 4.0, 40), (3.0, -0.2, 20), (4.0, 0.1, 10)):
        thr, brk, a_cmd = lon.step(v, a, rem, 1 / 30)
        assert not (thr > 0 and brk > 0), (thr, brk)      # 油门刹车互斥
        assert 0.0 <= thr <= THR_MAX and 0.0 <= brk <= BRK_MAX
        assert abs(a_cmd) <= A_LIM + 1e-9

    pp = PurePursuit()
    steer = pp.steering(p, 25.0, 4.0, -math.pi / 2)
    assert abs(steer) < 1e-6, steer                       # 航向对齐 -> 直行
    # 航向相对参考方向左偏(+0.05rad)时，应给出正向（右转）修正；符号反了会正反馈发散
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 + 0.05) > 0, "横向修正方向错误"
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 - 0.05) < 0
    print("[selftest] RoutePath / PID / LongitudinalController / PurePursuit 全部通过")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        _selftest()
