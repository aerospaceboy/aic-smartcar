"""实车标定参数（唯一定义处，改动即影响所有场景）。

全部数值来自真实「车辆直行」场景的实车标定（见 ALGORITHM_STRAIGHT.md 第二节）。
注意：不同车辆/场景的动力参数可能不同，场景级差异请通过 `SceneParams` 覆盖，不要改这里。
"""

from __future__ import annotations

from dataclasses import dataclass

# --- 执行器静态模型（实测拟合）---
K_THR = 186.0          # 油门增益 m/s²/单位：a ≈ (thr-0.012)*186
K_BRK = 27.0           # 制动增益 m/s²/单位：a ≈ -27*brake
DRAG_PER_MPS = 0.05    # 滑行阻力 m/s² per (m/s)
THR_DEAD = 0.012       # 油门死区（≤0.01 实测无运动）
THR_MAX = 0.030        # 行驶段油门上限
BRK_MAX = 0.22         # 制动线性区上限（>0.25 或满刹会抱死振荡）

# --- 起步脉冲（实测：连续给油接合冲击 8.2~9.1 m/s²）---
V_PULSE_END = 1.8      # 低于该速度用脉冲起步
SETTLE_FRAMES = 15     # 起步前静置帧数：让场景完成车辆落位，避免第 1 帧脉冲触发离合冲击
LAUNCH_STRATEGY = "pulse"   # "pulse"=脉冲起步(默认，冲击约 3.6~14) / "plain"=连续小油门斜坡起步
PLAIN_LAUNCH_THR = 0.013    # plain 策略的起步油门（死区上沿）
THR_PULSE = 0.020
PULSE_ON = 2           # 通电帧数 @30Hz
PULSE_OFF = 9          # 断电帧数 @30Hz
THR_MID_CAP = 0.017    # 中速段油门上限（抑制二次接合冲击）
V_MID = 2.5

# --- 安全限幅 ---
V_LAUNCH = 1.0         # 低速段判定
A_LAUNCH = 1.2         # 低速段加速度指令上限
A_LIM = 1.5            # 加速度指令限幅（规则加分项 |a|≤5，留足裕度）
A_MEAS_TRIP = 3.6      # 实测加速度保护阈值

# --- 车辆/道路几何（实测报文）---
VEH_LEN = 4.814
VEH_W = 2.18
LANE_W = 3.75
LANE_HALF_FREE = LANE_W / 2 - VEH_W / 2   # 不压线允许的最大横向偏差 ≈0.785 m

# --- 场景通用默认 ---
SPEED_LIMIT_KMH = 60.0  # 规则：未特别说明的场景限速 60 km/h


@dataclass
class SceneParams:
    """场景级参数覆盖（只放允许差异化的量）。"""

    v_cruise: float = 4.0      # 巡航目标车速 m/s
    a_lim: float = A_LIM       # 加速度指令限幅
    a_dec: float = 1.2         # 末端规划减速度 m/s²
    v_end: float = 1.2         # 末端降速下限 m/s
    gap_target: float = 5.15   # 跟车/紧急停止目标中心距 m（规则 5.0，容错 0.2 -> 取 5.15：车身净空 5.15-4.814=0.34 m）
    gap_min: float = 5.0       # 规则最小间隔 m（小于即扣分）
    # --- 横向（弯道）参数，供 TurnTask 自适应读取 ---
    a_lat_max: float = 1.8     # 允许横向加速度 m/s²
    k_k: float = 0.6           # 自适应前视曲率项 L_d = k_v*v + k_k/|κ|
    smooth_window: float = 2.0 # 曲率估计窗口 m（短弧需小于弧长）
    k_steer: float = 9.0       # 曲率->转向增益（保留经验值；实测 κ≈0.25·steer 对应 4.0，A/B 见 CALIB_STEER.md）
    turn_lookahead: float = 14.0  # 弯前预判距离 m
    lane_half: float = LANE_HALF_FREE
    stop_tol: float = 0.10     # 精准停车容差 m（规则容错 0.2 m）
    hold_sec: float = 5.0      # 停车后保持时间 s
    speed_ratio: float = 0.95  # 限速场景的巡航比例（留超速裕度）
