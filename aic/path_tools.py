"""弯道场景工具层：曲率估计、动态限速、投影连续性、自适应 Pure Pursuit。

设计约定（与 :class:`aic.geometry.RoutePath` 保持一致）：
  * 横向偏差 ``e`` 左偏为正；参考航向 ``psi = atan2(dy, dx)``。
  * 曲率 ``kappa = dpsi/ds``：左转（逆时针）为正，右转为负。
  * 本 SDK ``steering=+1`` 为右转，因此「曲率 -> 转向」必须取负号。

本模块只做几何计算，不导入仿真器 / metacar，可脱离场景单独测试。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import RoutePath

_EPS = 1e-9
# 闭合路径判定：首尾点重合（1e-6 m 容差，远小于比赛任何车道尺寸）。
_CLOSED_TOL = 1e-6


@dataclass
class CurveInfo:
    """某一点的曲率信息（用于上报 / 调试，不参与计算）。"""

    kappa: float  # 曲率 1/m（左转为正，右转为负，与 e 的正向一致：e 左正）
    s: float      # 该曲率对应的弧长位置
    heading: float  # 该处参考航向 rad


class PathTools:
    """参考折线的曲率与沿线工具（全部只用几何，不依赖仿真）。"""

    def __init__(self, path: RoutePath, smooth_window: float = 6.0):
        self.path = path
        self.smooth_window = float(smooth_window)
        pts = path.pts
        # 首尾点重合的折线按闭合环处理：s 越界时绕回起点，曲率/航向在接缝处连续。
        self._closed = (
            len(pts) >= 3
            and path.length > _EPS
            and math.dist(pts[0], pts[-1]) <= _CLOSED_TOL
        )

    # ------------------------------------------------------------------ 内部几何
    def _wrap_s(self, s: float) -> float:
        """闭合路径取模（支持负 s），开放路径裁剪到 [0, length]。"""
        if self._closed:
            return s % self.path.length
        return max(0.0, min(self.path.length, s))

    def _point(self, s: float) -> tuple[float, float]:
        return self.path.point_at(self._wrap_s(s))

    # ------------------------------------------------------------------ 曲率
    def curvature_at(self, s: float, window: float | None = None) -> float:
        """用 s±window/2 三点外接圆估计曲率；退化情况（共线）返回 0。

        三点 |p1-p0|、|p2-p1|、|p2-p0| 构成三角形，外接圆半径 R 满足
        ``1/R = 2*|cross| / (|a|*|b|*|c|)``；用有符号 cross 保留左/右弯符号。
        三点共线时 cross -> 0，曲率平滑趋于 0，不会出现 inf/nan。
        """
        w = self.smooth_window if window is None else abs(float(window))
        if w <= _EPS:
            return 0.0
        half = 0.5 * w
        x0, y0 = self._point(s - half)
        x1, y1 = self._point(s)
        x2, y2 = self._point(s + half)

        ax, ay = x1 - x0, y1 - y0
        bx, by = x2 - x1, y2 - y1
        cx, cy = x2 - x0, y2 - y0
        la = math.hypot(ax, ay)
        lb = math.hypot(bx, by)
        lc = math.hypot(cx, cy)
        if la <= _EPS or lb <= _EPS or lc <= _EPS:
            return 0.0

        cross = ax * by - ay * bx
        # 近共线：|cross|/(la*lb) ≈ 转角，阈值以下的曲率在数值上无意义。
        if abs(cross) <= 1e-12 * la * lb:
            return 0.0
        kappa = 2.0 * cross / (la * lb * lc)
        return kappa if math.isfinite(kappa) else 0.0

    def heading_at(self, s: float) -> float:
        """s 处参考航向（中心差分切线，闭合环跨接缝连续）。"""
        if self.path.length <= _EPS:
            return 0.0
        d = max(0.05, min(0.5, 0.25 * self.smooth_window))
        x0, y0 = self._point(s - d)
        x1, y1 = self._point(s + d)
        if math.hypot(x1 - x0, y1 - y0) <= _EPS:
            return 0.0
        return math.atan2(y1 - y0, x1 - x0)

    def max_curvature_ahead(self, s: float, dist: float) -> float:
        """s..s+dist 区间内的最大 |曲率|（用于弯前降速）。"""
        dist = float(dist)
        if dist <= _EPS:
            return abs(self.curvature_at(s))
        # 采样步长 0.25~1 m：既不会漏掉参赛场景里的短急弯，也不会太贵。
        step = max(0.25, min(1.0, dist / 16.0))
        n = max(1, int(math.ceil(dist / step)))
        worst = 0.0
        for i in range(n + 1):
            k = abs(self.curvature_at(s + dist * i / n))
            if k > worst:
                worst = k
        return worst

    def speed_for_curvature(
        self,
        s: float,
        v_cruise: float,
        a_lat_max: float,
        lookahead: float = 12.0,
    ) -> float:
        """基于曲率的动态限速：``v = min(v_cruise, sqrt(a_lat_max / max(|kappa|, eps)))``。

        曲率取 s..s+lookahead 区间内的最大值，保证弯前提前减速。
        """
        kappa = self.max_curvature_ahead(s, max(0.0, lookahead))
        if kappa <= _EPS:
            return float(v_cruise)
        v_curve = math.sqrt(max(0.0, float(a_lat_max)) / kappa)
        return min(float(v_cruise), v_curve)


class ProjectionTracker:
    """保持路径投影连续性：只在上一帧 s 的邻域内搜索。

    这样 U 型弯/环形的两条相邻分支、以及环形路径的「下一圈同一位置」都不会被
    误选；邻域解与上一帧相差超过 ``jump_limit``（或邻域内无解）时才回退全局投影，
    并把 ``jumped`` 置 True。
    """

    def __init__(self, path: RoutePath, window: float = 8.0, jump_limit: float = 3.0):
        self.path = path
        self.window = float(window)
        self.jump_limit = float(jump_limit)
        self._s = 0.0
        self._jumped = False
        self._started = False

    @property
    def s(self) -> float:
        return self._s

    @property
    def jumped(self) -> bool:
        return self._jumped

    def update(self, x: float, y: float) -> tuple[float, float, float]:
        """返回 (s, e, psi)，与 RoutePath.project 语义一致，但带连续性约束。"""
        self._jumped = False
        if not self._started:
            # 首帧没有历史，只能全局投影；这是初始化，不算跳变。
            s, e, psi = self.path.project(x, y)
            self._s = s
            self._started = True
            return s, e, psi

        local = project_segment(
            self.path, x, y, self._s - self.window, self._s + self.window
        )
        if local is not None and abs(local[0] - self._s) <= self.jump_limit + _EPS:
            self._s = local[0]
            return local

        # ponytail: 邻域失效才回退全局。环形路径的 s 在跑满一圈后停在 length
        # （不会绕回 0），因此单圈进度严格单调；若将来需要多圈累计，在调用方
        # 用圈数 * length 自行累加即可。
        s, e, psi = self.path.project(x, y)
        self._s = s
        self._jumped = True
        return s, e, psi


def project_segment(
    path: RoutePath, x: float, y: float, s_from: float, s_to: float
) -> tuple[float, float, float] | None:
    """只在 [s_from, s_to] 弧长范围内做垂足投影，返回 (s, e, psi)，无解返回 None。

    与 ``RoutePath.project`` 的区别：投影点被约束在给定弧长区间内（区间端点也会
    产生候选），用于 ProjectionTracker 的邻域搜索。
    """
    if s_from > s_to:
        s_from, s_to = s_to, s_from
    total = path.length
    s_from = max(0.0, min(total, float(s_from)))
    s_to = max(0.0, min(total, float(s_to)))
    if s_to - s_from <= _EPS:
        return None

    best: tuple[float, float, float] | None = None
    best_dist = float("inf")
    for i in range(len(path.pts) - 1):
        seg_lo = path.cum[i]
        seg_hi = path.cum[i + 1]
        seg_len = seg_hi - seg_lo
        if seg_len <= _EPS:
            continue
        if seg_hi < s_from or seg_lo > s_to:
            continue

        ax, ay = path.pts[i]
        bx, by = path.pts[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy

        # 无约束垂足参数，再夹到本段与 s 区间交叠的部分。
        t = ((x - ax) * dx + (y - ay) * dy) / seg2
        lo = max(s_from, seg_lo)
        hi = min(s_to, seg_hi)
        t = max((lo - seg_lo) / seg_len, min((hi - seg_lo) / seg_len, t))
        px, py = ax + t * dx, ay + t * dy
        dist = math.hypot(x - px, y - py)
        if dist < best_dist - 1e-12:
            s = seg_lo + t * seg_len
            # e 左偏为正：cross(direction, point-a) >= 0 表示点在左侧。
            sign = 1.0 if (dx * (y - ay) - dy * (x - ax)) >= 0 else -1.0
            best_dist = dist
            best = (s, sign * dist, math.atan2(dy, dx))
    return best


def boundary_margin(path: RoutePath, x: float, y: float, half_width: float) -> float:
    """车辆中心到车道边界的余量（米）：half_width - |e|。负值表示已越界。"""
    _, e, _ = path.project(x, y)
    return float(half_width) - abs(e)


def lateral_curvature_to_steer(kappa: float, k_steer: float = 9.0) -> float:
    """曲率 -> 归一化转向（本 SDK steering=+1 为右转，故取负号）。"""
    return max(-1.0, min(1.0, -float(k_steer) * float(kappa)))


class AdaptivePurePursuit:
    """自适应前视距离 + 转向速率限制的 Pure Pursuit。

    ``Ld = clip(k_v*v + k_k/|kappa_ref|, ld_min, ld_max)``，其中 kappa_ref 取
    s 前方 ``ld_max`` 范围内的最大曲率；输出再经转向变化率限制。
    """

    def __init__(
        self,
        k_v: float = 0.55,
        k_k: float = 6.0,
        ld_min: float = 1.6,
        ld_max: float = 15.0,
        k_steer: float = 9.0,
        max_steer_rate: float = 2.5,
    ):
        self.k_v = float(k_v)
        self.k_k = float(k_k)
        self.ld_min = float(ld_min)
        self.ld_max = float(ld_max)
        self.k_steer = float(k_steer)
        self.max_steer_rate = float(max_steer_rate)
        self.prev_steer = 0.0

    def reset(self) -> None:
        self.prev_steer = 0.0

    def steering(
        self,
        path: RoutePath,
        tools: PathTools,
        s: float,
        v: float,
        yaw: float,
        dt: float,
        x: float | None = None,
        y: float | None = None,
    ) -> float:
        """标准 Pure Pursuit。

        几何定义（修正版）：前视目标点 T = path.point_at(s + Ld_arc)；
            α = atan2(Ty - Py, Tx - Px) - yaw        # 车辆指向前视点的方位角 - 车辆航向
            L = |T - P|                              # 车辆到目标点的**直线弦长**（不是弧长）
            κ = 2·sin α / L
            steer = clip(-k_steer·κ)                 # 本 SDK steer=+1 为右转
        早期版本误用 α = ψ_path(s+Ld) - yaw（路径切线航向差），在 R=3m 急弯上 α→π 使 sin α→0，
        转向输出退化，是 05 首测切弯的真正原因。
        """
        px = float(x) if x is not None else path.point_at(s)[0]
        py = float(y) if y is not None else path.point_at(s)[1]

        kappa_ref = tools.max_curvature_ahead(s, self.ld_max)
        ld_speed = self.k_v * max(0.0, float(v))
        ld_arc = max(self.ld_min, min(self.ld_max, ld_speed))
        if kappa_ref > 0.02:
            ld_arc = max(self.ld_min, min(ld_arc, self.k_k / kappa_ref))

        tx, ty = path.point_at(s + ld_arc)
        alpha = math.atan2(ty - py, tx - px) - float(yaw)
        alpha = (alpha + math.pi) % (2.0 * math.pi) - math.pi
        chord = math.hypot(tx - px, ty - py)
        kappa = 0.0 if chord < 1e-6 else 2.0 * math.sin(alpha) / chord
        steer = max(-1.0, min(1.0, -self.k_steer * kappa))

        # 转向变化率限制：|steer - prev| <= max_steer_rate*dt。
        max_delta = self.max_steer_rate * max(0.0, float(dt))
        delta = max(-max_delta, min(max_delta, steer - self.prev_steer))
        steer = self.prev_steer + delta
        self.prev_steer = steer
        return steer
