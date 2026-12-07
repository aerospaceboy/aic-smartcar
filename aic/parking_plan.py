"""几何泊车规划器（纯离线，只依赖 math，可单独单测；不连接仿真器）。

用途：为 21 垂直 / 22 平行泊车生成「预对齐位姿 + 倒车圆弧」参考轨迹，并做车身与
相邻车辆的间距检查。现有 `aic.parking.ParkTask` 只做前进入位，21 实测航向误差 26°、
22/23 停在 11 m 外——本模块补的就是这一段几何规划。

坐标与符号约定（与 `aic.parking` / `aic.tasks` 一致）：
  - yaw 为数学约定：x 轴前、y 轴左；前向 = (cos yaw, sin yaw)，左向 = (-sin yaw, cos yaw)。
  - 车位 `psi` 是车位长轴方向；`Slot.length` 沿长轴、`Slot.width` 沿短轴。
  - 圆弧曲率 kappa > 0 为左转、< 0 为右转；前进(D) dθ = +kappa·ds，倒车(R) dθ = -kappa·ds。
  - 位姿统一用 ``(x, y, yaw)`` 三元组。

参考点假设（重要，已知不确定性）：
  SDK 只给 `pose_gnss`（车辆中心）与整车 length/width，**未提供后轴中心**。本模块所有
  几何都以「自车中心」为参考点，`VehicleFootprint.wheelbase` 仅作参数保留、不参与计算。
  真实车辆后轴中心与车体中心纵向差约 wheelbase/2 ≈ 1.45 m（这里按「中心参考点」整定），
  实车入位容差需复核；换后轴参考时只需把位姿平移 -wheelbase/2 后再调用。

两段圆弧（前进弧 + 倒车弧）的数学：
  位姿起点 P0=(x0,y0,θ0)、终点 P1=(x1,y1,θ1)。一段曲率 k 的圆弧圆心为
      C = P + n(θ)/k ,  n(θ)=(-sinθ, cosθ)（左法向）
  圆心到车的向径角 = θ - sign(k)·π/2，因此沿弧行走时「向径转角 = 航向变化」。
  两段弧在连接点 J 航向连续 ⇔ 两个圆在 J 相切（外切：|C1C2| = r1+r2；内切：|C1C2| = |r1-r2|）。
  固定 r1 时 r2 有闭式解（对距离方程平方）：
      外切  r2·[2·D·v − 2·r1·(u·v + 1)] = 2·r1·D·u − |D|²
      内切  r2·[2·D·v + 2·r1·(1 − u·v)] = 2·r1·D·u − |D|²
  其中 D = P1−P0、u = s1·n(θ0)、v = s2·n(θ1)、s1/s2 为两段弧的转向符号（+1 左 / −1 右）。
  外切要求 s2 = −s1（S 形），内切要求 s2 = +s1（同向回旋）。相切点 J 按圆半径比例取在
  C1C2 连线上，再按两段的档位方向检查「向径转角 = 航向变化」的符号是否一致，得到可行驶路径。
  两段弧族只有 1 个自由度，因此**并非任意位姿都有两段弧解**——无解返回 None（由上层决定
  用预对齐位姿/多次调整）。半径下界取 R_min。

R_min 取值假设：实车外推最小转弯半径约 3.6–4.0 m（未实测），默认调用方传 4.0；所有圆弧
半径 ≥ R_min，因此规划出的路径在真实最大转角内可执行。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

Pose = tuple[float, float, float]

_EPS = 1e-9
_TWO_PI = 2.0 * math.pi


def wrap(angle: float) -> float:
    """归一化到 [-pi, pi)。"""
    return (angle + math.pi) % _TWO_PI - math.pi


def to_local(pose: Pose, points) -> list[tuple[float, float]]:
    """把世界坐标点变换到自车局部系（原点=自车中心，x 前 / y 左）。障碍物检查用。"""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for px, py in points:
        dx, dy = float(px) - x, float(py) - y
        out.append((c * dx + s * dy, -s * dx + c * dy))
    return out


def _unit(angle: float) -> tuple[float, float]:
    return (math.cos(angle), math.sin(angle))


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _mul(a, s: float):
    return (a[0] * s, a[1] * s)


def _dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _point_seg_dist(p, a, b) -> float:
    """点 p 到线段 ab 的欧氏距离。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg2 = dx * dx + dy * dy
    t = 0.0 if seg2 <= _EPS else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def _seg_seg_dist(a, b, c, d) -> float:
    """两线段最小距离（相交时为 0）。"""
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    d1, d2 = cross(c, d, a), cross(c, d, b)
    d3, d4 = cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 * d2 < 0 and d3 * d4 < 0:
        return 0.0
    return min(_point_seg_dist(a, c, d), _point_seg_dist(b, c, d),
               _point_seg_dist(c, a, b), _point_seg_dist(d, a, b))


@dataclass
class VehicleFootprint:
    """矩形车身轮廓（自车中心参考点；SDK 未提供后轴中心，见模块 docstring）。"""

    length: float = 4.814
    width: float = 2.18
    wheelbase: float = 2.9     # 仅保留参数，本模块几何不使用

    def corners(self, x: float, y: float, yaw: float) -> list[tuple[float, float]]:
        """车身四角（世界坐标，顺序 FL/FR/RR/RL）。"""
        c, s = math.cos(yaw), math.sin(yaw)
        fx, fy = c, s             # 前向
        lx, ly = -s, c            # 左向
        hl, hw = 0.5 * self.length, 0.5 * self.width
        return [
            (x + fx * hl + lx * hw, y + fy * hl + ly * hw),   # 左前
            (x + fx * hl - lx * hw, y + fy * hl - ly * hw),   # 右前
            (x - fx * hl - lx * hw, y - fy * hl - ly * hw),   # 右后
            (x - fx * hl + lx * hw, y - fy * hl + ly * hw),   # 左后
        ]

    def aabb_overlap(self, other_corners) -> float:
        """SAT 分离轴：自车矩形（局部系，原点=自车中心）与另一凸多边形的最小间距。

        参数 `other_corners` 必须**已经变换到自车局部系**（用 `to_local`）。返回最小间距
        （m），负值表示重叠、绝对值为最小穿透深度。函数名沿用调用方约定（aabb），实际是
        完整 OBB/多边形 SAT：先求投影重叠；分离时再取边-边精确最近距离（不是轴对齐近似）。
        """
        a = [(-0.5 * self.length, -0.5 * self.width), (0.5 * self.length, -0.5 * self.width),
             (0.5 * self.length, 0.5 * self.width), (-0.5 * self.length, 0.5 * self.width)]
        b = [(float(px), float(py)) for px, py in other_corners]
        if len(b) < 3:
            return float("-inf")
        axes: list[tuple[float, float]] = []
        for poly in (a, b):
            for i in range(len(poly)):
                x1, y1 = poly[i]
                x2, y2 = poly[(i + 1) % len(poly)]
                dx, dy = x2 - x1, y2 - y1
                n = math.hypot(dx, dy)
                if n > _EPS:
                    axes.append((-dy / n, dx / n))
        min_overlap = float("inf")
        separated = False
        for ax, ay in axes:
            pa = [px * ax + py * ay for px, py in a]
            pb = [px * ax + py * ay for px, py in b]
            overlap = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if overlap < 0.0:
                separated = True
                break
            min_overlap = min(min_overlap, overlap)
        if not separated:
            return -min_overlap
        # 分离：凸多边形最小距离在边界上取到 -> 边-边最近距离
        best = float("inf")
        for i in range(len(a)):
            for j in range(len(b)):
                best = min(best, _seg_seg_dist(a[i], a[(i + 1) % len(a)],
                                               b[j], b[(j + 1) % len(b)]))
        return best


@dataclass
class Slot:
    """车位矩形：中心 (x,y)、长轴朝向 psi、长 length、宽 width。"""

    x: float
    y: float
    psi: float
    length: float
    width: float

    def slot_corners(self) -> list[tuple[float, float]]:
        """车位四角（世界坐标，顺序同 VehicleFootprint）。"""
        c, s = math.cos(self.psi), math.sin(self.psi)
        u = (c, s)                 # 长轴
        v = (-s, c)                # 短轴（左）
        hl, hw = 0.5 * self.length, 0.5 * self.width
        return [
            (self.x + u[0] * hl + v[0] * hw, self.y + u[1] * hl + v[1] * hw),
            (self.x + u[0] * hl - v[0] * hw, self.y + u[1] * hl - v[1] * hw),
            (self.x - u[0] * hl - v[0] * hw, self.y - u[1] * hl - v[1] * hw),
            (self.x - u[0] * hl + v[0] * hw, self.y - u[1] * hl + v[1] * hw),
        ]


@dataclass
class PathSegment:
    """一段定曲率圆弧（kappa=0 时退化为直线，radius=inf）。"""

    gear: str                          # "D" 前进 / "R" 倒车
    radius: float                      # 圆弧半径 m（直线为 inf）
    arc_len: float                     # 弧长 m（沿行驶方向为正）
    start_pose: Pose
    end_pose: Pose
    curvature: float                   # 带符号曲率 1/m（+左 / -右 / 0 直线）

    def pose_at(self, d: float) -> Pose:
        """沿本段行驶 d 米处的位姿（d 截断到 [0, arc_len]）。"""
        d = max(0.0, min(self.arc_len, float(d)))
        x0, y0, yaw0 = self.start_pose
        g = 1.0 if self.gear == "D" else -1.0
        if abs(self.curvature) <= 1e-12:
            return (x0 + g * d * math.cos(yaw0), y0 + g * d * math.sin(yaw0), wrap(yaw0))
        k = self.curvature
        n = _unit(yaw0 + 0.5 * math.pi)                    # 左法向
        cx, cy = x0 + n[0] / k, y0 + n[1] / k              # 圆心
        ang = g * k * d                                    # 向径转角 = 航向变化
        c, s = math.cos(ang), math.sin(ang)
        rx, ry = x0 - cx, y0 - cy
        return (cx + rx * c - ry * s, cy + rx * s + ry * c, wrap(yaw0 + ang))


def iter_poses(segments, step: float = 0.1):
    """按步长采样整条路径，逐点产出 (段序号, 段内里程 s, 位姿)。"""
    for i, seg in enumerate(segments):
        n = max(1, int(math.ceil(seg.arc_len / max(step, 1e-6))))
        for j in range(n + 1):
            s = seg.arc_len * j / n
            yield i, s, seg.pose_at(s)


class GeometricPlanner:
    """泊车几何规划：预对齐位姿 + 两段圆弧 + 碰撞检查。"""

    MAX_R_FACTOR = 8.0        # 搜索半径上限 = MAX_R_FACTOR * R_min
    N_R1 = 200                # 第一段半径采样数

    def __init__(self, min_clearance: float = 0.15):
        self.min_clearance = float(min_clearance)

    # ------------------------------------------------------------------ 基础量
    @staticmethod
    def pose_error(ego: Pose, target: Pose) -> tuple[float, float]:
        """位姿误差：(位置误差 m, 航向误差 rad，已归一化)。"""
        return math.hypot(target[0] - ego[0], target[1] - ego[1]), wrap(target[2] - ego[2])

    @staticmethod
    def slot_kind(slot: Slot, ego_yaw: float) -> str:
        """按「车位长轴与自车航向的夹角」判垂直/平行：>45° 为垂直泊车，否则平行。"""
        return "vertical" if abs(math.sin(wrap(slot.psi - ego_yaw))) > math.sin(math.pi / 4) else "parallel"

    # ------------------------------------------------------------------ 预对齐位姿
    def pre_align_pose(self, slot: Slot, ego: Pose, side: str = "auto",
                       kind: str | None = None) -> Pose:
        """生成车位正前方（垂直）或侧方（平行）的预对齐位姿。

        垂直泊车：车位中心沿长轴「向外」偏移 0.5·L + 1.2 m，航向与长轴一致（车头朝车位外，
        之后直着倒车入位）。
        平行泊车：车位中心沿长轴、朝自车行进方向偏移 0.5·L + 1.0 m，再向车道中心侧横向
        偏移 0.5·W + 1.6 m，航向与长轴一致（经典「开过车位、与前车并排」起点）。

        side: "auto" 用自车当前所在侧（推荐）；"left"/"right" 强制取「自车行进方向的左/右侧」
              （21/22 实测自车沿 -y 行驶、车位在右侧，车道侧正是自车左侧，传 left 与 auto 同解）。
        kind: 正常情况下按 `slot_kind` 自动判定；显式传 "vertical"/"parallel" 可覆盖。
        """
        if side not in ("auto", "left", "right"):
            raise ValueError(f"side 必须是 auto/left/right，收到 {side!r}")
        ex, ey, eyaw = ego
        u = _unit(slot.psi)                                   # 车位长轴
        v = _unit(slot.psi + 0.5 * math.pi)                   # 车位短轴（左）
        d = (ex - slot.x, ey - slot.y)                        # 车位中心 -> 自车
        left = _unit(eyaw + 0.5 * math.pi)                    # 自车行进方向左侧

        if kind is None:
            kind = self.slot_kind(slot, eyaw)
        if kind not in ("vertical", "parallel"):
            raise ValueError(f"kind 必须是 vertical/parallel，收到 {kind!r}")

        if kind == "vertical":
            # 沿长轴的哪一侧：auto=自车当前所在侧；left/right=自车行进方向的那一侧
            if side == "auto":
                s_long = 1.0 if _dot(d, u) >= 0.0 else -1.0
            else:
                want = left if side == "left" else _mul(left, -1.0)
                s_long = 1.0 if _dot(u, want) >= 0.0 else -1.0
            out = _mul(u, s_long)
            dist = 0.5 * slot.length + 1.2
            return (slot.x + out[0] * dist, slot.y + out[1] * dist, math.atan2(out[1], out[0]))

        # 平行：沿长轴朝自车行进方向偏移（开过车位），横向朝车道中心侧
        fwd = _unit(eyaw)
        s_along = 1.0 if _dot(u, fwd) >= 0.0 else -1.0
        if side == "auto":
            s_lat = 1.0 if _dot(d, v) >= 0.0 else -1.0
        else:
            want = left if side == "left" else _mul(left, -1.0)
            s_lat = 1.0 if _dot(v, want) >= 0.0 else -1.0
        along = _mul(u, s_along * (0.5 * slot.length + 1.0))
        lat = _mul(v, s_lat * (0.5 * slot.width + 1.6))
        yaw = slot.psi if s_along >= 0.0 else wrap(slot.psi + math.pi)
        return (slot.x + along[0] + lat[0], slot.y + along[1] + lat[1], yaw)

    # ------------------------------------------------------------------ 两段圆弧
    def plan_two_arc(self, ego: Pose, target: Pose, R_min: float) -> list[PathSegment] | None:
        """前进圆弧 + 倒车圆弧（切线连续）进入 target；无解返回 None。

        退化：起点终点共线同向时返回单段直线（gear 按目标在车头/车尾方向选择）。
        """
        return self._solve_two_arc(ego, target, R_min, "D", "R")

    def plan_parallel(self, ego: Pose, slot: Slot, R_min: float,
                      allow_lead_in: bool = False) -> list[PathSegment] | None:
        """经典平行泊车：两段圆弧都在 R 档（先倒车入位），终点=车位中心、航向与长轴一致。

        ego 应位于「预对齐位姿」（`pre_align_pose`）。两段弧族在 R_min 下并非总可行：
        设 m=|Δp|、φ 为位移在倒车系下的方向角，等半径 S 弧满足 m = 4R·sin(φ)，
        故可行条件为 m ≥ 4·R_min·sin(φ)（φ 越小越容易），否则返回 None。

        allow_lead_in=True 时，若两段弧不可行，自动在倒车前补一段「沿车头前进」的直线
        （把车再往前开一点、离车位更远，φ 变小，S 弧即可行），返回 3 段路径。
        实测 22：预对齐位姿（横 2.85 / 纵 3.75）的位移对应等半径解 R≈1.95 m < R_min=4，
        故默认两段弧返回 None；allow_lead_in=True 时前进约 2.4 m 后两段倒车即几何可行。
        注意：这只保证「位姿可达」，不保证与相邻车不碰撞——22 相邻车净空按自车同型估算
        仅 7.95 m，单次 S 弧会蹭到前方停放车后角，必须再用 `path_collision_free` 复核
        （结论是多揉库或相邻车实际更短）。
        """
        diff = wrap(slot.psi - ego[2])
        psi_t = slot.psi if abs(diff) <= 0.5 * math.pi else wrap(slot.psi + math.pi)
        target = (slot.x, slot.y, psi_t)
        segs = self._solve_two_arc(ego, target, R_min, "R", "R")
        if segs is not None or not allow_lead_in:
            return segs

        # 前进 lead 米再倒车：沿车头方向平移起点，使倒车位移的纵向分量增大。
        rev_fwd = _mul(_unit(ego[2]), -1.0)
        rev_left = (-rev_fwd[1], rev_fwd[0])
        delta = _sub((target[0], target[1]), (ego[0], ego[1]))
        along = _dot(delta, rev_fwd)
        lateral = abs(_dot(delta, rev_left))
        need = 4.0 * R_min * lateral - lateral * lateral      # (along+lead)² ≥ 4R|lateral|
        if need < 0.0:
            return None
        lead = max(0.0, math.sqrt(need) - along)
        for step in range(25):                                # 前进 lead..lead+2.4 m（0.1 m 步长）
            d = lead + 0.1 * step
            shifted = (ego[0] - rev_fwd[0] * d, ego[1] - rev_fwd[1] * d, ego[2])
            arcs = self._solve_two_arc(shifted, target, R_min, "R", "R")
            if arcs is not None:
                lead_seg = self._straight_path(ego, shifted)
                if lead_seg is not None:
                    return lead_seg + arcs
        return None

    def feasible_arcs(self, ego: Pose, target: Pose, r_min: float, accept):
        """Try existing two-arc families with each allowed direction pair.

        A short geometric solution may intersect an observed obstacle. Keep
        alternatives of distinct curvature and cusp positions for screening.
        """
        for gear1, gear2 in (("D", "R"), ("R", "R"), ("D", "D"), ("R", "D")):
            path = self._solve_two_arc(ego, target, r_min, gear1, gear2, accept=accept)
            if path is not None:
                yield path

    def _solve_two_arc(self, ego: Pose, target: Pose, r_min: float,
                       gear1: str, gear2: str, accept=None) -> list[PathSegment] | None:
        if r_min <= 0.0:
            raise ValueError(f"r_min 必须为正，收到 {r_min!r}")
        straight = self._straight_path(ego, target)
        if straight is not None and (accept is None or accept(straight)):
            return straight
        g1 = 1.0 if gear1 == "D" else -1.0
        g2 = 1.0 if gear2 == "D" else -1.0
        p0 = (ego[0], ego[1])
        p1 = (target[0], target[1])
        dvec = _sub(p1, p0)
        d2 = _dot(dvec, dvec)
        n0 = _unit(ego[2] + 0.5 * math.pi)
        n1 = _unit(target[2] + 0.5 * math.pi)
        r_max = self.MAX_R_FACTOR * r_min
        best: tuple[float, list[PathSegment]] | None = None
        alternatives = {}

        for s1 in (1.0, -1.0):
            u = _mul(n0, s1)
            for kind in ("ext", "int"):
                s2 = -s1 if kind == "ext" else s1
                v = _mul(n1, s2)
                uv = _dot(u, v)
                dv = _dot(dvec, v)
                du = _dot(dvec, u)
                for i in range(self.N_R1 + 1):
                    r1 = r_min + (r_max - r_min) * i / self.N_R1
                    num = 2.0 * r1 * du - d2
                    den = (2.0 * dv - 2.0 * r1 * (uv + 1.0)) if kind == "ext" \
                        else (2.0 * dv + 2.0 * r1 * (1.0 - uv))
                    if abs(den) < 1e-12:
                        continue
                    r2 = num / den
                    if r2 < r_min * (1.0 - 1e-6) or r2 > r_max:
                        continue
                    segs = self._build_two_arc(ego, target, r1, r2, s1, s2, kind, g1, g2)
                    if segs is None:
                        continue
                    total = segs[0].arc_len + segs[1].arc_len
                    if accept is not None:
                        # Avoid screening near-identical cusp positions at every inner iteration.
                        x, y, _ = segs[0].end_pose
                        key = (s1, s2, round(x / 0.75), round(y / 0.75))
                        previous = alternatives.get(key)
                        if previous is None or total < previous[0]:
                            alternatives[key] = (total, segs)
                    elif best is None or total < best[0]:
                        best = (total, segs)
        if accept is not None:
            for _, segments in sorted(alternatives.values(), key=lambda item: item[0])[:12]:
                if accept(segments):
                    return segments
        return None if best is None else best[1]

    def _build_two_arc(self, ego: Pose, target: Pose, r1: float, r2: float,
                       s1: float, s2: float, kind: str, g1: float, g2: float):
        """给定半径与转向符号，构造相切点 J 并校验两段的行驶方向；不可行返回 None。"""
        p0 = (ego[0], ego[1])
        p1 = (target[0], target[1])
        n0 = _unit(ego[2] + 0.5 * math.pi)
        n1 = _unit(target[2] + 0.5 * math.pi)
        k1, k2 = s1 / r1, s2 / r2
        c1 = (p0[0] + n0[0] / k1, p0[1] + n0[1] / k1)
        c2 = (p1[0] + n1[0] / k2, p1[1] + n1[1] / k2)
        d = _dist(c1, c2)
        if d < 1e-9 or (kind == "ext" and abs(d - (r1 + r2)) > 1e-6 * (r1 + r2 + 1.0)):
            return None
        if kind == "int" and abs(d - abs(r1 - r2)) > 1e-6 * (r1 + r2 + 1.0):
            return None

        if kind == "ext":
            j = _add(c1, _mul(_sub(c2, c1), r1 / d))
        elif r1 >= r2:
            j = _add(c1, _mul(_sub(c2, c1), r1 / d))
        else:
            j = _sub(c1, _mul(_sub(c2, c1), r1 / d))

        a1 = wrap(math.atan2(j[1] - c1[1], j[0] - c1[0]) -
                  math.atan2(p0[1] - c1[1], p0[0] - c1[0]))
        a2 = wrap(math.atan2(p1[1] - c2[1], p1[0] - c2[0]) -
                  math.atan2(j[1] - c2[1], j[0] - c2[0]))
        if abs(a1) < 1e-6 or abs(a2) < 1e-6:
            return None
        if a1 * g1 * (1.0 if k1 > 0.0 else -1.0) <= 0.0:
            return None
        if a2 * g2 * (1.0 if k2 > 0.0 else -1.0) <= 0.0:
            return None
        th_j = wrap(ego[2] + a1)                     # 连接点航向（航向变化 = 向径转角）
        if abs(wrap(target[2] - (th_j + a2))) > 1e-4:
            return None

        l1, l2 = abs(a1) * r1, abs(a2) * r2
        if l1 < 1e-6 or l2 < 1e-6:
            return None
        seg1 = PathSegment("D" if g1 > 0 else "R", r1, l1,
                           (ego[0], ego[1], wrap(ego[2])), (j[0], j[1], th_j), k1)
        seg2 = PathSegment("D" if g2 > 0 else "R", r2, l2,
                           (j[0], j[1], th_j), (target[0], target[1], wrap(target[2])), k2)
        return [seg1, seg2]

    def _straight_path(self, ego: Pose, target: Pose) -> list[PathSegment] | None:
        """共线同向的退化路径（单段直线）；否则 None。"""
        th_err = wrap(target[2] - ego[2])
        if abs(th_err) > 1e-9:
            return None
        c, s = math.cos(ego[2]), math.sin(ego[2])
        dx, dy = target[0] - ego[0], target[1] - ego[1]
        fx = c * dx + s * dy
        fy = -s * dx + c * dy
        if abs(fy) > 1e-6 or abs(fx) < 1e-6:
            return None
        gear = "D" if fx > 0.0 else "R"
        return [PathSegment(gear, float("inf"), abs(fx),
                            (ego[0], ego[1], wrap(ego[2])),
                            (target[0], target[1], wrap(target[2])), 0.0)]

    # ------------------------------------------------------------------ 碰撞检查
    def path_collision_free(self, segments: list[PathSegment], obstacles, footprint: VehicleFootprint,
                            step: float = 0.1) -> tuple[bool, str]:
        """沿路径每 step 米采样车身四角，检查与障碍物矩形的最小间距 ≥ min_clearance。

        obstacles: 每个元素是一辆车的 4 个角点（世界坐标），可用
        ``footprint.corners(x, y, yaw)`` 生成。返回 (是否安全, 说明文本)。
        """
        obstacles = [list(o) for o in obstacles]
        if not segments:
            return True, "空路径"
        if not obstacles:
            return True, "无障碍物"
        worst = float("inf")
        n = 0
        for i, s, pose in iter_poses(segments, step):
            n += 1
            for j, obs in enumerate(obstacles):
                gap = footprint.aabb_overlap(to_local(pose, obs))
                if gap < worst:
                    worst = gap
                if gap < self.min_clearance:
                    return False, (f"第 {i + 1} 段 s={s:.2f} m 处与障碍物 {j} 净距 "
                                   f"{gap:.3f} m < {self.min_clearance:.3f} m")
        return True, f"最小净距 {worst:.2f} m（{n} 个采样点，{len(obstacles)} 个障碍物）"
