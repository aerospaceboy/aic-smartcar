"""弯道工具层测试：曲率符号/量级、动态限速、投影连续性、边界余量、自适应 Pure Pursuit。

运行：``python -m pytest tests/test_path_tools.py -q``（conda 环境 aic2026）。
全部为纯几何测试，不需要仿真器 / metacar。
"""

from __future__ import annotations

import math

import pytest

from aic.geometry import RoutePath
from aic.path_tools import (
    AdaptivePurePursuit,
    PathTools,
    ProjectionTracker,
    boundary_margin,
    lateral_curvature_to_steer,
    project_segment,
)

# ---------------------------------------------------------------- 路径构造工具


def _line(x0: float, y0: float, x1: float, y1: float, step: float = 0.5) -> list[tuple[float, float]]:
    """从 (x0,y0) 到 (x1,y1) 的等距折线（含两端点）。"""
    n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def _arc(
    cx: float, cy: float, r: float, a0: float, a1: float, step: float = 0.1
) -> list[tuple[float, float]]:
    """圆心 (cx,cy)、半径 r、角度 a0->a1 的圆弧折线（角度递增=逆时针=左弯）。"""
    n = max(2, int(math.ceil(abs(a1 - a0) * r / step)))
    return [
        (cx + r * math.cos(a0 + (a1 - a0) * i / n), cy + r * math.sin(a0 + (a1 - a0) * i / n))
        for i in range(n + 1)
    ]


def _join(*parts: list[tuple[float, float]]) -> RoutePath:
    """拼接多段折线并去掉重复连接点。"""
    pts: list[tuple[float, float]] = []
    for part in parts:
        for p in part:
            if not pts or math.dist(pts[-1], p) > 1e-9:
                pts.append(p)
    return RoutePath(pts)


def _ring(radius: float = 10.0, n: int = 720) -> RoutePath:
    """闭合圆环（首尾点同为起点，逆时针）。"""
    return RoutePath(
        [
            (radius * math.cos(2.0 * math.pi * i / n), radius * math.sin(2.0 * math.pi * i / n))
            for i in range(n + 1)
        ]
    )


def _right_angle(radius: float = 3.0, left: bool = True) -> tuple[RoutePath, float, float]:
    """10 m 直道 + 半径 3 m 的 90° 转弯 + 10 m 直道；返回 (路径, 弧起点 s, 弧终点 s)。"""
    if left:
        arc = _arc(10.0, radius, radius, -math.pi / 2, 0.0)
        tail = _line(10.0 + radius, radius, 10.0 + radius, radius + 10.0)
    else:
        arc = _arc(10.0, -radius, radius, math.pi / 2, 0.0)
        tail = _line(10.0 + radius, -radius, 10.0 + radius, -radius - 10.0)
    path = _join(_line(0.0, 0.0, 10.0, 0.0), arc, tail)
    return path, 10.0, 10.0 + radius * math.pi / 2.0


# ---------------------------------------------------------------- 曲率


def test_straight_curvature_and_heading() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    tools = PathTools(path)
    for s in (0.0, 10.0, 50.0, 100.0):
        assert abs(tools.curvature_at(s)) < 1e-6
    assert abs(tools.heading_at(50.0)) < 1e-9

    diag = RoutePath([(0.0, 0.0), (50.0, 50.0)])
    assert abs(PathTools(diag).curvature_at(30.0)) < 1e-6
    assert abs(PathTools(diag).heading_at(30.0) - math.pi / 4) < 1e-9


def test_right_angle_r3_curvature() -> None:
    """半径 3 m 直角转弯（左弯为正）：kappa ≈ +1/3。"""
    path, s_arc, s_end = _right_angle(3.0, left=True)
    tools = PathTools(path, smooth_window=1.0)
    k = tools.curvature_at(0.5 * (s_arc + s_end), window=1.0)
    assert k > 0.0
    assert abs(k - 1.0 / 3.0) / (1.0 / 3.0) < 0.10, k

    # 镜像的右弯（逆时针 -> 顺时针）：符号取负，量级相同。
    rpath, rs_arc, rs_end = _right_angle(3.0, left=False)
    rtools = PathTools(rpath, smooth_window=1.0)
    rk = rtools.curvature_at(0.5 * (rs_arc + rs_end), window=1.0)
    assert rk < 0.0
    assert abs(rk + 1.0 / 3.0) / (1.0 / 3.0) < 0.10, rk


def test_uturn_r50_curvature() -> None:
    """半径 50 m U 型弯（左弯为正）：kappa ≈ +0.02。"""
    path = _join(
        _line(0.0, 0.0, 20.0, 0.0),
        _arc(20.0, 50.0, 50.0, -math.pi / 2, math.pi / 2, step=0.5),
    )
    tools = PathTools(path)  # 默认 smooth_window=6
    s_mid = 20.0 + math.pi * 50.0 / 2.0
    k = tools.curvature_at(s_mid)
    assert k > 0.0
    assert abs(k - 0.02) / 0.02 < 0.10, k

    # 关于 x 轴镜像 -> 右 U 型弯，曲率取负。
    mirror = RoutePath([(x, -y) for x, y in path.pts])
    km = PathTools(mirror).curvature_at(s_mid)
    assert km < 0.0
    assert abs(km + 0.02) / 0.02 < 0.10, km


def test_ring_r10_closed_curvature() -> None:
    """半径 10 m 闭合圆环：一圈内（含首尾接缝）kappa ≈ +0.1。"""
    ring = _ring(10.0, 720)
    tools = PathTools(ring)
    for s in (0.5, 5.0, 15.7, 31.4, 47.1, ring.length - 0.5):
        k = tools.curvature_at(s)
        assert math.isfinite(k)
        assert k > 0.0
        assert abs(k - 0.1) / 0.1 < 0.10, (s, k)


def test_curvature_never_nan_on_closed_and_uturn() -> None:
    for path in (
        _ring(10.0, 360),
        _join(_line(0.0, 0.0, 10.0, 0.0), _arc(10.0, 10.0, 10.0, -math.pi / 2, math.pi / 2, step=0.5)),
    ):
        tools = PathTools(path)
        for i in range(101):
            k = tools.curvature_at(path.length * i / 100.0)
            assert math.isfinite(k)
            assert abs(k) < 10.0


# ---------------------------------------------------------------- 动态限速


def test_speed_for_curvature_straight_and_curve() -> None:
    straight = RoutePath([(0.0, 0.0), (200.0, 0.0)])
    assert PathTools(straight).speed_for_curvature(10.0, 8.0, 3.0) == 8.0

    # 20 m 直道 + R=10 的 90° 弯 + 直道：弯内限速 = sqrt(3/0.1)。
    path = _join(
        _line(0.0, 0.0, 20.0, 0.0),
        _arc(20.0, 10.0, 10.0, -math.pi / 2, 0.0),
        _line(30.0, 10.0, 30.0, 40.0),
    )
    tools = PathTools(path)
    v_curve = tools.speed_for_curvature(25.0, 8.0, 3.0, lookahead=12.0)
    expected = math.sqrt(3.0 / 0.1)
    assert v_curve < 8.0
    assert abs(v_curve - expected) / expected < 0.10, v_curve


def test_speed_for_curvature_monotonic_approaching_curve() -> None:
    """弯前 lookahead 窗口逐步覆盖弯道时，限速应单调不增。"""
    path = _join(
        _line(0.0, 0.0, 40.0, 0.0),
        _arc(40.0, 10.0, 10.0, -math.pi / 2, 0.0),
        _line(50.0, 10.0, 50.0, 40.0),
    )
    tools = PathTools(path)
    speeds = [tools.speed_for_curvature(s, 8.0, 3.0) for s in (0.0, 10.0, 20.0, 28.0, 32.0, 36.0, 40.0)]
    assert speeds[0] == pytest.approx(8.0)
    for prev, cur in zip(speeds, speeds[1:]):
        assert cur <= prev + 1e-9, speeds
    assert speeds[-1] < 0.75 * 8.0, speeds


# ---------------------------------------------------------------- 投影连续性


def test_projection_tracker_ring_one_lap() -> None:
    """沿闭合圆环走一整圈：s 单调递增、不出现跳变、不提前跳到下一圈。"""
    ring = _ring(10.0, 720)
    tracker = ProjectionTracker(ring, window=8.0, jump_limit=3.0)
    prev = -1.0
    for i in range(721):
        a = 2.0 * math.pi * i / 720.0
        s, e, psi = tracker.update(10.0 * math.cos(a), 10.0 * math.sin(a))
        assert not tracker.jumped
        assert s >= prev - 1e-9, (i, prev, s)
        assert abs(e) < 0.05
        prev = s
    assert tracker.s > ring.length - 1.0


def test_projection_tracker_normal_steps_never_jump() -> None:
    ring = _ring(10.0, 360)
    tracker = ProjectionTracker(ring)
    for i in range(0, 360, 3):
        a = 2.0 * math.pi * i / 360.0
        tracker.update(10.0 * math.cos(a), 10.0 * math.sin(a))
        assert not tracker.jumped


def test_projection_tracker_detects_jump() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    tracker = ProjectionTracker(path, window=8.0, jump_limit=3.0)
    tracker.update(10.0, 0.5)
    s, e, _ = tracker.update(50.0, 0.5)
    assert tracker.jumped and abs(s - 50.0) < 1e-6
    # 回退全局后重新进入正常跟踪。
    s2, _, _ = tracker.update(50.2, 0.5)
    assert not tracker.jumped and s2 > s


def test_project_segment_range_constraint() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    s, e, psi = project_segment(path, 10.0, 2.0, 0.0, 100.0)
    assert abs(s - 10.0) < 1e-9 and abs(e - 2.0) < 1e-9 and abs(psi) < 1e-9

    res = project_segment(path, 10.0, 2.0, 20.0, 30.0)
    assert res is not None and abs(res[0] - 20.0) < 1e-9

    assert project_segment(path, 10.0, 2.0, 200.0, 300.0) is None

    # 闭环接缝附近：在末段范围内能投到 s=length。
    ring = _ring(10.0, 720)
    seam = project_segment(ring, 10.0, 0.0, ring.length - 5.0, ring.length)
    assert seam is not None and abs(seam[0] - ring.length) < 1e-6


# ---------------------------------------------------------------- 边界与转向换算


def test_boundary_margin_sign() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    assert boundary_margin(path, 10.0, 0.5, 1.0) == pytest.approx(0.5)
    assert boundary_margin(path, 10.0, -0.5, 1.0) == pytest.approx(0.5)
    assert boundary_margin(path, 10.0, 1.5, 1.0) < 0.0
    assert boundary_margin(path, 50.0, -1.2, 1.0) < 0.0


def test_curvature_to_steer_sign_and_clip() -> None:
    assert lateral_curvature_to_steer(0.0) == 0.0
    assert lateral_curvature_to_steer(0.1) < 0.0  # 左弯 -> 左转（steering 负）
    assert lateral_curvature_to_steer(-0.1) > 0.0  # 右弯 -> 右转（steering 正）
    assert lateral_curvature_to_steer(1.0) == -1.0
    assert lateral_curvature_to_steer(-1.0) == 1.0


# ---------------------------------------------------------------- 自适应 Pure Pursuit


def test_adaptive_pure_pursuit_straight_and_yaw_sign() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    tools = PathTools(path)
    pp = AdaptivePurePursuit()

    assert abs(pp.steering(path, tools, 10.0, 4.0, 0.0, 1.0 / 30.0)) < 1e-9

    pp.reset()
    assert pp.steering(path, tools, 10.0, 4.0, +0.05, 1.0 / 30.0) > 0.0

    pp.reset()
    assert pp.steering(path, tools, 10.0, 4.0, -0.05, 1.0 / 30.0) < 0.0


def test_adaptive_pure_pursuit_steer_rate_limit() -> None:
    path = RoutePath([(0.0, 0.0), (100.0, 0.0)])
    tools = PathTools(path)
    pp = AdaptivePurePursuit(max_steer_rate=2.5)
    pp.reset()
    dt = 0.05
    prev = 0.0
    for _ in range(20):
        cmd = pp.steering(path, tools, 10.0, 4.0, 0.5, dt)
        assert abs(cmd - prev) <= 2.5 * dt + 1e-9
        prev = cmd
    assert prev > 0.2


def test_pure_pursuit_geometry_on_3m_arc():
    """理想位姿单测：车在 R=3m 圆弧上、航向与切线一致，前视 1m 弧长 -> κ 应≈0.3333。"""
    import math

    from aic.geometry import RoutePath
    from aic.path_tools import AdaptivePurePursuit, PathTools

    R = 3.0
    # 圆心在 (0,0)，从 0° 顺时针 90° 的一段右转弧（y 取负方向行进）
    pts = [(R * math.cos(t), -R * math.sin(t)) for t in [i * math.pi / 180 for i in range(0, 91, 2)]]
    path = RoutePath(pts)
    tools = PathTools(path, smooth_window=2.0)
    pp = AdaptivePurePursuit(k_v=0.55, k_k=0.6, ld_min=1.0, ld_max=15.0, k_steer=9.0, max_steer_rate=99.0)

    s0 = 1.0
    x, y = path.point_at(s0)
    yaw = tools.heading_at(s0)
    steer = pp.steering(path, tools, s0, 1.0, yaw, 1 / 30, x, y)
    # 右转弧 -> 曲率为负(按 e 左正约定) -> steer 应为正(右转)，且量级 ~9*0.333=3 会饱和到 1
    assert steer > 0.9, steer
    # 几何曲率本身应≈0.3333（用同样公式在理想位姿上反算）
    tx, ty = path.point_at(s0 + 2.0)
    alpha = math.atan2(ty - y, tx - x) - yaw
    kappa = 2 * math.sin(alpha) / math.hypot(tx - x, ty - y)
    assert abs(abs(kappa) - 1 / R) < 0.12, kappa


def test_pp_arc_strict_abs_and_signs():
    """严格绝对误差(±0.02) + 左右弯符号 + 初始横向偏差修正方向。k_steer=1 便于直接读出 κ。"""
    import math

    from aic.geometry import RoutePath
    from aic.path_tools import AdaptivePurePursuit, PathTools

    def arc(R, sign, n=901):
        return [(R * math.cos(i * math.pi / (2 * (n - 1))), sign * R * math.sin(i * math.pi / (2 * (n - 1))))
                for i in range(n)]

    for sign, want in ((-1.0, "right"), (1.0, "left")):
        path = RoutePath(arc(3.0, sign))
        tools = PathTools(path, smooth_window=1.5)
        pp = AdaptivePurePursuit(k_v=0.55, k_k=0.6, ld_min=1.0, ld_max=15.0, k_steer=1.0, max_steer_rate=999)
        s0 = 0.5
        x, y = path.point_at(s0)
        steer = pp.steering(path, tools, s0, 1.0, tools.heading_at(s0), 1 / 30, x, y)
        assert abs(abs(steer) - 1 / 3.0) < 0.02, (want, steer)          # 绝对误差判据
        assert (steer > 0) if want == "right" else (steer < 0), (want, steer)

    # 初始偏差：车在路径左侧 0.3m、航向对齐 -> 应向右修正(steer>0)
    straight = RoutePath([(-1.88, -2.07), (-1.88, -52.07)])
    tools = PathTools(straight)
    pp = AdaptivePurePursuit(k_steer=1.0, max_steer_rate=999)
    steer = pp.steering(straight, tools, 5.0, 2.0, -math.pi / 2, 1 / 30, -1.58, -7.07)
    assert steer > 0, steer


def test_leader_tracker_timeout_conservative():
    """前车丢失：hold_sec 内用最后观测外推，超时后返回 None（不得基于陈旧观测指挥加速）。"""
    from aic.geometry import RoutePath
    from aic.tasks import LeaderTracker
    from metacar import ObstacleInfo, ObstacleType

    def car(oid, x, y, vy):
        return ObstacleInfo.model_validate({
            "id": oid, "type": ObstacleType.CAR, "posX": x, "posY": y, "posZ": 0.0,
            "velX": 0.0, "velY": vy, "velZ": 0.0, "oriX": 0.0, "oriY": 0.0, "oriZ": 0.0,
            "length": 4.8, "width": 2.2, "height": 1.9, "RedundantValue": None,
        })

    path = RoutePath([(-1.88, -2.07), (-1.88, -52.07)])

    class Msg:
        pose_gnss = type("P", (), {"pos_x": -1.88, "pos_y": -2.07})()
        scene_status = type("S", (), {"used_time": 1.0})()

    Msg.obstacles = [car(1, -1.88, -10.0, 3.0)]
    tr = LeaderTracker(hold_sec=2.0)
    assert tr.update(Msg(), path, 0.0) is not None and tr.mode == "观测"

    Msg.obstacles = []
    Msg.scene_status = type("S", (), {"used_time": 2.0})()
    assert tr.update(Msg(), path, 0.0) is not None and tr.mode.startswith("外推")

    Msg.scene_status = type("S", (), {"used_time": 4.5})()
    assert tr.update(Msg(), path, 0.0) is None and tr.mode == "丢失超时"
