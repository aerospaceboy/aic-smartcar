"""几何泊车规划器单测（纯离线，不需要仿真器）。

坐标全部取自真实探测（见 DESIGN_PARKING.md / 任务书）：
  21 垂直车位：中心 (-7.8,-0.12)、ori_z=0（即 psi=0）、L5.5×W2.5，相邻车 CAR 在 (-8.37,±3.05)
  22 平行车位：中心 (-9.78,-2.84)、ori_z=90（psi=-pi/2）、L5.5×W2.5，相邻车在 (-9.78,-8.97)/(-9.78,3.79)
自车 4.814×2.18，起点 (x,30) 朝 -y（yaw=-pi/2）。停放车辆按同型 4.814×2.18 估算。

运行：``python -m pytest tests/test_parking_plan.py -q``（conda 环境 aic2026）。
"""

from __future__ import annotations

import math

import pytest

from aic.parking_plan import GeometricPlanner, Slot, VehicleFootprint, to_local, wrap

SLOT21 = Slot(-7.8, -0.12, 0.0, 5.5, 2.5)
SLOT22 = Slot(-9.78, -2.84, -math.pi / 2, 5.5, 2.5)
EGO_START = (-2.16, 30.0, -math.pi / 2)          # 起点 (x,30) 朝 -y
R_MIN = 4.0                                      # 外推最小转弯半径 3.6~4.0（未实测，取上界）


def _area(pts) -> float:
    """鞋带公式多边形面积。"""
    s = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


# ---------------------------------------------------------------- 车身/车位几何


def test_footprint_corners_rectangle_and_area() -> None:
    fp = VehicleFootprint()
    pts = fp.corners(0.0, 0.0, 0.0)
    assert len(pts) == 4
    xs = sorted(p[0] for p in pts)
    ys = sorted(p[1] for p in pts)
    assert xs[0] == pytest.approx(-fp.length / 2)
    assert xs[-1] == pytest.approx(fp.length / 2)
    assert ys[0] == pytest.approx(-fp.width / 2)
    assert ys[-1] == pytest.approx(fp.width / 2)
    assert _area(pts) == pytest.approx(fp.length * fp.width)

    # 旋转 90°：长宽在坐标轴上互换，面积不变。
    rot = fp.corners(1.0, 2.0, math.pi / 2)
    assert max(p[0] for p in rot) - min(p[0] for p in rot) == pytest.approx(fp.width)
    assert max(p[1] for p in rot) - min(p[1] for p in rot) == pytest.approx(fp.length)
    assert _area(rot) == pytest.approx(fp.length * fp.width)

    # 车位矩形同理。
    assert _area(SLOT21.slot_corners()) == pytest.approx(SLOT21.length * SLOT21.width)


def test_sat_gap_between_adjacent_cars_and_slot() -> None:
    """相邻停放车辆与 21 号车位矩形：净距 0.3~0.6 m（较紧一侧）且不重叠。

    实测车位中心 y=-0.12、相邻车 y=±3.05：两侧净距并不完全对称——较紧一侧
    (3.05-0.12) - 2.5/2 - 2.18/2 = 0.59 m，另一侧 0.83 m。
    """
    slot_fp = VehicleFootprint(SLOT21.length, SLOT21.width)   # 车位矩形当作「原点处的车」
    car = VehicleFootprint()
    gaps = []
    for cy in (3.05, -3.05):
        car_corners = car.corners(-8.37, cy, 0.0)
        local = to_local((SLOT21.x, SLOT21.y, SLOT21.psi), car_corners)
        gaps.append(slot_fp.aabb_overlap(local))

    assert all(g > 0.15 for g in gaps), gaps          # 不重叠，且留出安全余量
    assert min(gaps) == pytest.approx(0.59, abs=0.02)
    assert 0.3 <= min(gaps) <= 0.6, gaps             # 任务书要求量级
    assert max(gaps) < 0.9, gaps
    # 重叠时应返回负值：把相邻车往车位里挪 1 m。
    overlap = to_local((SLOT21.x, SLOT21.y, SLOT21.psi), car.corners(-8.37, 3.05 - 1.0, 0.0))
    assert slot_fp.aabb_overlap(overlap) < 0.0


# ---------------------------------------------------------------- 预对齐位姿


def test_pre_align_pose_21_vertical_outside_and_aligned() -> None:
    planner = GeometricPlanner()
    assert planner.slot_kind(SLOT21, EGO_START[2]) == "vertical"

    x, y, yaw = planner.pre_align_pose(SLOT21, EGO_START)
    u = (math.cos(SLOT21.psi), math.sin(SLOT21.psi))
    along = (x - SLOT21.x) * u[0] + (y - SLOT21.y) * u[1]
    # 车位中心沿长轴向外 0.5*L+1.2 = 3.95 m；自车中心在车位矩形之外。
    assert along == pytest.approx(0.5 * SLOT21.length + 1.2)
    assert along > 0.5 * SLOT21.length
    # 停车道在车位东侧（自车行进方向的左侧）。
    assert x > SLOT21.x
    # 航向与车位长轴一致（<1°，两个方向都算一致）。
    err = min(abs(wrap(yaw - SLOT21.psi)), abs(wrap(yaw - SLOT21.psi - math.pi)))
    assert err < math.radians(1.0)
    # 车头朝车位外侧：倒车方向指向车位中心。
    rev = (-math.cos(yaw), -math.sin(yaw))
    assert rev[0] * (SLOT21.x - x) + rev[1] * (SLOT21.y - y) > 0.0
    # side 显式指定与 auto 等价（21/22 车道都在自车左侧）。
    assert planner.pre_align_pose(SLOT21, EGO_START, side="left") == pytest.approx((x, y, yaw))


def test_pre_align_pose_22_parallel_beside_lane() -> None:
    planner = GeometricPlanner()
    assert planner.slot_kind(SLOT22, EGO_START[2]) == "parallel"

    x, y, yaw = planner.pre_align_pose(SLOT22, EGO_START)
    # 沿长轴朝行进方向（-y）偏移 0.5L+1.0=3.75，横向朝车道中心（+x）偏移 0.5W+1.6=2.85。
    assert x == pytest.approx(SLOT22.x + 0.5 * SLOT22.width + 1.6)
    assert y == pytest.approx(SLOT22.y - (0.5 * SLOT22.length + 1.0))
    assert abs(wrap(yaw - SLOT22.psi)) < math.radians(1.0)
    assert planner.pre_align_pose(SLOT22, EGO_START, side="left") == pytest.approx((x, y, yaw))


# ---------------------------------------------------------------- 两段圆弧


def test_plan_two_arc_21_prealign_reverse_into_slot() -> None:
    """预对齐位姿 -> 车位中心：共线同向的退化两段弧（单段倒车直线）。"""
    planner = GeometricPlanner()
    pre = planner.pre_align_pose(SLOT21, EGO_START)
    target = (SLOT21.x, SLOT21.y, pre[2])
    segs = planner.plan_two_arc(pre, target, R_MIN)
    assert segs is not None and len(segs) == 1
    seg = segs[0]
    assert seg.gear == "R" and seg.curvature == 0.0
    assert seg.arc_len == pytest.approx(0.5 * SLOT21.length + 1.2)
    assert planner.pose_error(seg.pose_at(seg.arc_len), target)[0] < 1e-9

    # 21 的倒车直线与两侧停放车辆净距 ≥0.15 m（安全入位通道）。
    car = VehicleFootprint()
    obstacles = [car.corners(-8.37, 3.05, 0.0), car.corners(-8.37, -3.05, 0.0)]
    ok, why = planner.path_collision_free(segs, obstacles, car)
    assert ok, why


def test_plan_two_arc_21_from_road_forward_then_reverse() -> None:
    """从车道上（朝 -y）进入 21 车位（航向 0）：前进弧 + 倒车弧，末端位姿精确。"""
    planner = GeometricPlanner()
    target = (SLOT21.x, SLOT21.y, 0.0)
    segs = planner.plan_two_arc((-2.16, 5.0, -math.pi / 2), target, R_MIN)
    assert segs is not None and len(segs) == 2
    assert [s.gear for s in segs] == ["D", "R"]
    assert segs[1].start_pose == pytest.approx(segs[0].end_pose)
    assert all(abs(s.curvature) <= 1.0 / R_MIN + 1e-6 for s in segs)
    end = segs[-1].pose_at(segs[-1].arc_len)
    dist, yaw_err = planner.pose_error(end, target)
    assert dist < 1e-6 and abs(yaw_err) < 1e-6


def test_plan_parallel_22_consistent_and_feasible_case() -> None:
    """22 平行泊车两段弧（R_min=4）：预对齐位姿无解时须明确 None 且几何上说得通；
    可行的起点必须返回两段 R 档圆弧，终点为车位中心、航向与长轴一致。"""
    planner = GeometricPlanner()
    pre = planner.pre_align_pose(SLOT22, EGO_START)

    # 严格两段等半径 S 弧的可行性：m = 4·R·sin(φ)，φ 为位移在倒车系下的方向角；
    # 该位移对应的等半径解 r_split = m/(4 sinφ)，需 r_split ≥ R_min 才可能。
    rev_fwd = (-math.cos(EGO_START[2]), -math.sin(EGO_START[2]))   # 倒车方向 = -车头
    rev_left = (-rev_fwd[1], rev_fwd[0])
    d = (SLOT22.x - pre[0], SLOT22.y - pre[1])
    along = d[0] * rev_fwd[0] + d[1] * rev_fwd[1]
    lateral = d[0] * rev_left[0] + d[1] * rev_left[1]
    phi = math.atan2(abs(lateral), abs(along))
    r_split = math.hypot(along, lateral) / (4.0 * math.sin(phi))

    segs = planner.plan_parallel(pre, SLOT22, R_MIN)
    if segs is None:
        # 明确 False：规格预对齐位姿的位移对应 r_split≈1.95 m < R_min=4 m，两段弧族无解。
        assert r_split < R_MIN, r_split
    else:
        assert len(segs) == 2 and all(s.gear == "R" for s in segs)
        end = segs[-1].pose_at(segs[-1].arc_len)
        assert planner.pose_error(end, (SLOT22.x, SLOT22.y, SLOT22.psi))[0] < 1e-6

    # 两种分支都要有真实覆盖：按 R=5 的两段等半径 S 弧几何构造一个可行起点。
    h = 2.3                                   # 横向（车道侧）偏移
    d_along = math.sqrt(4.0 * 5.0 * h - h * h)   # 由 |Δp|=4R·sinφ 反解纵向偏移
    feasible = (SLOT22.x + h, SLOT22.y - d_along, -math.pi / 2)
    segs2 = planner.plan_parallel(feasible, SLOT22, R_MIN)
    assert segs2 is not None and len(segs2) == 2
    assert [s.gear for s in segs2] == ["R", "R"]
    assert all(s.radius >= R_MIN - 1e-6 for s in segs2)
    end = segs2[-1].pose_at(segs2[-1].arc_len)
    dist, yaw_err = planner.pose_error(end, (SLOT22.x, SLOT22.y, SLOT22.psi))
    assert dist < 1e-6 and abs(yaw_err) < 1e-6


def test_plan_parallel_22_lead_in_option() -> None:
    """allow_lead_in=True：先前进 2.4 m 再两段倒车，几何上仍到达车位中心。

    注意（实测几何结论）：22 相邻车若按自车同型 4.814 m 估算，两车净空只有 7.95 m，
    R_min=4 的单次 S 弧在第二段会蹭到前方停放车的后角（path_collision_free 返回 False）；
    这是场景净空 + R_min 的硬约束（需多次揉库，或实际相邻车更短），不是规划器算术错误。
    """
    planner = GeometricPlanner()
    pre = planner.pre_align_pose(SLOT22, EGO_START)
    segs = planner.plan_parallel(pre, SLOT22, R_MIN, allow_lead_in=True)
    assert segs is not None and len(segs) == 3
    assert [s.gear for s in segs] == ["D", "R", "R"]
    assert segs[0].curvature == 0.0 and segs[0].arc_len == pytest.approx(2.37, abs=0.1)
    assert all(segs[i].end_pose == pytest.approx(segs[i + 1].start_pose) for i in range(2))
    end = segs[-1].pose_at(segs[-1].arc_len)
    dist, yaw_err = planner.pose_error(end, (SLOT22.x, SLOT22.y, SLOT22.psi))
    assert dist < 1e-6 and abs(yaw_err) < 1e-6


# ---------------------------------------------------------------- 碰撞检查


def test_path_collision_free_detects_blocking_car() -> None:
    planner = GeometricPlanner()
    fp = VehicleFootprint()
    target = (SLOT21.x, SLOT21.y, 0.0)
    ego = (SLOT21.x + 8.0, SLOT21.y, 0.0)          # 车位东侧 8 m，车头朝东 -> 倒车 8 m
    segs = planner.plan_two_arc(ego, target, R_MIN)
    assert segs is not None and len(segs) == 1 and segs[0].gear == "R"

    blocker = fp.corners(SLOT21.x + 4.0, SLOT21.y, 0.0)   # 正好挡在路径中间
    ok, why = planner.path_collision_free(segs, [blocker], fp)
    assert not ok and "净距" in why
    # 没有障碍物时同一路径应通过。
    assert planner.path_collision_free(segs, [], fp)[0]
