"""核心控制层自检（pytest 可跑，也可 `python aic_control.py --selftest`）。"""

from __future__ import annotations

import math

from metacar import ObstacleInfo, ObstacleType, Vector3

from aic import RoutePath
from aic.controller import VehicleState
from aic.launch_stop import PrecisionStop
from aic.params import SceneParams
from aic.tasks import REGISTRY, SpeedLimitTask, find_leader, read_speed_limit

ROUTE = [Vector3(x=-1.88, y=-2.07, z=0.0), Vector3(x=-1.88, y=-52.07, z=0.0)]


def _path() -> RoutePath:
    return RoutePath.from_route(ROUTE)


def test_projection_and_heading() -> None:
    p = _path()
    s, e, psi = p.project(-1.88, -27.07)
    assert abs(s - 25.0) < 1e-6 and abs(e) < 1e-9
    assert abs(psi + math.pi / 2) < 1e-9
    assert abs(p.project(-1.38, -27.07)[1] - 0.5) < 1e-6   # +x 为左偏


def test_steering_sign_no_divergence() -> None:
    """转向符号错误会导致横向正反馈发散（v1 迭代中真实踩过）。"""
    from aic.lateral import PurePursuit

    pp = PurePursuit()
    p = _path()
    assert abs(pp.steering(p, 25.0, 4.0, -math.pi / 2)) < 1e-6
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 + 0.05) > 0
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 - 0.05) < 0


def test_actuator_mutual_exclusion_and_limits() -> None:
    from aic.longitudinal import LongitudinalController
    from aic.params import A_LIM, BRK_MAX, THR_MAX

    lon = LongitudinalController(v_cruise=4.0)
    for v, a, rem in ((0.0, 0.0, 50), (2.0, 2.0, 30), (4.0, -4.0, 5), (4.0, 4.0, 20)):
        thr, brk, a_cmd = lon.step_remaining(v, a, rem, 1 / 30)
        assert not (thr > 0 and brk > 0)
        assert 0 <= thr <= THR_MAX and 0 <= brk <= BRK_MAX
        assert abs(a_cmd) <= A_LIM + 1e-9


def test_precision_stop_reaches_hold() -> None:
    """精准停车状态机：从 1.0 m 外低速逼近，应进入 HOLD 并在 5s 后完成。"""
    ps = PrecisionStop(tol=0.10, hold_sec=5.0)
    err, v, done, n = 1.0, 1.0, False, 0
    while not done and n < 4000:
        vc, done = ps.step(err, v, 1 / 30)
        # 简化动力学：油门脉冲推进 0.02 m，制动使速度衰减
        if vc.throttle > 0:
            err -= 0.02
            v = min(v + 0.05, 0.30)
        elif vc.brake > 0:
            v = max(0.0, v - 0.05)
            err -= v * (1 / 30)
        else:
            v = 0.0
        n += 1
    assert done, f"未完成停车，阶段={ps.phase} err={err:.3f}"
    assert abs(err) < 0.25, err


def _obstacle(oid: int, typ, x: float, y: float, vy: float = 0.0, extra: str | None = None) -> ObstacleInfo:
    """按 SDK 报文字段别名构造障碍物（与真实报文一致）。"""
    return ObstacleInfo.model_validate({
        "id": oid, "type": typ, "posX": x, "posY": y, "posZ": 0.0,
        "velX": 0.0, "velY": vy, "velZ": 0.0, "oriX": 0.0, "oriY": 0.0, "oriZ": 0.0,
        "length": 4.8, "width": 2.2, "height": 1.9, "RedundantValue": extra,
    })


def test_speed_limit_parsing() -> None:
    class _Msg:
        obstacles = [
            _obstacle(1, ObstacleType.SPEED_LIMIT_SIGN, 0.0, 10.0, extra="SpeedLimit|30"),
            _obstacle(2, ObstacleType.SPEED_LIMIT_SIGN, 0.0, 20.0, extra="SpeedLimit|20"),
        ]

    lim = read_speed_limit(_Msg())
    assert lim is not None and abs(lim - 20 / 3.6) < 1e-6, lim   # 取最小值（最保守）


def test_leader_selection() -> None:
    class _Msg:
        pose_gnss = type("P", (), {"pos_x": -1.88, "pos_y": -10.0})()

        obstacles = [
            _obstacle(1, ObstacleType.CAR, -1.88, -22.0, vy=3.0),   # 同车道前方 12 m
            _obstacle(2, ObstacleType.CAR, -7.0, -14.0, vy=3.0),    # 旁车道，应排除
        ]

    leader = find_leader(_Msg(), _path(), s_self=8.0)
    assert leader is not None
    gap, leader_v, obj = leader
    assert obj.id == 1 and abs(gap - 12.0) < 0.2 and abs(leader_v - 3.0) < 1e-6, (gap, leader_v)


def test_all_tasks_registered() -> None:
    assert set(REGISTRY) >= {"straight", "stop", "follow", "emergencystop", "xiansuxingshi"}
    p = _path()
    t = REGISTRY["xiansuxingshi"](p, Vector3(x=-1.88, y=-52.07, z=0.0), SceneParams())
    assert isinstance(t, SpeedLimitTask)
