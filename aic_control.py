#!/usr/bin/env python3
"""兼容层：v1-straight-110 基线接口保持不变（实现已迁移到 aic/ 包）。

`python aic_control.py --selftest` 仍可用；新代码请直接 `from aic import ...`。
"""

from __future__ import annotations

import math
import sys

from aic.geometry import RoutePath
from aic.lateral import PurePursuit
from aic.longitudinal import LongitudinalController
from aic.params import A_LIM, BRK_MAX, K_BRK, K_THR, THR_DEAD, THR_MAX
from aic.pid import PID
from aic.tasks import build_task


def _selftest() -> None:
    from metacar import Vector3

    route = [Vector3(x=-1.88, y=-2.07, z=0.0), Vector3(x=-1.88, y=-27.07, z=0.0), Vector3(x=-1.88, y=-52.07, z=0.0)]
    p = RoutePath.from_route(route)
    assert abs(p.length - 50.0) < 1e-6, p.length
    s, e, psi = p.project(-1.88, -27.07)
    assert abs(s - 25.0) < 1e-6 and abs(e) < 1e-9, (s, e)
    s2, e2, _ = p.project(-1.38, -27.07)
    assert abs(s2 - 25.0) < 1e-6 and abs(e2 - 0.5) < 1e-6, (s2, e2)
    assert abs(psi + math.pi / 2) < 1e-9

    pid = PID(kp=1.8, ki=0.5, kd=0.05, out_lim=1.5)
    assert pid.step(10.0, 1 / 30) == 1.5
    assert pid.step(-10.0, 1 / 30) == -1.5

    lon = LongitudinalController(v_cruise=4.0)
    assert lon.v_ref(50.0) == 4.0
    assert lon.v_ref(0.5) < 2.0
    for v, a, rem in ((0.0, 0.0, 50), (0.5, 4.0, 40), (3.0, -0.2, 20), (4.0, 0.1, 10)):
        thr, brk, a_cmd = lon.step_remaining(v, a, rem, 1 / 30)
        assert not (thr > 0 and brk > 0), (thr, brk)
        assert 0.0 <= thr <= THR_MAX and 0.0 <= brk <= BRK_MAX
        assert abs(a_cmd) <= A_LIM + 1e-9

    pp = PurePursuit()
    assert abs(pp.steering(p, 25.0, 4.0, -math.pi / 2)) < 1e-6
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 + 0.05) > 0
    assert pp.steering(p, 25.0, 4.0, -math.pi / 2 - 0.05) < 0

    from aic.params import SceneParams

    for key in ("straight", "stop", "follow", "emergencystop", "xiansuxingshi"):
        assert build_task(key, p, Vector3(x=-1.88, y=-52.07, z=0.0), SceneParams()).title
    print("[selftest] RoutePath / PID / LongitudinalController / PurePursuit / 任务注册 全部通过")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        _selftest()
