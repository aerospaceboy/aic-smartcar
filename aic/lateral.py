"""Pure Pursuit 横向控制。"""

from __future__ import annotations

import math

from .geometry import RoutePath


class PurePursuit:
    """前视点曲率 -> 归一化转向（本 SDK steering=+1 为右转，故取负号）。"""

    def __init__(self, k_ld: float = 0.55, ld_min: float = 3.0, ld_max: float = 12.0, k_steer: float = 9.0):
        self.k_ld = k_ld
        self.ld_min = ld_min
        self.ld_max = ld_max
        self.k_steer = k_steer

    def steering(self, path: RoutePath, s: float, v: float, yaw: float) -> float:
        ld = max(self.ld_min, min(self.ld_max, self.k_ld * max(v, 0.0) + self.ld_min))
        bx, by = path.point_at(s)
        tx, ty = path.point_at(s + ld)
        alpha = math.atan2(ty - by, tx - bx) - yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        kappa = 2.0 * math.sin(alpha) / ld
        return max(-1.0, min(1.0, -self.k_steer * kappa))
