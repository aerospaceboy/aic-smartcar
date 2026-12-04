"""路径几何：参考折线投影、弧长进度、横向偏差、点/航向查询。"""

from __future__ import annotations

import math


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
