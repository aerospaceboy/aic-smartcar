"""PID 控制器（带积分/输出限幅，抗饱和）。"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class PID:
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
