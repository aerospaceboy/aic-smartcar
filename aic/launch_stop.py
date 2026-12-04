"""起步与停车控制（可复用组件）。

- `PulseCreep`   ：低速脉冲蠕行（单帧通电可让车推进约 0.02~0.05 m）
- `PrecisionStop`：把车精确停在目标点容差内并驻车保持（车辆停止 / 紧急停止共用）

实测教训：无速度上限的连续脉冲会让车速度累积（0.7→3.5 m/s 冲出路面），
因此蠕行必须闭环限速——脉冲后只要车速超过阈值就立即轻制动。
"""

from __future__ import annotations

from dataclasses import dataclass, field

from metacar import GearMode, VehicleControl

from . import params as P


@dataclass
class PulseCreep:
    """低速蠕行：每 (on+PULSE_OFF) 帧里通电 on 帧。"""

    thr: float = P.THR_PULSE
    on: int = 1
    _cyc: int = 0

    def step(self) -> VehicleControl:
        self._cyc += 1
        is_on = (self._cyc % (self.on + P.PULSE_OFF)) < self.on
        return VehicleControl(
            gear=GearMode.DRIVE, throttle=self.thr if is_on else 0.0, brake=0.0, steering=0.0
        )


@dataclass
class HoldStop:
    """低速收尾驻车：先轻制动把残余车速收到 0（避免带速挂 P 档造成冲击），再驻车保持。"""

    hold_sec: float = 5.0
    brake_level: float = 0.08   # 收尾制动（≈ -2.2 m/s²；实测 0.14 在低速会放大到 -6.7）
    hold_t: float = 0.0

    def step(self, v: float, dt: float) -> tuple[VehicleControl, bool]:
        if v > 0.08:
            return VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=self.brake_level, steering=0.0), False
        self.hold_t += dt
        return (
            VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0),
            self.hold_t >= self.hold_sec,
        )


@dataclass
class PrecisionStop:
    """精准停车状态机（闭环限速）。

    输入 err = 目标点剩余距离（正=还没到，负=已越过），v = 当前车速。
    BRAKE -> CREEP(脉冲+限速) -> HOLD(驻车保持)
    """

    tol: float = 0.10
    hold_sec: float = 5.0
    v_creep_max: float = 0.45    # 蠕行允许的最高车速
    phase: str = "BRAKE"
    hold_t: float = 0.0
    creep: PulseCreep = field(default_factory=PulseCreep)

    def step(self, err: float, v: float, dt: float) -> tuple[VehicleControl, bool]:
        """返回 (控制指令, 是否已完成保持)。"""
        if self.phase == "HOLD":
            self.hold_t += dt
            return (
                VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0),
                self.hold_t >= self.hold_sec,
            )

        if err <= self.tol:                     # 到位（含轻微越位）-> 驻车
            self.phase = "HOLD"
            self.hold_t = 0.0
            return VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0), False

        # 速度闭环限速：超速立即轻制动，低速才允许再给脉冲
        if v > self.v_creep_max:
            level = 0.18 if v > 1.0 else 0.12
            return VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=level, steering=0.0), False
        if v > 0.22:
            return VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=0.05, steering=0.0), False

        self.phase = "CREEP"
        self.creep.on = 3 if err > 0.40 else 1   # 距离远时用更大的单次推进
        return self.creep.step(), False
