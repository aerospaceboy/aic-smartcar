"""Opt-in continuous tracking on the four public, unsignalized turning scenarios."""
import json
import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d, maximum_filter1d

from .ring08 import MeasuredRingTurn


class TurnGuide:
    """Index both steering and the braking-feasible speed envelope by route arc length."""

    def __init__(self, path, tools, params):
        self.station = np.linspace(0, path.length, max(3, math.ceil(path.length / 0.25) + 1))
        spacing = self.station[1]
        raw = np.array([path.point_at(s) for s in self.station])
        # Extend with the endpoint tangents so the filter preserves both endpoints on straights.
        pads = np.arange(12, 0, -1)[:, None]
        ext = np.vstack([raw[0] - pads * (raw[1] - raw[0]), raw, raw[-1] + pads[::-1] * (raw[-1] - raw[-2])])
        move = gaussian_filter1d(ext, 0.68 / spacing, axis=0, mode="nearest")[12:-12] - raw
        move *= np.minimum(1.0, 0.08 / np.maximum(np.linalg.norm(move, axis=1), 1e-9))[:, None]
        move[[0, -1]] = 0.0
        self.line = CubicSpline(self.station, raw + move, axis=0, bc_type="natural")
        # Bearing change across a body-length chord rejects spikes at SDK polyline joins.
        station = self.station
        d = 2.5
        left = self.line(np.maximum(0.0, station - d))
        right = self.line(np.minimum(path.length, station + d))
        middle = self.line(station)
        one, two = middle - left, right - middle
        cross = one[:, 0] * two[:, 1] - one[:, 1] * two[:, 0]
        denom = np.linalg.norm(one, axis=1) * np.linalg.norm(two, axis=1) * np.linalg.norm(right-left, axis=1)
        self.kappa = np.divide(2 * cross, denom, out=np.zeros_like(cross), where=denom > 1e-6)
        self.kappa[0], self.kappa[-1] = self.kappa[1], self.kappa[-2]
        stress = maximum_filter1d(np.abs(self.kappa), size=max(3, round(3.0 / spacing)), mode="nearest")
        # Compare both local and short-ahead geometry before smoothing speed recovery.
        short = np.array([abs(tools.curvature_at(s, 4.0)) for s in station])
        stress = np.maximum(stress, 0.72 * short)
        self.cap = np.minimum(min(params.v_cruise, 6.8), np.sqrt(params.a_lat_max / np.maximum(stress, 1e-5)))
        self.cap[-1] = min(self.cap[-1], params.v_end)
        for i in range(len(self.cap) - 2, -1, -1):
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i + 1] ** 2 + 2 * 0.92 * spacing))
        for i in range(1, len(self.cap)):
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i - 1] ** 2 + 2 * 0.74 * spacing))
        self.gain = params.k_steer
        self.prev_steer = self.rate = 0.0

    def target(self, s, speed):
        return float(np.interp(s + max(0.0, speed) * 0.26, self.station, self.cap))

    def steering(self, path, tools, s, v, yaw, dt, x, y):
        near_k = abs(np.interp(s + 1.5, self.station, self.kappa))
        look = max(1.6, min(4.3, 1.65 + 0.26 * max(0, v), 0.55 / max(near_k, 0.01)))
        tx, ty = self.line(min(self.station[-1], s + look))
        dx, dy = tx - x, ty - y
        chord_squared = dx * dx + dy * dy
        k = 2 * (-math.sin(yaw) * dx + math.cos(yaw) * dy) / max(0.02, chord_squared)
        wanted = float(np.clip(-self.gain * k, -1.0, 1.0))
        dt = min(0.065, max(0.001, dt))
        rate_target = float(np.clip((wanted - self.prev_steer) / 0.085, -1.8, 1.8))
        self.rate += float(np.clip(rate_target - self.rate, -9.0 * dt, 9.0 * dt))
        self.prev_steer = float(np.clip(self.prev_steer + self.rate * dt, -1.0, 1.0))
        return self.prev_steer


class CurvePower:
    """Signed pedal with anti-windup, jerk-limited acceleration demand and a coasting interval."""

    def __init__(self):
        self.accel = None
        self.integral = self.pedal = 0.0

    def track(self, st, target, steer, dt, upper):
        dt = min(0.060, dt)
        error = target - st.v
        if self.accel is None:
            self.accel = float(np.clip(st.a, -1.1, 1.1))
        self.integral = float(np.clip(self.integral + error * dt, -0.8, 0.8))
        demand = float(np.clip(1.05 * error + 0.20 * self.integral, -1.25, 1.35))
        self.accel += float(np.clip(demand - self.accel, -1.8 * dt, 1.8 * dt))
        if upper:
            coast = -0.30 + 0.03 * st.v - 1.5 * abs(steer)
            pedal = (self.accel - coast) / (44.5 if self.accel >= coast else 46.9)
            accel_cap, brake_cap = 0.053, 0.058
        else:
            # Low-ratio throttle has an offset and much higher incremental gain than the upper ratio.
            coast = -0.26 - 0.3 * abs(steer)
            pedal = (0.008 + (self.accel - coast) / 170.0 if self.accel >= coast
                     else (self.accel - coast) / 36.0)
            accel_cap, brake_cap = 0.023, 0.058
        if -0.007 < pedal < 0.0015:
            pedal = 0.0
        pedal = float(np.clip(pedal, -brake_cap, accel_cap))
        self.pedal += float(np.clip(pedal - self.pedal, -0.105 * dt, 0.090 * dt))
        return max(0.0, self.pedal), max(0.0, -self.pedal)


class ContinuousTurn(MeasuredRingTurn):
    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.profile = self.pp2 = TurnGuide(path, self.tools, sp)
        self.curve_power = CurvePower()
        f = directory / "geometry.json"
        geometry = json.loads(f.read_bytes())
        geometry.update(station_m=self.profile.station.tolist(), speed_cap_mps=self.profile.cap.tolist(),
                        signed_curvature_per_m=self.profile.kappa.tolist())
        f.write_text(json.dumps(geometry), encoding="utf8")

    def longitudinal(self, st, car, dt, target, steer, frame_age):
        # All overriding stops, including insufficient clearance, remain authoritative.
        if target <= 0.05 or frame_age > 0.095:
            self.curve_power = CurvePower()
            return super().longitudinal(st, car, dt, target, steer, frame_age)
        if st.v > target + 1.0 and self.power.regime != "gear2":
            self.curve_power = CurvePower()
            return 0.0, min(0.20, 0.035 + (st.v - target) * 0.026)
        if not self.start.ready and self.sp.v_cruise < 5.0 and st.v >= max(0.15, target * 0.81):
            self.start.ready = True
            self.curve_power.pedal = car.throttle - car.brake
        if self.start.ready and (self.sp.v_cruise < 5.0 or self.upper_confirmed):
            return self.curve_power.track(st, target, steer, dt, self.upper_confirmed)
        return super().longitudinal(st, car, dt, target, steer, frame_age)


class ObservedTurn(MeasuredRingTurn):
    """Record comparable full-rate geometry without changing the selected A-control packet."""

    def commands(self, msg, st, dt, target, frame_age):
        return self.delegate.step(msg, st, dt)


def supervised_turn(scene, task_key, policy, path, goal, sp, static, directory, delegate):
    allowed = {"rightangleturn", "lianxuzhuanwan", "huanxingzhuanwan", "dingzilukoutongxing"}
    if scene != task_key or scene not in allowed or policy not in {"continuous", "baseline"}:
        raise ValueError("Unsupported turning comparison")
    if policy == "continuous":
        return ContinuousTurn(path, goal, sp, static=static, directory=directory)
    if scene == "huanxingzhuanwan":
        return MeasuredRingTurn(path, goal, sp, static=static, directory=directory)
    observed = ObservedTurn(path, goal, sp, static=static, directory=directory)
    observed.delegate = delegate
    return observed
