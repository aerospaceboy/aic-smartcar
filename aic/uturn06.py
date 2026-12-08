"""Keep a continuously tracked U-turn clear of its published road edge."""
from dataclasses import replace
import json
import math

from metacar import GearMode, VehicleControl
import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, minimum_filter1d

from .acceptance import RoadObservations
from .continuous_turn_policy import ContinuousTurn, TurnGuide
from .geometry import RoutePath
from .params import VEH_LEN, VEH_W
from .path_tools import PathTools
from .ring08 import RingDeparture
from .ring08_geometry import MarkingClearance
from .tasks import TaskOutput


class ProgressiveUTurnDeparture(RingDeparture):
    """Meter the torque through the two low-speed clutch transients."""

    def __init__(self):
        super().__init__()
        self.settled_frames = 0
        self.progressive = False
        self.loaded_at = -math.inf

    def step(self, st, car, dt):
        if car.gear == GearMode.DRIVE and car.throttle >= 0.0055:
            self.loaded_at = st.sim_t
        if not self.progressive or car.gear != GearMode.DRIVE:
            throttle, brake = super().step(st, car, dt)
            # The initial clutch may load a second time even after the first
            # motion. Hand over only after actual forward motion and release.
            settled = (car.gear == GearMode.DRIVE and st.v >= 0.70 and abs(st.a) <= 1.5
                       and car.brake < 0.012 and brake < 0.012)
            self.settled_frames = self.settled_frames + 1 if settled else 0
            self.progressive = self.settled_frames >= 2
            return throttle, brake
        self.mode = "progressive"
        dt = min(dt, 0.055)
        growth = max(0.0, st.a - self.previous_raw)
        self.previous_raw = st.a
        self.filtered_accel += (1.0 - math.exp(-dt / 0.095)) * (st.a - self.filtered_accel)
        forecast = st.a + 2.5 * growth
        loaded = st.sim_t - self.loaded_at <= 0.14
        # The early warning still applies during torque buildup. Once the
        # drivetrain has unloaded, require a renewed surge before braking again.
        if (st.a >= 3.6 or (st.a >= 2.05 and forecast >= 3.75)
                or (loaded and st.a >= 0.90 and forecast >= 2.6)):
            self.pedal = 0.0032
            return 0.0, 0.040 if st.a >= 2.7 else 0.032
        if car.brake >= 0.012:
            return 0.0, 0.0
        ceiling = min(0.0092, 0.0056 + 0.0010 * max(0.0, st.v))
        if st.a > 0.20 and forecast > 1.25:
            # Cut the rising request while feedback still shows an engaged
            # clutch, avoiding a routine brake/reapply cycle.
            relief = min(0.0042, 0.0021 * (forecast - 1.10))
            self.pedal = min(self.pedal, car.throttle) - relief
        else:
            rise_rate = min(0.010, 0.006 + 0.0067 * max(0.0, st.v - 1.50))
            rate = max(-0.022, min(rise_rate, 0.014 * (1.15 - self.filtered_accel)))
            self.pedal += rate * dt
        self.pedal = min(ceiling, max(0.0032, self.pedal))
        return self.pedal, 0.0


def centered_guide(path, params, markings):
    def clearance(point, yaw):
        return min(markings.at(*point, yaw + error, VEH_LEN, VEH_W) for error in (-0.065, 0, 0.065))

    original = TurnGuide(path, PathTools(path, smooth_window=params.smooth_window), params)
    positions = original.line(original.station)
    tangent = original.line(original.station, 1)
    heading = np.arctan2(tangent[:, 1], tangent[:, 0])
    normal = np.column_stack((-np.sin(heading), np.cos(heading)))
    offsets = (0, 0.18, -0.18, 0.34, -0.34, 0.51, -0.51, 0.60, -0.60)
    offsets_needed = []
    for point, yaw, lateral in zip(positions, heading, normal):
        if clearance(point, yaw) >= 0.58:
            offsets_needed.append(0.0)
            continue
        gaps = [(shift, clearance(point + shift * lateral, yaw)) for shift in offsets[1:]]
        offsets_needed.append(next((shift for shift, gap in gaps if gap >= 0.58), max(gaps, key=lambda row: row[1])[0]))
    spacing = original.station[1]
    window = max(1, round(3.5 / spacing))
    wider = np.maximum(maximum_filter1d(offsets_needed, window), 0.0)
    wider += np.minimum(minimum_filter1d(offsets_needed, window), 0.0)
    move = gaussian_filter1d(wider, 1.1 / spacing, mode="nearest")
    move *= np.clip(np.minimum(original.station, original.station[-1] - original.station) / 4.0, 0, 1)
    adjusted = RoutePath((positions + move[:, None] * normal).tolist())
    guide = TurnGuide(adjusted, PathTools(adjusted, smooth_window=params.smooth_window), params)
    station = np.linspace(0, adjusted.length, math.ceil(adjusted.length / 0.06) + 1)
    xy = guide.line(station)
    tangent = guide.line(station, 1)
    heading = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    gaps = np.array([clearance(point, yaw) for point, yaw in zip(xy, heading)])
    sweep = np.linalg.norm(np.diff(xy, axis=0), axis=1) + math.hypot(VEH_LEN, VEH_W) * np.abs(np.diff(heading)) / 2.0
    reserve = float(np.min(np.minimum(gaps[:-1], gaps[1:]) - sweep / 2.0)) - 0.08
    proof = {"continuous_margin_lower_m": reserve, "maximum_lateral_shift_m": float(np.max(np.abs(move)))}
    return adjusted, proof


class EdgeClearUTurn06(ContinuousTurn):
    def __init__(self, path, goal, sp, *, static, directory, progressive_start=False):
        markings = MarkingClearance(RoadObservations(static, "uxingwan").lines)
        adjusted, self.route_proof = centered_guide(path, sp, markings)
        self.route_ready = self.route_proof["continuous_margin_lower_m"] >= 0.25
        super().__init__(adjusted if self.route_ready else path, goal, sp, static=static,
                         directory=directory, junction=False)
        if progressive_start:
            self.start = ProgressiveUTurnDeparture()
        file = directory / "geometry.json"
        geometry = json.loads(file.read_bytes())
        geometry.update(published_route_xy=path.pts, edge_clearance_plan=self.route_proof)
        file.write_text(json.dumps(geometry), encoding="utf8")

    def step(self, msg, st, dt):
        body = msg.main_vehicle
        if not self.route_ready or not (0 < body.length <= VEH_LEN + 0.01 and 0 < body.width <= VEH_W + 0.01):
            stationary = abs(st.v) <= 0.05
            gear = GearMode.PARKING if stationary else body.gear
            return TaskOutput(VehicleControl(gear=gear, brake=0.25),
                              failure="U-turn swept clearance unverified" if stationary else "")
        station, error, _ = self.path.project(st.x, st.y)
        return super().step(msg, replace(st, s=station, e=error), dt)

    def finish_evidence(self):
        return {**super().finish_evidence(), "route_sweep": self.route_proof}
