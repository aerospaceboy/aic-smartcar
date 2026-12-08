"""Scene 26 merge from the observed pose into the public receiving lane."""
import json
import math

import numpy as np
from metacar import GearMode, VehicleControl
from scipy.special import betainc

from .continuous_turn_policy import LaneChangeTurn, TurnGuide
from .geometry import RoutePath
from .parking_plan import VehicleFootprint
from .path_tools import PathTools
from .tasks import TaskOutput


def fit_merge(st, goal, source, destination, markings, body, params):
    """Check an entire connector against every published prohibited marking."""
    reference = destination[3]
    target_s, offset, end_heading = reference.project(goal.x, goal.y)
    if abs(offset) > 0.50 or math.cos(end_heading - st.yaw) < 0.97:
        return None
    initial = np.array([st.x, st.y])
    end = np.asarray(reference.point_at(target_s))
    forward = np.array([math.cos(st.yaw), math.sin(st.yaw)])
    left = np.array([-forward[1], forward[0]])
    along = float((end - initial) @ forward)
    shift = float((end - initial) @ left)
    if along < 4 * body.length or not 2.5 <= abs(shift) <= 4.8:
        return None
    source_center = source[3]
    source_s, _, _ = source_center.project(*initial)
    if math.dist(source_center.point_at(source_s), initial) > source[2] / 4:
        return None
    stations = np.linspace(0, along, math.ceil(along / 0.16) + 1)
    base = initial + stations[:, None] * forward
    body_radius = math.hypot(body.length, body.width) / 2
    # Delay the larger yaw change within the curve, since the rear corner
    # initially swings toward the approach edge. Check the actual tracking spline.
    for transition_fraction in (0.84, 0.80, 0.87):
        for shape in (5, 4, 6):
            transition = along * transition_fraction
            lateral = shift * betainc(shape, 3, np.minimum(stations / transition, 1.0))
            path = RoutePath((base + lateral[:, None] * left).tolist())
            tools = PathTools(path, smooth_window=params.smooth_window)
            guide = TurnGuide(path, tools, params)
            sample = np.linspace(0, path.length, math.ceil(path.length / 0.032) + 1)
            positions = guide.line(sample)
            tangents = guide.line(sample, 1)
            heading = np.unwrap(np.arctan2(tangents[:, 1], tangents[:, 0]))
            curvature = float(np.max(np.abs(np.gradient(heading, sample) / np.linalg.norm(tangents, axis=1))))
            if curvature > 0.14:
                continue
            margin = np.array([
                min(markings.at(*xy, yaw + error, body.length, body.width) for error in (-0.065, 0, 0.065))
                for xy, yaw in zip(positions, heading)
            ])
            between = np.linalg.norm(np.diff(positions, axis=0), axis=1) + body_radius * np.abs(np.diff(heading))
            # Bound travel between evaluated poses and preserve displacement reserve.
            clearance = float(np.min(np.minimum(margin[:-1], margin[1:]) - between / 2)) - 0.04
            if clearance >= 0.12:
                return path, tools, guide, {
                    "continuous_margin_lower_m": clearance, "curvature_max": curvature,
                    "transition_length_m": transition, "shape": [shape, 3], "lateral_shift_m": shift,
                    "goal_offset_m": abs(offset),
                }
    return None


class SafeMerge26(LaneChangeTurn):
    """Use the checked connector before applying the existing rear-gap and braking guards."""

    def step(self, msg, st, dt):
        if not hasattr(self, "connector_evidence"):
            self.connector_evidence = None
            if self.source_lane and self.destination and self.source_lane[:2] != self.destination[:2]:
                car = msg.main_vehicle
                if car.length > 0 and car.width > 0 and abs(st.v) <= 0.05:
                    candidate = fit_merge(st, self.goal, self.source_lane, self.destination, self.markings,
                                          VehicleFootprint(car.length, car.width), self.sp)
                    if candidate is not None:
                        self.path, self.tools, self.profile, self.connector_evidence = candidate
                        self.pp2 = self.profile
                        self.turn_direction = 1 if self.connector_evidence["lateral_shift_m"] > 0 else -1
                        file = self.directory / "geometry.json"
                        geometry = json.loads(file.read_bytes())
                        geometry.update(checked_lane_connector=self.connector_evidence, lane_connector_xy=self.path.pts,
                                        guide_xy=self.profile.positions.tolist(), speed_cap_mps=self.profile.cap.tolist(),
                                        station_m=self.profile.station.tolist())
                        file.write_text(json.dumps(geometry), encoding="utf8")
        if self.connector_evidence is None:
            moving = abs(st.v) > 0.05
            gear = msg.main_vehicle.gear if moving else GearMode.PARKING
            return TaskOutput(VehicleControl(gear=gear, brake=0.25),
                              failure="No checked merge connector" if not moving else "")
        return super().step(msg, st, dt)
