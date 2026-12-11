"""Geometry-checked spatial speed planning for the L4 continuous-turn experiment."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter1d

from .continuous import _Path
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import ForwardEnvelope, REACTION_S, STOP_DECEL_MPS2
from .path_tools import PathTools, project_segment

SPACING_M = .25
BLEND_M = 8.0
SMOOTH_SIGMA_M = 2.1
PLANNED_VELOCITY_MPS = 5.65
STRAIGHT_TRIAL_VELOCITY_MPS = 30. / 3.6
COMFORT_LATERAL_MPS2 = 1.0
TURN_SPEED_RESPONSE_S = .65
TRACKING_ROOM_PROBE_M = .24
TRACKING_CENTER_SHIFT_M = .20


class L4TurnProfile:
    def __init__(self, section, state, guard: ForwardEnvelope, params, baseline_speed, *,
                 straight_ceiling=PLANNED_VELOCITY_MPS, high_speed_route=False, gentle_ceiling=8.20,
                 high_speed_lateral_accel=1.35, axle_braking=False):
        _, raw_path, start, end = section
        self.start, self.end = start, end
        count = max(1, math.ceil((end - start) / SPACING_M))
        self.station = np.linspace(start, end, count + 1)
        step = float(self.station[1] - self.station[0])
        base = np.array([raw_path.point_at(s) for s in self.station])
        proposed = gaussian_filter1d(base, SMOOTH_SIGMA_M / step, axis=0, mode="nearest")
        displacement = proposed - base

        available = np.ones(len(base), dtype=bool)
        available[[0, -1]] = False
        current = _Path(proposed.tolist())
        available &= self._checked(current, state, guard)
        for _ in range(3):
            weight = np.minimum(1.0, distance_transform_edt(available) * step / BLEND_M)
            current = _Path((base + displacement * weight[:, None]).tolist())
            checked = self._checked(current, state, guard)
            if np.all(checked | (weight == 0.)):
                break
            available &= checked
        else:
            raise ValueError("Smoothed reference did not pass the footprint clearance checks")
        if not np.any(weight > 0.):
            raise ValueError("No map-certified interval for the turn profile")

        self.guarded = weight > 0.
        self.path, tracking_shift = self._with_tracking_room(current, state, guard, step, weight)
        if axle_braking:
            axle = AxleCenterPath(self.path.pts)
            if guard.audit_route(axle, state) is None:
                self.path = axle
        self.geometry = PathTools(self.path, params.smooth_window)
        self.guard = guard
        self.cumulative = np.array(self.path.cum)
        self.intervals = self._excluded_intervals(self.station, self.guarded)
        baseline_caps = [baseline_speed(s) for s in self.station]
        self.straight_ceiling = straight_ceiling
        self.high_speed_route = bool(high_speed_route)
        self.speed = self._speed_envelope(params, baseline_caps, state, straight_ceiling=straight_ceiling,
                                          high_speed_route=self.high_speed_route, gentle_ceiling=gentle_ceiling,
                                          high_speed_lateral_accel=high_speed_lateral_accel)
        predicted_time = self.travel_time(self.cumulative, self.speed)
        if not math.isfinite(predicted_time):
            raise ValueError("The route has no finite speed through a checked interval")
        self.evidence = {
            "public_length_m": round(end - start, 3),
            "planned_length_m": round(self.path.length, 3),
            "max_offset_m": round(float(np.max(np.linalg.norm(np.asarray(self.path.pts) - base, axis=1))), 3),
            "tracking_room_adjustment_m": round(tracking_shift, 3),
            "baseline_intervals_m": self.intervals,
            "planned_speed_ceiling_mps": round(float(max(self.speed)), 3),
            "straight_speed_ceiling_mps": round(straight_ceiling, 3),
            "comfort_lateral_cap_mps2": min(params.a_lat_max, high_speed_lateral_accel if high_speed_route else COMFORT_LATERAL_MPS2),
            "turn_speed_response_s": TURN_SPEED_RESPONSE_S,
            "baseline_command_time_s": round(self.travel_time(self.station, baseline_caps), 3),
            "planned_time_s": round(predicted_time, 3),
            "live_profile_frames": 0,
        }

    @staticmethod
    def _checked(path, state, guard):
        return np.array([guard.legal_footprint(guard.route_pose(path, state, s)) for s in path.cum])

    def _with_tracking_room(self, path, state, guard, step, weight):
        """Prefer the side that can absorb more tracking error after body inflation."""
        offsets = np.zeros((len(path.pts), 2))
        for i, station in enumerate(path.cum):
            if not self.guarded[i]:
                continue
            pose = guard.route_pose(path, state, station)
            nx, ny = -math.sin(pose.yaw), math.cos(pose.yaw)
            left = replace(pose, x=pose.x + TRACKING_ROOM_PROBE_M * nx, y=pose.y + TRACKING_ROOM_PROBE_M * ny)
            right = replace(pose, x=pose.x - TRACKING_ROOM_PROBE_M * nx, y=pose.y - TRACKING_ROOM_PROBE_M * ny)
            bias = int(guard.legal_footprint(left)) - int(guard.legal_footprint(right))
            offsets[i] = bias * TRACKING_CENTER_SHIFT_M * nx, bias * TRACKING_CENTER_SHIFT_M * ny
        offsets = gaussian_filter1d(offsets, SMOOTH_SIGMA_M / step, axis=0, mode="nearest")
        points = np.asarray(path.pts)
        for _ in range(3):
            shifted = offsets * weight[:, None]
            if not np.any(shifted):
                break
            candidate = _Path((points + shifted).tolist())
            invalid = self.guarded & ~self._checked(candidate, state, guard)
            if not np.any(invalid):
                return candidate, float(np.max(np.linalg.norm(shifted, axis=1)))
            weight = weight * np.minimum(1.0, distance_transform_edt(~invalid) * step / BLEND_M)
        return path, 0.

    @staticmethod
    def _excluded_intervals(stations, guarded):
        result = []
        beginnings = np.flatnonzero(~guarded & np.r_[True, guarded[:-1]])
        endings = np.flatnonzero(~guarded & np.r_[guarded[1:], True])
        for a, b in zip(beginnings, endings):
            result.append([round(float(stations[a]), 3), round(float(stations[b]), 3)])
        return result

    def _speed_envelope(self, params, baseline_caps, state, *, straight_ceiling=PLANNED_VELOCITY_MPS,
                        high_speed_route=False, gentle_ceiling=8.20, high_speed_lateral_accel=1.35,
                        curvature_speed_ceiling=None):
        squares = []
        curvature = np.array([max(abs(self.geometry.curvature_at(local, w))
                                  for w in (1.35, params.smooth_window, 3.6)) if guarded else math.inf
                              for local, guarded in zip(self.cumulative, self.guarded)])
        straight = self.guarded & (curvature <= (.006 if high_speed_route else .005))
        ds = np.diff(self.cumulative)
        clearance_from_bend = distance_transform_edt(straight) * float(np.median(ds))
        if high_speed_route:
            gentle_cap = min(straight_ceiling, gentle_ceiling)
            mid_cap = min(straight_ceiling, 6.80)
            base_cap = np.where(curvature <= .025, gentle_cap,
                                np.where(curvature <= .042, mid_cap, PLANNED_VELOCITY_MPS))
            ceilings = np.where(clearance_from_bend >= 5., straight_ceiling, base_cap)
            comfort_lat = min(params.a_lat_max, high_speed_lateral_accel)
            a_dec_plan = max(params.a_dec, 1.85)
        else:
            ceilings = np.where(clearance_from_bend >= 6., straight_ceiling, PLANNED_VELOCITY_MPS)
            comfort_lat = min(params.a_lat_max, COMFORT_LATERAL_MPS2)
            a_dec_plan = params.a_dec
        if curvature_speed_ceiling is not None:
            ceilings = np.minimum(straight_ceiling, curvature_speed_ceiling(curvature))
        comfort = ceilings**2
        for i, (baseline, local, guarded) in enumerate(zip(baseline_caps, self.cumulative, self.guarded)):
            if guarded:
                curve = max(1e-9, curvature[i])
                cap = min(ceilings[i], math.sqrt(params.a_lat_max / curve))
                comfort[i] = min(comfort[i], comfort_lat / curve)
                pose = self.guard.route_pose(self.path, state, local)
                limit = self._swept_stop_cap(pose, cap, local)**2
            else:
                limit = baseline**2
            squares.append(limit)
        # Reserve distance for speed tracking before curvature builds up. Only
        # use preview within the same continuously verified stretch of route.
        preview_v = max(6.8, gentle_ceiling - 1.4) if high_speed_route else PLANNED_VELOCITY_MPS
        preview_s = np.minimum(self.cumulative[-1], self.cumulative + preview_v * TURN_SPEED_RESPONSE_S)
        next_index = np.searchsorted(self.cumulative, preview_s)
        verified_run = np.cumsum(~self.guarded)
        preview_allowed = self.guarded & (verified_run == verified_run[next_index])
        preview = np.interp(preview_s, self.cumulative, comfort)
        comfort = np.where(preview_allowed, np.minimum(comfort, preview), comfort)
        squares = np.where(self.guarded, np.minimum(squares, comfort), squares)
        for i, distance in enumerate(ds, 1):
            squares[i] = min(squares[i], squares[i - 1] + 2 * params.a_lim * distance)
        for i in range(len(ds) - 1, -1, -1):
            squares[i] = min(squares[i], squares[i + 1] + 2 * a_dec_plan * ds[i])
        return np.sqrt(squares)

    def _swept_stop_cap(self, pose, cap, station):
        curvature_at = getattr(self.path, "braking_curvature_at", None)
        if curvature_at is not None:
            return self.guard.approach_speed_cap(pose, cap, decel_mps2=STOP_DECEL_MPS2, reaction_s=REACTION_S,
                                                 curvature=curvature_at(station), arc_reaction=True)

        def room(speed):
            distance = REACTION_S * speed + speed**2 / (2 * STOP_DECEL_MPS2)
            return self.guard.straight_sweep_clear(pose, distance)

        if room(cap):
            return cap
        lower, upper = 0., cap
        for _ in range(6):
            mid = (lower + upper) / 2
            if room(mid):
                lower = mid
            else:
                upper = mid
        return lower

    @staticmethod
    def travel_time(stations, speeds):
        return sum(2 * (b - a) / (u + v) if u + v > 0 else math.inf
                   for a, b, u, v in zip(stations, stations[1:], speeds, speeds[1:]))

    def limit_at(self, station):
        return float(np.interp(station, self.station, self.speed))

    def braking_preview_at(self, station, speed):
        horizon = .45 if getattr(self, "high_speed_route", False) else .85
        end = min(self.end, station + horizon * speed)
        first = int(np.searchsorted(self.station, station, side="right")) - 1
        last = int(np.searchsorted(self.station, end))
        if not np.all(self.guarded[first:last + 1]):
            return self.limit_at(station)
        return min(self.limit_at(station), self.limit_at(end), float(min(self.speed[first:last + 1])))

    def is_guarded_ahead(self, st):
        speed = max(.35, st.v)
        distance = REACTION_S * speed + speed**2 / (2 * STOP_DECEL_MPS2) + .75
        if not self.start <= st.s or st.s + distance >= self.end:
            return False
        first = int(np.searchsorted(self.station, st.s, side="right")) - 1
        last = int(np.searchsorted(self.station, st.s + distance))
        return bool(np.all(self.guarded[first:last + 1]))

    def state_on_profile(self, st):
        if not self.start <= st.s < self.end:
            return None
        i = int(np.searchsorted(self.station, st.s, side="right")) - 1
        if not (self.guarded[i] and self.guarded[i + 1]):
            return None
        expected = float(np.interp(st.s, self.station, self.cumulative))
        limit = float(self.cumulative[-1])
        pose = project_segment(self.path, st.x, st.y, max(0., expected - 1.4), min(limit, expected + 2.4))
        if pose is None:
            return None
        s, e, yaw = pose
        if hasattr(self.path, "vehicle_heading_at"):
            yaw = self.path.vehicle_heading_at(s)
        if abs(e) > .55 or abs((st.yaw - yaw + math.pi) % (2 * math.pi) - math.pi) > math.radians(15):
            return None
        return replace(st, s=s, e=e)
