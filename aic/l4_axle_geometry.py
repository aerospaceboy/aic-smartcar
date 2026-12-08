"""Rear axle curves and vehicle orientation from the calibrated GNSS reference."""

from dataclasses import replace
from itertools import product
import math

import numpy as np
from scipy.interpolate import BPoly

from .continuous import _angle_difference, _slice
from .geometry import RoutePath


_AXLE_OFFSET_M = 1.44


class AxleCenterPath(RoutePath):
    """Give the center trajectory a physically consistent vehicle orientation."""

    def __init__(self, points, regions=None):
        super().__init__(points)
        self.stations = np.asarray(self.cum)
        xy = np.asarray(self.pts)
        headings = np.unwrap(np.arctan2(np.gradient(xy[:, 1]), np.gradient(xy[:, 0])))
        self.yaw = headings.copy()
        for i, step in enumerate(np.diff(self.stations), 1):
            tangent = (headings[i - 1] + headings[i]) / 2.
            previous = self.yaw[i - 1]
            midpoint = previous + .5 * step * math.sin(tangent - previous) / _AXLE_OFFSET_M
            self.yaw[i] = previous + step * math.sin(tangent - midpoint) / _AXLE_OFFSET_M
        self.curvature = np.tan(headings - self.yaw) / _AXLE_OFFSET_M
        self.rear = xy - _AXLE_OFFSET_M * np.column_stack((np.cos(self.yaw), np.sin(self.yaw)))
        self.footprint_yaw = self.yaw
        if regions is not None:
            weights = np.zeros(len(self.stations))
            for first, last in regions:
                start, end = self.project(*first)[0], self.project(*last)[0]
                position = np.minimum((self.stations - start + 2.) / 2., (end + 2. - self.stations) / 2.)
                weights = np.maximum(weights, np.clip(position, 0., 1.))
            self.footprint_yaw = headings + weights * (self.yaw - headings)

    def vehicle_heading_at(self, station):
        return float(np.interp(station, self.stations, self.footprint_yaw))

    def rear_axle_steering(self, st):
        heading = float(np.interp(st.s, self.stations, self.yaw))
        reference_x, reference_y = (float(np.interp(st.s, self.stations, self.rear[:, column])) for column in (0, 1))
        dx = st.x - _AXLE_OFFSET_M * math.cos(st.yaw) - reference_x
        dy = st.y - _AXLE_OFFSET_M * math.sin(st.yaw) - reference_y
        lateral = dy * math.cos(heading) - dx * math.sin(heading)
        error = _angle_difference(heading, st.yaw) - math.atan2(lateral, 1.35)
        curvature = float(np.interp(st.s + .25, self.stations, self.curvature))
        return max(-1., min(1., -(curvature + error / 1.45) / .25))


def smooth_axle_link(static, path, guard, state, begin, end):
    from .l4_road_profile import LinkedRoadEnvelope

    solutions = []
    lengths = product((1., 1.8, 2.8, 4.), (3.6, 5.), (1.30, 1.0, .75), (.80, 1.15, 1.48))
    for lead, tail, start_gain, finish_gain in lengths:
        lo, hi = begin - lead, end + tail
        if lo <= 0. or hi >= path.length:
            continue
        start, finish = (guard.route_pose(path, state, s) for s in (lo, hi))
        first, last = (np.array((math.cos(p.yaw), math.sin(p.yaw))) for p in (start, finish))
        a = np.array((start.x, start.y)) - _AXLE_OFFSET_M * first
        b = np.array((finish.x, finish.y)) - _AXLE_OFFSET_M * last
        chord = float(np.linalg.norm(b - a))
        curve = BPoly.from_derivatives([0., 1.], [[a, chord * start_gain * first, np.zeros(2)],
                                                [b, chord * finish_gain * last, np.zeros(2)]])
        t = np.linspace(0., 1., math.ceil((hi - lo) / .13) + 1)
        velocity, acceleration = curve.derivative(1)(t), curve.derivative(2)(t)
        speed = np.linalg.norm(velocity, axis=1)
        if np.min(speed) < 1.:
            continue
        curvature = (velocity[:, 0] * acceleration[:, 1] - velocity[:, 1] * acceleration[:, 0]) / speed**3
        peak = float(np.max(np.abs(curvature)))
        if peak > .20:
            continue
        centers = curve(t) + _AXLE_OFFSET_M * velocity / speed[:, None]
        shift = max(abs(path.project(*point)[1]) for point in centers)
        if shift > 1.8:
            continue
        poses = [replace(state, x=x, y=y, yaw=math.atan2(dy, dx))
                 for (x, y), (dx, dy) in zip(centers, velocity)]
        if all(guard._clear_lines(pose, guard.line_car) for pose in poses):
            solutions.append((peak, shift, lo, hi, centers.tolist(), poses))

    best = None
    for peak, shift, lo, hi, centers, poses in sorted(solutions, key=lambda item: item[:2]):
        local = RoutePath([*_slice(path, max(0., lo - 5.), lo), *centers[1:-1],
                           *_slice(path, hi, min(path.length, hi + 5.))])
        checked = LinkedRoadEnvelope(static, guard.body, local, state)
        if all(checked.legal_footprint(pose) for pose in poses):
            slow_refusals = sum(not checked.straight_sweep_clear(pose, .20) for pose in poses[::4])
            fast_refusals = sum(not checked.straight_sweep_clear(pose, .52) for pose in poses[::4])
            merit = slow_refusals, fast_refusals, peak, shift
            if best is None or merit < best[0]:
                best = merit, (shift, lo, hi, RoutePath(centers))
            if not slow_refusals and not fast_refusals:
                break
    return None if best is None else best[1]
