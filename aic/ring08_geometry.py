"""Footprint clearance and braking-aware speed reference from public scene 08 geometry."""
import math

import numpy as np
from scipy.spatial import cKDTree

from .acceptance import _segment_hits_box


def traffic_station(x, y, projection, length, point_at):
    """Keep true longitudinal distance when nearest-point projection hits a route endpoint."""
    station, lateral, tangent = projection
    if station > 1e-6 and station < length - 1e-6:
        return projection
    px, py = point_at(station)
    dx, dy = x-px, y-py
    along = dx*math.cos(tangent) + dy*math.sin(tangent)
    if (station <= 1e-6 and along < 0) or (station >= length - 1e-6 and along > 0):
        return station+along, -dx*math.sin(tangent)+dy*math.cos(tangent), tangent
    return projection


class MarkingClearance:
    """Exact segment-to-rectangle distance for nearby prohibited lines, capped at four metres."""

    def __init__(self, segments):
        self.segments = np.asarray(segments, dtype=float).reshape(-1, 2, 2)
        if not len(self.segments):
            raise ValueError("No public prohibited-line geometry")
        self.midpoints = self.segments.mean(axis=1)
        self.index = cKDTree(self.midpoints)
        self.longest_half = float(np.max(np.linalg.norm(self.segments[:, 1] - self.midpoints, axis=1)))

    def at(self, x, y, yaw, length, width):
        half = np.array([length / 2, width / 2])
        radius = np.linalg.norm(half) + self.longest_half + 4.0
        ids = self.index.query_ball_point((x, y), radius)
        if not ids:
            return 4.0
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]])
        lines = (self.segments[ids] - (x, y)) @ rotation
        if any(_segment_hits_box(line.ravel(), *half) for line in lines):
            return 0.0
        ends = np.linalg.norm(np.maximum(np.abs(lines) - half, 0.0), axis=2)
        corners = np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]]) * half
        delta = lines[:, 1] - lines[:, 0]
        offsets = corners[None, :, :] - lines[:, None, 0, :]
        fractions = np.clip(np.einsum("nki,ni->nk", offsets, delta) / np.sum(delta * delta, axis=1)[:, None], 0, 1)
        distances = np.linalg.norm(offsets - fractions[:, :, None] * delta[:, None, :], axis=2)
        return min(4.0, float(ends.min()), float(distances.min()))


class RingSpeedProfile:
    """Sample the complete live route and propagate upcoming curve and endpoint limits backwards."""

    def __init__(self, path, tools, params):
        self.station = np.linspace(0, path.length, max(2, math.ceil(path.length / 0.50) + 1))
        # The longer estimate covers the vehicle length; the short estimate
        # retains sharp local changes while allowing for interpolation of the SDK polyline.
        curvature = np.array([
            max(abs(tools.curvature_at(s, 6.0)), 0.72 * abs(tools.curvature_at(s, 4.0)))
            for s in self.station
        ])
        self.cap = np.minimum(params.v_cruise, np.sqrt(params.a_lat_max / np.maximum(curvature, 1e-4)))
        self.cap[-1] = min(self.cap[-1], params.v_end)
        for i in range(len(self.cap) - 2, -1, -1):
            span = self.station[i + 1] - self.station[i]
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i + 1] ** 2 + 2 * params.a_dec * span))

        # Limit renewed acceleration on the exit of each bend across successive map samples.
        for i in range(1, len(self.cap)):
            span = self.station[i] - self.station[i - 1]
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i - 1] ** 2 + 2 * 0.95 * span))

    def target(self, s, speed):
        # Allow for actuator and observation latency before the next tighter curve.
        ahead = max(0.0, speed) * 0.28
        return float(min(np.interp(s, self.station, self.cap), np.interp(s + ahead, self.station, self.cap)))
