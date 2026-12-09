"""Verify where an SDK relocation actually stopped after a moving spawn."""

import math
from dataclasses import replace

from metacar import GearMode

from .continuous import _angle_difference
from .l4_forward_envelope import ForwardEnvelope
from .parking_plan import VehicleFootprint
from .path_tools import project_segment


class BrakedSpawn:
    def __init__(self):
        self.last = None
        self.invalid = False
        self.guard = self.lane = self.first = None

    def start_limit(self, task, msg, st, transition):
        if self.invalid:
            return 3.
        target = task.elements[transition.target_index]
        start = target.start_point.x, target.start_point.y
        xy = st.x, st.y
        distance = math.dist(start, xy)
        car = msg.main_vehicle
        if self.last is None:
            if (distance > 1. or math.dist(xy, transition.evidence["request_pose"]["xy_m"]) < 5.
                    or not 0. < st.v or not all(math.isfinite(v) and v > 0 for v in (car.length, car.width))):
                return 3.
            self.guard = ForwardEnvelope(task.static, VehicleFootprint(car.length, car.width))
            self.lane = self.guard.lane_at(st)
            self.first = xy
        _, path, lo, hi = transition.target_route
        position = project_segment(path, *xy, lo, min(hi, lo + 6.))
        if (position is None or abs(position[1]) > .60 or abs(_angle_difference(st.yaw, position[2])) > math.radians(10)
                or self.lane is None or car.gear != GearMode.PARKING or car.throttle > .002 or car.brake < .02
                or not all(math.isfinite(v) for v in (*xy, st.yaw, st.v, st.sim_t, car.throttle, car.brake))
                or distance > 6. or st.v < -.08):
            self.invalid = True
            return 3.
        previous = self.last or st
        move = math.dist((previous.x, previous.y), xy)
        if self.last is not None:
            dt = st.sim_t - previous.sim_t
            if (not 0. < dt <= .20 or move > .18 + dt * max(abs(previous.v), abs(st.v))
                    or st.v > previous.v + .18):
                self.invalid = True
                return 3.
        count = max(1, math.ceil(move / .15))
        for i in range(1, count + 1):
            t = i / count
            sample = replace(st, x=previous.x + t * (st.x - previous.x), y=previous.y + t * (st.y - previous.y),
                             yaw=previous.yaw + t * _angle_difference(st.yaw, previous.yaw))
            if self.guard.lane_at(sample) != self.lane or not self.guard.legal_footprint(sample):
                self.invalid = True
                return 3.
        self.last = st
        if distance > 3. and transition._park_feedback(msg, st):
            transition.evidence["braked_spawn"] = {"arrival_xy": self.first, "parked_xy": xy,
                                                    "start_distance_m": round(distance, 3), "lane": self.lane}
            return 6.
        return 3.
