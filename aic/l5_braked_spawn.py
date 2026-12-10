"""Verify where an SDK relocation actually stopped after a moving spawn."""

import math
from dataclasses import replace

from metacar import GearMode

from .continuous import _angle_difference
from .l4_forward_envelope import ForwardEnvelope
from .l4_handoff_speed import MotionClockPair
from .parking_plan import VehicleFootprint
from .path_tools import project_segment


class BrakedSpawn:
    def __init__(self):
        self.last = None
        self.invalid = False
        self.guard = self.lane = self.first = None
        self.clock_pair = None

    def _timing_verified(self, previous, st, car, move, evidence, *, recover_clock):
        dt = st.sim_t - previous.sim_t
        if not 0. < dt <= .20 or st.v > previous.v + .18:
            return False
        speed = max(abs(previous.v), abs(st.v))
        ordinary = move <= .18 + dt * speed
        if self.clock_pair is not None:
            pair = self.clock_pair
            if not (car.brake >= .9 and .06 <= dt <= .14 and ordinary and not pair.expired(st)
                    and pair.add(st, move, dt, previous.v)):
                return False
            self.clock_pair = None
            evidence["braked_spawn_clock_pair"] = pair.prior
            return True
        if ordinary:
            return True
        dx, dy = st.x - previous.x, st.y - previous.y
        forward = dx * math.cos(previous.yaw) + dy * math.sin(previous.yaw)
        lateral = dy * math.cos(previous.yaw) - dx * math.sin(previous.yaw)
        if (not recover_clock or "braked_spawn_clock_pair" in evidence or car.brake < .9 or not .025 <= dt <= .05
                or not 0. < st.v < previous.v - .4 or not 0. < forward <= .05 + speed * (dt + .055)
                or abs(lateral) > .10 or abs(_angle_difference(st.yaw, previous.yaw)) > math.radians(2.)):
            return False
        # Keep braking and wait for the next SDK frame to account for the extra travel.
        self.clock_pair = MotionClockPair(st, forward, dt, previous.v, 0.)
        self.clock_pair.prior["receive_gap_s"] = None
        return True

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
        recover_clock = (target.name == "丁字路口通行"
                         and transition.evidence.get("mode") == "retry_after_natural_advance")
        if self.last is not None and not self._timing_verified(
                previous, st, car, move, transition.evidence, recover_clock=recover_clock):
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
        if self.clock_pair is None and distance > 3. and transition._park_feedback(msg, st):
            transition.evidence["braked_spawn"] = {"arrival_xy": self.first, "parked_xy": xy,
                                                    "start_distance_m": round(distance, 3), "lane": self.lane}
            return 6.
        return 3.
