"""Versioned right-turn candidate with an observed pedestrian crossing guard."""
from __future__ import annotations

import math
from collections import defaultdict

from metacar import GearMode

from .geometry import RoutePath
from .signal19_release import SignalRelease19Task
from .signal25_exit import overlap_interval
from .signal25_start import RollingStart


class RightTurnSteering:
    """Feed forward centerline curvature and close the pose error loop."""

    def __init__(self):
        self.last = 0.

    def steering(self, path, tools, s, v, yaw, dt, x, y):
        px, py = path.point_at(s)
        yaw_ref = tools.heading_at(s)
        lateral = -(x - px) * math.sin(yaw_ref) + (y - py) * math.cos(yaw_ref)
        desired = yaw_ref - math.atan2(.9 * lateral, max(1.5, v + .7))
        heading_error = math.atan2(math.sin(desired - yaw), math.cos(desired - yaw))
        feedforward = tools.curvature_at(s + .12 * max(0., v))
        curvature = feedforward + heading_error / max(1.8, .65 * v + .80)
        # Measured in the v5 GUI runs at driving speed. Preserve saturation
        # and the steering slew limit used on the concurrent-motion candidate.
        requested = max(-1., min(1., -curvature / .235))
        step = 1.2 * dt
        self.last += max(-step, min(step, requested - self.last))
        return self.last


class RightTurnStart(RollingStart):
    """Keep breakaway damping, then ramp against measured acceleration."""

    def __init__(self):
        super().__init__()
        self.following = False
        self.damp_until = -math.inf

    def step(self, st, car, dt):
        if self.following and car.gear != GearMode.DRIVE:
            self.__init__()
        if not self.following:
            command = super().step(st, car, dt)
            if self.breakaway is not None and st.v >= .52:
                self.following = True
                self.previous_a = st.a
            return command
        dt = min(.055, dt)
        anticipated = st.a + 2.9 * max(0., st.a - self.previous_a)
        self.previous_a = st.a
        self.ready = st.v >= 2.25
        if anticipated > 2.35 and car.throttle >= .007:
            self.damp_until = st.sim_t + .10
        if st.sim_t < self.damp_until:
            self.pedal = .007
            return 0., .030 if st.a > .45 else 0.
        cap = .0117 + .00065 * max(0., st.v - .70)
        if st.a > 1.75:
            self.pedal = max(.005, min(self.pedal, car.throttle) - .020 * dt)
        elif st.a < 1.10:
            self.pedal = min(cap, max(.006, self.pedal) + .011 * dt)
        return self.pedal, 0.


class SignalRelease20Task(SignalRelease19Task):
    scene_number = "20"
    title = "20 有行人右转 · 横道占用与安全恢复"
    movement = "right"
    movement_direction = -1
    keep_guidance = True

    def __init__(self, path, goal, sp, *, static, out):
        super().__init__(RoutePath.from_route(static.route), goal, sp, static=static, out=out)
        self.ctrl.lon.v_cruise = min(sp.v_cruise, 3.2)
        self.steer = RightTurnSteering()
        self.launch = self._new_launch()
        self.crosswalk = None
        self.unresolved = set()
        self.first_occupied = self.last_occupied = self.pedestrian_clear = None
        self.closest_pedestrian = None

    def _curve_speed(self, st):
        return self.tools.speed_for_curvature(st.s, self.limit, .92, 8.)

    def _new_launch(self):
        return RightTurnStart()

    def frame_state(self, msg, prev):
        st = super().frame_state(msg, prev)
        if self.turn is not None and self.crosswalk is None:
            axis = self.turn.approach_yaw
            c, sn = math.cos(axis), math.sin(axis)
            x, y = self.turn.line
            bounds = []
            for lines in self._observer.stops.values():
                for ax, ay, bx, by in lines:
                    a, b = (ax - x, ay - y), (bx - x, by - y)
                    if max(abs(c * a[0] + sn * a[1]), abs(c * b[0] + sn * b[1])) <= .35:
                        bounds.extend((-sn * a[0] + c * a[1], -sn * b[0] + c * b[1]))
            if bounds:
                self.crosswalk = (min(bounds), max(bounds))
        return st

    def _additional_crossing_blockers(self, msg, st):
        if self.crosswalk is None:
            return [{"kind": "unverified_crosswalk_geometry"}]
        center_x, center_y = self.turn.line
        axis = self.turn.approach_yaw
        c, sn = math.cos(axis), math.sin(axis)
        occupied, observed = [], defaultdict(list)
        for track in self.traffic.tracks:
            obj = track.obj
            if obj.type.name not in {"PEDESTRIAN", "BICYCLE", "RIDER"}:
                continue
            age = max(0., st.sim_t - track.t)
            dx = track.x + age * track.vx - center_x
            dy = track.y + age * track.vy - center_y
            along, lateral = c * dx + sn * dy, -sn * dx + c * dy
            v_along, v_lateral = c * track.vx + sn * track.vy, -sn * track.vx + c * track.vy
            # Crosswalk covers the full stop-line span plus body, kerb and
            # tracking margin. Fast SDK components can be local to the actor.
            size = math.hypot(obj.length, obj.width) / 2 if obj.length > 0. and obj.width > 0. else 1.2
            margin = size + .65 + age * 2.
            lo, hi = self.crosswalk
            lateral_time = overlap_interval(lateral, v_lateral, lo - margin, hi + margin, 2.)
            along_time = overlap_interval(along, v_along, -.7 - margin, 4.3 + margin, 2.)
            in_crosswalk = (along_time is not None and lateral_time is not None and
                            max(along_time[0], lateral_time[0]) <= min(along_time[1], lateral_time[1]))
            if age <= .001:
                observed[obj.id].append(in_crosswalk)
                distance = math.hypot(obj.pos_x - st.x, obj.pos_y - st.y)
                if self.closest_pedestrian is None or distance < self.closest_pedestrian["center_gap_m"]:
                    self.closest_pedestrian = {"t": st.sim_t, "center_gap_m": distance,
                                               "position": [obj.pos_x, obj.pos_y], "speed_mps": st.v}
            # A track that was positively observed outside the crossing does
            # not become a new entrant solely as its last sample ages. The
            # main stopping corridor still checks aged tracks with inflation.
            if in_crosswalk and (age <= .001 or obj.id in self.unresolved):
                self.unresolved.add(obj.id)
                occupied.append({"kind": obj.type.name, "id": obj.id, "position": [obj.pos_x, obj.pos_y],
                                 "velocity": [track.vx, track.vy]})
        for actor_id, conflicts in observed.items():
            if not any(conflicts):
                self.unresolved.discard(actor_id)
        represented = {record["id"] for record in occupied}
        occupied.extend({"kind": "pedestrian_clearance_unconfirmed", "id": actor_id}
                        for actor_id in sorted(self.unresolved - represented))
        if occupied:
            observation = {"t": st.sim_t, "speed_mps": st.v, "targets": occupied}
            if self.first_occupied is None:
                self.first_occupied = observation
            self.last_occupied = observation
            self.pedestrian_clear = None
        elif self.last_occupied is not None and self.pedestrian_clear is None:
            self.pedestrian_clear = {"t": st.sim_t, "speed_mps": st.v, "observed_actors": sorted(observed)}
        return occupied

    @property
    def acceptance(self):
        result = super().acceptance
        result["signal20_release"]["pedestrian"] = {
            "crosswalk_lateral_m": self.crosswalk,
            "first_occupied": self.first_occupied,
            "last_occupied": self.last_occupied,
            "confirmed_clear": self.pedestrian_clear,
            "closest": self.closest_pedestrian,
        }
        return result
