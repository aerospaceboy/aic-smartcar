"""Unprotected left turn using the SDK movement signal and live traffic."""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from .acceptance import _segment_hits_box
from .controller import parse_state
from .geometry import RoutePath
from .launch_stop import HoldStop
from .path_tools import AdaptivePurePursuit, PathTools
from .signal18_release import Junction18Witness
from .signal25_camera import signal_mount
from .signal25_exit import FIXTURES
from .signal25_release import SignalRelease25Task
from .signal25_start import RollingStart
from .signal_wait_25 import ReceivingLane
from .tasks import StopTask, TaskOutput, read_speed_limit


def heading(path, station):
    x0, y0 = path.point_at(station - .5)
    x1, y1 = path.point_at(station + .5)
    return math.atan2(y1 - y0, x1 - x0)


def advance(point, yaw, distance):
    return point[0] + distance * math.cos(yaw), point[1] + distance * math.sin(yaw)


@dataclass(frozen=True)
class TurnGeometry:
    path: RoutePath
    line: tuple[float, float]
    approach_yaw: float
    signal_lane: ReceivingLane
    receiving_lane: ReceivingLane
    mouth_s: float
    goal_s: float


def connect_turn(path, stop_s, road, roads, navigation_goal, *, direction=1, keep_guidance=False):
    stop = path.point_at(stop_s)
    incoming = heading(path, stop_s - 6.)
    approaches = []
    for lane in road.lanes:
        if len(lane.path_points) < 2:
            continue
        center = RoutePath.from_route(lane.path_points)
        s, error, yaw = center.project(*stop)
        if abs(error) < .4 and math.cos(incoming - yaw) > .98:
            approaches.append((center.point_at(s), yaw))
    if len(approaches) != 1:
        return None
    stop, incoming = approaches[0]
    straight, turns = [], []
    for successor in roads.values():
        if successor.id not in road.successor_ids or successor.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
            continue
        for lane in successor.lanes:
            if len(lane.path_points) < 2 or lane.width <= 0.:
                continue
            lane_path = RoutePath.from_route(lane.path_points)
            mouth = lane_path.pts[0]
            yaw = heading(lane_path, 1.)
            vector = mouth[0] - stop[0], mouth[1] - stop[1]
            offset = -math.sin(incoming) * vector[0] + math.cos(incoming) * vector[1]
            item = ReceivingLane(successor.id, lane.id, lane_path, lane.width)
            if math.cos(yaw - incoming) > .98 and abs(offset) < lane.width / 3.:
                straight.append(item)
            if direction * math.sin(yaw - incoming) > .85 and abs(lane_path.project(*navigation_goal)[1]) < lane.width / 2.:
                turns.append(item)
    if len(straight) != 1 or len(turns) != 1:
        return None
    receiving = turns[0]
    mouth = receiving.path.pts[0]
    outgoing = heading(receiving.path, 1.)
    if keep_guidance:
        terminal_s = receiving.path.project(*navigation_goal)[0]
        extension = receiving.path.point_at(terminal_s + 6.)
        guide = RoutePath([*path.pts, extension])
        return TurnGeometry(guide, stop, incoming, straight[0], receiving,
                            guide.project(*mouth)[0], guide.project(*navigation_goal)[0])
    # The successive first/last three knots are collinear so the connector
    # meets both lane centerlines with continuous tangent and curvature.
    start = advance(stop, incoming, 1.2)
    delta = mouth[0] - start[0], mouth[1] - start[1]
    into = delta[0] * math.cos(incoming) + delta[1] * math.sin(incoming)
    out = delta[0] * math.cos(outgoing) + delta[1] * math.sin(outgoing)
    if min(into, out) < 8.:
        return None
    controls = (start, advance(start, incoming, .24 * into), advance(start, incoming, .53 * into),
                advance(mouth, outgoing, -.53 * out), advance(mouth, outgoing, -.24 * out), mouth)
    curves = []
    for fraction in np.linspace(0., 1., 81):
        weights = [math.comb(5, i) * fraction**i * (1. - fraction)**(5 - i) for i in range(6)]
        curves.append(tuple(sum(w * p[axis] for w, p in zip(weights, controls)) for axis in (0, 1)))
    receiving_goal_s = receiving.path.project(*navigation_goal)[0]
    suffix = receiving.path.point_at(receiving_goal_s + 6.)
    updated = RoutePath([path.pts[0], stop, *curves, suffix])
    return TurnGeometry(updated, stop, incoming, straight[0], receiving,
                        updated.cum[-2], updated.project(*navigation_goal)[0])


class SignalRelease19Task(SignalRelease25Task):
    scene_number = "19"
    title = "19 无保护左转 · 对向让行与连续转弯"
    witness_type = Junction18Witness
    front_stop_buffer_m = 1.45
    movement = "left"
    movement_direction = 1
    keep_guidance = False

    def __init__(self, path, goal, sp, *, static, out):
        super().__init__(path, goal, sp, static=static, out=out)
        self.turn = None
        self.navigation_goal = static.route[-1].x, static.route[-1].y
        self.tools = PathTools(path)
        self.steer = AdaptivePurePursuit(k_v=1.1, ld_min=3.0, ld_max=6., max_steer_rate=1.2)
        self.path_audit = None
        self.last_signal = None
        self.signal_since = None
        self.waited_for_traffic = None
        self.goal_distance = math.inf
        self.last_camera = -math.inf
        self.last_packet = None
        self.last_wall = None
        self.latency_window = deque()
        self.service_hold = HoldStop(hold_sec=sp.hold_sec, brake_level=.036)
        self.minimum_gap = None

    def _additional_crossing_blockers(self, msg, st):
        return []

    def _curve_speed(self, st):
        return self.tools.speed_for_curvature(st.s, self.limit, 1.35, 6.)

    def _new_launch(self):
        return RollingStart()

    def frame_state(self, msg, prev):
        st = parse_state(msg, self.path, self.goal, prev)
        if not self._site_checked and msg.main_vehicle.length > 0. and msg.main_vehicle.width > 0.:
            self._site_checked = True
            self._site = self._find_site(st, msg.main_vehicle)
            if self._site is not None:
                stop_s, road_id = self._site
                self.turn = connect_turn(self.path, stop_s, self._roads[road_id], self._roads, self.navigation_goal,
                                         direction=self.movement_direction, keep_guidance=self.keep_guidance)
                if self.turn is not None:
                    self.path = self.ctrl.path = self.turn.path
                    self.tools = PathTools(self.path)
                    self._downstream = self.turn.receiving_lane
                    self._site = self.path.project(*self.turn.line)[0], road_id
                    self.path_audit = self._audit_route(msg.main_vehicle)
                    self.navigation_end_s = self.turn.goal_s
                    st = parse_state(msg, self.path, self.goal, prev)
        return st

    def _update_latency(self, sim_t):
        wall = time.monotonic()
        offset = wall - sim_t
        if self.last_packet is not None and (sim_t - self.last_packet > .20 or wall - self.last_wall > .15):
            self.signal_since = None
            self.last_camera = -math.inf
        self.last_packet, self.last_wall = sim_t, wall
        self.latency_window.append((sim_t, offset))
        while self.latency_window[0][0] < sim_t - 2.5:
            self.latency_window.popleft()
        self.frame_age = offset - min(o for _, o in self.latency_window)

    def _audit_route(self, car):
        # Validate the planned body at <=20 cm intervals on the complete turn.
        # Margin covers the inter-sample swept envelope and tracking tolerance.
        x0, y0, x1, y1 = self._observer.lines.T
        margin = .30
        for s in np.linspace(0., self.turn.goal_s + 2., math.ceil(5 * (self.turn.goal_s + 2.)) + 1):
            x, y = self.path.point_at(s)
            yaw = heading(self.path, s)
            c, sn = math.cos(yaw), math.sin(yaw)
            near = ((np.minimum(x0, x1) < x + 4.) & (np.maximum(x0, x1) > x - 4.)
                    & (np.minimum(y0, y1) < y + 4.) & (np.maximum(y0, y1) > y - 4.))
            for index in np.flatnonzero(near):
                a, b, u, v = x0[index] - x, y0[index] - y, x1[index] - x, y1[index] - y
                segment = (c*a + sn*b, -sn*a + c*b, c*u + sn*v, -sn*u + c*v)
                if _segment_hits_box(segment, car.length / 2 + margin, car.width / 2 + margin):
                    return {"safe": False, "s": s, "marking": self._observer.kinds[index]}
        return {"safe": True, "margin_m": margin}

    def _clearance(self, msg, st, speed, *, reserve_turn):
        """Screen the whole turn for entry and the stopping corridor every tick."""
        car = msg.main_vehicle
        stopping = .55 * st.v + st.v**2 / (2 * 1.35)
        turn_end = self.turn.mouth_s + car.length / 2 + 1.5
        reach = max(st.s + stopping + 1.5, turn_end if reserve_turn else 0.)
        end = min(reach, self.path.length)
        stations = np.linspace(st.s, end, max(2, math.ceil((end - st.s) / .40) + 1))
        positions = np.array([self.path.point_at(s) for s in stations])
        yaws = np.array([heading(self.path, s) for s in stations])
        positions[0], yaws[0] = (st.x, st.y), st.yaw
        c, sn = np.cos(yaws), np.sin(yaws)
        distance = stations - st.s
        earliest = distance / max(speed, st.v, .5)
        latest = earliest + (2.5 if reserve_turn else .60)
        blockers, closest = [], math.inf
        objects = [(tr.obj, tr) for tr in self.traffic.tracks]
        objects.extend((obj, None) for obj in msg.obstacles if obj.type.name in FIXTURES)
        for obj, track in objects:
            values = obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width
            if not all(math.isfinite(v) for v in values) or min(obj.length, obj.width) <= 0.:
                blockers.append({"kind": obj.type.name, "reason": "invalid_footprint"})
                continue
            age = 0. if track is None else max(0., st.sim_t - track.t)
            obj_yaw = -math.radians(obj.ori_z)
            angle = obj_yaw - yaws
            half_l = (np.abs(np.cos(angle)) * obj.length + np.abs(np.sin(angle)) * obj.width) / 2.
            half_w = (np.abs(np.sin(angle)) * obj.length + np.abs(np.cos(angle)) * obj.width) / 2.
            pad = .34 if track is None else .72 + 2. * age
            velocity = (0., 0.) if track is None else (track.vx, track.vy)
            times = np.array([0., .25, .5, .75, 1.])[:, None] * (latest - earliest) + earliest
            x = obj.pos_x + velocity[0] * (age + times) - positions[:, 0]
            y = obj.pos_y + velocity[1] * (age + times) - positions[:, 1]
            # Inflate by half of the sampling interval and observed track uncertainty.
            margin = pad + math.hypot(*velocity) * (latest - earliest) / 8.
            if track is not None and track.age < .25:
                margin = margin + np.minimum(4., math.hypot(obj.vel_x, obj.vel_y) * latest)
            along = np.abs(c * x + sn * y) - car.length / 2 - half_l - margin
            across = np.abs(-sn * x + c * y) - car.width / 2 - half_w - margin
            # Test the other rectangle's axes as well, especially for long
            # thin objects such as signal structures at the junction corners.
            oc, os = math.cos(obj_yaw), math.sin(obj_yaw)
            host_l = (np.abs(np.cos(angle)) * car.length + np.abs(np.sin(angle)) * car.width) / 2.
            host_w = (np.abs(np.sin(angle)) * car.length + np.abs(np.cos(angle)) * car.width) / 2.
            other_along = np.abs(oc * x + os * y) - obj.length / 2 - host_l - margin
            other_across = np.abs(-os * x + oc * y) - obj.width / 2 - host_w - margin
            clearance = np.maximum(np.maximum(along, across), np.maximum(other_along, other_across))
            closest = min(closest, float(clearance.min()))
            conflict = np.flatnonzero(np.any(clearance <= 0., axis=0))
            if conflict.size:
                blockers.append({"kind": obj.type.name, "position": [obj.pos_x, obj.pos_y],
                                 "velocity": list(velocity), "ahead_m": float(distance[conflict[0]])})
        return blockers, None if not math.isfinite(closest) else round(closest, 3)

    def _front(self, st, car):
        yaw = self.turn.approach_yaw
        center = ((self.turn.line[0] - st.x) * math.cos(yaw)
                  + (self.turn.line[1] - st.y) * math.sin(yaw))
        angle = st.yaw - yaw
        return center - (abs(math.cos(angle)) * car.length + abs(math.sin(angle)) * car.width) / 2.

    def _drive(self, st, dt, v_target):
        control = super()._drive(st, dt, v_target)
        if self.launch.ready and .4 < st.v < 3.1:
            # Keep the smoothed breakaway pedal envelope through the transfer
            # to the cruise controller while the first ratio is still loaded.
            cap = .0155 if st.a < 2.15 else max(.006, self.body.throttle - .002)
            control.throttle = min(control.throttle, cap)
        return control

    def _service_stop(self, st, dt):
        control, _ = self.service_hold.step(abs(st.v), dt)
        return TaskOutput(control)

    def step_with_camera(self, msg, st, dt, frames):
        self.body = car = msg.main_vehicle
        if self.turn is None or not self.path_audit["safe"]:
            output = self._wait(st, dt)
            output.note = "19 waiting: no uniquely associated, swept-safe turn geometry"
            return output
        self._update_latency(st.sim_t)
        front = self._front(st, car)
        self.signal_context = self._site[1], front
        straight = self.turn.signal_lane
        light, mast = signal_mount(msg, straight, *straight.path.pts[0], heading(straight.path, 1.))
        phase = getattr(light, f"{self.movement}_state").name if light is not None else "UNVERIFIED"
        identity = (light.id, light.road_id, phase) if light is not None else None
        if identity != self.last_signal or self.signal_since is None:
            self.last_signal, self.signal_since = identity, st.sim_t
        cams = {cam.id: cam for cam in msg.sensor.ego_rgb_cams}
        if any(f.id in cams and f.frame is not None and
               f.frame.shape[:2] == (cams[f.id].image_height, cams[f.id].image_width) for f in frames):
            self.last_camera = st.sim_t
        landing = self.turn.receiving_lane.path
        if front > -1.:
            # Archive the associated physical mount and receiving view. Turn
            # permission comes from the published left arrow on this assembly.
            self.optics.observe(msg, st, frames, light, mast, landing.pts[0], landing.point_at(7.),
                                (0., 1.), car.width / 2 + .20)
        self.traffic.update(msg.obstacles, st.sim_t)
        crossing_blockers = self._additional_crossing_blockers(msg, st)
        limit = read_speed_limit(msg)
        if limit is not None:
            self.limit = min(self.limit, limit)
        speed = self._curve_speed(st)
        close_blockers, local_gap = self._clearance(msg, st, speed, reserve_turn=False)
        if local_gap is not None:
            self.minimum_gap = local_gap if self.minimum_gap is None else min(local_gap, self.minimum_gap)
        turn_blockers, turn_gap = [], None
        if self.cross is None and front <= 3.:
            turn_blockers, turn_gap = self._clearance(msg, st, speed, reserve_turn=True)
            turn_blockers.extend(crossing_blockers)
        if 0. <= front <= 3. and st.v < .025 and self.observed_stop is None:
            self.observed_stop = {"t": st.sim_t, "front_m": front, f"{self.movement}_phase": phase}
        signal_available = phase == "GREEN" and st.sim_t - self.signal_since >= .35
        entry_eta = max(0., front) / max(st.v, .55) + (.95 if not self.starting and st.v < .30 else .55)
        green_remaining = getattr(light, f"{self.movement}_remaining_time") if light is not None else 0.
        permission = (signal_available and green_remaining > entry_eta
                      and st.sim_t - self.last_camera < .60 and self.frame_age < .12)
        eligible = bool(permission and self.observed_stop and not turn_blockers and not close_blockers)
        if self.cross is None and front < 0.:
            self.cross = {"t": st.sim_t, f"{self.movement}_phase": phase, "front_m": front,
                          "certified_prior_command": self.cross_permitted, "fresh_gap": not turn_blockers}
        if self.cross is None and signal_available and turn_blockers and self.observed_stop and not self.waited_for_traffic:
            self.waited_for_traffic = {"t": st.sim_t, "blockers": turn_blockers}
        self.cross_permitted = eligible and self.cross is None
        if eligible and self.cross is None and not self.starting:
            self.starting = True
            self.hold = None
            self.launch = self._new_launch()
            self.ctrl.lon.reset()
            self.release = {"t": st.sim_t, "front_m": front, f"{self.movement}_remaining_s": green_remaining,
                            "turn_clearance_m": turn_gap, "light_id": light.id, "light_road": light.road_id}
        if close_blockers or (self.cross is not None and abs(st.e) > .78):
            mode, output = "brake_for_live_hazard", self._wait(st, dt)
        elif self.cross is not None or eligible:
            mode = "turn" if self.cross is not None else "green_departure"
            if st.s - car.length / 2 >= self.turn.mouth_s:
                mode = "receiving_lane"
                if self.clear is None:
                    self.clear = {"t": st.sim_t, "rear_beyond_receiver_m": st.s - car.length / 2 - self.turn.mouth_s}
            # Decelerate at the actual task target, after reserving room to
            # turn and rear clearance. The SDK alone settles the trial.
            remaining = self.turn.goal_s + .50 - st.s
            target = min(speed, math.sqrt(2 * .9 * max(0., remaining)))
            output = TaskOutput(self._drive(st, dt, target), v_target=target) if remaining > .15 else self._service_stop(st, dt)
        else:
            if self.starting:
                self.starting = False
                self.hold = None
                self.ctrl.lon.sync_to(st.v)
            self.target_s = self._site[0] - car.length / 2 - self.front_stop_buffer_m
            mode = "approach_line" if self.observed_stop is None else f"wait_for_{self.movement}_gap"
            if st.s < self.target_s and self.hold is None and self.observed_stop is None:
                output = StopTask.step(self, msg, st, dt)
            else:
                output = self._service_stop(st, dt)
        output.vc.steering = self.steer.steering(self.path, self.tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        setattr(output.vc, f"{self.movement}_blinker_on", front <= 25. and self.clear is None)
        output.done = False
        self.goal_distance = min(self.goal_distance, st.d_goal)
        navigation_distance = math.dist((st.x, st.y), self.navigation_goal)
        if self.clear is not None and navigation_distance <= 1.2 and self.completed is None:
            self.completed = {"t": st.sim_t, "navigation_distance_m": navigation_distance,
                              "subscene_distance_m": st.d_goal}
        self._record(st, frames, phase, light, {"status": mode, "stopping_blockers": close_blockers,
                                                 "turn_blockers": turn_blockers, "clearance_m": local_gap,
                                                 "crosswalk_blockers": crossing_blockers,
                                                 "turn_clearance_m": turn_gap, "goal_m": st.d_goal,
                                                 "navigation_goal_m": navigation_distance,
                                                 "e_m": st.e, "steering": output.vc.steering,
                                                 "permission": permission}, front, mode, None)
        output.note = f"{self.scene_number} {mode} {self.movement}={phase} front={front:.2f} blockers={len(close_blockers)}/{len(turn_blockers)}"
        return output

    @property
    def acceptance(self):
        correct_entry = self.cross and self.cross["certified_prior_command"] and self.cross[f"{self.movement}_phase"] == "GREEN"
        return {"complete": bool(correct_entry and self.completed), f"signal{self.scene_number}_release": {
            "approach": self._site, "path_audit": self.path_audit,
            "receiving_lane": (self._downstream.road_id, self._downstream.lane_id) if self._downstream else None,
            "route_xy": self.path.pts if self.turn else None,
            "navigation_goal": self.navigation_goal, "published_subscene_goal": (self.goal.x, self.goal.y),
            "stop": self.observed_stop, "waiting_for_traffic": self.waited_for_traffic,
            "release": self.release, "crossing": self.cross, "rear_clearance": self.clear,
            "goal": self.completed, "closest_goal_m": None if not math.isfinite(self.goal_distance) else self.goal_distance,
            "minimum_conservative_clearance_m": self.minimum_gap,
            "states": dict(self.counts), "transitions": self.events,
        }}
