"""Scene 25 training candidate, using the existing stop controller at an SDK line."""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass
from types import SimpleNamespace

from metacar import ObstacleType

from .acceptance import RoadObservations
from .geometry import RoutePath
from .launch_stop import HoldStop
from .tasks import StopTask, TaskOutput, VEHICLE_TYPES, find_leader


FRONT_STOP_BUFFER_M = 1.5
APPROACH_SPEED_CAP_MPS = 2.8
PHYSICAL_BLOCKERS = VEHICLE_TYPES | {ObstacleType.STATIC, ObstacleType.ROAD_OBSTACLE}


@dataclass(frozen=True)
class ReceivingLane:
    road_id: str
    lane_id: str
    path: RoutePath
    width: float


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def _intersections(path, line):
    x, y, end_x, end_y = line
    rx, ry = end_x - x, end_y - y
    for start, end, progress in zip(path.pts, path.pts[1:], path.cum):
        sx, sy = end[0] - start[0], end[1] - start[1]
        den = _cross(sx, sy, rx, ry)
        length = math.hypot(sx, sy)
        if abs(den) < 0.8 * length * math.hypot(rx, ry) or abs(den) < 1e-8:
            continue
        dx, dy = x - start[0], y - start[1]
        a = _cross(dx, dy, rx, ry) / den
        b = _cross(dx, dy, sx, sy) / den
        if -1e-8 <= a <= 1.0 + 1e-8 and -1e-8 <= b <= 1.0 + 1e-8:
            yield progress + a * length, math.atan2(sy, sx)


class SignalWait25Task(StopTask):
    """Approach a uniquely associated stop line and await actionable exit evidence."""

    key = "signal-wait-25"
    title = "25 绿灯禁行保守停车等待候选"
    manages_completion = True
    minimum_following_gap_m = 0.

    def __init__(self, path, goal, sp, *, static, front_stop_buffer_m=FRONT_STOP_BUFFER_M):
        super().__init__(path, goal, sp)
        self.front_stop_buffer_m = front_stop_buffer_m
        self.ctrl.lon.v_cruise = min(sp.v_cruise, APPROACH_SPEED_CAP_MPS)
        self._observer = RoadObservations(static, "lvdengjinxing")
        self._roads = {road.id: road for road in static.roads}
        self._site = None
        self._site_checked = False
        self._site_candidates = []
        self._downstream = None
        self._exit_status_counts = Counter()
        self._phase_counts = Counter()
        self.signal_context = (None, None)
        self._stopped_duration = Counter()
        self._last_wait = None
        self._first_observed_stop = {}
        self._near_line_at_first = None
        self._first_green_blocked = None
        self._retained_blocker = None
        self._first_overlap = None
        self._holding = HoldStop(hold_sec=sp.hold_sec)

    def _find_site(self, st, car):
        options = []
        for road_id, lines in self._observer.stops.items():
            for line in lines:
                for s, yaw in _intersections(self.path, line):
                    if s < st.s - 0.30:
                        continue
                    for offset in (2.5, 4.0, 6.0):
                        probe_s = max(0.0, s - offset)
                        x, y = self.path.point_at(probe_s)
                        probe = SimpleNamespace(x=x, y=y, yaw=yaw)
                        distance = self._observer._approach_distance(probe, car, road_id)
                        if distance is not None and abs(probe_s + distance + car.length / 2 - s) < 0.40:
                            options.append((s, road_id))
                            break
        options = sorted(set((round(s, 4), rid) for s, rid in options))
        self._site_candidates = [{"stop_s_m": s, "road_id": rid} for s, rid in options]
        if not options or (len(options) > 1 and options[1][0] - options[0][0] <= 0.5):
            return None
        return options[0]

    def _receiving_lane(self, stop_s, road_id):
        candidates = []
        road = self._roads[road_id]
        connected_ids = set(road.successor_ids)
        for successor in self._roads.values():
            if successor.id == road_id or successor.driving_type.name != "MOTOR_VEHICLE_ALLOWED":
                continue
            if successor.id not in connected_ids and road_id not in successor.predecessor_ids:
                continue
            for lane in successor.lanes:
                if lane.width <= 0 or len(lane.path_points) < 2:
                    continue
                path = RoutePath.from_route(lane.path_points)
                from_s, from_e, from_yaw = self.path.project(*path.pts[0])
                sample = path.point_at(min(4.0, path.length))
                to_s, to_e, _ = self.path.project(*sample)
                lane_yaw = math.atan2(sample[1] - path.pts[0][1], sample[0] - path.pts[0][0])
                if (from_s >= stop_s and to_s > from_s + 1.0 and abs(from_e) <= 0.75
                        and abs(to_e) <= 0.75 and math.cos(lane_yaw - from_yaw) >= 0.87):
                    candidates.append(ReceivingLane(successor.id, lane.id, path, lane.width))
        return candidates[0] if len(candidates) == 1 else None

    def _exit_observation(self, msg, car):
        lane = self._downstream
        if lane is None:
            return "receiving_lane_unassociated", None
        # Needs at least one host body plus the stop buffer beyond the entry.
        space_needed = car.length + FRONT_STOP_BUFFER_M
        if lane.path.length < space_needed:
            return "downstream_extent_unverified", None
        for obj in msg.obstacles:
            if (obj.type not in PHYSICAL_BLOCKERS or obj.length <= 0.0 or obj.width <= 0.0
                    or not all(math.isfinite(v) for v in (obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width))):
                continue
            s, e, yaw = lane.path.project(obj.pos_x, obj.pos_y)
            center = lane.path.point_at(s)
            dx, dy = obj.pos_x - center[0], obj.pos_y - center[1]
            s += dx * math.cos(yaw) + dy * math.sin(yaw)
            e = -dx * math.sin(yaw) + dy * math.cos(yaw)
            relative_yaw = -math.radians(obj.ori_z) - yaw
            along = (abs(math.cos(relative_yaw)) * obj.length + abs(math.sin(relative_yaw)) * obj.width) / 2
            cross = (abs(math.sin(relative_yaw)) * obj.length + abs(math.cos(relative_yaw)) * obj.width) / 2
            if abs(e) <= lane.width / 2 + cross and s + along >= 0.0 and s - along <= space_needed:
                return "observed_downstream_occupancy", {"id": obj.id, "type": obj.type.name, "lane_s_m": round(s, 3),
                                                          "road_id": lane.road_id, "lane_id": lane.lane_id}
        return "no_object_in_published_samples_clearance_unverified", None

    def _wait(self, st, dt):
        hold = self.hold if self.hold is not None else self._holding
        vc, _ = hold.step(abs(st.v), dt)
        vc.steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
        return TaskOutput(vc, v_target=0.0)

    def _approach_leader(self, msg, st):
        return find_leader(msg, self.path, st.s)

    @property
    def acceptance(self):
        return {
            "complete": False, "traffic_rules_verified": False,
            "required_traffic_evidence": "signal_specific_stop",
            "signal_wait_25": {
                "stop_line_candidates": self._site_candidates,
                "target_stop_line_s_m": self._site[0] if self._site else None,
                "approach_road_id": self._site[1] if self._site else None,
                "receiving_lane": ({"road_id": self._downstream.road_id, "lane_id": self._downstream.lane_id}
                                   if self._downstream else None),
                "matched_phase_frames": dict(self._phase_counts),
                "exit_observation_frames": dict(self._exit_status_counts),
                "first_near_line": self._near_line_at_first,
                "first_green_blocked": self._first_green_blocked,
                "first_observed_downstream_object": self._retained_blocker,
                "first_stop_by_phase": self._first_observed_stop,
                "longest_0_to_3m_stop_s_by_phase": dict(self._stopped_duration),
                "first_observed_front_beyond_line": self._first_overlap,
                "exit_clearance_verified": False,
            },
        }

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        if not self._site_checked and car.length > 0.0 and car.width > 0.0:
            self._site_checked = True
            self._site = self._find_site(st, car)
            if self._site:
                self._downstream = self._receiving_lane(*self._site)
        if self._site is None:
            output = self._wait(st, dt)
            output.note = "SIGNAL25 静止等待；无唯一已关联停止线"
            return output

        stop_s, road_id = self._site
        distance = self._observer._approach_distance(st, car, road_id)
        self.signal_context = road_id, distance
        front_s = stop_s - st.s - car.length / 2
        lights = {light.id: light.straight_state.name for group in msg.traffic_light_groups
                  for light in group.traffic_lights if light.road_id == road_id}
        phase = next(iter(lights.values())) if distance is not None and len(lights) == 1 else "UNVERIFIED"
        exit_status, blocker = self._exit_observation(msg, car)
        if phase != "UNVERIFIED":
            self._phase_counts[phase] += 1
        if front_s <= 10.0:
            self._exit_status_counts[exit_status] += 1
            sample = {"t_s": st.sim_t, "matched_phase": phase,
                      "front_to_line_m": None if distance is None else round(distance, 3), "speed_mps": st.v}
            if self._near_line_at_first is None:
                self._near_line_at_first = sample
            if blocker and self._retained_blocker is None:
                self._retained_blocker = dict(sample, object=blocker)
            if phase == "GREEN" and blocker and self._first_green_blocked is None:
                self._first_green_blocked = dict(sample, object=blocker)
            if distance is not None and distance < 0.0 and self._first_overlap is None:
                self._first_overlap = sample
            stationary = distance is not None and 0.0 <= distance <= 3.0 and abs(st.v) <= 0.08
            if stationary:
                last = self._last_wait
                onset = last[2] if last and last[0] == phase and 0.0 < st.sim_t - last[1] <= 0.25 else st.sim_t
                self._last_wait = phase, st.sim_t, onset
                duration = round(st.sim_t - onset, 3)
                self._stopped_duration[phase] = max(self._stopped_duration[phase], duration)
                if duration >= 0.5:
                    self._first_observed_stop.setdefault(phase, sample)
            else:
                self._last_wait = None

        # Forward collision protection may stop the candidate earlier than the line.
        leader = self._approach_leader(msg, st)
        self.target_s = stop_s - car.length / 2 - self.front_stop_buffer_m
        if leader is not None:
            gap, _, obj = leader
            minimum = max(self.minimum_following_gap_m, self.sp.gap_min,
                          (car.length + max(0.0, obj.length)) / 2 + self.front_stop_buffer_m)
            self.target_s = min(self.target_s, st.s + gap - minimum)
        if self.hold is not None and self.target_s - st.s > 1.0:
            self.hold = None
            self.ctrl.lon.reset()
            self.ctrl.lon.sync_to(st.v)
        output = self._wait(st, dt) if self.hold is not None or self.target_s <= st.s else super().step(msg, st, dt)
        # A stop/hold does not end the training scene or stand in for an exit-clear signal.
        output.done = False
        output.note = (f"SIGNAL25 phase={phase} line_front={front_s:.3f} exit={exit_status} "
                       f"stop_center_s={self.target_s:.3f} hold={int(self.hold is not None)} {output.note}")
        return output
