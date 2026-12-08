"""SDK adapter for the training overtake candidate in scenes 14 and 15."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

from metacar import DrivingType, GearMode, LineType, ObstacleType, VehicleControl

from .geometry import RoutePath
from .overtake import (
    FOLLOW_RANGE, GAP_CONFIRM_SEC, GAP_MAX, GAP_MIN, PASS_CLEAR, REAR_TTC_GO, RETURN_STABLE_SEC,
    LaneGraph, LeaderObservation, OvertakeMachine, OvertakeState, lane_change_duration,
)
from .overtake_review import OvertakeReview
from .path_tools import AdaptivePurePursuit, PathTools
from .tasks import TaskBase, TaskOutput, VEHICLE_TYPES


PHYSICAL_TYPES = VEHICLE_TYPES | {
    ObstacleType.BICYCLE, ObstacleType.BICYCLE_STATIC, ObstacleType.PEDESTRIAN,
    ObstacleType.RIDER, ObstacleType.ROAD_OBSTACLE, ObstacleType.STATIC,
}
PREP_SPEED_MPS = 1.05
PREP_DISTANCE_M = 1.50
PREP_TIMEOUT_S = 2.5
PREP_CLEAR_S = 0.60
LANE_GAP_BUFFER_M = 1.50
TERMINAL_BUFFER_M = 0.30


@dataclass(frozen=True)
class RoadObject:
    id: int
    track: int
    gap: float
    offset: float
    speed: float
    lateral_speed: float
    half_length: float
    half_width: float
    vehicle: bool
    length: float


def _near_heading(path: RoutePath, distance: float) -> float:
    a = path.point_at(distance - 0.5)
    b = path.point_at(distance + 0.5)
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _project(path: RoutePath, x: float, y: float) -> tuple[float, float, float]:
    """Allow a signed along-road gap for traffic behind or beyond the reference endpoints."""
    s, _, yaw = path.project(x, y)
    center_x, center_y = path.point_at(s)
    dx, dy = x - center_x, y - center_y
    c, sin = math.cos(yaw), math.sin(yaw)
    return s + dx * c + dy * sin, -dx * sin + dy * c, yaw


def _within_lane_extent(lane: RoutePath, x: float, y: float) -> bool:
    # The route-relative lateral offset can stay small far beyond a lane endpoint.
    station, _, _ = _project(lane, x, y)
    return -1e-6 <= station <= lane.length + 1e-6


class OvertakeTask(TaskBase):
    """Track an observed vehicle by SDK ID and record measured pass and return events."""

    key = "overtake"
    title = "14/15 左侧车道超车候选"

    def __init__(self, path, goal, sp, *, static, retry_after_yield: bool = False, review_footprints: bool = False):
        super().__init__(path, goal, sp)
        self.graph = LaneGraph.from_static(static)
        self.machine = OvertakeMachine(v_cruise=sp.v_cruise)
        # The measured steering inverse is near 4.0. Keep short-lookahead
        # turn tuning out of this straight-road maneuver.
        self.tracker = AdaptivePurePursuit(k_steer=min(sp.k_steer, 4.0), ld_min=7.0,
                                         ld_max=8.0, max_steer_rate=1.5)
        self.home_lane: str | None = None
        self.left_lane: str | None = None
        self.target_id: int | None = None
        self._target_track: int | None = None
        self._topology_checked = False
        self._topology = "unchecked"
        self._lane_description: dict[str, dict] = {}
        self._initial_traffic: list[dict] | None = None
        self._motion_history: dict[tuple[int, int], deque[tuple[float, float, float]]] = {}
        self._track_sequence = 0
        self._state_events: list[dict] = []
        self._left_seen = False
        self._pass_seen = False
        self._returned = False
        self._goal_on_home_lane = False
        self._checkpoint_in_home_lane_extent = False
        self._missed_checkpoint = False
        self._checkpoint_hold_s = 0.0
        self._checkpoint_s = path.project(goal.x, goal.y)[0] if goal is not None else path.length
        self._lane_pair_end_s = self._checkpoint_s
        self._observed_forward_speed = 0.0
        self._last_maneuver_budget: dict | None = None
        self._first_blocked_budget: dict | None = None
        self._overlap_seen = False
        self._outside_seen = False
        self._min_clearance = math.inf
        self._last_physical_state = OvertakeState.CRUISE
        self._review = OvertakeReview() if review_footprints else None
        self._retry_after_yield = retry_after_yield
        self._retry_track: int | None = None
        self._retry_clear_s = 0.0
        self._retry_start: tuple[float, float] | None = None
        self._retry_count = 0

    def _lanes(self, st) -> None:
        self._topology_checked = True
        self.home_lane = self.graph.lane_of_point(st.x, st.y)
        self.left_lane = self.graph.left_lane(self.home_lane)
        for name, lane_id in (("home", self.home_lane), ("left", self.left_lane)):
            info = self.graph.lanes.get(lane_id)
            if info is not None:
                self._lane_description[name] = {
                    "id": lane_id, "width_m": info["width"],
                    "left_neighbor": info["left_id"], "right_neighbor": info["right_id"],
                    "left_border": getattr(info["left_border"], "name", None),
                    "right_border": getattr(info["right_border"], "name", None),
                }
        home = self.graph.lane_path(self.home_lane)
        left = self.graph.lane_path(self.left_lane)
        if home is None or left is None:
            self._topology = "missing_adjacent_lane"
            return
        home_info, left_info = self.graph.lanes[self.home_lane], self.graph.lanes[self.left_lane]
        if any(info.get("driving_type") is not DrivingType.MOTOR_VEHICLE_ALLOWED for info in (home_info, left_info)):
            self._topology = "nonmotor_lane"
            return
        if self.graph.right_lane(self.left_lane) != self.home_lane:
            self._topology = "nonreciprocal_lane_link"
            return
        if (home_info["left_border"] is not LineType.DASH_LINE
                or left_info["right_border"] is not LineType.DASH_LINE):
            self._topology = "nondashed_boundary"
            return
        yaw = _near_heading(self.path, st.s)
        lane_s, _, lane_yaw = left.project(st.x, st.y)
        lane_x, lane_y = left.point_at(lane_s)
        lateral = -(lane_x - st.x) * math.sin(yaw) + (lane_y - st.y) * math.cos(yaw)
        if lateral <= 0.5 or math.cos(lane_yaw - yaw) < 0.7:
            self._topology = "left_lane_direction_or_position"
            return
        # Return and settle inside the published pair of lanes, even when a
        # reference path or checkpoint continues past a lane endpoint.
        self._lane_pair_end_s = min(
            self._checkpoint_s, _project(self.path, *home.pts[-1])[0], _project(self.path, *left.pts[-1])[0],
        )
        checkpoint = (self.goal.x, self.goal.y) if self.goal is not None else self.path.point_at(self._checkpoint_s)
        self._checkpoint_in_home_lane_extent = _within_lane_extent(home, *checkpoint)
        self._topology = "confirmed"

    def _center_offset(self, lane_id: str | None, s: float) -> float:
        lane = self.graph.lane_path(lane_id)
        if lane is None:
            return 0.0
        x, y = self.path.point_at(s)
        projected_s, _, _ = lane.project(x, y)
        cx, cy = lane.point_at(projected_s)
        yaw = _near_heading(self.path, s)
        return -(cx - x) * math.sin(yaw) + (cy - y) * math.cos(yaw)

    def _object_motion(self, obj, sim_t: float, used_tracks: set[int]) -> tuple[int, float, float]:
        """Associate shared SDK IDs by local position and estimate world velocity."""
        candidates = []
        for (obj_id, track), history in self._motion_history.items():
            if obj_id != obj.id or track in used_tracks:
                continue
            previous_t, previous_x, previous_y = history[-1]
            span = sim_t - previous_t
            distance = math.hypot(obj.pos_x - previous_x, obj.pos_y - previous_y)
            if 0.0 <= span <= 0.7 and distance <= 0.6 + 18.0 * span:
                candidates.append((distance, track))
        if candidates:
            track = min(candidates)[1]
        else:
            self._track_sequence += 1
            track = self._track_sequence
        used_tracks.add(track)
        history = self._motion_history.setdefault((obj.id, track), deque(maxlen=64))
        if history and (sim_t < history[-1][0] or sim_t - history[-1][0] > 0.7):
            history.clear()
        if not history or sim_t > history[-1][0]:
            history.append((sim_t, obj.pos_x, obj.pos_y))
        while len(history) > 1 and history[1][0] <= sim_t - 0.25:
            history.popleft()
        previous_t, previous_x, previous_y = history[0]
        elapsed = sim_t - previous_t
        if elapsed >= 0.15:
            return track, (obj.pos_x - previous_x) / elapsed, (obj.pos_y - previous_y) / elapsed
        return track, obj.vel_x, obj.vel_y

    def _traffic(self, msg, ego_s: float, sim_t: float) -> list[RoadObject]:
        traffic = []
        used_tracks: set[int] = set()
        self._motion_history = {
            obj_id: history for obj_id, history in self._motion_history.items()
            if sim_t - history[-1][0] <= 0.7
        }
        for obj in msg.obstacles:
            if obj.type not in PHYSICAL_TYPES:
                continue
            s, e, yaw = _project(self.path, obj.pos_x, obj.pos_y)
            relative_yaw = -math.radians(obj.ori_z) - yaw
            c, sin = math.cos(yaw), math.sin(yaw)
            track, vx, vy = self._object_motion(obj, sim_t, used_tracks)
            along = vx * c + vy * sin
            lateral = -vx * sin + vy * c
            extent_x = (abs(math.cos(relative_yaw)) * obj.length + abs(math.sin(relative_yaw)) * obj.width) / 2.0
            extent_y = (abs(math.sin(relative_yaw)) * obj.length + abs(math.cos(relative_yaw)) * obj.width) / 2.0
            traffic.append(RoadObject(
                obj.id, track, s - ego_s, e, along, lateral, max(0.15, extent_x), max(0.15, extent_y),
                obj.type in VEHICLE_TYPES, obj.length,
            ))
        return traffic

    @staticmethod
    def _lane_conflicts(traffic, lane_offset, ego_v, ego_half_length, ego_half_width, horizon):
        """Conservative conflict window from current SDK footprints and velocities."""
        conflicts = []
        rear_ttc = math.inf
        for obj in traffic:
            final_e = obj.offset + obj.lateral_speed * horizon
            envelop = obj.half_width + ego_half_width + 0.35
            if min(obj.offset, final_e) > lane_offset + envelop or max(obj.offset, final_e) < lane_offset - envelop:
                continue
            protected_gap = ego_half_length + obj.half_length + LANE_GAP_BUFFER_M
            last_gap = obj.gap + (obj.speed - ego_v) * horizon
            if max(obj.gap, last_gap) > -protected_gap and min(obj.gap, last_gap) < protected_gap:
                conflicts.append((obj.id, obj.track))
            if obj.gap < 0.0 and obj.speed > ego_v:
                rear_ttc = min(rear_ttc, max(0.0, -obj.gap - protected_gap) / (obj.speed - ego_v))
        return not conflicts, rear_ttc, conflicts

    def _track_target(self, traffic: list[RoadObject], home_e: float) -> RoadObject | None:
        if self._target_track is not None:
            return next((obj for obj in traffic if obj.track == self._target_track), None)
        leader = min(
            (obj for obj in traffic if obj.vehicle and 0.0 < obj.gap <= FOLLOW_RANGE
             and abs(obj.offset - home_e) <= max(0.75, obj.half_width)),
            key=lambda obj: obj.gap, default=None,
        )
        self.target_id = leader.id if leader is not None else None
        self._target_track = leader.track if leader is not None else None
        return leader

    def _maneuver_budget(self, msg, st, dt, ego_s, leader, traffic, home_e, left_e, half_length, half_width,
                         home_width, return_aligned) -> dict:
        """Screen the existing maneuver against the observed training window."""
        available = self._lane_pair_end_s - ego_s - half_length - TERMINAL_BUFFER_M
        advertised = getattr(getattr(msg, "scene_status", None), "time_limit", None)
        time_left = (float(advertised) - st.sim_t
                     if advertised is not None and math.isfinite(advertised) and advertised > 0.0 else None)
        evidence = {
            "t_s": round(st.sim_t, 3), "s_m": round(ego_s, 2), "target_track": leader.track,
            "available_m": round(available, 2),
            "sdk_time_left_s": None if time_left is None else round(time_left, 2),
            "entry_speed_mps": round(st.v, 2), "target_speed_mps": round(leader.speed, 2),
            "target_gap_m": round(leader.gap, 2),
        }
        if (self._topology != "confirmed" or not return_aligned or leader.gap <= 0.0
                or abs(leader.offset - home_e) + leader.half_width > home_width / 2.0):
            return dict(evidence, reason="unverified_target_or_lane")
        history = self._motion_history[(leader.id, leader.track)]
        if len(history) < 2 or st.sim_t - history[0][0] < 0.15:
            return dict(evidence, reason="unverified_target_motion")
        enter_speed = max(0.0, st.v)
        pass_speed = min(self.sp.v_cruise, self._observed_forward_speed)
        leader_speed = max(0.0, leader.speed)
        closing_speed = pass_speed - leader_speed
        if enter_speed <= 0.0 or closing_speed <= 0.0:
            return dict(evidence, reason="no_observed_closing_speed")

        outbound_t = GAP_CONFIRM_SEC + lane_change_duration(enter_speed)
        outbound_d = enter_speed * outbound_t
        pass_gap = max(PASS_CLEAR, half_length + leader.half_length + LANE_GAP_BUFFER_M)
        remaining_to_pass = leader.gap + pass_gap - (enter_speed - leader_speed) * outbound_t
        pass_t = max(0.0, remaining_to_pass) / closing_speed
        return_start_s = outbound_d + (pass_t + dt) * pass_speed
        return_start_t = outbound_t + pass_t + dt
        return_t = lane_change_duration(pass_speed) + RETURN_STABLE_SEC
        total_dist = return_start_s + return_t * pass_speed
        total_t = return_start_t + return_t
        evidence.update(required_m=round(total_dist, 2), required_s=round(total_t, 2),
                        outbound_time_s=round(outbound_t, 2), passing_time_s=round(pass_t, 2),
                        return_and_stabilize_time_s=round(return_t, 2),
                        effective_pass_speed_mps=round(pass_speed, 2))
        if total_dist > available:
            return dict(evidence, reason="insufficient_checkpoint_space")
        if time_left is not None and total_t > time_left:
            return dict(evidence, reason="insufficient_sdk_time")

        # Use observed traffic only. Recheck both lanes throughout the run; a
        # feasible snapshot cannot certify future clearance or supersede TTC.
        left_clear, _, left_conflicts = self._lane_conflicts(
            traffic, left_e, enter_speed, half_length, half_width, outbound_t,
        )
        if left_clear:
            pass_traffic = [replace(obj, gap=obj.gap + obj.speed * outbound_t - outbound_d,
                                    offset=obj.offset + obj.lateral_speed * outbound_t) for obj in traffic]
            left_clear, _, left_conflicts = self._lane_conflicts(
                pass_traffic, left_e, pass_speed, half_length, half_width, total_t - outbound_t,
            )
        if not left_clear:
            return dict(evidence, reason="projected_left_lane_conflict", conflicts=left_conflicts)
        return_traffic = [replace(obj, gap=obj.gap + obj.speed * return_start_t - return_start_s,
                                  offset=obj.offset + obj.lateral_speed * return_start_t) for obj in traffic]
        home_clear, _, home_conflicts = self._lane_conflicts(
            return_traffic, home_e, pass_speed, half_length, half_width, return_t,
        )
        if not home_clear:
            return dict(evidence, reason="projected_return_conflict", conflicts=home_conflicts)
        return dict(evidence, reason="feasible")

    def _steering(self, st, dt, return_clear: bool) -> float:
        distances = [min(self.path.length, st.s + i * 0.5) for i in range(33)]
        points = []
        for distance in dict.fromkeys(distances):
            x, y = self.path.point_at(distance)
            yaw = _near_heading(self.path, distance)
            offset = self.machine.offset_ahead(
                (distance - st.s) / max(st.v, 1.0), return_lane_clear=return_clear,
            )
            points.append((x - math.sin(yaw) * offset, y + math.cos(yaw) * offset))
        if len(points) < 2:
            return 0.0
        trajectory = RoutePath(points)
        return self.tracker.steering(trajectory, PathTools(trajectory, self.sp.smooth_window),
                                     0.0, st.v, st.yaw, dt, st.x, st.y)

    def _prepare_after_yield(self, st, dt, ego_s: float, safe: bool) -> tuple[bool, bool]:
        """Prepare at most once after giving way, and hand back to measured CHECK_GAP."""
        if self._retry_track is None:
            return False, False
        if self.machine.state is OvertakeState.CHANGE_LANE:
            stop = self._retry_start is not None and not safe
            self._retry_track = self._retry_start = None
            return False, stop
        safe = safe and self.machine.state is OvertakeState.CHECK_GAP
        if self._retry_start is not None:
            start_t, start_s = self._retry_start
            if not safe or st.sim_t - start_t >= PREP_TIMEOUT_S or ego_s - start_s >= PREP_DISTANCE_M:
                self._retry_track = self._retry_start = None
                return False, True
            return True, False
        self._retry_clear_s = self._retry_clear_s + min(dt, 0.1) if safe and abs(st.v) <= 0.12 else 0.0
        if self._retry_clear_s >= PREP_CLEAR_S:
            self._retry_start = (st.sim_t, ego_s)
            self._retry_count += 1
            return True, False
        return False, False

    @property
    def maneuver_complete(self) -> bool:
        return (self._returned and self._goal_on_home_lane and not self._missed_checkpoint
                and not (self._overlap_seen or self._outside_seen))

    def maneuver_evidence(self) -> dict:
        evidence = {
            "complete": self.maneuver_complete,
            "home_lane": self.home_lane,
            "left_lane": self.left_lane,
            "topology": self._topology,
            "lanes": self._lane_description,
            "initial_traffic": self._initial_traffic,
            "target_id": self.target_id,
            "target_track": self._target_track,
            "states": self._state_events,
            "observed_left_lane": self._left_seen,
            "observed_pass_clear": self._pass_seen,
            "observed_return": self._returned,
            "observed_home_lane_checkpoint": self._goal_on_home_lane,
            "checkpoint_in_home_lane_extent": self._checkpoint_in_home_lane_extent,
            "missed_checkpoint": self._missed_checkpoint,
            "first_blocked_maneuver_budget": self._first_blocked_budget,
            "last_maneuver_budget": self._last_maneuver_budget,
            "observed_overlap": self._overlap_seen,
            "observed_outside_lane_pair": self._outside_seen,
            "min_projected_clearance_m": (round(self._min_clearance, 3)
                                           if math.isfinite(self._min_clearance) else None),
            "stopped_preparation_attempts": self._retry_count,
        }
        if self._review is not None:
            evidence["independent_footprint_review"] = self._review.evidence()
        return evidence

    def step(self, msg, st, dt):
        if not self._topology_checked:
            self._lanes(st)
        ego_s, ego_e, yaw = _project(self.path, st.x, st.y)
        home_e = self._center_offset(self.home_lane, st.s)
        left_e = self._center_offset(self.left_lane, st.s)
        width = msg.main_vehicle.width
        length = msg.main_vehicle.length
        half_length = (abs(math.cos(st.yaw - yaw)) * length + abs(math.sin(st.yaw - yaw)) * width) / 2.0
        half_width = (abs(math.sin(st.yaw - yaw)) * length + abs(math.cos(st.yaw - yaw)) * width) / 2.0
        traffic = self._traffic(msg, ego_s, st.sim_t)
        if self._initial_traffic is None:
            self._initial_traffic = [
                {"id": obj.id, "track": obj.track, "relative_s_m": round(obj.gap, 2),
                 "offset_m": round(obj.offset, 2), "speed_along_mps": round(obj.speed, 2)}
                for obj in traffic if abs(obj.gap) <= FOLLOW_RANGE
            ]
        leader = self._track_target(traffic, home_e)
        left_clear, rear_ttc, left_conflicts = self._lane_conflicts(
            traffic, left_e, st.v, half_length, half_width, 5.0,
        )
        return_clear, _, return_conflicts = self._lane_conflicts(
            traffic, home_e, st.v, half_length, half_width, 4.0,
        )
        review_overlap = (self._review.observe(msg, st, PHYSICAL_TYPES, traffic, left_conflicts, return_conflicts)
                          if self._review is not None else False)
        left_clear = left_clear and self._topology == "confirmed" and left_e > 1.0 and not review_overlap

        closest = math.inf
        preparation_margin = math.inf
        hard_stop = review_overlap
        self._overlap_seen |= review_overlap
        for obj in traffic:
            lon = abs(obj.gap) - half_length - obj.half_length
            lat = abs(obj.offset - ego_e) - half_width - obj.half_width
            closest = min(closest, math.hypot(max(0.0, lon), max(0.0, lat)))
            self._overlap_seen |= lon < -0.1 and lat < -0.1
            stopping_gap = max(0.0, st.v - obj.speed) ** 2 / (2.0 * 2.5) + 0.75
            hard_stop |= obj.gap >= 0.0 and lat < 0.25 and lon < stopping_gap
            if obj.gap >= 0.0 and lat < 0.25:
                approach_speed = max(PREP_SPEED_MPS, st.v) - obj.speed
                stopping_distance = max(0.0, approach_speed) ** 2 / (2.0 * 1.2) + 0.75
                preparation_margin = min(preparation_margin, lon - stopping_distance)
        self._min_clearance = min(self._min_clearance, closest)
        left_aligned = return_aligned = False
        home_width = 0.0
        if self._topology == "confirmed":
            left_width = self.graph.lanes[self.left_lane]["width"]
            home_width = self.graph.lanes[self.home_lane]["width"]
            self._outside_seen |= (ego_e - half_width < home_e - home_width / 2.0 - 0.15
                                   or ego_e + half_width > left_e + left_width / 2.0 + 0.15)
            left_aligned = (abs(ego_e - left_e) + half_width <= left_width / 2.0
                            and _within_lane_extent(self.graph.lane_path(self.left_lane), st.x, st.y))
            return_aligned = (abs(ego_e - home_e) + half_width <= home_width / 2.0
                              and math.cos(st.yaw - yaw) >= math.cos(math.radians(5.0))
                              and _within_lane_extent(self.graph.lane_path(self.home_lane), st.x, st.y))
        if return_aligned:
            self._observed_forward_speed = max(self._observed_forward_speed, st.v)

        observation = None
        if leader is not None:
            rel_speed = st.v - leader.speed
            shared_lane = abs(leader.offset - ego_e) < half_width + leader.half_width + 0.25
            ttc = max(0.0, leader.gap - half_length - leader.half_length) / rel_speed if (
                shared_lane and rel_speed > 0.0 and leader.gap > 0.0
            ) else math.inf
            observation = LeaderObservation(self.home_lane, leader.gap, rel_speed, ttc, leader.length)
        previous = self.machine.state
        commit_clear = left_clear
        if previous is OvertakeState.CHECK_GAP and leader is not None:
            budget = self._maneuver_budget(
                msg, st, dt, ego_s, leader, traffic, home_e, left_e, half_length, half_width, home_width, return_aligned,
            )
            self._last_maneuver_budget = budget
            commit_clear = left_clear and budget["reason"] == "feasible"
            if budget["reason"] != "feasible" and self._first_blocked_budget is None:
                self._first_blocked_budget = budget
        if not self._returned:
            decision = self.machine.step(
                {"s": ego_s, "e": ego_e, "v": st.v, "lane_id": self.home_lane,
                 "left_aligned": left_aligned, "return_aligned": return_aligned},
                observation, self.graph, commit_clear, rear_ttc, dt,
                return_lane_clear=return_clear, left_offset_m=left_e,
            )
            state = decision.state
            self._left_seen |= state is OvertakeState.PASS and left_aligned
            self._pass_seen |= (self._left_seen and left_aligned and leader is not None
                                and abs(leader.offset - home_e) < home_width / 2.0 and leader.gap < -PASS_CLEAR)
            if (previous is OvertakeState.RETURN and state is OvertakeState.CRUISE
                    and self._pass_seen and leader is not None and return_aligned):
                self._returned = True
            if previous is OvertakeState.ABORT and state is OvertakeState.CRUISE:
                if (self._retry_after_yield and self._retry_count == 0
                        and self.sp.v_cruise >= PREP_SPEED_MPS and decision.abort_reason == "left_lane_conflict"
                        and leader is not None and return_aligned):
                    self._retry_track = leader.track
                    self._retry_clear_s = 0.0
                self.target_id = None
                self._target_track = None
                self._left_seen = self._pass_seen = False
            if previous in (OvertakeState.FOLLOW, OvertakeState.CHECK_GAP) and leader is None:
                self.target_id = None
                self._target_track = None
            v_target = decision.v_target_mps
            abort_reason = decision.abort_reason or ""
        else:
            state, v_target, abort_reason = OvertakeState.CRUISE, self.sp.v_cruise, ""

        checkpoint_remaining = self._checkpoint_s - ego_s
        if (self._returned and self._checkpoint_in_home_lane_extent and return_aligned and st.d_goal <= 1.5
                and checkpoint_remaining >= -0.10 and not self._missed_checkpoint):
            self._goal_on_home_lane = True
        if checkpoint_remaining < -0.10 and not self._goal_on_home_lane:
            self._missed_checkpoint = True

        if state is not self._last_physical_state:
            self._state_events.append({"state": state.name, "t_s": round(st.sim_t, 3),
                                       "s_m": round(ego_s, 2), "target_id": self.target_id,
                                       "target_track": self._target_track,
                                       "gap_m": None if leader is None else round(leader.gap, 2),
                                       "reason": abort_reason})
        self._last_physical_state = state
        steer = self._steering(st, dt, return_clear)
        preparing = False
        if self._retry_track is not None:
            healthy = False
            if (leader is not None and leader.track == self._retry_track
                    and GAP_MIN <= leader.gap <= GAP_MAX
                    and abs(leader.speed) <= 0.10 and abs(leader.lateral_speed) <= 0.10):
                history = self._motion_history[(leader.id, leader.track)]
                healthy = len(history) >= 2 and st.sim_t - history[0][0] >= 0.15
            proposed_clear, proposed_rear_ttc, _ = self._lane_conflicts(
                traffic, left_e, max(st.v, PREP_SPEED_MPS), half_length, half_width, 5.0,
            )
            remaining_creep = (PREP_DISTANCE_M if self._retry_start is None
                               else max(0.0, PREP_DISTANCE_M - ego_s + self._retry_start[1]))
            preparation_safe = (healthy and return_aligned and left_clear and return_clear and proposed_clear
                                and min(rear_ttc, proposed_rear_ttc) > REAR_TTC_GO and not hard_stop
                                and abs(st.v) <= PREP_SPEED_MPS + 0.10
                                and preparation_margin >= remaining_creep
                                and checkpoint_remaining > half_length + remaining_creep + 1.0)
            preparing, preparation_stopped = self._prepare_after_yield(st, dt, ego_s, preparation_safe)
            if preparing:
                v_target = PREP_SPEED_MPS
            hard_stop |= preparation_stopped
        v_target = min(v_target, self.ctrl.taper_speed(st.d_goal))
        checkpoint_stop = False
        if not self._returned or self._missed_checkpoint or checkpoint_remaining < 0.0:
            distance_to_stop = checkpoint_remaining - half_length - TERMINAL_BUFFER_M
            end_v_cap = math.sqrt(2.0 * 1.2 * max(0.0, distance_to_stop))
            v_target = min(v_target, end_v_cap)
            checkpoint_stop = end_v_cap <= 0.12
            hard_stop |= st.v > end_v_cap + 0.25 or checkpoint_stop
        if hard_stop or v_target <= 0.01:
            self.ctrl.lon.sync_to(max(st.v, 0.0))
            vc = self.ctrl.brake_cmd(0.16, steer)
            v_target = 0.0
        else:
            vc = self._drive(st, dt, v_target)
            vc.steering = steer
        vc.left_blinker_on = state is OvertakeState.CHANGE_LANE
        vc.right_blinker_on = return_clear and state in (OvertakeState.RETURN, OvertakeState.ABORT)
        self._checkpoint_hold_s = self._checkpoint_hold_s + dt if checkpoint_stop and abs(st.v) < 0.10 else 0.0
        failure = ""
        if self._checkpoint_hold_s >= 0.30:
            vc = VehicleControl(gear=GearMode.PARKING)
            if not self.maneuver_complete:
                failure = "return_not_completed_before_checkpoint"
        gap = None if leader is None else leader.gap
        note = (
            f"OT={state.name} target={self.target_id} track={self._target_track} lanes={self.home_lane}/{self.left_lane} "
            f"e={ego_e:.2f} home_e={home_e:.2f} left_e={left_e:.2f} offset={self.machine.offset:.2f} "
            f"left_clear={int(left_clear)} rear_ttc={rear_ttc:.2f} return_clear={int(return_clear)} "
            f"left_conflicts={left_conflicts} return_conflicts={return_conflicts} "
            f"lead_v={leader.speed if leader is not None else math.nan:.2f} "
            f"clearance={closest:.2f} brake={int(hard_stop)} topology={self._topology} "
            f"checkpoint_remain={checkpoint_remaining:.2f} checkpoint_stop={int(checkpoint_stop)} "
            f"stop_preparation={int(preparing)} "
            f"maneuver_budget={self._last_maneuver_budget['reason'] if self._last_maneuver_budget else 'pending'} "
            f"abort={abort_reason} complete={int(self.maneuver_complete)}"
        )
        # Keep driving to the specified endpoint so the platform can score the maneuver.
        return TaskOutput(vc, v_target=v_target, gap=gap, note=note, failure=failure)
