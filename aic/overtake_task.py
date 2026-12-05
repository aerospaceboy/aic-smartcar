"""SDK adapter for the training overtake candidate in scenes 14 and 15."""

from __future__ import annotations

import math
from dataclasses import dataclass

from metacar import DrivingType, LineType, ObstacleType

from .geometry import RoutePath
from .overtake import FOLLOW_RANGE, LANE_TOL, PASS_CLEAR, LaneGraph, LeaderObservation, OvertakeMachine, OvertakeState
from .path_tools import AdaptivePurePursuit, PathTools
from .tasks import TaskBase, TaskOutput, VEHICLE_TYPES


PHYSICAL_TYPES = VEHICLE_TYPES | {
    ObstacleType.BICYCLE, ObstacleType.BICYCLE_STATIC, ObstacleType.PEDESTRIAN,
    ObstacleType.RIDER, ObstacleType.ROAD_OBSTACLE, ObstacleType.STATIC,
}


@dataclass(frozen=True)
class RoadObject:
    id: int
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


class OvertakeTask(TaskBase):
    """Track an observed vehicle by SDK ID and record measured pass and return events."""

    key = "overtake"
    title = "14/15 左侧车道超车候选"

    def __init__(self, path, goal, sp, *, static):
        super().__init__(path, goal, sp)
        self.graph = LaneGraph.from_static(static)
        self.machine = OvertakeMachine(v_cruise=sp.v_cruise)
        self.tracker = AdaptivePurePursuit(k_steer=sp.k_steer, ld_min=2.0, ld_max=6.0)
        self.home_lane: str | None = None
        self.left_lane: str | None = None
        self.target_id: int | None = None
        self._topology_checked = False
        self._topology = "unchecked"
        self._lane_description: dict[str, dict] = {}
        self._initial_traffic: list[dict] | None = None
        self._state_events: list[dict] = []
        self._left_seen = False
        self._pass_seen = False
        self._returned = False
        self._overlap_seen = False
        self._outside_seen = False
        self._min_clearance = math.inf
        self._last_physical_state = OvertakeState.CRUISE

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

    def _traffic(self, msg, ego_s: float) -> list[RoadObject]:
        traffic = []
        for obj in msg.obstacles:
            if obj.type not in PHYSICAL_TYPES:
                continue
            s, e, yaw = _project(self.path, obj.pos_x, obj.pos_y)
            relative_yaw = -math.radians(obj.ori_z) - yaw
            c, sin = math.cos(yaw), math.sin(yaw)
            along = obj.vel_x * c + obj.vel_y * sin
            lateral = -obj.vel_x * sin + obj.vel_y * c
            extent_x = (abs(math.cos(relative_yaw)) * obj.length + abs(math.sin(relative_yaw)) * obj.width) / 2.0
            extent_y = (abs(math.sin(relative_yaw)) * obj.length + abs(math.cos(relative_yaw)) * obj.width) / 2.0
            traffic.append(RoadObject(
                obj.id, s - ego_s, e, along, lateral, max(0.15, extent_x), max(0.15, extent_y),
                obj.type in VEHICLE_TYPES, obj.length,
            ))
        return traffic

    @staticmethod
    def _lane_conflicts(traffic, lane_offset, ego_v, ego_half_length, ego_half_width, horizon):
        """Conservative conflict window from current SDK footprints and velocities."""
        clear = True
        rear_ttc = math.inf
        for obj in traffic:
            final_e = obj.offset + obj.lateral_speed * horizon
            envelop = obj.half_width + ego_half_width + 0.35
            if min(obj.offset, final_e) > lane_offset + envelop or max(obj.offset, final_e) < lane_offset - envelop:
                continue
            protected_gap = ego_half_length + obj.half_length + 1.5
            last_gap = obj.gap + (obj.speed - ego_v) * horizon
            if max(obj.gap, last_gap) > -protected_gap and min(obj.gap, last_gap) < protected_gap:
                clear = False
            if obj.gap < 0.0 and obj.speed > ego_v:
                rear_ttc = min(rear_ttc, max(0.0, -obj.gap - protected_gap) / (obj.speed - ego_v))
        return clear, rear_ttc

    def _track_target(self, traffic: list[RoadObject], home_e: float) -> RoadObject | None:
        if self.target_id is not None:
            return next((obj for obj in traffic if obj.id == self.target_id), None)
        leader = min(
            (obj for obj in traffic if obj.vehicle and 0.0 < obj.gap <= FOLLOW_RANGE
             and abs(obj.offset - home_e) <= max(0.75, obj.half_width)),
            key=lambda obj: obj.gap, default=None,
        )
        self.target_id = leader.id if leader is not None else None
        return leader

    def _steering(self, st, dt, return_clear: bool) -> float:
        distances = [min(self.path.length, st.s + i * 0.5) for i in range(33)]
        points = []
        for distance in dict.fromkeys(distances):
            x, y = self.path.point_at(distance)
            yaw = _near_heading(self.path, distance)
            offset = self._center_offset(self.home_lane, distance) + self.machine.offset_ahead(
                (distance - st.s) / max(st.v, 1.0), return_lane_clear=return_clear,
            )
            points.append((x - math.sin(yaw) * offset, y + math.cos(yaw) * offset))
        if len(points) < 2:
            return 0.0
        trajectory = RoutePath(points)
        return self.tracker.steering(trajectory, PathTools(trajectory, self.sp.smooth_window),
                                     0.0, st.v, st.yaw, dt, st.x, st.y)

    @property
    def maneuver_complete(self) -> bool:
        return self._returned and not (self._overlap_seen or self._outside_seen)

    def maneuver_evidence(self) -> dict:
        return {
            "complete": self.maneuver_complete,
            "home_lane": self.home_lane,
            "left_lane": self.left_lane,
            "topology": self._topology,
            "lanes": self._lane_description,
            "initial_traffic": self._initial_traffic,
            "target_id": self.target_id,
            "states": self._state_events,
            "observed_left_lane": self._left_seen,
            "observed_pass_clear": self._pass_seen,
            "observed_return": self._returned,
            "observed_overlap": self._overlap_seen,
            "observed_outside_lane_pair": self._outside_seen,
            "min_projected_clearance_m": (round(self._min_clearance, 3)
                                           if math.isfinite(self._min_clearance) else None),
        }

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
        traffic = self._traffic(msg, ego_s)
        if self._initial_traffic is None:
            self._initial_traffic = [
                {"id": obj.id, "relative_s_m": round(obj.gap, 2),
                 "offset_m": round(obj.offset, 2), "speed_along_mps": round(obj.speed, 2)}
                for obj in traffic if abs(obj.gap) <= FOLLOW_RANGE
            ]
        leader = self._track_target(traffic, home_e)
        left_clear, rear_ttc = self._lane_conflicts(traffic, left_e, st.v, half_length, half_width, 5.0)
        return_clear, _ = self._lane_conflicts(traffic, home_e, st.v, half_length, half_width, 4.0)
        left_clear = left_clear and self._topology == "confirmed" and left_e - home_e > 1.0

        closest = math.inf
        hard_stop = False
        for obj in traffic:
            lon = abs(obj.gap) - half_length - obj.half_length
            lat = abs(obj.offset - ego_e) - half_width - obj.half_width
            closest = min(closest, math.hypot(max(0.0, lon), max(0.0, lat)))
            self._overlap_seen |= lon < -0.1 and lat < -0.1
            stopping_gap = max(0.0, st.v - obj.speed) ** 2 / (2.0 * 2.5) + 0.75
            hard_stop |= obj.gap >= 0.0 and lat < 0.25 and lon < stopping_gap
        self._min_clearance = min(self._min_clearance, closest)
        left_aligned = return_aligned = False
        home_width = 0.0
        if self._topology == "confirmed":
            left_width = self.graph.lanes[self.left_lane]["width"]
            home_width = self.graph.lanes[self.home_lane]["width"]
            self._outside_seen |= (ego_e - half_width < home_e - home_width / 2.0 - 0.15
                                   or ego_e + half_width > left_e + left_width / 2.0 + 0.15)
            left_aligned = abs(ego_e - left_e) + half_width <= left_width / 2.0
            return_aligned = (abs(ego_e - home_e) + half_width <= home_width / 2.0
                              and math.cos(st.yaw - yaw) >= math.cos(math.radians(5.0)))

        observation = None
        if leader is not None:
            rel_speed = st.v - leader.speed
            shared_lane = abs(leader.offset - ego_e) < half_width + leader.half_width + 0.25
            ttc = max(0.0, leader.gap - half_length - leader.half_length) / rel_speed if (
                shared_lane and rel_speed > 0.0 and leader.gap > 0.0
            ) else math.inf
            observation = LeaderObservation(self.home_lane, leader.gap, rel_speed, ttc, leader.length)
        previous = self.machine.state
        if not self._returned:
            decision = self.machine.step(
                {"s": ego_s, "e": ego_e - home_e, "v": st.v, "lane_id": self.home_lane,
                 "left_aligned": left_aligned, "return_aligned": return_aligned},
                observation, self.graph, left_clear, rear_ttc, dt,
                return_lane_clear=return_clear, left_offset_m=left_e - home_e,
            )
            state = decision.state
            self._left_seen |= state is OvertakeState.PASS and left_aligned
            self._pass_seen |= (self._left_seen and left_aligned and leader is not None
                                and abs(leader.offset - home_e) < home_width / 2.0 and leader.gap < -PASS_CLEAR)
            if (previous is OvertakeState.RETURN and state is OvertakeState.CRUISE
                    and self._pass_seen and leader is not None and return_aligned):
                self._returned = True
            if previous is OvertakeState.ABORT and state is OvertakeState.CRUISE:
                self.target_id = None
                self._left_seen = self._pass_seen = False
            if previous in (OvertakeState.FOLLOW, OvertakeState.CHECK_GAP) and leader is None:
                self.target_id = None
            v_target = decision.v_target_mps
            abort_reason = decision.abort_reason or ""
        else:
            state, v_target, abort_reason = OvertakeState.CRUISE, self.sp.v_cruise, ""

        if state is not self._last_physical_state:
            self._state_events.append({"state": state.name, "t_s": round(st.sim_t, 3),
                                       "s_m": round(ego_s, 2), "target_id": self.target_id,
                                       "gap_m": None if leader is None else round(leader.gap, 2),
                                       "reason": abort_reason})
        self._last_physical_state = state
        steer = self._steering(st, dt, return_clear)
        v_target = min(v_target, self.ctrl.taper_speed(st.d_goal))
        if hard_stop or v_target <= 0.01:
            self.ctrl.lon.sync_to(max(st.v, 0.0))
            vc = self.ctrl.brake_cmd(0.16, steer)
            v_target = 0.0
        else:
            vc = self._drive(st, dt, v_target)
            vc.steering = steer
        vc.left_blinker_on = state is OvertakeState.CHANGE_LANE
        vc.right_blinker_on = return_clear and state in (OvertakeState.RETURN, OvertakeState.ABORT)
        gap = None if leader is None else leader.gap
        note = (
            f"OT={state.name} target={self.target_id} lanes={self.home_lane}/{self.left_lane} "
            f"e={ego_e-home_e:.2f}/{left_e-home_e:.2f} offset={self.machine.offset:.2f} "
            f"left_clear={int(left_clear)} rear_ttc={rear_ttc:.2f} return_clear={int(return_clear)} "
            f"clearance={closest:.2f} brake={int(hard_stop)} topology={self._topology} "
            f"abort={abort_reason} complete={int(self.maneuver_complete)}"
        )
        # Keep driving to the specified endpoint so the platform can score the maneuver.
        return TaskOutput(vc, v_target=v_target, gap=gap, note=note)
