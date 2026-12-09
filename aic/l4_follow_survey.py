"""AI-assisted L4 training dispatch with a guarded existing FollowTask handoff."""

from collections import deque
from dataclasses import replace
import json
import math
import os

from metacar import GearMode, VehicleControl

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .high_speed_cruise import RegimeAdaptiveLongitudinal, RouteTwoRegimeDriver
from .l4_junction_release import L4JunctionRelease
from .l4_forward_envelope import REACTION_S, STOP_DECEL_MPS2
from .l4_handoff_speed import (DEFAULT_ROAD_LIMIT, MEASURED_SPEED_MARGIN, ROLLING_WINDOW_S,
                               MotionClockPair, bounded_forward_increment, limit_cruise_overshoot,
                               parked_handoff_budget, pending_handoff_control, road_limit)
from .l4_roundabout_handoff import L4RoundaboutDrive
from .l4_settlement import (L4_SETTLEMENT_RESEARCH, ConnectedRouteEntry, L4Settlement, _ElementDrive,
                            handoff_corridor_clear, retain_rolling_gear2, rolling_control, rolling_feedback)
from .l4_skip_policy import Refusal
from .l5_junction_survey import L5GuardedJunctionSurvey
from .overtake_task import LANE_GAP_BUFFER_M, OvertakeTask, TERMINAL_BUFFER_M
from .parking_maneuver import NON_SOLID, obstacle_shapes
from .parking_marking import ParkingMarkingAudit, _Lane
from .parking_plan import GeometricPlanner, VehicleFootprint, to_local
from .path_tools import PathTools
from .route_epoch_recovery import ParkedWindow, ROUTE_EPOCH_MODES, RouteEpochRecovery
from .signal25_start import RollingStart
from .params import SPEED_LIMIT_KMH
from .tasks import FollowTask, TaskOutput, find_leader, read_speed_limit


L4_FOLLOW_SURVEY = "guarded-l4-follow-survey"
L4_FOLLOW_SURVEY_LOW_CAP = "guarded-l4-follow-survey-low-cap"
L4_FOLLOW_REUSE_03 = "guarded-l4-follow-reuse-03"
L4_FOLLOW_REUSE_JUNCTION = "guarded-l4-follow-reuse-junction"
L4_FOLLOW_SURVEY_CAPS = {L4_FOLLOW_SURVEY: 2.0, L4_FOLLOW_SURVEY_LOW_CAP: 1.6, L4_FOLLOW_REUSE_03: 1.6,
                         L4_FOLLOW_REUSE_JUNCTION: 1.6, L4_SETTLEMENT_RESEARCH: FollowTask.v_cruise_hint}
_JUNCTION_MODES = {L4_FOLLOW_REUSE_JUNCTION, L4_SETTLEMENT_RESEARCH}
_FOLLOW_NAMES = ("环岛驶入、驶出", "车辆跟随")
_ACTUAL_SPEED_MAX = 2.20
_CLEARANCE = .26
_CLEAR_FOLLOW_CRUISE = 8.4


def _junction_for_mode(mode):
    if mode == L4_SETTLEMENT_RESEARCH:
        return L4JunctionRelease()
    return L5GuardedJunctionSurvey(wide_signal_view=os.environ.get("AIC_L4_WIDE_SIGNAL_VIEW") == "1")


def _samples(path, lo, hi, maximum_step):
    if hi <= lo:
        return
    count = math.ceil((hi - lo) / maximum_step)
    for i in range(count + 1):
        s = lo + (hi - lo) * i / count
        a, b = path.point_at(s - .15), path.point_at(s + .15)
        yield s, (*path.point_at(s), math.atan2(b[1] - a[1], b[0] - a[0]))


class L4FollowSurvey:
    def __init__(self, mode=L4_FOLLOW_SURVEY):
        self.mode = mode
        self.ring = RouteEpochRecovery("lianxu4", ROUTE_EPOCH_MODES[0])
        self.follow = None
        self.natural_ring_stop = None
        self.natural_ring_brk = 0.0
        self.natural_ring_since = None
        self.ring_drive = self.ring_index = self.follow_entry = None
        self.ring_fault = None
        self.natural_follow_stop = ParkedWindow()
        self.capture_config = None
        self.archived_junction_state = None
        self.evidence = {"mode": mode, "state": "awaiting_initial_recovery", "sdk_calls": 0,
                         "maximum_commanded_speed_mps": L4_FOLLOW_SURVEY_CAPS[mode],
                         "maximum_observed_speed_guard_mps": (DEFAULT_ROAD_LIMIT + MEASURED_SPEED_MARGIN
                                                              if mode == L4_SETTLEMENT_RESEARCH else _ACTUAL_SPEED_MAX),
                         "roundabout_reentry": self.ring.evidence, "driving_resumed": False}

    @property
    def owns_control(self):
        return self.follow is not None or self.ring.owns_control or self.natural_ring_stop is not None

    @property
    def signal(self):
        junction = self.follow.junction if self.follow is not None else None
        return junction.signal if junction is not None else None

    @property
    def capture(self):
        junction = self.follow.junction if self.follow is not None else None
        return junction.capture if junction is not None else None

    def configure_capture(self, folder, geometry, save_image):
        self.capture_config = (folder, geometry, save_image)

    def observe_camera(self, msg, frames):
        if self.follow is not None and self.follow.junction is not None and self.follow.settlement is None:
            self.follow.junction.observe_camera(msg, frames)

    def receive_camera(self, frames):
        if self.follow is not None and isinstance(self.follow.junction, L4JunctionRelease) and self.follow.settlement is None:
            self.follow.junction.receive_camera(frames)

    def record_live_control(self, control, car, sim_t, sent_at):
        if self.follow is not None and self.follow.settlement is not None:
            self.follow.settlement.record_live_control(control, car, sim_t, sent_at)
        elif self.ring_drive is not None:
            self.ring_drive.controller.record_control_sent(control, car, sim_t, sent_at)

    def record_control_sent(self):
        if self.follow is None:
            self.ring.record_control_sent()
            if self.ring.evidence.get("request_frame_send_completed"):
                self.evidence["request_frame_send_completed"] = True
        else:
            self.follow.record_control_sent()
            if (self.follow.settlement is not None
                    and self.follow.settlement.evidence.get("terminal_skip_frame_send_completed")):
                self.evidence["terminal_skip_frame_send_completed"] = True

    def record_stream_end(self, event):
        (self.follow or self.ring).record_stream_end(event)
        if self.follow is not None and self.follow.junction is not None:
            self.follow.junction.record_stream_end(event)
        self.evidence["sdk_stream_event"] = event
        if self.follow is not None and self.follow.settlement is not None:
            self.evidence["state"] = self.follow.evidence["state"]

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.follow is not None:
            refused = TaskOutput(VehicleControl(gear=GearMode.PARKING), failure="当前公开环岛缺少整车通道")
            out = self.follow.step(api, task, msg, st, refused, now=now, sdk_running=sdk_running)
            ring_calls = 0 if self.evidence.get("natural_turn_handoff") else 1
            self.evidence.update(state=self.follow.evidence["state"],
                                 sdk_calls=ring_calls + self.follow.evidence["sdk_calls"] + self.follow.evidence.get("settlement_sdk_calls", 0),
                                 driving_resumed=self.follow.evidence["driving_resumed"])
            follow = self.follow.evidence
            if self.capture_config is not None and "sdk_advanced_after_live_following" in follow:
                junction = follow.get("successor_junction", {})
                key = follow["state"], junction.get("entry_refusal"), out.failure
                if key != self.archived_junction_state:
                    destination = self.capture_config[0] / "l4_checkpoint_handoff.json"
                    try:
                        destination.write_text(json.dumps(follow, ensure_ascii=False, indent=2), encoding="utf-8")
                    except OSError as error:
                        self.evidence["checkpoint_evidence_archive_error"] = str(error)
                    self.archived_junction_state = key
            return out

        if self.ring_drive is not None:
            return self._roundabout_step(task, msg, st, now, sdk_running)

        obs = task.observed_index
        # The full candidate must earn this checkpoint before recovery may own the car.
        if (getattr(task, "continue_after_turn", False)
                and (obs is None or obs <= task.turn_index or task.turn_index not in task.elements_completed)):
            return normal
        if (sdk_running and not self.ring.owns_control and obs is not None
                and 0 < obs < len(task.elements) - 1
                and (obs - 1) in task.elements_completed
                and tuple(item.name for item in task.elements[obs:obs + 2]) == _FOLLOW_NAMES):
            if self.natural_ring_stop is None:
                self.natural_ring_stop = ParkedWindow()
                self.evidence["natural_turn_handoff"] = True
                self.evidence["state"] = "parking_after_natural_turn_completion"
                self.natural_ring_since = now
            car = msg.main_vehicle
            if self.mode == L4_SETTLEMENT_RESEARCH and abs(st.v) >= .06:
                rolling = now - self.natural_ring_since <= ROLLING_WINDOW_S and rolling_feedback(msg, st)
                profile = getattr(task, "roundabout_profile", None)
                if rolling and profile is not None and not isinstance(profile, str):
                    if self._arm_roundabout(task, msg, st, now, obs, profile, rolling=True):
                        self.evidence["state"] = "rolling_roundabout_entry"
                        return rolling_control(car, "连续转弯自然过点，带速交接环岛")
                section = self.ring._locate_route(task.sections, task.elements[obs])
                clear = handoff_corridor_clear(task, msg, st, section, wait=rolling)
                return TaskOutput(pending_handoff_control(msg, st, coasting=rolling, clear=clear),
                                  note="连续转弯自然过点，等待环岛路线并核验制动净空")
            if abs(st.v) >= .06:
                self.natural_ring_brk = min(.062, max(.018, self.natural_ring_brk + .006))
                gear = car.gear if car.gear in (GearMode.DRIVE, GearMode.PARKING, GearMode.REVERSE) else GearMode.DRIVE
                return TaskOutput(VehicleControl(gear=gear, throttle=0., brake=self.natural_ring_brk),
                                  note="连续转弯自然过点后平顺减速进入环岛驻车核验")
            park_vc = VehicleControl(gear=GearMode.PARKING)
            self.natural_ring_stop.add(now, st, RouteEpochRecovery._park_feedback(msg, st), float(msg.scene_status.used_time))
            if not self.natural_ring_stop.ready(.30, 5):
                return TaskOutput(park_vc, note="连续转弯自然过点，等待环岛入口P挡稳定反馈")
            profile = getattr(task, "roundabout_profile", None)
            if profile is not None:
                if not isinstance(profile, str) and self._arm_roundabout(task, msg, st, now, obs, profile):
                    return TaskOutput(park_vc, note="环岛整车走廊已核验，准备进入环岛")
                self.evidence["roundabout_profile_refusal"] = (profile if isinstance(profile, str)
                                                               else "实测环岛入场位姿或路线前缀未核验")
            ring_route = self.ring._locate_route(task.sections, task.elements[obs])
            if ring_route is not None:
                body = VehicleFootprint(car.length, car.width)
                _, path, lo, hi = ring_route
                misses = []
                for s_pos, pose in _samples(path, lo + 2 * body.length, hi - 2 * body.length, 1.0):
                    if self.ring.entry._covered_lane(task, pose, body) is not None:
                        misses.clear()
                    else:
                        misses.append(round(s_pos, 3))
                        if len(misses) >= 5:
                            break
                if len(misses) >= 5:
                    self.evidence["ring_refusal"] = {
                        "pose": self.ring._pose(st, msg),
                        "uncovered_reference_s_m": misses,
                        "basis": "Five consecutive public reference poses lack unique full-body twin bounds",
                    }
                    section = self.ring._locate_route(task.sections, task.elements[obs + 1])
                    corridor = self._follow_corridor(task, body, section)
                    if corridor is None:
                        self.evidence["state"] = "successor_corridor_unverified"
                        return TaskOutput(park_vc, failure="后继跟车通道未核验")
                    self.follow = _FollowEpoch(body, corridor, section, self.mode, self.capture_config, allow_retry=True)
                    self.evidence["follow_handoff"] = self.follow.evidence
                    return TaskOutput(park_vc, note="连续转弯已自然通过，环岛通道拒绝已留证，准备切入后继跟车")

        out = self.ring.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        self.evidence.update(state=self.ring.evidence["state"], sdk_calls=self.ring.evidence["sdk_calls"])
        if self.ring.confirmed_at is not None:
            self.evidence["continuous_time_bonus_eligible"] = False
        if self.ring.evidence["state"] != "roundabout_parked_epoch_verified" or not sdk_running:
            return out
        index = self.ring.target_index
        current_and_next = task.elements[index:index + 2]
        if tuple(item.name for item in current_and_next) != _FOLLOW_NAMES or task.observed_index != index:
            return out

        body = VehicleFootprint(msg.main_vehicle.length, msg.main_vehicle.width)
        _, path, lo, hi = self.ring.target_route
        misses = []
        for s, pose in _samples(path, lo + 2 * body.length, hi - 2 * body.length, 1.0):
            if self.ring.entry._covered_lane(task, pose, body) is not None:
                misses.clear()
            else:
                misses.append(round(s, 3))
                if len(misses) >= 5:
                    break
        if len(misses) < 5:
            return out
        self.evidence["ring_refusal"] = {"pose": self.ring._pose(st, msg), "uncovered_reference_s_m": misses,
                                        "basis": "Five consecutive public reference poses lack unique full-body twin bounds"}

        follow = current_and_next[1]
        section = self.ring._locate_route(task.sections, follow)
        corridor = self._follow_corridor(task, body, section)
        if corridor is None:
            self.evidence["state"] = "successor_corridor_unverified"
            return out
        self.follow = _FollowEpoch(body, corridor, section, self.mode, self.capture_config)
        self.evidence["follow_handoff"] = self.follow.evidence
        return TaskOutput(out.vc, note="环岛通道拒绝已留证，重新等待当前元素的真实驻车反馈")

    def _arm_roundabout(self, task, msg, st, now, index, profile, *, rolling=False):
        car = msg.main_vehicle
        raw = float(msg.scene_status.used_time)
        available = float(msg.scene_status.time_limit) - raw
        entry = ConnectedRouteEntry()
        entry.target_index = index
        section = entry._locate_route(task.sections, task.elements[index])
        prefix = RouteEpochRecovery._prefix(msg)
        if (section is None or not prefix or (car.length, car.width) != (profile.guard.body.length, profile.guard.body.width)
                or not math.isfinite(available) or profile.evidence["planned_time_s"] + 12. >= available):
            return False
        station, offset, heading = profile.path.project(st.x, st.y)
        if (station > 9. or abs(offset) > .55 or abs(_angle_difference(st.yaw, heading)) > math.radians(8.)
                or not profile.guard.legal_footprint(st)):
            return False
        begin = profile.path.project(*prefix[0][:2])[0]
        end = profile.path.project(*prefix[-1][:2])[0]
        if (math.dist(prefix[0][:2], (st.x, st.y)) > 3. or end < begin + 2.
                or any(math.dist(profile.path.point_at(profile.path.project(*xy[:2])[0]), xy[:2]) > .6 for xy in prefix)):
            return False
        controller = L4RoundaboutDrive(profile, task.elements[index].end_point, task.sp)
        drive = _ElementDrive(controller, profile.guard, now, st.sim_t, raw)
        if rolling and not drive.arm_rolling(msg, st, now):
            return False
        preceding_power = getattr(task, "route_driver", None)
        if rolling and preceding_power is not None and preceding_power.gear2_confirmed:
            retain_rolling_gear2(controller.power)
        self.ring_index, self.ring_drive = index, drive
        self.evidence["roundabout_route"] = profile.evidence
        return True

    def _roundabout_step(self, task, msg, st, now, sdk_running):
        ring, following = task.elements[self.ring_index:self.ring_index + 2]
        raw = float(msg.scene_status.used_time)
        if self.ring_fault:
            control = self.ring._safe_control(msg, st)
            self.natural_follow_stop.add(now, st, RouteEpochRecovery._park_feedback(msg, st), raw)
            return TaskOutput(control, note=self.ring_fault,
                              failure=self.ring_fault if self.natural_follow_stop.ready(.25, 5) else "")
        if sdk_running and self.ring._matches(ring, msg.scene_status):
            if float(msg.scene_status.time_limit) - raw <= 6.5 + max(0., st.v) / 1.2:
                out = TaskOutput(self.ring._safe_control(msg, st), note="The remaining roundabout drive exceeds the SDK time")
                refusal = Refusal.EXCEEDS_TIME
            else:
                out, refusal = self.ring_drive.step(msg, st, now)
            if refusal is None:
                if not out.failure:
                    return replace(out, done=False)
                self.ring_fault = out.failure
                return replace(out, failure="", done=False)
            section = self.ring._locate_route(task.sections, following)
            body = self.ring_drive.guard.body
            corridor = self._follow_corridor(task, body, section)
            if corridor is None:
                return TaskOutput(self.ring._safe_control(msg, st), failure=out.note)
            self.evidence["ring_refusal"] = {"pose": self.ring._pose(st, msg), "basis": out.note}
            self.follow = _FollowEpoch(body, corridor, section, self.mode, self.capture_config, allow_retry=True)
            self.evidence["follow_handoff"] = self.follow.evidence
            self.ring_drive = None
            return TaskOutput(self.ring._safe_control(msg, st), note=out.note)
        if not sdk_running or not self.ring._matches(following, msg.scene_status):
            return TaskOutput(self.ring._safe_control(msg, st), failure="SDK roundabout or following identity lost")

        control = None
        if self.follow_entry is None:
            self.follow_entry = now
            self.follow_entry_budget = parked_handoff_budget(st.v)
            self.evidence["roundabout_natural_advance"] = self.ring._pose(st, msg)
        if self.mode == L4_SETTLEMENT_RESEARCH:
            rolling = now - self.follow_entry <= ROLLING_WINDOW_S and rolling_feedback(msg, st)
            if rolling:
                out = self._enter_follow(task, msg, st, now, following, rolling_control(msg.main_vehicle, ""), rolling=True)
                if out is not None:
                    return out
            section = self.ring._locate_route(task.sections, following)
            clear = handoff_corridor_clear(task, msg, st, section, wait=rolling)
            control = pending_handoff_control(msg, st, coasting=rolling, clear=clear)
        if control is None:
            control = self.ring._safe_control(msg, st)
        self.natural_follow_stop.add(now, st, RouteEpochRecovery._park_feedback(msg, st), raw)
        if now - self.follow_entry > self.follow_entry_budget:
            return TaskOutput(control, failure="Following lane could not be verified after the roundabout")
        if not self.natural_follow_stop.ready(.30, 5):
            return TaskOutput(control, note="环岛自然过点，等待后继跟车驻车确认")
        return self._enter_follow(task, msg, st, now, following, control)

    def _enter_follow(self, task, msg, st, now, following, control, *, rolling=False):
        entry = ConnectedRouteEntry()
        entry.target_index = self.ring_index + 1
        section = entry._locate_route(task.sections, following)
        body = self.ring_drive.guard.body
        if section is None:
            return None if rolling else TaskOutput(control, note="等待公开跟车路线")
        identity, path, lo, hi = section
        lead = max(0., lo - 2.5)
        extended = identity, path, lead, hi
        corridor = self._follow_corridor(task, body, extended)
        if corridor is None:
            return None if rolling else TaskOutput(control, note="环岛出口与后继跟车车道的重叠未核验")
        entry.moved_route = extended
        readiness, detail = entry._entry_geometry(task, msg, st)
        if readiness is None:
            return None if rolling else TaskOutput(control, note=detail)
        follow = _FollowEpoch(body, corridor, section, self.mode, self.capture_config, allow_retry=True)
        follow.target_route, follow.target_index = extended, entry.target_index
        output = follow._handoff_verified_entry(task, msg, st, control, readiness, now, rolling=rolling)
        if output is None:
            return None
        if rolling and self.ring_drive.controller.power.gear2_confirmed:
            retain_rolling_gear2(follow.power)
            follow.evidence["rolling_power_regime"] = "gear2"
        entry._rebase(task, st, readiness[0])
        self.follow = follow
        self.follow.evidence.update(parked_route_epoch_verified=not rolling, rolling_route_epoch_verified=rolling,
                                    verified_entry_lane=readiness[1])
        self.evidence["follow_handoff"] = self.follow.evidence
        self.ring_drive = None
        return output

    def _follow_corridor(self, task, body, section):
        if section is None:
            return None
        _, path, lo, hi = section
        matches = [self.ring.entry._covered_lane(task, pose, body) for _, pose in _samples(path, lo, hi, .5)]
        if any(row is None for row in matches):
            return None
        identities = {(row["road"], row["lane"]) for row in matches}
        if len(identities) != 1:
            return None
        road_id, lane_id = identities.pop()
        road = next(item for item in task.static.roads if item.id == road_id)
        lane = next(item for item in road.lanes if item.id == lane_id)
        center = RoutePath.from_route(lane.path_points)
        marking = ParkingMarkingAudit(center, (_Lane(road, lane, center),))
        return marking, (road_id, lane_id), min(row["min_border_clearance_m"] for row in matches)


class _FollowEpoch(RouteEpochRecovery):
    def __init__(self, body, corridor, section, mode, capture_config=None, *, allow_retry=False):
        super().__init__("lianxu4", ROUTE_EPOCH_MODES[1 if allow_retry else 0])
        self.body, self.expected_section = body, section
        self.marking, self.lane, margin = corridor
        self.mode = mode
        self.cap = L4_FOLLOW_SURVEY_CAPS[mode]
        self.speed_guard = DEFAULT_ROAD_LIMIT + MEASURED_SPEED_MARGIN if mode == L4_SETTLEMENT_RESEARCH else _ACTUAL_SPEED_MAX
        self.power = RouteTwoRegimeDriver() if mode == L4_SETTLEMENT_RESEARCH else None
        self.launch = RollingStart() if self.power is not None else None
        self.geometry = None
        self.rolling_entry = False
        self.live_brake = 0.
        self.last_steering = 0.
        self.departure_since = None
        self.departure_verified = False
        self.posted_cap = math.inf
        self.public_limit = DEFAULT_ROAD_LIMIT
        self.last_follow_motion = None
        self.last_follow_wall = None
        self.position_timing = None
        self.motion_refusal = None
        self.motion_handoff = None
        self.motion_stop = ParkedWindow()
        self.evidence.update(mode=mode, full_path_lane=self.lane, sampled_margin_m=margin,
                             maximum_commanded_speed_mps=self.cap, maximum_observed_speed_guard_mps=self.speed_guard,
                             next_element_authorized=False)
        self.follower = None
        self.conflict_probe = None
        self.junction = self.settlement = None
        self.junction_conflict_probe = None
        self.capture_config = capture_config
        self.successor_since = None
        self.successor_stop = ParkedWindow()
        self.leader_stop = ParkedWindow()
        self.final_stop = ParkedWindow()
        self.leader_id = None
        self.sweep = GeometricPlanner(min_clearance=_CLEARANCE)
        self.handoff_at = self.drive_at = self.last_sim = self.last_raw = None
        self.last_position = None
        self.stop_reason = None
        self.gap_observations = 0
        self.last_lead_observations = deque(maxlen=20)

    def _record_lead_loss(self, task, msg, local, lead, stop_distance):
        # Diagnostics only. Leave the existing stop and association checks intact.
        report = []
        for obj in msg.obstacles:
            if obj.id != self.leader_id and (lead is None or obj is not lead[2]):
                continue
            station, error, yaw = self.follower.path.project(obj.pos_x, obj.pos_y)
            report.append({"id": obj.id, "type": obj.type.name, "x": obj.pos_x, "y": obj.pos_y,
                           "yaw_deg": obj.ori_z, "vx": obj.vel_x, "vy": obj.vel_y,
                           "length_m": obj.length, "width_m": obj.width,
                           "station_m": station, "cross_track_m": error,
                           "route_yaw_rad": yaw,
                           "gap_m": math.hypot(obj.pos_x - local.x, obj.pos_y - local.y)})
        self.evidence["leader_loss_observation"] = {
            "pose": self._pose(local, msg), "active_element": task.observed_index,
            "previous_verified": list(self.last_lead_observations),
            "expected_id": self.leader_id, "guard_result_id": lead[2].id if lead else None,
            "raw_objects_of_interest": report, "route_length_m": self.follower.path.length,
            "braking_distance_m": stop_distance, "self_station_m": local.s,
            "sdk_trajectory_point_count": len(msg.trajectory),
        }

    def _prepare(self, task, msg, st):
        i = self.current_index
        if i is None or tuple(e.name for e in task.elements[i:i + 2]) != _FOLLOW_NAMES:
            return "当前真实环岛或后继公开身份不足"
        if self._locate_route(task.sections, task.elements[i + 1]) != self.expected_section:
            return "后继已验跟车路线不再一致"
        return self._prepare_public_transition(task, msg, st, task.elements[i + 1])

    def _handoff_verified_entry(self, task, msg, st, control, readiness, now, *, rolling=False):
        entry_lane = readiness[1]
        car = msg.main_vehicle
        if (entry_lane["road"], entry_lane["lane"]) != self.lane or (car.length, car.width) != (self.body.length, self.body.width):
            return None if rolling else self._finish(control, "follower_entry_lane_changed", "实时跟车车道或车身与通道核验不一致")
        _, path, lo, hi = self.target_route
        # Keep a verified preview for a leader already beyond our checkpoint.
        # The ego still has a separate stop limit at the active checkpoint.
        preview_end = hi
        for s, pose in _samples(path, hi, min(path.length, hi + 24.0), .5):
            if not self.marking.pose_safe(self.body.corners(*pose), self.body, pose, on_approach=True, margin=.15):
                break
            preview_end = s
        self.follower = FollowTask(RoutePath(_slice(path, lo, preview_end)), task.elements[self.target_index].end_point,
                                   replace(task.sp, v_cruise=self.cap))
        if self.power is not None:
            self.geometry = PathTools(self.follower.path, self.follower.sp.smooth_window)
        elif getattr(task, "continue_after_turn", False):
            self.follower.ctrl.lon = RegimeAdaptiveLongitudinal(self.follower.ctrl.lon)
        goal = self.follower.goal
        if self.mode in _JUNCTION_MODES or self.mode == L4_FOLLOW_REUSE_03:
            self.conflict_probe = OvertakeTask(self.follower.path, goal, self.follower.sp, static=task.static)
        self.checkpoint_s = self.follower.path.project(goal.x, goal.y)[0]
        self.stop_boundary_s = self.checkpoint_s
        if self.mode in _JUNCTION_MODES:
            half_body = self.body.length / 2
            safe_hold = min(self.checkpoint_s + half_body + TERMINAL_BUFFER_M,
                            self.follower.path.length - half_body - self.marking.plan_margin)
            if safe_hold > self.checkpoint_s + half_body:
                self.stop_boundary_s = safe_hold
            self.evidence["verified_checkpoint_stop_boundary_m"] = self.stop_boundary_s - self.checkpoint_s
        self.handoff_at = now
        self.evidence["state"] = "awaiting_verified_lead"
        if rolling:
            s, e, yaw = self.follower.path.project(st.x, st.y)
            local = replace(st, s=s, e=e)
            distance = max(0., st.v) * .16 + st.v**2 / 4.
            lead = self._guarded_leader(msg, local, distance)
            if (lead is None or st.v > road_limit(msg) + MEASURED_SPEED_MARGIN
                    or abs(e) > .5 or abs(_angle_difference(st.yaw, yaw)) > math.radians(12.)
                    or not self._can_stop(msg, st, distance)):
                return None
            self.follower.ctrl.lon.sync_to(st.v)
            if st.v >= .45 and self.launch is not None:
                self.launch.ready = self.follower.ctrl.lon._launched = True
            self.drive_at, self.leader_id = now, lead[2].id
            self.rolling_entry = True
            self.last_steering = car.steering
            self.last_sim, self.last_position = st.sim_t, (st.x, st.y)
            self.last_follow_motion, self.last_follow_wall = st, now
            self.evidence.update(state="rolling_follow_entry", leader_id=self.leader_id,
                                 leader_start_gap_m=round(lead[0], 3))
            return rolling_control(car, "环岛自然过点，带速交接跟车")
        return TaskOutput(control, note="跟车路线世代已核验，保持驻车等待可信本车道前车")

    def _guarded_leader(self, msg, state, stop_distance):
        lead = find_leader(msg, self.follower.path, state.s)
        if lead is None:
            return None
        gap, _, obj = lead
        fields = (obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width, obj.vel_x, obj.vel_y)
        if not all(math.isfinite(v) for v in fields) or min(obj.length, obj.width) <= 0:
            return None
        heading = -math.radians(obj.ori_z)
        lane_yaw = self.marking.path.project(obj.pos_x, obj.pos_y)[2]
        direction = (math.hypot(obj.vel_x, obj.vel_y) < .1 or
                     abs(_angle_difference(math.atan2(obj.vel_y, obj.vel_x), lane_yaw)) <= math.radians(12))
        if (not direction or abs(_angle_difference(heading, lane_yaw)) > math.radians(12)
                or sum(other.id == obj.id for other in msg.obstacles) != 1):
            return None
        body = VehicleFootprint(obj.length, obj.width)
        pose = obj.pos_x, obj.pos_y, heading
        if (gap < max(self.follower.sp.gap_min, (self.body.length + body.length) / 2 + _CLEARANCE + stop_distance)
                or not self.marking.pose_safe(body.corners(*pose), body, pose, on_approach=True)):
            return None
        return lead

    def _leading_vehicle_left(self, msg, st, lead):
        if self.power is None or self.leader_id is None:
            return False
        if lead is not None:
            self.departure_since = None
            self.departure_verified = False
            return False
        matches = [obj for obj in msg.obstacles if obj.id == self.leader_id]
        if len(matches) == 1:
            obj = matches[0]
            _, lateral, heading = self.follower.path.project(obj.pos_x, obj.pos_y)
            relative_yaw = _angle_difference(-math.radians(obj.ori_z), heading)
            outer_half = (abs(math.cos(relative_yaw)) * obj.width + abs(math.sin(relative_yaw)) * obj.length) / 2.
            if abs(lateral) - outer_half <= self.body.width / 2. + .35:
                self.departure_since = None
                self.departure_verified = False
            else:
                self.departure_since = st.sim_t if self.departure_since is None else self.departure_since
                self.departure_verified = st.sim_t - self.departure_since >= .25
        return self.departure_verified

    def _can_stop(self, msg, st, stop_distance):
        pose = st.x, st.y, st.yaw
        ahead = st.x + stop_distance * math.cos(st.yaw), st.y + stop_distance * math.sin(st.yaw), st.yaw
        if not self.marking.stopping_envelope_safe(self.body, pose, st.v, 1.0, on_approach=True):
            return False
        for obj in msg.obstacles:
            if obj.type not in NON_SOLID and (not all(math.isfinite(v) for v in (obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width))
                                             or min(obj.length, obj.width) <= 0):
                return False
        shapes = obstacle_shapes(msg, pose)
        prefix = self.sweep._straight_path(pose, ahead)
        if prefix:
            return self.sweep.path_collision_free(prefix, shapes, self.body, step=.06)[0]
        return all(self.body.aabb_overlap(to_local(pose, o)) >= _CLEARANCE for o in shapes)

    def _stop(self, msg, st, now, reason):
        if self.stop_reason is None:
            self.stop_reason = reason
            self.evidence["stop_at"] = self._pose(st, msg)
        control = self._safe_control(msg, st)
        self.final_stop.add(now, st, self._park_feedback(msg, st), float(msg.scene_status.used_time))
        if self.final_stop.ready(.25, 5):
            return self._finish(control, "follower_parked", self.stop_reason)
        return TaskOutput(control, note=self.stop_reason)

    def _checked_follow_interval(self, last, st, travel):
        count = max(1, math.ceil(travel / .14))
        yaw_delta = _angle_difference(st.yaw, last.yaw)
        for i in range(1, count + 1):
            weight = i / count
            pose = (last.x + (st.x - last.x) * weight, last.y + (st.y - last.y) * weight,
                    last.yaw + yaw_delta * weight)
            if not self.marking.pose_safe(self.body.corners(*pose), self.body, pose, on_approach=True):
                return False
        return True

    def _wait_for_live_gap(self, msg, st, now, reason):
        self.last_sim, self.last_position = st.sim_t, (st.x, st.y)
        self.last_follow_motion, self.last_follow_wall = st, now
        self.position_timing = None
        self.follower.ctrl.lon.sync_to(max(0., st.v))
        if self.launch is not None and st.v < .10 and self.launch.ready:
            self.launch = RollingStart()
        self.live_brake = min(.10, max(.065, self.live_brake + .012))
        self.evidence["gap_wait_frames"] = self.evidence.get("gap_wait_frames", 0) + 1
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=self.live_brake, steering=self.last_steering),
                          note=reason)

    def record_control_sent(self):
        super().record_control_sent()
        if self.settlement is not None:
            self.settlement.record_control_sent()
        if self.motion_handoff is not None:
            self.motion_handoff.record_control_sent()

    def record_stream_end(self, event):
        super().record_stream_end(event)
        if self.settlement is not None:
            self.settlement.record_stream_end(event)
            self.evidence["state"] = self.settlement.evidence["state"]
        if self.motion_handoff is not None:
            self.motion_handoff.record_stream_end(event)

    def _settle(self, api, task, msg, st, *, now, sdk_running):
        output = self.settlement.step(api, task, msg, st, now=now, sdk_running=sdk_running)
        self.evidence["state"] = self.settlement.evidence["state"]
        self.evidence["settlement_sdk_calls"] = sum(
            transition["sdk_calls"] for transition in self.settlement.evidence["transitions"])
        return output

    @staticmethod
    def _approach_braking_conflicts(traffic, lane_offset, speed, body):
        horizon = REACTION_S + speed / STOP_DECEL_MPS2
        conflicts = []
        for obj in traffic:
            lateral_end = obj.offset + obj.lateral_speed * horizon
            overlap = body.width / 2. + obj.half_width + _CLEARANCE
            if min(obj.offset, lateral_end) > lane_offset + overlap or max(obj.offset, lateral_end) < lane_offset - overlap:
                continue
            closest_t = max(0., min(horizon, REACTION_S + (speed - obj.speed) / STOP_DECEL_MPS2))
            gap = lambda t: obj.gap + (obj.speed - speed) * t + .5 * STOP_DECEL_MPS2 * max(0., t - REACTION_S)**2
            distances = (obj.gap, gap(closest_t), gap(horizon))
            margin = body.length / 2. + obj.half_length + LANE_GAP_BUFFER_M
            if min(distances) < margin and max(distances) > -margin:
                conflicts.append((obj.id, obj.track))
        return conflicts

    def _successor(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.settlement is not None:
            return self._settle(api, task, msg, st, now=now, sdk_running=sdk_running)
        junction = self.junction
        if junction.signal is not None:
            local = junction._state(st)
            if isinstance(junction, L4JunctionRelease):
                next_index = junction.target_index + 1
                if (sdk_running and next_index < len(task.elements) and task.observed_index == next_index
                        and self._matches(task.elements[next_index], msg.scene_status)
                        and junction.evidence["junction_crossing_authorized"]
                        and junction.release_task.rear_clearance is not None
                        and junction.last_state.d_goal <= 2.5):
                    self.settlement = L4Settlement(next_index)
                    self.settlement.natural_source_pose = junction.last_state.x, junction.last_state.y
                    self.settlement.natural_source_gear2 = junction.release_task.upper_confirmed
                    self.evidence["settlement"] = self.settlement.evidence
                    return self._settle(api, task, msg, st, now=now, sdk_running=sdk_running)
            if not isinstance(junction, L4JunctionRelease) or not junction.in_release_zone(local):
                blocker = self.junction_conflict_probe
                traffic = blocker._traffic(msg, local.s, st.sim_t)
                is_l4 = isinstance(junction, L4JunctionRelease)
                if is_l4:
                    ids = self._approach_braking_conflicts(traffic, local.e, max(0., local.v), self.body)
                else:
                    speed = max(abs(st.v), junction.signal.ctrl.lon.v_cruise)
                    _, _, ids = blocker._lane_conflicts(
                        traffic, local.e, speed, self.body.length / 2, self.body.width / 2, .16 + speed / 2)
                if ids:
                    junction.evidence.setdefault("dynamic_approach_conflict", {"pose": self._pose(st, msg), "tracks": ids})
                    if is_l4 and msg.main_vehicle.gear == GearMode.DRIVE:
                        junction.last_state, junction.last_clock = local, float(msg.scene_status.used_time)
                        brake = .065 if abs(st.v) < .08 else .09
                        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=brake, steering=msg.main_vehicle.steering),
                                          note="路口引道动态净空不足，保持D挡制动等待")
                    output = junction._hold_after_refusal(task, msg, st, now, "后继接近制动窗口有动态冲突")
                    self.evidence["state"] = junction.evidence["state"]
                    return output
            output = junction.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
            if (self.mode == L4_SETTLEMENT_RESEARCH and output.failure and sdk_running
                    and junction.evidence["state"] == "junction_parked_after_refusal"
                    and junction.evidence.get("stationary_dynamic_evidence_complete")
                    and not junction.evidence["junction_crossing_authorized"]):
                self.settlement = L4Settlement(junction.target_index, Refusal.SIGNAL_UNVERIFIED, output.failure)
                self.evidence["settlement"] = self.settlement.evidence
                return self._settle(api, task, msg, st, now=now, sdk_running=sdk_running)
            self.evidence["state"] = junction.evidence["state"]
            return output

        next_element = task.elements[junction.target_index]
        if (not sdk_running or not self._matches(next_element, msg.scene_status) or
                now - self.successor_since >= self.successor_budget):
            return self._stop(msg, st, now, "后继路口未获得连续的新路线和驻车证据")
        control = self._safe_control(msg, st)
        prefix = self._prefix(msg)
        raw_clock = float(msg.scene_status.used_time)
        rolling = (isinstance(junction, L4JunctionRelease) and now - self.successor_since <= ROLLING_WINDOW_S
                   and rolling_feedback(msg, st))
        if rolling:
            readiness, reason = junction.entry._entry_geometry(task, msg, st)
            gear2 = self.power is not None and self.power.gear2_confirmed
            if readiness is not None and junction.arm_rolling(task, msg, st, control, readiness, now, gear2=gear2):
                self.junction_conflict_probe = OvertakeTask(junction.signal.path, junction.signal.goal,
                                                            junction.signal.sp, static=task.static)
                self.evidence["state"] = "rolling_junction_entry"
                return rolling_control(msg.main_vehicle, "跟车自然过点，带速交接路口接近控制")
            if reason:
                junction.evidence["rolling_entry_refusal"] = reason
        if isinstance(junction, L4JunctionRelease):
            clear = handoff_corridor_clear(task, msg, st, junction.target_route, wait=rolling)
            control = pending_handoff_control(msg, st, coasting=rolling, clear=clear)
        parked = self._park_feedback(msg, st)
        self.successor_stop.add(now, st, bool(prefix) and parked, raw_clock)
        junction.evidence["last_entry_sample"] = {
            "pose": self._pose(st, msg), "route_prefix_points": len(prefix),
            "parked_feedback": parked, "consecutive_samples": self.successor_stop.count,
        }
        if not self.successor_stop.ready(.30, 5):
            return TaskOutput(control, note="后继元素已确认，等待新路线与连续驻车反馈")
        readiness, reason = junction.entry._entry_geometry(task, msg, st)
        if readiness is None:
            junction.evidence["entry_refusal"] = reason
            return TaskOutput(control, note=reason)
        output = junction._start_stop_line_survey(task, msg, st, control, readiness)
        if junction.signal is not None:
            self.junction_conflict_probe = OvertakeTask(
                junction.signal.path, junction.signal.goal, junction.signal.sp, static=task.static)
        self.evidence["state"] = junction.evidence["state"]
        return output

    def _recover_follow_motion(self, api, task, msg, st, now, sdk_running, reason=None):
        if reason is not None and self.motion_refusal is None:
            self.motion_refusal = reason
            self.evidence["motion_refusal"] = {"reason": reason, "pose": self._pose(st, msg)}
        if self.motion_handoff is not None:
            handoff = self.motion_handoff
            out = handoff.step(api, task, msg, st, now=now, sdk_running=sdk_running)
            self.evidence["state"] = handoff.evidence["state"]
            self.evidence["settlement_sdk_calls"] = sum(t["sdk_calls"] for t in handoff.evidence["transitions"])
            return out
        if not sdk_running or not self._matches(task.elements[self.target_index], msg.scene_status):
            return self._stop(msg, st, now, self.motion_refusal)
        control = self._safe_control(msg, st)
        if control.gear == GearMode.DRIVE:
            control.steering = self.last_steering
        raw = float(msg.scene_status.used_time)
        parked = self._park_feedback(msg, st)
        self.motion_stop.add(now, st, parked, raw)
        if not self.motion_stop.ready(.30, 5):
            return TaskOutput(control, note=self.motion_refusal)
        if not self._can_stop(msg, st, 0.):
            return self._finish(control, "motion_refusal_footprint_unverified", self.motion_refusal)
        self.motion_handoff = L4Settlement(self.target_index, Refusal.ROUTE_UNVERIFIED, self.motion_refusal,
                                           activate_successor=self._activate_motion_successor)
        self.evidence["motion_handoff"] = self.motion_handoff.evidence
        return self._recover_follow_motion(api, task, msg, st, now, sdk_running)

    def _activate_motion_successor(self, index, section, readiness, task, msg, st, now):
        if task.elements[index].name != "十字路口通行" or self.capture_config is None:
            return None
        junction = _junction_for_mode(self.mode)
        junction.target_index = junction.entry.target_index = index
        junction.target_route = junction.entry.moved_route = section
        junction.configure_capture(*self.capture_config)
        output = junction._start_stop_line_survey(
            task, msg, st, self._safe_control(msg, st), readiness)
        if output.failure or junction.signal is None:
            return self.motion_handoff._refuse(msg, st, Refusal.ROUTE_UNVERIFIED, output.failure)
        self.junction = junction
        self.junction_conflict_probe = OvertakeTask(junction.signal.path, junction.signal.goal,
                                                    junction.signal.sp, static=task.static)
        self.evidence["successor_junction"] = junction.evidence
        self.motion_refusal = self.motion_handoff = None
        return output

    def _natural_successor_section(self, task, successor):
        section = self._locate_route(task.sections, successor)
        if section is None:
            return None
        index, path, start, end = section
        # Natural transitions can be acknowledged before the original stopping
        # point reaches the successor's nominal spawn. Keep the verified overlap.
        lead_in = max(0.0, start - 3.0)
        for _, pose in _samples(path, lead_in, start, .25):
            station, error, yaw = self.follower.path.project(*pose[:2])
            if (abs(error) > .60 or math.dist(self.follower.path.point_at(station), pose[:2]) > .60
                    or abs(_angle_difference(pose[2], yaw)) > math.radians(12)
                    or not self.marking.pose_safe(self.body.corners(*pose), self.body, pose,
                                                  on_approach=True, margin=self.marking.plan_margin)):
                return section
        return index, path, lead_in, end

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.follower is None:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        if self.motion_refusal is not None:
            return self._recover_follow_motion(api, task, msg, st, now, sdk_running)
        if self.junction is not None and self.stop_reason is None:
            return self._successor(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        target = task.elements[self.target_index]
        status = msg.scene_status
        if self.stop_reason or not sdk_running or not self._matches(target, status):
            next_index = self.target_index + 1
            if (self.stop_reason is None and next_index < len(task.elements) and self._matches(task.elements[next_index], status)
                    and self.gap_observations and self.evidence.get("nearest_live_checkpoint_m", math.inf) <= 2.5):
                self.evidence["sdk_advanced_after_live_following"] = self._pose(st, msg)
                successor = task.elements[next_index]
                if (self.mode in _JUNCTION_MODES and successor.name == "十字路口通行"
                        and self.capture_config is not None):
                    section = self._natural_successor_section(task, successor)
                    if section is not None:
                        self.junction = _junction_for_mode(self.mode)
                        self.junction.target_index = self.junction.entry.target_index = next_index
                        self.junction.target_route = self.junction.entry.moved_route = section
                        self.junction.configure_capture(*self.capture_config)
                        self.successor_since = now
                        self.successor_budget = parked_handoff_budget(st.v) if self.power is not None else 5.
                        self.evidence["successor_junction"] = self.junction.evidence
                        return self._successor(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
            return self._stop(msg, st, now, self.stop_reason or "跟车元素结束或SDK状态中断，停车拒绝接管下一元素")

        raw = float(status.used_time)
        if (not all(math.isfinite(v) for v in (raw, st.x, st.y, st.yaw, st.v, st.sim_t))
                or raw < 0 or (self.last_raw is not None and raw + .05 < self.last_raw)
                or not float(status.time_limit) > raw + 3.0):
            return self._stop(msg, st, now, "跟车元素时钟失效或临近回退")
        self.last_raw = raw
        s, e, yaw = self.follower.path.project(st.x, st.y)
        stop_distance = abs(st.v) * .16 + st.v**2 / 4.0
        distance = math.dist((st.x, st.y), (target.end_point.x, target.end_point.y))
        goal_ahead = (target.end_point.x - st.x) * math.cos(yaw) + (target.end_point.y - st.y) * math.sin(yaw)
        if self.stop_boundary_s > self.checkpoint_s:
            goal_ahead = self.stop_boundary_s - s
        local = replace(st, s=s, e=e, d_goal=distance)
        lead = self._guarded_leader(msg, local, stop_distance)
        open_road = self._leading_vehicle_left(msg, local, lead)
        if open_road:
            verified_end = self.follower.path.length - self.body.length / 2. - self.marking.plan_margin
            goal_ahead = max(goal_ahead, verified_end - s)
            local = replace(local, d_goal=goal_ahead)
            self.evidence.setdefault("clear_lane_after_leader_departure", self._pose(local, msg))
        self.evidence["nearest_live_checkpoint_m"] = min(distance, self.evidence.get("nearest_live_checkpoint_m", math.inf))
        posted = read_speed_limit(msg)
        if posted is not None:
            self.posted_cap = min(self.posted_cap, posted * self.follower.sp.speed_ratio)
        if self.power is not None:
            self.public_limit = road_limit(msg, self.public_limit)
            self.posted_cap = min(self.posted_cap, self.public_limit)
            observed_speed_max = self.public_limit + MEASURED_SPEED_MARGIN
            self.evidence["maximum_observed_speed_guard_mps"] = observed_speed_max
        else:
            observed_speed_max = min(self.speed_guard, self.posted_cap + .20)
        self.follower.ctrl.lon.v_cruise = min(_CLEAR_FOLLOW_CRUISE if open_road else self.cap, self.posted_cap)
        if not -.06 <= st.v <= observed_speed_max or abs(e) > .5 or abs(_angle_difference(st.yaw, yaw)) > math.radians(12):
            return self._stop(msg, st, now, "跟车速度、朝向或整车制动包络保护触发")
        terminal_brake = s > self.stop_boundary_s - 4.0 and goal_ahead < stop_distance + .10
        if terminal_brake or not self._can_stop(msg, st, stop_distance):
            if (self.power is not None and msg.main_vehicle.gear == GearMode.DRIVE
                    and self._can_stop(msg, replace(st, v=0.), 0.)):
                return self._wait_for_live_gap(msg, st, now, "跟车制动净空不足，D挡减速等待")
            return self._stop(msg, st, now, "跟车终点或当前整车制动包络未核验")
        live_prefix = self._prefix(msg)
        if (not live_prefix or math.dist((st.x, st.y), live_prefix[0][:2]) > 3.0 or
                any(abs(self.follower.path.project(*point[:2])[1]) > .60 for point in live_prefix[:3])):
            return self._stop(msg, st, now, "当前SDK跟车轨迹不再覆盖现场位姿")

        if self.drive_at is None:
            new_id = lead[2].id if lead else None
            if new_id != self.leader_id:
                self.leader_stop = ParkedWindow()
                self.leader_id = new_id
            self.leader_stop.add(now, st, lead is not None and self._park_feedback(msg, st), raw)
            if now - self.handoff_at > 3.0:
                return self._stop(msg, st, now, "驻车窗内未证实同向前车身份和制动余量")
            if not self.leader_stop.ready(.20, 4):
                return TaskOutput(self._safe_control(msg, st), note="驻车等待稳定同向前车")
            self.drive_at = now
            self.evidence.update(leader_id=self.leader_id, leader_start_gap_m=round(lead[0], 3))
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="等待D挡反馈，零油门")

        if (lead is None or lead[2].id != self.leader_id) and "leader_loss_observation" not in self.evidence:
            self._record_lead_loss(task, msg, local, lead, stop_distance)
        if (lead is None and self.conflict_probe is None) or (lead is not None and lead[2].id != self.leader_id):
            return self._stop(msg, st, now, "已绑定前车消失、身份变化或制动距离不足")
        car = msg.main_vehicle
        if car.gear != GearMode.DRIVE or (not self.rolling_entry and not self.gap_observations and
                                         (abs(st.v) >= .06 or car.throttle > .002 or car.brake < .02)):
            if now - self.drive_at >= 2.0 or self.gap_observations:
                return self._stop(msg, st, now, "实际D挡反馈未确认")
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="等待D挡反馈，零油门")

        dt = 1.0 / 30 if self.last_sim is None else st.sim_t - self.last_sim
        position = st.x, st.y
        if not 0 < dt <= .20:
            reason = "跟车期间SDK定位或时间连续性失效"
            if self.power is not None:
                return self._recover_follow_motion(api, task, msg, st, now, sdk_running, reason)
            return self._stop(msg, st, now, reason)
        timing_coast = False
        last = self.last_follow_motion
        if last is not None and self.power is not None:
            travel = math.dist(position, (last.x, last.y))
            if self.position_timing is not None or travel > .25 + max(st.v, last.v) * dt:
                wall_gap = now - self.last_follow_wall
                ahead = bounded_forward_increment(last, st, dt, wall_gap)
                if ahead is None or not self._checked_follow_interval(last, st, travel):
                    return self._recover_follow_motion(api, task, msg, st, now, sdk_running,
                                                       "跟车期间SDK定位或时间连续性失效")
                if self.position_timing is None:
                    self.position_timing = MotionClockPair(st, ahead, dt, last.v, wall_gap)
                    self.evidence.setdefault("sdk_pose_timing", []).append(self.position_timing.prior)
                elif self.position_timing.add(st, ahead, dt, last.v):
                    self.position_timing = None
                elif self.position_timing.expired(st):
                    return self._recover_follow_motion(api, task, msg, st, now, sdk_running,
                                                       "跟车期间SDK定位与车辆位移未重新对齐")
                timing_coast = self.position_timing is not None
        elif self.last_position is not None and math.dist(position, self.last_position) > .25 + observed_speed_max * dt:
            return self._stop(msg, st, now, "跟车期间SDK定位或时间连续性失效")
        self.last_sim, self.last_position = st.sim_t, position
        self.last_follow_motion, self.last_follow_wall = st, now
        follower_msg = msg
        if self.conflict_probe is not None:
            # Restrict only the ACC target list. The collision checks retain the full SDK observation.
            traffic = self.conflict_probe._traffic(msg, local.s, st.sim_t)
            checked_speed = max(0., local.v) if self.power is not None else observed_speed_max
            horizon = .16 + checked_speed / 2.0
            clear, _, conflicts = self.conflict_probe._lane_conflicts(
                traffic, local.e, checked_speed, self.body.length / 2, self.body.width / 2, horizon)
            if not clear:
                self.evidence.setdefault("dynamic_conflict", {"pose": self._pose(st, msg), "tracks": conflicts})
                if self.power is not None:
                    return self._wait_for_live_gap(msg, st, now, "前向净距暂时不足，保持D挡制动")
                return self._stop(msg, st, now, "前向动态制动窗口存在车辆或障碍物冲突")
            obstacles = [lead[2]] if lead is not None else []
            if lead is not None and self.power is not None:
                measured = next((obj for obj in traffic if obj.id == lead[2].id), None)
                speed = measured.speed if measured is not None else 0.
                if not 0. <= speed <= SPEED_LIMIT_KMH / 3.6 + .5:
                    speed = 0.
                obstacles = [lead[2].model_copy(update={"vel_x": speed * math.cos(yaw), "vel_y": speed * math.sin(yaw)})]
            follower_msg = msg.model_copy(update={"obstacles": obstacles})
        if timing_coast:
            return rolling_control(car, "整车制动净空已核验，撤掉驱动力等待SDK时钟对齐")
        lon = self.follower.ctrl.lon
        if self.power is not None:
            if lead is None:
                if open_road:
                    reserve = max(0., goal_ahead - .4 - .32 * max(0., st.v))
                    lon.v_cruise = min(lon.v_cruise, math.sqrt(2.4 * reserve))
                else:
                    lon.v_cruise = min(lon.v_cruise, 3.6)
            else:
                room = max(0., lead[0] - (self.body.length + lead[2].length) / 2 - _CLEARANCE - 1.45)
                lon.v_cruise = min(lon.v_cruise, math.sqrt(.16**2 + 2. * room) - .16)
        if isinstance(lon, RegimeAdaptiveLongitudinal):
            lon.observe_drive_feedback(car, st.v, st.a)
            if lon.mode != self.evidence.get("longitudinal_mode"):
                self.evidence["longitudinal_mode"] = lon.mode
                self.evidence.setdefault("longitudinal_mode_changes", []).append({
                    "mode": lon.mode, "sim_t": st.sim_t, "speed_mps": st.v,
                    "acceleration_mps2": st.a, "throttle_feedback": car.throttle, "brake_feedback": car.brake,
                })
        out = self.follower.step(follower_msg, local, dt)
        self.live_brake = 0.
        self.last_steering = out.vc.steering
        if self.power is not None and out.vc.brake == 0.:
            if not self.launch.ready and out.v_target >= max(.35, local.v):
                if self.power.gear2_confirmed:
                    out.vc.throttle = self.power.metered_restart(local, car, out.v_target, out.vc.steering, 0., dt)
                    self.launch.ready = local.v >= .45
                else:
                    out.vc.throttle, out.vc.brake = self.launch.step(local, car, dt)
                if self.launch.ready:
                    lon.sync_to(local.v)
                    lon._launched = True
            elif self.launch.ready:
                out.vc.throttle, out.vc.brake = self.power.step(
                    msg, local, local, car, replace(out, gap=None), upcoming_target=out.v_target,
                    geometry=self.geometry, dt=dt)
            self.evidence["longitudinal_mode"] = self.power.controller.regime
        if self.power is not None and open_road and lon.v_cruise >= min(_CLEAR_FOLLOW_CRUISE, self.posted_cap) - .01:
            limit_cruise_overshoot(out, st, car, dt)
        if lead is not None:
            self.last_lead_observations.append({"sim_t": st.sim_t, "gap_m": lead[0], "speed_mps": lead[1],
                                                "x": lead[2].pos_x, "y": lead[2].pos_y})
            self.gap_observations += 1
        else:
            self.evidence["frames_under_guard_without_associated_lead"] = (
                self.evidence.get("frames_under_guard_without_associated_lead", 0) + 1)
            self.evidence["leader_tracker_mode"] = self.follower.tracker.mode
        self.evidence.update(state="following_under_guard" if lead is not None else "acquiring_lead_under_guard",
                             driving_resumed=True,
                             observed_lead_frames=self.gap_observations)
        return out
