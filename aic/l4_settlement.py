"""AI-assisted L4 settlement experiment, isolated from the scored baseline."""

import math
from dataclasses import replace

from metacar import GearMode, VehicleControl

from .continuous import _GOAL_TOL, _angle_difference, _slice, ContinuousTerminalSkipProbe
from .continuous_parking import L1VerticalParkTask
from .geometry import RoutePath
from .high_speed_cruise import RegimeAdaptiveLongitudinal, RouteTwoRegimeDriver
from .l3_recovery import L3GuardedRecovery
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import REACTION_S, ForwardEnvelope, MarkedLaneChangeEnvelope
from .l4_handoff_speed import (COMFORT_DECEL_MPS2, DEFAULT_ROAD_LIMIT, MEASURED_SPEED_MARGIN, ROLLING_WINDOW_S,
                               MotionClockPair, bounded_forward_increment, comfortable_brake, limit_cruise_overshoot,
                               parked_handoff_budget,
                               pending_handoff_control, road_limit)
from .l4_overtake_handoff import L4DynamicOvertake
from .l4_parking_handoff import L4ParallelHandoff
from .l4_road_profile import L4RoadProfileDrive
from .l4_skip_policy import decide_skip, Refusal
from .l4_turn_profile import L4TurnProfile
from .overtake_task import OvertakeTask, _project
from .park21_service import ContinuousForwardDrive
from .path_tools import project_segment
from .parking_parallel import ParallelPastTask
from .parking_plan import VehicleFootprint
from .route_epoch_recovery import ParkedWindow, ROUTE_EPOCH_MODES, RouteEpochRecovery
from .tasks import EmergencyStopTask, TaskOutput, TurnTask, read_speed_limit


class _L4EmergencyStopDrive(EmergencyStopTask):
    """Adapt #08 emergency-stop longitudinal gain across latched Gear-2 handoffs."""

    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        self.ctrl.lon = RegimeAdaptiveLongitudinal(self.ctrl.lon)
        self._stall_since = None

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        self.ctrl.lon.observe_drive_feedback(car, st.v, st.a)
        if (self.stopper is None and self.fallback is None and car.gear == GearMode.DRIVE
                and car.brake < .01 and abs(st.v) < .25 and abs(st.a) <= .20 and car.throttle >= .014):
            if self._stall_since is None:
                self._stall_since = st.sim_t
            elif st.sim_t - self._stall_since >= .45:
                self.ctrl.lon.mode = "gear2"
                self.ctrl.lon._launched = True
        else:
            self._stall_since = None
        return super().step(msg, st, dt)


L4_SETTLEMENT_RESEARCH = "guarded-l4-settlement-research"
ROAD_TASKS = {
    "匝道行驶": TurnTask,
    "车辆紧急停止": _L4EmergencyStopDrive,
    "辅路驶入、驶出": TurnTask,
    "车辆变道": TurnTask,
    "车辆切出": TurnTask,
}
LANE_CHANGES = {"车辆变道", "车辆切出"}
PARKING_NAMES = frozenset(ParallelPastTask.scene_names)
OVERLAP_ENTRY_NAMES = PARKING_NAMES | LANE_CHANGES | {"车辆紧急停止", "复杂路况超车"}
MAX_CRUISE_MPS = 4.8
PASSING_CRUISE_MPS = 8.7


def _identity(element):
    if element is None or element.end_point is None:
        return None
    return element.name, (element.end_point.x, element.end_point.y)


def rolling_feedback(msg, st):
    car = msg.main_vehicle
    steering = getattr(car, "steering", math.nan)
    return (car.gear == GearMode.DRIVE and -.02 <= st.v
            and steering is not None and all(map(math.isfinite, (st.v, st.a, steering, car.brake, car.throttle)))
            and abs(steering) <= 1. and 0. <= car.brake <= .13)


def rolling_control(car, note):
    return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=car.brake, steering=car.steering), note=note)


def handoff_corridor_clear(task, msg, st, section, *, wait):
    """Recheck the public successor before removing torque on a delayed SDK prefix."""
    if section is None or not rolling_feedback(msg, st) or st.v > road_limit(msg) + MEASURED_SPEED_MARGIN:
        return False
    _, path, lo, hi = section
    begin = max(0., lo - 4.)
    end = min(hi, lo + max(30., st.v + st.v**2 / (2. * COMFORT_DECEL_MPS2) + 10.))
    route = AxleCenterPath(_slice(path, begin, end))
    station, error, _ = route.project(st.x, st.y)
    if abs(error) > .60 or abs(_angle_difference(st.yaw, route.vehicle_heading_at(station))) > math.radians(12.):
        return False
    car = msg.main_vehicle
    speed = max(.35, st.v)
    reaction = REACTION_S + (ROLLING_WINDOW_S if wait else .12)
    if min(car.length, car.width) <= 0. or route.length - station < reaction * speed + speed**2 / (2. * COMFORT_DECEL_MPS2):
        return False
    guard = ForwardEnvelope(task.static, VehicleFootprint(car.length, car.width))
    return guard.can_stop(msg, replace(st, s=station, e=error), route, speed, steering=car.steering,
                          reaction_s=reaction, decel=COMFORT_DECEL_MPS2)


def _stop_conflict(guard, msg, state, path, speed, *, steering=None):
    if isinstance(guard, ForwardEnvelope):
        return guard.first_stop_conflict(msg, state, path, speed, steering=steering)
    return guard.first_stop_conflict(msg, state, path, speed)


def retain_rolling_gear2(driver):
    driver.gear2_confirmed = True
    driver.gear2_samples = 3
    driver.controller.regime = "gear2"


class ConnectedRouteEntry(L3GuardedRecovery):
    """Verify a short element's SDK preview on its contiguous public successor."""

    def __init__(self):
        super().__init__()
        self._following_key = self._following = None

    def _entry_start(self, element, lo):
        return max(0., lo - 4.0) if element.name in OVERLAP_ENTRY_NAMES else lo

    def _entry_pose(self, task, msg, st, path, start, end):
        pose = super()._entry_pose(task, msg, st, path, start, end)
        if pose is not None or task.elements[self.target_index].name not in PARKING_NAMES:
            return pose
        # Precise staging is planned from the actual lawful lane when the
        # SDK spawn is next to the angled recommendation, not centred on it.
        pose = project_segment(path, st.x, st.y, start, end)
        car = msg.main_vehicle
        if (pose is not None and abs(pose[1]) <= 1.50
                and abs(_angle_difference(st.yaw, pose[2])) <= math.radians(20)
                and min(car.length, car.width) > 0
                and self._entry_lane(task, st, VehicleFootprint(car.length, car.width)) is not None):
            return pose
        return None

    def _entry_lane(self, task, st, body):
        lane = super()._entry_lane(task, st, body)
        if lane is not None or task.elements[self.target_index].name not in OVERLAP_ENTRY_NAMES:
            return lane
        guard = ForwardEnvelope(task.static, body)
        current = guard.lane_at(st)
        if current is None or not guard.legal_footprint(st):
            return None
        road = next(road for road in task.static.roads if road.id == current[0])
        source = next(lane for lane in road.lanes if lane.id == current[1])
        supported = {current}
        for lane_id, border in ((source.left_lane_id, source.left_border), (source.right_lane_id, source.right_border)):
            if border.type.name == "DASH_LINE":
                supported.add((road.id, lane_id))
        corners = body.corners(st.x, st.y, st.yaw)
        if all(guard.lane_at(replace(st, x=x, y=y)) in supported for x, y in corners):
            return {"road": current[0], "lane": current[1], "verified_same_direction_dash": True}
        return None

    def _project_entry_prefix(self, task, points, path, lo, hi):
        limited = super()._project_entry_prefix(task, points, path, lo, hi)
        if all(p is not None and abs(p[1]) <= .60 for p in limited):
            return limited
        index = self.target_index
        if index is None or not 0 <= index < len(task.elements) - 1 or not points:
            return limited
        current, successor = task.elements[index:index + 2]
        if current.end_point is None or successor.start_point is None or successor.end_point is None:
            return limited
        if task._distance(current.end_point.x, current.end_point.y, successor.start_point) > 3.0:
            return limited
        key = path, index, lo, hi
        if key != self._following_key:
            self._following_key = key
            self._following = self._locate_route(task.sections, successor)
        following = self._following
        if following is None or following[1] is not path or not 0 <= following[2] - hi <= 3.0:
            return limited
        samples = points[:20]
        if any(math.hypot(a.x - b.x, a.y - b.y) > 1.8 for a, b in zip(samples, samples[1:])):
            return limited
        extended_hi = min(following[3], lo + 28.0)
        if extended_hi <= hi:
            return limited
        projections = super()._project_entry_prefix(task, samples, path, lo, extended_hi)
        if (any(p is None for p in projections) or projections[0][0] > hi - 2.0
                or projections[-1][0] <= hi
                or min(task._distance(p.x, p.y, current.end_point) for p in samples) > 1.4):
            return limited
        return projections


class _VerifiedTransition(RouteEpochRecovery):
    def __init__(self, scene_key):
        super().__init__(scene_key, ROUTE_EPOCH_MODES[1])
        self.entry = ConnectedRouteEntry()
        self.readiness = None
        self.stationary_target = ParkedWindow()
        if scene_key == "lianxu5":
            from .l5_braked_spawn import BrakedSpawn
            self.braked_spawn = BrakedSpawn()

    def _handoff_verified_entry(self, task, msg, st, control, readiness, now):
        self.readiness = readiness
        return TaskOutput(control, note="New element, relocation, trajectory and parked feedback verified")


class _SkipTransition(_VerifiedTransition):
    def __init__(self, source_index, scene_key="lianxu4"):
        super().__init__(scene_key)
        self.source_index = source_index

    def _prepare(self, task, msg, st):
        if self.current_index != self.source_index or self.current_index in task.elements_completed:
            return "The refused element is no longer the current incomplete element"
        return self._prepare_public_transition(task, msg, st, task.elements[self.source_index + 1])

class _NaturalRetry(_VerifiedTransition):
    def __init__(self, task, target_index, route, msg, st, now, scene_key="lianxu4"):
        super().__init__(scene_key)
        self.target_index = self.entry.target_index = target_index
        self.target_route = self.entry.moved_route = route
        self.retry_at = now
        self.retry_clock = float(msg.scene_status.used_time)
        self.retry_prefix = self._prefix(msg)
        self.evidence.update(state="waiting_for_retry_evidence", sdk_calls=1, active_retry_count=1,
                             mode="retry_after_natural_advance", request_pose=self._pose(st, msg),
                             target_index=target_index + 1)

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        control = self._safe_control(msg, st)
        raw = float(msg.scene_status.used_time)
        if (not sdk_running or not math.isfinite(raw) or raw < 0
                or not self._matches(task.elements[self.target_index], msg.scene_status)):
            return self._finish(control, "retry_identity_unverified", "Target identity changed during reentry")
        return self._wait_for_retry(task, msg, st, control, now, raw)


class _FinalSkip(ContinuousTerminalSkipProbe):
    def _prepare(self, task, msg, st):
        index = self.current_index
        if (index != len(task.elements) - 1 or index in task.elements_completed
                or not self._matches(task.elements[index], msg.scene_status)):
            return "The parked final element is no longer the active incomplete element"
        self.evidence["request_pose"] = self._pose(st, msg)
        return None

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if self.request_at is None:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        control = self._safe_control(msg, st)
        clock = float(msg.scene_status.used_time)
        if (not sdk_running or not math.isfinite(clock)
                or clock + .05 < self.evidence["request_pose"]["sdk_element_time_s"]
                or not self._matches(task.elements[self.current_index], msg.scene_status)):
            return self._finish(control, "terminal_state_changed", "The final request did not produce an observed platform end")
        if now - self.request_at >= 8.0:
            return self._finish(control, "terminal_end_unconfirmed", "Platform did not report an end after the final request")
        return TaskOutput(control, note="Waiting for the actual platform end after final skip")


class L4Settlement:
    scene_key = "lianxu4"
    road_tasks = ROAD_TASKS
    vertical_parking = frozenset()
    profile_drivers = {}

    def __init__(self, index, reason=None, detail="", *, activate_successor=None):
        self.activate_successor = activate_successor
        self.entry = ConnectedRouteEntry()
        self.index = index
        self.refusal = (reason, detail) if reason is not None else None
        self.stop = ParkedWindow()
        self.pending = None
        self.sent_for = set()
        self.active = None
        self.natural_since = None
        self.natural_source_pose = None
        self.natural_source_gear2 = False
        self.fatal = None
        self.final_hold_since = None
        self.evidence = {"state": "parking_after_refusal", "transitions": [], "entries": [],
                         "natural_advances": [], "refusals": [], "official_score": None}

    def record_control_sent(self):
        if self.pending is not None:
            self.pending.record_control_sent()
            if isinstance(self.pending, _FinalSkip) and self.pending.evidence.get("request_frame_send_completed"):
                self.evidence["terminal_skip_frame_send_completed"] = True

    def record_live_control(self, control, car, sim_t, sent_at):
        if self.active is not None and isinstance(self.active.controller, (L4RoadProfileDrive, L4DynamicOvertake)):
            self.active.controller.record_control_sent(control, car, sim_t, sent_at)

    def record_stream_end(self, event):
        if self.pending is not None:
            self.pending.record_stream_end(event)
        self.evidence["sdk_stream_event"] = event
        if isinstance(self.pending, _FinalSkip) and self.pending.evidence["state"] == "terminal_platform_end_observed":
            self.evidence["state"] = "terminal_platform_end_observed"

    def _park(self, msg, st, state, detail, *, failure=False):
        self.evidence["state"] = state
        return TaskOutput(self.entry._safe_control(msg, st), note=detail, failure=detail if failure else "")

    def _refuse(self, msg, st, reason, detail):
        self.refusal = reason, detail
        self.stop = ParkedWindow()
        return self._park(msg, st, "parking_after_refusal", detail)

    def _request(self, api, task, msg, st, now, sdk_running):
        reason, detail = self.refusal
        current = task.elements[self.index]
        final = self.index == len(task.elements) - 1
        following = None if final else task.elements[self.index + 1]
        raw = float(msg.scene_status.used_time)
        limit = float(msg.scene_status.time_limit)
        if (not sdk_running or self.index != task.observed_index or not self.entry._matches(current, msg.scene_status)
                or self.index in task.elements_completed or self.index in self.sent_for):
            return self._park(msg, st, "request_ineligible", detail, failure=True)
        parked = RouteEpochRecovery._park_feedback(msg, st)
        if task._distance(st.x, st.y, current.end_point) <= _GOAL_TOL:
            # Let the platform finish a possible natural arrival or parking hold.
            if self.final_hold_since is None and parked:
                self.final_hold_since = now
            expired = self.final_hold_since is not None and now - self.final_hold_since >= 8.0
            return self._park(msg, st, "waiting_near_checkpoint", detail, failure=expired)
        self.stop.add(now, st, parked, raw)
        if not self.stop.ready(.20, 4):
            return self._park(msg, st, "parking_after_refusal", detail)
        next_ok = (following is not None and following.start_point is not None and following.end_point is not None
                   and self.entry._locate_route(task.sections, following) is not None)
        decision = decide_skip(current=_identity(current), successor=_identity(following), refusal_reason=reason,
                               used_s=raw, limit_s=limit, parked_confirmed=parked,
                               next_route_verified=next_ok, is_final=final)
        self.evidence["refusals"].append({"element": self.index + 1, "identity": _identity(current),
                                         "reason": reason, "detail": detail, "decision": decision,
                                         "sdk_pose": self.entry._pose(st, msg)})
        if decision != "skip_current":
            return self._park(msg, st, "policy_kept_parked", detail, failure=True)
        self.sent_for.add(self.index)
        self.pending = _FinalSkip() if final else _SkipTransition(self.index, self.scene_key)
        self.evidence["transitions"].append(self.pending.evidence)
        return self._advance_pending(api, task, msg, st, now, sdk_running)

    def _advance_pending(self, api, task, msg, st, now, sdk_running):
        reason = self.refusal[1] if self.refusal is not None else "Natural transition left the vehicle at the old pose"
        hold = TaskOutput(self.entry._safe_control(msg, st), failure=reason)
        if self.pending.request_at is None and not isinstance(self.pending, _NaturalRetry):
            source = task.elements[self.index]
            raw = float(msg.scene_status.used_time)
            if (task.observed_index != self.index or self.index in task.elements_completed
                    or not self.entry._matches(source, msg.scene_status)
                    or not math.isfinite(raw) or not float(msg.scene_status.time_limit) > raw + 4.0
                    or task._distance(st.x, st.y, source.end_point) <= _GOAL_TOL):
                return self._park(msg, st, "request_evidence_changed", reason, failure=True)
        out = self.pending.step(api, task, msg, st, hold, now=now, sdk_running=sdk_running)
        self.evidence["state"] = self.pending.evidence["state"]
        if isinstance(self.pending, _VerifiedTransition):
            refusal = self._observed_stationary_refusal(task, msg, st, now, out)
            if refusal is not None:
                return refusal
        if getattr(self.pending, "readiness", None) is not None:
            self.index = self.pending.target_index
            self.entry.moved_route = self.pending.target_route
            readiness = self.pending.readiness
            self.pending = None
            if self.activate_successor is not None:
                action = self.activate_successor(self.index, self.entry.moved_route, readiness, task, msg, st, now)
                if action is not None:
                    self.evidence["state"] = "verified_successor_transferred"
                    return action
            return self._activate(task, msg, st, now, readiness)
        return out

    def _observed_stationary_refusal(self, task, msg, st, now, out):
        pending = self.pending
        target_index = pending.target_index
        acknowledged = pending.confirmed_at is not None or pending.retry_reset_clock is not None
        if not acknowledged or task.observed_index != target_index or target_index is None:
            return None
        target = task.elements[target_index]
        at_target = (self.entry._matches(target, msg.scene_status)
                     and self.entry._distance_to_start(task, st, target) <= 3.0)
        pending.stationary_target.add(now, st, at_target and pending._park_feedback(msg, st),
                                      float(msg.scene_status.used_time))
        if (not out.failure or pending.evidence["state"] not in ("route_epoch_unverified", "retry_route_epoch_unverified")
                or not pending.stationary_target.ready(.30, 5)):
            return None

        # A verified stationary refusal is sufficient to ask the public API
        # to skip. It does not certify the trajectory for driving.
        pending.evidence["parked_refusal_pose"] = self.entry._pose(st, msg)
        pending.evidence["parked_refusal_prefix"] = pending._prefix(msg)
        self.index = target_index
        self.pending = None
        return self._refuse_stationary_entry(task, msg, st, pending.evidence["end_detail"])

    def _refuse_stationary_entry(self, task, msg, st, detail):
        current = task.elements[self.index]
        reason = (Refusal.PARKING_FAILED if current.name in PARKING_NAMES or current.name in self.vertical_parking
                  else Refusal.ROUTE_UNVERIFIED)
        self.evidence.setdefault("stationary_refusals", []).append({
            "element": self.index + 1, "detail": detail, "sdk_pose": self.entry._pose(st, msg),
            "trajectory_prefix": RouteEpochRecovery._prefix(msg),
        })
        return self._refuse(msg, st, reason, detail)

    def _activation_refusal(self, msg, st, refusal, detail, rolling):
        if rolling:
            records = self.evidence.setdefault("rolling_refusals", [])
            row = {"index": self.index + 1, "reason": detail}
            if not records or records[-1] != row:
                records.append(row)
            return None
        return self._refuse(msg, st, refusal, detail)

    def _activate(self, task, msg, st, now, readiness, *, rolling=False):
        position, lane = readiness
        current = task.elements[self.index]
        _, path, lo, hi = self.entry.moved_route
        drive_start = min(lo, position[0]) if current.name in OVERLAP_ENTRY_NAMES else lo
        route = RoutePath(_slice(path, drive_start, hi))
        sp = replace(task.sp, v_cruise=min(MAX_CRUISE_MPS, task.sp.v_cruise))
        lane_change = None
        if current.name in self.vertical_parking:
            guard = ForwardEnvelope(task.static, VehicleFootprint(msg.main_vehicle.length, msg.main_vehicle.width))
            controller = L1VerticalParkTask(route, current.end_point, replace(sp, v_cruise=1.8),
                                            static=task.static, active_element=current, slow_approach=True)
        elif current.name in PARKING_NAMES:
            guard = ForwardEnvelope(task.static, VehicleFootprint(msg.main_vehicle.length, msg.main_vehicle.width))
            park_sp = replace(sp, v_cruise=min(2.5, sp.v_cruise))
            if (position[0] < lo - .75 or abs(position[1]) > .75 or lane.get("verified_same_direction_dash")
                    or abs(_angle_difference(st.yaw, position[2])) > math.radians(12.)):
                try:
                    controller = L4ParallelHandoff(route, current.end_point, park_sp, static=task.static,
                                                   active_element=current, guard=guard, msg=msg, st=st,
                                                   source=(lane["road"], lane["lane"]))
                except ValueError as error:
                    return self._activation_refusal(msg, st, Refusal.PARKING_FAILED, str(error), rolling)
                start = guard.route_pose(controller.entry_path, st, 0.)
                end = guard.route_pose(controller.entry_path, st, controller.entry_path.length)
                lane_change = _LaneChangeTraffic(task.static, guard, start, end, controller.entry_lane, park_sp)
            else:
                controller = ParallelPastTask(route, current.end_point, park_sp, static=task.static)
            controller.active_element = current
        elif current.name == "复杂路况超车":
            try:
                controller = L4DynamicOvertake(route, current.end_point, replace(task.sp, v_cruise=PASSING_CRUISE_MPS),
                                               static=task.static)
                problem = controller._setup(st, msg.main_vehicle)
            except ValueError as error:
                problem = str(error)
            if problem:
                return self._activation_refusal(msg, st, Refusal.OVERTAKE_UNBOUND, problem, rolling)
            guard = controller.guard
            self.evidence["overtake"] = controller.maneuver_evidence()
        elif self.index in getattr(task, "later_road_profiles", {}):
            profile = task.later_road_profiles[self.index]
            if isinstance(profile, str):
                return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED, profile, rolling)
            raw, limit = float(msg.scene_status.used_time), float(msg.scene_status.time_limit)
            if not math.isfinite(limit) or not profile.evidence["planned_time_s"] + 8.0 < limit - raw:
                return self._activation_refusal(msg, st, Refusal.EXCEEDS_TIME,
                                                "Checked speed profile cannot fit the remaining time", rolling)
            guard = profile.guard
            if (msg.main_vehicle.length, msg.main_vehicle.width) != (guard.body.length, guard.body.width):
                return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED,
                                                "Measured dimensions differ from the checked profile", rolling)
            self.evidence.setdefault("road_profiles", {})[self.index + 1] = profile.evidence
            driver = self.profile_drivers.get(current.name, L4RoadProfileDrive)
            controller = driver(profile, current.end_point,
                                replace(task.sp, v_cruise=profile.straight_ceiling, k_steer=6.0))
        elif current.name in self.road_tasks:
            guard = ForwardEnvelope(task.static, VehicleFootprint(msg.main_vehicle.length, msg.main_vehicle.width))
            if current.name in LANE_CHANGES:
                source = guard.lane_at(guard.route_pose(route, st, 0.))
                destination = guard.lane_at(guard.route_pose(route, st, route.length))
                marked = MarkedLaneChangeEnvelope(task.static, guard.body, source, destination)
                if marked.dividers is not None:
                    guard = marked
                elif current.name == "车辆变道":
                    return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED,
                                                    "The published lane pair has no shared dashed divider", rolling)
            raw, limit = float(msg.scene_status.used_time), float(msg.scene_status.time_limit)
            if not math.isfinite(limit) or sp.v_cruise <= 0 or route.length / sp.v_cruise >= limit - raw - 4.0:
                return self._activation_refusal(msg, st, Refusal.EXCEEDS_TIME,
                                                "Even the configured speed ceiling cannot fit the public remaining time", rolling)
            first_bad = guard.audit_route(route, st)
            if first_bad is not None and current.name in LANE_CHANGES:
                try:
                    profile = L4TurnProfile((0, route, 0., route.length), st, guard, sp, lambda _: 2.5,
                                            straight_ceiling=3.2)
                    first_bad = guard.audit_route(profile.path, st)
                    if first_bad is None:
                        route = profile.path
                        sp = replace(sp, v_cruise=min(3.2, sp.v_cruise), k_steer=6.0)
                        self.evidence.setdefault("lane_change_profiles", {})[self.index + 1] = profile.evidence
                except ValueError:
                    pass
            if first_bad is not None:
                return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED, f"Public route fails full-vehicle line or motor-lane coverage at {first_bad:.2f} m", rolling)
            if current.name in LANE_CHANGES:
                start = guard.route_pose(route, st, 0)
                end = guard.route_pose(route, st, route.length)
                start_lane, end_lane = guard.lane_at(start), guard.lane_at(end)
                if start_lane is None or end_lane is None or start_lane == end_lane:
                    return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED,
                                                    "The public checkpoints do not verify a lane change", rolling)
                if current.name == "车辆变道":
                    lane_change = _LaneChangeTraffic(task.static, guard, start, end, end_lane, sp)
            driving = _ContinuousLaneChangeDrive if current.name in LANE_CHANGES else self.road_tasks[current.name]
            controller = driving(route, current.end_point, sp)
        else:
            return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED,
                                            "No guarded controller for the observed task", rolling)
        drive_type = getattr(self, "element_drivers", {}).get(current.name, _ElementDrive)
        drive = drive_type(controller, guard, now, st.sim_t, float(msg.scene_status.used_time), lane_change=lane_change)
        if rolling and not drive.arm_rolling(msg, st, now):
            return self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED,
                                            "Moving control entry requires a checked stop", rolling)
        if rolling and self.natural_source_gear2:
            if isinstance(controller, L4RoadProfileDrive):
                retain_rolling_gear2(controller.power)
            elif isinstance(controller, L4DynamicOvertake):
                controller.driver.regime = "gear2"
                controller.upper_confirmed = True
            elif isinstance(controller, _ContinuousLaneChangeDrive):
                controller.rolling_power = RouteTwoRegimeDriver()
                retain_rolling_gear2(controller.rolling_power)
            elif isinstance(controller, _L4EmergencyStopDrive):
                controller.ctrl.lon.mode = "gear2"
        self.entry._rebase(task, st, position)
        self.evidence["entries"].append({"index": self.index + 1, "lane": lane, "rolling": rolling,
                                         "pose": self.entry._pose(st, msg)})
        self.refusal = None
        self.active = drive
        self.natural_since = self.natural_source_pose = None
        self.natural_source_gear2 = False
        self.final_hold_since = None
        if current.name in PARKING_NAMES or current.name in self.vertical_parking:
            task.parking_tasks[self.index] = controller
        if rolling:
            self.evidence["state"] = "rolling_entry_verified"
            return rolling_control(msg.main_vehicle, "Verified natural rolling handoff")
        return self._park(msg, st, "controller_armed", "New element verified; transfer with zero throttle")

    def _natural_entry(self, api, task, msg, st, now):
        raw = float(msg.scene_status.used_time)
        if self.natural_since is None:
            self.natural_since = now
            self.natural_budget = parked_handoff_budget(st.v)
            self.stop = ParkedWindow()
            self.evidence["natural_advances"].append({"to": self.index + 1, "sdk_pose": self.entry._pose(st, msg)})
            target = task.elements[self.index]
            self.entry.target_index = self.index
            self.entry.moved_route = self.entry._locate_route(task.sections, target)
        elapsed = now - self.natural_since
        rolling = (elapsed <= ROLLING_WINDOW_S and self.natural_source_pose is not None and rolling_feedback(msg, st)
                   and math.dist(self.natural_source_pose, (st.x, st.y)) <= .25 + (.20 + elapsed) * max(st.v, 0.))
        if rolling:
            readiness, reason = self.entry._entry_geometry(task, msg, st)
            if readiness is not None:
                action = self._activate(task, msg, st, now, readiness, rolling=True)
                if action is not None:
                    return action
            else:
                self._activation_refusal(msg, st, Refusal.ROUTE_UNVERIFIED, reason, rolling)
        control_reason = "Waiting for actual pose and a stable parked handoff after natural advance"
        self.stop.add(now, st, RouteEpochRecovery._park_feedback(msg, st), raw)
        if elapsed >= self.natural_budget:
            target = task.elements[self.index]
            if (self.stop.ready(.30, 5) and self.entry.moved_route is not None
                    and self.entry._distance_to_start(task, st, target) <= 3.0):
                return self._refuse_stationary_entry(task, msg, st, control_reason)
            return self._park(msg, st, "natural_entry_unverified", control_reason, failure=True)
        if not self.stop.ready(.30, 5):
            self.evidence["state"] = "waiting_for_natural_entry"
            clear = handoff_corridor_clear(task, msg, st, self.entry.moved_route, wait=rolling)
            return TaskOutput(pending_handoff_control(msg, st, coasting=rolling, clear=clear), note=control_reason)
        self.entry.target_index = self.index
        self.entry.moved_route = self.entry._locate_route(task.sections, task.elements[self.index])
        distance = self.entry._distance_to_start(task, st, task.elements[self.index])
        start_limit = self._natural_passing_entry_limit(task, msg, st) if 3.0 < distance <= 5.0 else 3.0
        if start_limit > 3.0:
            readiness, detail = self.entry._entry_geometry(task, msg, st, start_limit_m=start_limit)
        else:
            readiness, detail = self.entry._entry_geometry(task, msg, st)
        if readiness is not None:
            return self._activate(task, msg, st, now, readiness)
        route = self.entry.moved_route
        previous_pose = self.natural_source_pose
        target = task.elements[self.index]
        if route is not None and previous_pose is not None and self.stop.ready(1.0, 6) and raw >= 1.0:
            _, path, lo, hi = route
            projected = project_segment(path, st.x, st.y, lo, hi)
            position = st.x, st.y
            stayed_at_source = math.dist(position, previous_pose) <= .30
            wrong_route = projected is not None and math.dist(position, path.point_at(projected[0])) > 5.0
            far_from_spawn = task._distance(st.x, st.y, target.start_point) > 5.0
            if stayed_at_source and wrong_route and far_from_spawn and float(msg.scene_status.time_limit) > raw + 4:
                self.pending = _NaturalRetry(task, self.index, route, msg, st, now, self.scene_key)
                self.evidence["transitions"].append(self.pending.evidence)
                api.retry_level()
                return self._park(msg, st, "waiting_for_retry_evidence", "Observed persistent old pose after natural advance")
        return self._park(msg, st, "waiting_for_natural_entry", detail)

    def _natural_passing_entry_limit(self, task, msg, st):
        current = task.elements[self.index]
        if current.name != "复杂路况超车" or self.natural_source_pose is None or self.entry.moved_route is None:
            return 3.0
        _, path, lo, hi = self.entry.moved_route
        position = project_segment(path, st.x, st.y, lo, min(hi, lo + 6.0))
        if position is None or abs(position[1]) > .60 or math.dist(self.natural_source_pose, (st.x, st.y)) > 6.0:
            return 3.0
        x, y = self.natural_source_pose
        dx, dy = st.x - x, st.y - y
        yaw = position[2]
        if dx * math.cos(yaw) + dy * math.sin(yaw) <= 0. or abs(dy * math.cos(yaw) - dx * math.sin(yaw)) > .35:
            return 3.0
        car = msg.main_vehicle
        if not all(math.isfinite(v) and v > 0. for v in (car.length, car.width)):
            return 3.0
        guard = ForwardEnvelope(task.static, VehicleFootprint(car.length, car.width))
        lane = guard.lane_at(st)
        count = max(1, math.ceil(math.hypot(dx, dy) / .15))
        for progress in range(count + 1):
            t = progress / count
            sample = replace(st, x=x + t * dx, y=y + t * dy)
            if guard.lane_at(sample) != lane or not guard.legal_footprint(sample):
                return 3.0
        self.evidence.setdefault("natural_forward_passing_entry", {
            "distance_to_start_m": self.entry._distance_to_start(task, st, current), "lane": lane,
            "checked_from_xy": self.natural_source_pose, "parked_xy": [st.x, st.y],
        })
        return 5.0

    def step(self, api, task, msg, st, *, now, sdk_running):
        if not sdk_running or api.get_scene_static_data() is not task.static:
            return self._park(msg, st, "session_unavailable", "SDK stream or public map identity lost", failure=True)
        if self.pending is not None:
            return self._advance_pending(api, task, msg, st, now, sdk_running)
        if self.fatal is not None:
            self.stop.add(now, st, RouteEpochRecovery._park_feedback(msg, st), float(msg.scene_status.used_time))
            return self._park(msg, st, "safety_stop", self.fatal, failure=self.stop.ready(.20, 4))
        if self.refusal is not None:
            return self._request(api, task, msg, st, now, sdk_running)
        observed = task.observed_index
        if self.active is not None and observed == self.index + 1 and self.active.started:
            successor = task.elements[observed]
            if self.entry._matches(successor, msg.scene_status):
                self.natural_source_pose = self.active.last_position
                source = self.active.controller
                if isinstance(source, L4RoadProfileDrive):
                    self.natural_source_gear2 = source.power.gear2_confirmed
                elif isinstance(source, L4DynamicOvertake):
                    self.natural_source_gear2 = source.upper_confirmed
                elif isinstance(source, _ContinuousLaneChangeDrive):
                    self.natural_source_gear2 = source.rolling_power is not None
                self.active = None
                self.index = observed
        if observed != self.index or not self.entry._matches(task.elements[self.index], msg.scene_status):
            return self._park(msg, st, "identity_unverified", "Current element and public checkpoint do not match", failure=True)
        if self.active is None:
            return self._natural_entry(api, task, msg, st, now)
        action, refusal = self.active.step(msg, st, now)
        if isinstance(self.active.controller, L4DynamicOvertake):
            self.evidence["overtake"] = self.active.controller.maneuver_evidence()
        if refusal is not None:
            return self._refuse(msg, st, refusal, action.note)
        if action.failure:
            self.fatal = action.failure
            self.stop = ParkedWindow()
            return self._park(msg, st, "safety_stop", self.fatal)
        self.evidence["state"] = "holding_after_controller" if action.done else "executing_element"
        # Only the SDK may end the whole continuous scenario.
        return replace(action, done=False)


class _ContinuousLaneChangeDrive(TurnTask):
    """Use measured continuous torque after the stationary L4 handoff."""

    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        self.drive = ContinuousForwardDrive()
        self.rolling_power = None

    def step(self, msg, st, dt):
        out = super().step(msg, st, dt)
        car = msg.main_vehicle
        if self.rolling_power is None:
            out.vc.throttle, out.vc.brake = self.drive.step(st, car, dt, out.v_target)
        elif out.vc.brake == 0.:
            if st.v < 1.3 and out.v_target >= max(.35, st.v):
                out.vc.throttle = self.rolling_power.metered_restart(st, car, out.v_target, out.vc.steering, 0., dt)
            else:
                out.vc.throttle, out.vc.brake = self.rolling_power.step(
                    msg, st, st, car, out, upcoming_target=out.v_target, geometry=self.tools, dt=dt)
        return out


class _LaneChangeTraffic:
    def __init__(self, static, guard, start, end, end_lane, params):
        _, _, self.half_width, target, _ = next(lane for lane in guard.lanes if lane[:2] == end_lane)
        self.traffic = OvertakeTask(target, None, params, static=static)
        self.body = guard.body
        side = (end.y - start.y) * math.cos(start.yaw) - (end.x - start.x) * math.sin(start.yaw)
        self.left = side > 0

    def clear(self, msg, local):
        station, _, _ = _project(self.traffic.path, local.x, local.y)
        traffic = self.traffic._traffic(msg, station, local.sim_t)
        clear, _, _ = self.traffic._lane_conflicts(
            traffic, 0., local.v, self.body.length / 2, max(self.body.width / 2, self.half_width), 3.0)
        return clear


class _ElementDrive:
    def __init__(self, controller, guard, now, sim_t, raw, *, lane_change=None):
        self.controller, self.guard = controller, guard
        self.lane_change = lane_change
        self.drive_at = now
        self.last_clock, self.last_sim = raw, sim_t
        self.last_position = None
        self.last_motion = None
        self.position_timing = None
        self.tracking_stop = None
        self.since_progress = sim_t
        self.anchor = 0.0
        self.started = False
        self.completed = False
        self.posted_speed = DEFAULT_ROAD_LIMIT
        self.pose_timing_evidence = []
        self.stopped_for_geometry_since = None
        self.parking_wait_since = None
        self.parking_steering = 0.

    def arm_rolling(self, msg, st, now):
        car = msg.main_vehicle
        controller = self.controller
        self.posted_speed = road_limit(msg)
        if not rolling_feedback(msg, st) or st.v > self.posted_speed + MEASURED_SPEED_MARGIN:
            return False
        path = getattr(controller, "entry_stop_path", controller.path)
        guard = getattr(controller, "entry_guard", self.guard)
        station, error, heading = _project(path, st.x, st.y)
        heading = path.vehicle_heading_at(station) if hasattr(path, "vehicle_heading_at") else heading
        local = replace(st, s=station, e=error)
        if (abs(error) > .55 or abs(_angle_difference(st.yaw, heading)) > math.radians(12.)
                or _stop_conflict(guard, msg, local, path, max(.35, st.v),
                                  steering=car.steering if hasattr(path, "braking_curvature_at") else None) is not None
                or self.lane_change is not None and not self.lane_change.clear(msg, local)):
            return False
        controller.ctrl.lon.sync_to(st.v)
        if st.v >= .45:
            controller.ctrl.lon._launched = True
        if hasattr(controller, "pp2"):
            controller.pp2.prev_steer = car.steering
        if isinstance(controller, L4RoadProfileDrive):
            controller.last_steering = car.steering
            controller.launch_complete = st.v >= .45
        if isinstance(controller, L4DynamicOvertake):
            controller.tracker.prev_steer = controller.prev_steer = car.steering
            controller.launch_complete = st.v >= 2.9
        self.parking_steering = car.steering
        self.started = True
        self.last_position = (st.x, st.y)
        self.last_motion = st
        self.last_frame_wall = now
        return True

    def step(self, msg, st, now):
        car = msg.main_vehicle
        raw = float(msg.scene_status.used_time)
        dt = st.sim_t - self.last_sim
        pose = st.x, st.y
        previous_position = self.last_position
        if (not all(map(math.isfinite, (*pose, st.v, st.a, st.yaw, raw, dt))) or not 0 < dt <= .20
                or raw < self.last_clock):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Motion or frame continuity unverified"), None
        profile = isinstance(self.controller, L4RoadProfileDrive)
        wall_gap = now - self.last_frame_wall if self.last_position is not None else 0.
        timing_pending = self.position_timing is not None
        displacement = math.dist(pose, previous_position) if previous_position is not None else 0.
        if timing_pending or (.025 <= dt <= .14 and wall_gap <= .16 and st.v >= 3.0 and displacement > .25 + abs(st.v) * dt):
            hold = self._check_position_timing(msg, st, dt, wall_gap)
            if hold is not None:
                if hold.failure == "SDK position timing did not recover" and profile:
                    self.position_timing = None
                    path = self.controller.path
                    s, e, yaw = _project(path, *pose)
                    if hasattr(path, "vehicle_heading_at"):
                        yaw = path.vehicle_heading_at(s)
                    local = replace(st, s=s, e=e, d_goal=math.hypot(st.x - self.controller.goal.x, st.y - self.controller.goal.y))
                    if (abs(e) <= .45 and abs(_angle_difference(st.yaw, yaw)) <= math.radians(15)
                            and self.guard.legal_footprint(local)):
                        self._remember_motion(st, raw, now)
                        return TaskOutput(VehicleControl(gear=car.gear, brake=.06), note=hold.failure), None
                    return TaskOutput(VehicleControl(gear=car.gear, brake=.13), note=hold.failure), Refusal.ROUTE_UNVERIFIED
                if not hold.failure:
                    self._remember_motion(st, raw, now)
                return hold, None
        if displacement > .25 + abs(st.v) * dt:
            if not timing_pending:
                detail = f"Position increment {displacement:.3f} m exceeds SDK step budget, receive gap {wall_gap:.3f} s"
                if (profile and .16 < wall_gap <= 1.50 or .50 < wall_gap <= 1.50) and displacement <= .25 + abs(st.v) * wall_gap:
                    path = self.controller.path
                    s, e, yaw = _project(path, *pose)
                    if hasattr(path, "vehicle_heading_at"):
                        yaw = path.vehicle_heading_at(s)
                    local = replace(st, s=s, e=e, d_goal=math.hypot(st.x - self.controller.goal.x, st.y - self.controller.goal.y))
                    if (abs(e) <= .45 and abs(_angle_difference(st.yaw, yaw)) <= math.radians(15)
                            and self.guard.legal_footprint(local)):
                        self._remember_motion(st, raw, now)
                        return TaskOutput(VehicleControl(gear=car.gear, brake=.06), note=detail), None
                    return TaskOutput(VehicleControl(gear=car.gear, brake=.13), note=detail), Refusal.ROUTE_UNVERIFIED
                if .16 < wall_gap <= .50 and displacement <= .25 + abs(st.v) * wall_gap:
                    return TaskOutput(VehicleControl(gear=car.gear, brake=.13), note=detail), Refusal.ROUTE_UNVERIFIED
                if .0 < wall_gap <= .16 and displacement <= .25 + abs(st.v) * max(dt, wall_gap):
                    local = replace(st, s=self.controller.path.project(st.x, st.y)[0])
                    return self._tracking_recovery(msg, local, previous_position, detail)
                return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure=detail), None
        self._remember_motion(st, raw, now)
        path = self.controller.path
        s, e, yaw = _project(path, *pose)
        if hasattr(path, "vehicle_heading_at"):
            yaw = path.vehicle_heading_at(s)
        local = replace(st, s=s, e=e, d_goal=math.hypot(st.x - self.controller.goal.x, st.y - self.controller.goal.y))
        if (car.length, car.width) != (self.guard.body.length, self.guard.body.width):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Vehicle footprint changed after handoff"), None
        if self.completed:
            return TaskOutput(VehicleControl(gear=GearMode.PARKING), done=True, note="Hold for platform confirmation"), None
        self.posted_speed = road_limit(msg, self.posted_speed)
        if self.tracking_stop is not None or (st.v > self.posted_speed + MEASURED_SPEED_MARGIN):
            detail = f"Measured speed {st.v:.3f} m/s exceeded the published {self.posted_speed:.3f} m/s limit"
            return self._tracking_recovery(msg, local, previous_position, detail)
        if isinstance(self.controller, (ParallelPastTask, L1VerticalParkTask)):
            self.started = True
            entry = isinstance(self.controller, L4ParallelHandoff) and self.controller.entry_active
            if math.isfinite(msg.scene_status.time_limit) and raw >= msg.scene_status.time_limit - 7.0:
                return (TaskOutput(VehicleControl(gear=car.gear, brake=.13),
                                   note="Insufficient time for the remaining parking maneuver"),
                        Refusal.PARKING_FAILED)
            out = self.controller.step(msg, local, dt)
            self.completed = out.done
            if out.failure:
                return TaskOutput(out.vc, note=out.failure), Refusal.PARKING_FAILED
            maneuver = self.controller.maneuver
            if out.vc.gear == GearMode.DRIVE and maneuver.plan is None:
                if car.gear != GearMode.DRIVE:
                    return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06),
                                      note="Await Drive feedback for parking approach"), None
                if maneuver.marking is None and not entry:
                    return TaskOutput(out.vc, failure="Parking approach geometry is missing"), None
                approach = self.controller.entry_stop_path if entry else maneuver.marking.path
                safety_guard = self.controller.entry_guard if entry else self.guard
                station = approach.project(st.x, st.y)[0]
                conflict = safety_guard.first_stop_conflict(msg, replace(local, s=station), approach, max(st.v, .35))
                if conflict is not None:
                    maneuver.acceptance.setdefault("first_approach_conflict", {
                        **conflict, "sim_t": st.sim_t, "entry_transfer": entry,
                    })
                    control = VehicleControl(gear=car.gear, brake=.13, steering=self.parking_steering)
                    if (conflict["kind"] == "invalid_obstacle_geometry"
                            or (conflict.get("prediction_s") == 0.0 and conflict.get("clearance_m", 0.) < 0.)):
                        return TaskOutput(control, failure="Invalid geometry or measured contact in parking approach"), None
                    stationary = (abs(st.v) <= .10 and car.brake >= .03 and car.throttle <= .002
                                  and previous_position is not None and math.dist(previous_position, pose) < .015)
                    if self.stopped_for_geometry_since is None or not stationary:
                        self.stopped_for_geometry_since = st.sim_t
                    elif st.sim_t - self.stopped_for_geometry_since >= 4.:
                        return TaskOutput(control, note="Parked at a persistent parking approach conflict"), Refusal.PARKING_FAILED
                    return TaskOutput(control, note="Braking for a conflict in the parking approach"), None
                self.stopped_for_geometry_since = None
                if (entry and self.lane_change is not None and self.controller.approaching_receiving_lane(local)
                        and not self.lane_change.clear(msg, local)):
                    hold = TaskOutput(VehicleControl(gear=car.gear, brake=.06), note="Waiting for clear parking approach")
                    if self.parking_wait_since is None or abs(local.v) > .10:
                        self.parking_wait_since = local.sim_t
                    elif local.sim_t - self.parking_wait_since >= 16.0:
                        return hold, Refusal.PARKING_FAILED
                    return hold, None
                self.parking_wait_since = None
                if out.v_target > 0. and safety_guard.can_stop(
                        msg, replace(local, s=station), approach, max(st.v, .35),
                        reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2):
                    limit_cruise_overshoot(out, st, car, dt)
                self.parking_steering = out.vc.steering
            return out, None
        if not self.started and car.gear != GearMode.DRIVE:
            if now - self.drive_at >= 2.0:
                return TaskOutput(VehicleControl(gear=GearMode.PARKING), failure="Drive feedback missing"), None
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.06), note="Await Drive feedback"), None
        if not self.started and (abs(st.v) >= .06 or car.throttle > .002 or car.brake < .02):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Initial Drive feedback is not stationary"), None
        if isinstance(self.controller, L4DynamicOvertake):
            return self._passing_step(msg, local, dt, raw)
        cap = self.controller.ctrl.lon.v_cruise
        posted = read_speed_limit(msg)
        if posted is not None:
            self.posted_speed = min(self.posted_speed, posted)
            cap = min(cap, posted * self.controller.sp.speed_ratio)
            self.controller.ctrl.lon.v_cruise = cap
        if (isinstance(self.controller, L4RoadProfileDrive) and -.12 <= st.v < -.06 and car.brake >= .03
                and car.throttle <= .002 and previous_position is not None
                and math.dist(previous_position, pose) < .015):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.06), note="Verify stationary brake feedback"), None
        if st.v < -.06:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Unexpected reverse motion"), None
        if car.gear != GearMode.DRIVE and st.v >= .06:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Gear feedback changed while moving"), None
        if abs(e) > .75 or abs(_angle_difference(st.yaw, yaw)) > math.radians(12):
            detail = (f"Route tracking guard triggered at s={s:.2f}, v={st.v:.3f}, "
                      f"cross-track={e:.3f}, yaw error={math.degrees(_angle_difference(st.yaw, yaw)):.2f} deg")
            return self._tracking_recovery(msg, local, previous_position, detail)
        if not self.guard.legal_footprint(local):
            if (isinstance(self.guard, ForwardEnvelope) and self.guard.lane_at(local) is None
                    and self.guard._clear_lines(local, self.guard.line_car)):
                return self._tracking_recovery(msg, local, previous_position,
                                               "The measured footprint left the checked continuity corridor")
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Current footprint has no verified clearance"), None
        if s >= self.anchor + .35:
            self.anchor, self.since_progress = s, st.sim_t
        stalled = st.sim_t - self.since_progress > 14 and abs(st.v) < .06
        arc_steering = car.steering if profile and hasattr(path, "braking_curvature_at") else None
        conflict = _stop_conflict(self.guard, msg, local, path, max(st.v, .35), steering=arc_steering)
        if conflict is not None:
            steering = arc_steering if arc_steering is not None else self.controller.last_steering if profile and st.v > .06 else 0.
            if arc_steering is not None and wall_gap <= .12 and st.v > .06:
                steering = self.controller._steering(local, dt)
                self.controller.last_steering = steering
            control = VehicleControl(gear=car.gear, brake=.13, steering=steering)
            if (isinstance(self.controller, L4RoadProfileDrive) and conflict["kind"] == "published_footprint_clearance"
                    and abs(st.v) <= .10 and previous_position is not None and math.dist(previous_position, pose) < .02):
                if self.stopped_for_geometry_since is None:
                    self.stopped_for_geometry_since = st.sim_t
                elif st.sim_t - self.stopped_for_geometry_since >= 3.:
                    return TaskOutput(control, note="Stopped with persistent unverified forward corridor"), Refusal.ROUTE_UNVERIFIED
                control.brake = .06
            else:
                self.stopped_for_geometry_since = None
            # A moving conflict is not itself a settled failure or a skip trigger.
            return TaskOutput(control, note="Braking for a conflict in the stopping envelope"), None
        self.stopped_for_geometry_since = None
        change = self.lane_change
        if change is not None and not change.clear(msg, local):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13, left_blinker_on=change.left,
                                             right_blinker_on=not change.left),
                              note="Waiting for a clear receiving lane"), None
        if stalled:
            return TaskOutput(VehicleControl(gear=GearMode.PARKING), note="No progress in a bounded guarded attempt"), Refusal.STALLED
        self.started = True
        out = self.controller.step(msg, local, dt)
        if (not profile and isinstance(self.guard, ForwardEnvelope)
                and st.v > cap + .1 and out.v_target > 0. and out.gap is None and self.guard.can_stop(
                    msg, local, path, st.v, reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2)):
            limit_cruise_overshoot(out, st, car, dt)
        if change is not None:
            out.vc.left_blinker_on = change.left
            out.vc.right_blinker_on = not change.left
        if out.vc.throttle > 0 and car.gear != GearMode.DRIVE:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Drive feedback missing under power"), None
        if out.vc.gear == GearMode.PARKING and abs(st.v) >= .06:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), note="Brake before requesting Park"), None
        self.completed = out.done
        return out, None

    def _remember_motion(self, st, raw, now):
        self.last_clock, self.last_sim = raw, st.sim_t
        self.last_position, self.last_motion = (st.x, st.y), st
        self.last_frame_wall = now

    def _tracking_recovery(self, msg, local, previous_position, detail):
        car = msg.main_vehicle
        path = getattr(self.controller, "entry_stop_path", self.controller.path)
        guard = getattr(self.controller, "entry_guard", self.guard)
        local = replace(local, s=path.project(local.x, local.y)[0])
        if self.tracking_stop is None:
            steer = car.steering if math.isfinite(car.steering) and abs(car.steering) <= 1. else 0.
            self.tracking_stop = detail, steer
        detail, steer = self.tracking_stop
        forecast_steer = steer if hasattr(path, "braking_curvature_at") else None
        clear = isinstance(guard, ForwardEnvelope) and guard.can_stop(
            msg, local, path, max(0., local.v), steering=forecast_steer,
            reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2)
        control = VehicleControl(gear=car.gear, brake=comfortable_brake(local, car, 0., 1. / 30) if clear else .13,
                                 steering=steer)
        if abs(local.v) >= .06 or previous_position is None or math.dist(previous_position, (local.x, local.y)) >= .015:
            return TaskOutput(control, note=detail), None
        if guard.legal_footprint(local) and guard.first_stop_conflict(msg, local, path, 0.) is None:
            return TaskOutput(control, note=detail), Refusal.ROUTE_UNVERIFIED
        return TaskOutput(control, failure=f"{detail}; stopped footprint or obstacle clearance unverified"), None

    def _check_position_timing(self, msg, st, dt, wall_gap=0., *, timing_allowance=None):
        """A late pose may be paired with the very next SDK timestamp once geometry is checked."""
        last = self.last_motion
        delta = st.x - last.x, st.y - last.y
        timing_slack = .055 if isinstance(self.controller, L4DynamicOvertake) else .038
        window = wall_gap if timing_allowance is None else timing_allowance
        forward = bounded_forward_increment(last, st, dt, window, slack=timing_slack)
        if forward is None or msg.main_vehicle.gear != GearMode.DRIVE:
            return None if self.position_timing is None else TaskOutput(
                VehicleControl(gear=msg.main_vehicle.gear, brake=.13), failure="SDK position timing did not recover")

        # Check the traversed interval and both live stopping rollouts before retaining steering.
        samples = math.ceil(math.hypot(*delta) / .14)
        rotation = _angle_difference(st.yaw, last.yaw)
        for i in range(1, samples + 1):
            weight = i / samples
            envelope = replace(last, x=last.x + weight * delta[0], y=last.y + weight * delta[1],
                               yaw=last.yaw + weight * rotation)
            if not self.guard.legal_footprint(envelope):
                return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13),
                                  failure="Footprint between the two SDK poses is unverified")
        path = getattr(self.controller, "entry_stop_path", self.controller.path)
        guard = getattr(self.controller, "entry_guard", self.guard)
        local = replace(st, s=path.project(st.x, st.y)[0])
        car = msg.main_vehicle
        arc_steering = car.steering if hasattr(path, "braking_curvature_at") else None
        conflict = _stop_conflict(guard, msg, local, path, st.v, steering=arc_steering)
        if conflict is not None:
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13),
                              failure="Stopping corridor unverified during an SDK position timing gap")
        if isinstance(self.controller, L4RoadProfileDrive):
            timing = self.controller.profile.evidence.setdefault("sdk_pose_timing", [])
            steering = self.controller.last_steering
        elif isinstance(self.controller, L4DynamicOvertake):
            timing = self.controller.pose_timing_evidence
            steering = self.controller.prev_steer
        else:
            timing = self.pose_timing_evidence
            steering = car.steering
        if self.position_timing is None:
            self.position_timing = MotionClockPair(st, forward, dt, last.v, wall_gap)
            timing.append(self.position_timing.prior)
        elif self.position_timing.add(st, forward, dt, last.v):
            self.position_timing = None
            return None
        elif self.position_timing.expired(st):
            return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.13, steering=arc_steering or steering),
                              failure="SDK position timing did not recover")
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.045,
                                         steering=arc_steering if arc_steering is not None else steering),
                          note="Hold torque until the SDK pose and time agree")

    def _passing_step(self, msg, st, dt, raw):
        car = msg.main_vehicle
        controller = self.controller
        if car.gear != GearMode.DRIVE and abs(st.v) >= .065:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Gear feedback changed while passing"), None

        self.started = True
        remaining = float(msg.scene_status.time_limit) - raw
        stopping_time = max(0., st.v) / 1.2
        if not controller.halt_reason and remaining <= 6.5 + stopping_time and not controller._goal_on_home_lane:
            out = controller._hold(msg, st, "insufficient_time_to_finish_passing")
        else:
            out = controller.step(msg, st, dt)
        if (controller.phase == "home" and controller.route is None and not out.failure
                and out.v_target > 0. and st.v > out.v_target + .1):
            path = controller.entry_stop_path
            local = replace(st, s=path.project(st.x, st.y)[0])
            if controller.entry_guard.can_stop(msg, local, path, st.v, steering=car.steering,
                                               reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2):
                limit_cruise_overshoot(out, st, car, dt)
        if out.failure == "awaiting_platform_after_goal" and controller._goal_on_home_lane:
            self.completed = True
            return replace(out, failure="", done=True), None
        if out.failure in {"no_return_before_checkpoint", "insufficient_time_to_finish_passing",
                           "lost_pass_target", "unrecovered_sdk_backlog"} or out.failure.startswith("braking_sweep_"):
            return replace(out, failure=""), Refusal.ROUTE_UNVERIFIED
        return out, None
