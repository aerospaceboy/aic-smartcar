"""Opt-in L1 handoff to the existing stationary vertical-parking trial."""

import math

from metacar import ObstacleType

from . import params
from .parking_maneuver import CheckedLeadParking, obstacle_shapes
from .parking_parallel import ParallelRoad
from .parking_plan import VehicleFootprint, to_local
from .path_tools import PathTools
from .tasks import MarkingPastParkTask, ParkTask


_PARKED_VEHICLES = {ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS, ObstacleType.SPECIAL_VEHICLE}


class _L1CheckedLead(CheckedLeadParking):
    def __init__(self, checkpoint):
        super().__init__()
        self.checkpoint = checkpoint
        self.frame_slot_count = 0
        self.frame_neighbor_count = 0

    def step(self, msg, st, dt, goal):
        if self.plan is None:
            # The stationary frame must publish the slot again before planning.
            self.slot = None
            nearby = [obj for obj in msg.obstacles if obj.length > 0 and obj.width > 0]
            self.frame_slot_count = sum(
                obj.type == ObstacleType.PARKING_SLOT and math.hypot(obj.pos_x - goal.x, obj.pos_y - goal.y) < 1.0
                for obj in nearby)
            self.frame_neighbor_count = sum(
                obj.type in _PARKED_VEHICLES and math.hypot(obj.pos_x - goal.x, obj.pos_y - goal.y) < 12.0 and
                math.hypot(obj.pos_x - st.x, obj.pos_y - st.y) < 24.0
                for obj in nearby)
        output = super().step(msg, st, dt, goal)
        if self.failure:
            self.record_rejection(msg, st, self.failure)
        return output

    def record_rejection(self, msg, st, reason):
        if "rejection_geometry" in self.acceptance:
            return
        pose = st.x, st.y, st.yaw
        car = msg.main_vehicle
        slots = []
        for obj in msg.obstacles:
            if obj.type != ObstacleType.PARKING_SLOT or min(obj.length, obj.width) <= 0:
                continue
            distance = math.hypot(obj.pos_x - self.checkpoint.x, obj.pos_y - self.checkpoint.y)
            if distance < 12.0:
                corners = VehicleFootprint(obj.length, obj.width).corners(
                    obj.pos_x, obj.pos_y, -math.radians(obj.ori_z))
                slots.append({"checkpoint_distance_m": round(distance, 3), "corners": corners})
        self.acceptance["rejection_geometry"] = {
            "reason": reason, "t_s": round(st.sim_t, 3), "center_xy_yaw": pose,
            "speed_mps": round(abs(st.v), 3), "gear_feedback": car.gear.name,
            "body_length_m": car.length or params.VEH_LEN, "body_width_m": car.width or params.VEH_W,
            "slot_candidates": slots, "obstacle_corners": obstacle_shapes(msg, pose),
        }

    def _stage_trigger(self, pose, target, distance, staging_lead):
        if self.marking is None:
            distance_to_checkpoint = math.hypot(pose[0] - self.checkpoint.x, pose[1] - self.checkpoint.y)
            remaining = max(0.0, distance_to_checkpoint - staging_lead)
            return remaining <= 10.0, {"unbound_predicted_stop_distance_m": round(remaining, 3)}
        return super()._stage_trigger(pose, target, distance, staging_lead)

    def _planning_site_error(self, pose, target, distance):
        self.stationary.update(frame_slot_candidates=self.frame_slot_count,
                               frame_neighbor_footprints=self.frame_neighbor_count)
        if self.marking is None:
            return "停稳前未核验同向车道及硬质标线，保持停车"
        if self.frame_slot_count != 1 or self.frame_neighbor_count == 0:
            return "驻车帧缺少唯一匹配的 SDK 车位或邻车几何，保持停车"
        return super()._planning_site_error(pose, target, distance)


class L1VerticalParkTask(MarkingPastParkTask):
    def __init__(self, path, goal, sp, *, static, active_element, slow_approach=False):
        super().__init__(path, goal, sp, static=static, active_element=active_element, stop_past_m=4.5)
        self.maneuver = _L1CheckedLead(goal)
        self.next_bind_at = 0.0
        self.slow_approach = slow_approach
        self.approach_halfway_m = None

    def _set_slow_speed(self, msg, st):
        if self.approach_halfway_m is None:
            self.approach_halfway_m = st.d_goal / 2.0
        car = msg.main_vehicle
        body = VehicleFootprint(car.length or params.VEH_LEN, car.width or params.VEH_W)
        pose = st.x, st.y, st.yaw
        obstacles = obstacle_shapes(msg, pose)
        # Preview the clearance while the shared longitudinal controller slows.
        ahead = (st.x + 1.5 * math.cos(st.yaw), st.y + 1.5 * math.sin(st.yaw), st.yaw)
        current = min((body.aabb_overlap(to_local(pose, obj)) for obj in obstacles), default=math.inf)
        predicted = min((body.aabb_overlap(to_local(ahead, obj)) for obj in obstacles), default=math.inf)
        maneuver = self.maneuver
        base_target = 1.8 if st.d_goal > self.approach_halfway_m else 1.1
        # Invert the existing stop-distance envelope, budgeting 0.30 m more
        # than the unchanged running brake trigger. This caps only the target.
        available = max(0.0, min(current, predicted) - 1.25 - 0.30)
        delay, decel = maneuver.feedback_delay_s, maneuver.braking_decel
        envelope_speed = decel * (math.sqrt(delay**2 + 2.0 * available / decel) - delay)
        target = min(base_target, max(0.45, envelope_speed))
        self.ctrl.lon.v_cruise = target

        profile = self.acceptance.setdefault("approach_speed_profile", {
            "halfway_distance_m": round(self.approach_halfway_m, 3), "clearance_by_distance_band": {},
        })
        samples = profile["clearance_by_distance_band"]
        band = str(max(0, int(st.d_goal // 10)) * 10)
        previous = samples.get(band, {}).get("current_clearance_m")
        if band not in samples or (math.isfinite(current) and (previous is None or current < previous)):
            samples[band] = {
                "t_s": round(st.sim_t, 3), "checkpoint_distance_m": round(st.d_goal, 3),
                "speed_mps": round(abs(st.v), 3), "target_cap_mps": round(target, 3),
                "current_clearance_m": round(current, 3) if math.isfinite(current) else None,
                "preview_clearance_m": round(predicted, 3) if math.isfinite(predicted) else None,
                "brake_trigger_clearance_m": round(1.25 + delay * abs(st.v) + st.v**2 / (2 * decel), 3),
            }

    def step(self, msg, st, dt):
        if self.slow_approach and self.maneuver.stationary is None:
            self._set_slow_speed(msg, st)
        if self.maneuver.marking is not None:
            return self._marked_step(msg, st, dt)
        if not self.maneuver.failure and st.d_goal <= 20.0 and st.sim_t >= self.next_bind_at:
            self.next_bind_at = st.sim_t + 0.20
            car = msg.main_vehicle
            body = VehicleFootprint(car.length or params.VEH_LEN, car.width or params.VEH_W)
            pose = st.x, st.y, st.yaw
            evidence = self.acceptance.setdefault("continuous_marking_handoff", {})
            try:
                marking = ParallelRoad.bind(self.static, pose, self.goal, body)
                self._configure_marking(marking)
            except ValueError as exc:
                evidence["last_refusal"] = {"t_s": round(st.sim_t, 3), "pose": pose, "reason": str(exc)}
            else:
                evidence["accepted"] = {"t_s": round(st.sim_t, 3), "pose": pose, "speed_mps": st.v}
                self.maneuver.marking = marking
                self.acceptance["marking_audit"] = marking.evidence
                self.lane_tools = PathTools(marking.path, smooth_window=self.sp.smooth_window)
                self.lane_goal_s = marking.path.project(self.goal.x, self.goal.y)[0]
                self.approach_moving = st.v >= 0.35
                return self._marked_step(msg, st, dt)
        # Reuse the published route approach and the stationary obstacle stop;
        # the parking planner stays gated until the hard-boundary handoff.
        return ParkTask.step(self, msg, st, dt)

    def _marked_step(self, msg, st, dt):
        output = super().step(msg, st, dt)
        if output.failure:
            self.maneuver.record_rejection(msg, st, output.failure)
        return output
