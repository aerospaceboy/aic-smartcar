"""Opt-in L1 handoff to the existing stationary vertical-parking trial."""

import math

from metacar import ObstacleType

from . import params
from .parking_maneuver import CheckedLeadParking
from .parking_parallel import ParallelRoad
from .parking_plan import VehicleFootprint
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
        return super().step(msg, st, dt, goal)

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
    def __init__(self, path, goal, sp, *, static, active_element):
        super().__init__(path, goal, sp, static=static, active_element=active_element, stop_past_m=4.5)
        self.maneuver = _L1CheckedLead(goal)
        self.next_bind_at = 0.0

    def step(self, msg, st, dt):
        if self.maneuver.marking is not None:
            return super().step(msg, st, dt)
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
                return super().step(msg, st, dt)
        # Reuse the published route approach and the stationary obstacle stop;
        # the parking planner stays gated until the hard-boundary handoff.
        return ParkTask.step(self, msg, st, dt)
