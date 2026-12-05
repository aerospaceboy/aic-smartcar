"""Record fresh L2 parking inputs and the actual obstacle that triggered a stop."""

import math
import time

from metacar import ObstacleType

from . import params
from .parking_maneuver import NON_SOLID, StationaryParkingManeuver, observed_slot
from .parking_plan import VehicleFootprint, to_local
from .tasks import AuditedParkTask


_VEHICLE_NAMES = {vehicle.name for vehicle in (
    ObstacleType.CAR, ObstacleType.TRUCK, ObstacleType.BUS, ObstacleType.SPECIAL_VEHICLE,
)}


class L2FreshParkingManeuver(StationaryParkingManeuver):
    stop_target_m = 16.0
    observation_s = 1.2
    observation_wall_min_s = .3
    observation_wall_max_s = 3.0

    def __init__(self, checkpoint):
        super().__init__()
        self.checkpoint = checkpoint
        self.window_start = None
        self.trigger_track = None
        self.planning_frame = None

    @staticmethod
    def _object_position(obj):
        return obj.pos_x, obj.pos_y

    @staticmethod
    def _body(obj):
        return VehicleFootprint(obj.length, obj.width).corners(obj.pos_x, obj.pos_y, -math.radians(obj.ori_z))

    def _track_trigger(self, msg, st):
        if self.trigger_track is None:
            return None
        actor = self.trigger_track
        span = max(0.0, st.sim_t - actor["last_t_s"])
        candidates = [obj for obj in msg.obstacles if obj.id == actor["id"] and obj.type.name == actor["type"]
                      and math.dist(self._object_position(obj), actor["last_xy_m"]) <= 1.0 + 18.0 * span]
        if len(candidates) != 1:
            status = "ambiguous_id_or_position" if candidates else "not_uniquely_reported"
            return {"id": actor["id"], "type": actor["type"], "status": status}
        obj, = candidates
        xy = self._object_position(obj)
        displacement = math.dist(actor["initial_xy_m"], xy)
        measured_speed = math.dist(actor["last_xy_m"], xy) / span if span >= .05 else None
        actor.update(last_xy_m=xy, last_t_s=st.sim_t)
        relative = math.dist(xy, (st.x, st.y))
        return {"id": obj.id, "type": obj.type.name,
                "status": "local" if relative < 24.0 else "reported_beyond_local_filter",
                "xy_m": xy, "distance_to_ego_m": round(relative, 3), "displacement_m": round(displacement, 3),
                "measured_speed_mps": round(measured_speed, 3) if measured_speed is not None else None}

    def _sample(self, msg, st):
        car = msg.main_vehicle
        pose = st.x, st.y, st.yaw
        body = VehicleFootprint(car.length or params.VEH_LEN, car.width or params.VEH_W)
        observed = []
        for obj in msg.obstacles:
            if (obj.type in NON_SOLID or min(obj.length, obj.width) <= 0 or
                    math.dist(self._object_position(obj), pose[:2]) >= 24.0):
                continue
            corners = self._body(obj)
            observed.append({"id": obj.id, "type": obj.type.name, "xy_m": self._object_position(obj),
                             "reported_velocity_xy_mps": [obj.vel_x, obj.vel_y], "corners": corners,
                             "clearance_m": body.aabb_overlap(to_local(pose, corners))})
        observed.sort(key=lambda item: item["clearance_m"])
        gx, gy = self.checkpoint.x, self.checkpoint.y
        slot_count = sum(obj.type == ObstacleType.PARKING_SLOT and min(obj.length, obj.width) > 0 and
                         math.dist(self._object_position(obj), (gx, gy)) <= 1.0 for obj in msg.obstacles)
        slot = observed_slot(msg, self.checkpoint) if slot_count == 1 else None
        neighbor_count = sum(obj["type"] in _VEHICLE_NAMES and math.dist(obj["xy_m"], (gx, gy)) < 12.0
                             for obj in observed)
        return {"t_s": round(st.sim_t, 3), "ego_xy_yaw": pose, "speed_mps": round(abs(st.v), 3),
                "gear_feedback": car.gear.name, "brake_feedback": round(car.brake, 3),
                "throttle_feedback": round(car.throttle, 3), "matching_slot_count": slot_count,
                "fresh_slot_corners": slot.slot_corners() if slot else None,
                "near_slot_vehicle_count": neighbor_count, "local_obstacle_count": len(observed),
                "empty_area_coverage_verified": False, "nearest_local_obstacles": observed[:12],
                "trigger_track": self._track_trigger(msg, st)}

    def step(self, msg, st, dt, goal):
        if self.plan is not None or self.failure:
            return super().step(msg, st, dt, goal)
        self.slot = None  # A stationary search requires a slot from its current message.
        starting = self.stationary is None
        output = super().step(msg, st, dt, goal)
        if starting and self.stationary is not None:
            sample = self._sample(msg, st)
            speed = abs(st.v)
            threshold = 1.25 + self.feedback_delay_s * speed + speed**2 / (2.0 * self.braking_decel)
            lead = self.staging_delay_s * speed + speed**2 / (2.0 * self.staging_decel)
            target = self.slot or goal
            distance = math.hypot(st.x - target.x, st.y - target.y)
            stage_now, _ = self._stage_trigger(sample["ego_xy_yaw"], target, distance, lead)
            ordered = sample["nearest_local_obstacles"]
            obstacle_gate = bool(ordered and ordered[0]["clearance_m"] <= threshold)
            self.stationary["brake_trigger_geometry"] = {
                **sample, "staging_window_active": stage_now, "obstacle_envelope_active": obstacle_gate,
                "obstacle_envelope_m": round(threshold, 3),
                "closest_obstacles_within_0_05m": [obj for obj in ordered
                                                    if obj["clearance_m"] <= ordered[0]["clearance_m"] + .05],
            }
            closest = self.stationary["brake_trigger_geometry"]["closest_obstacles_within_0_05m"]
            if obstacle_gate and len(closest) == 1:
                first, = closest
                self.trigger_track = {"id": first["id"], "type": first["type"],
                                      "initial_xy_m": first["xy_m"], "last_xy_m": first["xy_m"], "last_t_s": st.sim_t}
        if (self.stationary is not None and "first_brake_feedback" in self.stationary and
                "first_brake_feedback_geometry" not in self.stationary):
            self.stationary["first_brake_feedback_geometry"] = self._sample(msg, st)
        if self.window_start is not None and self.parked_for == 0:
            # Keep the earlier observations, but do not qualify a moving window for planning.
            self.stationary["observation_window_interrupted"] = True
        return output

    def _pause_before_search(self, msg, st):
        now = time.monotonic()
        if self.window_start is None:
            self.window_start = st.sim_t, now
        sim_start, wall_start = self.window_start
        sim_dt, wall_dt = st.sim_t - sim_start, now - wall_start
        complete = sim_dt >= self.observation_s and wall_dt >= self.observation_wall_min_s
        held = self.stationary.setdefault("parked_obstacle_samples", [])
        if (not held or st.sim_t - held[-1]["t_s"] >= .20) and len(held) < 8:
            held.append(self._sample(msg, st))
        if not complete and wall_dt < self.observation_wall_max_s:
            return True
        self.stationary["obstacle_window"] = {"elapsed_sim_s": round(sim_dt, 3), "elapsed_wall_s": round(wall_dt, 3),
                                               "complete": complete and not self.stationary.get("observation_window_interrupted")}
        self.planning_frame = self._sample(msg, st)
        self.stationary["planning_frame_geometry"] = self.planning_frame
        return False

    def _planning_site_error(self, pose, target, distance):
        frame = self.planning_frame
        if not self.stationary["obstacle_window"]["complete"]:
            return "驻车观测窗口未完整验证，保持P挡"
        if frame["matching_slot_count"] != 1:
            return "当前SDK帧没有唯一匹配的平行车位，保持P挡"
        if not frame["near_slot_vehicle_count"] and not frame["empty_area_coverage_verified"]:
            return "当前无邻车且缺少公开的扫掠区域空场覆盖证据，保持P挡"
        return None


class L2FreshParkingTask(AuditedParkTask):
    def __init__(self, path, goal, sp):
        super().__init__(path, goal, sp)
        self.maneuver = L2FreshParkingManeuver(goal)
