"""Training adapter from the geometric parking planner to SDK controls."""

from __future__ import annotations

import math
import time

from metacar import GearMode, ObstacleType, VehicleControl

from . import params
from .parking_plan import GeometricPlanner, Slot, VehicleFootprint, iter_poses, to_local, wrap


NON_SOLID = {
    ObstacleType.PARKING_SLOT, ObstacleType.ROAD_MARK, ObstacleType.TRAFFIC_SIGN,
    ObstacleType.TRAFFIC_LIGHT, ObstacleType.SPEED_LIMIT_SIGN,
}


def observed_slot(msg, goal):
    slots = [o for o in msg.obstacles if o.type == ObstacleType.PARKING_SLOT and
             o.length > 0 and o.width > 0]
    if not slots:
        return None
    x, y = (goal.x, goal.y) if goal is not None else (msg.pose_gnss.pos_x, msg.pose_gnss.pos_y)
    o = min(slots, key=lambda o: math.hypot(o.pos_x - x, o.pos_y - y))
    return Slot(o.pos_x, o.pos_y, -math.radians(o.ori_z), o.length, o.width)


def obstacle_shapes(msg, pose):
    return [VehicleFootprint(o.length, o.width).corners(o.pos_x, o.pos_y, -math.radians(o.ori_z))
            for o in msg.obstacles if o.type not in NON_SOLID and o.length > 0 and o.width > 0
            and math.hypot(o.pos_x - pose[0], o.pos_y - pose[1]) < 24.0]


def slot_margin(slot, footprint, pose):
    vertices = to_local((slot.x, slot.y, slot.psi), footprint.corners(*pose))
    return min(min(slot.length / 2 - abs(x), slot.width / 2 - abs(y)) for x, y in vertices)


def _axle_pose(pose, offset):
    x, y, yaw = pose
    return x - offset * math.cos(yaw), y - offset * math.sin(yaw), yaw


class AxleFootprint(VehicleFootprint):
    """The planner follows the effective rear reference while checking the full body."""

    def __init__(self, footprint, offset):
        super().__init__(footprint.length, footprint.width, footprint.wheelbase)
        self.offset = offset

    def corners(self, x, y, yaw):
        return super().corners(x + self.offset * math.cos(yaw),
                               y + self.offset * math.sin(yaw), yaw)

    def aabb_overlap(self, other_corners):
        return super().aabb_overlap([(x - self.offset, y) for x, y in other_corners])


class ParkingManeuver:
    # Candidates use a 4.0 m radius floor. The response mapping is local to
    # low-speed parking and leaves the frozen road controller untouched.
    min_radius = 4.0
    axle_offset = 1.45  # local effective offset estimated from four R steering captures
    hold_sec = 5.0
    gear_ack_wall_guard = False
    tracking_deviation_guard = False

    def __init__(self, audit_variant=False, slope_trial=False):
        self.audit_variant = audit_variant or slope_trial
        self.slope_trial = slope_trial
        self.requested_gear = None
        self.gear_wait = 0.0
        self.gear_wait_started = None
        self.slope_boost_s = 0.0
        self.slope_cusp = None
        self.planner = GeometricPlanner(min_clearance=0.12)
        self.slot = None
        self.plan = None
        self.samples = []
        self.index = 0
        self.hold = 0.0
        self.settle = 0.0
        self.blocked = 0.0
        self.next_attempt = 0.0
        self.note = ""
        self.plan_reason = ""
        self.failure = ""
        self.marking = None
        self.marking_stopped = False
        self.acceptance = {}
        self.min_clearance = None
        self.endpoint = None
        self.corrections = 0

    def _parallel_plan(self, pose):
        slot = self.slot
        yaw = slot.psi if abs(wrap(slot.psi - pose[2])) <= math.pi / 2 else wrap(slot.psi + math.pi)
        x, y, _ = _axle_pose((slot.x, slot.y, yaw), self.axle_offset)
        virtual_slot = Slot(x, y, slot.psi, slot.length, slot.width)
        return self.planner.plan_parallel(pose, virtual_slot, self.min_radius, allow_lead_in=True)

    def _choose_plan(self, center, obstacles, footprint):
        pose = _axle_pose(center, self.axle_offset)
        axle_body = AxleFootprint(footprint, self.axle_offset)
        slot = self.slot
        pre_center = self.planner.pre_align_pose(slot, center)
        pre = _axle_pose(pre_center, self.axle_offset)
        target = _axle_pose((slot.x, slot.y, pre[2]), self.axle_offset)
        # Check both orientations. The direct candidate can also finish by
        # driving forward into a slot whose entry geometry allows it.
        direct = [self.planner.plan_two_arc(pose, _axle_pose((slot.x, slot.y, yaw), self.axle_offset), self.min_radius)
                  for yaw in (target[2], wrap(target[2] + math.pi))]
        pre_path = self.planner.plan_two_arc(pose, pre, self.min_radius)
        separate = (self._parallel_plan(pre) if self.planner.slot_kind(slot, center[2]) == "parallel"
                    else self.planner.plan_two_arc(pre, target, self.min_radius))
        parallel = self._parallel_plan(pose)
        candidates = [("pre-align", pre_path + separate if pre_path and separate else None),
                      ("parallel", parallel), ("direct", direct[0]), ("direct", direct[1])]
        if self.audit_variant:
            self.acceptance["last_planning_geometry"] = {
                "center_xy_yaw": center, "body_length_m": footprint.length,
                "body_width_m": footprint.width, "slot_corners": slot.slot_corners(),
                "obstacle_corners": obstacles,
            }
            # Bound unseen intersample movement of the farthest corner on
            # the rear-reference model without changing the body footprint.
            radius = math.hypot(footprint.length / 2 + self.axle_offset, footprint.width / 2)
            swept = GeometricPlanner(min_clearance=0.12 + 0.03 * (1 + radius / self.min_radius))
            stationary = self.acceptance.get("stationary_search")

            def accepted(segments):
                if (sum(s.arc_len for s in segments) > 33.0 or
                        (self.marking is not None and not self.marking.path_safe(segments, axle_body))):
                    return False
                clear, evidence = swept.path_collision_free(segments, obstacles, axle_body, step=0.06)
                if stationary is not None:
                    stationary["sweep_checks"] += 1
                    if not clear:
                        stationary.setdefault("first_sweep_rejection", evidence)
                return clear

            candidates = [(label, path) for label, path in candidates if path and accepted(path)]
            if not candidates and hasattr(self, "checked_adjustment"):
                adjustment = self.checked_adjustment(pose, footprint, accepted)
                if adjustment and accepted(adjustment):
                    candidates.append(("parallel-with-forward-adjustment", adjustment))
            if not candidates:
                for yaw in (target[2], wrap(target[2] + math.pi)):
                    endpoint = _axle_pose((slot.x, slot.y, yaw), self.axle_offset)
                    candidates.extend(("checked-arc-family", plan) for plan in
                                      self.planner.feasible_arcs(pose, endpoint, self.min_radius, accepted))
            if not candidates:
                self.plan_reason = self.note = "no checked arc family with reserved swept-body clearance"
                if self.marking is not None:
                    self.plan_reason = self.note = "无弧族同时满足车身标线和邻车净空"
        viable = []
        last_reason = self.plan_reason or "no nearby bounded-radius solution"
        for label, path in candidates:
            if not path or sum(s.arc_len for s in path) > 36.0:
                continue
            # Only reject occupied geometry that actually crosses a swept
            # footprint, including intermediate gear changes.
            ok, reason = self.planner.path_collision_free(path, obstacles, axle_body, step=0.15)
            last_reason = reason
            if ok and slot_margin(slot, axle_body, path[-1].end_pose) >= 0.025:
                length = sum(s.arc_len for s in path)
                viable.append((length + (0.0 if label == "pre-align" else 3.0), label, path))
        if not viable:
            self.plan_reason = last_reason
            self.note = last_reason
            return False
        _, label, self.plan = min(viable, key=lambda item: item[0])
        self.plan_reason = label
        self.failure = ""
        self.endpoint = self.plan[-1].end_pose
        self._sample_plan()
        self.acceptance["plan"] = label
        self.acceptance["pre_align"] = [round(x, 3) for x in pre_center]
        self.acceptance["tracking_axle_offset_m"] = self.axle_offset
        self.acceptance["segments"] = [
            {"gear": s.gear, "radius_m": None if math.isinf(s.radius) else round(s.radius, 3),
             "length_m": round(s.arc_len, 3), "curvature_per_m": s.curvature,
             "start_pose": s.start_pose, "end_pose": s.end_pose} for s in self.plan
        ]
        return True

    def _sample_plan(self):
        self.samples = [[] for _ in self.plan]
        for i, s, pose in iter_poses(self.plan, step=0.06):
            self.samples[i].append((s, pose))

    def _correct(self, pose, obstacles, footprint):
        """Replan from the measured pose at a stopped segment endpoint."""
        if self.corrections >= 2:
            return False
        candidates = [
            self._parallel_plan(pose),
            self.planner.plan_two_arc(pose, self.endpoint, self.min_radius),
        ]
        paths = []
        axle_body = AxleFootprint(footprint, self.axle_offset)
        for path in candidates:
            if not path:
                continue
            length = sum(segment.arc_len for segment in path)
            if (length <= 16 and (self.marking is None or self.marking.path_safe(path, axle_body)) and
                    self.planner.path_collision_free(path, obstacles, axle_body, step=0.12)[0]):
                paths.append((length, path))
        if not paths:
            return False
        _, correction = min(paths, key=lambda item: item[0])
        self.plan[self.index + 1:] = correction
        self._sample_plan()
        self.index += 1
        self.corrections += 1
        self.acceptance.setdefault("corrections", []).append({
            "from": [round(value, 3) for value in pose],
            "segments": [{"gear": s.gear, "length_m": round(s.arc_len, 3),
                          "radius_m": None if math.isinf(s.radius) else round(s.radius, 3)}
                         for s in correction],
        })
        return True

    def _measure(self, st, footprint, pose, clearance):
        position = math.hypot(self.slot.x - st.x, self.slot.y - st.y)
        heading = abs(wrap(st.yaw - self.slot.psi))
        heading = min(heading, math.pi - heading)
        margin = slot_margin(self.slot, footprint, pose)
        if math.isfinite(clearance):
            self.min_clearance = clearance if self.min_clearance is None else min(self.min_clearance, clearance)
        self.acceptance.update(position_error_m=round(position, 3),
                               heading_error_deg=round(math.degrees(heading), 2),
                               footprint_margin_m=round(margin, 3),
                               min_obstacle_clearance_m=None if self.min_clearance is None else round(self.min_clearance, 3),
                               hold_s=round(self.hold, 3), complete=False)
        return position <= 0.20 and heading <= math.radians(5) and margin >= 0.0 and clearance >= 0.05

    def _hold_slope_cusp(self, msg, st, dt, position_error, heading_error):
        """Keep P requested until the slope gear change has a measured quiet hold."""
        event = self.slope_cusp
        parked = msg.main_vehicle.gear == GearMode.PARKING
        within_cusp = position_error <= 0.30 and abs(heading_error) <= math.radians(7)
        if parked:
            event.setdefault("parking_feedback_t_s", round(st.sim_t, 3))
        if parked and within_cusp and abs(st.v) <= 0.06:
            self.settle += dt
        else:
            self.settle = 0.0
        self.note = f"slope cusp P acknowledgment, hold={self.settle:.2f}s"
        if self.settle >= 0.18:
            event["released_t_s"] = round(st.sim_t, 3)
            self.index += 1
            self.slope_cusp = None
            self.settle = 0.0
        elif st.sim_t - event["requested_t_s"] >= 1.2:
            self.failure = "坡道换段挂P后未能确认稳定停车"
        if parked or abs(st.v) <= 0.09:
            return VehicleControl(gear=GearMode.PARKING), False
        gear = GearMode.REVERSE if msg.main_vehicle.gear == GearMode.REVERSE else GearMode.DRIVE
        return VehicleControl(gear=gear, brake=0.10), False

    def _track(self, st, segment, pose):
        # Project to this segment only. Using global route projection during a
        # reverse arc can select another section at the same coordinates.
        progress, ref = min(self.samples[self.index], key=lambda point: math.dist(pose[:2], point[1][:2]))
        distance = math.dist(pose[:2], segment.end_pose[:2])
        remaining = max(segment.arc_len - progress, distance)
        gear = GearMode.REVERSE if segment.gear == "R" else GearMode.DRIVE
        if self.tracking_deviation_guard:
            position_error = math.dist(pose[:2], ref[:2])
            heading_error = abs(wrap(st.yaw - ref[2]))
            if position_error > 0.35 or heading_error > math.radians(12):
                self.acceptance["tracking_deviation_stop"] = {
                    "t_s": round(st.sim_t, 3), "segment": self.index + 1,
                    "position_error_m": round(position_error, 3),
                    "heading_error_deg": round(math.degrees(heading_error), 3),
                }
                self.failure = "车辆偏离已通过标线与障碍检查的泊车弧段"
                return VehicleControl(gear=gear, brake=0.12), False
        direction = -1.0 if segment.gear == "R" else 1.0
        ref_motion_yaw = ref[2] + (math.pi if direction < 0 else 0.0)
        cross = (ref[0] - pose[0]) * -math.sin(ref_motion_yaw) + (ref[1] - pose[1]) * math.cos(ref_motion_yaw)
        heading = wrap(ref[2] - st.yaw)
        curvature = segment.curvature + direction * (0.68 * heading + 0.38 * cross)
        # Convert the measured GNSS radii to the effective rear reference.
        magnitude = abs(curvature)
        steer_mag = (magnitude / 0.262 if magnitude <= 0.157 else
                     0.60 + (magnitude - 0.157) / 0.36)
        steering = -math.copysign(min(1.0, steer_mag), curvature)
        speed = abs(st.v)
        end = remaining <= max(0.10, speed * 0.13 + speed**2 / 4.0) or progress >= segment.arc_len - 0.04
        if end:
            return VehicleControl(gear=gear, brake=0.10, steering=steering), True
        near_slot = math.dist(pose[:2], self.endpoint[:2]) < 2.8
        cap = min(0.53 if near_slot else 0.86, max(0.25, math.sqrt(1.2 * max(0.0, remaining - 0.10))))
        if speed > cap + 0.12:
            return VehicleControl(gear=gear, brake=0.045, steering=steering), False
        throttle = max(0.0, params.THR_DEAD + (1.25 * (cap - speed) + 0.04) / params.K_THR)
        return VehicleControl(gear=gear, throttle=min(0.019, throttle), steering=steering), False

    def _guard_marking(self, msg, st, pose, footprint):
        if self.marking is None:
            return None
        gear = msg.main_vehicle.gear
        reverse = gear == GearMode.REVERSE
        if not self.marking.stopping_envelope_safe(footprint, pose, st.v, -1 if reverse else 1,
                                                   on_approach=self.plan is None):
            self.marking_stopped = True
            self.marking.evidence.setdefault("first_stop", {
                "t_s": round(st.sim_t, 3), "center_xy_yaw": pose,
                "speed_mps": round(st.v, 3), "on_approach": self.plan is None,
            })
        if self.marking_stopped:
            self.failure = self.note = "实测车身或预测制动包络越出已核验标线范围"
            return VehicleControl(gear=GearMode.REVERSE if reverse else GearMode.DRIVE, brake=0.12)
        return None

    def _gear_interlock(self, gear, observed, speed, dt):
        waiting = self.audit_variant and gear != observed and (speed < 0.09 or self.gear_ack_wall_guard)
        if not waiting:
            if self.gear_ack_wall_guard and self.gear_wait_started is not None and observed == gear:
                self.acceptance["last_gear_feedback_wait"].update(
                    confirmed=True, wall_s=round(time.monotonic() - self.gear_wait_started, 3))
            self.gear_wait = 0.0
            self.gear_wait_started = None
            self.requested_gear = gear
            return None

        if self.requested_gear == gear:
            self.gear_wait += dt
        else:
            self.gear_wait = 0.0
            self.gear_wait_started = None
        self.requested_gear = gear
        self.note = f"waiting for feedback {gear.name}"
        if self.gear_ack_wall_guard:
            # Queued SDK frames can advance simulation time much faster than
            # the new gear command has had time to reach the simulator.
            now = time.monotonic()
            if self.gear_wait_started is None:
                self.gear_wait_started = now
            wall = now - self.gear_wait_started
            self.acceptance["last_gear_feedback_wait"] = {
                "requested": gear.name, "observed": observed.name,
                "simulation_s": round(self.gear_wait, 3), "wall_s": round(wall, 3),
            }
            if self.gear_wait >= 0.8 and wall >= 0.8:
                self.failure = f"gear feedback not confirmed: {gear.name} after both time limits"
        elif self.gear_wait >= 0.8:
            self.failure = f"gear feedback not confirmed: {gear.name}"
        # While rolling, brake in the measured gear before requesting a shift.
        return VehicleControl(gear=observed if speed >= 0.09 else gear, brake=0.06)

    def step(self, msg, st, dt, goal):
        pose = (st.x, st.y, st.yaw)
        footprint = VehicleFootprint(msg.main_vehicle.length or params.VEH_LEN,
                                     msg.main_vehicle.width or params.VEH_W)
        marking_stop = self._guard_marking(msg, st, pose, footprint)
        if marking_stop is not None:
            return marking_stop, False
        if self.slot is None:
            self.slot = observed_slot(msg, goal)
        if self.slot is None:
            self.note = "parking slot not published"
            if st.d_goal < 4:
                self.failure = self.note
                return VehicleControl(gear=GearMode.DRIVE, brake=0.10), False
            return None, False
        obstacles = obstacle_shapes(msg, pose)
        clearance = min((footprint.aabb_overlap(to_local(pose, o)) for o in obstacles), default=math.inf)
        inside = self._measure(st, footprint, pose, clearance)
        if inside and abs(st.v) <= 0.045:
            self.hold = self.hold + dt if abs(st.a) <= 0.12 else 0.0
            done = self.hold >= self.hold_sec
            self.acceptance.update(hold_s=round(self.hold, 3), complete=done)
            self.note = f"park hold {self.hold:.2f}s"
            return VehicleControl(gear=GearMode.PARKING), done
        self.hold = 0.0
        if self.plan is None:
            distance = self.acceptance["position_error_m"]
            parallel = self.planner.slot_kind(self.slot, st.yaw) == "parallel"
            start_distance = 16.0 if parallel else 10.0
            # Start geometric assessment before the obstructing vehicle
            # seen on the parallel approach, while keeping the vertical
            # alignment staging point used by the measured candidate.
            if (distance < start_distance or clearance < 1.25) and st.sim_t >= self.next_attempt:
                self._choose_plan(pose, obstacles, footprint)
                self.next_attempt = st.sim_t + 0.4
                attempts = self.acceptance.setdefault("attempts", [])
                attempts.append({"s": round(st.s, 2), "t": round(st.sim_t, 2),
                                 "distance_m": distance, "reason": self.plan_reason})
                if len(attempts) > 12:
                    self.acceptance["attempts"] = attempts[-12:]
            # The approach speed controller remains responsible for the
            # route, but it cannot drive through an occupied footprint.
            clearance_stop = 0.26 + abs(st.v) * 0.13 + st.v**2 / 4.0
            if self.plan is None and (distance < 3.0 or clearance < clearance_stop):
                self.note = f"approach clearance={clearance:.2f}m; {self.plan_reason or 'plan unavailable'}"
                self.failure = f"no safe parking trajectory: {self.note}"
                return VehicleControl(gear=GearMode.DRIVE, brake=0.10), False
            if self.plan is None:
                return None, False

        segment = self.plan[self.index]
        gear = GearMode.REVERSE if segment.gear == "R" else GearMode.DRIVE
        if clearance < 0.075:
            self.blocked += dt
            if self.blocked > 2.0:
                self.failure = "remaining measured obstacle clearance below 0.075 m"
            return VehicleControl(gear=gear, brake=0.12), False
        self.blocked = 0.0
        rear = _axle_pose(pose, self.axle_offset)
        end_pos, end_yaw = self.planner.pose_error(rear, segment.end_pose)
        if self.slope_cusp is not None:
            return self._hold_slope_cusp(msg, st, dt, end_pos, end_yaw)
        interlock = self._gear_interlock(gear, msg.main_vehicle.gear, abs(st.v), dt)
        if interlock is not None:
            return interlock, False
        if (getattr(self, "join_forward_lead", False) and self.index == 0
                and self.stationary.get("checked_lead_m") and len(self.plan) >= 2
                and segment.gear == self.plan[1].gear == "D"
                and end_pos <= .18 and abs(end_yaw) <= math.radians(3)
                and 0 <= st.v <= .98 and abs(self.plan[1].curvature - segment.curvature) <= .04):
            # Same confirmed gear at a tangent joint, not a direction change.
            # Do not inject P between the already checked D portions.
            self.acceptance["joined_forward_lead"] = {
                "t_s": st.sim_t, "speed_mps": st.v, "joint_error_m": end_pos}
            self.index, self.settle = 1, 0.0
            segment = self.plan[1]
            end_pos, end_yaw = self.planner.pose_error(rear, segment.end_pose)
        if (getattr(self, "join_reverse_arcs", False) and self.index + 1 < len(self.plan)
                and segment.gear == self.plan[self.index+1].gear == "R"
                and end_pos <= .10 and abs(end_yaw) <= math.radians(2)
                and -.35 <= st.v <= .04 and clearance >= .45):
            self.acceptance["joined_reverse_arcs"] = {
                "t_s": st.sim_t, "speed_mps": st.v, "joint_error_m": end_pos,
                "observed_clearance_m": clearance}
            self.index += 1
            self.settle = 0.0
            segment = self.plan[self.index]
            end_pos, end_yaw = self.planner.pose_error(rear, segment.end_pose)
        control, at_end = self._track(st, segment, rear)
        if self.tracking_deviation_guard and self.failure:
            self.note = self.failure
            return control, False
        self.note = (f"park {self.index + 1}/{len(self.plan)} {segment.gear} "
                     f"segment_error={end_pos:.2f}m/{math.degrees(end_yaw):+.1f}deg "
                     f"clearance={clearance:.2f}m")
        if (self.slope_trial and gear == GearMode.DRIVE and not at_end and 0.8 < end_pos < 2.4
                and abs(st.v) < 0.16 and clearance > 0.60 and control.brake == 0
                and abs(st.a) < 4.0 and self.slope_boost_s < 2.0):
            sample = [st.sim_t, st.x, st.y, msg.pose_gnss.pos_z, st.v]
            self.acceptance.setdefault("slope_torque_probe_start", sample)
            self.acceptance["slope_torque_probe_last"] = sample
            self.slope_boost_s += dt
            control.throttle = max(control.throttle, 0.024)
            self.note += " | bounded slope torque test"
        elif self.slope_trial and self.slope_boost_s >= 2.0 and abs(st.v) < 0.06 and end_pos > 0.8:
            start = self.acceptance["slope_torque_probe_start"]
            if math.hypot(st.x - start[1], st.y - start[2]) < 0.15:
                self.failure = "坡道诊断驱动力已确认下发，车辆仍未有效移动"
                self.note = self.failure
                return VehicleControl(gear=gear, brake=0.12), False
        if ((self.slope_trial or getattr(self, "confirm_cusp_park", False))
                and at_end and abs(st.v) <= 0.06 and self.index + 1 < len(self.plan)
                and segment.gear != self.plan[self.index + 1].gear and end_pos <= 0.30
                and abs(end_yaw) <= math.radians(7)):
            event = {"segment": self.index + 1, "requested_t_s": round(st.sim_t, 3),
                     "position_error_m": round(end_pos, 3), "heading_error_deg": round(math.degrees(end_yaw), 3)}
            self.acceptance.setdefault("slope_cusp_transitions", []).append(event)
            self.slope_cusp = event
            return self._hold_slope_cusp(msg, st, dt, end_pos, end_yaw)
        if at_end and abs(st.v) <= 0.06:
            self.settle += dt
            if self.settle >= 0.18:
                self.settle = 0.0
                if self.index + 1 < len(self.plan) and end_pos <= 0.30 and abs(end_yaw) <= math.radians(7):
                    self.index += 1
                elif not self._correct(rear, obstacles, footprint):
                    self.failure = ("segment endpoint pose outside tracking tolerance"
                                    if self.index + 1 < len(self.plan) else
                                    "plan exhausted before full parking pose acceptance")
            return VehicleControl(gear=GearMode.PARKING), False
        self.settle = 0.0
        return control, False


class StationaryParkingManeuver(ParkingManeuver):
    """Training diagnostic: request a verified stop before the bounded arc search."""

    stop_target_m = 15.0
    feedback_delay_s = 0.70
    braking_decel = 1.10
    staging_delay_s = 0.09
    staging_decel = 2.20
    brake_request = 0.10
    gear_ack_wall_guard = True

    def __init__(self):
        super().__init__(audit_variant=True)
        self.parked_for = 0.0
        self.stationary = None

    def _correct(self, pose, obstacles, footprint):
        # The diagnostic permits exactly one search, with a verified park gear.
        return False

    @staticmethod
    def _brake(gear):
        if gear not in (GearMode.DRIVE, GearMode.REVERSE, GearMode.PARKING):
            gear = GearMode.DRIVE
        return VehicleControl(gear=gear, brake=StationaryParkingManeuver.brake_request)

    def _park_after_failure(self, reason):
        self.note = self.failure = reason
        self.stationary["outcome"] = reason
        return VehicleControl(gear=GearMode.PARKING), False

    def _staging_distance(self, pose, target, distance, staging_lead):
        return max(0.0, distance - staging_lead)

    def _stage_trigger(self, pose, target, distance, staging_lead):
        staging_distance = self._staging_distance(pose, target, distance, staging_lead)
        return staging_distance <= self.stop_target_m, {"predicted_goal_distance_at_stop_m": round(staging_distance, 3)}

    def _planning_site_error(self, pose, target, distance):
        return None

    def _pause_before_search(self, msg, st):
        return False

    def _staging_needs_braking(self, car, st):
        return abs(st.v) >= 0.06 or car.throttle > 0.002

    def _staging_hold_command(self):
        return VehicleControl(gear=GearMode.PARKING)

    def _staging_hold_confirmed(self, car, st):
        return car.gear == GearMode.PARKING and abs(st.a) <= 0.2

    def step(self, msg, st, dt, goal):
        if self.failure:
            control = self._brake(msg.main_vehicle.gear) if abs(st.v) >= 0.06 else VehicleControl(gear=GearMode.PARKING)
            return control, False
        if self.plan is not None:
            return super().step(msg, st, dt, goal)

        car = msg.main_vehicle
        pose = st.x, st.y, st.yaw
        footprint = VehicleFootprint(car.length or params.VEH_LEN, car.width or params.VEH_W)
        marking_stop = self._guard_marking(msg, st, pose, footprint)
        if marking_stop is not None:
            return marking_stop, False
        obstacles = obstacle_shapes(msg, pose)
        clearance = min((footprint.aabb_overlap(to_local(pose, o)) for o in obstacles), default=math.inf)
        speed = abs(st.v)
        lead = self.feedback_delay_s * speed + speed**2 / (2.0 * self.braking_decel)
        # Trial 134527 stops in 1.47 m from 3 m/s with feedback on the next SDK frame.
        # Use a separate staging estimate and keep the conservative obstacle trigger.
        staging_lead = self.staging_delay_s * speed + speed**2 / (2.0 * self.staging_decel)
        self.slot = observed_slot(msg, goal) or self.slot
        target = self.slot or goal
        distance = math.hypot(st.x - target.x, st.y - target.y) if target is not None else st.d_goal
        if self.stationary is None:
            stage_now, staging_evidence = self._stage_trigger(pose, target, distance, staging_lead)
            if not stage_now and clearance > 1.25 + lead:
                return None, False
            self.stationary = {
                "brake_start_s": round(st.sim_t, 3), "brake_start_speed_mps": round(speed, 3),
                "brake_start_goal_distance_m": round(distance, 3),
                "brake_lead_estimate_m": round(lead, 3), "brake_frames_commanded": 0,
                "staging_lead_estimate_m": round(staging_lead, 3),
                **staging_evidence,
                "search_attempts": 0, "sweep_checks": 0,
            }
            self.acceptance["stationary_search"] = self.stationary
        evidence = self.stationary
        sample = {
            "t_s": round(st.sim_t, 3), "pose": pose, "speed_mps": round(speed, 3),
            "gear_feedback": car.gear.name, "brake_feedback": round(car.brake, 3),
            "throttle_feedback": round(car.throttle, 3), "goal_distance_m": round(distance, 3),
            "closest_obstacle_m": round(clearance, 3) if math.isfinite(clearance) else None,
        }
        evidence["last_feedback"] = sample
        if evidence["brake_frames_commanded"] and car.brake >= 0.02 and car.throttle <= 0.002:
            evidence.setdefault("first_brake_feedback", sample)
        if self.slot is not None:
            self._measure(st, footprint, pose, clearance)

        if self._staging_needs_braking(car, st):
            self.parked_for = 0.0
            evidence["brake_frames_commanded"] += 1
            self.note = "停稳取证：连续发送制动，等待速度与执行器反馈"
            return self._brake(car.gear), False
        if not self._staging_hold_confirmed(car, st):
            self.parked_for = 0.0
        else:
            self.parked_for += min(0.1, max(0.0, dt))
        self.note = "停稳取证：等待实际P挡与连续静止"
        if self.parked_for < 0.30:
            return self._staging_hold_command(), False

        evidence["park_confirmed"] = sample
        if self._pause_before_search(msg, st):
            self.note = "已确认P挡，保持停车观测当帧障碍"
            return self._staging_hold_command(), False
        if evidence["brake_start_speed_mps"] >= 0.15 and "first_brake_feedback" not in evidence:
            return self._park_after_failure("已经驻车，但SDK未确认行进中的制动反馈，跳过搜弧")
        if self.slot is None:
            return self._park_after_failure("安全停车后仍未收到SDK车位")
        if clearance < 0.26:
            return self._park_after_failure(f"停车后完整车身净空 {clearance:.3f}m < 0.26m，跳过搜弧")
        site_error = self._planning_site_error(pose, self.slot, distance)
        if site_error is not None:
            return self._park_after_failure(site_error)

        evidence["search_attempts"] = 1
        started = time.monotonic()
        planned = self._choose_plan(pose, obstacles, footprint)
        evidence["search_wall_s"] = round(time.monotonic() - started, 3)
        if not planned:
            clearance_text = f"{clearance:.3f}m" if math.isfinite(clearance) else "附近无已发布障碍物"
            detail = evidence.get("first_sweep_rejection") or self.plan_reason
            return self._park_after_failure(f"驻车单次搜弧失败，当前车身净空 {clearance_text}；{detail}")
        evidence["outcome"] = "驻车搜弧已取得候选"
        self.note = "驻车搜弧通过，下一帧按已有跟踪器执行"
        return self._staging_hold_command(), False


class MarkingStationaryParkingManeuver(StationaryParkingManeuver):
    # Training-run 140804 found a checked arc near this distance after the
    # vehicle had approached along the published lane centerline.
    stop_target_m = 8.6
    tracking_deviation_guard = True

    def _staging_distance(self, pose, target, distance, staging_lead):
        if target is None:
            return distance
        x, y, yaw = pose
        projected = math.hypot(target.x - (x + staging_lead * math.cos(yaw)),
                               target.y - (y + staging_lead * math.sin(yaw)))
        return min(distance, projected)


class MarkingPastParkingManeuver(MarkingStationaryParkingManeuver):
    """Stage past the projected slot on a verified directed lane."""

    stop_past_m = 4.5

    def __init__(self):
        super().__init__()
        self.past_route = None

    def _stage_trigger(self, pose, target, distance, staging_lead):
        if self.past_route is None or target is None:
            return False, {"past_staging_unavailable": True}
        x, y, yaw = pose
        goal_s = self.past_route.project(target.x, target.y)[0]
        stop_s = self.past_route.project(x + staging_lead * math.cos(yaw),
                                        y + staging_lead * math.sin(yaw))[0]
        predicted_past = stop_s - goal_s
        return predicted_past >= self.stop_past_m, {
            "staging_target_past_slot_m": self.stop_past_m,
            "predicted_past_slot_at_stop_m": round(predicted_past, 3), "slot_lane_s_m": round(goal_s, 3),
        }

    def _planning_site_error(self, pose, target, distance):
        _, evidence = self._stage_trigger(pose, target, distance, 0.0)
        passed = evidence.get("predicted_past_slot_at_stop_m")
        self.stationary["actual_past_slot_at_stop_m"] = passed
        if passed is None or not self.stop_past_m - 0.45 <= passed <= 6.0:
            return "停稳位姿未到达经核验的超位窗口，保持停车并跳过搜弧"
        return None


class CheckedLeadParking(MarkingPastParkingManeuver):
    """Independent trial for an early safety stop on a straight approach.

    The stop is honored. From acknowledged P, require a complete plan
    including a swept, lane-contained forward leg to the usual staging site.
    """

    max_early_m = 10.0
    join_forward_lead = True

    def _planning_site_error(self, pose, target, distance):
        reason = super()._planning_site_error(pose, target, distance)
        passed = self.stationary["actual_past_slot_at_stop_m"]
        if passed is not None and -self.max_early_m <= passed < self.stop_past_m - .45:
            self.stationary["checked_lead_m"] = self.stop_past_m - passed
            return None
        return reason

    def _choose_plan(self, center, obstacles, footprint):
        lead = self.stationary.get("checked_lead_m", 0.0)
        if not lead:
            return super()._choose_plan(center, obstacles, footprint)
        x, y, yaw = center
        ux, uy = math.cos(yaw), math.sin(yaw)
        stage = (x + lead * ux, y + lead * uy, yaw)
        prefix = self.planner._straight_path(_axle_pose(center, self.axle_offset),
                                             _axle_pose(stage, self.axle_offset))
        body = AxleFootprint(footprint, self.axle_offset)
        if not prefix or self.marking is None or not obstacles:
            self.plan_reason = "缺少可核对的直段、标线或邻车几何"
            return False
        for _, _, ref in iter_poses(prefix, step=.06):
            pose = (ref[0]+self.axle_offset*ux, ref[1]+self.axle_offset*uy, yaw)
            _, lateral, theta = self.past_route.project(*pose[:2])
            if (abs(lateral) > .15 or abs(wrap(theta-yaw)) > math.radians(1)
                    or not self.marking.pose_safe(body.corners(*ref), body, pose,
                                                   on_approach=True, margin=self.marking.plan_margin)):
                self.plan_reason = "预对齐直段偏离已核验车道"
                return False
        # Keep the early-stop contact reserve on the whole additional leg.
        if not GeometricPlanner(min_clearance=1.25+.06).path_collision_free(
                prefix, obstacles, body, step=.06)[0]:
            self.plan_reason = "整车直段障碍净空不足"
            return False
        self.stationary.update(original_center=center, staged_center=stage)
        if not super()._choose_plan(stage, obstacles, footprint):
            return False
        if lead + sum(s.arc_len for s in self.plan) > 33:
            self.stationary["rejected_length_m"] = lead + sum(s.arc_len for s in self.plan)
            self.stationary["rejected_segments"] = self.acceptance.pop("segments", [])
            self.acceptance.pop("plan", None)
            self.plan = None
            self.endpoint = None
            self.samples = []
            self.plan_reason = "含预对齐直段的总长超限"
            return False
        first, = prefix
        self.plan[:0] = prefix
        self._sample_plan()
        self.acceptance["segments"].insert(0, dict(gear="D", radius_m=None, length_m=lead,
            curvature_per_m=0.0, start_pose=first.start_pose, end_pose=first.end_pose))
        return True
