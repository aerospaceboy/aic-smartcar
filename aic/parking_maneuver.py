"""Training adapter from the geometric parking planner to SDK controls."""

from __future__ import annotations

import math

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

    def __init__(self, slope_assist=False):
        self.slope_assist = slope_assist
        self.slope_trim = 0.0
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
        self.failure = ""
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
        viable = []
        last_reason = "no nearby bounded-radius solution"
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
            self.note = last_reason
            return False
        _, label, self.plan = min(viable, key=lambda item: item[0])
        self.endpoint = self.plan[-1].end_pose
        self._sample_plan()
        self.acceptance["plan"] = label
        self.acceptance["pre_align"] = [round(x, 3) for x in pre_center]
        self.acceptance["tracking_axle_offset_m"] = self.axle_offset
        self.acceptance["segments"] = [
            {"gear": s.gear, "radius_m": None if math.isinf(s.radius) else round(s.radius, 3),
             "length_m": round(s.arc_len, 3)} for s in self.plan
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
        for path in candidates:
            if not path:
                continue
            length = sum(segment.arc_len for segment in path)
            if length <= 16 and self.planner.path_collision_free(path, obstacles, AxleFootprint(footprint, self.axle_offset), step=0.12)[0]:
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

    def _track(self, st, segment, pose, dt):
        # Project to this segment only. Using global route projection during a
        # reverse arc can select another section at the same coordinates.
        progress, ref = min(self.samples[self.index], key=lambda point: math.dist(pose[:2], point[1][:2]))
        distance = math.dist(pose[:2], segment.end_pose[:2])
        remaining = max(segment.arc_len - progress, distance)
        gear = GearMode.REVERSE if segment.gear == "R" else GearMode.DRIVE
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
        if self.slope_assist:
            # Bounded compensation for the observed stall while approaching
            # the slope cusp. Release it on motion recovery or at a stop target.
            error = cap - direction * st.v
            self.slope_trim = (max(0.0, min(0.004, self.slope_trim + 0.004 * error * dt))
                               if remaining > 0.75 else 0.0)
        if speed > cap + 0.12:
            return VehicleControl(gear=gear, brake=0.045, steering=steering), False
        throttle = max(0.0, params.THR_DEAD + (1.25 * (cap - speed) + 0.04) / params.K_THR)
        return VehicleControl(gear=gear, throttle=min(0.019, throttle) + self.slope_trim, steering=steering), False

    def step(self, msg, st, dt, goal):
        pose = (st.x, st.y, st.yaw)
        if self.slot is None:
            self.slot = observed_slot(msg, goal)
        if self.slot is None:
            self.note = "parking slot not published"
            if st.d_goal < 4:
                self.failure = self.note
                return VehicleControl(gear=GearMode.DRIVE, brake=0.10), False
            return None, False
        footprint = VehicleFootprint(msg.main_vehicle.length or params.VEH_LEN,
                                     msg.main_vehicle.width or params.VEH_W)
        obstacles = obstacle_shapes(msg, pose)
        clearance = min((footprint.aabb_overlap(to_local(pose, o)) for o in obstacles), default=math.inf)
        inside = self._measure(st, footprint, pose, clearance)
        if inside and self.plan and abs(st.v) > 0.045:
            self.hold = 0.0
            gear = GearMode.REVERSE if self.plan[self.index].gear == "R" else GearMode.DRIVE
            self.note = "park settling on service brake"
            return VehicleControl(gear=gear, brake=0.10), False
        if inside and abs(st.v) <= 0.045:
            self.hold = self.hold + dt if abs(st.a) <= 0.12 else 0.0
            done = self.hold >= self.hold_sec
            self.acceptance.update(hold_s=round(self.hold, 3), complete=done)
            self.note = f"park hold {self.hold:.2f}s"
            # Hold the last moving gear with the service brake while settling
            # at zero, then engage parking. Measure the entire continuous stop.
            if self.plan and self.hold < 0.80:
                gear = GearMode.REVERSE if self.plan[self.index].gear == "R" else GearMode.DRIVE
                if msg.main_vehicle.gear == gear:
                    return VehicleControl(gear=gear, brake=0.10), False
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
                                 "distance_m": distance, "reason": self.note})
                if len(attempts) > 12:
                    self.acceptance["attempts"] = attempts[-12:]
            # The approach speed controller remains responsible for the
            # route, but it cannot drive through an occupied footprint.
            clearance_stop = 0.26 + abs(st.v) * 0.13 + st.v**2 / 4.0
            if self.plan is None and (distance < 3.0 or clearance < clearance_stop):
                self.note = f"approach clearance={clearance:.2f}m; {self.note}"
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
        control, at_end = self._track(st, segment, rear, dt)
        end_pos, end_yaw = self.planner.pose_error(rear, segment.end_pose)
        self.note = (f"park {self.index + 1}/{len(self.plan)} {segment.gear} "
                     f"segment_error={end_pos:.2f}m/{math.degrees(end_yaw):+.1f}deg "
                     f"clearance={clearance:.2f}m")
        if at_end and abs(st.v) <= 0.06:
            self.settle += dt
            if self.settle >= 0.18:
                self.settle = 0.0
                self.slope_trim = 0.0
                if self.index + 1 < len(self.plan) and end_pos <= 0.30 and abs(end_yaw) <= math.radians(7):
                    self.index += 1
                elif not self._correct(rear, obstacles, footprint):
                    self.failure = ("segment endpoint pose outside tracking tolerance"
                                    if self.index + 1 < len(self.plan) else
                                    "plan exhausted before full parking pose acceptance")
            return VehicleControl(gear=GearMode.PARKING), False
        self.settle = 0.0
        return control, False
