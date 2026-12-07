"""Slope parking candidate using measured chassis grade and guarded low-speed actuation."""
import math

from metacar import GearMode, VehicleControl

from .park21_service import ContinuousForwardDrive, ParkingDrive, clip
from .park22_service import SmoothParallelManeuver, SmoothParallelTask
from .parking_maneuver import ParkingManeuver, obstacle_shapes
from .parking_plan import GeometricPlanner, VehicleFootprint
from .parking_parallel import SlopeParallelPastTask


class ParkingGrade:
    def __init__(self):
        self.anchor = None
        self.value = 0.0

    def observe(self, st, height):
        pose = (st.x, st.y, height, st.yaw)
        if self.anchor is None:
            self.anchor = pose
            return
        x, y, z, yaw = self.anchor
        distance = (st.x - x) * math.cos(yaw) + (st.y - y) * math.sin(yaw)
        if abs(distance) >= 0.24:
            self.value += 0.52 * (clip((height - z) / distance, -0.24, 0.24) - self.value)
            self.anchor = pose


class InclineForwardDrive(ContinuousForwardDrive):
    def __init__(self, grade, *, terminal=False, free_shift=False):
        super().__init__()
        self.grade = grade
        self.terminal = terminal
        self.free_shift = free_shift
        self.on_incline = False
        self.filtered_incline_a = 0.0
        self.filtered_incline_v = 0.0
        self.traction_trim = 0.0
        self.raw_incline_a = 0.0
        self.torque_relief = 0.0
        self.trim_brake_armed = self.terminal
        self.rollback = None
        self.last_chassis = None
        self.longitudinal_m = 0.0
        self.high_water_m = 0.0
        self.hill_start = None
        self.hill_pressure = 0.0
        self.hill_torque_since = None
        self.hill_transfer = False

    def launch_limits(self):
        return 0.0089, 0.0046

    def step(self, st, car, dt, target):
        grade = self.grade.value
        if self.rollback is not None:
            return 0.0, 0.12
        if car.gear != GearMode.DRIVE:
            self.on_incline = False
            return super().step(st, car, dt, target)
        chassis = (st.x, st.y, st.yaw)
        if self.last_chassis is not None:
            x, y, yaw = self.last_chassis
            self.longitudinal_m += (st.x - x) * math.cos(yaw) + (st.y - y) * math.sin(yaw)
        self.last_chassis = chassis
        self.high_water_m = max(self.high_water_m, self.longitudinal_m)
        lost = self.high_water_m - self.longitudinal_m
        if (st.v <= -0.21 and lost >= 0.035) or lost >= 0.075:
            self.rollback = (st.sim_t, st.v, lost)
            return 0.0, 0.12

        if grade < (0.042 if self.on_incline else 0.055):
            self.on_incline = False
            return super().step(st, car, dt, target)

        dt = min(0.055, dt)
        # The feedforward provides the torque needed just to stay in motion.
        # Feedback corrects the grade model without repeatedly dropping the clutch.
        holding = 0.0038 + 9.81 * grade / 181.0
        if not self.on_incline:
            self.on_incline = True
            self.engaged = self.feedback_confirmed = True
            self.pedal = max(car.throttle, holding) if st.v < 0.17 else car.throttle
            self.filtered_incline_a = st.a
            self.filtered_incline_v = st.v
        if self.free_shift and self.hill_start is None:
            self.hill_start = st.sim_t
            # The neutral-to-drive selection was unloaded. Apply only enough
            # hill-start service pressure to cover the remaining torque delay.
            self.hill_pressure = clip(0.037 + 0.070 * grade, 0.038, 0.055)
            self.hill_transfer = True
        elif self.hill_start is None and car.brake >= 0.048 and abs(st.v) <= 0.055:
            self.hill_start = st.sim_t
            self.hill_pressure = car.brake
        if self.hill_start is not None and self.hill_pressure > 0.0:
            # Stationary hill hold only. Establish uphill torque before releasing
            # service pressure, then return to exclusive pedal commands.
            full_torque = clip(holding + 0.0025, 0.0, 0.0170)
            torque = full_torque if self.hill_transfer else 0.62 * full_torque
            if car.throttle >= torque - 0.001:
                if self.hill_torque_since is None:
                    self.hill_torque_since = st.sim_t
                if st.sim_t - self.hill_torque_since >= 0.13:
                    if self.hill_transfer:
                        self.hill_pressure = max(0.0, self.hill_pressure - 0.27 * dt)
                    else:
                        self.hill_pressure = max(0.066, self.hill_pressure - 0.26 * dt)
                        if self.hill_pressure <= 0.066:
                            self.hill_transfer = True
                            self.hill_torque_since = None
            else:
                self.hill_torque_since = None
            if st.sim_t - self.hill_start >= 1.08 and self.hill_pressure > 0.0:
                self.rollback = (st.sim_t, st.v, 0.0)
                return 0.0, 0.12
            self.pedal = torque
            return torque, self.hill_pressure
        self.filtered_incline_a += (1.0 - math.exp(-dt / 0.24)) * (st.a - self.filtered_incline_a)
        self.filtered_incline_v += (1.0 - math.exp(-dt / 0.28)) * (st.v - self.filtered_incline_v)
        velocity_error = target - self.filtered_incline_v - 0.12 * self.filtered_incline_a
        self.traction_trim = clip(self.traction_trim + 0.0025 * velocity_error * dt, -0.0034, 0.0038)
        building_motion = self.hill_start is not None and self.high_water_m < 0.095
        torque_ceiling = 0.0170 if building_motion else min(0.0141, 0.0098 + 0.025 * grade)
        demand = clip(holding + 0.0041 * velocity_error + self.traction_trim, 0.0, torque_ceiling)
        if building_motion and st.v < 0.16:
            demand = max(demand, min(torque_ceiling, holding + 0.0030))
        self.pedal += clip(demand - self.pedal, -0.017 * dt, 0.009 * dt)
        growth = max(0.0, st.a - self.raw_incline_a)
        self.raw_incline_a = st.a
        # Keep the drive loaded while reducing torque ahead of the delayed
        # peak. Avoid switching to the service brake for each wheel-speed pulse.
        surge = st.a + 2.0 * growth
        if car.throttle > 0.008 and st.a > 0.24 and surge > 1.65:
            relief_cap = 0.0044 if building_motion else 0.0072
            self.torque_relief = max(self.torque_relief, min(relief_cap, 0.0024 * (surge - 1.35)))
        elif not self.terminal and -0.15 < st.v < -0.035 and st.a > 0.24 and growth > 0.65:
            self.torque_relief = max(self.torque_relief, 0.0060)
        elif st.a < 0.30:
            self.torque_relief = max(0.0, self.torque_relief - 0.066 * dt)

        if st.a < 0.18:
            self.trim_brake_armed = self.terminal
        if (self.trim_brake_armed and st.v >= -0.070
                and st.a > 1.10 and surge > 4.55 and car.throttle >= 0.009):
            # A single low-pressure correction covers the actuator delay while
            # the coast request reaches the wheels. Do not change gear or rearm
            # until the measured torque transient has subsided.
            self.trim_brake_armed = False
            return 0.0, clip(0.016 + 0.003 * (surge - 4.55), 0.016, 0.026)
        if st.v > target + 0.46:
            brake = clip(0.068 * (st.v - target - 0.28), 0.0, 0.047)
            return 0.0, brake
        traction = max(0.0048, self.pedal - self.torque_relief)
        return (traction if car.brake < 0.012 else 0.0), 0.0


class SmoothSlopeParkingManeuver(SmoothParallelManeuver):
    max_lane_offset_m = 0.05
    # Let the complete swept-route and 33 m budgets adjudicate centimetric
    # variation of the stationary point on the incline.
    max_early_m = 13.25

    def __init__(self, grade):
        super().__init__()
        self.stop_past_m = 4.15
        self.grade = grade
        self.shift_origin = None
        self.shift_started = None
        self.shift_ready = False
        self.chassis = None
        self.parked_selection = False
        self.secure_started = None
        self.secure_quiet = None

    def _brake(self, gear):
        if gear == GearMode.NEUTRAL:
            return VehicleControl(gear=GearMode.NEUTRAL, brake=0.14)
        return super()._brake(gear)

    def _staging_hold_command(self):
        return VehicleControl(gear=GearMode.NEUTRAL, brake=0.14)

    def _staging_hold_confirmed(self, car, st):
        return (car.gear == GearMode.NEUTRAL and car.brake >= 0.12
                and car.throttle <= 0.002 and abs(st.a) <= 0.20 and abs(st.v) <= 0.035)

    def _pause_before_search(self, msg, st):
        return False

    def _hold_slope_cusp(self, msg, st, dt, position_error, heading_error):
        event = self.slope_cusp
        car = msg.main_vehicle
        if abs(st.v) > 0.045 and car.gear != GearMode.NEUTRAL:
            self.settle = 0.0
            self.note = "坡道换向：保持原行驶档制动"
            return VehicleControl(gear=car.gear, brake=0.076), False
        if car.gear == GearMode.NEUTRAL:
            event.setdefault("neutral_feedback_t_s", round(st.sim_t, 3))
        within = position_error <= 0.30 and abs(heading_error) <= math.radians(7)
        if within and self._staging_hold_confirmed(car, st):
            self.settle += dt
        else:
            self.settle = 0.0
        self.note = "坡道换向：核验 N 挡制动保持"
        if self.settle >= 0.25:
            event["released_t_s"] = round(st.sim_t, 3)
            self.index += 1
            self.slope_cusp = None
            self.settle = 0.0
        elif st.sim_t - event["requested_t_s"] > 1.55:
            self.failure = "坡道换向前未获得稳定的 N 挡制动反馈"
        return self._staging_hold_command(), False

    def _choose_plan(self, center, obstacles, footprint):
        if not super()._choose_plan(center, obstacles, footprint):
            return False
        if len(self.plan) >= 2:
            first, second = self.plan[:2]
            if first.gear == second.gear == "D" and first.curvature == second.curvature == 0.0:
                straight = self.planner._straight_path(first.start_pose, second.end_pose)
                if straight and abs(straight[0].arc_len - first.arc_len - second.arc_len) < 1e-6:
                    self.acceptance["checked_segments_before_join"] = self.acceptance["segments"]
                    self.plan[:2] = straight
                    self._sample_plan()
                    first, = straight
                    self.acceptance["segments"] = [dict(
                        gear="D", radius_m=None, length_m=first.arc_len, curvature_per_m=0.0,
                        start_pose=first.start_pose, end_pose=first.end_pose,
                    )] + self.acceptance["segments"][2:]
        return True

    def step(self, msg, st, dt, goal):
        self.chassis = st
        self.shift_message = msg
        control, done = super().step(msg, st, dt, goal)
        if (self.parked_selection or self.secure_started is not None or
                (self.note.startswith("park hold") and control is not None)):
            return self._secure_in_slot(msg.main_vehicle, st, control)
        if control is not None and control.gear == GearMode.NEUTRAL and self.plan is None:
            self.note = "坡道预对齐：核验 N 挡制动保持"
        if (control is not None and self.stationary is not None and self.plan is None
                and not self.failure and not self.marking_stopped and control.gear == GearMode.DRIVE
                and self.grade.value > 0.055 and control.brake > 0.052):
            speed = abs(st.v)
            gap = self.stationary["last_feedback"]["closest_obstacle_m"]
            need = 1.25 + 0.35 * speed + speed**2 / (2.0 * 1.60) + 0.08
            if gap is not None and gap > need:
                control.brake = 0.052
        return control, done

    def _secure_in_slot(self, car, st, control):
        if self.failure or self.marking_stopped:
            return control, False
        if self.secure_started is None:
            self.secure_started = st.sim_t
        if self.parked_selection:
            self.note = "坡道终点：保持 P 挡"
            return VehicleControl(gear=GearMode.PARKING), self.hold >= self.hold_sec

        self.note = "坡道终点：核验整车入位与 N 挡制动保持"
        if (self.acceptance["footprint_margin_m"] <= 0.0 or self.acceptance["position_error_m"] > 0.20
                or self.acceptance["heading_error_deg"] > 5.0):
            self.failure = "坡道驻车锁交接时整车未保持合法入位"
            return self._brake(car.gear), False
        if self._staging_hold_confirmed(car, st):
            if self.secure_quiet is None:
                self.secure_quiet = st.sim_t
            if st.sim_t - self.secure_quiet >= 0.28:
                self.parked_selection = True
                self.acceptance["terminal_neutral_quiet_s"] = st.sim_t - self.secure_quiet
                return VehicleControl(gear=GearMode.PARKING), False
        else:
            self.secure_quiet = None
        if st.sim_t - self.secure_started > 1.8:
            self.failure = "坡道终点未取得平稳的档位交接回执"
        if abs(st.v) > 0.045 and car.gear != GearMode.NEUTRAL:
            return self._brake(car.gear), False
        return self._staging_hold_command(), False

    def _track(self, st, segment, pose):
        control, at_end = super()._track(st, segment, pose)
        if segment.gear == "D" and self.grade.value > 0.055 and not self.failure and control.brake < 0.12:
            speed = abs(st.v)
            if at_end:
                control.brake = min(control.brake, 0.018 + 0.038 * speed)
            elif self.index == len(self.plan) - 1 and speed > 0.20:
                end = segment.end_pose
                distance = (end[0] - pose[0]) * math.cos(end[2]) + (end[1] - pose[1]) * math.sin(end[2])
                predicted = speed + 0.11 * max(0.0, st.a)
                if 0.0 < distance < 0.52 and 0.14 * predicted + predicted**2 / 3.6 > distance - 0.07:
                    control.throttle = 0.0
                    control.brake = max(control.brake, clip(0.02 + 0.035 * speed, 0.02, 0.046))
        return control, at_end

    def _release_corridor_clear(self):
        st, msg = self.chassis, self.shift_message
        car = msg.main_vehicle
        if car.length <= 0.0 or car.width <= 0.0 or abs(st.v) > 0.040:
            return False
        body = VehicleFootprint(car.length, car.width)
        center = (st.x, st.y, st.yaw)
        # Include the short downhill travel before a stop command takes effect.
        downhill = -math.copysign(0.17, self.grade.value)
        end = (st.x + downhill * math.cos(st.yaw), st.y + downhill * math.sin(st.yaw), st.yaw)
        path = self.planner._straight_path(center, end)
        if not path:
            return False
        if not all(self.marking.pose_safe(body.corners(*segment.pose_at(segment.arc_len * ratio)),
                                          body, segment.pose_at(segment.arc_len * ratio),
                                          on_approach=False)
                   for segment in path for ratio in (0.0, 0.5, 1.0)):
            return False
        return GeometricPlanner(min_clearance=0.16).path_collision_free(
            path, obstacle_shapes(msg, center), body, step=0.025)[0]

    def _gear_interlock(self, gear, observed, speed, dt):
        if gear != self.travel_gear:
            self.travel_gear = gear
            self.shift_origin = (self.chassis.x, self.chassis.y)
            self.shift_started = self.chassis.sim_t
            self.shift_ready = False
            terminal = gear == GearMode.DRIVE and self.index + 1 == len(self.plan)
            self.forward = InclineForwardDrive(self.grade, terminal=terminal, free_shift=True)
            self.motion = ParkingDrive()
        if self.shift_origin is None:
            return ParkingManeuver._gear_interlock(self, gear, observed, speed, dt)

        now = self.chassis.sim_t
        displacement = math.dist(self.shift_origin, (self.chassis.x, self.chassis.y))
        if displacement > 0.074 or now - self.shift_started > 1.40:
            self.failure = "坡道换挡超过已验证的无推进位移或回执窗口"
            return VehicleControl(gear=observed, brake=0.14)
        if not self.shift_ready:
            self.shift_ready = observed == GearMode.NEUTRAL and self._release_corridor_clear()
            if not self.shift_ready:
                self.note = "坡道换挡：检查零扭矩交接的下坡制动空间"
                return self._staging_hold_command() if speed <= 0.045 else self._brake(observed)
        if observed == gear:
            self.acceptance.setdefault("slope_shift_handoffs", []).append({
                "phase": self.index + 1, "gear": gear.name, "feedback_t_s": now,
                "neutral_to_travel_displacement_m": displacement,
                "brake_feedback": self.feedback.brake,
            })
            self.shift_origin = None
            return ParkingManeuver._gear_interlock(self, gear, observed, speed, dt)
        self.note = "坡道换挡：零推进等待目标档回执"
        if speed >= 0.090:
            return VehicleControl(gear=observed, brake=0.085)
        return VehicleControl(gear=gear, brake=0.0)


class SmoothSlopeParkingTask(SmoothParallelTask):
    title = "24 斜坡泊车坡度反馈控制"
    scene_names = SlopeParallelPastTask.scene_names
    manages_completion = True
    approach_cruise = 0.84
    trace_filename = "park24-motion.jsonl"

    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.grade = ParkingGrade()
        self.approach = InclineForwardDrive(self.grade)
        self.maneuver = SmoothSlopeParkingManeuver(self.grade)

    def step(self, msg, st, dt):
        self.grade.observe(st, msg.pose_gnss.pos_z)
        self.maneuver.acceptance["observed_grade"] = self.grade.value
        output = super().step(msg, st, dt)
        rollback = self.approach.rollback or getattr(self.maneuver.forward, "rollback", None)
        if rollback is not None:
            self.maneuver.acceptance["rollback_stop"] = {
                "t_s": rollback[0], "speed_mps": rollback[1], "distance_m": rollback[2],
            }
            output.vc.throttle = 0.0
            output.vc.brake = 0.12
            if abs(st.v) <= 0.045:
                output.vc.gear = GearMode.PARKING
            if msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) <= 0.045:
                output.failure = "坡道持续后溜，已制动并确认 P 挡"
        return output
