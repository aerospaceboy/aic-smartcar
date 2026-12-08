"""Slope parking candidate using measured chassis grade and guarded low-speed actuation."""
import math

from metacar import GearMode, VehicleControl

from .park21_service import ContinuousForwardDrive, ParkingDrive, clip
from .park22_service import SmoothParallelManeuver, SmoothParallelTask
from .parking_maneuver import ParkingManeuver, _axle_pose
from .parking_parallel import SlopeParallelPastTask
from .passing_feedback import ContinuousEchoFreshness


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
    def __init__(self, grade, *, terminal=False, meter_terminal_release=False):
        super().__init__()
        self.grade = grade
        self.terminal = terminal
        self.meter_terminal_release = meter_terminal_release
        self.on_incline = False
        self.filtered_incline_a = 0.0
        self.filtered_incline_v = 0.0
        self.traction_trim = 0.0
        self.raw_incline_a = 0.0
        self.torque_relief = 0.0
        self.trim_brake_armed = True
        self.trim_started = None
        self.trim_pressure = 0.0
        self.near_stage_end = False
        self.rollback = None
        self.last_chassis = None
        self.longitudinal_m = 0.0
        self.high_water_m = 0.0
        self.hill_hold_timed_out = False
        self.hill_start = None
        self.hill_pressure = 0.0
        self.hill_torque_since = None
        self.hill_transfer = False
        self.hill_departure_confirmed = False
        self.hill_bridge_pressure = 0.0

    def launch_limits(self):
        return 0.0089, 0.0046

    def begin_hill_hold(self, st, car):
        self.hill_start = st.sim_t
        self.hill_pressure = car.brake
        self.hill_bridge_pressure = min(0.066, car.brake)
        self.hill_torque_since = None
        self.hill_transfer = False
        self.hill_departure_confirmed = False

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
        if self.hill_start is None and car.brake >= 0.048 and abs(st.v) <= 0.055:
            self.begin_hill_hold(st, car)
        if self.hill_start is not None and self.hill_pressure > 0.0:
            # Keep the ordinary shift bridge and finish the service release
            # using measured forward motion instead of brake position alone.
            full_torque = clip(holding + 0.0025, 0.0, 0.0170)
            torque = full_torque if self.hill_transfer else 0.62 * full_torque
            if car.throttle >= torque - 0.001:
                if self.hill_torque_since is None:
                    self.hill_torque_since = st.sim_t
                if st.sim_t - self.hill_torque_since >= 0.13:
                    if self.hill_transfer:
                        departure_speed = 0.054 if self.terminal else 0.085
                        if st.v >= departure_speed and st.a > 0.0 and car.brake <= 0.034:
                            self.hill_departure_confirmed = True
                        if self.hill_departure_confirmed:
                            self.hill_pressure = max(0.0, self.hill_pressure - 0.20 * dt)
                        elif self.terminal and self.hill_pressure <= 0.028:
                            # A fixed residual pressure can pin the car at the
                            # lower reversal. Meter it down with torque present,
                            # adding pressure back only for measured rollback.
                            pressure_rate = 0.16 if st.v < -0.045 and st.a <= 0.0 else -0.11
                            self.hill_pressure = clip(self.hill_pressure + pressure_rate * dt, 0.0, 0.030)
                        else:
                            self.hill_pressure = max(0.021, self.hill_pressure - 0.27 * dt)
                            if self.hill_pressure <= 0.021 and st.v < -0.045:
                                self.hill_pressure = min(0.032, self.hill_pressure + 0.25 * dt)
                    else:
                        self.hill_pressure = max(self.hill_bridge_pressure, self.hill_pressure - 0.26 * dt)
                        if self.hill_pressure <= self.hill_bridge_pressure:
                            self.hill_transfer = True
                            self.hill_torque_since = None
            else:
                self.hill_torque_since = None
            if st.sim_t - self.hill_start >= 1.24 and self.hill_pressure > 0.0:
                self.hill_hold_timed_out = True
                self.rollback = (st.sim_t, st.v, lost)
                return 0.0, 0.12
            self.pedal = torque
            return torque, self.hill_pressure
        self.filtered_incline_a += (1.0 - math.exp(-dt / 0.24)) * (st.a - self.filtered_incline_a)
        self.filtered_incline_v += (1.0 - math.exp(-dt / 0.28)) * (st.v - self.filtered_incline_v)
        velocity_error = target - self.filtered_incline_v - 0.12 * self.filtered_incline_a
        self.traction_trim = clip(self.traction_trim + 0.0025 * velocity_error * dt, -0.0034, 0.0038)
        checked_breakaway = 0.044 if self.terminal else 0.095
        building_motion = self.hill_start is not None and self.high_water_m < checked_breakaway
        moving_cap = min(0.0141, 0.0098 + 0.025 * grade)
        breakaway_cap = 0.0154 if self.terminal else 0.0166
        torque_ceiling = breakaway_cap if building_motion else moving_cap
        demand = clip(holding + 0.0041 * velocity_error + self.traction_trim, 0.0, torque_ceiling)
        if building_motion and st.v < 0.16:
            demand = max(demand, min(torque_ceiling, holding + 0.0030))
        self.pedal += clip(demand - self.pedal, -0.017 * dt, 0.009 * dt)
        growth = max(0.0, st.a - self.raw_incline_a)
        self.raw_incline_a = st.a
        # Keep the drive loaded while reducing torque ahead of the delayed
        # peak. Avoid switching to the service brake for each wheel-speed pulse.
        surge = st.a + 2.0 * growth
        recovering_from_roll = not building_motion and -0.15 < st.v < -0.035 and st.a > 0.24 and growth > 0.65
        if recovering_from_roll:
            self.torque_relief = max(self.torque_relief, 0.0060)
        elif car.throttle > 0.008 and st.a > 0.24 and surge > 1.65:
            relief_cap = 0.0044 if building_motion else 0.0072
            self.torque_relief = max(self.torque_relief, min(relief_cap, 0.0024 * (surge - 1.35)))
        elif st.a < 0.30:
            self.torque_relief = max(0.0, self.torque_relief - 0.066 * dt)

        short_trim_zone = self.terminal or building_motion or self.near_stage_end
        if st.a < 0.18:
            self.trim_brake_armed = True
        trigger_speed = -0.12 if self.terminal or building_motion else -0.070
        trigger_surge = 3.85 if self.terminal else 4.15
        hold_s = 0.068 if self.terminal else 0.052
        # Re-engagement can start before speed crosses zero. Detect the
        # forward acceleration reversal while there is still time to brake.
        climbing_from_roll = building_motion and st.v < 0.0 and st.a > 0.20 and growth > 0.75
        forecast_peak = st.a > 1.10 and surge > trigger_surge
        if (short_trim_zone and self.trim_brake_armed and st.v >= trigger_speed
                and (climbing_from_roll or forecast_peak) and car.throttle >= 0.009):
            self.trim_brake_armed = False
            self.trim_started = st.sim_t
            self.trim_pressure = (
                0.033 if climbing_from_roll
                else clip(0.025 + 0.0028 * (surge - trigger_surge), 0.025, 0.034)
            )
        if st.v > target + 0.46:
            brake = clip(0.068 * (st.v - target - 0.28), 0.0, 0.047)
            return 0.0, brake
        trimming = self.trim_started is not None and st.sim_t - self.trim_started <= hold_s
        traction = max(0.0048, self.pedal - self.torque_relief)
        if self.terminal and self.trim_started is not None and st.sim_t - self.trim_started <= hold_s + 0.065:
            # Keep the driveline loaded during the short pressure transient
            # so the grade cannot arrest the final uphill seat.
            if target > 0.0 and trigger_speed <= st.v < 0.40 and car.brake < 0.035:
                pressure = self.trim_pressure if trimming and st.a > 0.20 else 0.0
                bridge = max(traction, min(breakaway_cap, holding + 0.0005))
                if self.meter_terminal_release and st.a > 0.20:
                    # Once forward acceleration is rising, ease the applied
                    # torque before the delayed clutch response reaches its peak.
                    relief = clip(0.00125 * (surge - 1.4), 0.0, 0.0045)
                    bridge = min(bridge, max(0.0048, holding - relief))
                return bridge, pressure
        if trimming and st.v >= trigger_speed and st.a > 0.20:
            return 0.0, self.trim_pressure
        return (traction if car.brake < 0.012 else 0.0), 0.0


class SmoothSlopeParkingManeuver(SmoothParallelManeuver):
    max_lane_offset_m = 0.05
    adjustment_lengths_m = ((3.5, 1.65), (3.5, 1.85))
    # Let the complete swept-route and 33 m budgets adjudicate centimetric
    # variation of the stationary point on the incline.
    max_early_m = 13.25

    def __init__(self, grade, *, meter_terminal_release=False):
        super().__init__()
        self.stop_past_m = 4.15
        self.grade = grade
        self.meter_terminal_release = meter_terminal_release
        self.shift_origin = None
        self.neutral_started = None
        self.neutral_quiet = None
        self.releasing_neutral_since = None
        self.chassis = None
        self.parked_selection = False
        self.secure_started = None
        self.secure_quiet = None

    def _brake(self, gear):
        if gear == GearMode.NEUTRAL:
            return VehicleControl(gear=GearMode.NEUTRAL, brake=0.14)
        return super()._brake(gear)

    def _staging_hold_command(self):
        # Keep the pressure transition continuous while the isolated driveline
        # is still coming to rest. The protective brake paths remain immediate.
        brake = clip(self.feedback.brake + 0.47 * self.frame_dt, 0.043, 0.14)
        return VehicleControl(gear=GearMode.NEUTRAL, brake=brake)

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
        control, done = super().step(msg, st, dt, goal)
        terminal_roll = (
            control is not None and self.plan is not None and self.index == len(self.plan) - 1
            and not self.failure and not self.marking_stopped
            and 0.0 <= st.v <= 0.28
            and self.acceptance.get("position_error_m", math.inf) <= 0.145
            and self.acceptance.get("footprint_margin_m", -1.0) > 0.045
            and self.acceptance.get("heading_error_deg", math.inf) <= 3.0
        )
        if (self.parked_selection or self.secure_started is not None or terminal_roll or
                (self.note.startswith("park hold") and control is not None
                 and (msg.main_vehicle.gear == GearMode.PARKING
                      or self.acceptance.get("position_error_m", math.inf) <= 0.145))):
            return self._secure_in_slot(msg.main_vehicle, st, control)
        if (control is not None and self.note.startswith("park hold")
                and self.plan is not None and self.index == len(self.plan) - 1
                and msg.main_vehicle.gear == GearMode.DRIVE and not self.failure):
            clearance = self.acceptance.get("min_obstacle_clearance_m")
            if clearance is None or clearance < 0.20:
                self.failure = "驻车交接前无法确认低速调整的障碍净空"
                return self._brake(msg.main_vehicle.gear), False
            segment = self.plan[self.index]
            pose = _axle_pose((st.x, st.y, st.yaw), self.axle_offset)
            control, _ = self._track(st, segment, pose)
            self.note = "坡道终点：继续低速驶向驻车交接余量"
            return control, False
        if control is not None and control.gear == GearMode.NEUTRAL and self.plan is None:
            self.note = "坡道预对齐：核验 N 挡制动保持"
        if (control is not None and self.stationary is not None and self.plan is None
                and not self.failure and not self.marking_stopped and control.gear == GearMode.DRIVE
                and self.grade.value > 0.055 and control.brake > 0.038):
            speed = abs(st.v)
            gap = self.stationary["last_feedback"]["closest_obstacle_m"]
            need = 1.25 + 0.32 * speed + speed**2 / (2.0 * 1.10) + 0.09
            if gap is not None and gap > need:
                control.brake = 0.038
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
            return VehicleControl(gear=car.gear, brake=clip(0.025 + 0.052 * abs(st.v), 0.025, 0.063)), False
        return self._staging_hold_command(), False

    def _track(self, st, segment, pose):
        if segment.gear == "D" and isinstance(self.forward, InclineForwardDrive):
            self.forward.near_stage_end = math.dist(pose[:2], segment.end_pose[:2]) < 1.45
        control, at_end = super()._track(st, segment, pose)
        if segment.gear == "D" and self.grade.value > 0.055 and not self.failure and control.brake < 0.12:
            speed = abs(st.v)
            if at_end:
                control.brake = min(control.brake, 0.018 + 0.038 * speed)
            elif self.index == len(self.plan) - 1 and speed > 0.20:
                end = segment.end_pose
                distance = (end[0] - pose[0]) * math.cos(end[2]) + (end[1] - pose[1]) * math.sin(end[2])
                predicted = speed + 0.11 * max(0.0, st.a)
                if 0.0 < distance < 0.52 and 0.14 * predicted + predicted**2 / 3.6 > distance + 0.030:
                    control.throttle = 0.0
                    control.brake = max(control.brake, clip(0.02 + 0.035 * speed, 0.02, 0.046))
        return control, at_end

    def _uphill_neutral_hold(self, observed, speed):
        if self.neutral_started is None:
            if observed != GearMode.PARKING:
                return None
            self.neutral_started = self.chassis.sim_t
        if self.neutral_quiet is None or self.chassis.sim_t - self.neutral_quiet < 0.19:
            if (observed == GearMode.NEUTRAL and speed <= 0.045
                    and self.feedback.brake >= 0.11 and self.feedback.throttle <= 0.002):
                if self.neutral_quiet is None:
                    self.neutral_quiet = self.chassis.sim_t
            else:
                self.neutral_quiet = None
            if self.chassis.sim_t - self.neutral_started > 1.05:
                self.failure = "坡道起步前的 N 挡制动保持未通过"
            return VehicleControl(gear=GearMode.NEUTRAL if speed <= 0.065 else observed, brake=0.14)
        return None

    def _gear_interlock(self, gear, observed, speed, dt):
        if gear != self.travel_gear:
            self.travel_gear = gear
            self.shift_origin = (self.chassis.x, self.chassis.y)
            self.neutral_started = self.neutral_quiet = None
            self.releasing_neutral_since = None
            terminal = gear == GearMode.DRIVE and self.index + 1 == len(self.plan)
            self.forward = InclineForwardDrive(self.grade, terminal=terminal,
                                               meter_terminal_release=self.meter_terminal_release)
            self.motion = ParkingDrive()
        control = self._uphill_neutral_hold(observed, speed) if gear == GearMode.DRIVE and self.grade.value > 0.065 else None
        if control is None and observed == GearMode.NEUTRAL and self.shift_origin is not None:
            now = self.chassis.sim_t
            if self.releasing_neutral_since is None:
                self.releasing_neutral_since = now
            distance = math.dist(self.shift_origin, (self.chassis.x, self.chassis.y))
            if distance > 0.075 or now - self.releasing_neutral_since > 1.20:
                self.failure = "坡道卸载阶段未能确认稳定位置或制动反馈"
                return VehicleControl(gear=observed, brake=0.14)
            if speed > 0.050:
                self.note = "坡道换挡：增压保持，等待车身停止"
                return VehicleControl(gear=observed, brake=0.14)
            if self.feedback.brake > 0.067:
                self.note = "坡道换挡：保持 N 挡并逐步卸至行驶档交接压力"
                pressure = max(0.060, self.feedback.brake - 0.39 * dt)
                return VehicleControl(gear=observed, brake=pressure)
        if control is None:
            control = ParkingManeuver._gear_interlock(self, gear, observed, speed, dt)
            if control is not None and speed >= 0.09:
                control.brake = max(control.brake, 0.12)
        if control is None:
            self.shift_origin = None
            return None
        if self.shift_origin is not None:
            displacement = math.dist(self.shift_origin, (self.chassis.x, self.chassis.y))
            if displacement > 0.080:
                self.failure = "坡道换挡未确认前发生持续位移"
                control.gear = observed
                control.brake = 0.12
        if speed >= 0.09:
            control.brake = max(control.brake, 0.12)
        return control


class SmoothSlopeParkingTask(SmoothParallelTask):
    title = "24 斜坡泊车坡度反馈控制"
    scene_names = SlopeParallelPastTask.scene_names
    manages_completion = True
    approach_cruise = 0.84
    trace_filename = "park24-motion.jsonl"

    def __init__(self, path, goal, sp, *, static, directory,
                 meter_terminal_release=False, hold_stale_incline=False):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.grade = ParkingGrade()
        self.approach = InclineForwardDrive(self.grade)
        self.maneuver = SmoothSlopeParkingManeuver(self.grade, meter_terminal_release=meter_terminal_release)
        self.hold_stale_incline = hold_stale_incline
        self.stale_hold_drive = None
        self.stale_hold_confirmed_at = None
        self.echo_clock = ContinuousEchoFreshness() if hold_stale_incline else None
        self.echo_reanchors = 0

    def record_control_sent(self, control, car, sim_t, sent_at):
        self.echo_clock.record(control, car, sim_t, sent_at)

    def _measure_frame_age(self, st, car, dt, now):
        age = super()._measure_frame_age(st, car, dt, now)
        if self.echo_clock is None:
            return age
        sent_at = self.echo_clock.confirmed_send_time(car, st.sim_t, now, st=st)
        if sent_at is not None and sent_at - st.sim_t > self.clock_floor:
            self.clock_floor = sent_at - st.sim_t
            self.echo_reanchors += 1
            self.maneuver.acceptance["causal_frame_age_reanchors"] = self.echo_reanchors
            return now - sent_at
        return age

    def _limit_stale_control(self, st, car, out, age):
        vc = out.vc
        requested_propulsion = vc.throttle > 0.0
        super()._limit_stale_control(st, car, out, age)
        if not self.hold_stale_incline:
            return
        drive = self.approach if out.note == "park SDK lane-center approach" else self.maneuver.forward
        if (out.failure or vc.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE or vc.brake >= 0.12
                or not isinstance(drive, InclineForwardDrive) or drive.rollback is not None):
            self.stale_hold_drive = None
            self.stale_hold_confirmed_at = None
            return
        if self.stale_hold_drive is not drive:
            self.stale_hold_drive = None
            self.stale_hold_confirmed_at = None
            if (self.grade.value < 0.055 or abs(st.v) > 0.40
                    or age <= self.stale_frame_age_s or not requested_propulsion):
                return
            self.stale_hold_drive = drive

        # Removing all drive near zero speed on an incline needs a service hold.
        # Release only through the existing brake-to-drive handoff.
        vc.throttle = 0.0
        vc.brake = max(vc.brake, 0.060)
        out.note += " | incline hold during stale SDK feedback"
        confirmed = (age <= 0.085 and car.brake >= 0.048 and car.throttle <= 0.002
                     and abs(st.v) <= 0.055 and abs(st.a) <= 0.55)
        if not confirmed:
            self.stale_hold_confirmed_at = None
        elif self.stale_hold_confirmed_at is None:
            self.stale_hold_confirmed_at = st.sim_t
        elif st.sim_t - self.stale_hold_confirmed_at >= 0.030:
            drive.begin_hill_hold(st, car)
            self.stale_hold_drive = None
            self.stale_hold_confirmed_at = None

    def step(self, msg, st, dt):
        self.grade.observe(st, msg.pose_gnss.pos_z)
        self.maneuver.acceptance["observed_grade"] = self.grade.value
        output = super().step(msg, st, dt)
        drive = self.approach if self.approach.rollback is not None else self.maneuver.forward
        rollback = getattr(drive, "rollback", None)
        if rollback is not None:
            hold_timeout = drive.hill_hold_timed_out
            event = "hill_hold_timeout" if hold_timeout else "rollback_stop"
            self.maneuver.acceptance[event] = {
                "t_s": rollback[0], "speed_mps": rollback[1], "distance_m": rollback[2],
            }
            output.vc.throttle = 0.0
            output.vc.brake = 0.12
            if abs(st.v) <= 0.045:
                output.vc.gear = GearMode.PARKING
            if msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) <= 0.045:
                output.failure = ("坡道制动交接未确认前进，已制动并确认 P 挡" if hold_timeout
                                  else "坡道持续后溜，已制动并确认 P 挡")
        return output
