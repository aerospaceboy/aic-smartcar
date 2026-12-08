"""Independent scene 08 controller for the public ring route. No simulated time or station triggers."""
import json
import math
import time

from metacar import GearMode, VehicleControl

from .acceptance import RoadObservations
from .parking_plan import VehicleFootprint, to_local
from .passing_feedback import ContinuousEchoFreshness
from .ring08_geometry import MarkingClearance, RingSpeedProfile, traffic_station
from .signal25_power import NonlinearHighSpeedController
from .tasks import RingTurnTask, TaskOutput, read_speed_limit


class RingDeparture:
    """Meter the initial clutch transient once, then build torque continuously to the low-ratio plateau."""

    def __init__(self, damping_speed_mps=1.65):
        self.damping_speed_mps = damping_speed_mps
        self.ready = False
        self.breakaway = None
        self.pedal = self.last_speed = self.filtered_accel = 0.0
        self.start_time = None
        self.damping_until = -math.inf
        self.previous_raw = 0.0
        self.torque_armed = True
        self.mode = "engage"

    def step(self, st, car, dt):
        dt = min(0.055, dt)
        if car.gear != GearMode.DRIVE:
            return 0.0, 0.0
        if self.start_time is None:
            self.start_time = st.sim_t
        previous_speed, self.last_speed = self.last_speed, st.v
        old_accel = self.filtered_accel
        raw_growth = max(0.0, st.a - self.previous_raw)
        self.previous_raw = st.a
        self.filtered_accel += (1 - math.exp(-dt / 0.09)) * (st.a - self.filtered_accel)
        if self.breakaway is None:
            if st.v > 0.008 and previous_speed > 0.003 and st.a > 0.12 and car.throttle >= 0.002:
                self.breakaway = st.sim_t
                self.pedal = 0.003
            else:
                ceiling = min(0.009, 0.0045 + 0.0015 * max(0.0, st.sim_t - self.start_time - 0.40))
                self.pedal = min(ceiling, self.pedal + 0.024 * dt)
                return self.pedal, 0.0
        elapsed = st.sim_t - self.breakaway
        if elapsed < 0.16:
            self.mode = "clutch"
            pressure = min(0.065, 0.035 + 0.009 * max(0.0, st.a + raw_growth))
            return 0.0, pressure if st.a > 0.12 else 0.0

        self.mode = "build"
        anticipated = self.filtered_accel + 1.65 * max(0.0, self.filtered_accel - old_accel)
        # The SDK samples later than clutch torque onset. Brake on the rising edge
        # once and release it as soon as the delayed torque has subsided.
        if st.a < 0.22:
            self.torque_armed = True
        if (self.torque_armed and st.v < self.damping_speed_mps and car.throttle >= 0.004
                and st.a > 0.34 and st.a + 2.4 * raw_growth > 0.95):
            self.torque_armed = False
            self.damping_until = st.sim_t + 0.125
        if st.sim_t < self.damping_until and st.a > 0.10:
            self.pedal = min(self.pedal, 0.0048)
            return 0.0, 0.058 if st.v < 0.90 else 0.042
        if st.a > 3.0 and anticipated > 2.4 and st.v < 2.2:
            self.pedal = min(self.pedal, 0.0043)
            return 0.0, 0.040
        desired = 1.35 if st.v < 1.5 else 1.65
        ceiling = min(0.022, 0.0062 + 0.0036 * max(st.v, 0.0))
        rise_rate = 0.008 if st.v < 1.3 else 0.014
        self.pedal += max(-0.018, min(rise_rate, 0.012 * (desired - anticipated))) * dt
        self.pedal = min(ceiling, max(0.0032, self.pedal))
        self.ready = st.v >= 4.65
        return self.pedal, 0.0


class MeasuredRingTurn(RingTurnTask):
    def __init__(self, path, goal, sp, *, static, directory, causal_clock=False):
        super().__init__(path, goal, sp)
        self.profile = RingSpeedProfile(path, self.tools, sp)
        road = RoadObservations(static, self.key)
        self.markings = MarkingClearance(road.lines)
        self.start = RingDeparture()
        self.power = NonlinearHighSpeedController(max_pedal_g2=0.053)
        self.clock_floor = self.plateau_since = self.shift_probe = self.unresponsive_since = None
        self.echo_clock = ContinuousEchoFreshness() if causal_clock else None
        self.echo_reanchors = 0
        self.stale_since = None
        self.upper_confirmed = False
        self.prior_pose = None
        self.speed_limit = 60 / 3.6
        self.directory = directory
        directory.mkdir()
        geometry = dict(route=path.pts, goal=[goal.x, goal.y], prohibited_segments=road.lines.tolist(),
                        station_m=self.profile.station.tolist(), speed_cap_mps=self.profile.cap.tolist())
        (directory / "geometry.json").write_text(json.dumps(geometry), encoding="utf8")
        self.trace = (directory / "motion.jsonl").open("w", encoding="utf8", buffering=32768)
        self.min_margin = math.inf
        self.contacts = 0

    def traffic_projections(self, x, y, own_progress):
        projection = traffic_station(x, y, self.path.project(x,y), self.path.length, self.path.point_at)
        yield (*projection, own_progress)

    def traffic(self, msg, st, body):
        target = self.speed_limit
        nearest = math.inf
        participants = []
        for obstacle in msg.obstacles:
            kind = obstacle.type.name
            if kind in {"ROAD_MARK", "PARKING_SLOT"}:
                continue
            x, y = obstacle.pos_x, obstacle.pos_y
            length, width = obstacle.length, obstacle.width
            distance = math.hypot(x - st.x, y - st.y)
            if distance > 60 + max(length, width):
                continue
            participants.append([kind, x, y, length, width, obstacle.ori_z, obstacle.vel_x, obstacle.vel_y])
            if min(length, width) <= 0:
                if distance < max(4, st.v * 2):
                    target = 0.0
                continue
            yaw = -math.radians(obstacle.ori_z)
            footprint = VehicleFootprint(length, width)
            corners = footprint.corners(x, y, yaw)
            gap = body.aabb_overlap(to_local((st.x, st.y, st.yaw), corners))
            nearest = min(nearest, gap)
            for lead in (0.0, 0.75, 1.5, 2.25):
                px, py = x + obstacle.vel_x * lead, y + obstacle.vel_y * lead
                for progress, lateral, tangent, own_progress in self.traffic_projections(px, py, st.s):
                    heading = yaw - tangent
                    side = (width * abs(math.cos(heading)) + length * abs(math.sin(heading))) / 2
                    if abs(lateral) > side + body.width / 2 + 0.45:
                        continue
                    along = (length * abs(math.cos(heading)) + width * abs(math.sin(heading))) / 2
                    if progress + along < own_progress - body.length / 2:
                        continue
                    room = progress - along - own_progress - body.length / 2 - 2.0 - 0.35 * st.v
                    target = min(target, math.sqrt(2.4 * max(0.0, room)))
        return target, nearest, participants

    def longitudinal(self, st, car, dt, target, steer, frame_age):
        if target <= 0.05:
            return 0.0, 0.24 if st.v > 0.08 else 0.13
        if frame_age > 0.095:
            brake = 0.032 if 0.12 < st.v < 2.5 and st.a > -0.16 and car.throttle > 0.003 else 0.0
            if self.echo_clock is not None and st.sim_t - self.stale_since >= 0.12:
                # Keep propulsion cut and establish an observable brake hold
                # while the data is unconfirmed. An echo must still bound its age.
                brake = max(brake, 0.054)
            return 0.0, max(brake, 0.04 if st.v > target + 0.2 else 0)
        if not self.start.ready and target >= max(0.35, st.v - 0.08):
            throttle, brake = self.start.step(st, car, dt)
            if self.start.ready:
                self.ctrl.lon._launched = True
                self.ctrl.lon.sync_to(st.v)
                self.ctrl.lon.thr = min(throttle, car.throttle)
            return throttle, brake
        allow = target > 5.20
        if self.power.regime == "gear1" and allow:
            if not (4.65 <= st.v <= 4.84 and abs(st.a) < 1.0):
                self.plateau_since = None
            elif self.plateau_since is None:
                self.plateau_since = st.sim_t
            if self.plateau_since is None or st.sim_t - self.plateau_since < 0.16:
                if st.v < 4.65:
                    throttle, brake, _ = self.ctrl.lon.step(st.v, st.a, target, dt)
                    # Match the measured breakaway pedal before increasing low-ratio torque.
                    throttle = min(throttle, 0.015 + 0.002 * max(0.0, st.v - 2.25),
                                   car.throttle + 0.040 * min(dt, 0.05))
                    self.ctrl.lon.thr = throttle
                    return throttle, brake
                return min(0.024, car.throttle + 0.040 * min(dt, 0.05)), 0.0
        if self.power.regime == "upshift" and allow and 4.68 <= st.v <= 4.83 and abs(st.a) < 0.85:
            if self.power.upshift_cmd < 0.72:
                self.power.upshift_cmd = min(0.72, self.power.upshift_cmd + 1.95 * min(dt, 0.05))
        if st.v > 5.55:
            self.upper_confirmed = True
        if self.power.regime == "gear2" and not self.upper_confirmed and st.v < 4.85 and allow:
            if self.unresponsive_since is None:
                self.unresponsive_since = st.sim_t
            elif st.sim_t - self.unresponsive_since > 0.22:
                self.power.regime = "upshift"
                self.power.upshift_cmd = 0.74
                self.unresponsive_since = None
        else:
            self.unresponsive_since = None
        if self.power.regime == "settle" and self.power.settle_elapsed_s >= 0.10 and allow and st.v < 5.05:
            if self.shift_probe is None:
                self.shift_probe = st.sim_t
            if st.sim_t - self.shift_probe < 0.52:
                self.power.last_thr = min(0.055, 0.023 + 0.12 * (st.sim_t - self.shift_probe))
                return self.power.last_thr, 0.0
        previous = self.power.regime
        throttle, brake = self.power.step(st.v, target, st.a, dt, steer_abs=abs(steer), allow_upshift=allow)
        if previous != "settle" or self.power.regime != "settle":
            self.shift_probe = None
        return (throttle if st.v <= target + 0.22 else 0.0), brake

    def commands(self, msg, st, dt, target, frame_age):
        car = msg.main_vehicle
        steer = self.pp2.steering(self.path, self.tools, st.s, st.v, st.yaw, dt, st.x, st.y)
        if not self.start.ready:
            steering_limit = min(1.0, 0.28 + 0.19 * max(0.0, st.v))
            steer = max(-steering_limit, min(steering_limit, steer))
            self.pp2.prev_steer = steer
        throttle, brake = self.longitudinal(st, car, dt, target, steer, frame_age)
        command = VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steer)
        return TaskOutput(command, v_target=target, speed_limit=self.speed_limit)

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        body = VehicleFootprint(car.length, car.width)
        now = time.monotonic()
        offset = now - st.sim_t
        self.clock_floor = offset if self.clock_floor is None else min(offset, self.clock_floor + 0.0008 * dt)
        if self.echo_clock is not None:
            sent_at = self.echo_clock.confirmed_send_time(car, st.sim_t, now, st=st)
            if sent_at is not None and sent_at - st.sim_t > self.clock_floor:
                self.clock_floor = sent_at - st.sim_t
                self.echo_reanchors += 1
        frame_age = max(0.0, offset - self.clock_floor)
        if frame_age <= 0.095:
            self.stale_since = None
        elif self.stale_since is None:
            self.stale_since = st.sim_t
        sign = read_speed_limit(msg)
        if sign is not None:
            self.speed_limit = min(60 / 3.6, sign)
        traffic_cap, gap, participants = self.traffic(msg, st, body)
        margin = self.markings.at(st.x, st.y, st.yaw, car.length, car.width)
        yaw_rate = 0.0 if self.prior_pose is None else math.remainder(st.yaw - self.prior_pose, 2 * math.pi) / dt
        self.prior_pose = st.yaw
        distance = max(0.0, st.v) * 0.26
        next_yaw = st.yaw + 0.26 * yaw_rate
        heading = (st.yaw + next_yaw) / 2
        predicted = self.markings.at(st.x + distance * math.cos(heading), st.y + distance * math.sin(heading),
                                     next_yaw, car.length, car.width)
        reserve = min(margin, predicted)
        boundary_cap = self.sp.v_cruise
        if reserve < 0.42:
            boundary_cap = min(boundary_cap, 3.6 + max(0.0, reserve - 0.12) * 9.0)
        if reserve <= 0.065:
            boundary_cap = 0.0
        target = min(self.profile.target(st.s, st.v), self.ctrl.taper_speed(st.d_goal), traffic_cap, boundary_cap)
        decision = self.commands(msg, st, dt, target, frame_age)
        command = decision.vc
        steer, throttle, brake = command.steering, command.throttle, command.brake
        self.min_margin = min(self.min_margin, margin)
        self.contacts += gap <= 0
        row = dict(t=st.sim_t, v=st.v, a=st.a, s=st.s, e=st.e, x=st.x, y=st.y, yaw=st.yaw,
                   length=car.length, width=car.width, margin=margin, predicted_margin=predicted, target=decision.v_target,
                   geometry_target=self.profile.target(st.s, st.v), boundary_cap=boundary_cap, traffic_cap=traffic_cap,
                   remaining=st.d_goal, clearance=None if not math.isfinite(gap) else gap,
                   phase=self.power.regime if self.start.ready else self.start.mode, frame_age=frame_age,
                   left_blinker=command.left_blinker_on,right_blinker=command.right_blinker_on,
                   waiting_for_rear=getattr(self,"waiting_for_rear",False),
                   throttle=throttle, brake=brake, steer=steer, throttle_feedback=car.throttle,
                   brake_feedback=car.brake, limit=self.speed_limit, obstacles=participants,
                   utc_epoch_s=time.time(), velocity_xyz=[msg.pose_gnss.vel_x, msg.pose_gnss.vel_y, msg.pose_gnss.vel_z])
        self.trace.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        decision.note += f" {row['phase']} marking={margin:.3f} age={frame_age:.3f}"
        return decision

    def finish_evidence(self):
        self.trace.close()
        proof = dict(min_prohibited_clearance_m=self.min_margin, contact_frames=self.contacts)
        if self.echo_clock is not None:
            proof["causal_clock_reanchors"] = self.echo_reanchors
        return proof

    def record_control_sent(self, control, car, sim_t, sent_at):
        self.echo_clock.record(control, car, sim_t, sent_at)
