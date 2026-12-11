"""Isolated L4 straight-junction handoff to the verified scene 18 controller."""

from dataclasses import replace
import math
from types import SimpleNamespace

import cv2
from metacar import GearMode, VehicleControl
import numpy as np

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .high_speed_cruise import GearOnePlateau, NonlinearHighSpeedController, RouteTwoRegimeDriver
from .l4_forward_envelope import ForwardEnvelope, LINE_MARGIN_M, REACTION_S
from .l4_handoff_speed import (COMFORT_DECEL_MPS2, DEFAULT_ROAD_LIMIT, MEASURED_SPEED_MARGIN,
                               limit_cruise_overshoot, road_limit)
from .l4_settlement import retain_rolling_gear2, rolling_feedback
from .l5_junction_survey import L5GuardedJunctionSurvey
from .path_tools import AdaptivePurePursuit, PathTools
from .signal18_release import SignalRelease18Task, StraightCrossingWitness
from .signal25_camera import signal_mount
from .signal25_exit import ExitTraffic
from .signal_wait_25 import SignalWait25Task
from .tasks import TaskOutput, find_leader, read_speed_limit


class _ProtectedCrossing(ForwardEnvelope):
    def __init__(self, static, body, signal):
        self.path = signal.path
        self.line_s, approach = signal._site
        receiving = signal._downstream
        self.mouth_s = self.path.project(*receiving.path.pts[0])[0]
        self.width = receiving.width
        origin = self.path.point_at(self.line_s)
        end = self.path.point_at(self.mouth_s)
        self.heading = math.atan2(end[1] - origin[1], end[0] - origin[0])
        candidates = [lane for lane in signal._roads[approach].lanes if lane.width > 0 and lane.path_points
                      and math.dist((lane.path_points[-1].x, lane.path_points[-1].y), origin) <= .75]
        if len(candidates) != 1 or not self.line_s < self.mouth_s <= self.line_s + 60.0:
            raise ValueError("停止线和接收车道之间缺少唯一的直行连接")
        self.width = min(self.width, candidates[0].width)
        side_limit = self.width / 2 - body.width / 2 - LINE_MARGIN_M
        span = self.mouth_s - self.line_s
        if side_limit <= 0 or any(
            abs((x - origin[0]) * math.sin(self.heading) - (y - origin[1]) * math.cos(self.heading)) > side_limit
            for i in range(math.ceil(span) + 1)
            for x, y in (self.path.point_at(self.line_s + min(i, span)),)
        ):
            raise ValueError("公开连接路径没有足够的直行整车净空")
        super().__init__(static, body, permitted_stop_roads=(approach, receiving.road_id))

    def lane_at(self, st, candidates=None):
        s, e, _ = self.path.project(st.x, st.y)
        if self.line_s <= s <= self.mouth_s:
            yaw_error = _angle_difference(st.yaw, self.heading)
            half_width = (self.body.width * abs(math.cos(yaw_error))
                          + self.body.length * abs(math.sin(yaw_error))) / 2
            if abs(yaw_error) <= math.radians(12) and abs(e) + half_width + LINE_MARGIN_M <= self.width / 2:
                return "junction", "protected_straight"
            return None
        return super().lane_at(st, candidates)


class _ContinuousExitTraffic(ExitTraffic):
    """Verify receiving-lane visibility with a real camera and SDK depth witness."""

    def __init__(self):
        super().__init__()
        self.frames = ()
        self.last_depth = None

    def evaluate(self, msg, st, origin, yaw, line, lane_width, speed, mast, optics):
        result = super().evaluate(msg, st, origin, yaw, line, lane_width, speed, mast, optics)
        if (result["status"] != "coverage_unverified" or mast is None or not optics.established
                or st.sim_t - optics.road_view > .55 or abs(st.e) > .45):
            return result
        c, s = math.cos(yaw), math.sin(yaw)
        for track in self.tracks:
            car = track.obj
            if (track.t != st.sim_t or track.age < .40 or car.type.name not in {"CAR", "BUS", "TRUCK"}
                    or not all(math.isfinite(v) and v > 0 for v in (car.width, car.height, car.length))):
                continue
            dx, dy = track.x - origin[0], track.y - origin[1]
            depth, offset = dx * c + dy * s, dy * c - dx * s
            if depth - car.length / 2 < result["storage"] + 4. or not lane_width / 2 < abs(offset) <= 1.20 * lane_width:
                continue
            observed = self._visible_vehicle(msg, st, optics, track)
            if observed is not None:
                self.last_depth = car.id, track.x, track.y, st.sim_t, observed
            elif self.last_depth is not None:
                oid, x, y, previous, proof = self.last_depth
                if (car.id == oid and st.sim_t - previous <= .55
                        and math.hypot(track.x - x, track.y - y) <= .50):
                    observed = proof
            if observed is not None:
                result["status"] = "clear"
                result["observed_beyond"] = [round(depth - car.length / 2, 2)]
                result["optical_depth_witness"] = {"obstacle_id": car.id, "along_m": round(depth, 2),
                                                   "offset_m": round(offset, 2), **observed}
                break
        return result

    def _visible_vehicle(self, msg, state, optics, track):
        cams = {camera.id: camera for camera in msg.sensor.ego_rgb_cams}
        for sample in self.frames:
            cam, frame = cams.get(sample.id), sample.frame
            if cam is None or frame is None or frame.shape != (cam.image_height, cam.image_width, 3):
                continue
            point = optics._project(cam, state, (track.x, track.y))
            if point is None:
                continue
            u, ground, depth = point
            width = cam.intrinsic_matrix[0] * track.obj.width / depth
            height = cam.intrinsic_matrix[4] * track.obj.height / depth
            if min(width, height) < 4.:
                continue
            x0, x1 = round(u - width * .55), round(u + width * .55)
            y0, y1 = round(ground - height * .90), round(ground + .8)
            if not (5 <= x0 < x1 <= cam.image_width - 5 and 2 <= y0 < y1 < cam.image_height):
                continue
            patch = cv2.cvtColor(frame[y0:y1, x0 - 5:x1 + 5], cv2.COLOR_BGR2GRAY)
            center, flanks = patch[:, 5:-5], np.concatenate((patch[:, :4], patch[:, -4:]), axis=1)
            surrounding = float(np.median(flanks))
            darkness = center.astype(float) < surrounding - 35.
            if np.count_nonzero(darkness) >= 9 and np.count_nonzero(darkness.sum(axis=1) >= 2) >= 3:
                return {"camera_id": cam.id, "pixel_box": [x0, y0, x1, y1], "range_m": round(depth, 2)}
        return None


class _L4StoppedCameraWitness(StraightCrossingWitness):
    """Keep optical history through zero-speed reporting jitter while the chassis is held."""

    def __init__(self):
        super().__init__()
        self.hold_anchor = self.hold_last = None
        self.stopped_under_brake = False

    def observe(self, msg, st, frames, light, mast, mouth, end, left, half_width):
        car = msg.main_vehicle
        t = st.sim_t
        held = (car.gear in (GearMode.DRIVE, GearMode.PARKING) and car.throttle <= .002
                and car.brake >= .04 and abs(st.v) <= .060
                and all(math.isfinite(value) for value in (t, st.x, st.y, st.yaw)))
        if not held:
            self.hold_anchor = self.hold_last = None
            self.stopped_under_brake = False
        else:
            p = st.x, st.y
            anchor = self.hold_anchor
            if (anchor is None or not 0. < t - self.hold_last <= .12
                    or math.dist(p, anchor[1]) > .022 or abs(_angle_difference(st.yaw, anchor[2])) > .002):
                self.hold_anchor = t, p, st.yaw
                self.stopped_under_brake = False
            elif t - anchor[0] >= .45:
                self.stopped_under_brake = True
            self.hold_last = t
        # Only the image registration gate needs a stationary witness. The
        # caller still uses the measured speed for clearance, braking and crossing.
        sample = replace(st, v=0.) if self.stopped_under_brake else st
        return super().observe(msg, sample, frames, light, mast, mouth, end, left, half_width)


class _DriveHoldSignal(SignalRelease18Task):
    rolling_power = None
    witness_type = _L4StoppedCameraWitness

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.power = NonlinearHighSpeedController(max_pedal_g2=.085)
        self.drive_plateau = GearOnePlateau(throttle_min=.080)
        self._stall_since = None

    def _drive(self, st, dt, v_target):
        driver = self.rolling_power
        car = self.body
        eligible = (self.power.regime == "gear2" and v_target >= 5.55 and self.frame_age <= .075
                    and 0. < dt <= .10 and abs(getattr(car, "steering", math.inf)) <= .065)
        if self.drive_plateau.observe(st, car, eligible):
            self.power.reset()
            self.upper_confirmed = False
            self.shift_probe = self.unresponsive_since = None
            if driver is not None:
                driver.clear_gear2()
        if (driver is not None and not self.launch.ready and self.starting and v_target >= .35
                and self.frame_age <= .075 and self.body.gear == GearMode.DRIVE):
            if st.v < .45:
                steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
                throttle = driver.metered_restart(st, self.body, v_target, steering, 0., dt)
                return VehicleControl(gear=GearMode.DRIVE, throttle=throttle, steering=steering)
            self.launch.ready = self.ctrl.lon._launched = True
            self.ctrl.lon.sync_to(st.v)
        vc = super()._drive(st, dt, v_target)
        if (self.launch.ready and v_target >= 1.5 and st.v < 1.35 and vc.gear == GearMode.DRIVE
                and vc.brake == 0. and 0. < vc.throttle <= .025 and getattr(car, "brake", 0.) <= .005):
            if self._stall_since is None:
                if st.a <= .15:
                    self._stall_since = st.sim_t
            elif st.sim_t - self._stall_since >= 1.2 and st.a < 1.2:
                base = max(vc.throttle, getattr(car, "throttle", 0.))
                vc.throttle = max(vc.throttle, min(.078, base + .12 * min(max(dt, .01), .05)))
        elif st.v >= 1.45 or v_target < 1.0 or vc.brake > 0.:
            self._stall_since = None
        return vc

    def _wait(self, st, dt):
        if self.body.gear != GearMode.DRIVE:
            return super()._wait(st, dt)
        steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
        brake = .065 + min(.032, .025 * abs(st.v))
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=brake, steering=steering))


class _L4ApproachSignal(SignalWait25Task):
    a_stop = 1.35
    minimum_following_gap_m = 7.0

    def _approach_leader(self, msg, st):
        road = self._roads.get(self._site[1]) if self._site else None
        widths = [lane.width for lane in road.lanes if lane.width > 0.] if road is not None else []
        lane_half = max(.5, min(1.35, min(widths, default=3.5) / 2. - .30))
        return find_leader(msg, self.path, st.s, lane_half=lane_half)

    def step(self, msg, st, dt):
        if abs(st.v) < .08 and self.ctrl.lon._launched:
            self.ctrl.lon.reset()
            self.ctrl.lon.sync_to(st.v)
        return super().step(msg, st, dt)


class L4JunctionRelease(L5GuardedJunctionSurvey):
    signal_task_type = _L4ApproachSignal

    def __init__(self):
        super().__init__()
        self.front_stop_buffer_m = SignalRelease18Task.front_stop_buffer_m
        self.observation_seconds = 35.0
        self.release_task = self.crossing_guard = self.approach_guard = None
        self.approach_power = None
        self.approach_geometry = self.approach_pp = self._envelope_cache = None
        self.rolling_cruise = None
        self.public_limit = DEFAULT_ROAD_LIMIT
        self.camera_frames = ()
        self.evidence["mode"] = "l4-protected-junction-release"

    def receive_camera(self, frames):
        self.camera_frames = frames

    def in_release_zone(self, local):
        release = self.release_task
        return release is not None and self.drive_ack_at is not None and local.s >= release._site[0] - 18.0

    def _bind(self, task, msg, st):
        refusal = super()._bind(task, msg, st)
        if refusal:
            return refusal
        probe = self.signal
        limit = min(5.3, task.sp.v_cruise)
        static = SimpleNamespace(route=[SimpleNamespace(x=x, y=y) for x, y in probe.path.pts],
                                 roads=task.static.roads)
        self.release_task = _DriveHoldSignal(probe.path, probe.goal, replace(task.sp, v_cruise=limit), static=static)
        self.release_task.traffic = _ContinuousExitTraffic()
        self.release_task._site = probe._site
        self.release_task._downstream = probe._downstream
        try:
            self.crossing_guard = _ProtectedCrossing(task.static, self.body, self.release_task)
            crossing = RoutePath(_slice(probe.path, probe._site[0] - self.body.length,
                                        self.crossing_guard.mouth_s + self.body.length))
            bad_station = self.crossing_guard.audit_route(crossing, st)
            if bad_station is not None:
                raise ValueError(f"直行连接中整车标线检查未通过，局部 {bad_station:.2f} 米")
        except ValueError as error:
            self.evidence["crossing_geometry_refusal"] = str(error)
            self.release_task = None
            return ""
        self.approach_guard = ForwardEnvelope(task.static, self.body)
        return ""

    def arm_rolling(self, task, msg, st, control, readiness, now, *, gear2=False):
        self.public_limit = road_limit(msg)
        if not rolling_feedback(msg, st) or st.v > self.public_limit + MEASURED_SPEED_MARGIN:
            return False
        output = self._start_stop_line_survey(task, msg, st, control, readiness)
        if not output.failure and self.release_task is not None:
            local = self._state(st)
            if self._stopping_envelope_clear(msg, local, (local.x, local.y, local.yaw)):
                self.rolling_cruise = min(8.5, self.public_limit)
                self.signal.ctrl.lon.sync_to(st.v)
                self.release_task.ctrl.lon.sync_to(st.v)
                if st.v >= .45:
                    self.signal.ctrl.lon._launched = True
                self.drive_request_at = self.drive_ack_at = now
                self.last_state, self.last_clock = local, float(msg.scene_status.used_time)
                self.evidence["junction_rolling_entry"] = self._pose(st, msg)
                self.approach_power = RouteTwoRegimeDriver()
                self.approach_geometry = PathTools(self.signal.path, self.signal.sp.smooth_window)
                self.approach_pp = AdaptivePurePursuit(k_v=0.8, ld_min=6.0, ld_max=15.0, k_steer=6.0, max_steer_rate=0.8)
                self._envelope_cache = None
                if gear2:
                    retain_rolling_gear2(self.approach_power)
                    self.release_task.rolling_power = self.approach_power
                    self.release_task.power.regime = "gear2"
                    self.release_task.upper_confirmed = True
                    self.evidence["rolling_power_regime"] = "gear2"
                return True
        self.signal = self.release_task = self.capture = None
        self.rolling_cruise = None
        return False

    def _keep_drive_hold(self, output, car):
        if (not self.refusal and not output.failure and car.gear == GearMode.DRIVE
                and output.vc.gear == GearMode.PARKING):
            output.vc = VehicleControl(gear=GearMode.DRIVE, brake=.072, steering=output.vc.steering)
        return output

    def _obstacle_message(self, msg, local):
        release = self.release_task
        lane = release._downstream
        _, mast = signal_mount(msg, lane, *lane.path.pts[0], self.crossing_guard.heading)
        if mast is None or not release.optics.arm_clear:
            return msg
        if (local.sim_t - release.optics.last_assembly > .55
                and not (release.cross_permitted or self.evidence.get("junction_crossing_authorized")
                         or getattr(self, "_launch_committed", False))):
            return msg
        # The calibrated camera verified the overhead clearance. The roadside
        # post still participates in the full-body stopping envelope.
        pole = min(mast.length, mast.width) + .30
        obstacles = [obj.model_copy(update={"length": pole, "width": pole}) if obj is mast else obj
                     for obj in msg.obstacles]
        return msg.model_copy(update={"obstacles": obstacles})

    def _stopping_envelope_clear(self, msg, st, pose):
        cache = getattr(self, "_envelope_cache", None)
        sim_t = float(getattr(msg, "sim_time", st.sim_t))
        key = (sim_t, round(pose[0], 4), round(pose[1], 4), round(st.v, 4))
        if cache is not None and cache[0] == key:
            return cache[1]
        distance = abs(st.v) * .16 + st.v**2 / 4.0
        cos_y, sin_y = math.cos(st.yaw), math.sin(st.yaw)
        max_lat = self.body.width / 2 + 1.5
        near = []
        for obj in msg.obstacles:
            dx, dy = obj.pos_x - st.x, obj.pos_y - st.y
            along = dx * cos_y + dy * sin_y
            lat = abs(-dx * sin_y + dy * cos_y)
            pad = max(float(getattr(obj, "length", 0.)), float(getattr(obj, "width", 0.))) / 2 + .6
            if (-self.body.length / 2 - pad <= along <= distance + self.body.length / 2 + pad
                    and lat <= max_lat + pad):
                near.append(obj)
        if len(near) == len(msg.obstacles):
            filtered = msg
        elif hasattr(msg, "model_copy"):
            filtered = msg.model_copy(update={"obstacles": near})
        else:
            filtered = SimpleNamespace(**{k: v for k, v in vars(msg).items() if k != "obstacles"}, obstacles=near)
        clear = super()._stopping_envelope_clear(filtered, st, pose)
        self._envelope_cache = (key, clear)
        return clear

    def _receiving_control(self, release, local, dt, target):
        return release._drive(local, dt, target)

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        release = self.release_task
        if release is None:
            return super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        local = self._state(st)
        self.public_limit = road_limit(msg, self.public_limit)
        if not self.in_release_zone(local):
            pose = (local.x, local.y, local.yaw)
            car = msg.main_vehicle
            dt = local.sim_t - self.last_state.sim_t if self.last_state is not None else 1 / 30
            if (self.signal is not None and self.drive_ack_at is not None and not self.refusal
                    and self.last_state is not None and car.gear == GearMode.DRIVE
                    and abs(local.e) <= .85 and local.v > .08
                    and abs(_angle_difference(local.yaw, self.signal.path.project(*pose[:2])[2])) <= math.radians(15)
                    and not self._stopping_envelope_clear(msg, local, pose)):
                self.last_state, self.last_clock = local, float(msg.scene_status.used_time)
                steer = (self.approach_pp.steering(self.signal.path, self.approach_geometry,
                                                   local.s, local.v, local.yaw, max(.001, dt),
                                                   x=local.x, y=local.y)
                         if self.approach_pp is not None and self.approach_geometry is not None else car.steering)
                return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.09, steering=steer),
                                  note="路口引道前向制动包络等待")
            if self.approach_power is not None:
                zone_distance = max(0., release._site[0] - 18. - local.s - .4 * max(0., local.v))
                self.base_cruise = min(self.rolling_cruise, math.sqrt(max(.5, release.limit - .2)**2 + 2.7 * zone_distance))
            output = super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
            if (not output.failure and self.approach_pp is not None and self.approach_geometry is not None
                    and not self.refusal):
                output.vc.steering = self.approach_pp.steering(
                    self.signal.path, self.approach_geometry, local.s, local.v, local.yaw,
                    max(.001, dt), x=local.x, y=local.y)
            car = msg.main_vehicle
            if (self.approach_power is not None and 0. < dt <= .12 and not self.refusal and not output.failure
                    and car.gear == output.vc.gear == GearMode.DRIVE and output.v_target > 0. and output.vc.brake == 0.):
                if local.v < .45 and self.approach_power.gear2_confirmed:
                    output.vc.throttle = self.approach_power.metered_restart(local, car, output.v_target, output.vc.steering, 0., dt)
                else:
                    output.vc.throttle, output.vc.brake = self.approach_power.step(
                        msg, local, local, car, output, upcoming_target=output.v_target, geometry=self.approach_geometry, dt=dt)
            if (output.v_target > 0. and output.gap is None and local.v > self.base_cruise + .10
                    and self.approach_guard is not None
                    and self.approach_guard.can_stop(msg, local, self.signal.path, local.v,
                                                      reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2)):
                limit_cruise_overshoot(output, local, car, dt)
            return self._keep_drive_hold(output, msg.main_vehicle)

        previous = self.last_state
        dt = local.sim_t - previous.sim_t if previous is not None else 1 / 30
        status = msg.scene_status
        if (self.refusal or not sdk_running or not self._matches(task.elements[self.target_index], status)
                or not 0 < dt <= .20 or not math.isfinite(status.used_time)
                or self.last_clock is not None and status.used_time < self.last_clock
                or status.used_time + 4.0 >= status.time_limit
                or not -.06 <= local.v <= self.public_limit + MEASURED_SPEED_MARGIN or abs(local.e) > .65):
            return self._hold_after_refusal(task, msg, st, now, self.refusal or "路口定位、速度或时钟保护触发")
        self.last_state, self.last_clock = local, status.used_time
        car = msg.main_vehicle
        if self.approach_power is not None and self.approach_power.gear2_confirmed and release.rolling_power is None:
            release.rolling_power = self.approach_power
            release.power.regime = "gear2"
            release.upper_confirmed = True
        posted = read_speed_limit(msg)
        if posted is not None:
            release.limit = min(release.limit, posted * release.sp.speed_ratio)
        if release.rear_clearance is not None and local.s - car.length / 2 >= self.crossing_guard.mouth_s:
            receiving_cruise = min(self.rolling_cruise or 5.3, self.public_limit * release.sp.speed_ratio)
            release.ctrl.lon.v_cruise = receiving_cruise
            target = min(receiving_cruise, release.ctrl.taper_speed(local.d_goal))
            release.body, release.frame_age = car, max(0., dt)
            output = TaskOutput(self._receiving_control(release, local, dt, target), v_target=target, note="L4 路口后接收车道")
            if local.v > receiving_cruise + .10 and self.crossing_guard.can_stop(
                    msg, local, release.path, local.v, reaction_s=REACTION_S + .12, decel=COMFORT_DECEL_MPS2):
                limit_cruise_overshoot(output, local, car, dt)
        else:
            release.traffic.frames = self.camera_frames
            output = release.step_with_camera(msg, local, dt, self.camera_frames)
        output = self._keep_drive_hold(output, car)
        self.signal.signal_context = release.signal_context
        current = release.pending[0] if release.pending is not None else {}
        if "optical_depth_witness" in current:
            self.evidence.setdefault("first_optical_exit_witness", {"sim_t": local.sim_t, **current["optical_depth_witness"]})
        gate = current.get("green_gate")
        if gate is not None and gate["remaining_s"] > gate["required_s"]:
            gates = self.evidence.setdefault("green_launch_samples", [])
            if not gates or gates[-1]["t"] != current["t"]:
                gates.append({"t": current["t"], **gate})
                del gates[:-40]
        report = release.acceptance["signal18_release"]
        self.evidence.update(junction_release=report, last_release_sample=current,
                             gear1_plateau_recoveries=release.drive_plateau.recoveries,
                             junction_crossing_authorized=bool(report["crossing"] and
                                                               report["crossing"]["certified_prior_command"] and
                                                               report["crossing"]["phase"] == "GREEN"))
        permitted = release.cross_permitted or self.evidence["junction_crossing_authorized"]
        if permitted and release.starting:
            self._launch_committed = True
        guard = self.crossing_guard if (permitted or getattr(self, "_launch_committed", False)) else self.approach_guard
        conflict = guard.first_stop_conflict(self._obstacle_message(msg, local), local, release.path, max(local.v, .35))
        if conflict is not None:
            self.evidence["stopping_guard"] = conflict
            release.cross_permitted = False
            output = TaskOutput(VehicleControl(gear=car.gear, brake=.13), note="L4 路口整车制动保护")
        drive_hold = (car.gear == output.vc.gear == GearMode.DRIVE and release.optics.stopped_under_brake
                      and output.v_target == 0. and output.vc.brake >= .04)
        if drive_hold or self.entry._stopped(msg, st) and output.vc.gear == GearMode.PARKING:
            if self.stationary_sdk_since is None:
                self.stationary_sdk_since = local.sim_t
            elif local.sim_t - self.stationary_sdk_since >= self.observation_seconds:
                self.evidence["stationary_dynamic_evidence_complete"] = True
                return self._hold_after_refusal(task, msg, st, now, "完整观测窗内未取得路口通行授权")
        else:
            self.stationary_sdk_since = None
        return output
