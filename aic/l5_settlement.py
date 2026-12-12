"""Candidate L5 training dispatch using public element identity and verified route handoffs."""

from copy import copy, deepcopy
import math
from dataclasses import replace
from time import monotonic
from types import SimpleNamespace

import cv2
import numpy as np
from metacar import GearMode, ObstacleType, VehicleControl

from .continuous import _GOAL_TOL, _VERTICAL_PARKING_NAMES, _angle_difference, _slice
from .geometry import RoutePath
from .controller import VehicleState
from .high_speed_cruise import RegimeAdaptiveLongitudinal
from .l4_axle_geometry import AxleCenterPath, smooth_axle_link
from .l4_forward_envelope import OBSTACLE_MARGIN_M, ForwardEnvelope, MarkedLaneChangeEnvelope
from .l4_handoff_speed import MotionClockPair, ROLLING_WINDOW_S
from .l4_junction_release import L4JunctionRelease, _ContinuousExitTraffic
from .l4_road_profile import PROFILED_ROADS, LinkedRoadEnvelope, build_road_profile, prepare_road_profiles
from .lower_junction_turn import UnsignedJunctionDrive, centered_receiving_lane, unsigned_profile
from .l4_roundabout_handoff import L4RoundaboutDrive, prepare_roundabout_profile
from .l4_settlement import ConnectedRouteEntry, L4Settlement, _ElementDrive, _L4EmergencyStopDrive, _NaturalRetry, _SkipTransition, rolling_control, rolling_feedback
from .l4_skip_policy import Refusal
from .overtake_task import _project
from .params import VEH_LEN, VEH_W
from .continuous_park23 import ContinuousSweptParking
from .parking_maneuver import NON_SOLID, obstacle_shapes
from .parking_plan import VehicleFootprint, to_local
from .parking_marking import _oriented_border, _signed_clearance
from .park23_space import AXLE_OFFSET, approach, axle_pose
from .path_tools import AdaptivePurePursuit, PathTools, project_segment
from .route_epoch_recovery import ParkedWindow, RouteEpochRecovery
from .tasks import TaskOutput


class _L5ClockPair(MotionClockPair):
    def __init__(self, pair, received_at):
        self.prior = pair.prior
        self.error = pair.error
        self.received_at = received_at

    def expired(self, st):
        # A second timestamp can account for the remaining motion after the
        # first correction. Bound both elapsed time and outstanding travel.
        budget = .05 + .10 * max(abs(st.v), self.prior["speed_mps"])
        return st.sim_t - self.prior["detected_t"] >= .26 or abs(self.error) > budget


class _L5TimedDrive(_ElementDrive):
    """Pair a delayed public position with the next SDK timestamp."""

    pair_two_receive_gaps = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.preceding_receive_gap = 0.
        self.preceding_sdk_gap = 0.
        self.unverified_timing_stop = None
        self.timing_parked = ParkedWindow()

    def _remember_motion(self, st, raw, now):
        if self.last_motion is not None:
            self.preceding_receive_gap = now - self.last_frame_wall
            self.preceding_sdk_gap = st.sim_t - self.last_sim
        super()._remember_motion(st, raw, now)

    def _check_position_timing(self, msg, st, dt, wall_gap=0.):
        pending = self.position_timing
        received_at = self.last_frame_wall + wall_gap
        if pending is not None and (not 0. < wall_gap <= .16
                                    or received_at - pending.received_at > .32
                                    or st.sim_t - pending.prior["detected_t"] > .26):
            return TaskOutput(VehicleControl(gear=msg.main_vehicle.gear, brake=.13),
                              failure="SDK position timing did not recover")
        allowance = None
        prior = self.last_motion
        if (self.position_timing is None and .075 <= self.preceding_receive_gap <= .16
                and 0. < wall_gap <= .08 and .025 <= dt <= .06 and prior is not None):
            # Use the just-observed backlog to bound the provisional sample.
            # The parent still checks direction, the full swept body and the
            # braking forecast before it creates a timestamp pair.
            backlog = self.preceding_receive_gap
            if self.pair_two_receive_gaps and .025 <= self.preceding_sdk_gap <= .06:
                # Use two measured receive intervals, excluding the SDK step
                # already covered by the preceding pose. The existing
                # maximum allowance and subsequent clock check still apply.
                backlog += max(0., wall_gap - self.preceding_sdk_gap)
            allowance = min(backlog, dt + .075)
        hold = super()._check_position_timing(msg, st, dt, wall_gap, timing_allowance=allowance)
        if pending is None and self.position_timing is not None:
            self.position_timing = _L5ClockPair(self.position_timing, received_at)
        return hold

    def step(self, msg, st, now):
        car = msg.main_vehicle
        raw = float(msg.scene_status.used_time)
        timing_failure = "Stopping corridor unverified during an SDK position timing gap"
        if self.unverified_timing_stop is None:
            result, refusal = super().step(msg, st, now)
            if result.failure != timing_failure:
                return result, refusal
            self.unverified_timing_stop = st.sim_t, now
            self._remember_motion(st, raw, now)
            self.pose_timing_evidence.append({"detected_t": round(st.sim_t, 3), "xy_m": [st.x, st.y],
                                              "speed_mps": st.v, "reason": timing_failure})
            return replace(result, failure="", note=timing_failure), None
        dt = st.sim_t - self.last_sim
        dx = math.dist(self.last_position, (st.x, st.y))
        brake = VehicleControl(gear=car.gear, brake=.13)
        begin_sim, begin_wall = self.unverified_timing_stop
        if (not all(map(math.isfinite, (st.x, st.y, st.yaw, st.v, st.a, raw, dt, car.throttle, car.brake)))
                or not 0. < dt <= .20 or not 0. < raw - self.last_clock <= .20
                or dx > .25 + max(abs(st.v), abs(self.last_motion.v)) * dt
                or st.sim_t - begin_sim > 6. or now - begin_wall > 8.):
            return TaskOutput(brake, failure=timing_failure), None
        self._remember_motion(st, raw, now)
        if abs(st.v) < .06 and car.throttle <= .002:
            brake = VehicleControl(gear=GearMode.PARKING)
        self.timing_parked.add(now, st, RouteEpochRecovery._park_feedback(msg, st), raw)
        if self.timing_parked.ready(.35, 6):
            path = getattr(self.controller, "entry_stop_path", self.controller.path)
            guard = getattr(self.controller, "entry_guard", self.guard)
            local = replace(st, s=path.project(st.x, st.y)[0])
            if self.guard.legal_footprint(st) and guard.can_stop(msg, local, path, 0.):
                self.pose_timing_evidence[-1]["parked_and_clear_t"] = round(st.sim_t, 3)
                return TaskOutput(brake, note=timing_failure), Refusal.ROUTE_UNVERIFIED
            return TaskOutput(brake, failure=timing_failure), None
        return TaskOutput(brake, note=timing_failure), None


class _ServiceRoadTimedDrive(_L5TimedDrive):
    pair_two_receive_gaps = True


class _L5SlopeStopDrive(_L4EmergencyStopDrive):
    """Transfer a moving slope approach into the existing terminal stop controller."""

    grade_origin = None
    grade = 0.

    def step(self, msg, st, dt):
        fallback = self.fallback
        if fallback is not None and isinstance(fallback.ctrl.lon, RegimeAdaptiveLongitudinal):
            fallback.ctrl.lon.v_cruise = min(fallback.ctrl.lon.v_cruise, self.ctrl.lon.v_cruise)
            fallback.ctrl.lon.observe_drive_feedback(msg.main_vehicle, st.v, st.a)
        out = super().step(msg, st, dt)
        if (fallback is None and self.fallback is not None and self.fallback.hold is None
                and self.tracker._last is None and self.ctrl.lon._launched and out.v_target > 0.
                and msg.main_vehicle.gear == GearMode.DRIVE and st.v > .06):
            # The usual StopTask starts with a stationary launch sequence.
            # Here the vehicle is already climbing with confirmed drive feedback.
            self.fallback.ctrl.lon = deepcopy(self.ctrl.lon)
            out = self.fallback.step(msg, st, dt)
        self._maintain_uphill_drive(msg, st, dt, out)
        return out

    def _maintain_uphill_drive(self, msg, st, dt, out):
        height = getattr(getattr(msg, "pose_gnss", None), "pos_z", math.nan)
        if not all(map(math.isfinite, (height, st.s, st.sim_t, st.v, st.a))):
            self.grade_origin = None
            self.grade = 0.
            return
        sample = st.s, height, st.sim_t
        if self.grade_origin is None:
            self.grade_origin = sample
            return
        old_s, old_height, old_time = self.grade_origin
        travel, elapsed = st.s - old_s, st.sim_t - old_time
        if not 0. < elapsed <= .90 or not -.02 <= travel <= 2.:
            self.grade_origin = sample
            self.grade = 0.
        elif travel >= .25:
            self.grade = (height - old_height) / travel
            self.grade_origin = sample
        car = msg.main_vehicle
        fallback = self.fallback
        lon = self.ctrl.lon if fallback is None else fallback.ctrl.lon
        # Once the extra pedal is verified, keep it during the terminal
        # speed taper while the vehicle is still decelerating uphill.
        pedal_applied = .123 <= car.throttle <= .145 and st.a < 0.
        speed_deficit = .20 if pedal_applied else .45
        if (self.stopper is None and (fallback is None or fallback.hold is None)
                and self.tracker._last is None and out.gap is None
                and isinstance(lon, RegimeAdaptiveLongitudinal) and lon.mode == "gear2"
                and .10 <= self.grade <= .27 and .12 < st.v < 4.60 and st.a < .25
                and out.v_target - st.v > speed_deficit and 0. < out.vc.throttle < .145 and not out.failure
                and car.gear == out.vc.gear == GearMode.DRIVE and car.brake <= .002 and out.vc.brake == 0.
                and 0. <= car.throttle <= .145 and 0. < dt <= .20):
            # Increase only while the measured slope and drivetrain still need torque.
            out.vc.throttle = max(out.vc.throttle, min(.145, car.throttle + .20 * min(dt, .05)))


class _RampDriveEngagement(_L5TimedDrive):
    """Check measured rest through the first Drive feedback on the ramp."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.parked_frame = None
        self.engagement = None
        self.stationary = ParkedWindow()

    def step(self, msg, st, now):
        car = msg.main_vehicle
        raw = float(msg.scene_status.used_time)
        if self.engagement is None:
            action, refusal = super().step(msg, st, now)
            if action.note == "Await Drive feedback" and RouteEpochRecovery._park_feedback(msg, st):
                self.parked_frame = st, raw, now
            if action.failure != "Initial Drive feedback is not stationary" or self.parked_frame is None:
                return action, refusal
            origin, prior_raw, prior_wall = self.parked_frame
            if (not 0. < st.sim_t - origin.sim_t <= .205 or not 0. < raw - prior_raw <= .205
                    or not 0. < now - prior_wall <= .25):
                return action, refusal
            self.engagement = origin, now
        else:
            origin, entered = self.engagement
            if (not 0. < st.sim_t - self.last_sim <= .20 or not 0. < raw - self.last_clock <= .20
                    or not 0. < now - self.last_frame_wall <= .25 or now - entered > 1.2):
                return TaskOutput(VehicleControl(gear=car.gear, brake=.13),
                                  failure="Ramp Drive engagement lost fresh stationary feedback"), None

        path = self.controller.path
        local = replace(st, s=path.project(st.x, st.y)[0])
        if (not all(map(math.isfinite, (st.x, st.y, st.yaw, st.v, st.a, car.brake, car.throttle)))
                or car.gear != GearMode.DRIVE or not 0. <= car.throttle <= .002 or not .02 <= car.brake <= 1.
                or abs(st.v) > .20 or math.dist((origin.x, origin.y), (st.x, st.y)) > .025
                or abs(_angle_difference(st.yaw, origin.yaw)) > math.radians(1.)
                or not self.guard.legal_footprint(local) or not self.guard.can_stop(msg, local, path, abs(st.v))):
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13),
                              failure="Ramp moved or lost its stopping clearance while engaging Drive"), None
        stationary = abs(st.v) < .06 and abs(st.a) <= .35
        self.stationary.add(now, st, stationary, raw)
        if self.stationary.ready(.18, 6):
            self.engagement = self.parked_frame = None
            return super().step(msg, st, now)
        self._remember_motion(st, raw, now)
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.09),
                          note="Verify stationary ramp Drive feedback under service brake"), None


class _SlopeReceiveDrive(_ElementDrive):
    """Check delayed slope poses and keep the endpoint brake applied through the zero crossing."""

    preceding_receive_gap = 0.
    brake_origin = None

    def step(self, msg, st, now):
        previous = self.last_motion
        out, refusal = super().step(msg, st, now)
        reverse = out.failure == "Unexpected reverse motion"
        if refusal or (out.failure and not reverse) or (not reverse and self.brake_origin is None):
            return out, refusal
        stop = self.controller.fallback
        car = msg.main_vehicle
        if self.brake_origin is None:
            # The simulator may acknowledge Park on the same frame as the
            # zero crossing. Require a preceding near-stop and full brake echo.
            locked = (car.gear == GearMode.PARKING and car.brake >= .9
                      and previous is not None and 0. <= previous.v < .06)
            if (stop is None or stop.hold is None or previous is None or not 0. <= previous.v <= .25
                    or (car.gear != GearMode.DRIVE and not locked) or car.brake < .06):
                return out, refusal
            self.brake_origin = previous
        origin = self.brake_origin
        station = self.controller.path.project(st.x, st.y)[0]
        state = replace(st, s=station)
        drift = math.dist((origin.x, origin.y), (st.x, st.y))
        safe = (0. < st.sim_t - origin.sim_t <= .45 and drift <= .012 and abs(st.v) <= .10
                and abs(station - stop.target_s) <= stop.handover_d
                and car.gear in (GearMode.DRIVE, GearMode.PARKING) and car.throttle <= .002 and car.brake >= .04
                and self.guard.legal_footprint(state) and self.guard.can_stop(msg, state, self.controller.path, 0.))
        if not safe:
            return TaskOutput(VehicleControl(gear=car.gear, brake=.13), failure="Slope stop moved or lost its hold"), None
        if car.gear == GearMode.PARKING and abs(st.v) < .025:
            self.brake_origin = None
            return out, refusal
        if abs(st.v) < .06:
            return TaskOutput(VehicleControl(gear=GearMode.PARKING), note="Verify slope parking lock"), None
        return TaskOutput(VehicleControl(gear=car.gear, brake=.13), note="Hold service brake at slope endpoint"), None

    def _remember_motion(self, st, raw, now):
        if self.last_motion is not None:
            self.preceding_receive_gap = now - self.last_frame_wall
        super()._remember_motion(st, raw, now)

    def _check_position_timing(self, msg, st, dt, wall_gap=0.):
        pair = self.position_timing
        paired = pair is not None and "preceding_receive_gap_s" in pair.prior
        last = self.last_motion
        allow = (pair is None and .075 <= self.preceding_receive_gap <= .95 and 0. < wall_gap <= .045
                 and .025 <= dt <= .05 and msg.main_vehicle.gear == GearMode.DRIVE)
        if allow:
            path = self.controller.path
            prior = replace(last, s=path.project(last.x, last.y)[0])
            allow = self.guard.can_stop(msg, prior, path, last.v)
        allowance = min(self.preceding_receive_gap, dt + .075) if allow else None
        out = super()._check_position_timing(msg, st, dt, wall_gap, timing_allowance=allowance)
        if allow and self.position_timing is not None:
            self.position_timing.prior["preceding_receive_gap_s"] = round(self.preceding_receive_gap, 4)
            out.vc.brake = .13
        if paired and self.position_timing is not None and out is not None:
            out.vc.brake = .13
            out.failure = out.failure or "The next SDK timestamp did not account for the slope displacement"
        return out


class _ShortChangeTraffic:
    """Use the checked vehicle path for stationary objects behind a short change's start."""

    def __init__(self, traffic, leg, body, evidence):
        self.traffic, self.left, self.evidence = traffic, traffic.left, evidence
        rear_x, rear_y, yaw, _ = leg.samples.T
        self.x = rear_x[0] + AXLE_OFFSET * math.cos(yaw[0])
        self.y = rear_y[0] + AXLE_OFFSET * math.sin(yaw[0])
        self.heading = yaw[0]
        self.cosine, self.sine = math.cos(yaw[0]), math.sin(yaw[0])
        dx = rear_x + AXLE_OFFSET * np.cos(yaw) - self.x
        dy = rear_y + AXLE_OFFSET * np.sin(yaw) - self.y
        self.forward = dx * self.cosine + dy * self.sine
        self.lateral = -dx * self.sine + dy * self.cosine
        c, s = np.abs(np.cos(yaw - yaw[0])), np.abs(np.sin(yaw - yaw[0]))
        self.half_x = (body.length * c + body.width * s) / 2.
        self.half_y = (body.length * s + body.width * c) / 2.
        # Cover the vehicle's travel and rotation between adjacent swept poses.
        corner_radius = AXLE_OFFSET + math.hypot(body.length, body.width) / 2.
        self.sample_margin = float(np.max(np.diff(leg.station) + corner_radius * abs(np.diff(np.unwrap(yaw)))))
        self.snapshot = None
        self.last_time = None
        self.rear_gaps = {}

    def _rear_gap(self, shape):
        ox, oy, heading, length, width = shape
        dx, dy = ox - self.x, oy - self.y
        x = dx * self.cosine + dy * self.sine
        if x >= 0.:
            return -math.inf
        y = -dx * self.sine + dy * self.cosine
        angle = -math.radians(heading) - self.heading
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        # Separation on either start-frame axis bounds the oriented-box gap.
        longitudinal = abs(self.forward - x) - self.half_x - (length * c + width * s) / 2.
        lateral = abs(self.lateral - y) - self.half_y - (length * s + width * c) / 2.
        return float(np.min(np.maximum(longitudinal, lateral))) - self.sample_margin

    def clear(self, msg, state):
        solids = [obj for obj in msg.obstacles if obj.type not in NON_SOLID]
        shapes = [(o.pos_x, o.pos_y, o.ori_z, o.length, o.width) for o in solids]
        if (not solids or any(o.type != ObstacleType.STATIC or o.vel_x != 0. or o.vel_y != 0. for o in solids)
                or any(not all(map(math.isfinite, shape)) or min(shape[3:]) <= 0. for shape in shapes)):
            self.snapshot = None
            return self.traffic.clear(msg, state)
        now = state.sim_t
        snapshot = tuple(sorted(shapes))
        if self.snapshot != snapshot or self.last_time is None or not 0. < now - self.last_time <= .20:
            self.snapshot, self.since = snapshot, now
            self.rear_gaps = {shape: self._rear_gap(shape) for shape in snapshot}
        self.last_time = now
        if now - self.since < .40:
            return self.traffic.clear(msg, state)
        retained = []
        for obj, shape in zip(solids, shapes):
            gap = self.rear_gaps[shape]
            if gap <= .35:
                retained.append(obj)
            else:
                self.evidence["rear_static_clearance"] = {
                    "xy_m": list(shape[:2]), "dimensions_m": list(shape[3:]),
                    "heading_sdk_deg": obj.ori_z, "minimum_swept_gap_m": round(gap, 3)}
        # The driving and stopping guards still receive every raw SDK obstacle.
        return self.traffic.clear(SimpleNamespace(obstacles=retained), state)


class _ParkedLaneChangeDrive(_L5TimedDrive):
    """Observe the requested receiving lane under a parking lock before asking for Drive."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.survey_start = self.clear_since = None
        self.verified_departure = False

    def step(self, msg, st, now):
        if (self.verified_departure or self.started or self.lane_change is None
                or (self.survey_start is None and msg.main_vehicle.gear != GearMode.PARKING)):
            return super().step(msg, st, now)
        raw = float(msg.scene_status.used_time)
        dt = st.sim_t-self.last_sim
        car = msg.main_vehicle
        if (not 0. < dt <= .20 or raw < self.last_clock or not math.isfinite(raw)
                or not all(map(math.isfinite,(st.x,st.y,st.yaw,st.v,st.a,car.brake,car.throttle)))
                or car.gear != GearMode.PARKING or car.throttle > .002 or car.brake < .02 or abs(st.v) >= .06
                or (self.last_position is not None and math.dist(self.last_position,(st.x,st.y)) > .025)):
            return TaskOutput(VehicleControl(gear=msg.main_vehicle.gear,brake=.13),
                              failure="Parking lock or pose changed during lane observation"), None
        if self.survey_start is None:
            self.survey_start = st.sim_t
        path = self.controller.path
        local = replace(st,s=path.project(st.x,st.y)[0])
        if (RouteEpochRecovery._park_feedback(msg,st) and self.guard.legal_footprint(local) and self.guard.can_stop(msg,local,path,0.)
                and self.lane_change.clear(msg,local)):
            if self.clear_since is None:
                self.clear_since = st.sim_t
            if st.sim_t-self.clear_since >= .40:
                self.verified_departure = True
                self.drive_at = now
                return super().step(msg, st, now)
        else:
            self.clear_since = None
        self._remember_motion(st,raw,now)
        held = TaskOutput(VehicleControl(gear=GearMode.PARKING), note="Survey the receiving lane with the parking lock engaged")
        return held, Refusal.ROUTE_UNVERIFIED if st.sim_t-self.survey_start >= 8. else None


class _L5CrossroadExitTraffic(_ContinuousExitTraffic):
    """Read an unoccluded receiving strip in the same view as a registered adjacent vehicle."""

    def __init__(self):
        super().__init__()
        self.last_strip = None

    def evaluate(self, msg, st, origin, yaw, line, lane_width, speed, mast, optics):
        result = super().evaluate(msg, st, origin, yaw, line, lane_width, speed, mast, optics)
        if (result["status"] != "coverage_unverified" or mast is None or not optics.established
                or st.sim_t - optics.road_view > .55 or abs(st.e) > .45):
            self.last_strip = None
            return result
        along = math.cos(yaw), math.sin(yaw)
        left = -along[1], along[0]
        reach = result["storage"] + 5.
        cameras = {cam.id: cam for cam in getattr(getattr(msg, "sensor", None), "ego_rgb_cams", ())}
        fresh_image = any(sample.id in cameras and sample.frame is not None
                          and sample.frame.shape == (cameras[sample.id].image_height,
                                                     cameras[sample.id].image_width, 3)
                          for sample in self.frames)
        if fresh_image:
            self.last_strip = None
        for track in self.tracks:
            car = track.obj
            if (track.t != st.sim_t or track.age < .40 or car.type.name not in {"CAR", "BUS", "TRUCK"}
                    or math.hypot(track.vx, track.vy) > .30
                    or not all(math.isfinite(v) and v > 0. for v in (car.width, car.height, car.length))):
                continue
            dx, dy = track.x - origin[0], track.y - origin[1]
            depth, offset = dx * along[0] + dy * along[1], dx * left[0] + dy * left[1]
            angle = -math.radians(car.ori_z) - yaw
            across = (abs(math.sin(angle)) * car.length + abs(math.cos(angle)) * car.width) / 2.
            if (not 0. < depth < result["storage"] or abs(offset) > 1.2 * lane_width
                    or abs(offset) - across <= lane_width / 2. + .30):
                continue
            key = car.id, optics.identity, origin, yaw, line, lane_width, reach
            proof = None
            if fresh_image:
                witness = self._visible_vehicle(msg, st, optics, track)
                if witness is not None:
                    proof = self._visible_road_strip(msg, st, optics, origin, along, left, reach, witness)
                if proof is not None:
                    self.last_strip = key, st, (track.x, track.y), proof
            elif self.last_strip is not None:
                previous_key, sample, anchor, checked = self.last_strip
                if (key == previous_key and 0. < st.sim_t - sample.sim_t <= .35
                        and math.dist((st.x, st.y), (sample.x, sample.y)) <= .18
                        and abs(_angle_difference(st.yaw, sample.yaw)) <= .008
                        and math.dist((track.x, track.y), anchor) <= .10):
                    proof = checked
            if proof is not None:
                image_time = self.last_strip[1].sim_t
                result.update(status="clear", observed_beyond=[round(reach, 2)],
                              optical_depth_witness={**proof, "camera_sim_t": round(image_time, 3)})
                return result
        self.last_strip = None
        return result

    def _visible_road_strip(self, msg, st, optics, origin, along, left, reach, witness):
        cam = next((c for c in msg.sensor.ego_rgb_cams if c.id == witness["camera_id"]), None)
        sample = next((f for f in self.frames if f.id == witness["camera_id"]), None)
        if cam is None or sample is None:
            return None
        half = msg.main_vehicle.width / 2. + .20
        points = [optics._project(cam, st, (origin[0] + d * along[0] + e * left[0],
                                           origin[1] + d * along[1] + e * left[1]))
                  for d, e in ((0., -half), (0., half), (reach, half), (reach, -half))]
        if any(p is None or not (3 <= p[0] < cam.image_width - 3 and 3 <= p[1] < cam.image_height - 3)
               for p in points):
            return None
        if min(p[1] for p in points[:2]) - max(p[1] for p in points[2:]) < 4.:
            return None
        polygon = np.rint(np.asarray(points)[:, :2]).astype(np.int32)
        frame = sample.frame
        mask = np.zeros(frame.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, polygon, 1)
        x0, y0, x1, y1 = witness["pixel_box"]
        if np.any(mask[y0:y1, x0:x1]):
            return None
        pixels = frame[mask.astype(bool)].astype(float)
        if len(pixels) < 70:
            return None
        # Compare the whole projected polygon with decoded foreground asphalt.
        # A connected bright/dark or strongly colored region cannot certify
        # visible pavement, even when the public occupancy report is empty.
        road_luma = float(np.median(frame[330:352, 308:332]))
        luma = pixels.mean(axis=1)
        paved = ((max(105., road_luma - 26.) <= luma) & (luma <= min(224., road_luma + 73.))
                 & (np.ptp(pixels, axis=1) <= 48.))
        anomalies = mask.copy()
        anomalies[mask.astype(bool)] = ~paved
        _, _, regions, _ = cv2.connectedComponentsWithStats(anomalies)
        if paved.mean() < .90 or any(regions[1:, cv2.CC_STAT_AREA] >= 6):
            return None
        return {**witness, "road_strip_polygon_px": polygon.tolist(), "road_strip_depth_m": round(reach, 2)}


class L5JunctionRelease(L4JunctionRelease):
    slope_successor = False
    verify_crossroad_strip = False
    receiving_wall_time = None
    receiving_lag_paced = False

    def _bind(self, task, msg, st):
        reason = super()._bind(task, msg, st)
        if not reason and self.release_task is not None:
            if self.verify_crossroad_strip:
                self.release_task.traffic = _L5CrossroadExitTraffic()
                self.observation_seconds = 65.0
                self.keep_committed_crossing = True
            self.receiving_geometry = PathTools(self.release_task.path, task.sp.smooth_window)
            self.receiving_pursuit = AdaptivePurePursuit(k_v=.8, ld_min=7., ld_max=15., k_steer=6., max_steer_rate=.65)
            self.receiving_yaw_sample = None
            self.receiving_yaw_rate = 0.
            self.handoff_pace = math.inf
            self.receiving_lag_paced = False
            self.receiving_restart_pedal = 0.
        return reason

    def _receiving_steering(self, release, local, dt):
        lane = release._downstream.path
        center = release.path.point_at(local.s)
        station, route_offset, heading = lane.project(*center)
        reference = release.path.point_at(max(0., local.s - 4.))
        ahead = release.path.point_at(min(release.path.length, local.s + 7.))
        tangent = math.atan2(ahead[1] - reference[1], ahead[0] - reference[0])
        prior_sample = self.receiving_yaw_sample
        self.receiving_yaw_sample = local.sim_t, local.yaw
        if prior_sample is None or not 0. < local.sim_t - prior_sample[0] <= .12:
            self.receiving_yaw_rate = 0.
        else:
            elapsed = local.sim_t - prior_sample[0]
            measured = _angle_difference(local.yaw, prior_sample[1]) / elapsed
            self.receiving_yaw_rate += (1. - math.exp(-elapsed / .25)) * (measured - self.receiving_yaw_rate)

        if (station < .5 or station > lane.length - .5 or abs(route_offset) > .65
                or abs(_angle_difference(tangent, heading)) > math.radians(3.)
                or self.receiving_geometry.max_curvature_ahead(local.s, 12.) > .015):
            return self.receiving_pursuit.steering(
                release.path, self.receiving_geometry, local.s, local.v, local.yaw, dt, x=local.x, y=local.y)

        # Track the signed route inside the receiving lane. A bounded bias
        # toward lane centre leaves clearance on the shoulder side; the yaw
        # rate anticipates the delayed steering response after the signal.
        bias_scale = max(0., 1. - abs(local.e) / .45)
        error = local.e + bias_scale * max(-.22, min(.22, route_offset))
        preview = max(10., 2.6 * abs(local.v))
        heading_error = _angle_difference(local.yaw, tangent)
        lateral_speed = local.v * math.sin(heading_error)
        if self.slope_successor and error * lateral_speed > 0.:
            # Lead the steering correction while the chassis is still drifting out.
            error += max(-.30, min(.30, 1.2 * lateral_speed))
        demand = .62 * (heading_error + .65 * self.receiving_yaw_rate + math.atan2(error, preview))
        previous = self.receiving_pursuit.prev_steer
        delta = max(-.42 * dt, min(.42 * dt, demand - previous))
        self.receiving_pursuit.prev_steer = max(-.35, min(.35, previous + delta))
        self.evidence["receiving_heading_control_frames"] = self.evidence.get("receiving_heading_control_frames", 0) + 1
        return self.receiving_pursuit.prev_steer

    def _receiving_control(self, release, local, dt, target):
        # The last acceleration can continue for several seconds after the
        # first zero-pedal command. Reserve that travel before the checkpoint
        # so the next published element can receive a slow, stoppable car.
        lag_seconds = 3.2
        age = math.inf
        if self.slope_successor and self.receiving_wall_time is not None and release.clock_floor is not None:
            age = self.receiving_wall_time - local.sim_t - release.clock_floor
            if math.isfinite(age):
                # Reserve time for the observed backlog as well as the
                # existing command-to-brake response near the slope entry.
                lag_seconds += min(lag_seconds, max(0., age - .20))
        lag_travel = lag_seconds * max(1.5, local.v)
        speed = math.sqrt(1.05**2 + 1.4 * max(0., local.d_goal - lag_travel - 2.))
        if lag_seconds > 3.2 and speed < min(target, self.handoff_pace):
            self.receiving_lag_paced = True
        self.handoff_pace = min(self.handoff_pace, speed)
        self.receiving_target = min(target, self.handoff_pace)
        if self.receiving_target < target:
            self.evidence["receiving_handoff_pace_frames"] = self.evidence.get("receiving_handoff_pace_frames", 0) + 1
        target = self.receiving_target
        control = super()._receiving_control(release, local, dt, target)
        car = release.body
        restart_speed = min(.55, .60 * target) if self.receiving_restart_pedal > 0. else .14
        backlog_restart = self.receiving_lag_paced and 0. <= age <= .16
        if (self.slope_successor and .025 <= dt <= .075 and -.02 <= local.v < restart_speed and target >= .35
                and local.d_goal > 1.4 and (local.d_goal <= 2. * car.length or backlog_restart)
                and car.gear == control.gear == GearMode.DRIVE
                and 0. <= car.brake < .015 and control.brake == 0. and control.throttle > 0.
                and math.isfinite(local.a)):
            # The posted crawl target can leave the normal throttle below
            # the launch threshold. Meter the pedal as for a guarded road launch.
            if local.a > .8:
                self.receiving_restart_pedal = max(0., self.receiving_restart_pedal - .015)
            else:
                self.receiving_restart_pedal = min(.034, self.receiving_restart_pedal + .024 * min(dt, .05))
            if self.receiving_restart_pedal > control.throttle:
                control.throttle = self.receiving_restart_pedal
                self.evidence.setdefault("slope_receiving_restart", {
                    "sim_t": round(local.sim_t, 3), "goal_distance_m": round(local.d_goal, 3),
                    "target_mps": round(target, 3)})
        else:
            self.receiving_restart_pedal = 0.
        # The public receiving lane only needs low gear. During telemetry delay
        # a shift pulse can arrive after the crossing controller has released it.
        if local.v > 2.8 and control.throttle > .035:
            control.throttle = .035
            self.evidence["receiving_pedal_limited_frames"] = self.evidence.get("receiving_pedal_limited_frames",0) + 1
        control.steering = self._receiving_steering(release, local, dt)
        return control

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        self.receiving_wall_time = now
        self.receiving_target = None
        out = super().step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
        if self.receiving_target is not None and out.v_target > 0.:
            out.v_target = min(out.v_target, self.receiving_target)
        return out


def _unsigned_approach_profile(task, route):
    state = VehicleState(*([0.] * 10))
    body = VehicleFootprint(VEH_LEN, VEH_W)
    guard = LinkedRoadEnvelope(task.static, body, route, state, alignment_overlap=True)
    roads = {road.id: road for road in task.static.roads}
    arms = set()
    axle_turns = []
    points, cursor = [], 0.
    for link, _, _, source, target in guard.connections:
        a, b = roads[source[0]], roads[target[0]]
        neighborhood = set(a.successor_ids) | set(b.predecessor_ids)
        if (b.id not in a.successor_ids or a.id not in b.predecessor_ids or len(neighborhood) < 3
                or any(r not in roads or getattr(getattr(roads[r], "traffic_sign_type", None), "name", None) != "NO_SIGN"
                       or roads[r].stop_line for r in neighborhood)):
            raise ValueError("Junction links do not establish an unsigned crossing")
        arms.update(neighborhood)
        lo, hi = (route.project(*point)[0] for point in (link.pts[0], link.pts[-1]))
        first, last = (guard.route_pose(route, state, s).yaw for s in (lo, hi))
        if abs(_angle_difference(first, last)) < math.radians(18.):
            continue
        start = max(0., lo - 12.)
        local = RoutePath(_slice(route, start, min(route.length, hi + 14.)))
        result = smooth_axle_link(task.static, local, guard, state, lo - start, hi - start)
        if result is None:
            raise ValueError("No whole-body turn fits the directed junction")
        shift, before, after, curve = result
        if start + before < cursor:
            raise ValueError("Overlapping junction turns")
        points.extend([*_slice(route, cursor, start + before), *curve.pts[1:-1]])
        axle_turns.append((source, target, shift, curve.pts[0], curve.pts[-1]))
        cursor = start + after
    if not arms:
        raise ValueError("No verified unsigned junction connection")
    points.extend(_slice(route, cursor, route.length))
    profile = build_road_profile(task.static, body, RoutePath(points), state, task.sp, body_reference=AxleCenterPath,
                                 alignment_overlap=True, straight_ceiling=8., gentle_ceiling=6.5,
                                 limit_short_links=False)
    # Use the same rear-axle tracker that the road controller uses for its
    # fitted connectors. Project bounds onto the final audited path because
    # fitting and lane centring both change its station coordinates.
    for source, target, shift, begin, end in axle_turns:
        profile.evidence.setdefault("rear_axle_links", []).append({
            "source": source, "target": target, "maximum_offset_m": round(shift, 3),
            "steering_start_m": round(max(0., profile.path.project(*begin)[0] - 3.5), 3),
            "steering_end_m": round(min(profile.path.length, profile.path.project(*end)[0] + 2.), 3)})
    for link, _, _, _, _ in profile.guard.connections:
        lo, hi = (profile.path.project(*p)[0] for p in (link.pts[0], link.pts[-1]))
        distance = np.maximum(0., lo - body.length - profile.station)
        cap = np.sqrt(2.7**2 + 2.4 * distance)
        profile.speed = np.where(profile.station <= hi + body.length, np.minimum(profile.speed, cap), profile.speed)
    profile.evidence.update(unsigned_approach_roads=sorted(arms),
                            planned_time_s=round(profile.travel_time(profile.cumulative, profile.speed), 3))
    return profile


def _approach_before_signal(task, element, route, *, entry_overlap=0.):
    body = VehicleFootprint(VEH_LEN, VEH_W)
    state = VehicleState(*([0.] * 10))
    probe = L5JunctionRelease.signal_task_type(route, element.end_point, task.sp, static=task.static)
    site = probe._find_site(state, body)
    if site is None or probe._receiving_lane(*site) is None:
        return None
    # Leave room to measure the approach, stop at the line and observe the
    # signal. The takeover must already lie on the actual incoming road.
    end = site[0] - 70.
    if end <= 8. * body.length:
        return None
    path = RoutePath(_slice(route, 0., end))
    if not entry_overlap:
        path = centered_receiving_lane(task.static, body, path, state)
    profile = _unsigned_approach_profile(task, path)
    if entry_overlap:
        # The preceding vehicle must already be in the same checked motor
        # lane throughout the short overlap into this SDK element.
        poses = [profile.guard.route_pose(profile.path, state, s)
                 for s in (0., entry_overlap / 2., entry_overlap)]
        opening_lane = profile.guard.lane_at(poses[0])
        if opening_lane is None or not all(profile.guard.lane_at(pose) == opening_lane
                                           and profile.guard.legal_footprint(pose) for pose in poses):
            raise ValueError("The public signal entry overlap does not stay in one checked lane")
    station = profile.path.length - 4. * body.length
    pose = profile.guard.route_pose(profile.path, state, station)
    lane = profile.guard.lane_at(pose)
    if lane is None or lane[0] != site[1] or not profile.guard.legal_footprint(pose):
        return None
    return profile, station, lane


def _center_crossing_on_receiving_lane(task, element, section, state, car):
    """Blend a straight signed approach onto the independently mapped lane axis."""
    _, path, start, end = section
    route = RoutePath(_slice(path, start, end))
    probe = L5JunctionRelease.signal_task_type(route, element.end_point, task.sp, static=task.static)
    local = replace(state, s=route.project(state.x, state.y)[0])
    site = probe._find_site(local, car)
    receiving = probe._receiving_lane(*site) if site else None
    if receiving is None:
        return None
    stop, road = site
    mouth = receiving.path.pts[0]
    sample = receiving.path.point_at(min(4., receiving.path.length))
    heading = math.atan2(sample[1] - mouth[1], sample[0] - mouth[0])
    normal = -math.sin(heading), math.cos(heading)

    def offset(point):
        return sum((a - b) * n for a, b, n in zip(point, mouth, normal))

    line = route.point_at(stop)
    incoming = []
    for lane in probe._roads[road].lanes:
        if len(lane.path_points) < 2:
            continue
        first, last = lane.path_points[-2:]
        terminal = last.x, last.y
        yaw = math.atan2(last.y - first.y, last.x - first.x)
        if (math.dist(terminal, line) <= .75 and abs(offset(terminal)) <= .15
                and abs(_angle_difference(yaw, heading)) <= math.radians(3.)):
            incoming.append(lane)
    if len(incoming) != 1 or abs(offset(line)) > .75:
        return None
    finish = stop - 3. * car.length
    begin = max(local.s + car.length, finish - 8. * car.length)
    if finish - begin < 4. * car.length:
        return None
    points = []
    for station, xy in zip(route.cum, route.pts):
        share = max(0., min(1., (station - begin) / (finish - begin)))
        lateral = offset(xy)
        if share and abs(lateral) > .75:
            return None
        blend = share**3 * (10. + share * (-15. + 6. * share))
        points.append(tuple(v - blend * lateral * n for v, n in zip(xy, normal)))
    centered = RoutePath(points)
    body = VehicleFootprint(car.length, car.width)
    guard = ForwardEnvelope(task.static, body)
    fit = RoutePath(_slice(centered, begin, stop - body.length))
    if guard.audit_route(fit, state) is not None:
        return None
    return (0, centered, 0., centered.length), round(offset(line), 3)


class _UnsignedApproachDrive(L4RoundaboutDrive):
    def __init__(self, profile, goal, params):
        super().__init__(profile, goal, params)
        self.recently_occupied_joins.update(join[0] for join in self.joins)
        self.roads = set(profile.evidence["unsigned_approach_roads"])

    def _yield_conflict(self, msg, st, join):
        groups = getattr(msg, "traffic_light_groups", None)
        if groups is None:
            return {"reason": "missing_public_signal_groups"}
        path = join[2]
        for group in groups:
            for light in group.traffic_lights:
                if light.road_id in self.roads:
                    xy = light.position.x, light.position.y
                    if not all(map(math.isfinite, xy)) or math.dist(xy, path.point_at(path.project(*xy)[0])) <= 30.:
                        return {"reason": "signal_present_at_public_junction", "id": light.id}
        return super()._yield_conflict(msg, st, join)


class _L5RoundaboutDrive(L4RoundaboutDrive):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.exit_static_since = {}
        self.exit_static_gaps = {}
        self.exit_static_time = None

    def _exit_swept_gap(self, st, join, shape):
        x, y, heading, length, width = shape
        body = self.profile.guard.body
        obstacle = VehicleFootprint(length, width).corners(x, y, -math.radians(heading))
        path = self.profile.path
        first, last = max(0., join[0] - 30.), min(path.length, join[1] + 6.)
        stations = np.linspace(first, last, math.ceil((last - first) / .20) + 1)
        poses = (self.profile.guard.route_pose(path, st, s) for s in stations)
        return min(body.aabb_overlap(to_local((p.x, p.y, p.yaw), obstacle)) for p in poses)

    def _checked_exit_obstacles(self, msg, st, join, obstacle_id):
        now = st.sim_t
        static = {}
        for obj in msg.obstacles:
            if obj.id != obstacle_id or obj.type != ObstacleType.STATIC or obj.vel_x != 0. or obj.vel_y != 0.:
                continue
            shape = obj.pos_x, obj.pos_y, obj.ori_z, obj.length, obj.width
            if all(map(math.isfinite, shape)) and min(shape[3:]) > 0.:
                static[id(obj)] = shape
        if self.exit_static_time is None or not 0. < now - self.exit_static_time <= .20:
            self.exit_static_since.clear()
            self.exit_static_gaps.clear()
        self.exit_static_time = now
        self.exit_static_since = {shape: self.exit_static_since.get(shape, now) for shape in static.values()}
        self.exit_static_gaps = {shape: gap for shape, gap in self.exit_static_gaps.items() if shape in self.exit_static_since}

        body = self.profile.guard.body
        # Include the live tracking bounds and the maximum body displacement
        # between adjacent sweep samples as well as the ordinary obstacle margin.
        margin = OBSTACLE_MARGIN_M + .75 + math.hypot(body.length, body.width) * math.sin(math.radians(6.)) + .22
        excluded = set()
        for identity, shape in static.items():
            if now - self.exit_static_since[shape] < .40:
                continue
            if shape not in self.exit_static_gaps:
                self.exit_static_gaps[shape] = self._exit_swept_gap(st, join, shape)
            gap = self.exit_static_gaps[shape]
            if gap >= margin:
                excluded.add(identity)
                self.profile.evidence.setdefault("exit_static_sweep", {
                    "xy_m": list(shape[:2]), "minimum_gap_m": round(gap, 3),
                    "required_gap_m": round(margin, 3),
                })
        return [obj for obj in msg.obstacles if id(obj) not in excluded]

    def _yield_conflict(self, msg, st, join):
        conflict = super()._yield_conflict(msg, st, join)
        if conflict is None:
            return None
        if self.joins and join is self.joins[-1] and conflict["reason"] == "occupied_roundabout_yield_window":
            # Only change the exit admission forecast. The live braking
            # envelope continues to receive the original obstacle message.
            obstacles = self._checked_exit_obstacles(msg, st, join, conflict["id"])
            if len(obstacles) < len(msg.obstacles):
                conflict = super()._yield_conflict(SimpleNamespace(obstacles=obstacles), st, join)
                if conflict is None:
                    return None
        # Some public obstacles share an ID. Keep the shapes needed to
        # distinguish the object which blocked the connector.
        conflict["public_matches"] = [
            {"type": obj.type.name, "xy_m": [obj.pos_x, obj.pos_y],
             "velocity_mps": [obj.vel_x, obj.vel_y], "heading_sdk_deg": obj.ori_z,
             "dimensions_m": [obj.length, obj.width]}
            for obj in msg.obstacles if obj.id == conflict["id"]
        ]
        return conflict


class OpeningRouteEntry(ConnectedRouteEntry):
    """Bind the first element to the published route prefix on an original course start."""

    def __init__(self):
        super().__init__()
        self.opening = self.extended = None
        self.signal_openings = {}

    def bind(self, task):
        self.opening = task.elements[0]
        section = super()._locate_route(task.sections, self.opening)
        if section is not None and section[0] == 0 and 3. < section[2] <= 4. * VEH_LEN:
            index, path, _, end = section
            self.extended = index, path, 0., end

    def _locate_route(self, sections, element):
        if element is self.opening and self.extended is not None:
            return self.extended
        if id(element) in self.signal_openings:
            return self.signal_openings[id(element)]
        return super()._locate_route(sections, element)

    def _distance_to_start(self, task, st, element):
        if element is self.opening and self.extended is not None:
            return math.dist((st.x, st.y), self.extended[1].pts[0])
        return super()._distance_to_start(task, st, element)

    def _entry_lane(self, task, st, body):
        lane = super()._entry_lane(task, st, body)
        index = self.target_index
        if (lane is not None or index is None or index == 0 or abs(st.v) >= .06
                or task.elements[index].name != "辅路驶入、驶出"
                or task.elements[index - 1].name != "匝道行驶"
                or index - 1 not in task.elements_completed):
            return lane

        guard = ForwardEnvelope(task.static, body)
        dx = .5 * body.length * math.cos(st.yaw)
        dy = .5 * body.length * math.sin(st.yaw)
        source = guard.lane_at(replace(st, x=st.x - dx, y=st.y - dy))
        receiving = guard.lane_at(replace(st, x=st.x + dx, y=st.y + dy))
        if (source is None or receiving is None or source[0] == receiving[0]
                or guard.lane_at(st) != receiving or not guard.legal_footprint(st)):
            return None

        roads = {road.id: road for road in task.static.roads}
        before, after = roads[source[0]], roads[receiving[0]]
        if after.id not in before.successor_ids or before.id not in after.predecessor_ids:
            return None
        approach = next(item for item in before.lanes if item.id == source[1])
        exit_lane = next(item for item in after.lanes if item.id == receiving[1])
        approach_axis = RoutePath.from_route(approach.path_points)
        exit_axis = RoutePath.from_route(exit_lane.path_points)
        approach_end, exit_start = approach_axis.pts[-1], exit_axis.pts[0]
        approach_yaw = guard.route_pose(approach_axis, st, approach_axis.length).yaw
        exit_yaw = guard.route_pose(exit_axis, st, 0.).yaw
        if (math.dist(approach_end, exit_start) > .40
                or abs(_angle_difference(approach_yaw, exit_yaw)) > math.radians(12.)
                or abs(_angle_difference(st.yaw, exit_yaw)) > math.radians(12.)):
            return None

        incoming = [list(_oriented_border(edge, approach_axis))
                    for edge in (approach.left_border, approach.right_border)]
        outgoing = [list(_oriented_border(edge, exit_axis))
                    for edge in (exit_lane.left_border, exit_lane.right_border)]
        for a, b in zip(incoming, outgoing):
            if not a or not b:
                return None
            # Border samples can run against the SDK lane heading.
            a_end = min((a[0][0], a[-1][1]), key=lambda p: math.dist(p, approach_end))
            b_start = min((b[0][0], b[-1][1]), key=lambda p: math.dist(p, exit_start))
            if math.dist(a_end, b_start) > .40:
                return None

        corner_margins = []
        for corner in body.corners(st.x, st.y, st.yaw):
            gaps = [[_signed_clearance(corner, border) for border in edges] for edges in (incoming, outgoing)]
            margin = max((min(pair) for pair in gaps if all(value is not None for value in pair)), default=0.)
            if margin < .15:
                return None
            corner_margins.append(margin)
        return {
            "road": receiving[0], "lane": receiving[1],
            "min_border_clearance_m": round(min(corner_margins), 3),
            "verified_predecessor_lane": list(source),
        }


class ParkedLaneEntry(ConnectedRouteEntry):
    """Verify a smooth approach from a parked relocation inside its reported motor lane."""

    def _entry_pose(self, task, msg, st, path, start, end):
        self.alignment = None
        pose = super()._entry_pose(task, msg, st, path, start, end)
        name = task.elements[self.target_index].name
        if pose is not None or name not in {"复杂路况超车", "十字路口通行", "丁字路口通行", "绿灯禁行"}:
            return pose
        if not RouteEpochRecovery._park_feedback(msg, st):
            return None
        pose = project_segment(path, st.x, st.y, start, end)
        car = msg.main_vehicle
        if (pose is None or not all(math.isfinite(v) and v > 0 for v in (car.length, car.width))
                or math.dist((st.x, st.y), path.point_at(pose[0])) > min(1.50, car.width * .85)
                or abs(_angle_difference(st.yaw, pose[2])) > math.radians(4.)):
            return None
        target_s = pose[0] + 12. * car.length
        if target_s + car.length >= self.moved_route[3]:
            return None
        body = VehicleFootprint(car.length, car.width)
        guard = ForwardEnvelope(task.static, body)
        lane = super()._entry_lane(task, st, body)
        if lane is None or lane.get("min_border_clearance_m", 0.) < .20:
            return None
        target = guard.route_pose(path, st, target_s)
        lead = approach(axle_pose((st.x, st.y, st.yaw)), axle_pose((target.x, target.y, target.yaw)))
        if lead is None:
            return None
        road = next(r for r in task.static.roads if r.id == lane["road"])
        selected = next(l for l in road.lanes if l.id == lane["lane"])
        center = RoutePath.from_route(selected.path_points)
        borders = [list(_oriented_border(b, center)) for b in (selected.left_border, selected.right_border)]
        shapes = obstacle_shapes(msg, (st.x, st.y, st.yaw))
        points = []
        samples = []
        minimum = math.inf
        for i in (*range(0, len(lead.samples) - 1, 2), len(lead.samples) - 1):
            x, y, yaw, _ = lead.samples[i]
            xy = float(x + AXLE_OFFSET * math.cos(yaw)), float(y + AXLE_OFFSET * math.sin(yaw))
            sample = replace(st, x=xy[0], y=xy[1], yaw=float(yaw))
            # Keep the entry lane's 0.15 m whole-body clearance, plus a
            # sampling allowance; a longer approach limits corner swing.
            gaps = [_signed_clearance(c, b) for c in body.corners(*xy, yaw) for b in borders]
            if (any(g is None or g < .16 for g in gaps)
                    or any(body.aabb_overlap(to_local((*xy, yaw), o)) < .30 for o in shapes)):
                return None
            minimum = min(minimum, *gaps)
            samples.append(sample)
            if not points or math.dist(points[-1], xy) >= .45 or i == len(lead.samples) - 1:
                points.append(xy)
        span = lead.length + body.length
        checked = guard._checked_footprints(samples, guard._rollout_lane_candidates(st, span),
                                            guard._rollout_line_candidates(st, span))
        if not all(checked) or not guard.can_stop(msg, replace(st, s=0.), RoutePath(points), 0.):
            return None
        self.alignment = {"approach_xy": points, "join_s": target_s,
                          "offset_m": round(pose[1], 3), "minimum_border_m": round(minimum, 3)}
        return pose

    def _entry_lane(self, task, st, body):
        lane = super()._entry_lane(task, st, body)
        if lane is not None and self.alignment is not None:
            lane = {**lane, "parked_alignment": self.alignment}
        return lane


def _l5_ramp_profile(task, route):
    body = VehicleFootprint(VEH_LEN, VEH_W)
    initial = VehicleState(*([0.] * 10))
    centered = centered_receiving_lane(task.static, body, route, initial)
    profile = build_road_profile(task.static, body, centered, initial, task.sp,
                                 body_reference=AxleCenterPath, alignment_overlap=True, limit_short_links=True)
    links = []
    for connection, _, _, source, target in profile.guard.connections:
        start, finish = (profile.path.project(*xy)[0] for xy in (connection.pts[0], connection.pts[-1]))
        if start < finish:
            links.append({"source": source, "target": target,
                          "steering_start_m": max(0., start - 4.),
                          "steering_end_m": min(profile.path.length, finish + 4.)})
    profile.evidence["rear_axle_links"] = links
    profile.evidence["ramp_entry_center_shift_m"] = round(math.dist(route.pts[0], centered.pts[0]), 3)
    return profile


def _refine_service_road_links(static, profile, state):
    """Check short seams around zero-speed stations on the verified axle path."""
    stopped = profile.cumulative[profile.speed <= .05]
    if not len(stopped):
        return
    path, guard = profile.path, profile.guard
    existing = {(source, target) for _, _, _, source, target in guard.connections}
    for station in stopped:
        found = False
        for offset in (0., .08, .16):
            start = max(0., station - 4. + offset)
            end = min(path.length, start + 8.)
            if not start < station < end:
                continue
            section = RoutePath(_slice(path, start, end))
            section.vehicle_heading_at = lambda local, base=start: path.vehicle_heading_at(base + local)
            checked = LinkedRoadEnvelope(static, guard.body, section, state, alignment_overlap=True)
            for link, coverage in zip(checked.connections, checked.link_coverage, strict=True):
                connection, _, _, source, receiver = link
                enter, leave = (path.project(*point)[0] for point in (connection.pts[0], connection.pts[-1]))
                if (source, receiver) in existing or not enter - .25 <= station <= leave + .25:
                    continue
                existing.add((source, receiver))
                guard.connections.append(link)
                guard.link_coverage.append(coverage)
                entry = {"source": source, "receiver": receiver, "start_m": round(enter, 3), "end_m": round(leave, 3)}
                profile.evidence.setdefault("service_road_refined_link", entry)
                profile.evidence.setdefault("service_road_refined_links", []).append(entry)
                found = True
                break
            if found:
                break


class _L5RingDrive(UnsignedJunctionDrive):
    """Apply the observed steering response on the audited L5 ring profile."""

    def __init__(self, profile, goal, sp):
        super().__init__(profile, goal, sp)
        self.yield_clear_since = None
        self.yield_park = ParkedWindow()
        self.yield_drive = ParkedWindow()
        self.yield_drive_requested = False

    def _yield_brake(self, msg, st, along, clear):
        car = msg.main_vehicle
        if (clear and car.gear == GearMode.DRIVE and st.v > .055 and st.a <= -1.5
                and car.brake >= .055 and car.throttle <= .002):
            body = self.profile.guard.body
            # Buffer the whole vehicle before the connector even if its heading
            # changes while service braking waits for the full traffic window.
            front_reserve = .5 * math.hypot(body.length, body.width) + .35
            stop_reserve = front_reserve + .32 * st.v + st.v**2 / (2. * 1.5)
            if -along >= stop_reserve:
                return .06
        return super()._yield_brake(msg, st, along, clear)

    def _drive_after_yield(self, msg, st, dt):
        if self.yield_clear_since != self.clear_since:
            self.yield_clear_since = self.clear_since
            self.yield_park = ParkedWindow()
            self.yield_drive = ParkedWindow()
            self.yield_drive_requested = False

        car = msg.main_vehicle
        if car.gear == GearMode.PARKING and not self.yield_drive_requested:
            raw = float(msg.scene_status.used_time)
            self.yield_park.add(monotonic(), st, RouteEpochRecovery._park_feedback(msg, st), raw)
            if not self.yield_park.ready(.20, 6):
                hold = VehicleControl(gear=GearMode.PARKING, brake=.10)
                return TaskOutput(hold, note="Confirm Park before restarting at the unsigned junction")
            self.yield_drive_requested = True
            self.power.reset_restart()
            self.launch_complete = False
            self.launch_pedal = 0.

        if self.yield_drive_requested:
            position = st.x, st.y
            first, last = self.yield_drive.first, self.yield_drive.last
            # At a braked standstill the velocity derivative can oscillate
            # even when the measured position has not moved.
            steady = (car.gear == GearMode.DRIVE and abs(st.v) < .045 and math.isfinite(st.a)
                      and .025 <= car.brake <= .13 and 0. <= car.throttle <= .002
                      and (first is None or math.dist(position, first[2]) <= .004)
                      and (last is None or math.dist(position, last[2]) <= .0025))
            self.yield_drive.add(monotonic(), st, steady, float(msg.scene_status.used_time))
            if not self.yield_drive.ready(.20, 6):
                hold = VehicleControl(gear=GearMode.DRIVE, brake=.06)
                return TaskOutput(hold, note="Confirm Drive on the service brake after the unsigned yield")
            self.yield_drive_requested = False

        return super()._drive_after_yield(msg, st, dt)

    def _steering(self, st, dt):
        # The exit bend delivered less curvature for the same steering command
        # than the preceding bend. Retain the measured-safe steering slew.
        request = 1.10 * super()._steering(st, dt)
        limit = 1.50 * dt
        steer = self.last_steering + max(-limit, min(limit, request - self.last_steering))
        return max(-1., min(1., steer))


class L5Settlement(L4Settlement):
    scene_key = "lianxu5"
    mode = "guarded-l5-settlement-research"
    owns_control = True
    road_tasks = {**L4Settlement.road_tasks, "上下坡驻车": _L5SlopeStopDrive}
    vertical_parking = frozenset(_VERTICAL_PARKING_NAMES)
    profile_drivers = {"环岛驶入、驶出": _L5RoundaboutDrive}
    profiled_roads = PROFILED_ROADS | {"连续转弯", "车辆直行", "环形转弯"}
    junction_names = {"绿灯禁行", "丁字路口通行", "十字路口通行"}
    element_drivers = dict.fromkeys(profiled_roads | {"环岛驶入、驶出", "复杂路况超车", "车辆切出"}
                                    | junction_names, _L5TimedDrive)
    element_drivers.update({"上下坡驻车": _SlopeReceiveDrive, "车辆变道": _ParkedLaneChangeDrive,
                            "匝道行驶": _RampDriveEngagement, "辅路驶入、驶出": _ServiceRoadTimedDrive})

    def __init__(self):
        super().__init__(0)
        self.entry = OpeningRouteEntry()
        self.evidence.update(mode=self.mode)
        self.junction = None
        self.last_junction = None
        self.capture_settings = None
        self.camera_frames = ()
        self.parker = None
        self.park_times = None
        self.park_readiness = None
        self.unsigned_junctions = set()
        self.signal_prefixes = {}
        self.prefix_running = None
        self.transfer_attempt = None
        self.slope_brake_stop = ParkedWindow()

    def prepare(self, task):
        self.entry.bind(task)
        profiles = prepare_road_profiles(task, roads=self.profiled_roads - {"匝道行驶"})
        for index, element in enumerate(task.elements):
            if element.name == "匝道行驶":
                section = self.entry._locate_route(task.sections, element)
                if section is not None:
                    _, path, lo, hi = section
                    try:
                        profiles[index] = _l5_ramp_profile(task, RoutePath(_slice(path, lo, hi)))
                    except ValueError as error:
                        profiles[index] = str(error)
            elif element.name == "丁字路口通行":
                section = self.entry._locate_route(task.sections, element)
                if section is not None:
                    _, path, lo, hi = section
                    try:
                        profile = _unsigned_approach_profile(task, RoutePath(_slice(path, lo, hi)))
                    except ValueError as error:
                        self.evidence.setdefault("unsigned_junction_refusals", {})[index + 1] = str(error)
                    else:
                        profiles[index] = profile
                        self.profile_drivers = {**self.profile_drivers, element.name: _UnsignedApproachDrive}
                        self.unsigned_junctions.add(index)
            elif element.name == "十字路口通行":
                section = self.entry._locate_route(task.sections, element)
                if section is not None:
                    section_index, path, lo, hi = section
                    start = max(0., lo - VEH_LEN / 2.)
                    prefix = None
                    if section_index == 0 and start < lo:
                        try:
                            prefix = _approach_before_signal(task, element, RoutePath(_slice(path, start, hi)),
                                                             entry_overlap=lo - start)
                        except ValueError as error:
                            self.evidence.setdefault("signal_overlap_refusals", {})[index + 1] = str(error)
                        if prefix is not None:
                            self.entry.signal_openings[id(element)] = section_index, path, start, hi
                    try:
                        if prefix is None:
                            prefix = _approach_before_signal(task, element, RoutePath(_slice(path, lo, hi)))
                    except ValueError as error:
                        self.evidence.setdefault("signal_prefix_refusals", {})[index + 1] = str(error)
                    else:
                        if prefix is not None:
                            profiles[index] = prefix[0]
                            self.signal_prefixes[index] = prefix
                            self.profile_drivers = {**self.profile_drivers, element.name: _UnsignedApproachDrive}
            elif element.name == "环岛驶入、驶出":
                profiles[index] = prepare_roundabout_profile(task, fit_mapped_turns=True)
            elif ((element is self.entry.opening and self.entry.extended is not None and element.name in self.profiled_roads)
                  or (element.name == "辅路驶入、驶出" and isinstance(profiles.get(index), str))):
                # Audit the entire opening prefix or the rear-axle reference on a legal ramp.
                section = self.entry._locate_route(task.sections, element)
                if section is not None:
                    _, path, lo, hi = section
                    try:
                        ramp = element.name == "辅路驶入、驶出"
                        state = VehicleState(0., 0., 0., 0., 0., 0., 0., 0., 0., 0.)
                        profile = build_road_profile(
                            task.static, VehicleFootprint(VEH_LEN, VEH_W), RoutePath(_slice(path, lo, hi)),
                            state, task.sp,
                            body_reference=AxleCenterPath, alignment_overlap=True, straight_ceiling=14.5 if ramp else 9.,
                            gentle_ceiling=12. if ramp else 8.2, limit_short_links=False)
                        if ramp:
                            profile.guard.verified_axle_links = True
                            _refine_service_road_links(task.static, profile, state)
                            lateral_cap = max(task.sp.a_lat_max, 1.85)
                            ramp_params = replace(task.sp, a_lat_max=lateral_cap)
                            speeds = profile._speed_envelope(
                                ramp_params, [4.8] * len(profile.station), state,
                                straight_ceiling=profile.straight_ceiling, high_speed_route=True,
                                gentle_ceiling=12., high_speed_lateral_accel=lateral_cap)
                            planned = profile.travel_time(profile.cumulative, speeds)
                            if planned < profile.evidence["planned_time_s"]:
                                profile.speed = speeds
                                profile.evidence.update(planned_time_s=round(planned, 3),
                                                        planned_speed_ceiling_mps=round(float(max(speeds)), 3),
                                                        comfort_lateral_cap_mps2=lateral_cap)
                            if "service_road_refined_link" in profile.evidence:
                                profile.evidence["linked_road_spans_m"] = [
                                    round(link.length, 3) for link, *_ in profile.guard.connections
                                ]
                        profiles[index] = profile
                    except ValueError as error:
                        profiles[index] = str(error)
            if element.name in {"连续转弯", "环形转弯"} and isinstance(profiles.get(index), str):
                section = self.entry._locate_route(task.sections, element)
                if section is None:
                    continue
                _, path, lo, hi = section
                route = RoutePath(_slice(path, lo, hi))
                state = VehicleState(*([0.] * 10))
                body = VehicleFootprint(VEH_LEN, VEH_W)
                if element.name == "环形转弯":
                    route = centered_receiving_lane(task.static, body, route, state)
                try:
                    profiles[index] = unsigned_profile(task.static, body, route, state, task.sp,
                                                       curved_ring_braking=element.name == "环形转弯")
                except ValueError as error:
                    profiles[index] += f"; {error}"
                else:
                    driver = _L5RingDrive if profiles[index].evidence.get("curved_ring_braking") else UnsignedJunctionDrive
                    self.profile_drivers = {**self.profile_drivers, element.name: driver}
        task.later_road_profiles = profiles
        self.evidence["profile_preflight"] = [
            {"element": index + 1, "name": task.elements[index].name,
             **({"refusal": result} if isinstance(result, str) else {"planned_time_s": result.evidence["planned_time_s"]})}
            for index, result in sorted(profiles.items())]

    def configure_capture(self, directory, geometry, save_image):
        self.capture_settings = directory, geometry, save_image

    def _advance_pending(self, api, task, msg, st, now, sdk_running):
        if isinstance(self.pending, _SkipTransition) and self.pending.request_at is None and self.pending.target_route is None:
            if not isinstance(self.pending.entry, ParkedLaneEntry):
                self.pending.entry = ParkedLaneEntry()
        return super()._advance_pending(api, task, msg, st, now, sdk_running)

    @property
    def capture(self):
        return self.last_junction.capture if self.last_junction is not None else None

    @property
    def signal(self):
        return self.last_junction.signal if self.last_junction is not None else None

    def receive_camera(self, frames):
        self.camera_frames = frames
        if self.junction is not None:
            self.junction.receive_camera(frames)

    def observe_camera(self, msg, frames):
        if self.junction is not None:
            self.junction.observe_camera(msg, frames)

    def _natural_entry(self, api, task, msg, st, now):
        current = task.elements[self.index]
        unfit = getattr(task,"later_road_profiles",{}).get(self.index)
        if (current.name == "环岛驶入、驶出" and self.index > 0 and self.natural_since is not None
                and self.index - 1 in task.elements_completed and task.elements[self.index - 1].name == "车辆直行"
                and self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st)
                and unfit is not None and not isinstance(unfit, str)):
            action = self._receive_parked_roundabout(task, msg, st, now)
            if action is not None:
                return action
        slope_handoff = (current.name == "上下坡驻车" and self.index > 0
                         and self.natural_source_pose is not None
                         and task.elements[self.index - 1].name == "绿灯禁行"
                         and self.index - 1 in task.elements_completed)
        car = msg.main_vehicle
        stopped_in_drive = (slope_handoff and car.gear == GearMode.DRIVE
                            and abs(st.v) < .06 and 0. <= car.throttle <= .002)
        if slope_handoff and self.natural_since is not None:
            if self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st):
                action = self._receive_parked_slope(task, msg, st, now)
                if action is not None:
                    return action
            # A Park request may leave a stopped vehicle in Drive. Confirm
            # the actual brake hold before using the guarded Drive entry.
            stopped = (stopped_in_drive and .03 <= car.brake <= .13
                       and all(map(math.isfinite, (st.x, st.y, st.yaw, st.sim_t, st.a))))
            window = self.slope_brake_stop
            if window.first is not None and math.dist((st.x, st.y), window.first[2]) > .015:
                window = self.slope_brake_stop = ParkedWindow()
            window.add(now, st, stopped, float(msg.scene_status.used_time))
            if window.ready(.30, 5) and rolling_feedback(msg, st):
                action = self._receive_parked_slope(task, msg, st, now, service_brake=True)
                if action is not None:
                    return action
        if (self.natural_since is not None and self.natural_source_pose is not None and self.index > 0
                and task.elements[self.index - 1].name == "车辆变道"
                and self.index - 1 in task.elements_completed and current.name == "环形转弯"
                and self.entry.moved_route is not None and self.entry._matches(current, msg.scene_status)
                and unfit is not None and not isinstance(unfit, str)):
            remaining = msg.scene_status.time_limit - msg.scene_status.used_time
            needs_more_time = unfit.evidence["planned_time_s"] + 8.0 >= remaining
            elapsed = now - self.natural_since
            rolling = (unfit.evidence.get("curved_ring_braking") is True and 0. <= elapsed <= ROLLING_WINDOW_S
                       and not needs_more_time and .35 <= st.v <= 3.0 and rolling_feedback(msg, st)
                       and math.dist(self.natural_source_pose, (st.x, st.y)) <= .25 + (.20 + elapsed) * st.v)
            parked = self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st)
            if ((rolling or parked) and math.isfinite(remaining)
                    and (needs_more_time or unfit.evidence.get("curved_ring_braking"))):
                previous = task.elements[self.index - 1].end_point
                if math.dist(self.natural_source_pose, (previous.x, previous.y)) <= _GOAL_TOL:
                    arrival = self._parked_lane_change_arrival(task, msg, st)
                    if arrival is not None:
                        if needs_more_time:
                            self.evidence.setdefault("parked_lane_change_arrivals", {})[self.index + 1] = arrival
                            return self._refuse(msg, st, Refusal.EXCEEDS_TIME,
                                                "Checked speed profile cannot fit the remaining time")
                        key = "rolling_lane_change_arrivals" if rolling else "parked_lane_change_arrivals"
                        action = self._receive_profile_on_checked_lane(task, msg, st, now, unfit, arrival,
                                                                      rolling=rolling, arrival_key=key)
                        if action is not None:
                            return action
        if (isinstance(unfit,str) and self.natural_source_pose is not None and self.entry.moved_route is not None
                and self.natural_since is not None and self.stop.ready(.30,5)
                and RouteEpochRecovery._park_feedback(msg,st) and self.entry._matches(current,msg.scene_status)):
            advance = self.evidence["natural_advances"][-1]
            speed = advance["sdk_pose"]["speed_mps"]
            distance = self.entry._distance_to_start(task,st,current)
            travelled = math.dist(self.natural_source_pose,(st.x,st.y))
            capture = min(2.*msg.main_vehicle.length,.5+.35*speed+speed**2/3.)
            if (advance["to"] == self.index+1 and math.isfinite(speed) and 0. <= speed
                    and 3. < distance <= capture and travelled <= capture):
                ready,_ = self.entry._entry_geometry(task,msg,st,start_limit_m=capture)
                if ready is not None:
                    self.evidence.setdefault("parked_after_natural_braking",{})[self.index+1] = {
                        "distance_to_marker_m":round(distance,3), "measured_travel_m":round(travelled,3),
                        "initial_speed_mps":speed, "lane":ready[1]}
                    return self._refuse(msg,st,Refusal.ROUTE_UNVERIFIED,unfit)
        if (self.natural_since is not None and current.name in self.vertical_parking
                and self.natural_source_pose is not None and self.index > 0 and self.index - 1 in task.elements_completed
                and self.entry._matches(current, msg.scene_status) and self.entry.moved_route is not None
                and self.stop.ready(.30, 5) and RouteEpochRecovery._park_feedback(msg, st)):
            previous = task.elements[self.index - 1].end_point
            xy = st.x, st.y
            at_previous = (task._distance(*self.natural_source_pose, previous) <= _GOAL_TOL
                           and task._distance(*xy, previous) <= _GOAL_TOL)
            car = msg.main_vehicle
            gap = task._distance(*xy, current.start_point)
            if at_previous and 3. < gap <= 2. * car.length:
                ready = self._connected_parking_pose(task, msg, st)
                if ready is not None:
                    self.evidence["parking_connected_entry"] = {"origin": self.natural_source_pose, "stopped_xy": xy,
                                                               "distance_to_marker_m": gap, "lane":ready[1]}
                    return self._activate(task, msg, st, now, ready)
                clock = msg.scene_status.used_time
                if self.stop.ready(1., 6) and 1. <= clock < msg.scene_status.time_limit - 4.:
                    self.pending = _NaturalRetry(task, self.index, self.entry.moved_route, msg, st, now, self.scene_key)
                    self.evidence["transitions"].append(self.pending.evidence)
                    api.retry_level()
                    return self._park(msg, st, "waiting_for_retry_evidence", "Previous checkpoint retained after parking handoff")
        if (current.name == "辅路驶入、驶出" and unfit is not None and not isinstance(unfit, str)
                and self.entry.moved_route is not None):
            action = self._receive_rolling_service_road(task, msg, st, now, unfit)
            if action is not None:
                return action
        if current.name == "车辆直行":
            self._finish_straight_park_window(task, msg, st, now)
        budget = getattr(self, "natural_budget", None)
        sim_used = float(getattr(msg.scene_status, "used_time", 0.0))
        if (self.natural_since is not None and budget is not None and budget < 18.0
                and now - self.natural_since >= budget - .10
                and (sim_used < 6.0 or abs(st.v) < .08
                     or RouteEpochRecovery._park_feedback(msg, st) or stopped_in_drive)):
            self.natural_budget = min(18.0, budget + 2.0)
        step_now = (max(now, self.stop.last[0] + 1e-4)
                    if self.stop.last is not None and now <= self.stop.last[0] else now)
        section = self.entry.moved_route
        if (slope_handoff and section is not None and section[0] == 0 and self.natural_since is not None
                and now - self.natural_since <= ROLLING_WINDOW_S):
            _, path, start, end = section
            approach = self._slope_approach_start(task, car, st, path, start)
            self.entry.moved_route = 0, path, approach, end
            try:
                action = super()._natural_entry(api, task, msg, st, step_now)
            finally:
                self.entry.moved_route = section
        else:
            action = super()._natural_entry(api, task, msg, st, step_now)
        if stopped_in_drive and self.active is None and action.vc.gear == GearMode.PARKING:
            brake = .13 if action.failure else .065
            return replace(action, vc=VehicleControl(gear=GearMode.DRIVE, brake=brake))
        return action

    def _receive_parked_roundabout(self, task, msg, st, now):
        section = self.entry.moved_route
        current = task.elements[self.index]
        if section is None or section[0] != 0 or self.natural_source_pose is None:
            return None
        previous = task.elements[self.index - 1]
        if task._distance(*self.natural_source_pose, previous.end_point) > _GOAL_TOL:
            return None
        advance = self.evidence["natural_advances"][-1]
        origin, speed = advance["sdk_pose"]["xy_m"], advance["sdk_pose"]["speed_mps"]
        car = msg.main_vehicle
        if (advance["to"] != self.index + 1 or not all(map(math.isfinite, origin))
                or not all(math.isfinite(v) and v > 0. for v in (speed, car.length, car.width))
                or task._distance(*origin, current.start_point) > 3.):
            return None
        distance = self.entry._distance_to_start(task, st, current)
        capture = .55 * speed + speed ** 2 / 2.4
        traveled = math.dist(origin, (st.x, st.y))
        if not 3. < distance <= min(car.length, capture, traveled) or traveled > capture:
            return None
        _, path, lo, hi = section
        projected = project_segment(path, st.x, st.y, lo, min(hi, lo + car.length))
        if projected is None or projected[0] - lo <= 3. or abs(projected[1]) > .45:
            return None
        readiness, _ = self.entry._entry_geometry(task, msg, st, start_limit_m=min(car.length, capture))
        if readiness is None:
            return None
        self.evidence["parked_roundabout_entry"] = {
            "distance_past_marker_m": round(projected[0] - lo, 3),
            "measured_braking_travel_m": round(traveled, 3), "arrival_speed_mps": speed, "lane": readiness[1],
        }
        return self._activate(task, msg, st, now, readiness)

    def _finish_straight_park_window(self, task, msg, st, now):
        """Allow a completed bend's straight successor to finish confirming Park."""
        if (self.index == 0 or self.natural_since is None or self.natural_source_pose is None
                or "straight_park_feedback_extension" in self.evidence
                or now - self.natural_since < self.natural_budget
                or self.index - 1 not in task.elements_completed or not self.stop.first
                or not RouteEpochRecovery._park_feedback(msg, st)):
            return
        previous = task.elements[self.index - 1]
        if (previous.name != "连续转弯"
                or task._distance(*self.natural_source_pose, previous.end_point) > _GOAL_TOL):
            return
        first_wall, first_sim, parked_xy, first_clock = self.stop.first
        sdk_span = min(self.stop.last[1] - first_sim, self.stop.last[3] - first_clock)
        if (self.stop.count < 5 or sdk_span < .30 or now - first_wall >= .30
                or math.dist((st.x, st.y), parked_xy) > .015):
            return
        readiness, _ = self.entry._entry_geometry(task, msg, st)
        if readiness is not None:
            self.natural_budget += .40
            self.evidence["straight_park_feedback_extension"] = {
                "sdk_span_s": round(sdk_span, 3), "receive_span_s": round(now - first_wall, 3),
            }

    def _slope_approach_start(self, task, car, st, path, start):
        """Include a short part of the same published route before the slope marker."""
        begin = max(0., start - min(3., car.length / 2.))
        pose = project_segment(path, st.x, st.y, begin, start)
        if (pose is None or not begin < pose[0] < start or abs(pose[1]) > .55
                or abs(_angle_difference(st.yaw, pose[2])) > math.radians(8.)):
            return start
        previous = task.elements[self.index - 1].end_point
        return begin if task._distance(*self.natural_source_pose, previous) <= _GOAL_TOL else start

    def _receive_parked_slope(self, task, msg, st, now, *, service_brake=False):
        section = self.entry.moved_route
        recent = self.evidence["natural_advances"][-1]
        arrival = recent["sdk_pose"]
        car = msg.main_vehicle
        speed, origin = arrival["speed_mps"], arrival["xy_m"]
        if (section is None or section[0] != 0 or recent["to"] != self.index + 1
                or not all(math.isfinite(v) and v > 0. for v in (speed, car.length, car.width))
                or not all(map(math.isfinite, origin))
                or task._distance(*origin, task.elements[self.index].start_point) > 3.):
            return None
        _, path, start, end = section
        capture = min(4. * car.length, .55 * speed + speed**2 / 2.4)
        # The previous controller can hold its last accepted pose after a
        # protection trips. Measure travel from the frame that supplied speed.
        walked = math.dist(origin, (st.x, st.y))
        distance = self.entry._distance_to_start(task, st, task.elements[self.index])
        if walked > capture or (distance > 3. and distance > walked) or (distance <= 3. and not service_brake):
            return None
        pose = None
        if distance > 3.:
            pose = project_segment(path, st.x, st.y, start, min(end, start + capture))
            if (pose is None or pose[0] - start <= 3. or abs(pose[1]) > .55
                    or abs(_angle_difference(st.yaw, pose[2])) > math.radians(8.)):
                return None
            # Keep the verified route prefix around the stopped chassis.
            self.entry.moved_route = 0, path, max(start, pose[0] - 3.), end
        elif service_brake:
            self.entry.moved_route = 0, path, self._slope_approach_start(task, car, st, path, start), end
        try:
            readiness, reason = self.entry._entry_geometry(task, msg, st, start_limit_m=max(3., capture))
            if readiness is None:
                if service_brake:
                    self.evidence["slope_brake_entry_refusal"] = reason
                return None
            action = (self._activate(task, msg, st, now, readiness, rolling=True) if service_brake
                      else self._activate(task, msg, st, now, readiness))
            if action is not None and self.active is not None and self.refusal is None:
                self.evidence["parked_slope_entry"] = {
                    "distance_past_marker_m": round((pose or readiness[0])[0] - start, 3),
                    "braking_travel_m": round(walked, 3), "braking_origin_xy": origin, "initial_speed_mps": speed,
                    "lane": readiness[1], "hold": "service_brake" if service_brake else "parking",
                }
            return action
        finally:
            self.entry.moved_route = section

    def _parked_lane_change_arrival(self, task, msg, st):
        """Identify a stopped arrival on the receiving lane before its next route marker."""
        section, path, lo, hi = self.entry.moved_route
        car = msg.main_vehicle
        points = RouteEpochRecovery._prefix(msg)
        if (section != 0 or not points or math.dist(points[0][:2], (st.x, st.y)) > 3.
                or not all(math.isfinite(v) and v > 0. for v in (car.length, car.width))):
            return None
        body = VehicleFootprint(car.length, car.width)
        guard = ForwardEnvelope(task.static, body)
        marker = guard.route_pose(path, st, lo)
        lane = guard.lane_at(marker)
        if lane is None or guard.lane_at(st) != lane or not guard.legal_footprint(st):
            return None
        preview = guard.route_pose(path, st, min(hi, lo + 2. * car.length))
        if guard.lane_at(preview) != lane or not guard.legal_footprint(preview):
            return None
        center = next(reference for road, number, _, reference, _ in guard.lanes if (road, number) == lane)
        station, error, yaw = center.project(st.x, st.y)
        marker_s, _, marker_yaw = center.project(marker.x, marker.y)
        if (not 0. <= marker_s - station <= car.length / 2.
                or abs(error) > .55 or abs(_angle_difference(st.yaw, yaw)) > math.radians(8.)
                or abs(_angle_difference(marker.yaw, marker_yaw)) > math.radians(8.)):
            return None
        positions = [center.project(x, y) for x, y, _ in points]
        if (any(abs(e) > .75 for _, e, _ in positions)
                or any(not -.05 <= b[0] - a[0] <= 1.8 for a, b in zip(positions, positions[1:]))
                or positions[-1][0] < marker_s + car.length
                or not guard.can_stop(msg, replace(st, s=station), center, 0.)):
            return None
        return {"road_lane": list(lane), "before_marker_m": round(marker_s - station, 3),
                "lane_offset_m": round(error, 3), "parked_xy": [st.x, st.y]}

    def _receive_rolling_service_road(self, task, msg, st, now, profile):
        if (self.natural_since is None or self.natural_source_pose is None or not self.natural_source_gear2
                or self.index == 0 or self.index - 1 not in task.elements_completed
                or task.elements[self.index - 1].name != "匝道行驶"
                or not hasattr(profile.path, "vehicle_heading_at")
                or not self.entry._matches(task.elements[self.index], msg.scene_status)):
            return None
        elapsed = now - self.natural_since
        previous = task.elements[self.index - 1].end_point
        if (not 0. <= elapsed <= ROLLING_WINDOW_S or not .45 <= st.v <= 3.0 or not rolling_feedback(msg, st)
                or math.dist(self.natural_source_pose, (previous.x, previous.y)) > _GOAL_TOL
                or math.dist(self.natural_source_pose, (st.x, st.y)) > .25 + (.20 + elapsed) * st.v):
            return None
        guard = profile.guard
        source = guard.lane_at(st)
        target = guard.lane_at(guard.route_pose(profile.path, st, 2.))
        if source is None or target is None or not guard.legal_footprint(st):
            return None
        if source != target:
            roads = {road.id: road for road in task.static.roads}
            if (source[0] == target[0] or target[0] not in roads[source[0]].successor_ids
                    or source[0] not in roads[target[0]].predecessor_ids):
                return None
        arrival = {"road_lane": source, "receiving_road_lane": target}
        return self._receive_profile_on_checked_lane(task, msg, st, now, profile, arrival, rolling=True,
                                                     arrival_key="rolling_service_road_arrivals")

    def _receive_profile_on_checked_lane(self, task, msg, st, now, profile, arrival, *, rolling, arrival_key):
        """Connect a verified pose immediately before an audited axle profile."""
        station, lateral, _ = _project(profile.path, st.x, st.y)
        car = msg.main_vehicle
        heading = profile.path.vehicle_heading_at(0.)
        if (not -car.length / 2. <= station <= -.05 or abs(lateral) > .35
                or abs(_angle_difference(st.yaw, heading)) > math.radians(8.)):
            return None
        extended = copy(profile)
        extended.path = AxleCenterPath([(st.x, st.y), *profile.path.pts])
        extended.station = extended.cumulative = np.asarray(extended.path.cum)
        extended.end = extended.path.length
        extended.guarded = np.r_[True, profile.guarded]
        extended.speed = np.r_[min(2.5, profile.speed[0]), profile.speed]
        extended.geometry = PathTools(extended.path, task.sp.smooth_window)
        local = replace(st, s=0., e=0.)
        checked = extended.path
        if rolling:
            # The published tail is unchanged. Sweep the new prefix and its
            # overlap before entering with the measured rolling speed.
            overlap = min(profile.path.length, 2. * car.length)
            seam = extended.station[1] + overlap
            if abs(_angle_difference(extended.path.vehicle_heading_at(seam),
                                     profile.path.vehicle_heading_at(overlap))) > math.radians(.5):
                return None
            checked = AxleCenterPath(_slice(extended.path, 0., seam))
        speed = max(.35, st.v) if rolling else .35
        if (profile.guard.audit_route(checked, local) is not None
                or not profile.guard.can_stop(msg, local, extended.path, speed, steering=car.steering)):
            return None
        _, path, lo, hi = self.entry.moved_route
        pose = project_segment(path, st.x, st.y, max(0., lo - car.length / 2.), min(hi, lo + 3.))
        if pose is None:
            return None
        road, lane = arrival["road_lane"]
        entry_span = "rolling_entry_extension_m" if rolling else "parked_entry_extension_m"
        extended.evidence = {**profile.evidence, entry_span: round(extended.station[1], 3),
                             "planned_length_m": round(extended.end, 3),
                             "planned_time_s": round(extended.travel_time(extended.cumulative, extended.speed), 3)}
        self.evidence.setdefault(arrival_key, {})[self.index + 1] = arrival
        task.later_road_profiles[self.index] = extended
        try:
            return self._activate(task, msg, st, now, (pose, {"road": road, "lane": lane}), rolling=rolling)
        finally:
            task.later_road_profiles[self.index] = profile

    def _connected_parking_pose(self, task, msg, st):
        _, path, lo, hi = self.entry.moved_route
        car = msg.main_vehicle
        if not all(math.isfinite(v) and v > 0 for v in (car.length, car.width)):
            return None
        start = max(0., lo - 2. * car.length)
        pose = project_segment(path, st.x, st.y, start, lo)
        if (pose is None or abs(pose[1]) > .60 or abs(_angle_difference(st.yaw, pose[2])) > math.radians(20)
                or len(msg.trajectory) < 3 or math.dist((st.x, st.y), (msg.trajectory[0].x, msg.trajectory[0].y)) > 3.):
            return None
        prefix = [project_segment(path, p.x, p.y, start, hi) for p in msg.trajectory[:20]]
        if (any(p is None or abs(p[1]) > .60 for p in prefix) or prefix[-1][0] < lo + 2.
                or any(b[0] < a[0] - .05 for a, b in zip(prefix, prefix[1:]))):
            return None
        body = VehicleFootprint(car.length, car.width)
        guard = ForwardEnvelope(task.static, body)
        lane = guard.lane_at(st)
        position = (st.x, st.y, st.yaw)
        if (lane is None or not guard.legal_footprint(st)
                or any(body.aabb_overlap(to_local(position, obj)) < .26 for obj in obstacle_shapes(msg, position))):
            return None
        return pose, {"road": lane[0], "lane": lane[1], "continued_public_preview": True}

    def _short_dashed_approach(self, task, msg, st):
        if not RouteEpochRecovery._park_feedback(msg, st):
            return None
        _, path, lo, hi = self.entry.moved_route
        car = msg.main_vehicle
        if not 2. * car.length < hi - lo < 8. * car.length:
            return None
        route = RoutePath(_slice(path, lo, hi))
        body = VehicleFootprint(car.length, car.width)
        lanes = ForwardEnvelope(task.static, body)
        target = lanes.route_pose(route, st, route.length)
        source = lanes.lane_at(st)
        destination = lanes.lane_at(target)
        if source is None or destination is None or source == destination:
            return None
        guard = MarkedLaneChangeEnvelope(task.static, body, source, destination)
        if guard.dividers is None or guard.audit_route(route, st) is None:
            return None
        lane = next(item[3] for item in guard.lanes if item[:2] == destination)
        goal = task.elements[self.index].end_point
        station, _, _ = lane.project(goal.x, goal.y)
        # Match the receiving lane heading before braking at the checkpoint.
        # The SDK checkpoint remains the goal for the controller.
        stop = guard.route_pose(lane, st, min(lane.length, station + car.width / 2.))
        if math.dist((stop.x, stop.y), (goal.x, goal.y)) >= _GOAL_TOL:
            return None
        leg = approach(axle_pose((st.x, st.y, st.yaw)), axle_pose((stop.x, stop.y, stop.yaw)))
        if leg is None:
            return None
        points = [(x + AXLE_OFFSET * math.cos(yaw), y + AXLE_OFFSET * math.sin(yaw))
                  for x, y, yaw, _ in leg.samples]
        adjusted = AxleCenterPath(points)
        reference = RoutePath(points)
        nearest = reference.point_at(reference.project(goal.x, goal.y)[0])
        if (math.dist(nearest, (goal.x, goal.y)) > .65 or guard.audit_route(adjusted, st) is not None
                or guard.audit_route(reference, st) is not None
                or not guard.can_stop(msg, replace(st, s=0.), reference, 0.)):
            return None
        self.evidence.setdefault("short_dashed_approaches", {})[self.index + 1] = {
            "published_source": source, "published_destination": destination,
            "parking_origin_xy": [st.x, st.y], "length_m": round(reference.length, 3),
            "closest_checkpoint_m": round(math.dist(nearest, (goal.x, goal.y)), 3)}
        return reference, leg

    def _activate(self, task, msg, st, now, readiness, *, rolling=False):
        element = task.elements[self.index]
        if self.index in self.signal_prefixes and self.prefix_running != self.index:
            profile, _, _ = self.signal_prefixes[self.index]
            station, lateral, yaw = profile.path.project(st.x, st.y)
            if (station <= profile.guard.body.length and abs(lateral) <= .55
                    and abs(_angle_difference(st.yaw, yaw)) <= math.radians(8.)
                    and profile.guard.legal_footprint(st)):
                action = super()._activate(task, msg, st, now, readiness, rolling=rolling)
                if self.active is not None and getattr(self.active.controller, "profile", None) is profile:
                    self.prefix_running = self.index
                    self.transfer_attempt = None
                return action
        if not rolling and element.name == "车辆变道":
            approach_plan = self._short_dashed_approach(task, msg, st)
            if approach_plan is not None:
                approach_path, leg = approach_plan
                published = self.entry.moved_route
                self.entry.moved_route = 0, approach_path, 0., approach_path.length
                try:
                    out = super()._activate(task, msg, st, now, readiness)
                finally:
                    self.entry.moved_route = published
                if self.active is not None and self.refusal is None:
                    control = self.active.controller
                    control.sp = replace(control.sp, v_cruise=min(2.2, control.sp.v_cruise))
                    control.ctrl.lon.v_cruise = min(2.2, control.ctrl.lon.v_cruise)
                    if self.active.lane_change is not None:
                        self.active.lane_change = _ShortChangeTraffic(
                            self.active.lane_change, leg, self.active.guard.body,
                            self.evidence["short_dashed_approaches"][self.index + 1])
                return out
        if element.name in self.vertical_parking:
            if rolling:
                return None
            directory, geometry, _ = self.capture_settings
            self.parker = ContinuousSweptParking(geometry, element.end_point, directory)
            self.park_readiness = readiness
            self.park_times = st.sim_t, st.sim_t
            self.entry._rebase(task, st, readiness[0])
            task.parking_tasks[self.index] = self.parker
            self.evidence["swept_parking"] = self.parker.acceptance
            self.evidence["entries"].append({"index": self.index + 1, "rolling": False, "lane": readiness[1],
                                             "pose": self.entry._pose(st, msg)})
            self.refusal = self.natural_since = self.natural_source_pose = None
            return self._park(msg, st, "parking_armed", "Stationary parking handoff verified")
        if element.name not in self.junction_names or self.index in self.unsigned_junctions:
            return super()._activate(task, msg, st, now, readiness, rolling=rolling)
        controller = L5JunctionRelease()
        controller.verify_crossroad_strip = element.name == "十字路口通行"
        controller.slope_successor = (element.name == "绿灯禁行" and self.index + 1 < len(task.elements)
                                      and task.elements[self.index + 1].name == "上下坡驻车")
        controller.target_index = controller.entry.target_index = self.index
        controller.target_route = controller.entry.moved_route = self.entry.moved_route
        if element.name == "十字路口通行" and self.prefix_running == self.index:
            centered = _center_crossing_on_receiving_lane(task, element, controller.target_route, st,
                                                          msg.main_vehicle)
            if centered is not None:
                controller.target_route, measured = centered
                controller.evidence["receiving_axis_correction_m"] = measured
        alignment = readiness[1].get("parked_alignment")
        if alignment is not None and not rolling:
            _, path, _, end = self.entry.moved_route
            points = alignment["approach_xy"] + _slice(path, alignment["join_s"], end)[1:]
            approach_path = RoutePath(points)
            controller.target_route = (0, approach_path, 0., approach_path.length)
        directory, geometry, save_image = self.capture_settings
        controller.configure_capture(directory / f"element-{self.index + 1:02d}", geometry, save_image)
        controller.receive_camera(self.camera_frames)
        control = self.entry._safe_control(msg, st)
        if rolling:
            if not controller.arm_rolling(task, msg, st, control, readiness, now, gear2=self.natural_source_gear2):
                return self._activation_refusal(msg, st, Refusal.SIGNAL_UNVERIFIED,
                                                "No verified rolling entry into the protected crossing", True)
            action = rolling_control(msg.main_vehicle, "Protected intersection handoff verified")
        else:
            action = controller._start_stop_line_survey(task, msg, st, control, readiness)
            if action.failure or controller.signal is None:
                return self._refuse(msg, st, Refusal.SIGNAL_UNVERIFIED, action.failure or action.note)
        self.entry._rebase(task, st, readiness[0])
        self.junction = self.last_junction = controller
        self.evidence.setdefault("junctions", {})[self.index + 1] = controller.evidence
        self.evidence["entries"].append({"index": self.index + 1, "lane": readiness[1], "rolling": rolling,
                                         "pose": self.entry._pose(st, msg)})
        self.refusal = self.active = self.natural_since = self.natural_source_pose = self.final_hold_since = None
        self.natural_source_gear2 = False
        return action

    def _transfer_signal_prefix(self, task, msg, st, now):
        profile, switch, lane = self.signal_prefixes[self.index]
        station = profile.path.project(st.x, st.y)[0]
        if station < switch:
            return None
        previous = self.active.last_motion
        dt = st.sim_t - self.active.last_sim
        if (previous is None or self.active.position_timing is not None or not 0. < dt <= .12
                or not all(map(math.isfinite, (st.x, st.y, st.yaw, st.v, st.a, msg.scene_status.used_time)))
                or msg.scene_status.used_time < self.active.last_clock
                or math.dist((st.x, st.y), (previous.x, previous.y)) > .25 + max(0., st.v) * dt):
            return None
        parked = RouteEpochRecovery._park_feedback(msg, st)
        if self.transfer_attempt is not None and (not parked or self.transfer_attempt == "parked"):
            return None
        if profile.guard.lane_at(st) != lane or not profile.guard.legal_footprint(st):
            return None
        section, path, lo, hi = self.entry.moved_route
        pos = project_segment(path, st.x, st.y, lo, hi)
        if (pos is None or abs(pos[1]) > .55 or abs(_angle_difference(pos[2], st.yaw)) > math.radians(8.)
                or not profile.guard.can_stop(msg, replace(st, s=station), profile.path, max(.35, st.v))):
            return None
        if not parked and (st.v < .45 or not self.active.started):
            return None
        self.transfer_attempt = "parked" if parked else "rolling"
        self.natural_source_gear2 = not parked and self.active.controller.power.gear2_confirmed
        original = self.entry.moved_route
        self.entry.moved_route = section, path, max(lo, pos[0] - 2. * profile.guard.body.length), hi
        try:
            result = self._activate(task, msg, st, now, (pos, {"road": lane[0], "lane": lane[1]}), rolling=not parked)
        finally:
            self.entry.moved_route = original
        if self.junction is not None:
            self.junction.evidence["unsigned_approach_transfer"] = {
                "station_m": round(station, 3), "incoming_lane": list(lane), "xy": [st.x, st.y],
                "speed_mps": st.v, "mode": self.transfer_attempt}
            self.prefix_running = None
        return result

    def step(self, api, task, msg, st, normal, *, now, sdk_running):
        if (self.active is not None and self.index == self.prefix_running and not self.fatal and not self.refusal
                and self.pending is None and sdk_running and api.get_scene_static_data() is task.static
                and task.observed_index == self.index and self.entry._matches(task.elements[self.index], msg.scene_status)):
            action = self._transfer_signal_prefix(task, msg, st, now)
            if action is not None:
                return action
        if isinstance(self.active, _SlopeReceiveDrive):
            self.evidence["slope_pose_timing"] = self.active.pose_timing_evidence
        if isinstance(self.active, _L5TimedDrive) and self.active.pose_timing_evidence:
            self.evidence.setdefault("parked_position_timing", {})[self.index + 1] = self.active.pose_timing_evidence
        if self.parker is not None:
            start, previous = self.park_times
            status = msg.scene_status
            if (not sdk_running or api.get_scene_static_data() is not task.static or task.observed_index != self.index
                    or not self.entry._matches(task.elements[self.index], status)):
                return self._park(msg, st, "parking_identity_lost", "Parking session identity lost", failure=True)
            if not 0. < st.sim_t - previous <= .20 or not math.isfinite(status.used_time):
                return self._park(msg, st, "parking_feedback_lost", "Parking clock discontinuity", failure=True)
            self.park_times = start, st.sim_t
            out = self.parker.step(msg, replace(st, sim_t=st.sim_t - start), st.sim_t - previous)
            self.evidence["state"] = self.parker.state
            if out.failure:
                fallback = (not self.parker.legs and msg.main_vehicle.gear == GearMode.PARKING and abs(st.v) <= .05
                            and out.failure in ("no swept-safe approach and insertion in either direction",
                                                "no published parking slot", "no whole-body terminal with road and obstacle margins"))
                self.parker = None
                if fallback:
                    return super()._activate(task, msg, st, now, self.park_readiness)
                return self._refuse(msg, st, Refusal.PARKING_FAILED, out.failure)
            if status.time_limit - status.used_time < 7. and not self.parker.acceptance.get("complete"):
                self.parker = None
                return self._refuse(msg, st, Refusal.PARKING_FAILED, "Measured time budget expired during parking")
            return replace(out, done=False)
        controller = self.junction
        if controller is not None:
            observed = task.observed_index
            if not sdk_running or api.get_scene_static_data() is not task.static:
                return self._park(msg, st, "session_unavailable", "SDK stream or public map identity lost", failure=True)
            if observed == self.index + 1 and self.entry._matches(task.elements[observed], msg.scene_status):
                previous = controller.last_state
                self.natural_source_pose = (previous.x, previous.y) if previous is not None else None
                self.natural_source_gear2 = bool(controller.approach_power and controller.approach_power.gear2_confirmed)
                self.index = observed
                self.junction = None
            elif observed == self.index and self.entry._matches(task.elements[self.index], msg.scene_status):
                output = controller.step(api, task, msg, st, normal, now=now, sdk_running=sdk_running)
                if output.failure:
                    self.junction = None
                    return self._refuse(msg, st, Refusal.SIGNAL_UNVERIFIED, output.failure)
                self.evidence["state"] = controller.evidence["state"]
                return replace(output, done=False)
            else:
                return self._park(msg, st, "identity_unverified", "Protected crossing element identity lost", failure=True)
        return super().step(api, task, msg, st, now=now, sdk_running=sdk_running)
