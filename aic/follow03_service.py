"""Scene 03 follow candidate using observed distance and a stop reserve."""
from __future__ import annotations

import math

from metacar import GearMode, VehicleControl

from .geometry import RoutePath
from .stop02_service import Stop02Start
from .tasks import FollowTask, TaskOutput, find_leader, read_speed_limit


class Follow03Tracker:
    """Conserve the last observed forward position if the lead leaves sensor range."""

    def __init__(self, lane, route):
        self.mode = "无前车"
        self.lane = lane
        self.route = route
        self.observed = None
        self.length = None
        self.minimum = None
        self.minimum_unobserved = None
        self.observed_frames = 0
        self.observed_beyond_route_frames = 0
        self.unobserved_frames = 0

    def update(self, msg, path, s_self):
        pose = msg.pose_gnss
        _, _, heading = path.project(pose.pos_x, pose.pos_y)
        def ahead(x, y):
            return (x - pose.pos_x) * math.cos(heading) + (y - pose.pos_y) * math.sin(heading)

        observation_path = self.lane or path
        observation_s = observation_path.project(pose.pos_x, pose.pos_y)[0] if self.lane else s_self
        found = find_leader(msg, observation_path, observation_s)
        if found is not None:
            _, speed, lead = found
            gap = ahead(lead.pos_x, lead.pos_y)
            self.observed = lead.pos_x, lead.pos_y
            self.length = lead.length
            self.minimum = gap if self.minimum is None else min(gap, self.minimum)
            self.observed_frames += 1
            self.observed_beyond_route_frames += s_self + gap > self.route.length
            self.mode = "观测"
            return gap, speed
        self.unobserved_frames += 1
        if self.observed is None:
            self.mode = "无前车"
            return None
        gap = ahead(*self.observed)
        self.minimum_unobserved = gap if self.minimum_unobserved is None else min(gap, self.minimum_unobserved)
        self.mode = "前车失联，保留最后位置"
        return gap, 0.


class Follow03ServiceTask(FollowTask):
    title = "03 车辆跟随 · 平顺起步与制动空间"

    def __init__(self, path, goal, sp, *, static):
        super().__init__(path, goal, sp)
        matches = []
        terminal = path.pts[-1]
        terminal_yaw = path.project(*terminal)[2]
        for road in static.roads:
            for lane in road.lanes:
                if len(lane.path_points) < 2:
                    continue
                center = RoutePath.from_route(lane.path_points)
                station, error, yaw = center.project(*terminal)
                if abs(error) < .45 and math.cos(yaw - terminal_yaw) > .95 and center.length - station > .7:
                    matches.append((lane.id, center))
        self.leader_lane, observation_path = matches[0] if len(matches) == 1 else (None, None)
        self.tracker = Follow03Tracker(observation_path, path)
        self.departure = Stop02Start()
        self.body = None
        self.last_accel = 0.
        self.recent_peak_until = -math.inf

    def _drive(self, st, dt, target):
        forecast = st.a + 2.5 * max(0., st.a - self.last_accel)
        self.last_accel = st.a
        if self.departure.ready:
            previous_throttle = self.ctrl.lon.thr
            control = super()._drive(st, dt, target)
            if st.v < 3.5 and target > st.v:
                if forecast > 2.35 and self.body.throttle >= .007:
                    self.recent_peak_until = st.sim_t + .10
                if st.sim_t < self.recent_peak_until and st.a > .45:
                    control.throttle = 0.
                    control.brake = max(.030, control.brake)
                else:
                    ceiling = .0105 + .0024 * max(0., st.v - 2.25)
                    ramp = previous_throttle + .014 * min(dt, .05)
                    control.throttle = min(control.throttle, ceiling, ramp)
                self.ctrl.lon.thr, self.ctrl.lon.brk = control.throttle, control.brake
            return control
        steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
        if target < max(.35, st.v - .08):
            brake = min(.080, .032 + .045 * max(0., st.v - target))
            return VehicleControl(gear=GearMode.DRIVE, brake=brake, steering=steering)
        throttle, brake = self.departure.step(st, self.body, dt)
        if self.departure.ready:
            self.ctrl.lon._launched = True
            self.ctrl.lon.sync_to(st.v)
            self.ctrl.lon.thr = min(throttle, self.body.throttle)
        return VehicleControl(gear=GearMode.DRIVE, throttle=throttle, brake=brake, steering=steering)

    def step(self, msg, st, dt):
        self.body = msg.main_vehicle
        speed_limit = read_speed_limit(msg)
        if speed_limit is not None:
            self.speed_limit = speed_limit
        target = min(self.ctrl.taper_speed(st.d_goal), self.speed_limit or 60. / 3.6)
        lead = self.tracker.update(msg, self.path, st.s)
        if lead is None:
            target = min(target, 2.4)
            gap = None
        else:
            gap, lead_speed = lead
            body_spacing = (self.body.length + max(0., self.tracker.length)) / 2. + 1.2
            distance_to_reserve = gap - max(self.sp.gap_min, body_spacing)
            available_gap = distance_to_reserve - .45 * max(0., st.v)
            follow = lead_speed + self.k_gap * (gap - self.sp.gap_target - self.margin)
            braking_speed = math.sqrt(2. * 1.4 * max(0., available_gap))
            target = max(0., min(target, follow, braking_speed))
            if available_gap <= 0. and st.v > .10:
                steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
                return TaskOutput(self.ctrl.brake_cmd(.18, steering), gap=gap,
                                  note="前车制动余量不足", speed_limit=self.speed_limit)
        if target <= .035:
            steering = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
            control = self.ctrl.brake_cmd(.035 if abs(st.v) < .25 else .065, steering)
        else:
            control = self._drive(st, dt, target)
        return TaskOutput(control, v_target=target, gap=gap,
                          note=self.tracker.mode, speed_limit=self.speed_limit)

    @property
    def acceptance(self):
        return {"follow03_service": {"observed_frames": self.tracker.observed_frames,
                                     "leader_lane_id": self.leader_lane,
                                     "observed_beyond_navigation_end_frames": self.tracker.observed_beyond_route_frames,
                                     "unobserved_frames": self.tracker.unobserved_frames,
                                     "minimum_observed_forward_gap_m": self.tracker.minimum,
                                     "minimum_unobserved_conservative_gap_m": self.tracker.minimum_unobserved,
                                     "required_center_gap_m": self.sp.gap_min}}
