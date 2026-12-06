"""Research-only MetaCar example feedback behind a measured straight-line stop envelope."""
import math
from bisect import bisect_left, bisect_right
from collections import deque
from dataclasses import replace
from types import SimpleNamespace

from .drive_history_trial import DriveHistoryTrial
from .parking_maneuver import NON_SOLID


# The two archived cut-to-peak delays were 0.301 s. Add one 160 ms stale-data budget
# and actuator/measurement margin. Effective cut-to-rest deceleration in the seven
# raw stops was >=1.09 m/s²; 0.90 is deliberately less demanding.
REACTION_BUDGET_S = .56
SERVICE_DECEL = .90
IMPULSE_RESERVE_MPS = 1.30
STAGE_SPEED_CEILING = 5.84
MAX_RESEARCH_PEDAL = .82115  # Upper previously observed command, never a switch condition.


def example_pedals(speed, target):
    effort = .2*(target-speed)+.2
    return (min(effort,1.),0.) if effort > 0. else (0.,min(-.5*effort,1.))


def stopping_reserve(speed):
    upper = max(0.,speed)+IMPULSE_RESERVE_MPS
    return 2.+REACTION_BUDGET_S*upper+upper**2/(2*SERVICE_DECEL), REACTION_BUDGET_S+upper/SERVICE_DECEL


def straight_reserve(msg, st, path, guard, *, preview_seconds=0.):
    """Verify whole swept rectangle around actual and reference headings, including moving objects."""
    distance, horizon = stopping_reserve(st.v)
    distance += preview_seconds * max(st.v, 0.)
    horizon += preview_seconds
    if path.length-st.s < distance+guard.body.length*.5:
        return "remaining_route", distance
    fx, fy = math.cos(st.yaw), math.sin(st.yaw)
    p0 = path.point_at(st.s)
    first, last = bisect_right(path.cum,st.s), bisect_left(path.cum,st.s+distance)
    points = [p0, *path.pts[first:last], path.point_at(st.s+distance)]
    anchor_dx, anchor_dy = p0[0]-st.x, p0[1]-st.y
    anchor_long = abs(anchor_dx*fx+anchor_dy*fy)
    anchor_lat = abs(-anchor_dx*fy+anchor_dy*fx)
    lateral = angle = 0.
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        if math.hypot(dx,dy) <= 1.e-6:
            continue
        angle=max(angle,abs(math.remainder(math.atan2(dy,dx)-st.yaw,2*math.pi)))
        lateral=max(lateral,abs(-(b[0]-p0[0])*fy+(b[1]-p0[1])*fx))
    if angle > math.radians(3.) or lateral > .40:
        return "braking_corridor_bends", distance
    body_radius=math.hypot(guard.line_car.length,guard.line_car.width)*.5
    rotation=body_radius*angle
    rectangle=SimpleNamespace(length=guard.line_car.length+distance+2*(rotation+anchor_long),
                              width=guard.line_car.width+2*(lateral+rotation+anchor_lat))
    mid=replace(st,x=st.x+.5*distance*fx,y=st.y+.5*distance*fy)
    if not guard._clear_lines(mid,rectangle):
        return "road_or_stop_line_in_reserve",distance
    lanes=guard._rollout_lane_candidates(st,distance)
    n=max(1,math.ceil(distance/1.0))
    for i in range(n+1):
        travel=distance*i/n
        measure=replace(st,x=st.x+travel*fx,y=st.y+travel*fy)
        ref=guard.route_pose(path,st,st.s+travel)
        ref=replace(ref,x=ref.x+st.x-p0[0],y=ref.y+st.y-p0[1])
        if guard.lane_at(measure,lanes) is None or guard.lane_at(ref,lanes) is None:
            return "unverified_braking_lane",distance
    for obj in msg.obstacles:
        if obj.type in NON_SOLID:
            continue
        values=(obj.pos_x,obj.pos_y,obj.vel_x,obj.vel_y,obj.length,obj.width)
        if not all(map(math.isfinite,values)) or min(obj.length,obj.width)<=0:
            return "unverified_obstacle",distance
        # Distance to the swept rectangle, dilated by the full obstacle radius and
        # its possible travel over the stopping horizon, in any direction.
        dx, dy = obj.pos_x-mid.x, obj.pos_y-mid.y
        outside_x = max(0., abs(dx*fx+dy*fy)-rectangle.length*.5)
        outside_y = max(0., abs(-dx*fy+dy*fx)-rectangle.width*.5)
        reach = .26+.5*math.hypot(obj.length,obj.width)+horizon*math.hypot(obj.vel_x,obj.vel_y)
        if math.hypot(outside_x,outside_y)<=reach:
            return "obstacle_in_braking_reserve",distance
    return "",distance


class OfficialFeedbackTrial:
    def __init__(self,target_kmh):
        if target_kmh not in (25,30):
            raise ValueError("Unsupported example feedback reference")
        self.target=target_kmh/3.6
        self.pedal_ceiling = MAX_RESEARCH_PEDAL
        self.hold_min_speed = 20./3.6
        self.phase="waiting"
        self.command=self.brake=0.
        self.first=self.started=self.ready=self.cut=self.previous_speed=None
        self.pre_cut=self.hold=self.released=self.capture_started=None
        self.negative_samples=0
        self.result=None
        self.emergency=False
        self.raw_effort=0.
        self.raw_previous=None
        self.comfort_over_5=0
        self.qualification=None
        self.sent_pedals = deque(maxlen=2)

    def stop(self,why,emergency=False):
        if self.result is None and self.started is not None:
            self.result,self.emergency=why,emergency
            self.command=0.

    def _drive_demand(self, st, car, desired):
        return desired

    def step(self,st,car,dt,*,reason,limit,approaching_end=False):
        t,v,a=st.sim_t,st.v,st.a
        if self.first is None:
            self.first=t
        if self.result is not None:
            return None
        if self.started is not None:
            self.comfort_over_5 += int(abs(a)>5.)
        if self.started is None:
            if t-self.first>42.:
                self.result="no_qualified_official_entry"
                return None
            if reason or not 4.70<=v<=4.83 or abs(a)>.35 or car.brake>.001 or not .020<=car.throttle<=.036:
                self.ready=None
                return None
            if self.ready is None:
                self.ready=t
            if t-self.ready<.55:
                return None
            self.started=t
            self.command=car.throttle
            self.phase="feedback"
        if (not all(map(math.isfinite,(dt,t,v,a,car.brake,car.throttle,limit))) or not 0.<dt<=.16
                or v>STAGE_SPEED_CEILING or v+IMPULSE_RESERVE_MPS>limit or v<4.25
                or a>13.0 or a< -3.0):
            self.stop("outside_measured_motion_envelope", True)
            return None
        if reason:
            # 205547 verified this low-output plateau for 30 s; its service-stop
            # envelope explicitly includes a 160 ms telemetry delay. End the trial
            # immediately at 90 ms. Keep hard braking for unverified motion or space.
            measured_plateau = (self.phase == "feedback" and 4.70 <= v <= 4.83 and abs(a) <= .65
                                and max(self.command, car.throttle) <= .634 and car.brake <= .002)
            service = reason == "freshness_over_90ms_with_verified_reserve" and measured_plateau
            self.stop(reason, emergency=not service)
            return None
        if t-self.started>32.:
            self.stop("straight_observation_budget")
            return None
        prev=v if self.previous_speed is None else self.previous_speed
        self.previous_speed=v
        # A discontinuous response withdraws torque immediately, independent of the bonus threshold.
        if self.phase=="feedback" and a>2.7:
            self.cut,self.pre_cut=t,prev
            self.phase="withdraw"
            self.command=self.brake=0.
        elif self.phase=="feedback" and v>=20./3.6:
            self.phase,self.capture_started="capture",t
        if self.phase=="withdraw":
            elapsed=t-self.cut
            if (v-self.pre_cut>1.18 or (elapsed>.12 and car.throttle>.002)
                    or (elapsed>.30 and car.brake<.016) or elapsed>.54):
                self.stop("uncontained_torque_or_brake", True)
                return None
            self.brake=min(.035,self.brake+.08*min(.05,dt))
            self.negative_samples=self.negative_samples+1 if (a<=0 and car.brake>=.018 and car.throttle<=.002) else 0
            if self.negative_samples>=2 and elapsed>=.25:
                if v<20./3.6:
                    self.stop("withdrawal_below_capture_speed")
                    return None
                self.phase,self.released="release",t
            return 0.,self.brake
        if self.phase=="release":
            self.brake=0.
            if a>2.7 or t-self.released>.30:
                self.stop("release_response_unverified", True)
                return None
            if car.brake<=.002 and car.throttle<=.002:
                self.phase,self.capture_started="capture",t
            return 0.,0.
        if self.phase=="capture" and (a>2.7 or v<19./3.6):
            self.stop("second_impulse" if a>2.7 else "higher_speed_decayed",a>2.7)
            return None
        if approaching_end:
            self.stop("approaching_end_of_verified_straight")
            return None
        target=min(20.5/3.6,self.target) if self.phase=="capture" else self.target
        throttle,brake=example_pedals(v,target)
        self.raw_effort=throttle
        if brake or car.brake>.002 or car.throttle>self.pedal_ceiling+.002:
            self.stop("pedals_or_reference_inconsistent",True)
            return None
        ceiling=.24 if self.phase=="capture" else self.pedal_ceiling
        desired = self._drive_demand(st, car, min(ceiling, throttle))
        if self.result is not None:
            return None
        # Limit rising effort and require its echo before issuing more. Reductions are immediate.
        permitted=self.command+.058*min(.05,dt) if self.command-car.throttle<=.006 else self.command
        self.command=min(desired,permitted)
        speed_qualified=(self.hold_min_speed<=v<=STAGE_SPEED_CEILING and abs(a)<.65
                         and desired>0. and car.throttle>.002)
        if speed_qualified:
            if self.hold is None:self.hold=t
            if t-self.hold>=8.:
                self.stop("sustained_speed_observed")
                return None
        else:
            self.hold=None
        # In 205547 the public echo matched one of the last two outputs to the
        # nearest 0.001. Pair it with a past output at native SDK time.
        acknowledged = any(
            0. < t-sent_time <= .12 and abs(car.throttle-sent_pedal) <= .0006
            for sent_time, sent_pedal in self.sent_pedals
        )
        self.sent_pedals.append((t, self.command))
        at_demand = acknowledged and abs(self.command-desired) < .001
        if self.phase=="feedback" and at_demand and v<18./3.6:
            if self.qualification is None:self.qualification=t
            if t-self.qualification>=8.:
                self.stop("feedback_dwell_on_plateau")
                return None
        else:
            self.qualification=None
        return self.command,0.


class RollingFeedbackTrial(OfficialFeedbackTrial):
    """Observe moderate official feedback on the upper side of a normal reacceleration."""

    def __init__(self, *, upper_coast=False):
        super().__init__(25)
        self.upper_coast_enabled = upper_coast
        self.upper_coast_at = self.zero_echo_at = self.reengaged_at = None
        self.entry = DriveHistoryTrial("capture")
        self.crossing = None
        self.pedal_ceiling = .634  # Highest normal echo in run 205547; no high-effort onset.
        self.hold_min_speed = 17.60 / 3.6  # Above the entire 17.18-17.26 reference band.

    def _drive_demand(self, st, car, desired):
        if not self.upper_coast_enabled or self.reengaged_at is not None or self.phase != "feedback":
            return desired
        if self.upper_coast_at is None:
            if st.v < 4.95 or not 0. < st.a <= 2.7 or car.throttle > .045:
                return desired
            self.upper_coast_at = st.sim_t
        if car.throttle <= .001 and self.zero_echo_at is None:
            self.zero_echo_at = st.sim_t
        elapsed = st.sim_t - self.upper_coast_at
        if elapsed > .12 and car.throttle > .001:
            self.stop("upper_coast_echo_unconfirmed", emergency=True)
            return 0.
        if st.v < 4.86 or elapsed > .36:
            self.stop("upper_coast_window_closed")
            return 0.
        if self.zero_echo_at is None or st.sim_t-self.zero_echo_at < .10 or st.a > .65:
            return 0.
        self.reengaged_at = st.sim_t
        return desired

    def step(self, st, car, dt, *, reason, limit, approaching_end=False):
        if self.result is not None:
            return None
        if self.crossing is None:
            previous_command = self.entry.command
            clear = (not reason and not approaching_end and math.isfinite(limit)
                     and st.v + IMPULSE_RESERVE_MPS <= limit and car.brake <= .002)
            pedal = self.entry.update(st, car.throttle, dt, clear=clear)
            self.phase = "rolling_" + self.entry.phase
            self.started = self.entry.started
            self.first = self.entry.first_trial_frame
            if self.entry.result is not None:
                self.result = reason or self.entry.result
                self.emergency = self.started is not None
                return None
            if self.entry.capture is None:
                return (pedal, 0.) if pedal is not None else None
            self.crossing = dict(self.entry.capture)
            self.phase = "feedback"
            self.command = previous_command
            self.previous_speed = st.v
        return super().step(st, car, dt, reason=reason, limit=limit, approaching_end=approaching_end)
