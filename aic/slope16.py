"""Independent terminal-control candidate for scene 16 on the public incline route."""
import json
import math
import time

import numpy as np
from metacar import GearMode, VehicleControl

from .acceptance import RoadObservations, _segment_hits_box
from .tasks import StopTask, TaskOutput, read_speed_limit


def clamp(value, low, high):
    return max(low,min(high,value))


class SlopeServiceStop(StopTask):
    title = "16 上下坡连续服务制动"
    manages_completion = True

    def __init__(self, path, goal, sp, *, static, directory):
        super().__init__(path,goal,sp)
        station = path.project(goal.x,goal.y)[0]
        before = path.point_at(max(0.0,station-2.5))
        tangent = math.atan2(goal.y-before[1],goal.x-before[0])
        self.tangent = math.cos(tangent), math.sin(tangent)
        self.lines = RoadObservations(static,"shangxiapotingche").lines.reshape(-1,2,2)
        self.phase = "approach"
        self.clock = None
        self.coast = -0.35
        self.accel = 0.0
        self.pedal = 0.0
        self.filtered_a = 0.0
        self.first_park_request_s = None
        self.first_park_feedback_s = None
        self.strict_since = None
        self.strict_hold_s = 0.0
        self.verified_stationary_since = None
        self.speed_limit = 60.0/3.6
        self.safety_stops = 0
        self.trace = (directory/"slope16-motion.jsonl").open("w",encoding="utf8",buffering=32768)
        self.acceptance = {}

    def swept_boundary(self, st, car):
        theta = st.yaw
        c,s = math.cos(theta),math.sin(theta)
        if not len(self.lines):
            return False
        local = (self.lines-(st.x,st.y)) @ np.array([[c,-s],[s,c]])
        selected = np.all(local.min(axis=1)<(8.0,3.0),axis=1) & np.all(local.max(axis=1)>(-4.0,-3.0),axis=1)
        reach = max(0.0,st.v)*0.26
        # For this straight approach, test the full body from its rear bumper to the preview front bumper.
        sweep = local[selected] - (reach/2,0.0)
        return not any(_segment_hits_box(line.ravel(),(car.length+reach)/2+0.12,car.width/2+0.12) for line in sweep)

    def forward_clear(self, msg, st, car):
        c,s = self.tangent
        stopping_distance = max(2.0,0.27*max(st.v,0.0) + st.v*st.v/3.4 + 0.8)
        for item in msg.obstacles:
            if item.type.name in {"ROAD_MARK","PARKING_SLOT"}:
                continue
            for horizon in (0.0,0.5,1.0):
                dx = item.pos_x + horizon*item.vel_x - st.x
                dy = item.pos_y + horizon*item.vel_y - st.y
                radius = math.hypot(item.length,item.width)/2 + 0.2
                if (abs(-s*dx+c*dy) <= car.width/2+radius
                        and -car.length/2-radius <= c*dx+s*dy <= car.length/2+radius+stopping_distance):
                    return False
        return True

    def estimate_coast(self, st, car, dt):
        self.filtered_a += (1.0-math.exp(-dt/0.16)) * (st.a-self.filtered_a)
        if car.gear == GearMode.DRIVE and st.v > 0.32:
            positive = 173.0*max(0.0,car.throttle-0.004)
            coast_sample = clamp(st.a-positive+39.0*car.brake,-2.6,0.35)
            self.coast += (1.0-math.exp(-dt/0.6))*(coast_sample-self.coast)

    def service(self, st, car, remaining, dt, steer):
        nominal = min(self.speed_limit,2.8,math.sqrt(1.36*max(0.0,remaining-0.035)))
        follow = clamp(1.65*(nominal-st.v)-0.24,-1.42,0.68)
        self.accel += clamp(follow-self.accel,-2.25*dt,1.8*dt)
        net = self.accel-self.coast
        if net > 0.18 and remaining > 0.085:
            demand = min(0.017,0.004+net/173.0)
        elif net < -0.16:
            demand = max(-0.052,net/39.0)
        else:
            demand = 0.0
        # Anticipate overshoot while the already applied torque is still settling.
        predicted_v = st.v + 0.14*max(0.0,st.a)
        service_room = max(0.0,remaining-0.025)
        stopping_room = 0.13*predicted_v+predicted_v**2/3.6
        if stopping_room > service_room and st.v > 0.14:
            demand = min(demand,-min(0.072,0.022+0.13*(stopping_room-service_room)))
        if st.a > 2.8 and st.v < 1.4:
            demand = min(demand,0.0)
        if remaining <= 0.07 or st.v < -0.065:
            demand = min(demand,-0.048)
        self.pedal += clamp(demand-self.pedal,-0.42*dt,0.11*dt)
        throttle = max(0.0,self.pedal) if car.brake < 0.01 else 0.0
        brake = max(0.0,-self.pedal)
        return VehicleControl(gear=GearMode.DRIVE,throttle=throttle,brake=brake,steering=steer),nominal

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        dt = clamp(dt,0.005,0.065)
        offset = time.monotonic()-st.sim_t
        self.clock = offset if self.clock is None else min(offset,self.clock+0.001*dt)
        frame_age = max(0.0,offset-self.clock)
        c,s = self.tangent
        dx,dy = self.goal.x-st.x,self.goal.y-st.y
        signed_error = c*dx+s*dy
        remaining = signed_error+0.075
        aligned = abs(-s*dx+c*dy) <= 0.16
        sign = read_speed_limit(msg)
        if sign is not None:
            self.speed_limit = min(60.0/3.6,sign)
        steer = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
        self.estimate_coast(st,car,dt)
        clear = self.swept_boundary(st,car) and self.forward_clear(msg,st,car)
        settled = abs(st.v)<=0.045 and abs(self.filtered_a)<=0.34
        in_goal = abs(signed_error)<=0.155 and aligned
        if self.phase == "parking":
            control = VehicleControl(gear=GearMode.PARKING,brake=0.09,steering=0.0)
            target = 0.0
        elif not clear or (frame_age > 0.12 and self.phase != "secure"):
            self.safety_stops += 1
            self.pedal = -0.12
            control = VehicleControl(gear=GearMode.DRIVE,brake=0.14 if abs(st.v)>0.25 else 0.085,steering=steer)
            target = 0.0
        elif self.phase == "secure":
            if not in_goal or not settled:
                self.verified_stationary_since = None
                if not in_goal:
                    self.phase = "service"
            elif self.verified_stationary_since is None:
                self.verified_stationary_since = st.sim_t
            elif st.sim_t-self.verified_stationary_since >= 0.10:
                self.phase = "parking"
                self.first_park_request_s = st.sim_t
            gear = GearMode.PARKING if self.phase == "parking" else GearMode.DRIVE
            self.pedal = max(-0.078,self.pedal-0.58*dt)
            control = VehicleControl(gear=gear,brake=max(0.0,-self.pedal),steering=0.0)
            target = 0.0
        elif in_goal and -0.10 <= st.v <= 0.37 and abs(car.throttle)<0.006:
            # Build the incline hold before speed crosses zero. Keep it latched
            # while the measured motion settles and wait for D to P handoff criteria.
            self.phase = "secure"
            self.verified_stationary_since = st.sim_t if settled else None
            self.pedal = min(self.pedal,-0.024)
            control = VehicleControl(gear=GearMode.DRIVE,brake=-self.pedal,steering=steer)
            target = 0.0
        elif remaining <= 6.2 or self.phase == "service":
            if self.phase != "service":
                self.phase = "service"
                self.pedal = car.throttle-car.brake
                self.accel = clamp(self.filtered_a,-1.3,0.4)
            control,target = self.service(st,car,remaining,dt,steer)
        else:
            target = min(self.speed_limit,self.stop_taper(remaining))
            control = self._drive(st,dt,target)

        if self.first_park_feedback_s is None and car.gear==GearMode.PARKING and self.first_park_request_s is not None:
            self.first_park_feedback_s = st.sim_t
        strict = self.phase=="parking" and in_goal and st.v==0.0 and st.a==0.0
        if not strict:
            self.strict_since = None
        elif self.strict_since is None:
            self.strict_since = st.sim_t
        self.strict_hold_s = 0.0 if self.strict_since is None else st.sim_t-self.strict_since
        self.acceptance.update(complete=self.strict_hold_s>=self.sp.hold_sec,strict_hold_s=self.strict_hold_s,
                               position_error_m=math.hypot(dx,dy),parking_feedback=car.gear==GearMode.PARKING,
                               parking_gear_command_s=self.first_park_request_s,
                               parking_gear_feedback_s=self.first_park_feedback_s,safety_stop_frames=self.safety_stops)
        self.trace.write(json.dumps(dict(t=st.sim_t,v=st.v,a=st.a,s=st.s,d=remaining,error=signed_error,
                                         x=st.x,y=st.y,z=msg.pose_gnss.pos_z,steer=control.steering,phase=self.phase,
                                         gear=control.gear.name,gear_feedback=car.gear.name,throttle=control.throttle,
                                         brake=control.brake,throttle_feedback=car.throttle,brake_feedback=car.brake,
                                         coast=self.coast,target=target,frame_age=frame_age,clear=clear,
                                         utc_epoch_s=time.time(),strict_hold_s=self.strict_hold_s))+"\n")
        return TaskOutput(control,v_target=target,speed_limit=self.speed_limit,note=self.phase)

    def finish_evidence(self):
        self.trace.close()
