"""Opt-in low-speed actuation for the checked vertical parking geometry."""
import json
import math
import time

from metacar import GearMode,VehicleControl

from .parking_maneuver import CheckedLeadParking
from .tasks import MarkingPastParkTask


def clip(value, low, high):
    return min(high,max(low,value))


class ParkingDrive:
    def __init__(self):
        self.gear = None
        self.pedal = 0.0
        self.filtered_a = 0.0
        self.previous_a = 0.0
        self.quiet_until = 0.0
        self.armed = True
        self.departure = None
        self.moving = False

    def step(self, st,car,dt,target,direction):
        dt = min(0.055,dt)
        now = st.sim_t
        speed,accel = direction*st.v,direction*st.a
        if self.gear!=car.gear:
            self.__init__()
            self.gear=car.gear
            self.pedal=min(0.0,car.throttle-car.brake)
        self.filtered_a += (1.0-math.exp(-dt/0.095))*(accel-self.filtered_a)
        rate = max(0.0,accel-self.previous_a)
        self.previous_a = accel
        speed_ahead = speed + 0.17*max(0.0,self.filtered_a) + 0.045*rate
        if self.departure is None:
            self.departure = now
        self.moving |= speed>0.34
        if accel<0.23:
            self.armed = True
        if direction>0 and self.armed and 0.055<speed<1.3 and car.throttle>=0.003:
            # Applied throttle at the drive dead zone precedes the observed
            # positive torque spike by several frames. Detect the first rising
            # edge before the speed feedback itself reaches the tracking cap.
            if accel>0.32 and accel+2.4*rate>1.14:
                self.armed = False
                self.quiet_until = now+0.145
                strength = clip((speed-0.06)/0.23,0.0,1.0)
                self.pedal = -0.060*strength
                return 0.0,-self.pedal
        elif (self.armed and 0.025<speed<1.25 and car.throttle>=0.004
                and accel>0.72 and accel+2.3*rate>2.4):
            self.armed = False
            self.quiet_until = now+0.13
        if now<self.quiet_until and speed>0.12 and accel>0.20:
            demand = -(0.058 if direction>0 else min(0.040,0.014+0.033*max(0.0,speed_ahead-target+0.21)))
        elif speed_ahead > target+0.075:
            demand = -min(0.043,0.007+0.048*(speed_ahead-target))
        elif target-speed_ahead > 0.025:
            error = target-speed_ahead
            if not self.moving and speed<0.18:
                demand = min(0.0148,0.0057+0.0021*(now-self.departure))
            else:
                demand = clip(0.0091 + 0.0057*error - 0.0015*self.filtered_a,0.0047,0.0157)
        else:
            demand = max(0.0,self.pedal-0.016*dt)
        if speed < -0.10:
            demand = min(demand,-0.040)
        self.pedal += clip(demand-self.pedal,-0.31*dt,0.086*dt if self.pedal<0 else 0.032*dt)
        return max(0.0,self.pedal) if car.brake<0.012 else 0.0,max(0.0,-self.pedal)


class SmoothVerticalManeuver(CheckedLeadParking):
    confirm_cusp_park = True

    def __init__(self):
        super().__init__()
        self.motion = ParkingDrive()
        self.feedback = None
        self.frame_dt = 1.0/30
        self.gear_quiet_at = None

    def step(self,msg,st,dt,goal):
        self.feedback = msg.main_vehicle
        self.frame_dt = dt
        command,done=super().step(msg,st,dt,goal)
        feedback = self.feedback
        if command is None or self.failure:
            return command,done
        if command.gear==GearMode.PARKING:
            if abs(st.v)>.06 and feedback.gear in (GearMode.DRIVE,GearMode.REVERSE):
                return VehicleControl(gear=feedback.gear,brake=0.050),False
            return command,done
        if self.plan is None and command.brake==0.10 and self.stationary and not self.marking_stopped:
            nearest = self.stationary.get("last_feedback",{}).get("closest_obstacle_m")
            if nearest is None or nearest>1.7+abs(st.v):
                command.brake = clip(0.018 + 0.042*abs(st.v),0.022,0.064)
        return command,done

    def _gear_interlock(self,gear,observed,speed,dt):
        previous = self.requested_gear
        control = super()._gear_interlock(gear,observed,speed,dt)
        if control is not None:
            self.gear_quiet_at = None
            if speed<0.09 and self.feedback.throttle<=0.005:
                control.brake = 0.045
            return control
        if self.gear_quiet_at is None or previous!=gear:
            self.gear_quiet_at = time.monotonic()
        if time.monotonic()-self.gear_quiet_at<0.16:
            return VehicleControl(gear=gear,brake=0.036)
        return None

    def _track(self,st,segment,pose):
        control,end=super()._track(st,segment,pose)
        if self.failure or control.brake>=0.12:
            return control,end
        speed=abs(st.v)
        if end:
            control.throttle = 0.0
            control.brake = min(0.076,0.021+0.075*speed)
            self.motion.pedal = -control.brake
            return control,end
        progress,_=min(self.samples[self.index],key=lambda point:math.dist(pose[:2],point[1][:2]))
        remaining=max(segment.arc_len-progress,math.dist(pose[:2],segment.end_pose[:2]))
        near = math.dist(pose[:2],self.endpoint[:2])<2.8
        nominal = min(0.53 if near else 0.86,max(0.25,math.sqrt(1.12*max(0.0,remaining-0.095))))
        direction = -1 if segment.gear=="R" else 1
        control.throttle,control.brake=self.motion.step(st,self.feedback,self.frame_dt,nominal,direction)
        return control,end


class SmoothVerticalTask(MarkingPastParkTask):
    title = "21 垂直泊车连续低速控制"

    def __init__(self,path,goal,sp,*,static,directory):
        super().__init__(path,goal,sp,static=static)
        self.maneuver = SmoothVerticalManeuver()
        self.approach = ParkingDrive()
        self.clock_floor = None
        self.trace = (directory/"park21-motion.jsonl").open("w",encoding="utf8",buffering=32768)

    def step(self,msg,st,dt):
        offset = time.monotonic()-st.sim_t
        dt = min(0.06,dt)
        self.clock_floor = offset if self.clock_floor is None else min(offset,self.clock_floor+0.001*dt)
        age = max(0.0,offset-self.clock_floor)
        out=super().step(msg,st,dt)
        car=msg.main_vehicle
        vc=out.vc
        if age>0.13 and vc.throttle>0 and vc.gear in (GearMode.DRIVE,GearMode.REVERSE):
            vc.throttle = 0.0
            vc.brake = max(vc.brake,0.032 if abs(st.v)>0.4 else 0.0)
        elif out.note=="park SDK lane-center approach" and not out.failure:
            vc.throttle,vc.brake = self.approach.step(st,car,dt,out.v_target,1)
        self.trace.write(json.dumps(dict(t=st.sim_t,x=st.x,y=st.y,z=msg.pose_gnss.pos_z,yaw=st.yaw,
                                         v=st.v,a=st.a,s=st.s,error=st.e,note=out.note,target=out.v_target,
                                         index=self.maneuver.index,gear=vc.gear.name,gear_feedback=car.gear.name,
                                         throttle=vc.throttle,brake=vc.brake,steer=vc.steering,
                                         throttle_feedback=car.throttle,brake_feedback=car.brake,
                                         frame_age=age,utc_epoch_s=time.time()))+"\n")
        return out

    def finish_evidence(self):
        self.trace.close()
