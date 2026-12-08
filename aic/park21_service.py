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
        if (self.armed and 0.025<speed<1.25 and car.throttle>=0.004
                and accel>0.72 and accel+2.3*rate>2.4):
            self.armed = False
            self.quiet_until = now+0.13
        if now<self.quiet_until and speed>0.12:
            demand = -min(0.040,0.014+0.033*max(0.0,speed_ahead-target+0.21))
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


class ContinuousForwardDrive:
    """Build drive torque once, keep it engaged while rolling and coast before the stop."""

    def __init__(self):
        self.engaged = False
        self.feedback_confirmed = False
        self.pedal = 0.0
        self.accel = 0.0
        self.coasting = False

    def launch_limits(self):
        return 0.0098, 0.0050

    def cruise_ceiling(self, speed):
        return min(0.0150, 0.0066 + 0.0033 * speed)

    def step(self, st, car, dt, target):
        if car.gear != GearMode.DRIVE:
            ContinuousForwardDrive.__init__(self)
            return 0.0, 0.035 if abs(st.v) < 0.09 else 0.10
        dt = min(0.055, dt)
        self.accel += (1.0 - math.exp(-dt / 0.10)) * (st.a - self.accel)
        speed = max(0.0, st.v)
        if st.v < -0.10:
            self.pedal = 0.0
            return 0.0, 0.042
        if not self.engaged:
            if car.brake >= 0.010 or (car.throttle > 0.002 and not self.feedback_confirmed):
                return 0.0, 0.0
            self.feedback_confirmed = True
            launch_ceiling, breakaway_pedal = self.launch_limits()
            if speed < 0.025 or st.a < 0.15:
                self.pedal = min(launch_ceiling, self.pedal + 0.007 * dt)
                return self.pedal, 0.0
            self.engaged = True
            self.pedal = min(breakaway_pedal, self.pedal)

        lookahead_speed = speed + 0.21 * self.accel
        error = target - lookahead_speed
        if speed > target + 0.32:
            self.coasting = True
        elif speed < target + 0.12:
            self.coasting = False
        if self.coasting:
            self.pedal = 0.0
            return 0.0, clip(0.033 * (speed - target - 0.24), 0.0, 0.036)
        desired_accel = clip(1.35 * error, -0.24, 0.78)
        ceiling = self.cruise_ceiling(speed)
        self.pedal += dt * clip(0.0075 * (desired_accel - self.accel), -0.017, 0.0065)
        self.pedal = clip(self.pedal, 0.0020, ceiling)
        return (self.pedal if car.brake < 0.009 else 0.0), 0.0


class SmoothVerticalManeuver(CheckedLeadParking):
    confirm_cusp_park = True

    def __init__(self):
        super().__init__()
        self.motion = ParkingDrive()
        self.forward = ContinuousForwardDrive()
        self.feedback = None
        self.frame_dt = 1.0/30
        self.gear_quiet_at = None
        self.settled_since = None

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

    def _pause_before_search(self, msg, st):
        # Match the confirmed resting start of the irregular-slot candidate.
        # Wait out wheel oscillation before planning or releasing the P lock.
        if abs(st.v) > 0.008 or abs(st.a) > 0.065:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = st.sim_t
        if self.settled_since is not None and st.sim_t - self.settled_since >= 0.48:
            self.stationary["parking_lock_quiet_s"] = st.sim_t - self.settled_since
            return False
        if st.sim_t - self.stationary["brake_start_s"] > 5.0:
            self.failure = "预对齐停位的 P 挡静止回执不稳定"
        return True

    def _gear_interlock(self, gear, observed, speed, dt):
        previous = self.requested_gear
        control = super()._gear_interlock(gear, observed, speed, dt)
        if control is not None:
            self.gear_quiet_at = None
            if speed <= 0.030 and self.feedback.throttle <= 0.002:
                # At confirmed rest, leave the P lock with zero propulsion.
                # D/R brake is used whenever the chassis starts to roll.
                control.brake = 0.0
            else:
                control.gear = observed
            return control

        now = time.monotonic()
        if self.gear_quiet_at is None or previous != gear:
            self.gear_quiet_at = now
        if now - self.gear_quiet_at < 0.20:
            if speed > 0.045:
                self.gear_quiet_at = now
                return VehicleControl(gear=gear, brake=0.062)
            return VehicleControl(gear=gear)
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
        if direction > 0:
            nominal = min(0.59 if near else 1.12, max(0.26, math.sqrt(0.93 * max(0.0, remaining - 0.10))))
            control.throttle, control.brake = self.forward.step(st, self.feedback, self.frame_dt, nominal)
        else:
            control.throttle, control.brake = self.motion.step(st, self.feedback, self.frame_dt, nominal, direction)
        return control,end


class SmoothVerticalTask(MarkingPastParkTask):
    title = "21 垂直泊车连续低速控制"
    approach_cruise = 1.49
    trace_filename = "park21-motion.jsonl"
    stale_frame_age_s = 0.13

    def __init__(self,path,goal,sp,*,static,directory):
        super().__init__(path,goal,sp,static=static)
        self.maneuver = SmoothVerticalManeuver()
        self.approach = ContinuousForwardDrive()
        self.clock_floor = None
        self.trace = (directory/self.trace_filename).open("w",encoding="utf8",buffering=32768)

    def _limit_stale_control(self, st, car, out, age):
        vc = out.vc
        if age > self.stale_frame_age_s and vc.throttle > 0 and vc.gear in (GearMode.DRIVE, GearMode.REVERSE):
            vc.throttle = 0.0
            vc.brake = max(vc.brake, 0.032 if abs(st.v) > 0.4 else 0.0)

    def _measure_frame_age(self, st, car, dt, now):
        offset = now - st.sim_t
        self.clock_floor = offset if self.clock_floor is None else min(offset, self.clock_floor + 0.001 * dt)
        return max(0.0, offset - self.clock_floor)

    def step(self,msg,st,dt):
        now = time.monotonic()
        dt = min(0.06,dt)
        car=msg.main_vehicle
        age = self._measure_frame_age(st, car, dt, now)
        out=super().step(msg,st,dt)
        vc=out.vc
        if out.note=="park SDK lane-center approach" and not out.failure:
            lane = self.maneuver.marking.path
            progress = lane.project(st.x, st.y)[0]
            staging_remaining = self.lane_goal_s + self.maneuver.stop_past_m - progress
            curvature_cap = self.lane_tools.speed_for_curvature(progress, self.approach_cruise, 1.0, self.sp.turn_lookahead)
            # Keep enough room for the existing staging brake and guarded stop.
            approach_cap = min(curvature_cap, max(0.65, math.sqrt(1.18 * max(0.0, staging_remaining - 0.4))))
            out.v_target = approach_cap
            vc.throttle, vc.brake = self.approach.step(st, car, dt, approach_cap)
        self._limit_stale_control(st, car, out, age)
        self.trace.write(json.dumps(dict(t=st.sim_t,x=st.x,y=st.y,z=msg.pose_gnss.pos_z,yaw=st.yaw,
                                         v=st.v,a=st.a,s=st.s,error=st.e,note=out.note,target=out.v_target,
                                         vel_xyz=[msg.pose_gnss.vel_x,msg.pose_gnss.vel_y,msg.pose_gnss.vel_z],
                                         index=self.maneuver.index,gear=vc.gear.name,gear_feedback=car.gear.name,
                                         throttle=vc.throttle,brake=vc.brake,steer=vc.steering,
                                         throttle_feedback=car.throttle,brake_feedback=car.brake,
                                         frame_age=age,utc_epoch_s=time.time()))+"\n")
        return out

    def finish_evidence(self):
        self.trace.close()
