"""Closed-loop low-speed execution of the complete certified scene-23 slot approach."""
import math
from collections import deque
from pathlib import Path
import json

import numpy as np
from metacar import GearMode, VehicleControl

from .parking_maneuver import NON_SOLID, observed_slot, slot_margin
from .parking_plan import VehicleFootprint, wrap
from .park23_space import AXLE_OFFSET, Space, axle_pose, integrate, plan
from .tasks import TaskOutput


def physical_objects(msg):
    return [(o.pos_x,o.pos_y,-math.radians(o.ori_z),o.length,o.width) for o in msg.obstacles
            if o.type not in NON_SOLID and o.length>0. and o.width>0.]


class SweptParking23:
    title="23 异形车道整车扫掠泊车候选"
    manages_completion=True

    def __init__(self,static_geometry,goal,archive):
        self.geometry=static_geometry
        self.goal=goal
        self.archive=Path(archive)
        self.space=None
        self.legs=[]
        self.entry_clearance=None
        self.leg=0
        self.state="plan"
        self.acceptance={"complete":False,"events":[]}
        self.trace={}
        self.pedal=0.
        self.hold_start=None
        self.gear_start=None
        self.fail_reason=None
        self.last_steer=0.
        self.last_index=0
        self.stopped_time=0.
        self.coasting_into_slot=False
        self.launch_done=False
        self.breakaway=None
        self.launch_origin=None
        self.launch_observations=deque(maxlen=3)
        self.initial_park_since=None
        self.initial_lock_position = None
        self.previous_acceleration=0.
        self.damping_until=0.
        self.torque_rising=False
        self.service_quiet=None

    def launch(self,st,car,dt):
        """Meter breakaway and absorb the drive torque which persists after release."""
        dt=min(.055,dt)
        if self.launch_origin is None:
            self.launch_origin = (st.x, st.y, st.yaw, st.sim_t)
        x, y, yaw, _ = self.launch_origin
        forward = (st.x - x) * math.cos(yaw) + (st.y - y) * math.sin(yaw)
        # Reject alternating wheel speed and millimetric position jitter at
        # engagement. Real breakaway advances the chassis across consecutive frames.
        self.launch_observations.append((forward, st.v))
        rolling = (len(self.launch_observations) == 3
                   and forward - self.launch_observations[0][0] >= .0025
                   and all(v > .005 for _, v in self.launch_observations)
                   and st.v > .025 and st.a > .36 and car.throttle >= .003)
        if self.breakaway is None and rolling:
            self.breakaway=st.sim_t
            self.pedal=0.
        if self.breakaway is None:
            ceiling=min(.012,.006+.0016*max(0.,st.sim_t-.45))
            self.pedal=min(ceiling,self.pedal+.048*dt)
            return self.pedal,0.
        if st.sim_t-self.breakaway<.19:
            self.pedal=.0048
            return 0.,.044 if st.v>.025 and st.a>.3 else 0.
        if st.a<.25:
            self.torque_rising=False
        anticipated=st.a+2.6*max(0.,st.a-self.previous_acceleration)
        self.previous_acceleration=st.a
        if not self.torque_rising and st.v<2.25 and (st.a>.65 or anticipated>2.8) and car.throttle>=.004:
            self.torque_rising=True
            self.damping_until=st.sim_t+(.15 if st.v<1.3 else .13)
        if st.sim_t<self.damping_until and st.a>.25:
            self.pedal=min(self.pedal,.0065)
            strength = min(1., max(0., (st.v - .06) / .20))
            return 0., (.062 if st.v < 1.3 else .046) * strength
        if st.a>2.2:
            self.pedal=max(.002,self.pedal-dt*(.008 if st.a<3.1 else .029))
        else:
            self.pedal=min(.014,.0058+.0022*max(0.,st.v),self.pedal+dt*.012)
        self.launch_done=st.v>=2.55
        return self.pedal,0.

    def event(self,state,st):
        self.state=state
        self.acceptance["events"].append({"state":state,"t":st.sim_t,"x":st.x,"y":st.y,"yaw":st.yaw,"v":st.v})

    def control(self,gear,thr=0.,brk=0.,steer=0.,vtarget=0.):
        vc=VehicleControl(gear=gear,throttle=thr,brake=brk,steering=steer)
        return TaskOutput(vc,note=f"park23={self.state} leg={self.leg} {self.fail_reason or ''}",v_target=vtarget,
                          failure=self.fail_reason if self.state=="parked_failure" else "")

    def stop(self,st,car,reason):
        if self.fail_reason is None:
            self.fail_reason=reason
            self.acceptance["stop"]=dict(reason=reason,t=st.sim_t,x=st.x,y=st.y,yaw=st.yaw,v=st.v,trace=self.trace.copy())
        self.pedal=0.
        if abs(st.v)>.045:
            gear=GearMode.REVERSE if car.gear==GearMode.REVERSE else GearMode.DRIVE
            return self.control(gear,brk=.10,steer=self.last_steer)
        if car.gear==GearMode.PARKING:
            self.state="parked_failure"
        return self.control(GearMode.PARKING)

    def prepare(self,msg,st,body,objects):
        slot=observed_slot(msg,self.goal)
        if slot is None:
            return False
        if math.hypot(slot.x-self.goal.x,slot.y-self.goal.y)>max(slot.length,slot.width)/2:
            raise ValueError("visible slot does not match published checkpoint")
        self.space=Space(self.geometry,slot,(st.x,st.y,st.yaw),body,objects)
        self.legs,info=self.plan_maneuver((st.x,st.y,st.yaw))
        entry = self.legs[-1].samples
        centers = np.column_stack((entry[:, 0] + AXLE_OFFSET * np.cos(entry[:, 2]),
                                   entry[:, 1] + AXLE_OFFSET * np.sin(entry[:, 2]), entry[:, 2]))
        road, neighbors = self.space.clearances(centers, objects)
        self.entry_clearance = np.minimum(road - .073, neighbors - .105)
        self.acceptance.update(plan=info,body=[body.length,body.width],slot=vars(slot),initial_objects=objects,
                               checked_lengths_m=[leg.length for leg in self.legs])
        self.archive.joinpath("park23-plan.json").write_text(json.dumps({
            "columns":["arc_length","rear_x","rear_y","yaw","curvature"],"design":info,
            "legs":[{"gear":l.gear,"samples":np.column_stack((l.station,l.samples)).tolist()} for l in self.legs]
        }),encoding="utf8")
        self.initial_lock_position = (st.x, st.y)
        self.event("initial_park",st)
        return True

    def plan_maneuver(self, pose):
        return plan(self.space, pose)

    def stop_corridor(self,pose,speed,gear,k,feedback,objects):
        rear=axle_pose(pose)
        # Reaction and maximum service braking travel, checked across the
        # steering feedback/command interval including heading and pose uncertainty.
        dist=.19*speed+speed**2/3.6
        ds=np.linspace(0.,dist,1+max(1,math.ceil(dist/.06)))
        observed=-math.copysign(.262*min(.6,abs(feedback))+.36*max(0.,abs(feedback)-.6),feedback)
        lower,upper=min(0.,observed,k),max(0.,observed,k)
        curves=np.linspace(lower,upper,1+max(1,math.ceil((upper-lower)/.12)))
        poses=[]
        for curve in curves:
            for d in ds:
                x,y,h=integrate(rear,gear*d,curve)
                poses.append((x+AXLE_OFFSET*math.cos(h),y+AXLE_OFFSET*math.sin(h),h))
        road,obs=self.space.clearances(np.array(poses),objects)
        travel=(ds[1]-ds[0])*(1.+4.1*max(abs(lower),abs(upper)))/2.
        travel+=(curves[1]-curves[0])*(.5*dist*dist+4.1*dist)/2.
        return float(road.min()-travel),float(obs.min()-travel)

    def step(self,msg,st,dt):
        car=msg.main_vehicle
        if self.fail_reason:
            return self.stop(st,car,self.fail_reason)
        if not all(map(math.isfinite,(st.x,st.y,st.yaw,st.v,st.a,dt,car.length,car.width))) or min(car.length,car.width,dt)<=0:
            return self.stop(st,car,"invalid measured motion or dimensions")
        objects=physical_objects(msg)
        if any(not all(map(math.isfinite,(o.pos_x,o.pos_y,o.vel_x,o.vel_y,o.ori_z,o.length,o.width)))
               or min(o.length,o.width)<=0 for o in msg.obstacles if o.type not in NON_SOLID):
            return self.stop(st,car,"uncertified obstacle geometry")
        if any(math.hypot(o.vel_x,o.vel_y)>.25 and math.hypot(o.pos_x-st.x,o.pos_y-st.y)<14.
               for o in msg.obstacles if o.type not in NON_SOLID):
            return self.stop(st,car,"moving traffic within parking corridor")
        body=VehicleFootprint(car.length,car.width)
        if self.state=="plan":
            if abs(st.v)>.05:
                return self.control(car.gear,brk=.08)
            try:
                ready=self.prepare(msg,st,body,objects)
            except ValueError as exc:
                return self.stop(st,car,str(exc))
            if not ready and st.sim_t>2.:
                return self.stop(st,car,"no published parking slot")
            return self.control(GearMode.PARKING)
        if self.state == "initial_park":
            if car.gear == GearMode.PARKING and st.v == 0. and st.a == 0.:
                if self.initial_park_since is None:
                    self.initial_park_since = st.sim_t
                if st.sim_t - self.initial_park_since >= .45:
                    self.event("gear", st)
            else:
                self.initial_park_since = None
            if st.sim_t > 5. and self.state == "initial_park":
                return self.stop(st, car, "initial parking lock did not settle")
            moved = math.hypot(st.x - self.initial_lock_position[0], st.y - self.initial_lock_position[1])
            # A P request issued at rest first engages the automatic brake. Keep
            # that brake engaged while the lock acknowledgement arrives. A new D
            # request on a zero-displacement wheel oscillation released it in 162150.
            if (abs(st.v) > .04 and car.gear != GearMode.PARKING
                    and (moved > .008 or car.brake < .85)):
                return self.control(car.gear, brk=.065)
            return self.control(GearMode.PARKING)
        if (abs(body.length-self.space.body.length)>.005 or abs(body.width-self.space.body.width)>.005):
            return self.stop(st,car,"body dimensions changed")
        pose=(st.x,st.y,st.yaw)
        rear=axle_pose(pose)
        leg=self.legs[self.leg]
        gear=GearMode.DRIVE if leg.gear>0 else GearMode.REVERSE
        samples=leg.samples
        closest=self.last_index+int(np.argmin(np.sum((samples[self.last_index:,:2]-rear[:2])**2,axis=1)))
        self.last_index=closest
        ref=samples[closest]
        tangent_offset=(rear[0]-ref[0])*math.cos(ref[2])+(rear[1]-ref[1])*math.sin(ref[2])
        progress=leg.station[closest]+leg.gear*tangent_offset
        end=leg.samples[-1]
        along=leg.gear*((end[0]-rear[0])*math.cos(end[2])+(end[1]-rear[1])*math.sin(end[2]))
        remaining=max(0.,leg.length-progress) if leg.length-progress>.3 else along
        cross=-(ref[0]-rear[0])*math.sin(ref[2])+(ref[1]-rear[1])*math.cos(ref[2])
        heading=wrap(ref[2]-st.yaw)
        curvature=ref[3]+leg.gear*.78*heading+.38*cross
        mag=abs(curvature)
        steering=-math.copysign(min(.98,mag/.262 if mag<=.157 else .6+(mag-.157)/.36),curvature)
        steer=self.last_steer+np.clip(steering-self.last_steer,-2.8*dt,2.8*dt)
        self.last_steer=float(steer)
        speed=abs(st.v)
        road,obs=self.stop_corridor(pose,speed,leg.gear,float(np.clip(curvature,-.31,.31)),car.steering,objects)
        margin=slot_margin(self.space.slot,body,pose)
        yaw_error=abs(wrap(st.yaw-self.acceptance["plan"]["target"][2]))
        self.trace=dict(state=self.state,leg=self.leg,index=closest,along=round(float(remaining),4),lateral=round(cross,4),
                        heading=round(heading,5),road_stop=round(min(10.,road),4),obstacle_stop=round(min(10.,obs),4),
                        slot_margin=round(margin,4),yaw_error=round(yaw_error,5))
        final=self.leg==len(self.legs)-1
        if self.state=="brake_to_rest" or road<.073 or obs<.105:
            if not final or remaining>.30 or self.state not in ("drive","terminal_service","brake_to_rest"):
                return self.stop(st,car,"uncertified service braking clearance")
            if self.state!="brake_to_rest":
                self.event("brake_to_rest",st)
            self.pedal=0.
            if speed>.012:
                return self.control(gear,brk=.10,steer=steer)
            # A service stop may already have parked the complete vehicle.
            # Verify the stopped body independently before releasing any brake.
            rest_road,rest_obj=self.space.clearances(np.array([pose]),objects)
            if margin<.005 or yaw_error>math.radians(3) or rest_road[0]<.073 or rest_obj[0]<.105:
                return self.stop(st,car,"protective stop ended outside a certified parking pose")
            self.event("secure",st)
            return self.control(gear,brk=.08,steer=steer)
        if abs(cross)>.32 or abs(heading)>.23:
            return self.stop(st,car,"deviation from certified path")
        if self.state in ("secure","hold"):
            quiet=speed==0. and st.a==0.
            if margin<0. or yaw_error>math.radians(4):
                return self.stop(st,car,"whole-body terminal lost")
            self.hold_start=(st.sim_t if self.hold_start is None else self.hold_start) if quiet else None
            held=0. if self.hold_start is None else st.sim_t-self.hold_start
            self.acceptance.update(hold_s=held,complete=held>=5.,footprint_margin_m=margin,
                                   heading_error_deg=math.degrees(yaw_error),position_error_m=st.d_goal)
            if self.state=="secure":
                # Isolate drive torque at rest, hold the service brake, and then
                # engage the parking lock once the neutral feedback is settled.
                if speed>.012 and car.gear!=GearMode.NEUTRAL:
                    return self.control(gear,brk=.065,steer=steer)
                if car.gear==GearMode.NEUTRAL and quiet:
                    if self.service_quiet is None:self.service_quiet=st.sim_t
                    if st.sim_t-self.service_quiet>=.30:
                        self.event("hold",st)
                else:
                    self.service_quiet=None
                if self.state=="secure":
                    return self.control(GearMode.NEUTRAL,brk=.08)
            return self.control(GearMode.PARKING)
        if self.state=="gear":
            if car.gear!=gear:
                self.gear_start=None
                if speed>.04:
                    return self.control(car.gear,brk=.075,steer=steer)
                return self.control(gear,steer=steer)
            if self.gear_start is None:self.gear_start=st.sim_t
            if st.sim_t-self.gear_start<.19:
                return self.control(gear,steer=steer)
            self.event("drive",st)
        if self.state=="cusp":
            if speed>.027:
                return self.control(gear,brk=.08,steer=steer)
            if car.gear!=GearMode.PARKING:
                return self.control(GearMode.PARKING)
            self.stopped_time+=dt
            if self.stopped_time>=.18:
                self.leg+=1
                self.last_index=0
                self.gear_start=None
                self.event("gear",st)
            return self.control(GearMode.PARKING)
        if self.state == "terminal_service":
            self.pedal = 0.
            if speed > .012:
                brake = min(.082, .022 + .11 * speed)
                return self.control(gear, brk=brake, steer=steer)
            if margin < .005 or yaw_error > math.radians(3):
                return self.stop(st, car, "service stop outside legal terminal")
            self.event("secure", st)
            return self.control(gear, brk=.04, steer=steer)
        if final and self.state == "drive" and remaining < .75 and abs(ref[3]) < .01:
            # Use the straight's rolling energy and one bounded service stop.
            # The geometric endpoint includes a full-vehicle interior margin.
            stopping_distance = max(0., .085 * speed + speed * speed / (2 * 2.1) - .006)
            if speed > .045 and remaining <= stopping_distance:
                self.pedal = 0.
                self.event("terminal_service", st)
                return self.control(gear, brk=min(.082, .022 + .11 * speed), steer=steer)
            if speed > .12 and speed * speed / (.68) > max(0., remaining) + .035:
                self.pedal = 0.
                # Preserve a controllable terminal roll when the car enters the
                # straight carrying excess kinetic energy. The previous coast
                # still had 0.53 m/s at 0.12 m and needed protective braking.
                reference = math.sqrt(.28 ** 2 + .65 * max(0., remaining - .11))
                brake = min(.036, .004 + .05 * (speed - reference)) if speed > reference else 0.
                return self.control(gear, brk=brake, steer=steer, vtarget=reference)
        if final and margin>=.007 and yaw_error<math.radians(3) and remaining<=.04:
            if speed>.033:
                return self.control(gear,brk=.065,steer=steer)
            self.event("secure",st)
            return self.control(gear,brk=.065,steer=steer)
        if not final and remaining<max(.035,.12*speed+speed*speed/3.4):
            self.pedal=0.
            self.event("cusp",st)
            return self.control(gear,brk=.075,steer=steer)
        if final and remaining<-.055:
            return self.stop(st,car,"target exceeded before legal whole-body hold")
        cruise=2.65 if leg.gear>0 else .77
        if not final:
            target=min(cruise,max(.24,math.sqrt(1.6*max(0.,remaining-.04))))
        else:
            target=min(cruise,max(.11,math.sqrt(.65*max(0.,remaining-.015))))
        if final and abs(ref[3]) > .04:
            # Budget actuator delay and service braking *before* a narrow sweep.
            # 161621 reached the outside neighbor while the previous torque pulse
            # was still accelerating. Include the upcoming body-length quarter.
            lookahead = body.length / 4 + .19 * speed + speed * speed / 3.6
            last = np.searchsorted(leg.station, progress + lookahead, side="right")
            available = max(0., float(self.entry_clearance[closest:max(closest+1, last)].min()))
            target = min(target, math.hypot(.19 * 1.8, math.sqrt(3.6 * available)) - .19 * 1.8)
            predicted_speed = speed + .14 * max(0., leg.gear * st.a)
            if predicted_speed > target + .055:
                self.pedal = 0.
                brake = min(.05, .007 + .035 * (predicted_speed - target))
                return self.control(gear, brk=brake, steer=steer, vtarget=target)
        if final and remaining<2.0:
            # Reject a second drive pulse when the observed coast can already
            # cover the remaining straight. The failed 154902 pulse arrived
            # after brake demand had risen, consuming the stopping corridor.
            if speed*speed/(2*.34)>remaining+.06:
                self.coasting_into_slot=True
            if speed<.06 and remaining>.025 and margin<.007:
                self.coasting_into_slot=False
            if self.coasting_into_slot or (road<.105+.20*speed and speed>.12):
                self.pedal=0.
                # Leave enough rolling energy to cross the slot mouth. Low
                # speed rolling loss alone stopped the prior trial 4 cm short.
                decel=min(2.2,speed*speed/(2*max(.025,remaining+.065-.075*speed)))
                brake=max(0.,(decel-.23)/28.+.006*(decel+leg.gear*st.a))
                return self.control(gear,brk=min(.078,brake),steer=steer,vtarget=target)
        error=target-speed
        if self.leg==0 and not self.launch_done and target>=2.55:
            if self.launch_origin is not None:
                x, y, yaw, started = self.launch_origin
                forward = (st.x - x) * math.cos(yaw) + (st.y - y) * math.sin(yaw)
                if st.sim_t - started > 8.0 and forward < .06:
                    return self.stop(st, car, "no verified forward travel during drive engagement")
            thr,brk=self.launch(st,car,dt)
            return self.control(gear,thr,brk,steer,target)
        if error<-.10:
            self.pedal=0.
            return self.control(gear,brk=min(.068,.009+.035*(-error)),steer=steer,vtarget=target)
        goal_pedal=float(np.clip(.0118+(.70*error+.055)/186.,0.,.022))
        if speed<.06 and error>.08:goal_pedal=max(goal_pedal,.0158)
        self.pedal+=float(np.clip(goal_pedal-self.pedal,-.11*dt,.048*dt))
        return self.control(gear,self.pedal,steer=steer,vtarget=target)
