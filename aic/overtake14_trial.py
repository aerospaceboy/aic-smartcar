"""Independent two-regime passing experiment on the published straight two-lane road."""

import math
import time
from dataclasses import dataclass, replace

from metacar import GearMode, VehicleControl

from .high_speed_cruise import ContinuousEchoFreshness, NonlinearHighSpeedController
from .l4_clean_turn_trial import FrameBacklog, RollingFreshness
from .l4_forward_envelope import ForwardEnvelope
from .longitudinal import LongitudinalController
from .overtake_task import LANE_GAP_BUFFER_M, PHYSICAL_TYPES, OvertakeTask, _project, _within_lane_extent
from .parking_plan import VehicleFootprint
from .tasks import TaskOutput, read_speed_limit


@dataclass(frozen=True)
class LateralPath:
    start: float
    length: float
    first: float
    last: float
    initial_slope: float = 0.

    def at(self, s):
        u = max(0., min(1., (s - self.start) / self.length))
        shape = u**3 * (10 + u * (-15 + 6*u))
        slope = (self.last - self.first) * 30 * u**2 * (1-u)**2 / self.length
        if not self.initial_slope:
            return self.first + (self.last - self.first) * shape, math.atan(slope)
        lateral = self.first + (self.last-self.first)*shape + self.length*self.initial_slope*(u-6*u**3+8*u**4-3*u**5)
        slope += self.initial_slope*(1-18*u*u+32*u**3-15*u**4)
        return lateral, math.atan(slope)

    def curve_speed(self, s):
        u = max(0., min(1., (s-self.start)/self.length))
        _, angle = self.at(s)
        second = (60*u*(1-u)*(1-2*u)*(self.last-self.first)/self.length**2
                  + self.initial_slope*(-36*u+96*u*u-60*u**3)/self.length)
        curvature = abs(second)*math.cos(angle)**3
        return math.sqrt(3.65/max(1.e-6,curvature))

    def preview_speed(self, s, cap):
        for i in range(18):
            ds = i*.65
            cap = min(cap,math.sqrt(self.curve_speed(s+ds)**2+2*2.6*ds))
        return cap


def safe_following_room(rear_speed, front_speed):
    rear, front = max(0., rear_speed), max(0., front_speed)
    # Reserve the reaction travel and the difference in stopping distances.
    return LANE_GAP_BUFFER_M + max(0., .55*rear + rear**2/4.6 - front**2/8.)


def occupied_span(corners, low, high):
    """Longitudinal extent of the actual body inside the other road user's lateral strip."""
    points = [x for x,y in corners if low <= y <= high]
    for (ax,ay),(bx,by) in zip(corners,corners[1:]+corners[:1]):
        if ay == by:
            continue
        for edge in (low,high):
            if min(ay,by) < edge < max(ay,by):
                points.append(ax+(bx-ax)*(edge-ay)/(by-ay))
    return (min(points),max(points)) if points else None


class TwoRegimePass14(OvertakeTask):
    title = "14 双工作区超车训练候选"

    def __init__(self, path, goal, sp, *, static):
        super().__init__(path, goal, sp, static=static, review_footprints=True)
        self.ctrl.lon = LongitudinalController(v_cruise=sp.v_cruise,a_lim=2.25)
        self.static = static
        self.driver = NonlinearHighSpeedController(pulse_smoothing=True,max_pedal_g2=.085)
        self.launch_complete = False
        self.launch_pedal = 0.
        self.launch_release = False
        self.release_time = None
        self.torque_rising = False
        self.damping_until = -math.inf
        self.previous_launch_a = 0.
        self.shift_probe_start = None
        self.plateau_since = self.unresponsive_since = None
        self.upper_confirmed = False
        self.echo, self.clock = ContinuousEchoFreshness(), FrameBacklog()
        self.clock_age = 0.
        self.fresh_frames = None
        self.late_since = None
        self.frame_pauses = []
        self.phase = "home"
        self.plan = None
        self.prev_steer = 0.
        self.halt_reason = None
        self.stop_since = None
        self.min_front = self.min_rear = math.inf
        self.max_lead = -math.inf
        self.last_veto = None
        self.trace = {}
        self.upshift = None
        self.last_search = -math.inf
        self.peak = 0.
        self.guard = None
        self.min_gap_at_merge = None
        self.return_replans = []
        self.parallel_entry = None
        self.left_at = self.passed_at = self.returned_at = None
        self.deadline = None
        self.speed_limit = None

    def _setup(self, st, car):
        self._lanes(st)
        if self._topology != "confirmed" or not self._checkpoint_in_home_lane_extent:
            return "unverified_lane_pair_or_checkpoint"
        self.origin = self.path.pts[0]
        end = self.path.pts[-1]
        self.yaw = math.atan2(end[1]-self.origin[1], end[0]-self.origin[0])
        self.fx, self.fy = math.cos(self.yaw), math.sin(self.yaw)
        if any(abs(self._se(x,y)[1]) > .30 for x,y in self.path.pts):
            return "reference_not_straight"
        self.home = self._center_offset(self.home_lane, st.s)
        self.left = self._center_offset(self.left_lane, st.s)
        self.finish, self.finish_e = self._se(self.goal.x, self.goal.y)
        self.edges = (self.home-self.graph.lanes[self.home_lane]["width"]/2,
                      self.left+self.graph.lanes[self.left_lane]["width"]/2)
        self.road_end = min(self._se(*self.graph.lane_path(i).pts[-1])[0] for i in (self.home_lane,self.left_lane))
        self.guard = ForwardEnvelope(self.static, VehicleFootprint(car.length,car.width))
        initial_e = self._se(st.x,st.y)[1]
        self.plan = LateralPath(st.s, 1., initial_e, initial_e)
        return None

    def _se(self, x, y):
        dx,dy = x-self.origin[0], y-self.origin[1]
        return dx*self.fx+dy*self.fy, -dx*self.fy+dy*self.fx

    def _xy(self, s, e):
        return self.origin[0]+s*self.fx-e*self.fy, self.origin[1]+s*self.fy+e*self.fx

    def record_control_sent(self, control, car, sim_t, sent_at):
        self.echo.record(control,car,sim_t,sent_at)

    def _event(self, phase, st, s, e, leader):
        self.phase = phase
        row = {"phase":phase,"t_s":round(st.sim_t,3),"s_m":round(s,3),"e_m":round(e,3),
               "v_mps":round(st.v,3),"gap_m":round(leader.gap,3) if leader else None}
        self._state_events.append(row)
        return row

    def _sweep(self, plan, st, s, e, traffic, speed, distance, *, map_check, braking=False, reserve=0.):
        """Sweep heading-dependent vehicle rectangles, including pose tracking error, in space and time."""
        distance = max(.3,distance)
        steps = math.ceil(distance/.45)
        ref, tangent = plan.at(s)
        angle_error = math.remainder(st.yaw-self.yaw-tangent,2*math.pi)
        body = self.guard.body
        t = 0.
        velocity = max(.15,st.v)
        for i in range(steps+1):
            ds = distance*i/steps
            sample_s = s+ds
            lateral,angle = plan.at(sample_s)
            lateral += ((e-ref) + ds*math.sin(angle_error))*math.exp(-ds/3.)
            angle += angle_error*math.exp(-ds/3.)
            hx = (abs(math.cos(angle))*body.length + abs(math.sin(angle))*body.width)/2
            hy = (abs(math.cos(angle))*body.width + abs(math.sin(angle))*body.length)/2
            if lateral-hy < self.edges[0]+.10 or lateral+hy > self.edges[1]-.10 or sample_s+hx > self.road_end+.02:
                return "published_lane_extent"
            if map_check:
                x,y = self._xy(sample_s,lateral)
                pose = replace(st,x=x,y=y,yaw=self.yaw+angle)
                if not self.guard.legal_footprint(pose):
                    return "hard_line_or_uncertified_lane"
            if braking:
                v0 = max(.01, st.v)
                reaction_distance = .33*v0
                velocity = math.sqrt(max(0.,v0**2-5.*max(0.,ds-reaction_distance)))
                t = min(ds/v0,.33) + (v0-velocity)/2.5
            elif i:
                old = velocity
                ds_step = distance/steps
                step_speed = min(speed,plan.curve_speed(sample_s))
                if old < step_speed:
                    velocity = min(step_speed, math.sqrt(old*old + 2*1.8*ds_step))
                else:
                    velocity = max(step_speed, math.sqrt(max(0.,old*old-2*2.3*ds_step)))
                t += 2*ds_step/max(.3,velocity+old)
            for obj in traffic:
                lateral_margin = .24 + min(.25,.045*t)
                other_e = obj.offset+obj.lateral_speed*t
                if abs(other_e-lateral) > obj.half_width+hy+lateral_margin:
                    continue
                strip = occupied_span(body.corners(ds,lateral,angle),
                                     other_e-obj.half_width-lateral_margin,other_e+obj.half_width+lateral_margin)
                if strip is None:
                    continue
                travel = obj.speed*t
                if braking and obj.gap>0 and obj.speed>0:
                    tb = min(t,obj.speed/4.)
                    travel = obj.speed*tb-2.*tb**2
                elif braking and obj.gap<=0 and obj.speed>0:
                    reaction = min(.55,t)
                    tb = min(t-reaction,obj.speed/2.3)
                    travel = obj.speed*(reaction+tb)-1.15*tb**2
                delta = obj.gap + travel - ds
                if braking:
                    room = LANE_GAP_BUFFER_M
                else:
                    room = safe_following_room(velocity,obj.speed) if delta >= 0 else safe_following_room(obj.speed,velocity)
                uncertainty = .18+min(.5,.055*t)
                other_s = obj.gap+travel
                space = max(other_s-obj.half_length-strip[1],strip[0]-other_s-obj.half_length)
                if space < room + uncertainty + reserve:
                    return "dynamic_following_distance"
        return None

    def _return_path(self, st, s, e, traffic, leader):
        """Find a heading-continuous route with both normal and service-braking clearance."""
        yaw = math.remainder(st.yaw-self.yaw,2*math.pi)
        if abs(yaw)>.52:
            return None
        body = self.guard.body
        stop = .33*max(0.,st.v)+max(0.,st.v)**2/5.+.55
        # A checkpoint inside a lane can be crossed anywhere within its arrival radius.
        # Keep the complete car in that lane before crossing, then track the SDK goal.
        desired = self.finish_e+max(-.18,min(.18,self.home-self.finish_e))
        for end_offset in (-1.0,.3,1.2):
            length = min(max(14.,2.9*st.v), self.finish+end_offset-s)
            if length<max(6.5,1.15*st.v):
                continue
            if length-leader.gap-leader.speed*length/max(1.,st.v) < body.length/2+leader.half_length+LANE_GAP_BUFFER_M:
                continue
            path = LateralPath(s,length,e,desired,math.tan(yaw))
            end_e,end_yaw = path.at(self.finish-body.length/2+.1)
            half = (abs(math.cos(end_yaw))*body.width+abs(math.sin(end_yaw))*body.length)/2
            if abs(end_e-self.home)+half+.12 > self.graph.lanes[self.home_lane]["width"]/2:
                continue
            if self._sweep(path,st,s,e,traffic,max(2.,st.v-.65),length+1.,map_check=False,reserve=.35):
                continue
            if self._sweep(path,st,s,e,traffic,st.v,stop,map_check=False,braking=True,reserve=.2):
                continue
            if self._sweep(path,st,s,e,traffic,max(2.,st.v-.65),max(length+1.,stop),map_check=True):
                continue
            return path
        return None

    def _steer(self, st, s, e, dt):
        look = min(5.2,max(2.6,2.6+.23*abs(st.v)))
        dest,_ = self.plan.at(s+look)
        dx,dy = self._xy(s+look,dest)
        dx -= st.x
        dy -= st.y
        k = 2*(-math.sin(st.yaw)*dx+math.cos(st.yaw)*dy)/max(1.,dx*dx+dy*dy)
        request = max(-.85,min(.85,-4.25*k))
        self.prev_steer += max(-1.9*dt,min(1.9*dt,request-self.prev_steer))
        return self.prev_steer

    def _launch(self, st, car, dt):
        """Meter breakaway, remove torque as soon as rolling, then build up to first gear."""
        if st.sim_t < .065:
            return 0.,0.
        dt = min(.055,dt)
        if st.v > .012 and st.a>.36 and not self.launch_release:
            self.launch_release = True
            self.release_time = st.sim_t
            self.launch_pedal = 0.
        if self.release_time is not None and st.sim_t-self.release_time < .19:
            # Measured release torque lasts about five frames even at zero throttle.
            # A short mutually exclusive service-brake command absorbs that impulse.
            self.launch_pedal = .0048
            return 0.,.044 if st.v>.025 and st.a>.3 else 0.
        if self.launch_release:
            if st.a<.25:
                self.torque_rising = False
            anticipated = st.a+2.6*max(0.,st.a-self.previous_launch_a)
            self.previous_launch_a = st.a
            second_surge = (st.sim_t >= self.damping_until+.065 and st.a>2.3 and anticipated>3.65)
            new_surge = not self.torque_rising and (st.a>.65 or anticipated>2.8)
            if (new_surge or second_surge) and st.v<2.55 and car.throttle>=.004:
                self.torque_rising = True
                self.damping_until = st.sim_t+(.15 if st.v<1.3 else .13)
            if st.sim_t<self.damping_until and st.a>.25:
                self.launch_pedal = min(.0065,self.launch_pedal)
                return 0.,.062 if st.v<1.3 else .046
        if not self.launch_release:
            ceiling = min(.012,.006+.0016*max(0.,st.sim_t-.45))
            self.launch_pedal = min(ceiling,self.launch_pedal+.048*dt)
        elif st.a>2.2:
            self.launch_pedal = max(.002,self.launch_pedal-dt*(.008 if st.a<3.1 else .029))
        else:
            ceiling = min(.014,.0058+.0022*max(0.,st.v))
            self.launch_pedal = min(ceiling,self.launch_pedal+dt*.012)
        if st.v>=2.55:
            self.launch_complete = True
            self.ctrl.lon._launched = True
            self.ctrl.lon.thr = min(self.launch_pedal,car.throttle)
            self.ctrl.lon.sync_to(st.v)
        return self.launch_pedal,0.

    def _upper_drive(self, st, target, dt, steer, allow):
        # A second transition pulse is unsafe when a previous zero-torque pulse
        # has already selected the upper ratio but road speed is still near 4.8.
        driver = self.driver
        if st.v>5.55:
            self.upper_confirmed = True
        if driver.regime=="gear2" and not self.upper_confirmed and st.v<4.85 and target>5.55:
            self.unresponsive_since = self.unresponsive_since if self.unresponsive_since is not None else st.sim_t
            if st.sim_t-self.unresponsive_since>.22 and allow:
                driver.regime = "upshift"
                driver.upshift_cmd = .74
                self.unresponsive_since = None
        else:
            self.unresponsive_since = None
        if driver.regime=="settle" and driver.settle_elapsed_s>=.10 and allow and st.v<5.05:
            if self.shift_probe_start is None:
                self.shift_probe_start = st.sim_t
            if st.sim_t-self.shift_probe_start < .52:
                driver.last_thr = min(.055,.023+.12*(st.sim_t-self.shift_probe_start))
                return driver.last_thr,0.
        previous = driver.regime
        result = driver.step(st.v,target,st.a,dt,steer_abs=abs(steer),allow_upshift=allow)
        if previous!="settle" or driver.regime!="settle":
            self.shift_probe_start = None
        return result

    def _hold(self, msg, st, reason, emergency=False):
        self.halt_reason = self.halt_reason or reason
        if abs(st.v) >= .065:
            self.stop_since = None
            vc = VehicleControl(gear=GearMode.DRIVE,brake=.16 if emergency else .055)
        else:
            vc = VehicleControl(gear=GearMode.PARKING)
            if msg.main_vehicle.gear == GearMode.PARKING and self.stop_since is None:
                self.stop_since = st.sim_t
        parked = self.stop_since is not None and st.sim_t-self.stop_since > .35
        return TaskOutput(vc,note=self.halt_reason,failure=self.halt_reason if parked else "")

    def _wait_for_fresh_frames(self, msg, st, now, age):
        if self.fresh_frames is None:
            self.fresh_frames = RollingFreshness()
            self.late_since = now
            self.frame_pauses.append({"t_s":round(st.sim_t,3),"age_ms":round(age*1000,1)})
        if now-self.late_since>1.15:
            return self._hold(msg,st,"unrecovered_sdk_backlog")
        if self.fresh_frames.ready(st,msg.main_vehicle,age,now):
            self.frame_pauses[-1]["fresh_at_s"] = round(st.sim_t,3)
            self.fresh_frames = None
            return None
        self.trace.update(age_ms=round(age*1000,2),freshness_braking=True)
        return TaskOutput(VehicleControl(gear=GearMode.DRIVE,brake=.055,steering=self.prev_steer),
                          note="holding_for_fresh_forward_frames")

    def maneuver_evidence(self):
        base = super().maneuver_evidence()
        clean = lambda v: round(v,3) if math.isfinite(v) else None
        base["two_regime_pass"] = {"phase":self.phase,"upshift":self.upshift,"peak_mps":round(self.peak,3),
            "full_left":self.left_at,"body_clear":self.passed_at,"full_return":self.returned_at,
            "min_front_body_gap_m_when_laterally_overlapping":clean(self.min_front),
            "min_rear_body_gap_m_when_laterally_overlapping":clean(self.min_rear),
            "min_rear_gap_during_merge_m":self.min_gap_at_merge,"maximum_center_lead_m":clean(self.max_lead),
            "last_veto":self.last_veto,"local_stop":self.halt_reason,"last_observation":self.trace,
            "freshness_braking":self.frame_pauses,
            "return_replans":self.return_replans,
            "parallel_entry":self.parallel_entry,
            "public_road_end_m":getattr(self,"road_end",None),"sdk_deadline_s":self.deadline}
        return base

    def step(self, msg, st, dt):
        car = msg.main_vehicle
        if not self._topology_checked:
            self.halt_reason = self._setup(st,car)
        if self.halt_reason:
            return self._hold(msg,st,self.halt_reason)
        now = time.monotonic()
        echo = self.echo.confirmed_send_time(car,st.sim_t,now,st=st)
        if echo is not None:
            self.clock.advance_drift_floor(st.sim_t,echo)
        self.clock_age = self.clock.observe(st.sim_t,now)
        if not all(map(math.isfinite,(st.x,st.y,st.yaw,st.v,st.a,dt,self.clock_age))) or dt <= 0:
            return self._hold(msg,st,"invalid_motion")
        if self.clock_age > .16 or self.fresh_frames is not None:
            wait = self._wait_for_fresh_frames(msg,st,now,self.clock_age)
            if wait is not None:
                return wait
        if (abs(car.length-self.guard.body.length)>.005 or abs(car.width-self.guard.body.width)>.005
                or not self.guard.legal_footprint(st)):
            return self._hold(msg,st,"current_footprint_unverified")
        self.deadline = msg.scene_status.time_limit
        s,e = self._se(st.x,st.y)
        yaw_error = math.remainder(st.yaw-self.yaw,2*math.pi)
        hx = (abs(math.cos(yaw_error))*car.length+abs(math.sin(yaw_error))*car.width)/2
        hy = (abs(math.cos(yaw_error))*car.width+abs(math.sin(yaw_error))*car.length)/2
        if any(not all(map(math.isfinite,(o.pos_x,o.pos_y,o.vel_x,o.vel_y,o.ori_z,o.length,o.width)))
               or min(o.width,o.length)<=0 for o in msg.obstacles if o.type in PHYSICAL_TYPES):
            return self._hold(msg,st,"invalid_public_obstacle")
        traffic = self._traffic(msg,_project(self.path,st.x,st.y)[0],st.sim_t)
        if self._initial_traffic is None:
            self._initial_traffic = [vars(o) for o in traffic]
        leader = self._track_target(traffic,self.home)
        if self._review.observe(msg,st,PHYSICAL_TYPES,traffic,[],[]):
            self._overlap_seen = True
            return self._hold(msg,st,"measured_body_overlap",True)
        if self.phase != "home" and leader is None:
            return self._hold(msg,st,"lost_target_track")
        detected = read_speed_limit(msg)
        if detected is not None:
            self.speed_limit = detected
        cap = min(self.sp.v_cruise,(self.speed_limit or 60/3.6)*.96)
        self.peak = max(st.v,self.peak)
        for obj in traffic:
            body_gap = abs(obj.gap)-hx-obj.half_length
            side_gap = abs(e-obj.offset)-hy-obj.half_width
            self._min_clearance = min(self._min_clearance, math.hypot(max(0.,body_gap),max(0.,side_gap)))
            if side_gap < .20:
                if obj.gap >= 0:
                    self.min_front = min(self.min_front,body_gap)
                    if body_gap < max(.8, .30*st.v+max(0.,st.v-obj.speed)**2/5.0):
                        return self._hold(msg,st,"forward_braking_clearance",True)
                else:
                    self.min_rear = min(self.min_rear,body_gap)
                    if self.phase == "return":
                        self.min_gap_at_merge = round(min(self.min_gap_at_merge or math.inf,body_gap),3)
        left_full = abs(e-self.left)+hy <= self.graph.lanes[self.left_lane]["width"]/2
        home_full = abs(e-self.home)+hy <= self.graph.lanes[self.home_lane]["width"]/2
        if leader:
            self.max_lead = max(self.max_lead,-leader.gap)
        if self.phase == "out" and left_full and abs(yaw_error)<.12:
            self.left_at = self._event("pass",st,s,e,leader)
            self._left_seen = True
        if self._left_seen and leader and -leader.gap >= hx+leader.half_length+LANE_GAP_BUFFER_M and not self._pass_seen:
            self.passed_at = {"s_m":round(s,3),"t_s":round(st.sim_t,3),"center_lead_m":round(-leader.gap,3),
                              "body_lead_m":round(-leader.gap-hx-leader.half_length,3)}
            self._pass_seen = True
        if self.phase == "return" and home_full and self._pass_seen and abs(yaw_error)<.35:
            self.returned_at = self._event("finish",st,s,e,leader)
            self._returned = True
        if self._returned and home_full and st.d_goal <= 2.5:
            self._goal_on_home_lane = True

        remain = self.finish-s
        if leader and st.sim_t-self.last_search >= .09:
            self.last_search = st.sim_t
            if (self.phase == "home" and st.v>=2.0 and leader.gap > hx+leader.half_length
                    and abs(leader.offset-self.home)+leader.half_width <= self.graph.lanes[self.home_lane]["width"]/2):
                # Fully occupy the passing lane, with tracking room on the dashed side.
                pass_e = (self.home+self.left)/2+car.width/2+.22
                path = LateralPath(s+3., max(17.,2.4*st.v), e,pass_e)
                reason = self._sweep(path,st,s,e,traffic,cap,path.length+5.,map_check=True)
                if reason is None:
                    self.plan = path
                    self._event("out",st,s,e,leader)
                else:
                    self.last_veto = reason
            if self.phase == "pass":
                if self.parallel_entry is None and leader.gap <= car.length+st.v*.85:
                    # Approach the dashed side while abreast. The measured obstacle's
                    # width and predicted motion determine the parallel passing corridor.
                    divider = (self.left+self.home)/2
                    parallel_e = max(divider+.30,leader.offset+leader.half_width+car.width/2+.72)
                    if e > parallel_e+.15:
                        stage = LateralPath(s,max(13.,1.7*st.v),e,parallel_e,math.tan(yaw_error))
                        if self._sweep(stage,st,s,e,traffic,cap,stage.length+3.,map_check=True) is None:
                            self.plan = stage
                            self.parallel_entry = {"s_m":round(s,3),"e_m":round(e,3),"target_e_m":round(parallel_e,3)}
                path = self._return_path(st,s,e,traffic,leader)
                if path is not None:
                    self.plan = path
                    self._event("return",st,s,e,leader)
                else:
                    self.last_veto = "no_certified_right_lane_path"

        if self._returned and remain <= .15:
            return TaskOutput(VehicleControl(gear=GearMode.PARKING) if abs(st.v)<.06 else
                              VehicleControl(gear=GearMode.DRIVE,brake=.055),note="completed_waiting_for_sdk")
        road_room = max(0.,self.road_end-s-hx-.3-.28*max(0.,st.v))
        # A verified return can cross the published original-lane checkpoint in motion.
        # Service braking remains available on the finite public road beyond it.
        end_room = road_room if self.phase in ("pass","return","finish") else max(0.,remain-1.-.28*max(0.,st.v))
        target = min(cap, math.sqrt(2*2.25*min(end_room,road_room)))
        if self.phase == "pass" and self.parallel_entry and remain < 22.:
            # Keep enough speed to gain separation, with a feasible entry speed for
            # the shortened return curve even if today's target has not cleared yet.
            target = min(target,math.sqrt(6.5**2+2*2.3*max(0.,remain-8.)))
        target = self.plan.preview_speed(s,target)
        if self.phase == "home" and leader is None:
            target = min(target,3.)
        if remain <= 0. and not self._returned:
            return self._hold(msg,st,"return_not_certified_before_checkpoint")
        # Check the swept path over the reaction and service-braking distance every frame.
        stopping = .33*max(st.v,0.)+max(st.v,0.)**2/(2*2.5)+.55
        reason = self._sweep(self.plan,st,s,e,traffic,max(.2,min(target,st.v)),stopping,map_check=True,braking=True)
        if self.phase == "return" and not reason:
            reason = self._sweep(self.plan,st,s,e,traffic,max(2.,st.v-.45),min(stopping,remain+1.),map_check=False)
        if reason and self.phase == "return" and leader:
            path = self._return_path(st,s,e,traffic,leader)
            if path is not None:
                self.plan = path
                self.return_replans.append({"s_m":round(s,3),"t_s":round(st.sim_t,3),"reason":reason})
                target = self.plan.preview_speed(s, min(cap,math.sqrt(4.5*road_room)))
                reason = None
        if reason:
            return self._hold(msg,st,"braking_sweep_"+reason)
        steer = self._steer(st,s,e,min(dt,.06))
        allow = (car.gear==GearMode.DRIVE and car.brake<.01 and self.clock_age<.12 and target>5.55
                 and self.phase in ("home","out","pass") and abs(yaw_error)<.38 and abs(steer)<.38)
        plateau = 4.72<=st.v<=4.84 and abs(st.a)<.85 and car.throttle>=.020
        if not plateau:
            self.plateau_since = None
        elif self.plateau_since is None:
            self.plateau_since = st.sim_t
        ready = self.plateau_since is not None and st.sim_t-self.plateau_since>=.16
        if car.gear!=GearMode.DRIVE:
            thr,brk = 0.,0.
        elif not self.launch_complete and target>=3.:
            thr,brk = self._launch(st,car,dt)
        elif self.driver.regime=="gear1" and not (allow and ready):
            if allow and st.v>4.68:
                thr,brk = .024,0.
            else:
                thr,brk,_ = self.ctrl.lon.step(st.v,st.a,target,dt)
        else:
            state = self.driver.regime
            if allow and state=="upshift" and 4.68<=st.v<=4.83 and abs(st.a)<.85 and self.driver.upshift_cmd<.72:
                # Traverse only the measured low-ratio plateau faster. The calibrated
                # near-onset ramp, single pulse, and zero-torque settling stay active.
                self.driver.upshift_cmd = min(.72,self.driver.upshift_cmd+1.95*min(dt,.05))
            thr,brk = self._upper_drive(st,target,dt,steer,allow)
            if state=="gear1" and self.driver.regime=="upshift" and self.upshift is None:
                self.upshift = {"s_m":round(s,3),"t_s":round(st.sim_t,3),"speed_mps":round(st.v,3)}
        if st.v > target+.22:
            thr = 0.
            brk = max(brk,min(.068,.012+.034*(st.v-target)))
        sent = time.monotonic()
        send_age = self.clock.observe(st.sim_t,sent)
        if send_age > .16:
            return self._wait_for_fresh_frames(msg,st,sent,send_age)
        vc = VehicleControl(gear=GearMode.DRIVE,throttle=thr,brake=brk,steering=steer,
                            left_blinker_on=self.phase=="out",right_blinker_on=self.phase=="return")
        self.trace = {"phase":self.phase,"regime":self.driver.regime,"s_m":round(s,3),"e_m":round(e,3),
                      "age_ms":round(self.clock_age*1000,2),"veto":self.last_veto,
                      "lead_mps":round(leader.speed,3) if leader else None,
                      "front_or_rear_body_m":round(abs(leader.gap)-hx-leader.half_length,3) if leader else None,
                      "target_track":leader.track if leader else None,"left_full":left_full,"home_full":home_full}
        return TaskOutput(vc,v_target=target,gap=leader.gap if leader else None,speed_limit=self.speed_limit,
                          note=f"pass14={self.phase} regime={self.driver.regime} veto={self.last_veto}")
