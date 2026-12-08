"""Independent rolling space/time planner for the published multi-lane passing task."""
import math
import time
from dataclasses import dataclass, replace

import numpy as np
from metacar import DrivingType, GearMode, LineType, VehicleControl

from .overtake14_trial import LateralPath, TwoRegimePass14, safe_following_room
from .overtake_task import LANE_GAP_BUFFER_M, PHYSICAL_TYPES, _project
from .tasks import TaskOutput, read_speed_limit


@dataclass(frozen=True)
class PassingRoute:
    legs: tuple
    lane: int
    leave: float
    end: float
    cap: float
    outward_end: float
    entry_cap: float

    def leg(self, s):
        for leg in self.legs:
            if s <= leg.start+leg.length:
                return leg
        return self.legs[-1]

    def at(self, s):
        return self.leg(s).at(s)

    def curve_speed(self, s):
        return self.leg(s).curve_speed(s)

    def preview_speed(self, s, cap):
        if s<self.outward_end:
            cap=min(cap,self.entry_cap)
        for i in range(20):
            ds = .75*i
            cap = min(cap,math.sqrt(self.curve_speed(s+ds)**2+4.8*ds))
        return cap

    def profile(self, stations):
        """Vectorized fifth-order curves, including the measured entry heading."""
        lateral = np.full_like(stations,self.legs[0].first)
        slope = np.zeros_like(stations)
        second = np.zeros_like(stations)
        for leg in self.legs:
            active = stations>=leg.start
            u = np.clip((stations[active]-leg.start)/leg.length,0.,1.)
            v = 1.-u
            d = leg.last-leg.first
            lateral[active] = leg.first+d*u**3*(10.+u*(-15.+6.*u))
            slope[active] = d*30.*(u*v)**2/leg.length
            second[active] = d*60.*u*v*(1.-2.*u)/leg.length**2
            if leg.initial_slope:
                lateral[active] += leg.length*leg.initial_slope*(u-6*u**3+8*u**4-3*u**5)
                slope[active] += leg.initial_slope*(1.-18*u*u+32*u**3-15*u**4)
                second[active] += leg.initial_slope*(-36*u+96*u*u-60*u**3)/leg.length
        return lateral,np.arctan(slope),np.abs(second)/(1.+slope*slope)**1.5


class DynamicPass15(TwoRegimePass14):
    title = "15 多车动态超车训练候选"

    def __init__(self,path,goal,sp,*,static):
        super().__init__(path,goal,sp,static=static)
        self.route = None
        self.centers = []
        self.widths = []
        self.lane_ids = []
        self.search_index = 0
        self.window_events = []
        self.rollout = {}
        self.passing_lane = None
        self.last_validation = -math.inf
        self.last_window_comparison = -math.inf
        self.track_samples = []
        self.wait_started = None
        self.speed_goal = 0.
        self.last_tracks = {}
        self.occlusion_events = []
        self.missing_tracks = set()

    def tracked_traffic(self, observed, st, s):
        """Keep a reachable footprint for traffic leaving the observed field during a merge."""
        observed_tracks={o.track for o in observed}
        for obj in observed:
            self.last_tracks[obj.track]=(st.sim_t,s+obj.gap,obj,float(st.v))
            self.missing_tracks.discard(obj.track)
        occupancy=list(observed)
        for track,(seen,station,obj,ego_v) in list(self.last_tracks.items()):
            if track in observed_tracks:
                continue
            age=max(0.,st.sim_t-seen)
            separated=(-obj.gap-obj.half_length-self.guard.body.length/2
                       >safe_following_room(max(0.,obj.speed),ego_v)+.5)
            if track not in self.missing_tracks:
                self.occlusion_events.append({"track":track,"t_s":round(st.sim_t,3),"last_s_m":round(station,3),
                                              "last_gap_m":round(obj.gap,3),"last_speed_mps":round(obj.speed,3),
                                              "measured_clear_behind":separated})
                self.missing_tracks.add(track)
            # A confirmed rear vehicle is no longer a passing target after the
            # entire ego has rejoined its lane. New live observations still apply.
            if self._returned and separated and self._pass_seen:
                del self.last_tracks[track]
                continue
            v=max(0.,obj.speed)
            maximum=max(v,self.speed_limit or 60/3.6)
            accel=3.0
            tau=min(age,max(0.,maximum-v)/accel)
            hi=station+v*tau+.5*accel*tau*tau+maximum*(age-tau)
            tb=min(age,v/4.)
            lo=station+v*tb-2*tb*tb
            occupancy.append(replace(obj,gap=(hi+lo)/2-s,speed=min(maximum,v+accel*age),
                                     half_length=obj.half_length+(hi-lo)/2+.12,
                                     half_width=obj.half_width+min(.9,.22*age),
                                     offset=obj.offset+obj.lateral_speed*age))
        return occupancy

    def _setup(self, st, car):
        problem = super()._setup(st,car)
        if problem:
            return problem
        lane = self.home_lane
        while lane is not None and lane not in self.lane_ids:
            info = self.graph.lanes[lane]
            lane_path = self.graph.lane_path(lane)
            se = [self._se(x,y) for x,y in lane_path.pts]
            offset = self._center_offset(lane,st.s)
            if (se[-1][0]<=se[0][0] or max(abs(e-offset) for _,e in se)>.35
                    or se[0][0]>st.s or se[-1][0]<self.finish):
                break
            self.lane_ids.append(lane)
            self.centers.append(offset)
            self.widths.append(info["width"])
            self.road_end = min(self.road_end,se[-1][0])
            nxt = self.graph.left_lane(lane)
            other = self.graph.lanes.get(nxt)
            if (not other or other.get("driving_type") is not DrivingType.MOTOR_VEHICLE_ALLOWED
                    or self.graph.right_lane(nxt)!=lane or info["left_border"] is not LineType.DASH_LINE
                    or other["right_border"] is not LineType.DASH_LINE):
                break
            lane = nxt
        if len(self.centers)<2 or any(a>=b for a,b in zip(self.centers,self.centers[1:])):
            return "no_verified_faster_lane"
        self.edges=(self.centers[0]-self.widths[0]/2,self.centers[-1]+self.widths[-1]/2)
        self.lines=[]
        for x0,y0,x1,y1 in self.guard._rollout_lines:
            a,b=self._se(x0,y0),self._se(x1,y1)
            if (min(a[0],b[0])<=self.finish+car.length and max(a[0],b[0])>=-car.length
                    and min(a[1],b[1])<=self.edges[1]+.5 and max(a[1],b[1])>=self.edges[0]-.5):
                self.lines.append((a,b))
        return None

    def make_route(self, st, s, e, lane, leader, cap, offset):
        angle = math.remainder(st.yaw-self.yaw,2*math.pi)
        if abs(angle)>.54:
            return None
        legs = []
        pos,lat = s,e
        outgoing = not self._pass_seen and self.phase not in ("return","finish")
        def add_leg(dest, speed, dwell):
            nonlocal pos,lat
            length=max(7.5,math.sqrt(abs(dest-lat)*5.8/3.15)*max(5.7,speed))
            leg=LateralPath(pos,length,lat,dest,math.tan(angle) if not legs else 0.)
            legs.append(leg)
            pos+=length+dwell
            lat=dest
        if outgoing:
            for dest in self.centers[1:lane+1]:
                if dest>lat+.38:
                    speed=min(cap,math.sqrt(max(0.,st.v)**2+2*1.35*(pos-s)))
                    add_leg(dest,speed,1.5)
        # Derive the starting station of the return from relative motion. Delays
        # cover moving windows and are relative distances, never scenario clock times.
        outward_end=pos
        closing = cap-max(0.,leader.speed)
        if closing<.5 and not self._pass_seen:
            return None
        needed = leader.gap+self.guard.body.length/2+leader.half_length+LANE_GAP_BUFFER_M
        relative_time=max(0.,needed/max(.5,closing))
        estimated = s+max(0.,leader.gap+leader.speed*relative_time)
        leave=max(pos,estimated+offset) if outgoing else max(s,s+offset)
        pos=leave
        for dest in reversed(self.centers[:lane]):
            if dest < lat-.23:
                add_leg(dest,min(cap,8.3),1.4)
        if not legs or abs(lat-self.home)>.35:
            return None
        end=legs[-1].start+legs[-1].length
        if end+self.guard.body.length/2+.45>self.finish:
            return None
        return PassingRoute(tuple(legs),lane,leave,end,cap,outward_end,min(cap,6.0) if lane>1 else cap)

    def assess(self, route, st, s, e, traffic, leader):
        """Joint longitudinal/lateral occupancy up to return and along the braking corridor."""
        end=min(self.finish,max(route.end+2.5,s+.4*st.v+st.v**2/5.+1.))
        if end<=s+.01:
            return None
        x=np.linspace(s,end,1+math.ceil((end-s)/.60))
        ds=x-s
        lat,angle,curvature=route.profile(x)
        error=math.remainder(st.yaw-self.yaw-angle[0],2*math.pi)
        lat+=((e-lat[0])+ds*math.sin(error))*np.exp(-ds/3.)
        angle+=error*np.exp(-ds/3.)
        body=self.guard.body
        hx=(np.abs(np.cos(angle))*body.length+np.abs(np.sin(angle))*body.width)/2
        hy=(np.abs(np.cos(angle))*body.width+np.abs(np.sin(angle))*body.length)/2
        if np.any((lat-hy<self.edges[0]+.1)|(lat+hy>self.edges[1]-.1)|(x+hx>self.road_end+.02)):
            return "road_extent"
        ceiling=np.minimum(route.cap**2,3.25/np.maximum(1.e-6,curvature))
        ceiling=np.where(x<route.outward_end,np.minimum(ceiling,route.entry_cap**2),ceiling)
        envelope=np.minimum.accumulate((ceiling+4.6*ds)[::-1])[::-1]-4.6*ds
        envelope[0]=min(envelope[0],max(.05,st.v)**2)
        v2=np.minimum.accumulate(envelope-3.5*ds)+3.5*ds
        v=np.sqrt(np.maximum.reduce((v2,st.v**2-5.*ds,np.full_like(ds,.03))))
        t=np.r_[0.,np.cumsum(2*np.diff(ds)/np.maximum(.2,v[1:]+v[:-1]))]
        delay=(0. if self.upper_confirmed else min(1.45,max(0.,5.4-st.v)*.32))
        tslow=t+delay*np.minimum(1.,ds/15.)+.07*np.minimum(t,4.)
        tfast=np.maximum(0.,t-.07*np.minimum(t,4.))
        for obj in traffic:
            travel0,travel1=obj.speed*tfast,obj.speed*tslow
            near_s=obj.gap+np.minimum(travel0,travel1)
            far_s=obj.gap+np.maximum(travel0,travel1)
            side0,side1=obj.offset+obj.lateral_speed*tfast,obj.offset+obj.lateral_speed*tslow
            margin=.25+np.minimum(.25,.042*tslow)
            shared=(lat+hy>=np.minimum(side0,side1)-obj.half_width-margin)&(lat-hy<=np.maximum(side0,side1)+obj.half_width+margin)
            uncertainty=.20+np.minimum(.6,.055*tslow)
            front=LANE_GAP_BUFFER_M+np.maximum(0.,.55*v+v*v/4.6-max(0.,obj.speed)**2/8.)
            rear=LANE_GAP_BUFFER_M+np.maximum(0.,.55*max(0.,obj.speed)+max(0.,obj.speed)**2/4.6-v*v/8.)
            danger=shared&(near_s-obj.half_length-ds-hx<front+uncertainty)&(ds-hx-far_s-obj.half_length<rear+uncertainty)
            if np.any(danger):
                return "track_"+str(obj.track)
        if not self._pass_seen:
            # While abreast of the original target, the ego center must be on its
            # faster side. At the completion of return the entire body is ahead.
            gap=ds-leader.gap-leader.speed*tslow
            beside=np.abs(gap)<body.length/2+leader.half_length
            if np.any(beside&(lat<leader.offset+leader.half_width+.5)):
                return "wrong_passing_side"
            if gap[-1]<body.length/2+leader.half_length+LANE_GAP_BUFFER_M:
                return "incomplete_pass"
        self.rollout={"end_s":round(end,2),"forecast_s":round(float(t[-1]),2),"latest_s":round(float(tslow[-1]),2)}
        return None

    def static_clear(self,route,st,s,e):
        # Finite segments against the swept rectangles on both vehicle axes
        # and the segment normal. Half a station step covers between samples.
        x=np.linspace(s,route.end+1.,max(2,1+math.ceil((route.end+1.-s)/.5)))
        ds=x-s
        y,angle,_=route.profile(x)
        error=math.remainder(st.yaw-self.yaw-angle[0],2*math.pi)
        y+=((e-y[0])+ds*math.sin(error))*np.exp(-ds/3.)
        angle+=error*np.exp(-ds/3.)
        c,sn=np.cos(angle),np.sin(angle)
        a=self.guard.line_car.length/2+.26
        b=self.guard.line_car.width/2+.10
        for (x0,y0),(x1,y1) in self.lines:
            if max(x0,x1)<x[0]-a or min(x0,x1)>x[-1]+a:
                continue
            dx,dy=(x0+x1)/2-x,(y0+y1)/2-y
            sx,sy=(x1-x0)/2,(y1-y0)/2
            u,w=dx*c+dy*sn,dy*c-dx*sn
            lu,lw=sx*c+sy*sn,sy*c-sx*sn
            if np.any((np.abs(u)<=a+abs(lu))&(np.abs(w)<=b+abs(lw))
                      &(np.abs(u*lw-w*lu)<=a*abs(lw)+b*abs(lu))):
                return False
        return True

    def search(self, st, s, e, traffic, leader, cap):
        lanes=list(range(1,len(self.centers)))
        occupied={min(range(len(self.centers)),key=lambda i:abs(self.centers[i]-o.offset))
                  for o in traffic if o.track!=leader.track and o.gap>0}
        lanes.sort(key=lambda i:(i in occupied,i))
        # Prefer a lane on the left of slower intervening traffic.
        if 1 in occupied and len(self.centers)>2:
            lanes.remove(2)
            lanes.insert(0,2)
        if self._pass_seen or self.phase=="return":
            lanes=[self.passing_lane if self.passing_lane is not None else lanes[0]]
        # A safe window between two different moving cars can be much narrower
        # than a car length. Explore both return station and attainable pace.
        length=self.guard.body.length
        speeds=tuple(dict.fromkeys(min(cap,v) for v in (8.0,7.6,7.2,6.8,8.5,cap,6.2)))
        offsets=tuple(length*k for k in (1.5,2.,2.5,3.,.75,3.5,4.5,0.,-1.,6.))
        options=[(lane,v,d) for lane in lanes for v in speeds for d in offsets]
        if self._pass_seen or self.phase=="return":
            # Once returning, delaying the last change can close a safe rear
            # gap. Test continuing now, in the current speed range, first.
            speeds=tuple(dict.fromkeys(min(cap,max(5.7,v)) for v in (st.v,st.v+.7,st.v-.7,8.,cap)))
            options=[(i,v,o) for o in (0.,1.5,4.,8.) for i in lanes for v in speeds]
        for _ in range(min(14,len(options))):
            lane,velocity,offset=options[self.search_index%len(options)]
            self.search_index+=1
            route=self.make_route(st,s,e,lane,leader,velocity,offset)
            if route is None:
                continue
            reason=self.assess(route,st,s,e,traffic,leader)
            if reason:
                self.last_veto=reason
                continue
            if not self.static_clear(route,st,s,e):
                self.last_veto="future_hard_line"
                continue
            self.accept_window(route,st,s,traffic,self.rollout,"feasible")
            if self.phase=="home":
                self._event("out",st,s,e,leader)
            return True
        return False

    def accept_window(self, route, st, s, traffic, forecast, cause):
        self.route=self.plan=route
        self.search_index=0
        self.passing_lane=route.lane
        self.last_validation=st.sim_t
        self.last_veto=None
        self.window_events.append({"time_s":round(st.sim_t,3),"s_m":round(s,2),"lane":self.lane_ids[route.lane],
            "return_start_m":round(route.leave,2),"return_end_m":round(route.end,2),"cap_mps":route.cap,
            "tracks":[o.track for o in traffic],"cause":cause,**forecast})

    def compare_return_windows(self, st, s, e, traffic, leader, cap):
        """Use measured closing speeds in the established passing lane to improve the full return."""
        original=self.route
        if (self.phase!="pass" or s<original.outward_end or s+max(2.,st.v*.65)>=original.leave
                or st.sim_t-self.last_window_comparison<.65):
            return
        self.last_window_comparison=st.sim_t
        length=self.guard.body.length
        paces=tuple(dict.fromkeys(min(cap,v) for v in (8.0,8.6,7.4,original.cap)))
        best=None
        for pace in paces:
            # With two leftward lane changes the first step back can begin while
            # the original leader is still ahead. Certify both crossings together.
            for k in (-3.,-2.25,-1.5,-.75,0.,.75):
                trial=self.make_route(st,s,e,original.lane,leader,pace,k*length)
                if trial is None or original.end-trial.end<.6*length:
                    continue
                if self.assess(trial,st,s,e,traffic,leader):
                    continue
                merit=self.rollout["latest_s"]+.12*abs(pace-st.v)
                if (best is None or merit<best[0]) and self.static_clear(trial,st,s,e):
                    best=(merit,trial,self.rollout)
        if best:
            self.accept_window(best[1],st,s,traffic,best[2],"earlier_certified_return")

    def pedals(self, st, car, dt, target, steer, yaw_error):
        allow=(car.gear==GearMode.DRIVE and car.brake<.01 and self.clock_age<.12 and target>5.55
               and abs(yaw_error)<.38 and abs(steer)<.38)
        plateau=4.72<=st.v<=4.84 and abs(st.a)<.85 and car.throttle>=.020
        if not plateau:
            self.plateau_since=None
        elif self.plateau_since is None:
            self.plateau_since=st.sim_t
        ready=self.plateau_since is not None and st.sim_t-self.plateau_since>=.16
        if car.gear!=GearMode.DRIVE:
            return 0.,0.
        if not self.launch_complete and target>=3.:
            return self._launch(st,car,dt)
        if self.driver.regime=="gear1" and not (allow and ready):
            if allow and st.v>4.68:
                return .024,0.
            thr,brk,_=self.ctrl.lon.step(st.v,st.a,target,dt)
            return thr,brk
        state=self.driver.regime
        if allow and state=="upshift" and 4.68<=st.v<=4.83 and abs(st.a)<.85 and self.driver.upshift_cmd<.72:
            self.driver.upshift_cmd=min(.72,self.driver.upshift_cmd+1.95*min(dt,.05))
        thr,brk=self._upper_drive(st,target,dt,steer,allow)
        if state=="gear1" and self.driver.regime=="upshift" and self.upshift is None:
            self.upshift={"s_m":round(st.s,3),"t_s":round(st.sim_t,3),"speed_mps":round(st.v,3)}
        return thr,brk

    def approach_speed(self, st, s, e, traffic, cap, half_width):
        return min(cap, 4.5)

    def step(self,msg,st,dt):
        car=msg.main_vehicle
        if not self._topology_checked:
            self.halt_reason=self._setup(st,car)
        if self.halt_reason:
            return self._hold(msg,st,self.halt_reason)
        now=time.monotonic()
        echo=self.echo.confirmed_send_time(car,st.sim_t,now,st=st)
        if echo is not None:
            self.clock.advance_drift_floor(st.sim_t,echo)
        self.clock_age=self.clock.observe(st.sim_t,now)
        if not all(map(math.isfinite,(st.x,st.y,st.yaw,st.v,st.a,dt,self.clock_age))) or dt<=0:
            return self._hold(msg,st,"invalid_motion")
        if self.clock_age>.16 or self.fresh_frames is not None:
            wait=self._wait_for_fresh_frames(msg,st,now,self.clock_age)
            if wait is not None:
                return wait
        if (abs(car.length-self.guard.body.length)>.005 or abs(car.width-self.guard.body.width)>.005
                or not self.guard.legal_footprint(st)):
            return self._hold(msg,st,"current_footprint_unverified")
        if any(not all(map(math.isfinite,(o.pos_x,o.pos_y,o.vel_x,o.vel_y,o.ori_z,o.length,o.width)))
               or min(o.width,o.length)<=0 for o in msg.obstacles if o.type in PHYSICAL_TYPES):
            return self._hold(msg,st,"invalid_public_obstacle")
        s,e=self._se(st.x,st.y)
        observed=self._traffic(msg,_project(self.path,st.x,st.y)[0],st.sim_t)
        self.track_samples=[vars(o) for o in observed]
        if self._initial_traffic is None:
            self._initial_traffic=self.track_samples
        if self._review.observe(msg,st,PHYSICAL_TYPES,observed,[],[]):
            self._overlap_seen=True
            return self._hold(msg,st,"measured_body_overlap",True)
        leader=self._track_target(observed,self.home)
        measured_leader=leader
        traffic=self.tracked_traffic(observed,st,s)
        if not leader and self._pass_seen and not self._returned:
            leader=next((o for o in traffic if o.track==self._target_track and
                         -o.gap-o.half_length-self.guard.body.length/2>safe_following_room(o.speed,st.v)),None)
        if self._target_track and not leader and not self._returned:
            return self._hold(msg,st,"lost_pass_target")
        yaw=math.remainder(st.yaw-self.yaw,2*math.pi)
        hx=(abs(math.cos(yaw))*car.length+abs(math.sin(yaw))*car.width)/2
        hy=(abs(math.cos(yaw))*car.width+abs(math.sin(yaw))*car.length)/2
        lane=min(range(len(self.centers)),key=lambda i:abs(e-self.centers[i]))
        full=abs(e-self.centers[lane])+hy<=self.widths[lane]/2
        self.deadline=msg.scene_status.time_limit
        self.speed_limit=read_speed_limit(msg) or self.speed_limit
        cap=min(self.sp.v_cruise,(self.speed_limit or 60/3.6)*.96)
        self.peak=max(self.peak,st.v)
        for obj in traffic:
            bg=abs(obj.gap)-hx-obj.half_length
            side=abs(e-obj.offset)-hy-obj.half_width
            self._min_clearance=min(self._min_clearance,math.hypot(max(0.,bg),max(0.,side)))
            if side<.20:
                if obj.gap>=0:
                    self.min_front=min(self.min_front,bg)
                    if bg<max(.8,.30*st.v+max(0.,st.v-obj.speed)**2/5.):
                        return self._hold(msg,st,"forward_braking_clearance",True)
                else:
                    self.min_rear=min(self.min_rear,bg)
        if self.passing_lane is not None and lane==self.passing_lane and full and not self._left_seen:
            self.left_at=self._event("pass",st,s,e,leader)
            self._left_seen=True
        if measured_leader:
            self.max_lead=max(self.max_lead,-measured_leader.gap)
            if self._left_seen and not self._pass_seen and -leader.gap>=hx+leader.half_length+LANE_GAP_BUFFER_M:
                self._pass_seen=True
                self.passed_at={"s_m":round(s,3),"t_s":round(st.sim_t,3),"center_lead_m":round(-leader.gap,3),
                                "body_lead_m":round(-leader.gap-hx-leader.half_length,3)}
        if self.route and self._left_seen and self.phase=="pass" and s>=self.route.leave:
            self._event("return",st,s,e,leader)
        if self._pass_seen and lane==0 and full and not self._returned and abs(yaw)<.35:
            self.returned_at=self._event("finish",st,s,e,leader)
            self._returned=True
        if self._returned and lane==0 and full and st.d_goal<=2.5:
            self._goal_on_home_lane=True
        if s>=self.finish and not self._returned:
            return self._hold(msg,st,"no_return_before_checkpoint")
        if self._returned and s>=self.finish:
            return self._hold(msg,st,"awaiting_platform_after_goal")
        target=cap
        if self.route and leader and not self._returned and st.sim_t-self.last_validation>.18:
            self.last_validation=st.sim_t
            self.last_veto=self.assess(self.route,st,s,e,traffic,leader)
            if self.last_veto:
                self.route=None
        if not self.route and not self._returned and leader and st.sim_t>.30 and st.sim_t-self.last_search>.045:
            self.last_search=st.sim_t
            self.search(st,s,e,traffic,leader,cap)
        if self.route and leader and full and lane==self.passing_lane and not self._returned:
            self.compare_return_windows(st,s,e,traffic,leader,cap)
        if self.route:
            target=min(target,self.route.cap)
        else:
            # Wait in the observed lane with reaction distance and service braking
            # available, then resume searching on fresh traffic observations.
            target=self.approach_speed(st,s,e,traffic,target,hy)
            if isinstance(self.plan,PassingRoute):
                hold=LateralPath(s,max(12.,2.5*st.v),e,self.centers[lane],math.tan(yaw))
                stop_now=.33*max(0.,st.v)+max(0.,st.v)**2/5.+.55
                if self._sweep(hold,st,s,e,traffic,st.v,stop_now,map_check=True,braking=True) is None:
                    self.plan=hold
                else:
                    target=0.
            for obj in traffic:
                if obj.gap>0 and abs(obj.offset-e)<hy+obj.half_width+.35:
                    room=max(0.,obj.gap-hx-obj.half_length-2.0)
                    target=min(target,max(0.,math.sqrt(2.3**2*.55**2+4.6*(room+max(0.,obj.speed)**2/8.))-2.3*.55))
        target=self.plan.preview_speed(s,target)
        target=min(target,math.sqrt(4.5*max(0.,self.road_end-s-hx-.36*max(0.,st.v))))
        stop=.33*max(0.,st.v)+max(0.,st.v)**2/5.+.55
        reason=self._sweep(self.plan,st,s,e,traffic,st.v,stop,map_check=True,braking=True)
        if reason:
            return self._hold(msg,st,"braking_sweep_"+reason)
        steer=self._steer(st,s,e,min(dt,.06))
        thr,brk=self.pedals(st,car,dt,target,steer,yaw)
        if st.v>target+.22:
            thr=0.
            brk=max(brk,min(.068,.012+.034*(st.v-target)))
        sent=time.monotonic()
        age=self.clock.observe(st.sim_t,sent)
        if age>.16:
            wait=self._wait_for_fresh_frames(msg,st,sent,age)
            if wait is not None:
                return wait
        _,direction=self.plan.at(s+max(2.,st.v*.65))
        vc=VehicleControl(gear=GearMode.DRIVE,throttle=thr,brake=brk,steering=steer,
                          left_blinker_on=direction>.025,right_blinker_on=direction<-.025)
        self.trace={"phase":self.phase,"s_m":round(s,3),"e_m":round(e,3),"regime":self.driver.regime,
                    "lane":self.lane_ids[lane],"whole_lane":full,"target_track":self._target_track,
                    "tracks":self.track_samples,"predicted_tracks":[o.track for o in traffic if o.track in self.missing_tracks],
                    "route_valid":self.route is not None,"veto":self.last_veto,
                    "speed_target":round(target,3),"heading_rad":round(yaw,4),"age_ms":round(age*1000,1)}
        return TaskOutput(vc,v_target=target,gap=leader.gap if leader else None,speed_limit=self.speed_limit,
                          note=f"pass15={self.phase} lane={self.lane_ids[lane]} valid={bool(self.route)} veto={self.last_veto}")

    def maneuver_evidence(self):
        result=super().maneuver_evidence()
        result["complex_pass"]={"reachable_lanes":list(zip(self.lane_ids,self.centers,self.widths)),
                                "selected_windows":self.window_events,"target_track":self._target_track,
                                "occlusions":self.occlusion_events}
        return result
