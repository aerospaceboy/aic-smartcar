"""Scene 25 training candidate. Only public SDK inputs can authorize motion across the line."""
from __future__ import annotations

import math
import time
from collections import Counter

from metacar import GearMode, VehicleControl

from .signal25_camera import HeadWitness, signal_mount
from .signal25_exit import ExitTraffic
from .signal25_power import NonlinearHighSpeedController
from .signal25_recording import JunctionRecording
from .signal25_start import RollingStart
from .signal_wait_25 import FRONT_STOP_BUFFER_M, SignalWait25Task
from .tasks import StopTask, TaskOutput, read_speed_limit


class SignalRelease25Task(SignalWait25Task):
    scene_number = "25"
    witness_type = HeadWitness
    front_stop_buffer_m = FRONT_STOP_BUFFER_M
    title = "25 绿灯禁行 · 直行灯视觉复核和出口储车核验"

    def __init__(self, path, goal, sp, *, static, out=None):
        super().__init__(path, goal, sp, static=static)
        self.optics = self.witness_type()
        self.traffic = ExitTraffic()
        self.directory = out / f"signal{self.scene_number}_release" if out is not None else None
        if self.directory is not None:
            self.directory.mkdir()
        self.recorder = JunctionRecording(self.directory) if self.directory is not None else None
        self.pending = None
        self.clock_floor = None
        self.frame_age = 0.
        self.state = "approach"
        self.observed_stop = self.cross = self.clear = self.release = self.completed = None
        self.queue = self.initial_green_hold = None
        self.events = []
        self.counts = Counter()
        self.starting = False
        self.last_photo = None
        self.cross_permitted = False
        self.clear_since = None
        self.limit = min(sp.v_cruise, 60/3.6)
        self.last_phase = None
        self.launch = RollingStart()
        self.navigation_end_s = self.path.project(static.route[-1].x, static.route[-1].y)[0]
        self.conflict_end = None
        self.power = NonlinearHighSpeedController(max_pedal_g2=.085)
        self.plateau_since = None
        self.shift_probe = self.unresponsive_since = None
        self.upper_confirmed = False
        self.last_green_release = None
        self.certified_until_s = None

    def _conflict_boundary(self, mouth_s, stop_s, yaw):
        # Project the transverse lane envelopes into the route, including turns'
        # approach lanes. Their downstream edge must clear behind the entire ego.
        edges = []
        for road in self._roads.values():
            for lane in road.lanes:
                pts = lane.path_points
                if len(pts) < 2:
                    continue
                heading = math.atan2(pts[-1].y-pts[0].y,pts[-1].x-pts[0].x)
                if abs(math.cos(heading-yaw)) > .2:
                    continue
                p = min((pts[0],pts[-1]),key=lambda p:abs(self.path.project(p.x,p.y)[1]))
                progress = self.path.project(p.x,p.y)[0]
                if stop_s < progress < mouth_s:
                    edges.append(progress + lane.width/2)
        return max(edges) if edges else mouth_s

    def _receiving_speed(self, speed):
        return speed

    def _downstream_speed_cap(self, station, velocity, mouth_s, speed):
        return speed

    def _awaiting_exit_image(self, st, front, phase, observation):
        return False

    def _crossing_time(self, st, distance, speed, mouth_s):
        # Integrate a measured two-ratio departure profile to the last cross lane.
        v = max(0.,st.v)
        time = (.75 if self.last_green_release is None else
                max(0.,.75-(st.sim_t-self.last_green_release))) if v<.5 else 0.
        plateau = 1.25 if v<4.86 else 0.
        origin = st.s + distance
        while distance > 0 and time < 30:
            if 4.64<=v<4.86 and plateau>0:
                plateau -= .05
            else:
                v = min(speed,v+.05*(1.65 if v<4.64 else 1.45))
            v = min(v, self._downstream_speed_cap(origin-distance, v, mouth_s, speed))
            distance -= max(.05,v)*.05
            time += .05
        return time+.45

    def _drive(self, st, dt, v_target):
        if self.frame_age > .075 or (self.recorder is not None and len(self.recorder.jobs)>60):
            # Remove torque before acting on a delayed wheel-speed sample.
            brake = .032 if .12<st.v<2.5 and st.a>-.16 and self.body.throttle>.003 else 0.
            return VehicleControl(gear=GearMode.DRIVE,throttle=0.,brake=brake,
                                  steering=self.ctrl.pp.steering(self.path,st.s,st.v,st.yaw))
        if not self.launch.ready and v_target >= max(.35,st.v):
            thr, brk = self.launch.step(st,self.body,dt)
            if self.launch.ready:
                self.ctrl.lon._launched = True
                self.ctrl.lon.sync_to(st.v)
                self.ctrl.lon.thr = min(thr,self.body.throttle)
            return VehicleControl(gear=GearMode.DRIVE, throttle=thr, brake=brk,
                                  steering=self.ctrl.pp.steering(self.path,st.s,st.v,st.yaw))
        if (self.starting or self.cross) and self.launch.ready:
            allow = v_target > 5.2
            if allow and self.power.regime == "gear1":
                if not (4.65 <= st.v <= 4.84 and abs(st.a)<1.):
                    self.plateau_since = None
                elif self.plateau_since is None:
                    self.plateau_since = st.sim_t
                if self.plateau_since is None or st.sim_t-self.plateau_since < .16:
                    if st.v < 4.65:
                        return super()._drive(st,dt,v_target)
                    return VehicleControl(gear=GearMode.DRIVE, throttle=.024,
                                          steering=self.ctrl.pp.steering(self.path,st.s,st.v,st.yaw))
            if allow and self.power.regime=="upshift" and 4.68<=st.v<=4.83 and abs(st.a)<.85:
                if self.power.upshift_cmd<.72:
                    self.power.upshift_cmd = min(.72,self.power.upshift_cmd+1.95*min(dt,.05))
            steer = self.ctrl.pp.steering(self.path,st.s,st.v,st.yaw)
            # The first pulse may already have latched the higher ratio. Use
            # the frozen 14 low-torque response probe before any second pulse.
            if st.v > 5.55:
                self.upper_confirmed = True
            if self.power.regime == "gear2" and not self.upper_confirmed and st.v < 4.85 and allow:
                if self.unresponsive_since is None:
                    self.unresponsive_since = st.sim_t
                elif st.sim_t - self.unresponsive_since > .22:
                    self.power.regime = "upshift"
                    self.power.upshift_cmd = .74
                    self.unresponsive_since = None
            else:
                self.unresponsive_since = None
            if self.power.regime == "settle" and self.power.settle_elapsed_s >= .10 and allow and st.v < 5.05:
                if self.shift_probe is None:
                    self.shift_probe = st.sim_t
                if st.sim_t-self.shift_probe < .52:
                    self.power.last_thr = min(.055,.023+.12*(st.sim_t-self.shift_probe))
                    return VehicleControl(gear=GearMode.DRIVE,throttle=self.power.last_thr,steering=steer)
            previous = self.power.regime
            thr,brk = self.power.step(st.v,v_target,st.a,dt,steer_abs=abs(steer),allow_upshift=allow)
            if previous != "settle" or self.power.regime != "settle":
                self.shift_probe = None
            return VehicleControl(gear=GearMode.DRIVE,throttle=thr if st.v<=v_target+.22 else 0.,brake=brk,steering=steer)
        return super()._drive(st,dt,v_target)

    def _record(self, st, frame, phase, light, exit_info, front, mode, raw):
        sample = dict(t=round(st.sim_t,3), s=round(st.s,3), v=round(st.v,3), front=round(front,3),
                      phase=phase, light_id=light.id if light else None, state=mode, **exit_info,
                      verified=self.optics.established,
                      motion_age_s=round(self.frame_age,4),
                      observed_head_alignments=len(self.optics.references),
                      ground_age_s=round(st.sim_t-self.optics.road_view,3) if math.isfinite(self.optics.road_view) else None)
        self.counts[mode] += 1
        changed = self.state != mode or self.last_phase != phase
        save = raw is not None and self.last_photo != phase or changed
        if save and raw is not None and self.optics.established:
            self.last_photo = phase
        if changed:
            self.events.append({k:sample[k] for k in ("t","s","v","front","phase","state","status")})
        self.state, self.last_phase = mode, phase
        self.pending = sample, save
        return sample

    def step_with_camera(self, msg, st, dt, frames):
        offset = time.monotonic()-st.sim_t
        self.clock_floor = offset if self.clock_floor is None else min(offset,self.clock_floor+.0008*dt)
        self.frame_age = max(0.,offset-self.clock_floor)
        self.body = body = msg.main_vehicle
        if self._site is None:
            self._site = self._find_site(st, body)
            if self._site:
                self._downstream = self._receiving_lane(*self._site)
        lane = self._downstream
        if lane is None:
            out = self._wait(st,dt)
            out.note = f"{self.scene_number} wait_unassociated_geometry"
            return out
        stop_s, road_id = self._site
        mouth = lane.path.pts[0]
        x1,y1 = lane.path.point_at(min(4.,lane.path.length))
        yaw = math.atan2(y1-mouth[1],x1-mouth[0])
        c,s = math.cos(yaw), math.sin(yaw)
        mouth_s = self.path.project(*mouth)[0]
        if self.conflict_end is None:
            self.conflict_end = self._conflict_boundary(mouth_s,stop_s,yaw)
        front = stop_s-st.s-body.length/2
        self.signal_context = road_id, front
        light, mast = signal_mount(msg,lane,*mouth,yaw)
        phase = light.straight_state.name if light else "UNKNOWN"
        limit = read_speed_limit(msg)
        if limit is not None:
            self.limit = min(self.limit, limit)
        speed = self.limit
        receiving_speed = self._receiving_speed(speed)
        storage = body.length+1.5+.45*receiving_speed+receiving_speed**2/(2*1.4)
        raw = self.optics.observe(msg,st,frames,light,mast,mouth,lane.path.point_at(storage),(-s,c),body.width/2+.20)
        self.traffic.update(msg.obstacles, st.sim_t)
        obs = self.traffic.evaluate(msg,st,mouth,yaw,stop_s-mouth_s,lane.width,receiving_speed,mast,self.optics)
        if storage > lane.path.length:
            obs["status"] = "insufficient_lane_length"
        blocked = obs["status"] == "occupied"
        if blocked and self.queue is None and any(b["kind"] in ("CAR","BUS","TRUCK") for b in obs["blockers"]):
            self.queue = dict(t=st.sim_t, phase=phase, front=front, blockers=obs["blockers"])
        if phase == "GREEN" and blocked and abs(st.v)<.03 and self.initial_green_hold is None:
            self.initial_green_hold = dict(t=st.sim_t, front=front, observed_phase=phase)
        awaiting_image = self._awaiting_exit_image(st, front, phase, obs)
        if obs["status"] == "clear":
            self.certified_until_s = mouth_s + storage
            if self.clear_since is None:
                self.clear_since = st.sim_t
            if self.clear is None:
                self.clear = dict(t=st.sim_t, front=front, storage=obs["storage"], beyond=obs["observed_beyond"])
        elif not awaiting_image:
            self.clear_since = None
        if 0<=front<=3 and abs(st.v)<.025 and self.observed_stop is None:
            self.observed_stop = dict(t=st.sim_t,front=front,phase=phase)
        permitted = light is not None and self.optics.established and phase == "GREEN"
        valid_exit = (obs["status"] == "clear" and self.clear_since is not None
                      and st.sim_t-self.clear_since >= .30)
        crossing = front < 0.
        if crossing and self.cross is None:
            self.cross = dict(t=st.sim_t, front=front, phase=phase, exit=obs["status"],
                              certified_prior_command=self.cross_permitted)
        if self.cross is None:
            # Reserve time to enter the intersection, including the measured low-speed
            # driveline response. Regulations require a green entry; monitor every tick.
            entry_time = max(0., front) / max(.35,st.v) + (1.2 if st.v < .30 else .55)
            clear_time = self._crossing_time(st,self.conflict_end+body.length/2-st.s,speed,mouth_s)
            obs["time_to_clear_cross_lanes"] = round(clear_time,3)
            # Reserve the conflict-window budget before launch. Once committed,
            # reacquire entry permission and storage continuously. A revision
            # to the approximate departure ETA is not a new red light.
            required_time = entry_time if self.starting else max(entry_time,clear_time+.45)
            # The stopped red/green comparison identifies this physical assembly.
            # Its identity survives motion while the same mount and housings are visible.
            fresh = st.sim_t-self.optics.last_assembly <= .55
            can_launch = bool(self.observed_stop and permitted and valid_exit and (self.starting or self.frame_age<=.075) and
                              light.straight_remaining_time > required_time and (self.starting or fresh))
            if light is not None and phase == "GREEN":
                obs["green_gate"] = {"remaining_s": round(light.straight_remaining_time, 3),
                                     "required_s": round(required_time, 3), "allowed": can_launch,
                                     "phase_verified": permitted, "exit_verified": valid_exit,
                                     "motion_fresh": self.frame_age <= .075, "assembly_fresh": fresh}
            if can_launch:
                if not self.starting:
                    self.hold = None
                    self.ctrl.lon.reset()
                    self.launch = RollingStart()
                    self.last_green_release = st.sim_t
                    self.release = dict(t=st.sim_t, front=front, green_remaining=light.straight_remaining_time,
                                        storage=obs["storage"], visible_to=obs["observed_beyond"],
                                        optical=self.optics.proof.copy())
                self.starting = True
                mode = "restart"
            elif awaiting_image:
                mode = "await_exit_image"
            elif self.starting:
                self.starting = False
                self.last_green_release = None
                self.hold = None
                self.ctrl.lon.sync_to(st.v)
                mode = "stop_before_line"
            elif self.observed_stop:
                mode = "wait_clear_and_green"
            elif blocked and phase == "GREEN" and self.queue and front > 10 and (
                    self.state == "yield_to_exit_queue" or abs(st.v)<.025):
                mode = "yield_to_exit_queue"
            else:
                mode = "approach_line"
        else:
            mode = "cleared_intersection" if st.s-body.length/2 >= mouth_s else "cross_intersection"
        self.cross_permitted = permitted and valid_exit and self.starting
        gap = obs["hazard_gap"]
        if mode in ("restart","cross_intersection","cleared_intersection"):
            target = min(self._downstream_speed_cap(st.s, st.v, mouth_s, speed), self.ctrl.taper_speed(st.d_goal))
            # Keep room to brake for new or moving actors while crossing.
            if obs["status"] in ("occupied","occluded_or_unknown","misaligned","insufficient_lane_length"):
                target = 0.
            if self.certified_until_s is not None:
                reserve = self.certified_until_s-st.s-body.length/2-1.5-.45*st.v
                target = min(target,math.sqrt(2*1.4*max(0.,reserve)))
            if gap is not None:
                target = min(target, math.sqrt(2*1.4*max(0.,gap-1.2-.45*st.v)))
            if target <= .01:
                output = self._wait(st,dt)
                mode = "traffic_braking"
            else:
                self.ctrl.lon.v_cruise = speed
                output = TaskOutput(self._drive(st,dt,target),v_target=target)
            if st.s+body.length/2 >= self.navigation_end_s and st.s-body.length/2 >= mouth_s and self.completed is None:
                self.completed = dict(t=st.sim_t, remaining_to_subscene_point=st.d_goal,
                                      published_route_end_s=self.navigation_end_s, front_s=st.s+body.length/2)
        elif mode == "await_exit_image":
            brake = .022 if st.v > .14 else 0.
            steer = self.ctrl.pp.steering(self.path, st.s, st.v, st.yaw)
            output = TaskOutput(VehicleControl(gear=body.gear, brake=brake, steering=steer))
        elif mode in ("yield_to_exit_queue","wait_clear_and_green"):
            if mode == "yield_to_exit_queue" and body.gear == GearMode.DRIVE:
                # Retain the already engaged drive gear at the flat initial queue.
                # Meter a service hold by actual chassis motion during settling.
                output = TaskOutput(VehicleControl(gear=GearMode.DRIVE,brake=min(.07,.013+1.4*max(0.,st.s))))
            elif body.gear == GearMode.PARKING:
                output = TaskOutput(VehicleControl(gear=GearMode.PARKING))
            else:
                output = self._wait(st,dt)
        else:
            self.target_s = stop_s-body.length/2-self.front_stop_buffer_m
            if gap is not None:
                self.target_s = min(self.target_s,st.s+max(0.,gap-1.5))
            output = StopTask.step(self,msg,st,dt) if self.target_s > st.s and self.hold is None else self._wait(st,dt)
        self._record(st,frames,phase,light,obs,front,mode,raw)
        output.done = False
        output.note = f"{self.scene_number} {mode} phase={phase} verified={int(self.optics.established)} front={front:.2f} exit={obs['status']}"
        return output

    @property
    def acceptance(self):
        lawful_cross = (self.cross is not None and self.cross["certified_prior_command"]
                        and self.cross["phase"]=="GREEN" and self.cross["exit"]=="clear")
        evidence = dict(
            approach=self._site, lane=(self._downstream.road_id,self._downstream.lane_id) if self._downstream else None,
            queue=self.queue, green_queue_hold=self.initial_green_hold, stop=self.observed_stop, first_clear=self.clear,
            release=self.release, crossing=self.cross, goal=self.completed, phase_witness=self.optics.proof,
            states=dict(self.counts), transitions=self.events)
        return {"complete": self.completed is not None and lawful_cross,
                f"signal{self.scene_number}_release": evidence}
