"""Scene 25 training candidate. Only public SDK inputs can authorize motion across the line."""
from __future__ import annotations

import json
import math
from collections import Counter

import cv2
from metacar import GearMode, VehicleControl

from .signal25_camera import HeadWitness, signal_mount
from .signal25_exit import ExitTraffic
from .signal25_start import RollingStart
from .signal_wait_25 import FRONT_STOP_BUFFER_M, SignalWait25Task
from .tasks import StopTask, TaskOutput, read_speed_limit


class SignalRelease25Task(SignalWait25Task):
    title = "25 绿灯禁行 · 直行灯视觉复核和出口储车核验"

    def __init__(self, path, goal, sp, *, static, out):
        super().__init__(path, goal, sp, static=static)
        self.optics = HeadWitness()
        self.traffic = ExitTraffic()
        self.directory = out / "signal25_release"
        self.directory.mkdir()
        self.timeline = self.directory / "decisions.jsonl"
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

    def _drive(self, st, dt, v_target):
        if not self.launch.ready and v_target >= max(.35,st.v):
            thr, brk = self.launch.step(st,self.body,dt)
            if self.launch.ready:
                self.ctrl.lon._launched = True
                self.ctrl.lon.sync_to(st.v)
                self.ctrl.lon.thr = min(thr,self.body.throttle)
            return VehicleControl(gear=GearMode.DRIVE, throttle=thr, brake=brk,
                                  steering=self.ctrl.pp.steering(self.path,st.s,st.v,st.yaw))
        return super()._drive(st,dt,v_target)

    def _record(self, st, frame, phase, light, exit_info, front, mode, raw):
        sample = dict(t=round(st.sim_t,3), s=round(st.s,3), v=round(st.v,3), front=round(front,3),
                      phase=phase, light_id=light.id if light else None, state=mode, **exit_info,
                      verified=self.optics.established,
                      ground_age_s=round(st.sim_t-self.optics.road_view,3) if math.isfinite(self.optics.road_view) else None)
        self.counts[mode] += 1
        changed = self.state != mode or self.last_phase != phase
        save = raw is not None and self.last_photo != phase or changed
        if save:
            if raw is None:
                raw = next((f.frame for f in frame if f.frame is not None and f.frame.shape[:2] == (480,640)), None)
            if raw is not None:
                name = f"view-{st.sim_t:.3f}.png"
                ok, data = cv2.imencode(".png", raw)
                if ok:
                    (self.directory/name).write_bytes(data.tobytes())
                    sample["image"] = name
                    if self.optics.established:
                        self.last_photo = phase
        if changed:
            self.events.append({k:sample[k] for k in ("t","s","v","front","phase","state","status")})
        self.state, self.last_phase = mode, phase
        with self.timeline.open("a",encoding="utf-8") as out:
            out.write(json.dumps(sample, allow_nan=False) + "\n")
        return sample

    def step_with_camera(self, msg, st, dt, frames):
        self.body = body = msg.main_vehicle
        if self._site is None:
            self._site = self._find_site(st, body)
            if self._site:
                self._downstream = self._receiving_lane(*self._site)
        lane = self._downstream
        if lane is None:
            out = self._wait(st,dt)
            out.note = "25 wait_unassociated_geometry"
            return out
        stop_s, road_id = self._site
        mouth = lane.path.pts[0]
        x1,y1 = lane.path.point_at(min(4.,lane.path.length))
        yaw = math.atan2(y1-mouth[1],x1-mouth[0])
        c,s = math.cos(yaw), math.sin(yaw)
        mouth_s = self.path.project(*mouth)[0]
        front = stop_s-st.s-body.length/2
        self.signal_context = road_id, front
        light, mast = signal_mount(msg,lane,*mouth,yaw)
        phase = light.straight_state.name if light else "UNKNOWN"
        limit = read_speed_limit(msg)
        if limit is not None:
            self.limit = min(self.limit, limit)
        speed = self.limit
        storage = body.length+1.5+.45*speed+speed**2/(2*1.4)
        raw = self.optics.observe(msg,st,frames,light,mast,mouth,lane.path.point_at(storage),(-s,c),body.width/2+.20)
        self.traffic.update(msg.obstacles, st.sim_t)
        obs = self.traffic.evaluate(msg,st,mouth,yaw,stop_s-mouth_s,lane.width,speed,mast,self.optics)
        if storage > lane.path.length:
            obs["status"] = "insufficient_lane_length"
        blocked = obs["status"] == "occupied"
        if blocked and self.queue is None and any(b["kind"] in ("CAR","BUS","TRUCK") for b in obs["blockers"]):
            self.queue = dict(t=st.sim_t, phase=phase, front=front, blockers=obs["blockers"])
        if phase == "GREEN" and blocked and abs(st.v)<.03 and self.initial_green_hold is None:
            self.initial_green_hold = dict(t=st.sim_t, front=front, observed_phase=phase)
        if obs["status"] == "clear":
            if self.clear_since is None:
                self.clear_since = st.sim_t
            if self.clear is None:
                self.clear = dict(t=st.sim_t, front=front, storage=obs["storage"], beyond=obs["observed_beyond"])
        else:
            self.clear_since = None
        if 0<=front<=3 and abs(st.v)<.025 and self.observed_stop is None:
            self.observed_stop = dict(t=st.sim_t,front=front,phase=phase)
        permitted = light is not None and self.optics.established and phase == "GREEN"
        valid_exit = self.clear_since is not None and st.sim_t-self.clear_since >= .30
        crossing = front < 0.
        if crossing and self.cross is None:
            self.cross = dict(t=st.sim_t, front=front, phase=phase, exit=obs["status"],
                              certified_prior_command=self.cross_permitted)
        if self.cross is None:
            # Reserve time to enter the intersection, including the measured low-speed
            # driveline response. Regulations require a green entry; monitor every tick.
            entry_time = max(0., front) / max(.35,st.v) + (1.2 if st.v < .30 else .55)
            # The stopped red/green comparison identifies this physical assembly.
            # Its identity survives motion while the same mount and housings are visible.
            fresh = st.sim_t-self.optics.last_assembly <= .55
            can_launch = bool(self.observed_stop and permitted and valid_exit and
                              light.straight_remaining_time > entry_time and (self.starting or fresh))
            if can_launch:
                if not self.starting:
                    self.hold = None
                    self.ctrl.lon.reset()
                    self.launch = RollingStart()
                    self.release = dict(t=st.sim_t, front=front, green_remaining=light.straight_remaining_time,
                                        storage=obs["storage"], visible_to=obs["observed_beyond"],
                                        optical=self.optics.proof.copy())
                self.starting = True
                mode = "restart"
            elif self.starting:
                self.starting = False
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
            target = min(speed,self.ctrl.taper_speed(st.d_goal))
            # Keep room to brake for new or moving actors while crossing.
            if blocked:
                target = 0.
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
        elif mode in ("yield_to_exit_queue","wait_clear_and_green"):
            if body.gear == GearMode.PARKING or (mode == "yield_to_exit_queue" and st.s < .03 and abs(st.v) <= .18):
                output = TaskOutput(VehicleControl(gear=GearMode.PARKING))
            else:
                output = self._wait(st,dt)
        else:
            self.target_s = stop_s-body.length/2-FRONT_STOP_BUFFER_M
            if gap is not None:
                self.target_s = min(self.target_s,st.s+max(0.,gap-1.5))
            output = StopTask.step(self,msg,st,dt) if self.target_s > st.s and self.hold is None else self._wait(st,dt)
        self._record(st,frames,phase,light,obs,front,mode,raw)
        output.done = False
        output.note = f"25 {mode} phase={phase} verified={int(self.optics.established)} front={front:.2f} exit={obs['status']}"
        return output

    @property
    def acceptance(self):
        return dict(complete=self.completed is not None, signal25_release=dict(
            approach=self._site, lane=(self._downstream.road_id,self._downstream.lane_id) if self._downstream else None,
            queue=self.queue, green_queue_hold=self.initial_green_hold, stop=self.observed_stop, first_clear=self.clear,
            release=self.release, crossing=self.cross, goal=self.completed, phase_witness=self.optics.proof,
            states=dict(self.counts), transitions=self.events))

