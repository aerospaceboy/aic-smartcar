"""Opt-in continuous tracking on the four public, unsignalized turning scenarios."""
import json
import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d, maximum_filter1d

from .ring08 import MeasuredRingTurn, RingDeparture
from .ring08_geometry import traffic_station


def safe_corner_arcs(path, station, points, markings):
    """Round non-drivable route vertices within an unsignalized junction's published markings."""
    from .params import VEH_LEN, VEH_W

    raw = np.asarray(path.pts)
    edges = np.diff(raw, axis=0)
    bearings = np.unwrap(np.arctan2(edges[:,1],edges[:,0]))
    bends = np.flatnonzero(np.abs(np.diff(bearings)) > 0.85) + 1
    selections = []
    for vertex in bends:
        center = path.cum[vertex]
        best = None
        for span in (5.5, 6.0, 6.5, 7.0):
            if center-span < 0.5 or center+span > path.length-0.5:
                continue
            using = (station >= center-span) & (station <= center+span)
            t = ((station[using]-(center-span))/(2*span))[:,None]
            start = np.asarray(path.point_at(center-span))
            end = np.asarray(path.point_at(center+span))
            first = np.asarray(path.point_at(center-span+0.5))-start
            last = end-np.asarray(path.point_at(center+span-0.5))
            first /= np.linalg.norm(first)
            last /= np.linalg.norm(last)
            angle = math.acos(float(np.clip(first@last, -1.0, 1.0)))
            if not 0.85 < angle < 2.1:
                continue
            handle = (4/3)*span*math.tan(angle/4)/math.tan(angle/2)
            p1, p2 = start + first*handle, end - last*handle
            arc = (1-t)**3*start + 3*(1-t)**2*t*p1 + 3*(1-t)*t*t*p2 + t**3*end
            delta = np.gradient(arc, axis=0)
            heading = np.unwrap(np.arctan2(delta[:,1],delta[:,0]))
            step = np.linalg.norm(delta, axis=1)
            curvature = np.max(np.abs(np.gradient(heading)/step))
            if curvature > 0.19:
                continue
            margins = np.array([min(markings.at(*xy,yaw+bias,VEH_LEN,VEH_W) for bias in (-0.11,0.0,0.11))
                                for xy, yaw in zip(arc,heading)])
            # Cover translation and yaw between adjacent poses with the footprint-radius bound.
            reserve = np.min(np.minimum(margins[1:],margins[:-1]) - 0.5*(
                np.linalg.norm(np.diff(arc,axis=0),axis=1) + math.hypot(VEH_LEN,VEH_W)/2*np.abs(np.diff(heading))))
            if reserve >= 0.18 and (best is None or reserve > best[0]):
                best = reserve, span, using, arc, curvature
        if best is not None:
            reserve, span, using, arc, curvature = best
            points[using] = arc
            selections.append(dict(station_m=center,half_span_m=span,clearance_lower_m=reserve,curvature_max=curvature))
    return selections

class TurnGuide:
    """Index both steering and the braking-feasible speed envelope by route arc length."""

    def __init__(self, path, tools, params, junction_markings=None):
        self.station = np.linspace(0, path.length, max(3, math.ceil(path.length / 0.25) + 1))
        spacing = self.station[1]
        raw = np.array([path.point_at(s) for s in self.station])
        self.arcs = safe_corner_arcs(path, self.station, raw, junction_markings) if junction_markings is not None else []
        # Extend with the endpoint tangents so the filter preserves both endpoints on straights.
        pads = np.arange(12, 0, -1)[:, None]
        ext = np.vstack([raw[0] - pads * (raw[1] - raw[0]), raw, raw[-1] + pads[::-1] * (raw[-1] - raw[-2])])
        move = gaussian_filter1d(ext, 0.68 / spacing, axis=0, mode="nearest")[12:-12] - raw
        move *= np.minimum(1.0, 0.08 / np.maximum(np.linalg.norm(move, axis=1), 1e-9))[:, None]
        move[[0, -1]] = 0.0
        self.positions = raw + move
        self.tracking_s = None
        self.line = CubicSpline(self.station, raw + move, axis=0, bc_type="natural")
        # Bearing change across a body-length chord rejects spikes at SDK polyline joins.
        station = self.station
        d = 2.5
        left = self.line(np.maximum(0.0, station - d))
        right = self.line(np.minimum(path.length, station + d))
        middle = self.line(station)
        one, two = middle - left, right - middle
        cross = one[:, 0] * two[:, 1] - one[:, 1] * two[:, 0]
        denom = np.linalg.norm(one, axis=1) * np.linalg.norm(two, axis=1) * np.linalg.norm(right-left, axis=1)
        self.kappa = np.divide(2 * cross, denom, out=np.zeros_like(cross), where=denom > 1e-6)
        self.kappa[0], self.kappa[-1] = self.kappa[1], self.kappa[-2]
        stress = maximum_filter1d(np.abs(self.kappa), size=max(3, round(3.0 / spacing)), mode="nearest")
        # Compare both local and short-ahead geometry before smoothing speed recovery.
        short = np.array([abs(tools.curvature_at(s, 4.0)) for s in station])
        for arc in self.arcs:
            inside = np.abs(station - arc["station_m"]) <= arc["half_span_m"]
            short[inside] = stress[inside]
        stress = np.maximum(stress, 0.72 * short)
        self.low_ratio = params.v_cruise < 5.0
        lateral_budget = params.a_lat_max
        if self.low_ratio:
            # The lower ratio reacts more sharply to steering, especially after a reversal.
            # Widen the horizon before a tight bend so the vehicle can settle on entry.
            stress = maximum_filter1d(stress, size=max(3, round(6.0 / spacing)), mode="nearest")
            severity = np.clip((stress - 0.075) / 0.075, 0.0, 1.0)
            lateral_budget = params.a_lat_max * (1.0 - 0.44 * severity)
        self.cap = np.minimum(min(params.v_cruise, 6.8), np.sqrt(lateral_budget / np.maximum(stress, 1e-5)))
        self.cap[-1] = min(self.cap[-1], params.v_end)
        for i in range(len(self.cap) - 2, -1, -1):
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i + 1] ** 2 + 2 * 0.92 * spacing))
        for i in range(1, len(self.cap)):
            self.cap[i] = min(self.cap[i], math.sqrt(self.cap[i - 1] ** 2 + 2 * 0.74 * spacing))
        # From lag-aligned yaw and distance, measured curvature per unit steering is
        # 0.20–0.25 /m in the lower ratio. The previous gain of nine over-corrected.
        self.gain = min(4.7, params.k_steer) if self.low_ratio else params.k_steer
        self.prev_steer = self.rate = 0.0

    def project_pose(self, x, y, raw_s):
        first = max(0, int(np.searchsorted(self.station, raw_s - 10))-1)
        last = min(len(self.station)-1, int(np.searchsorted(self.station, raw_s + 10))+1)
        points = self.positions[first:last+1]
        edges = np.diff(points,axis=0)
        xy = np.array([x,y])
        frac = np.clip(np.einsum("ij,ij->i",xy-points[:-1],edges)/np.maximum(1e-9,np.sum(edges**2,axis=1)),0,1)
        residual = xy - (points[:-1]+frac[:,None]*edges)
        idx = np.argmin(np.sum(residual**2,axis=1))
        tangent = math.atan2(edges[idx,1],edges[idx,0])
        pos = self.station[first+idx] + frac[idx]*(self.station[first+idx+1]-self.station[first+idx])
        return float(pos), float(residual[idx]@[-math.sin(tangent),math.cos(tangent)]), tangent

    def target(self, s, speed):
        if self.tracking_s is not None:
            s = self.tracking_s
        return float(np.interp(s + max(0.0, speed) * 0.26, self.station, self.cap))

    def steering(self, path, tools, s, v, yaw, dt, x, y):
        if self.tracking_s is not None:
            s = self.tracking_s
        near_k = abs(np.interp(s + 1.5, self.station, self.kappa))
        look = max(1.6, min(4.3, 1.65 + 0.26 * max(0, v), 0.55 / max(near_k, 0.01)))
        if self.low_ratio:
            look = max(2.1, min(3.75, 2.0 + 0.34 * max(0, v), 0.52 / max(near_k, 0.01)))
        tx, ty = self.line(min(self.station[-1], s + look))
        dx, dy = tx - x, ty - y
        chord_squared = dx * dx + dy * dy
        k = 2 * (-math.sin(yaw) * dx + math.cos(yaw) * dy) / max(0.02, chord_squared)
        wanted = float(np.clip(-self.gain * k, -1.0, 1.0))
        dt = min(0.065, max(0.001, dt))
        rate_target = float(np.clip((wanted - self.prev_steer) / 0.085, -1.8, 1.8))
        if self.low_ratio:
            # Decelerate the steering motor in time to reach the target without swinging past it.
            stop_rate = math.sqrt(2 * 8.0 * abs(wanted - self.prev_steer))
            rate_target = float(np.clip(rate_target, -stop_rate, stop_rate))
        self.rate += float(np.clip(rate_target - self.rate, -9.0 * dt, 9.0 * dt))
        self.prev_steer = float(np.clip(self.prev_steer + self.rate * dt, -1.0, 1.0))
        return self.prev_steer


class CurvePower:
    """Signed pedal with anti-windup, jerk-limited acceleration demand and a coasting interval."""

    def __init__(self):
        self.coast_bias = 0.0
        self.accel = None
        self.integral = self.pedal = 0.0

    def track(self, st, car, target, steer, dt, upper):
        dt = min(0.060, dt)
        error = target - st.v
        if self.accel is None:
            self.accel = float(np.clip(st.a, -1.1, 1.1))
        self.integral = float(np.clip(self.integral + error * dt, -0.8, 0.8))
        demand = float(np.clip(1.05 * error + 0.20 * self.integral, -1.25, 1.35))
        self.accel += float(np.clip(demand - self.accel, -1.8 * dt, 1.8 * dt))
        if upper:
            coast = -0.30 + 0.03 * st.v - 1.5 * abs(steer)
            pedal = (self.accel - coast) / (44.5 if self.accel >= coast else 46.9)
            accel_cap, brake_cap = 0.053, 0.058
        else:
            coast = -0.16 - 2.4 * abs(steer)
            # Fit drag from public acceleration and applied actuator feedback. Slow bias
            # adaptation absorbs per-vehicle differences without chasing frame derivatives.
            residual = st.a - (coast + 171.0 * car.throttle - 36.0 * car.brake)
            self.coast_bias += (1.0 - math.exp(-dt / 1.15)) * (float(np.clip(residual, -1.8, 1.2)) - self.coast_bias)
            effective = self.accel - coast - self.coast_bias
            pedal = effective / (171.0 if effective >= 0.0 else 36.0)
            accel_cap, brake_cap = 0.023, 0.058
        if -0.007 < pedal < 0.0015:
            pedal = 0.0
        pedal = float(np.clip(pedal, -brake_cap, accel_cap))
        self.pedal += float(np.clip(pedal - self.pedal, -0.105 * dt, 0.090 * dt))
        return max(0.0, self.pedal), max(0.0, -self.pedal)


class ContinuousTurn(MeasuredRingTurn):
    def __init__(self, path, goal, sp, *, static, directory, junction):
        super().__init__(path, goal, sp, static=static, directory=directory)
        self.profile = self.pp2 = TurnGuide(path, self.tools, sp, self.markings if junction else None)
        self.curve_power = CurvePower()
        f = directory / "geometry.json"
        geometry = json.loads(f.read_bytes())
        geometry.update(station_m=self.profile.station.tolist(), speed_cap_mps=self.profile.cap.tolist(),
                        signed_curvature_per_m=self.profile.kappa.tolist(), guide_xy=self.profile.positions.tolist(),
                        checked_corner_arcs=self.profile.arcs)
        f.write_text(json.dumps(geometry), encoding="utf8")

    def step(self, msg, st, dt):
        if self.profile.arcs:
            self.profile.tracking_s = self.profile.project_pose(st.x, st.y, st.s)[0]
        return super().step(msg,st,dt)

    def traffic_projections(self, x, y, own_progress):
        raw, lateral, tangent = self.path.project(x,y)
        projection = traffic_station(x, y, (raw,lateral,tangent), self.path.length, self.path.point_at)
        yield (*projection, own_progress)
        if self.profile.arcs:
            rounded = traffic_station(x, y, self.profile.project_pose(x,y,raw),
                                      self.profile.station[-1], self.profile.line)
            yield (*rounded, self.profile.tracking_s)

    def longitudinal(self, st, car, dt, target, steer, frame_age):
        # All overriding stops, including insufficient clearance, remain authoritative.
        if target <= 0.05 or frame_age > 0.095:
            self.curve_power = CurvePower()
            return super().longitudinal(st, car, dt, target, steer, frame_age)
        if st.v > target + 1.0 and self.power.regime != "gear2":
            self.curve_power = CurvePower()
            return 0.0, min(0.20, 0.035 + (st.v - target) * 0.026)
        if not self.start.ready and self.sp.v_cruise < 5.0 and st.v >= max(0.15, target * 0.81):
            self.start.ready = True
            self.curve_power.pedal = car.throttle - car.brake
        if self.start.ready and (self.sp.v_cruise < 5.0 or self.upper_confirmed):
            return self.curve_power.track(st, car, target, steer, dt, self.upper_confirmed)
        return super().longitudinal(st, car, dt, target, steer, frame_age)


class LaneChangeTurn(ContinuousTurn):
    """Track the public lane-change route and check destination lane occupancy before entry."""

    def __init__(self,path,goal,sp,*,static,directory):
        super().__init__(path,goal,sp,static=static,directory=directory,junction=False)
        from .geometry import RoutePath

        lanes = [(road.id,lane.id,float(lane.width),RoutePath.from_route(lane.path_points))
                 for road in static.roads for lane in road.lanes if len(lane.path_points)>=2 and lane.width>2.3]
        start_xy, end_xy = self.path.point_at(0.0), (goal.x,goal.y)
        self.source_lane = self.nearest_lane(lanes,start_xy)
        self.destination = self.nearest_lane(lanes,end_xy)
        self.entry_s = self.complete_s = None
        self.start_body_covered = False
        self.waiting_for_rear = False
        self.turn_direction = 0
        if self.source_lane and self.destination and self.source_lane[:2] != self.destination[:2]:
            start_path = self.source_lane[3]
            for station in np.linspace(0,self.path.length,max(3,round(self.path.length*2))):
                x,y = self.path.point_at(station)
                _,error,_ = start_path.project(x,y)
                if abs(error)>0.42:
                    self.turn_direction = 1 if error>0 else -1
                    break
        self.change_verified = False
        self.last_destination_inside = False

    def step(self,msg,st,dt):
        from dataclasses import replace
        from .lane_change_geometry import fit_lane_connector
        from .parking_plan import VehicleFootprint
        from .path_tools import PathTools

        if not hasattr(self,"connector_evidence"):
            self.connector_evidence = None
            suitable = self.source_lane and self.destination and self.source_lane[:2] != self.destination[:2]
            if suitable:
                body = VehicleFootprint(msg.main_vehicle.length,msg.main_vehicle.width)
                candidate = fit_lane_connector(st,self.goal,self.source_lane,self.destination,body,
                                               msg.obstacles,self.markings)
                if candidate is not None:
                    self.path,self.connector_evidence = candidate
                    self.tools = PathTools(self.path,smooth_window=self.sp.smooth_window)
                    self.profile = self.pp2 = TurnGuide(self.path,self.tools,self.sp)
                    file = self.directory/"geometry.json"
                    observed = json.loads(file.read_bytes())
                    observed.update(checked_lane_connector=self.connector_evidence, lane_connector_xy=self.path.pts)
                    file.write_text(json.dumps(observed),encoding="utf8")
        if self.connector_evidence is not None:
            station,error,_ = self.path.project(st.x,st.y)
            st = replace(st,s=station,e=error)
        return super().step(msg,st,dt)

    @staticmethod
    def nearest_lane(lanes,xy):
        best, distance = None,math.inf
        for lane in lanes:
            center = lane[3]
            s,_,_ = center.project(*xy)
            gap = math.dist(xy,center.point_at(s))
            if gap<distance and gap < lane[2]/2:
                best,distance = lane,gap
        return best

    @staticmethod
    def inside_lane(lane, corners, inset=0.0):
        if not lane:
            return False
        _,_,width,center = lane
        for x,y in corners:
            s,_,_ = center.project(x,y)
            if math.dist((x,y),center.point_at(s)) > width/2-inset:
                return False
        return True

    def traffic(self, msg, st, body):
        cap,gap,participants=super().traffic(msg,st,body)
        self.waiting_for_rear = False
        if not self.destination or not self.source_lane or self.source_lane[:2]==self.destination[:2]:
            return cap,gap,participants
        corners = body.corners(st.x,st.y,st.yaw)
        in_source = self.inside_lane(self.source_lane,corners)
        self.last_destination_inside = self.inside_lane(self.destination,corners,0.025)
        self.start_body_covered = self.start_body_covered or (in_source and self.entry_s is None)
        if self.start_body_covered and not in_source and self.entry_s is None:
            self.entry_s = st.s
        if self.last_destination_inside and self.entry_s is not None and self.complete_s is None:
            self.complete_s = st.s
            self.change_verified = True

        self.indicate = False
        ahead = self.path.point_at(st.s + 3.5 + 2.2*max(0.0,st.v))
        outside_ahead = abs(self.source_lane[3].project(*ahead)[1])>0.40
        if (outside_ahead or self.entry_s is not None) and self.complete_s is None:
            self.indicate = True
        if not in_source or not outside_ahead:
            return cap,gap,participants
        _,_,width,reference = self.destination
        progress,_,_ = reference.project(st.x,st.y)
        for kind,x,y,length,item_width,yaw,vx,vy in participants:
            if kind not in {"CAR","TRUCK","BUS","MOTORCYCLE","BICYCLE","PEDESTRIAN"}:
                continue
            for duration in (0.0,0.7,1.4,2.1):
                ahead_s,offset,tangent = reference.project(x+vx*duration,y+vy*duration)
                ahead_s,offset,_ = traffic_station(x+vx*duration,y+vy*duration,(ahead_s,offset,tangent),
                                                    reference.length,reference.point_at)
                rear_gap = progress + max(0.0,st.v)*duration-ahead_s
                if (abs(offset)<=width/2+item_width/2 and 0<=rear_gap<body.length/2+length/2+3.0):
                    self.waiting_for_rear = True
                    return min(cap,0.0),gap,participants
        return cap,gap,participants

    def commands(self,msg,st,dt,target,frame_age):
        command=super().commands(msg,st,dt,target,frame_age)
        if getattr(self,"indicate",False):
            command.vc.left_blinker_on = self.turn_direction>0
            command.vc.right_blinker_on = self.turn_direction<0
        return command

    def finish_evidence(self):
        result=super().finish_evidence()
        result.update(start_lane_id=self.source_lane[:2] if self.source_lane else None,
                      destination_lane_id=self.destination[:2] if self.destination else None,
                      start_whole_body_in_lane=self.start_body_covered,entry_s_m=self.entry_s,
                      complete_s_m=self.complete_s,whole_body_destination_at_end=self.last_destination_inside,
                      lane_change_verified=self.change_verified,connector=self.connector_evidence)
        return result


class ObservedTurn(MeasuredRingTurn):
    """Record comparable full-rate geometry without changing the selected A-control packet."""

    def commands(self, msg, st, dt, target, frame_age):
        return self.delegate.step(msg, st, dt)


def supervised_turn(scene, task_key, policy, path, goal, sp, static, directory, delegate, *, lane11_damping=False,
                    uturn_progressive_start=False):
    allowed = {"rightangleturn", "uxingwan", "lianxuzhuanwan", "huanxingzhuanwan", "dingzilukoutongxing",
               "cheliangbiandao", "huandaoshirushichu", "chelianghuiru"}
    if scene != task_key or scene not in allowed or policy not in {"continuous", "baseline"}:
        raise ValueError("Unsupported turning comparison")
    if policy == "continuous":
        if scene == "uxingwan":
            from .uturn06 import EdgeClearUTurn06

            selected = EdgeClearUTurn06(path, goal, sp, static=static, directory=directory,
                                        progressive_start=uturn_progressive_start)
        elif scene == "cheliangbiandao":
            selected = LaneChangeTurn(path,goal,sp,static=static,directory=directory)
            if lane11_damping:
                selected.start = RingDeparture(damping_speed_mps=2.35)
        elif scene == "chelianghuiru":
            from .merge26 import SafeMerge26

            selected = SafeMerge26(path, goal, sp, static=static, directory=directory)
        else:
            selected = ContinuousTurn(path,goal,sp,static=static,directory=directory,
                                      junction=scene == "dingzilukoutongxing")
        selected.key, selected.title = scene, delegate.title
        return selected
    if scene == "huanxingzhuanwan":
        return MeasuredRingTurn(path, goal, sp, static=static, directory=directory)
    observed = ObservedTurn(path, goal, sp, static=static, directory=directory)
    observed.key, observed.title = scene, delegate.title
    observed.delegate = delegate
    return observed
