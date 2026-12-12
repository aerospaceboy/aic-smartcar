"""A continuous-road turn across a straight, publicly connected unsigned junction."""

from dataclasses import replace
import math

from metacar import GearMode, VehicleControl
import numpy as np

from .continuous import _angle_difference, _slice
from .geometry import RoutePath
from .l4_axle_geometry import AxleCenterPath
from .l4_forward_envelope import ForwardEnvelope, NON_SOLID
from .l4_road_profile import LinkedRoadEnvelope, L4RoadProfileDrive, _repair_references
from .l4_turn_profile import L4TurnProfile
from .path_tools import PathTools
from .tasks import TaskOutput


class UnsignedJunctionEnvelope(LinkedRoadEnvelope):
    def __init__(self, static, body, path, state, *, mapped_entry_overlap=False):
        super().__init__(static, body, path, state, alignment_overlap=True)
        self.crossings = []
        roads = {r.id: r for r in static.roads}
        widths = {(road, lane): half for road, lane, half, _, _ in self.lanes}
        stations = np.linspace(0.,path.length, math.ceil(path.length/.25)+1)
        poses = [self.route_pose(path,state,s) for s in stations]
        lanes = [self.lane_at(p) for p in poses]
        valid = np.array([lane is not None for lane in lanes])
        begins = np.flatnonzero(~valid & np.r_[True,valid[:-1]])
        ends = np.flatnonzero(~valid & np.r_[valid[1:],True])
        for first,last in zip(begins,ends):
            if first == 0 or last+1 >= len(lanes) or not 34 < stations[last]-stations[first] < 12*body.length:
                continue
            source, target = lanes[first-1], lanes[last+1]
            a,b = roads[source[0]], roads[target[0]]
            if b.id not in a.successor_ids or a.id not in b.predecessor_ids:
                continue
            arms = set(a.successor_ids) | set(b.predecessor_ids)
            if (min(len(a.successor_ids), len(b.predecessor_ids)) < 3 or any(r not in roads
                    or getattr(getattr(roads[r],"traffic_sign_type",None),"name",None) != "NO_SIGN"
                    or roads[r].stop_line for r in arms)):
                continue
            entry,exit_pose = poses[first-1],poses[last+1]
            yaw = math.atan2(exit_pose.y-entry.y,exit_pose.x-entry.x)
            samples = poses[first-1:last+2]
            width = min(widths[source], widths[target])
            def within_straight_corridor(pose):
                angle = _angle_difference(pose.yaw, yaw)
                offset = abs(-(pose.x-entry.x)*math.sin(yaw)+(pose.y-entry.y)*math.cos(yaw))
                extent = .5*(body.width*abs(math.cos(angle)) + body.length*abs(math.sin(angle)))
                return (abs(angle) < math.radians(9.) and offset <= .45 and offset+extent+.20 <= width
                        and self._clear_lines(pose, self.line_car))
            if not all(within_straight_corridor(pose) for pose in samples):
                continue
            lo,hi = stations[first-1],stations[last+1]
            link = RoutePath(_slice(path,lo,hi))
            xy = np.array(link.pts)
            bounds = xy[:,0].min(),xy[:,0].max(),xy[:,1].min(),xy[:,1].max()
            self.connections.append((link,width,bounds,source,target))
            start = first - 1
            if mapped_entry_overlap:
                # Keep the strict interior projection at the unsigned link.
                # Supply a short overlap from the proved incoming lane.
                while (start > 0 and lanes[start - 1] == source
                       and lo - stations[start - 1] <= body.length / 2.
                       and self._clear_lines(poses[start - 1], self.line_car)):
                    start -= 1
            if start == first - 1:
                self.link_coverage.append((link,width,bounds,link.length/2,source,target))
            else:
                coverage = RoutePath(_slice(path, stations[start], hi))
                xy = np.array(coverage.pts)
                coverage_bounds = (xy[:, 0].min(), xy[:, 0].max(), xy[:, 1].min(), xy[:, 1].max())
                split = coverage.project(*link.point_at(link.length / 2.))[0]
                self.link_coverage.append((coverage, width, coverage_bounds, split, source, target))
            self.crossings.append((entry.x,entry.y,yaw,link.length,width))


def centered_receiving_lane(static, body, route, state):
    """Gradually join the public reference from the centre of its receiving lane."""
    guard = ForwardEnvelope(static, body)
    origin = guard.route_pose(route, state, 0.)
    lane = guard.lane_at(origin)
    if lane is None:
        return route
    path = next(ref for road, name, _, ref, _ in guard.lanes if (road, name) == lane)
    adjusted = []
    for i, (x, y) in enumerate(route.pts):
        forward = route.cum[i]
        if forward >= 3.5 * body.length:
            adjusted.extend(route.pts[i:])
            break
        station, lateral, heading = path.project(x, y)
        if abs(lateral) > .9 or abs(_angle_difference(heading, origin.yaw)) > math.radians(8.):
            return route
        cx, cy = path.point_at(station)
        weight = .5 + .5 * math.cos(math.pi * forward / (3.5 * body.length))
        adjusted.append((x + weight*(cx-x), y + weight*(cy-y)))
    return RoutePath(adjusted)


def _use_curved_ring_braking(profile, state, params):
    axle = AxleCenterPath(profile.path.pts)
    repaired = _repair_references(axle, state, profile.guard)
    fitted = AxleCenterPath([repaired.point_at(s * repaired.length / profile.station[-1]) for s in profile.station])
    if profile.guard.audit_route(fitted, state) is not None:
        return
    profile.path = fitted
    profile.station = profile.cumulative = np.asarray(fitted.cum)
    profile.end = fitted.length
    profile.geometry = PathTools(fitted, params.smooth_window)
    profile.straight_ceiling = 14.5
    ring_params = replace(params, a_lat_max=2.3)

    def curve_ceiling(curvature):
        return np.select([curvature <= .006, curvature <= .025, curvature <= .042],
                         [14.5, 12., 9.5], default=7.4)

    profile.speed = profile._speed_envelope(
        ring_params, [4.8] * len(profile.station), state, straight_ceiling=profile.straight_ceiling,
        high_speed_route=True, gentle_ceiling=12., high_speed_lateral_accel=ring_params.a_lat_max,
        curvature_speed_ceiling=curve_ceiling)
    profile.evidence.update(curved_ring_braking=True, comfort_lateral_cap_mps2=ring_params.a_lat_max,
                            planned_length_m=round(fitted.length, 3), straight_speed_ceiling_mps=profile.straight_ceiling,
                            planned_speed_ceiling_mps=round(float(max(profile.speed)), 3))


def unsigned_profile(static,body,route,state,params, *, curved_ring_braking=False):
    guard = UnsignedJunctionEnvelope(static,body,route,state,mapped_entry_overlap=curved_ring_braking)
    if not guard.crossings:
        raise ValueError("No straight connection across an unsigned junction")
    adjusted = _repair_references(route,state,guard)
    guard = UnsignedJunctionEnvelope(static,body,adjusted,state,mapped_entry_overlap=curved_ring_braking)
    if not guard.crossings:
        raise ValueError("Adjusted path no longer follows an unsigned junction")
    profile = L4TurnProfile((0,adjusted,0.,adjusted.length),state,guard,params,lambda _:4.8,
                            straight_ceiling=9.,high_speed_route=True)
    first_bad = guard.audit_route(profile.path,state)
    if first_bad is not None:
        raise ValueError(f"Unsigned turn body clearance failed at {first_bad:.2f} m")
    if curved_ring_braking:
        _use_curved_ring_braking(profile, state, params)
    for x,y,_,length,_ in guard.crossings:
        station = profile.path.project(x,y)[0]
        # Limit approach and traversal speed before calculating the time budget.
        distances = np.maximum(0., station - 5. - profile.station)
        cap = np.sqrt(3.3**2 + 2. * 1.2 * distances)
        if profile.evidence.get("curved_ring_braking"):
            # Retain the approach speed until the full vehicle has entered
            # and aligned in the audited straight connector. The live yield
            # window and stopping envelope still apply throughout the crossing.
            aligned_at = station + 1.5 * body.length
            travel = np.maximum(0., profile.station - aligned_at)
            traversal = np.minimum(4.8, np.sqrt(3.3**2 + 2. * 1.10 * travel))
            cap = np.where(profile.station >= aligned_at, traversal, cap)
        profile.speed = np.where(profile.station < station + length + body.length,
                                 np.minimum(profile.speed, cap), profile.speed)
    profile.evidence.update(unsigned_crossings=guard.crossings,
                            planned_time_s=round(profile.travel_time(profile.cumulative,profile.speed),3))
    return profile


class UnsignedJunctionDrive(L4RoadProfileDrive):
    clear_since = None

    def step(self,msg,st,dt):
        crossing_released = False
        for x,y,yaw,length,width in self.profile.guard.crossings:
            c,s = math.cos(yaw), math.sin(yaw)
            dx,dy = st.x-x,st.y-y
            along = dx*c+dy*s
            if not (-22. < along < length+3.) or abs(-s*dx+c*dy) > width:
                continue
            clear = True
            horizon = max(3.,(length-along+5.)/3.3)
            for obj in msg.obstacles:
                if obj.type in NON_SOLID:
                    continue
                if (not all(map(math.isfinite,(obj.pos_x,obj.pos_y,obj.vel_x,obj.vel_y,obj.width,obj.length)))
                        or min(obj.width,obj.length) <= 0 or math.hypot(obj.vel_x,obj.vel_y)>42.):
                    clear = False
                    break
                dx,dy = obj.pos_x-x,obj.pos_y-y
                f,l = c*dx+s*dy,-s*dx+c*dy
                vf,vl = c*obj.vel_x+s*obj.vel_y,-s*obj.vel_x+c*obj.vel_y
                radius = .5*math.hypot(obj.length,obj.width)+.65
                if (max(f,f+vf*horizon)+radius > max(-5.,along-3.) and min(f,f+vf*horizon)-radius < length+4.
                        and min(l,l+vl*horizon)-radius <= width and max(l,l+vl*horizon)+radius >= -width):
                    clear = False
                    break
            if not clear:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = st.sim_t
            if along > -10.-st.v**2/3.:
                if self.clear_since is None or st.sim_t-self.clear_since < 1.:
                    gear = msg.main_vehicle.gear if abs(st.v)>.055 else GearMode.PARKING
                    brake = self._yield_brake(msg, st, along, clear)
                    return TaskOutput(VehicleControl(gear=gear, brake=brake),
                                      note="Yield for observed traffic at an unsigned junction")
                crossing_released = True
        if crossing_released:
            return self._drive_after_yield(msg, st, dt)
        return super().step(msg,st,dt)

    def _yield_brake(self, msg, st, along, clear):
        return .10

    def _drive_after_yield(self, msg, st, dt):
        return super().step(msg,st,dt)
