"""Rolling occupancy of the straight crossing and its receiving storage, in route coordinates."""
from __future__ import annotations

import math
from dataclasses import dataclass

ACTORS = {"CAR", "PEDESTRIAN", "RIDER", "BICYCLE", "BUS", "TRUCK", "SPECIAL_VEHICLE",
          "MOTORCYCLE", "DYNAMIC"}
FIXTURES = {"STATIC", "ROAD_OBSTACLE", "TRAFFIC_SIGN", "SPEED_LIMIT_SIGN", "TRAFFIC_LIGHT",
            "BICYCLE_STATIC", "UNKNOWN"}


@dataclass
class Track:
    obj: object
    x: float
    y: float
    t: float
    vx: float
    vy: float
    age: float


def overlap_interval(pos, velocity, lo, hi, duration):
    if abs(velocity) < 1e-5:
        return (0., duration) if lo <= pos <= hi else None
    a, b = sorted(((lo-pos)/velocity, (hi-pos)/velocity))
    return (max(0., a), min(duration, b)) if max(0., a) <= min(duration, b) else None


def swept(x, y, vx, vy, xlo, xhi, half_w, duration):
    a = overlap_interval(x, vx, xlo, xhi, duration)
    b = overlap_interval(y, vy, -half_w, half_w, duration)
    return a is not None and b is not None and max(a[0], b[0]) <= min(a[1], b[1])


class ExitTraffic:
    def __init__(self):
        self.tracks = []

    def update(self, obstacles, t):
        """Use one-to-one positional associations. Different cars can share a published ID."""
        incoming = [o for o in obstacles if o.type.name in ACTORS]
        edges = []
        for j, o in enumerate(incoming):
            for i, tr in enumerate(self.tracks):
                dt = t-tr.t
                if tr.obj.type != o.type or not 0 < dt < .8:
                    continue
                distance = math.hypot(o.pos_x-tr.x-tr.vx*dt, o.pos_y-tr.y-tr.vy*dt)
                if distance < .5+18*dt:
                    edges.append((distance, j, i))
        pairs, used = {}, set()
        for _, j, i in sorted(edges):
            if j not in pairs and i not in used:
                pairs[j] = self.tracks[i]
                used.add(i)
        updated = []
        for j, o in enumerate(incoming):
            vx, vy, age = o.vel_x, o.vel_y, 0.
            if j in pairs:
                prev = pairs[j]
                dt = t-prev.t
                gain = 1-math.exp(-dt/.20)
                vx = prev.vx + gain*((o.pos_x-prev.x)/dt-prev.vx)
                vy = prev.vy + gain*((o.pos_y-prev.y)/dt-prev.vy)
                age = prev.age+dt
            updated.append(Track(o, o.pos_x, o.pos_y, t, vx, vy, age))
        self.tracks = updated + [tr for i,tr in enumerate(self.tracks) if i not in used and 0 <= t-tr.t < .8]

    def evaluate(self, msg, st, origin, yaw, line, lane_width, speed, mast, optics):
        car, c, s = msg.main_vehicle, math.cos(yaw), math.sin(yaw)
        def local(x, y):
            dx, dy = x-origin[0], y-origin[1]
            return dx*c+dy*s, -dx*s+dy*c
        host, host_e = local(st.x, st.y)
        # Whole stopped body, response during a controller update and comfortable braking.
        storage = car.length + 1.5 + .45*speed + speed**2/(2*1.4)
        horizon = max(1., (storage + car.length/2-host)/max(.5, speed) + 4.)
        width = lane_width/2
        if abs(host_e) + car.width/2 + .2 > width:
            return dict(status="misaligned", storage=storage, horizon=horizon, hazard_gap=None)
        blocks, obscured, unknown, beyond, gap = [], [], [], [], math.inf
        objects = [(tr.obj, tr) for tr in self.tracks]
        objects += [(o, None) for o in msg.obstacles if o.type.name in FIXTURES]
        for o, tr in objects:
            vals = (o.pos_x, o.pos_y, o.ori_z, o.length, o.width)
            if not all(math.isfinite(v) for v in vals) or min(o.length, o.width) <= 0:
                unknown.append(o.type.name)
                continue
            x, y = local(o.pos_x, o.pos_y)
            angle = -math.radians(o.ori_z)-yaw
            along = (abs(math.cos(angle))*o.length + abs(math.sin(angle))*o.width)/2
            across = (abs(math.sin(angle))*o.length + abs(math.cos(angle))*o.width)/2
            if o is mast and optics.arm_clear:
                # Camera established overhead underside; keep the physical roadside post.
                along = across = min(o.width, o.length)/2 + .15
            vx, vy = (0., 0.) if tr is None else (tr.vx*c+tr.vy*s, -tr.vx*s+tr.vy*c)
            pad = .5 if tr else .25
            if tr and tr.t < st.sim_t:
                x += vx*(st.sim_t-tr.t)
                y += vy*(st.sim_t-tr.t)
                pad += 2.*(st.sim_t-tr.t)
            if abs(y) <= across+car.width/2+pad and x+along > host-car.length/2:
                gap = min(gap, max(0., x-along-host-car.length/2-pad))
            lo = max(line, host-car.length/2)
            hit = swept(x, y, vx, vy, lo-along-pad, storage+along+pad, width+across+pad, horizon)
            if hit:
                name = o.type.name
                if tr is not None and (tr.t != st.sim_t or tr.age < .25):
                    unknown.append(name)
                blocks.append(dict(kind=name, x=round(x,2), y=round(y,2), vx=round(vx,2), vy=round(vy,2)))
            # Optical occlusion of the landing strip from the actual host viewpoint.
            if host+car.length/2 < x-along and x-along < storage:
                fraction = min(1., max(0., (x-host)/max(.1, storage-host)))
                if abs(y-host_e*(1-fraction)) <= across+(car.width/2+.2)*fraction:
                    obscured.append(o.type.name)
            if (tr and tr.t == st.sim_t and tr.age >= .25 and x-along > storage+1
                    and abs(y)+across <= width+.3):
                beyond.append(round(x-along,2))
        if blocks:
            status = "occupied"
        elif unknown or obscured:
            status = "occluded_or_unknown"
        elif not beyond or st.sim_t-optics.road_view > .55:
            status = "coverage_unverified"
        else:
            status = "clear"
        return dict(status=status, storage=round(storage,3), horizon=round(horizon,3),
                    hazard_gap=None if math.isinf(gap) else round(gap,3), blockers=blocks,
                    occluders=obscured, uncertain=unknown, observed_beyond=sorted(beyond))

