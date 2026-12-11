"""Vertical parking speed planning for continuous roads with close boundaries."""

import json
import math

import numpy as np
from metacar import GearMode

from .park23_space import AXLE_OFFSET, Leg, ParkingPathNotFound, approach, plan
from .park23_trial import SweptParking23, physical_objects


class _ReverseEntrySpace:
    def __init__(self, space, *, lead_clearance=.20):
        self.space = space
        self.lead_clearance = lead_clearance
        self.checked = 0

    def terminal(self):
        return self.space.terminal()

    def certificate(self, leg):
        self.checked += 1
        if self.checked > 96:
            raise ValueError("No wider insertion in the bounded parking search")
        proof = self.space.certificate(leg)
        minimum = .26 if leg.gear < 0 else self.lead_clearance
        return proof if proof and min(proof) >= minimum else None


class ContinuousSweptParking(SweptParking23):
    """Retain the scene-23 path, live sweeps and hold, and brake before narrow bends."""

    @staticmethod
    def _split_lead_in(start, stage):
        dx, dy = stage[0] - start[0], stage[1] - start[1]
        # Correct the initial heading on the first quarter of the lead-in.
        middle = (start[0] + .25 * dx, start[1] + .25 * dy, math.atan2(dy, dx))
        first, second = approach(start, middle), approach(middle, stage)
        if first is None or second is None:
            return None
        return Leg.sampled(1, np.vstack((first.samples[:-1], second.samples)))

    def _plan(self, start):
        try:
            original = super()._plan(start)
        except ParkingPathNotFound:
            original = None
        if original is not None and min(original[1]["certificates"][0]) >= .20:
            return original
        try:
            recovered = plan(_ReverseEntrySpace(self.space, lead_clearance=.26), start, lead_in=self._split_lead_in)
        except ValueError:
            if original is None:
                raise
            return original
        recovered[1]["split_lead_recovery"] = True
        return recovered

    def prepare(self, msg, st, body, objects):
        if not super().prepare(msg, st, body, objects):
            return False
        changed_entry = self._give_reverse_braking_room(st, objects)
        self._give_approach_braking_room(body)
        if changed_entry:
            record = {
                "columns": ["arc_length", "rear_x", "rear_y", "yaw", "curvature"],
                "design": self.acceptance["plan"],
                "legs": [{"gear": leg.gear,
                          "samples": np.column_stack((leg.station, leg.samples)).tolist()} for leg in self.legs],
            }
            (self.archive / "park23-plan.json").write_text(json.dumps(record), encoding="utf8")
        self.speed_profiles = []
        for leg in self.legs:
            pts = leg.samples
            centers = np.column_stack((pts[:,0] + AXLE_OFFSET*np.cos(pts[:,2]),
                                       pts[:,1] + AXLE_OFFSET*np.sin(pts[:,2]), pts[:,2]))
            road, neighbors = self.space.clearances(centers, objects)
            # Budget path sampling, steering lag and tracking error in addition
            # to the exact real-time clearance thresholds of the base maneuver.
            room = np.maximum(0., np.minimum(road-.073, neighbors-.105) - .095)
            curvature = np.abs(pts[:,3])
            corner = math.hypot(AXLE_OFFSET + body.length/2, body.width/2)
            # Possible lateral corner motion if steering relaxes to zero during braking.
            travel = np.sqrt(corner*corner + 2.*room/np.maximum(.012,curvature)) - corner
            bound = np.sqrt((.22*1.65)**2 + 3.30*travel) - .22*1.65
            limit = np.minimum(2.65 if leg.gear>0 else .77, bound)
            # A bend just ahead must cap the current demand while there is still room to decelerate.
            energy = np.minimum.accumulate((limit**2 + 1.70*leg.station)[::-1])[::-1] - 1.70*leg.station
            self.speed_profiles.append(np.sqrt(np.maximum(0.,energy)))
        self.acceptance["minimum_curve_speeds_mps"] = [round(float(p.min()),3) for p in self.speed_profiles]
        self.acceptance["protective_speed_frames"] = 0
        self.preview_at = -math.inf
        self.preview_leg = None
        return True

    def _give_reverse_braking_room(self, st, objects):
        original = self.acceptance["plan"]
        if len(self.legs) != 2 or self.legs[-1].gear >= 0 or min(original["certificates"][-1]) >= .26:
            return False
        try:
            legs, design = plan(_ReverseEntrySpace(self.space), (st.x, st.y, st.yaw))
        except ValueError:
            return False
        if legs[-1].gear >= 0:
            return False
        entry = legs[-1].samples
        centers = np.column_stack((entry[:, 0] + AXLE_OFFSET * np.cos(entry[:, 2]),
                                   entry[:, 1] + AXLE_OFFSET * np.sin(entry[:, 2]), entry[:, 2]))
        # Include the existing .24 m/s allowance for a pending torque command.
        sampled = np.unique(np.r_[np.arange(0, len(entry), 2), len(entry) - 1])
        for i in sampled:
            curve = entry[i, 3]
            angle = abs(curve) / .262 if abs(curve) <= .157 else .6 + (abs(curve) - .157) / .36
            feedback = -math.copysign(min(.98, angle), curve)
            road, neighbor = self.stop_corridor(centers[i], .48, -1, curve, feedback, objects)
            if road < .135 or neighbor < .17:
                return False
        road, neighbors = self.space.clearances(centers, objects)
        self.legs = legs
        self.entry_clearance = np.minimum(road - .073, neighbors - .105)
        design["original_entry_certificate_m"] = original["certificates"][-1]
        self.acceptance.update(plan=design, checked_lengths_m=[leg.length for leg in legs])
        return True

    def _give_approach_braking_room(self, body):
        """Keep the certified staging pose but allow extra stopping room on the lead-in."""
        if len(self.legs) != 2 or self.legs[0].gear < 0 or self.legs[1].gear > 0:
            return
        design = self.acceptance["plan"]
        original = design["certificates"][0]
        if min(original) >= .45:
            return
        lead = self.legs[0]
        points = lead.samples
        u = lead.station/lead.length
        blend = (4.*u*(1.-u))**3
        nx, ny = -np.sin(points[:,2]), np.cos(points[:,2])
        best, certificate = lead, original
        for peak in (.35,.55,.75,.88):
            shape = blend * np.exp(-((u-peak)/.30)**2)
            for fraction in (-.62,-.41,-.21,.21,.41,.62):
                shift = fraction*body.width*shape
                x, y = points[:,0]+nx*shift, points[:,1]+ny*shift
                station = np.r_[0.,np.cumsum(np.hypot(np.diff(x),np.diff(y)))]
                dx, dy = (np.gradient(coord,station,edge_order=2) for coord in (x,y))
                yaw = np.unwrap(np.arctan2(dy,dx))
                curvature = np.gradient(yaw,station,edge_order=2)
                if np.max(abs(curvature)) > .245:
                    continue
                other = Leg.sampled(1, np.column_stack((x,y,yaw,curvature)))
                proof = self.space.certificate(other)
                if proof and min(proof) > min(certificate):
                    best, certificate = other, proof
        if min(certificate) < min(original)+.06:
            return
        self.legs[0] = best
        design["original_lead_certificate_m"] = list(original)
        design["certificates"][0] = certificate
        self.acceptance["checked_lengths_m"][0] = best.length
        path = self.archive/"park23-plan.json"
        archive = json.loads(path.read_bytes())
        archive["legs"][0]["samples"] = np.column_stack((best.station,best.samples)).tolist()
        archive["design"] = design
        path.write_text(json.dumps(archive),encoding="utf8")

    def _stopping_preview(self, leg, st, car, objects, cap):
        samples = leg.samples
        first = self.last_index
        station = leg.station[first]
        horizon = .65 + .32*abs(st.v) + st.v*st.v/3.2
        indices = np.minimum(len(samples)-1,np.searchsorted(leg.station,station+horizon*np.array([0.,.5,1.])))
        for index in np.unique(indices):
            x,y,heading,curvature = samples[index]
            pose = x+AXLE_OFFSET*math.cos(heading), y+AXLE_OFFSET*math.sin(heading), heading
            # Reserve enough speed for a pending drive command before service
            # braking takes effect. Run the same swept check used by the live stop.
            for pace in (cap,min(cap,.80),min(cap,.50),min(cap,.28),0.):
                road,obstacle = self.stop_corridor(pose,pace+.24,leg.gear,curvature,car.steering,objects)
                if road >= .135 and obstacle >= .17:
                    cap = pace
                    break
            else:
                return 0.
        return cap

    def step(self, msg, st, dt):
        out = super().step(msg, st, dt)
        if self.state!="drive" or self.fail_reason or not self.legs:
            return out
        leg = self.legs[self.leg]
        gear = GearMode.DRIVE if leg.gear>0 else GearMode.REVERSE
        if msg.main_vehicle.gear!=gear or out.vc.gear!=gear:
            return out
        s = leg.station[self.last_index]
        # Include the pending command and the vehicle's service-braking travel.
        look = min(leg.length, s + .75 + .24*abs(st.v) + st.v*st.v/4.)
        end = np.searchsorted(leg.station,look,side="right")
        cap = float(self.speed_profiles[self.leg][self.last_index:max(end,self.last_index+1)].min())
        if self.preview_leg != self.leg or st.sim_t - self.preview_at >= .12:
            self.preview_cap = self._stopping_preview(leg,st,msg.main_vehicle,physical_objects(msg),cap)
            self.preview_at, self.preview_leg = st.sim_t, self.leg
        cap = min(cap,self.preview_cap)
        speed = abs(st.v) + .18*max(0.,leg.gear*st.a)
        if cap <= .001 or speed>cap+.025:
            self.pedal = out.vc.throttle = 0.
            out.vc.brake = max(out.vc.brake, min(.073, .009+.045*(speed-cap)))
            if cap <= .001:
                out.vc.brake = max(.055,out.vc.brake)
            out.v_target = cap
            self.acceptance["protective_speed_frames"] += 1
        return out
