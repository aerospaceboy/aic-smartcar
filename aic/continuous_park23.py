"""Vertical parking speed planning for continuous roads with close boundaries."""

import math

import numpy as np
from metacar import GearMode

from .park23_space import AXLE_OFFSET
from .park23_trial import SweptParking23, physical_objects


class ContinuousSweptParking(SweptParking23):
    """Retain the scene-23 path, live sweeps and hold, and brake before narrow bends."""

    def prepare(self, msg, st, body, objects):
        if not super().prepare(msg, st, body, objects):
            return False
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
