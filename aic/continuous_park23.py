"""Vertical parking speed planning for continuous roads with close boundaries."""

import math

import numpy as np
from metacar import GearMode

from .park23_space import AXLE_OFFSET, Leg, approach, axle_pose, plan
from .park23_trial import SweptParking23


class ContinuousSweptParking(SweptParking23):
    """Retain the scene-23 path, live sweeps and hold, and brake before narrow bends."""

    def __init__(self, geometry, goal, directory, *, approach_route=None):
        super().__init__(geometry, goal, directory)
        self.approach_route = approach_route

    def plan_maneuver(self, pose):
        try:
            return super().plan_maneuver(pose)
        except ValueError as error:
            if self.approach_route is None or str(error) != "no swept-safe approach and insertion in either direction":
                raise
        return plan(self.space, pose, forward_approach=self._mapped_approach)

    def _mapped_approach(self, rear, stage):
        path = self.approach_route
        center = (rear[0] + AXLE_OFFSET * math.cos(rear[2]), rear[1] + AXLE_OFFSET * math.sin(rear[2]))
        station = path.project(*center)[0]
        for body_lengths in (1., 1.5, 2.5):
            sample = station + body_lengths * self.space.body.length
            if sample + .3 >= path.length:
                break
            before, after = path.point_at(sample - .3), path.point_at(sample + .3)
            heading = math.atan2(after[1] - before[1], after[0] - before[0])
            junction = axle_pose((*path.point_at(sample), heading))
            align = approach(rear, junction)
            tail = approach(junction, stage)
            if align is not None and tail is not None:
                joined = Leg.sampled(1, np.vstack((align.samples, tail.samples[1:])))
                if self.space.certificate(joined) is not None:
                    return joined
        return None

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
        return True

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
        speed = abs(st.v) + .18*max(0.,leg.gear*st.a)
        if speed>cap+.025:
            self.pedal = out.vc.throttle = 0.
            out.vc.brake = max(out.vc.brake, min(.073, .009+.045*(speed-cap)))
            out.v_target = cap
            self.acceptance["protective_speed_frames"] += 1
        return out
