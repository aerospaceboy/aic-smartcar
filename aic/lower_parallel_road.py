"""Bind a parallel-parking approach across a short, one-sided bay entrance."""

import math

from .parking_maneuver import obstacle_shapes
from .parking_marking import ParkingMarkingAudit, _oriented_border
from .parking_parallel import ParallelRoad
from .parking_plan import VehicleFootprint, to_local
from .params import VEH_LEN


class BayEntranceRoad(ParallelRoad):
    def speed_before_parked_vehicles(self, msg, st, maneuver, upper):
        """Approach a row slowly enough to preserve its early service-brake margin."""
        pose = st.x, st.y, st.yaw
        objects = obstacle_shapes(msg, pose)
        if not objects:
            return upper
        car = msg.main_vehicle
        body = VehicleFootprint(car.length, car.width)
        station, _, _ = self.path.project(st.x, st.y)
        look = 1.5 + .8*abs(st.v) + st.v**2/(2*maneuver.braking_decel)
        room = math.inf
        for distance in (0., look / 2., look):
            s = min(station + distance, self.path.length)
            x, y = self.path.point_at(s)
            prev = self.path.point_at(max(0., s - .15))
            next_xy = self.path.point_at(min(self.path.length, s + .15))
            heading = math.atan2(next_xy[1] - prev[1], next_xy[0] - prev[0])
            reference = pose if not distance else (x, y, heading)
            clearance = min(body.aabb_overlap(to_local(reference, polygon)) for polygon in objects)
            room = min(room, clearance)
        acceleration = maneuver.braking_decel
        lag = acceleration*maneuver.feedback_delay_s
        return min(upper, math.sqrt(lag**2 + 2*acceleration*max(0.,room-1.50))-lag)

    def __init__(self, path, chain):
        ParkingMarkingAudit.__init__(self, path, chain)
        self.middle, self.right, self.solid = [], [], []
        narrowed = []
        for index, item in enumerate(chain):
            try:
                part = ParallelRoad(item.path, [item])
            except ValueError:
                if not 0 < index < len(chain)-1 or item.path.length > 1.5*VEH_LEN:
                    raise
                previous, following = chain[index-1].road, chain[index+1].road
                lane = item.lane
                borders = [edge for ln in item.road.lanes for edge in (ln.left_border, ln.right_border)]
                middle = [edge for edge in borders if edge.type.name == "MIDDLE_LINE"]
                if (previous.id not in item.road.predecessor_ids or following.id not in item.road.successor_ids
                        or str(lane.right_lane_id) != "-1" or lane.right_border.type.name != "DASH_LINE"
                        or len(middle) != 1 or any(edge.type.name not in {"DASH_LINE","MIDDLE_LINE"} for edge in borders)):
                    raise
                # The approach must stay inside the current lane's published dashed edge.
                # The parking bay only opens on the next fully bounded road.
                part = ParkingMarkingAudit(item.path, [item])
                part.middle = list(_oriented_border(middle[0], item.path))
                if not part.middle or not part.right:
                    raise
                narrowed.append({"road": item.road.id, "lane": lane.id, "length_m": round(item.path.length,3)})
            self.middle.extend(part.middle)
            self.right.extend(part.right)
            self.solid.extend(part.solid)
        self.left = self.middle
        self.evidence.update(constrained_bay_connectors=narrowed, middle_segments=len(self.middle),
                             solid_segments=len(self.solid))
