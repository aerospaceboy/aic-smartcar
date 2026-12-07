from types import SimpleNamespace as NS

from aic.continuous_turn_policy import LaneChangeTurn
from aic.geometry import RoutePath
from aic.parking_plan import VehicleFootprint


def test_target_lane_admission_holds_for_a_closing_rear_vehicle():
    turn = LaneChangeTurn.__new__(LaneChangeTurn)
    turn.path = RoutePath([(0,0),(5,0.8),(13,3.75),(40,3.75)])
    turn.speed_limit = 16.67
    turn.profile = NS(arcs=[])
    turn.source_lane = ("road","source",3.75,RoutePath([(-20,0),(100,0)]))
    turn.destination = ("road","receiving",3.75,RoutePath([(-20,3.75),(100,3.75)]))
    turn.entry_s = turn.complete_s = None
    turn.start_body_covered = turn.change_verified = False
    ego = NS(x=0,y=0,yaw=0,s=0,v=1)
    size = VehicleFootprint(4.814,2.18)

    def admission(rear_x, rear_v):
        car = NS(type=NS(name="CAR"),pos_x=rear_x,pos_y=3.75,length=4.0,width=1.8,
                 ori_z=0,vel_x=rear_v,vel_y=0)
        return turn.traffic(NS(obstacles=[car]),ego,size)[0]

    assert admission(-13,1.0)>0
    assert not turn.waiting_for_rear
    assert admission(-9,4.0)==0
    assert turn.waiting_for_rear
