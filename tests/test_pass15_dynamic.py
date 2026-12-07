from types import SimpleNamespace as NS

from aic.controller import VehicleState
from aic.overtake15_trial import DynamicPass15
from aic.overtake_task import RoadObject
from aic.parking_plan import VehicleFootprint


def test_full_route_accounts_for_all_three_same_id_vehicles_and_static_markings():
    task=DynamicPass15.__new__(DynamicPass15)
    body=VehicleFootprint()
    task.guard=NS(body=body,line_car=body)
    task.edges,task.road_end,task.yaw=(-1.87,8.63),250.,0.
    task.home,task.centers,task.finish=-.12,[-.12,3.38,6.88],148.
    task._pass_seen,task.phase,task.upper_confirmed=False,"home",False
    st=VehicleState(0.,0.,0.,0.,.5,1.,0.,0.,148.,.8)
    traffic=[RoadObject(-344300,i,gap,lat,speed,0.,2.,.905,True,4.)
             for i,gap,lat,speed in ((1,31.,-.02,3.),(2,34.,3.5,2.),(3,65.,7.,3.))]
    fast=task.make_route(st,0.,0.,2,traffic[0],10.6,22.)
    assert task.assess(fast,st,0.,0.,traffic[:2],traffic[0]) is None
    assert task.assess(fast,st,0.,0.,traffic,traffic[0])=="track_3"
    slower=task.make_route(st,0.,0.,2,traffic[0],6.8,14.)
    assert task.assess(slower,st,0.,0.,traffic,traffic[0]) is None
    task.lines=[((0.,-1.87),(150.,-1.87))]
    assert task.static_clear(slower,st,0.,0.)
    task.lines.append(((55.,-3.),(55.,8.)))
    assert not task.static_clear(slower,st,0.,0.)
