from types import SimpleNamespace as NS

from aic.controller import VehicleState
from aic.overtake14_trial import LateralPath, TwoRegimePass14, safe_following_room
from aic.overtake_task import RoadObject
from aic.parking_plan import VehicleFootprint


def test_return_sweep_checks_moving_bodies_and_road_edges():
    task = TwoRegimePass14.__new__(TwoRegimePass14)
    task.guard = NS(body=VehicleFootprint())
    task.edges,task.road_end,task.yaw = (-1.9,5.65),100.,0.
    st = VehicleState(55.,3.75,0.,0.,8.,0.,55.,3.75,25.,10.)
    path = LateralPath(55.,22.,3.75,0.)
    lead = RoadObject(1,1,8.,0.,3.,0.,2.4,1.,True,4.8)
    assert task._sweep(path,st,55.,3.75,[lead],8.,22.,map_check=False)=="dynamic_following_distance"
    assert task._sweep(path,st,55.,3.75,[],8.,22.,map_check=False) is None
    assert task._sweep(LateralPath(55.,18.,3.75,6.),st,55.,3.75,[],8.,18.,map_check=False)=="published_lane_extent"


def test_following_room_and_spline_endpoints():
    assert safe_following_room(8.,3.) > safe_following_room(3.,8.) >= 1.5
    path = LateralPath(4.,18.,.2,3.8)
    assert path.at(4.)==(.2,0.) and path.at(22.)==(3.8,0.)
