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


def test_replan_at_measured_return_pose_preserves_heading_and_rear_gap():
    # Public SDK pose at the first service-braking veto in real trial 141726.
    import math
    task = TwoRegimePass14.__new__(TwoRegimePass14)
    task.guard = NS(body=VehicleFootprint(), legal_footprint=lambda st: True)
    task.origin, task.fx, task.fy = (0.,0.),1.,0.
    task.edges, task.road_end, task.yaw = (-1.5,6.),247.93,0.
    task.home, task.left, task.finish, task.finish_e = .375,4.125,80.,0.
    task.graph, task.home_lane = NS(lanes={2:{"width":3.75}}),2
    s,e,v = 66.457,3.294,7.639
    st = VehicleState(s,e,-math.radians(6.41),96.41,v,-2.5,s,e,80-s,11.472)
    lead = RoadObject(1,1,-2.787,0.,3.,0.,2.,.905,True,4.)
    old = LateralPath(62.944,16.356,3.56,0.)
    stop = .33*v+v*v/5.+.55
    assert task._sweep(old,st,s,e,[lead],v-.65,old.length,map_check=False,reserve=.35)
    path = task._return_path(st,s,e,[lead],lead)
    assert path is not None
    assert abs(path.at(s)[1]-st.yaw)<1e-6
    assert abs(path.at(80.)[0]-task.home)<.55
    assert task._sweep(path,st,s,e,[lead],v,stop,map_check=True,braking=True) is None
    assert task._return_path(st,s,e,[RoadObject(2,2,3.,1.8,0.,0.,2.,1.,True,4.)],lead) is None


def test_second_clutch_surge_while_rolling_is_damped():
    task = TwoRegimePass14.__new__(TwoRegimePass14)
    task.launch_release, task.release_time, task.launch_pedal = True,.57,.0093
    task.torque_rising, task.damping_until, task.previous_launch_a = True,1.92,1.366
    # Live frame preceding the 5.401 m/s² acceleration in run 144423.
    st = VehicleState(0.,0.,0.,0.,1.678,2.761,0.,0.,78.,2.107)
    thr,brake = task._launch(st,NS(throttle=.009),1/30)
    assert thr==0. and 0.<brake<=.065
