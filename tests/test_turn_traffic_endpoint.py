from types import SimpleNamespace as NS

import pytest

from aic.geometry import RoutePath
from aic.parking_plan import VehicleFootprint
from aic.ring08 import MeasuredRingTurn
from aic.ring08_geometry import traffic_station


def test_traffic_projection_extends_beyond_endpoint_in_the_tangent_frame():
    path = RoutePath([(0, 0), (20, 0), (20, 10)])
    def station(x,y):
        return traffic_station(x,y,path.project(x,y),path.length,path.point_at)[:2]
    assert station(20, 60) == pytest.approx((80,0))
    assert station(23, 60) == pytest.approx((80,-3))
    assert station(-4, 1) == pytest.approx((-4,1))
    assert station(20, 8) == pytest.approx((28,0))


def test_distant_car_does_not_stop_ego_but_final_lane_still_protected():
    task = MeasuredRingTurn.__new__(MeasuredRingTurn)
    task.path = RoutePath([(0,0),(54,0)])
    task.speed_limit = 16.67
    ego = NS(x=47.5,y=0,yaw=0,s=47.5,v=2.4)
    def speed_cap(x,y,vx=0):
        obstacle = NS(type=NS(name="CAR"),pos_x=x,pos_y=y,length=4.0,width=1.8,ori_z=0,vel_x=vx,vel_y=0)
        return task.traffic(NS(obstacles=[obstacle]),ego,VehicleFootprint(4.814,2.18))[0]
    assert speed_cap(102.5,0) > 2.4
    assert speed_cap(53.8,0) == 0
    assert speed_cap(60,0,-3.0) == 0
