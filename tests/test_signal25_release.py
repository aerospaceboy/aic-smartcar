from types import SimpleNamespace as Obj

from metacar import ObstacleType

from aic.signal25_camera import signal_mount
from aic.signal25_exit import ExitTraffic, swept


def car(x, y=0.):
    return Obj(id=1,type=ObstacleType.CAR,pos_x=x,pos_y=y,length=4.,width=1.7,ori_z=0.,vel_x=0.,vel_y=0.)


def test_receiving_storage_requires_a_view_and_positive_range_even_when_empty():
    traffic = ExitTraffic()
    car_body = Obj(length=4.8,width=2.18)
    st = Obj(x=-44.,y=0.,sim_t=1.)
    msg = Obj(main_vehicle=car_body,obstacles=[])
    opt = Obj(arm_clear=False,road_view=1.)
    def observe(objs):
        msg.obstacles = objs
        for t in (.2,.4,.6,.8,1.):
            traffic.update(objs,t)
        return traffic.evaluate(msg,st,(0.,0.),0.,-40.,3.75,3.7,None,opt)
    assert observe([])["status"] == "coverage_unverified"
    assert observe([car(7.),car(40.)])["status"] == "occupied"
    traffic.tracks.clear()
    assert observe([car(40.)])["status"] == "clear"
    opt.road_view = -10.
    assert observe([car(40.)])["status"] == "coverage_unverified"


def test_outgoing_green_alone_cannot_identify_head_and_cross_traffic_sweep_is_continuous():
    lamp = Obj(road_id="exit",position=Obj(x=.1,y=-4.),straight_state=Obj(name="GREEN"))
    msg = Obj(traffic_light_groups=[Obj(traffic_lights=[lamp])],obstacles=[])
    assert signal_mount(msg,Obj(road_id="exit",width=3.75),0,0,0) == (None,None)
    assert swept(-15.,8.,0.,-3.,-40.,10.,2.,8.)
    assert not swept(-15.,8.,0.,3.,-40.,10.,2.,8.)

