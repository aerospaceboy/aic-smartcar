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


def test_confirmed_mount_compares_the_same_pixels_when_the_green_housing_splits(monkeypatch):
    import numpy as np
    from aic import signal25_camera as vision

    cam = Obj(id="front",image_width=640,image_height=480,fov=60.,position=Obj(x=1.67,y=0,z=1.91),
              orientation=Obj(ori_x=0,ori_y=0,ori_z=0),intrinsic_matrix=[554.,0,320.,0,415.,240.,0,0,1])
    msg = Obj(sensor=Obj(ego_rgb_cams=[cam]),main_vehicle=Obj(height=1.91))
    light = Obj(id="lamp",road_id="out",position=Obj(x=43,y=-4),straight_state=Obj(name="RED"),
                left_state=Obj(name="RED"),right_state=Obj(name="RED"))
    mast = Obj(pos_x=43.,pos_y=-4.,length=10.6,width=.42)
    xs,y,h = [320,326,336],211,9
    monkeypatch.setattr(vision,"read_heads",lambda *args:
                        (xs,y,h,np.zeros((3,2))) if light.straight_state.name=="RED" else None)
    witness = vision.HeadWitness()
    for frame in range(15):
        light.straight_state.name = "RED" if frame < 8 else "GREEN"
        im = np.full((480,640,3),180,dtype=np.uint8)
        for x in (320,336):
            im[y:y+h,x-1:x+2] = np.arange(h,dtype=np.uint8)[:,None,None]*9+44
        im[y:y+2,325:328] = 75 if frame < 8 else 56
        im[y+6:y+8,325:328] = 58 if frame < 8 else 82
        st = Obj(x=0.,y=0.,yaw=0.,v=0.,sim_t=frame*.2)
        witness.observe(msg,st,[Obj(id="front",frame=im)],light,mast,(43.,0.),(55.,0.),(0.,1.),1.3)
        if frame < 9:
            assert not witness.established
    assert witness.established
    assert witness.proof["phase"] == "GREEN"



def test_straight_crossing_recovers_a_single_pixel_registration_error(monkeypatch):
    import numpy as np
    from aic import signal25_camera as vision
    from aic.signal18_release import Junction18Witness, StraightCrossingWitness

    cam = Obj(id="front", image_width=640, image_height=480, fov=66.009,
              position=Obj(x=1.67, y=0, z=1.91), orientation=Obj(ori_x=0, ori_y=0, ori_z=0),
              intrinsic_matrix=[492., 0, 320., 0, 369.5041, 240., 0, 0, 1])
    msg = Obj(sensor=Obj(ego_rgb_cams=[cam]), main_vehicle=Obj(height=1.91))
    light = Obj(id="lamp", road_id="out", position=Obj(x=43, y=-4),
                straight_state=Obj(name="RED"), left_state=Obj(name="RED"), right_state=Obj(name="RED"))
    mast = Obj(pos_x=43., pos_y=-4., length=10.6, width=.42)
    xs, y, h = (320, 325, 337), 210, 10
    monkeypatch.setattr(vision, "read_heads", lambda *args: (xs, y, h, None))
    before, after, adjacent_only = Junction18Witness(), StraightCrossingWitness(), StraightCrossingWitness()

    for index in range(35):
        red = index < 18
        light.straight_state.name = "RED" if red else "GREEN"
        raw = np.full((480, 640, 3), 180, dtype=np.uint8)
        for x in (xs[0], xs[2]):
            raw[y:y+h, x-1:x+3] = np.arange(h, dtype=np.uint8)[:, None, None] * 9 + 44
        if red:
            raw[y:y+2, 319:323] += 4
        raw[y:y+2, 324:328] = 73
        raw[y+7:y+9, 324:328] = 58
        center = raw.copy()
        center[y:y+2, 325:328] = 80 if red else 73
        center[y+7:y+9, 325:328] = 58 if red else 82
        st = Obj(x=0., y=0., yaw=0., v=0., sim_t=index * .1)
        for witness, frame in ((before, center), (after, center), (adjacent_only, raw)):
            witness.observe(msg, st, [Obj(id="front", frame=frame)], light, mast,
                            (43., 0.), (55., 0.), (0., 1.), 1.3)
            if red:
                assert not witness.established

    assert not before.established
    assert not adjacent_only.established
    assert after.established
    assert after.proof["phase"] == "GREEN"
    assert after.proof["assembly_centers_px"] == xs
    assert after.proof["centers_px"] == (321, 326, 338)
