from types import SimpleNamespace as Data

import numpy as np

from aic.l4_follow_survey import L4_SETTLEMENT_RESEARCH, _junction_for_mode
from aic.l4_junction_release import _ContinuousExitTraffic
from aic.signal18_release import SignalRelease18Task, StraightCrossingWitness


def test_full_settlement_uses_a_crossing_controller_at_the_junction():
    junction = _junction_for_mode(L4_SETTLEMENT_RESEARCH)
    assert junction.front_stop_buffer_m == 1.0
    assert hasattr(junction, "receive_camera")


def test_scene18_reuses_uniform_lamp_registration_in_the_same_assembly():
    assert SignalRelease18Task.witness_type is StraightCrossingWitness
    assert StraightCrossingWitness()._lamp_centers((24, 30, 36)) == ((24, 30, 36), (25, 31, 37), (23, 29, 35))


def test_adjacent_sdk_depth_track_requires_an_observed_camera_shape():
    traffic = _ContinuousExitTraffic()
    optics = StraightCrossingWitness()
    car = Data(width=1.8, height=1.5)
    track = Data(x=78., y=3.7, obj=car)
    camera = Data(id=0, image_height=480, image_width=640, fov=66.009,
                  position=Data(x=1.67, y=0., z=1.91),
                  orientation=Data(ori_x=0., ori_y=0., ori_z=0.),
                  intrinsic_matrix=[369.5, 0., 320., 0., 369.5, 240.])
    msg = Data(sensor=Data(ego_rgb_cams=[camera]))
    st = Data(x=0., y=0., yaw=0.)
    image = np.full((480, 640, 3), 190, dtype=np.uint8)
    traffic.frames = [Data(id=0, frame=image)]
    assert traffic._visible_vehicle(msg, st, optics, track) is None
    image[245:249, 300:306] = 40
    assert traffic._visible_vehicle(msg, st, optics, track)["camera_id"] == 0
