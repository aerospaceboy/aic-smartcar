"""Cover the one-frame landing-strip image interruption observed in version 6."""
from types import SimpleNamespace as Obj

from aic.signal18_release import SignalRelease18Task


def test_exit_image_hold_requires_fresh_traffic_and_room_before_line():
    task = SignalRelease18Task.__new__(SignalRelease18Task)
    task.starting = True
    task.clear_since = 5.0
    task.frame_age = .02
    task.optics = Obj(established=True, road_view=9.44)
    st = Obj(sim_t=10.0, v=.139)
    observation = dict(status="coverage_unverified", observed_beyond=[18.64])
    assert task._awaiting_exit_image(st, 1.427, "GREEN", observation)
    assert not task._awaiting_exit_image(st, .74, "GREEN", observation)
    assert not task._awaiting_exit_image(st, 1.427, "RED", observation)
    assert not task._awaiting_exit_image(st, 1.427, "GREEN", dict(observation, observed_beyond=[]))
    assert not task._awaiting_exit_image(st, 1.427, "GREEN", dict(observation, status="occupied"))
    assert not task._awaiting_exit_image(Obj(sim_t=10.18, v=.139), 1.427, "GREEN", observation)
