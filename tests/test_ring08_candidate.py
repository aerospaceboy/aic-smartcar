"""Geometry regressions for a full-body ring turn under a braking-aware speed cap."""
from types import SimpleNamespace

import numpy as np
import pytest

from aic.geometry import RoutePath
from aic.path_tools import PathTools
from aic.ring08_geometry import MarkingClearance, RingSpeedProfile


def test_clearance_accounts_for_a_crossing_between_the_corners():
    lines = MarkingClearance([[-8, 2, 8, 2], [3, -4, 3, 4]])
    assert lines.at(0, 0, 0, 4, 2) == pytest.approx(1)
    assert lines.at(1.1, 0, 0, 4, 2) == 0


def test_speed_plan_brakes_before_a_bend_and_arrival():
    path = RoutePath([(0, 0), (25, 0), (29, 1), (32, 4), (33, 9), (33, 45)])
    params = SimpleNamespace(v_cruise=7.2, v_end=1.2, a_lat_max=2.05, a_dec=1.2)
    profile = RingSpeedProfile(path, PathTools(path, 4), params)
    assert profile.target(3, 5) > 6
    assert profile.target(22, 5) < profile.target(14, 5)
    assert profile.target(path.length - .1, 5) <= 1.21
    assert np.all(profile.cap[:-1] ** 2 - profile.cap[1:] ** 2 <= 2.4 * np.diff(profile.station) + 1e-8)


def test_ring_departure_absorbs_the_first_clutch_surge_before_pedal_reapplication():
    from metacar import GearMode
    from aic.ring08 import RingDeparture

    departure = RingDeparture()
    car = SimpleNamespace(gear=GearMode.DRIVE, throttle=0.006, brake=0)
    pose = SimpleNamespace(sim_t=0.0, x=0, y=0, yaw=0, a=0.0, v=0.0)
    throttle, brake = departure.step(pose, car, 1 / 30)
    assert throttle > 0 and brake == 0
    pose.v, pose.a = 0.006, 0.12
    pose.sim_t += 1 / 30
    departure.step(pose, car, 1 / 30)
    pose.sim_t += 1 / 30
    pose.v, pose.a = 0.014, 0.24
    throttle, brake = departure.step(pose, car, 1 / 30)
    assert throttle == 0 and brake > 0.035
    for frame in range(10, 65):
        pose.sim_t, pose.v, pose.a = frame / 30, 1.9 + frame / 30, 1.0
        throttle, brake = departure.step(pose, car, 1 / 30)
        assert throttle > 0 and brake == 0
