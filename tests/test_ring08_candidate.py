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
