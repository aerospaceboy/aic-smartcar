from types import SimpleNamespace

import numpy as np
from metacar import GearMode, VehicleControl

from aic.continuous import _Path
from aic.controller import VehicleState
from aic.l4_clean_turn_trial import _bounded_cruise_trim
from aic.l4_turn_profile import L4TurnProfile
from aic.params import SceneParams, THR_MAX
from aic.path_tools import PathTools
from aic.tasks import TaskOutput


class PublicCorridor:
    """A synthetic corridor with a short, intentionally unverified interval."""

    @staticmethod
    def route_pose(path, st, s):
        from dataclasses import replace

        x, y = path.point_at(s)
        return replace(st, x=x, y=y)

    @staticmethod
    def legal_footprint(st):
        return abs(st.y) < .25 and not 55.0 <= st.x <= 65.0

    @staticmethod
    def straight_sweep_clear(st, distance):
        return st.x + distance < 55. or st.x >= 65.


def test_profile_reduces_repeated_braking_without_changing_unverified_interval():
    raw = _Path([(x, (-1)**x * .08 if 0 < x < 120 else 0.) for x in range(121)])
    geometry = PathTools(raw, 2.)
    start = VehicleState(0., 0., 0., 0., 4.78, 0., 0., 0., 120., 0.)
    params = SceneParams(v_cruise=5.3, a_lat_max=1.5)

    def old_limit(s):
        curvature = max(abs(geometry.curvature_at(s, w)) for w in (1.35, 2., 3.6))
        return min(params.v_cruise, (params.a_lat_max / max(1e-9, curvature))**.5)

    plan = L4TurnProfile((0, raw, 0., raw.length), start, PublicCorridor(), params, old_limit)
    assert plan.evidence["planned_time_s"] < plan.evidence["baseline_command_time_s"]
    assert plan.path.pts[0] == raw.pts[0]
    assert plan.path.pts[-1] == raw.pts[-1]
    assert plan.path.length >= .98 * raw.length
    missing = [i for i, s in enumerate(plan.station) if 57 < raw.point_at(s)[0] < 63]
    assert missing and not np.any(plan.guarded[missing])
    for i in missing:
        s = plan.station[i]
        assert plan.path.pts[i] == raw.point_at(s)
        assert plan.speed[i] <= old_limit(s) + 1e-9


def test_extra_cruise_trim_is_rate_limited_and_absent_under_braking_or_high_lateral_demand():
    st = VehicleState(0., 0., 0., 0., 4.784, 0., 0., .0, 80., 1.0)
    feedback = SimpleNamespace(gear=GearMode.DRIVE, brake=0.)
    out = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.026), v_target=5.5)
    first = _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=0., dt=.033)
    assert 0 < first <= .004 * .033
    steady = _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=.004, dt=.033)
    assert out.vc.throttle + steady <= THR_MAX
    assert _bounded_cruise_trim(out, st, feedback, curvature=.035, previous_trim=steady, dt=.033) == 0.
    feedback.brake = .08
    assert _bounded_cruise_trim(out, st, feedback, curvature=0.0, previous_trim=steady, dt=.033) == 0.
