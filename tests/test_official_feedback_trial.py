from dataclasses import dataclass
from types import SimpleNamespace as N

import pytest

from aic.official_feedback_trial import OfficialFeedbackTrial, RollingFeedbackTrial, example_pedals, stopping_reserve, straight_reserve


def step(trial, t, v=4.783, a=0., throttle=.03365, brake=0., reason="", dt=1/30):
    return trial.step(N(sim_t=t,v=v,a=a), N(throttle=throttle,brake=brake), dt,
                      reason=reason, limit=30/3.6)


def active():
    trial=OfficialFeedbackTrial(30)
    assert step(trial,0.) is None
    assert step(trial,.6)[0] < .036
    return trial


def test_units_and_cut_to_rest_reserve():
    assert example_pedals(4.783,25/3.6)[0] == pytest.approx(.63228889)
    assert example_pedals(7.,5.) == pytest.approx((0.,.10))
    assert stopping_reserve(4.783)[0]>13.321
    assert stopping_reserve(5.77)[0]>stopping_reserve(4.783)[0]


def test_raw_bonus_separate_from_torque_withdrawal_and_positive_drive_requires_echo():
    g=active()
    u=step(g,.633,v=5.093,a=9.43,throttle=.803)
    assert g.phase=="withdraw" and u[0]==0 and 0<u[1]<.003
    assert g.comfort_over_5==1 and g.result is None
    step(g,.666,v=5.51,a=12.51,throttle=0,brake=.0027)
    step(g,.926,v=5.74,a=-.1,throttle=0,brake=.020)
    step(g,.960,v=5.73,a=-.2,throttle=0,brake=.023)
    assert g.phase=="release"
    assert step(g,.993,v=5.72,a=-.22,throttle=0,brake=.021)==(0.,0.)
    step(g,1.026,v=5.70,a=-.2,throttle=0,brake=0.)
    assert g.phase=="capture"
    u=step(g,1.059,v=5.69,a=-.22,throttle=0,brake=0.)
    assert 0<u[0]<.003
    assert step(g,1.092,v=5.29,a=2.8,throttle=u[0]) is None
    assert g.emergency and g.result=="second_impulse"


@pytest.mark.parametrize("change",[dict(v=5.9),dict(dt=.161),dict(reason="obstacle_in_braking_reserve"),dict(a=14)])
def test_trial_cannot_restart_after_a_guard(change):
    g=active()
    assert step(g,.633,**change) is None and g.emergency
    assert step(g,.666) is None


def test_no_entry_does_not_dispatch_torque():
    g=OfficialFeedbackTrial(25)
    step(g,0.,reason="unverified_braking_lane")
    assert step(g,42.1,reason="unverified_braking_lane") is None
    assert g.result=="no_qualified_official_entry"


@dataclass
class Pose:
    x:float=0.
    y:float=0.
    yaw:float=0.
    s:float=0.
    v:float=4.783


def test_swept_rectangle_rejects_approach_and_crossing_and_obeys_line_check():
    path=N(length=100.,pts=[(0.,0.),(100.,0.)],cum=[0.,100.],point_at=lambda s:(s,0.))
    guard=N(line_car=N(length=5.12,width=2.48),body=N(length=4.814),
            _rollout_lane_candidates=lambda *a:[],lane_at=lambda *a:1,
            route_pose=lambda path,st,s:Pose(x=s),_clear_lines=lambda *a:True)
    def check(x,y,vy):
        o=N(pos_x=x,pos_y=y,vel_x=0.,vel_y=vy,type=None,length=4.,width=2.)
        return straight_reserve(N(obstacles=[o]),Pose(),path,guard)[0]
    assert check(15.,0.,0.)=="obstacle_in_braking_reserve"
    assert check(15.,8.,-1.)=="obstacle_in_braking_reserve"
    assert check(15.,8.,0.)==""
    guard._clear_lines=lambda *a:False
    assert check(15.,8.,0.)=="road_or_stop_line_in_reserve"


def test_early_window_end_uses_service_stop_only_inside_a_verified_reserve():
    state = N(sim_t=.633, v=4.783, a=0.)
    pedals = N(throttle=.034, brake=0.)
    for condition in ("", "obstacle_in_braking_reserve"):
        trial = active()
        assert trial.step(state, pedals, 1/30, reason=condition, limit=8.33, approaching_end=True) is None
        assert trial.emergency == bool(condition)
        assert trial.result == (condition or "approaching_end_of_verified_straight")


def test_precautionary_freshness_stop_always_withdraws_and_cannot_rearm():
    reason = "freshness_over_90ms_with_verified_reserve"
    for pedal, dt, emergency in [(.411, .034, False), (.80, .034, True), (.411, .161, True)]:
        g = active()
        g.command = pedal
        assert step(g,.633,throttle=pedal,reason=reason,dt=dt) is None
        assert g.emergency == emergency
        assert g.command == 0.
        assert step(g,.667) is None


def test_rolling_entry_crosses_under_identified_pedals_then_keeps_the_moderate_ceiling():
    g = RollingFeedbackTrial()
    assert step(g,0.) is None
    assert step(g,.61)==(0.,0.)
    step(g,.66,v=4.58,throttle=0.,a=-.2)
    step(g,.70,v=4.52,throttle=0.,a=-.2)
    for tick in range(1,11):
        step(g,.70+tick/30,v=4.52+.018*tick,throttle=g.entry.command,a=.65)
    u=step(g,.70+11/30,v=4.82,throttle=g.entry.command,a=1.1)
    assert g.crossing["speed_mps"] == 4.82 and 0.<u[0]<.026
    for tick in range(1,500):
        u=step(g,1.07+tick/30,v=4.783,throttle=round(u[0],3))
        assert u is not None and u[0] <= .634
    assert g.phase=="feedback" and g.hold is None
    assert step(g,18.,v=4.8,throttle=.8) is None and g.emergency


def test_upper_side_zero_echo_and_one_time_reengagement():
    g = RollingFeedbackTrial(upper_coast=True)
    g.started = 1.
    g.crossing = {"speed_mps":4.867}
    g.phase = "feedback"
    g.command = .021
    assert step(g,1.1,v=4.97,a=1.6,throttle=.021)==(0.,0.)
    assert step(g,1.134,v=4.99,a=.6,throttle=0.)==(0.,0.)
    assert step(g,1.20,v=4.96,a=-.3,throttle=0.)==(0.,0.)
    thrust = step(g,1.24,v=4.95,a=-.2,throttle=0.)
    assert 0.<thrust[0]<.003 and g.reengaged_at==1.24
    assert step(g,1.274,v=4.97,a=.6,throttle=thrust[0])[0]>thrust[0]
    assert g.upper_coast_at==1.1


def test_unobserved_upper_side_cut_cannot_reapply_torque():
    g=RollingFeedbackTrial(upper_coast=True)
    g.started=1.
    g.crossing={"speed_mps":4.867}
    g.phase="feedback"
    assert step(g,1.1,v=4.96,a=1.3,throttle=.02)==(0.,0.)
    assert step(g,1.234,v=4.95,a=-.2,throttle=.02) is None
    assert g.emergency and g.result=="upper_coast_echo_unconfirmed"


@pytest.mark.parametrize(("travel","dt","echo","reason","emergency"), [
    (2., .03358507, 0., "", True),
    (-.422, .03358507, 0., "", True),
    (.422, .162, 0., "", True),
    (.422, .03358507, .02, "", True),
    (.422, .03358507, 0., "obstacle_in_braking_reserve", True),
])
def test_natural_entry_rejects_misaligned_measurements(travel, dt, echo, reason, emergency):
    from aic.natural_cruise_entry import NaturalCruiseEntry
    trial = NaturalCruiseEntry()
    trial.first = trial.started = 5.769
    trial.phase = "deep_coast"
    trial.last_pose = (7.68218231, 0., 0., 4.449)
    st = N(sim_t=7.68218231+dt, x=travel, y=0., yaw=0., v=4.434, a=-.447)
    car = N(throttle=echo, brake=0.)
    assert trial.step(st, car, dt, reason=reason, limit=30./3.6) is None
    assert trial.result and trial.emergency is emergency and trial.command == 0.
    assert trial.step(st, car, dt, reason="", limit=30./3.6) is None


def test_normal_ascending_handoff_waits_for_motion_as_well_as_echo():
    from aic.natural_cruise_entry import NaturalCruiseEntry
    g = NaturalCruiseEntry(wait_for_response=True)
    g.phase, g.command = "feedback", .024877
    def demand(t, a, echo):
        return g._drive_demand(N(sim_t=t, a=a), N(throttle=echo), .60)
    assert demand(13.250, 2.521, .025) == .023
    assert demand(13.283, 2.008, .023) == .023
    assert demand(13.350, .2, .023) == .023
    assert demand(13.451, 1.8, .023) == .023
    assert demand(13.484, .40, .023) == .60
    assert g.handoff_released_at == 13.484

def test_coast_clock_disagreement_never_releases_torque_while_resolving():
    from aic.natural_cruise_entry import NaturalCruiseEntry
    g = NaturalCruiseEntry()
    g.started, g.first, g.phase, g.last_pose = 1., 1., "deep_coast", (3., 0., 0., 4.4)
    def coast(t, x, v=4.4):
        dt = t-g.last_pose[0]
        return g.step(N(sim_t=t, x=x, y=0., yaw=0., v=v, a=0.), N(throttle=0., brake=0.), dt, reason="", limit=9.)
    assert coast(3.04, .04) == (0., 0.)
    assert g.coast_gap_at == 3.04
    for i in (1, 2, 3):
        assert coast(3.04+i*.033, .04+i*.033*4.4) == (0., 0.)
    assert g.coast_gap_at is None and g.coast_recovered_at > 3.13
    assert coast(3.173, .04+.133*4.4, 3.64) is None
    assert g.result == "no_clean_approach_after_clock_mismatch"

def test_unresolved_coast_gap_has_a_160ms_deadline():
    from aic.natural_cruise_entry import NaturalCruiseEntry
    g = NaturalCruiseEntry()
    g.started, g.first, g.phase, g.last_pose = 1., 1., "deep_coast", (3., 0., 0., 4.4)
    for t, x in [(3.04, .04), (3.14, .19), (3.21, .3)]:
        dt=t-g.last_pose[0]
        demand = g.step(N(sim_t=t,x=x,y=0.,yaw=0.,v=4.4,a=0.),N(throttle=0.,brake=0.),dt,reason="",limit=9.)
        if t < 3.21:
            assert demand == (0., 0.)
    assert demand is None and g.result == "coast_clock_mismatch_service_exit" and not g.emergency
