from types import SimpleNamespace as N

import pytest

from metacar import GearMode

from aic.high_speed_cruise import (HighSpeedCruiseTrial, NonlinearHighSpeedController,
                                   RegimeAdaptiveLongitudinal, high_speed_stopping_reserve)
from aic.longitudinal import LongitudinalController


def test_relocated_follower_does_not_escalate_during_settling_or_stalled_pulses():
    baseline = LongitudinalController(v_cruise=1.6)
    candidate = RegimeAdaptiveLongitudinal(baseline)
    for _ in range(90):
        assert candidate.step(0., 0., 1.6, 1 / 30) == baseline.step(0., 0., 1.6, 1 / 30)
    assert candidate.mode == "detect"


def test_regime_evidence_requires_drive_feedback_and_survives_coasting():
    candidate = RegimeAdaptiveLongitudinal(LongitudinalController())
    parked = N(gear=GearMode.PARKING, throttle=0., brake=1.)
    candidate.observe_drive_feedback(parked, 8.325, 247.044)
    assert candidate.mode == "detect"
    drive = N(gear=GearMode.DRIVE, throttle=.020, brake=0.)
    candidate.observe_drive_feedback(drive, .325, 1.2)
    assert candidate.mode == "gear1"
    candidate.observe_drive_feedback(drive, 5.5, .4)
    candidate.observe_drive_feedback(drive, 1.5, 0.)
    assert candidate.mode == "gear2"
    candidate.reset()
    assert candidate.mode == "detect"


def _tick(trial, t, x, v, raw_a=0.0, thr_echo=0.034, brk_echo=0.0, dt=1 / 30, reason="", permitted=9.5, approaching_end=False, age=0.02):
    st = N(sim_t=t, x=x, y=0.0, yaw=0.0, v=v, a=raw_a, s=80.0 + x)
    car = N(throttle=thr_echo, brake=brk_echo)
    out = trial.step(
        st,
        car,
        dt,
        raw_a=raw_a,
        reason=reason,
        permitted_mps=permitted,
        approaching_end=approaching_end,
        frame_age_s=age,
    )
    # Verify per-frame summary_dict() is completely non-destructive
    _ = trial.summary_dict()
    return out


def _enter_cruise(spec="official-30"):
    trial = HighSpeedCruiseTrial.from_spec(spec)
    x = 0.0
    t = 0.0
    dt = 1 / 30
    for _ in range(25):
        _tick(trial, t, x, 4.784, raw_a=0.05, thr_echo=0.034, dt=dt)
        if trial.phase == "cruise":
            break
        t += dt
        x += 4.784 * dt
    assert trial.phase == "cruise"
    return trial, t, x


def test_transient_impulse_over_5_recorded_and_per_frame_summary_preserves_windows():
    trial, t, x = _enter_cruise("official-30")
    dt = 1 / 30
    for _ in range(55):
        t += dt
        x += 4.784 * dt
        cmd = _tick(trial, t, x, 4.784, raw_a=0.1, thr_echo=trial.command_thr, dt=dt)
        assert cmd is not None and cmd[0] > 0.0
    assert trial.command_thr > 0.80

    for impulse_a, new_v in [(9.60, 5.10), (8.20, 5.38)]:
        t += dt
        x += new_v * dt
        cmd = _tick(trial, t, x, new_v, raw_a=impulse_a, thr_echo=trial.command_thr, dt=dt)
        assert trial.phase == "cruise"
        assert not trial.emergency
        assert cmd is not None and cmd[0] > 0.70

    assert trial.comfort_over_5_frames == 2
    assert len(trial.exceedances) == 2

    v = 7.0
    for _ in range(180):
        t += dt
        x += v * dt
        cmd = _tick(trial, t, x, v, raw_a=0.05, thr_echo=trial.command_thr, dt=dt)
        assert cmd is not None and trial.phase == "cruise"

    t += dt
    x += v * dt
    cmd = _tick(trial, t, x, v, raw_a=0.0, thr_echo=trial.command_thr, dt=dt, approaching_end=True)
    assert trial.phase == "service_stop"
    assert not trial.emergency
    assert cmd[0] == 0.0 and 0.0 < cmd[1] <= 0.065

    summary = trial.summary_dict()
    assert summary["comfort_over_5_frames"] == 2
    assert summary["best_sustained_windows_by_kmh"]["25.0"]["duration_s"] >= 5.8
    assert summary["best_sustained_windows_by_kmh"]["25.0"]["frames"] >= 175
    assert summary["best_sustained_windows_by_kmh"]["25.0"]["gnss_mean_kmh"] == pytest.approx(25.2, abs=0.2)


@pytest.mark.parametrize(
    "fault_kwargs,expected",
    [
        ({"reason": "obstacle_in_braking_reserve"}, "obstacle_in_braking_reserve"),
        ({"age": 0.165}, "stale_telemetry_over_160ms"),
        ({"v": 10.2}, "stage_speed_cap_exceeded"),
        ({"raw_a": 16.5}, "instant_runaway_acceleration"),
    ],
)
def test_independent_physical_safety_guards_stop_immediately(fault_kwargs, expected):
    trial, t, x = _enter_cruise("official-30")
    dt = 1 / 30
    t += dt
    v = fault_kwargs.pop("v", 5.2)
    x += v * dt
    out = _tick(trial, t, x, v, dt=dt, **fault_kwargs)
    assert out is None
    assert trial.emergency
    assert trial.result == expected


def test_sustained_runaway_accel_stops_after_450ms_while_gnss_teleport_stops_immediately():
    trial, t, x = _enter_cruise("official-30")
    dt = 1 / 30
    v = 5.0
    stopped = False
    for _ in range(20):
        t += dt
        v += 6.5 * dt
        x += v * dt
        res = _tick(trial, t, x, v, raw_a=6.5, thr_echo=0.82, dt=dt)
        if res is None:
            stopped = True
            break
    assert stopped and trial.emergency and trial.result == "sustained_runaway_acceleration"

    trial2, t2, x2 = _enter_cruise("nonlinear-24")
    t2 += dt
    assert _tick(trial2, t2, x2 + 2.5, 5.0, dt=dt) is None
    assert trial2.emergency and trial2.result == "gnss_teleport_or_discontinuity"


def test_two_regime_controller_upshifts_settles_and_tracks_gear2_cleanly():
    ctrl = NonlinearHighSpeedController()
    dt = 1 / 30
    target = 24.0 / 3.6
    # Ramp through dead zone up to upshift threshold
    for _ in range(45):
        thr, brk = ctrl.step(4.784, target, 0.05, dt)
    assert ctrl.regime == "upshift" and thr > 0.79 and brk == 0.0

    # Trigger onset (raw_a >= 0.58 at thr >= 0.802) -> immediately drops to settle (0.0)
    while ctrl.upshift_cmd < 0.805:
        thr, _ = ctrl.step(4.784, target, 0.1, dt)
    thr, brk = ctrl.step(4.80, target, 0.65, dt)
    assert ctrl.regime == "settle" and thr == 0.0 and brk == 0.0

    # Cross into Gear 2 (v >= 5.05) -> smooth linear modulation (K_THR_G2 ~= 18)
    thr_g2, brk_g2 = ctrl.step(5.40, target, 1.2, dt)
    assert ctrl.regime == "gear2"
    assert 0.022 < thr_g2 <= 0.165 and brk_g2 == 0.0

    # Slight overshoot uses pure coast (0 brake) inside deadband
    thr_coast, brk_coast = ctrl.step(target + 0.10, target, 0.0, dt)
    assert thr_coast < 0.022 and brk_coast == 0.0

    # Slowing down in a tight hairpin (2.0 m/s -> target 3.2 m/s) STAYS latched in Gear 2
    # and commands proper Gear-2 torque (>0.08) instead of starving at THR_MID_CAP=0.017!
    thr_hairpin, brk_hairpin = ctrl.step(2.00, 3.20, -0.1, dt, steer_abs=0.15)
    assert ctrl.regime == "gear2" and thr_hairpin > 0.08 and brk_hairpin == 0.0

    # Explicit reset (e.g. after PARKING) returns to gear1 cleanly
    ctrl.reset()
    thr_low, brk_low = ctrl.step(4.20, 4.50, -0.5, dt)
    assert ctrl.regime == "gear1" and 0.012 <= thr_low <= 0.034 and brk_low == 0.0
    dist, _ = high_speed_stopping_reserve(30.0 / 3.6)
    assert 28.0 < dist < 36.0


def test_route_two_regime_driver_gates_upshift_on_curvature_and_brakes_smoothly():
    from metacar import GearMode
    from aic.high_speed_cruise import RouteTwoRegimeDriver

    drv = RouteTwoRegimeDriver()
    msg = N(scene_status=N(used_time=10.0))
    car = N(gear=GearMode.DRIVE, throttle=0.034, brake=0.0)
    out = N(vc=N(gear=GearMode.DRIVE, throttle=0.034, brake=0.0), v_target=8.0, gap=None)
    st = N(v=4.78, a=0.05, s=100.0)
    local = N(s=100.0, e=0.05)

    # High curvature ahead -> blocks upshift, stays <= 0.034
    curved_geom = N(max_curvature_ahead=lambda s, d: 0.04)
    thr, brk = drv.step(msg, st, local, car, out, upcoming_target=8.0, geometry=curved_geom, dt=1 / 30)
    assert drv.controller.regime == "gear1" and thr <= 0.034 and brk == 0.0

    # Straight ahead -> enters upshift cleanly
    straight_geom = N(max_curvature_ahead=lambda s, d: 0.002)
    msg.scene_status.used_time = 10.033
    thr2, brk2 = drv.step(msg, st, local, car, out, upcoming_target=8.0, geometry=straight_geom, dt=1 / 30)
    assert drv.controller.regime == "upshift" and thr2 > 0.034 and brk2 == 0.0

    # Approaching slower bend from Gear 2 -> smooth service brake <= 0.068
    drv.controller.regime = "gear2"
    st_fast = N(v=7.5, a=0.0, s=220.0)
    msg.scene_status.used_time = 12.0
    thr_b, brk_b = drv.step(msg, st_fast, local, car, out, upcoming_target=4.5, geometry=curved_geom, dt=1 / 30)
    assert thr_b == 0.0 and 0.0 < brk_b <= 0.068


def test_continuous_echo_freshness_anchors_clock_drift_only_on_causal_echo():
    from metacar import GearMode
    from aic.high_speed_cruise import ContinuousEchoFreshness

    ef = ContinuousEchoFreshness()
    ef.record(N(gear=GearMode.DRIVE, throttle=0.085, brake=0.0), N(gear=GearMode.DRIVE, throttle=0.022, brake=0.0), 100.0, 200.0)
    assert ef.confirmed_send_time(N(gear=GearMode.DRIVE, throttle=0.022, brake=0.0), 100.033, 200.035) is None
    assert ef.confirmed_send_time(N(gear=GearMode.DRIVE, throttle=0.085, brake=0.0), 100.033, 200.035) == 200.0
    # Stale echo (>85ms) is rejected
    ef.record(N(gear=GearMode.DRIVE, throttle=0.0, brake=0.068), N(gear=GearMode.DRIVE, throttle=0.0, brake=0.0), 101.0, 201.0)
    assert ef.confirmed_send_time(N(gear=GearMode.DRIVE, throttle=0.0, brake=0.068), 101.033, 201.120) is None



def test_confirmed_route_ratio_survives_restart_and_acceleration_spike():
    from metacar import GearMode
    from aic.high_speed_cruise import RouteTwoRegimeDriver

    driver = RouteTwoRegimeDriver()
    car = N(gear=GearMode.DRIVE, throttle=0.035, brake=0.0)
    msg = N(scene_status=N(used_time=40.0))
    st = N(v=6.0, a=0.0, s=420.0)
    line = N(max_curvature_ahead=lambda *args: 0.001)
    out = N(vc=N(gear=GearMode.DRIVE, throttle=.017, brake=0.0), v_target=8.0, gap=None)
    local = N(s=420.0, e=.04)
    for _ in range(4):
        msg.scene_status.used_time += 1 / 30
        driver.step(msg, st, local, car, out, upcoming_target=8.0, geometry=line, dt=1 / 30)
    assert driver.gear2_confirmed

    driver.reset_restart()
    st.v = .05
    for _ in range(20):
        pedal = driver.metered_restart(st, car, 1.35, .1, 0.0, 1 / 30)
    assert .02 < pedal < .058
    st.a = 4.3
    assert driver.metered_restart(st, car, 1.35, .1, 0.0, 1 / 30) <= .014

    driver.controller.last_thr = .043
    msg.scene_status.used_time += 1 / 30
    pedal, _ = driver.step(msg, st, local, car, out, upcoming_target=8.0, geometry=line, dt=1 / 30)
    assert pedal == 0.0
    assert driver.controller.regime == "gear2" and driver.upshift_entries == 0


def test_failed_settle_returns_to_low_gear_then_retries_when_straight():
    controller = NonlinearHighSpeedController()
    controller.regime = "settle"
    controller.settle_elapsed_s = .27
    controller.upshift_attempts = 1
    throttle, brake = controller.step(4.78, 8.4, .03, allow_upshift=False)
    assert controller.regime == "gear1" and throttle == brake == 0.
    controller.step(4.78, 8.4, .03, allow_upshift=True)
    assert controller.regime == "upshift"

    controller.regime, controller.settle_elapsed_s, controller.upshift_attempts = "settle", .27, 4
    controller.step(4.86, 8.4, .03)
    assert controller.regime == "gear1"
    for _ in range(60):
        throttle, brake = controller.step(4.78, 8.4, .03)
        assert controller.regime == "gear1" and throttle <= .034 and brake == 0.
    for _ in range(32):
        controller.step(4.78, 8.4, .03)
    assert controller.regime == "upshift"


def test_route_driver_detects_repeated_confirmed_gear_loss_only_on_straight():
    from metacar import GearMode
    from aic.high_speed_cruise import RouteTwoRegimeDriver

    driver = RouteTwoRegimeDriver()
    car = N(gear=GearMode.DRIVE, throttle=.14, brake=0.)
    out = N(vc=N(gear=GearMode.DRIVE, throttle=.034, brake=0.), v_target=8.4, gap=None)
    msg = N(scene_status=N(used_time=0.))
    st = N(v=4.78, a=.03, s=100., e=.05, sim_t=0.)
    curved = N(max_curvature_ahead=lambda s, d: .014)
    straight = N(max_curvature_ahead=lambda s, d: .013)

    def travel(frame_count, geometry):
        for _ in range(frame_count):
            st.sim_t += 1 / 30
            msg.scene_status.used_time = st.sim_t
            driver.step(msg, st, st, car, out, upcoming_target=8.4, geometry=geometry, dt=1 / 30)

    st.v = 5.25
    travel(5, straight)
    assert driver.gear2_confirmed
    st.v = 4.78
    travel(35, curved)
    assert driver.gear2_confirmed and not driver.plateau.recoveries
    travel(19, straight)
    assert not driver.gear2_confirmed and driver.controller.regime == "upshift"
    assert len(driver.plateau.recoveries) == 1

    st.v = 5.25
    travel(6, straight)
    assert driver.gear2_confirmed
    st.v = 4.78
    travel(23, straight)
    assert driver.gear2_confirmed
    travel(80, straight)
    assert not driver.gear2_confirmed and len(driver.plateau.recoveries) == 2
