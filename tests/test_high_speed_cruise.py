from types import SimpleNamespace as N

import pytest

from aic.high_speed_cruise import HighSpeedCruiseTrial, NonlinearHighSpeedController, high_speed_stopping_reserve


def _tick(trial, t, x, v, raw_a=0.0, thr_echo=0.034, brk_echo=0.0, dt=1 / 30, reason="", permitted=9.5, approaching_end=False, age=0.02):
    st = N(sim_t=t, x=x, y=0.0, yaw=0.0, v=v, a=raw_a, s=80.0 + x)
    car = N(throttle=thr_echo, brake=brk_echo)
    return trial.step(
        st,
        car,
        dt,
        raw_a=raw_a,
        reason=reason,
        permitted_mps=permitted,
        approaching_end=approaching_end,
        frame_age_s=age,
    )


def _enter_cruise(spec="official-30"):
    trial = HighSpeedCruiseTrial.from_spec(spec)
    x = 0.0
    t = 0.0
    dt = 1 / 30
    for _ in range(25):
        out = _tick(trial, t, x, 4.784, raw_a=0.05, thr_echo=0.034, dt=dt)
        if trial.phase == "cruise":
            break
        t += dt
        x += 4.784 * dt
    assert trial.phase == "cruise"
    return trial, t, x


def test_transient_impulse_over_5_recorded_without_aborting_cruise():
    trial, t, x = _enter_cruise("official-30")
    dt = 1 / 30
    # Ramp up on straight
    for _ in range(55):
        t += dt
        x += 4.784 * dt
        cmd = _tick(trial, t, x, 4.784, raw_a=0.1, thr_echo=trial.command_thr, dt=dt)
        assert cmd is not None and cmd[0] > 0.0
    assert trial.command_thr > 0.80

    # Simulate 2-frame high-regime engagement impulse (9.6 m/s^2) — must NOT trigger withdraw!
    for impulse_a, new_v in [(9.60, 5.10), (8.20, 5.38)]:
        t += dt
        x += new_v * dt
        cmd = _tick(trial, t, x, new_v, raw_a=impulse_a, thr_echo=trial.command_thr, dt=dt)
        assert trial.phase == "cruise"
        assert not trial.emergency
        assert cmd is not None and cmd[0] > 0.70

    assert trial.comfort_over_5_frames == 2
    assert len(trial.exceedances) == 2

    # Sustain 25.2 km/h (7.0 m/s) for 6 seconds with continuous GNSS
    v = 7.0
    for _ in range(180):
        t += dt
        x += v * dt
        cmd = _tick(trial, t, x, v, raw_a=0.05, thr_echo=trial.command_thr, dt=dt)
        assert cmd is not None and trial.phase == "cruise"

    # End straight cleanly via approaching_end -> smooth service_stop
    t += dt
    x += v * dt
    cmd = _tick(trial, t, x, v, raw_a=0.0, thr_echo=trial.command_thr, dt=dt, approaching_end=True)
    assert trial.phase == "service_stop"
    assert not trial.emergency
    assert cmd[0] == 0.0 and 0.0 < cmd[1] <= 0.10

    summary = trial.summary_dict()
    assert summary["comfort_over_5_frames"] == 2
    assert summary["best_sustained_windows_by_kmh"]["25.0"]["duration_s"] >= 5.8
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

    trial2, t2, x2 = _enter_cruise("official-25")
    t2 += dt
    # Teleport 2.5m in 33ms
    assert _tick(trial2, t2, x2 + 2.5, 5.0, dt=dt) is None
    assert trial2.emergency and trial2.result == "gnss_teleport_or_discontinuity"


def test_nonlinear_piecewise_controller_maintains_floor_and_rolls_off_at_target():
    ctrl = NonlinearHighSpeedController(engage_pedal=0.825, hold_floor=0.806)
    thr_low, brk_low = ctrl.compute(4.78, 25.0 / 3.6)
    assert thr_low > 0.825 and brk_low == 0.0
    thr_mid, _ = ctrl.compute(5.8, 25.0 / 3.6)
    assert thr_mid > 0.806
    thr_at, brk_at = ctrl.compute(25.0 / 3.6 + 0.05, 25.0 / 3.6)
    assert thr_at <= 0.806 and brk_at == 0.0
    thr_over, brk_over = ctrl.compute(25.0 / 3.6 + 0.65, 25.0 / 3.6)
    assert thr_over == 0.0 and 0.0 < brk_over <= 0.10
    dist, _ = high_speed_stopping_reserve(30.0 / 3.6)
    assert 28.0 < dist < 36.0
