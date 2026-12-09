from dataclasses import replace
from types import SimpleNamespace as NS

from metacar import GearMode, ObstacleType, VehicleControl

from aic.controller import VehicleState
from aic.high_speed_cruise import RouteTwoRegimeDriver
from aic.l4_opening_straight import OpeningStraight
from aic.tasks import TaskOutput


def opening_case(monkeypatch):
    checks = []

    def reserve(msg, st, path, guard, *, preview_seconds):
        checks.append(st.v)
        return ("obstacle_in_braking_reserve" if msg.obstacles else ""), 40.2

    monkeypatch.setattr("aic.l4_opening_straight.high_speed_straight_reserve", reserve)
    guard = NS(body=NS(length=4.5, width=1.8))
    trial = OpeningStraight(60., guard, object(), NS(max_curvature_ahead=lambda *_: .002), 5.3)
    st = VehicleState(0., 0., 0., 0., 4.78, 0., 21., 0., 0., 15.)
    car = NS(length=4.5, width=1.8, gear=GearMode.DRIVE, brake=0.)
    msg = NS(main_vehicle=car, obstacles=[], scene_status=NS(used_time=15.))
    return trial, st, msg, checks


def test_certify_proposed_speed_and_preserve_ordinary_constraints(monkeypatch):
    trial, st, msg, checks = opening_case(monkeypatch)
    for v, a in [(1., .2), (4.78, 1.5)]:
        trial.prepare(msg, replace(st, v=v, a=a), .033, .02, .16)
        assert trial.target is None
    assert not checks
    trial.prepare(msg, st, .033, .02, .16)
    assert checks == [6.5]
    assert trial.speed_command(5., "curve_braking_envelope") == (5., "curve_braking_envelope")
    assert not trial.selected
    assert trial.speed_command(5.3, "configured_cruise")[0] == 6.5
    assert trial.selected
    trial.engaged = True
    trial.prepare(msg, replace(st, s=59., v=6.), .033, .02, .16)
    assert trial.target == 5.3 and checks[-1] == 6.


def test_obstacle_and_late_feedback_cancel_pulse_without_restarting(monkeypatch):
    for obstacle, age in [(True, .02), (False, .19)]:
        trial, st, msg, _ = opening_case(monkeypatch)
        driver = RouteTwoRegimeDriver()
        cmd = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=.03), v_target=6.5)
        fresh = NS(observe=lambda *_: .02)
        trial.prepare(msg, st, .033, .02, .16)
        trial.speed_command(5.3, "configured_cruise")
        trial.apply(driver, msg, st, .033, cmd, probe=False, backlog=fresh, max_age=.16)
        assert driver.controller.regime == "upshift" and trial.evidence["active_frames"] == 1
        msg.obstacles = [NS(type=ObstacleType.CAR)] if obstacle else []
        trial.prepare(msg, st, .033, .02, .16)
        trial.speed_command(5.3, "configured_cruise")
        trial.apply(driver, msg, st, .033, cmd, probe=False, backlog=NS(observe=lambda *_: age), max_age=.16)
        assert trial.retired and cmd.vc.throttle == 0 and cmd.vc.brake >= .05
        assert driver.controller.regime == "gear1" and driver._prev_clock_v is None
        msg.obstacles = []
        trial.prepare(msg, st, .033, .02, .16)
        assert trial.target is None


def test_short_entry_window_and_brake_take_priority(monkeypatch):
    trial, st, msg, checks = opening_case(monkeypatch)
    trial.prepare(msg, replace(st, s=57.), .033, .02, .16)
    assert trial.reason == "short_entry_window" and not checks
    trial.prepare(msg, st, .033, .02, .16)
    trial.speed_command(5.3, "configured_cruise")
    driver = RouteTwoRegimeDriver()
    cmd = TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=.15), gap=3.)
    trial.apply(driver, msg, st, .033, cmd, probe=False, backlog=NS(observe=lambda *_: .02), max_age=.16)
    assert cmd.vc.throttle == 0 and cmd.vc.brake == .15 and not trial.engaged

def test_opening_selects_lower_verified_speed_after_longer_reserve_is_blocked(monkeypatch):
    trial, st, msg, checks = opening_case(monkeypatch)

    def sweep(msg, candidate, path, guard, *, preview_seconds):
        checks.append((candidate.v, preview_seconds))
        return ("road_or_stop_line_in_reserve" if candidate.v > 6.1 else ""), 40.

    monkeypatch.setattr("aic.l4_opening_straight.high_speed_straight_reserve", sweep)
    trial.prepare(msg, st, .033, .02, .16)
    assert checks[0] == (6.5, trial.upshift_preview_s)
    assert trial.minimum_upshift_target_mps <= trial.target <= 6.1
