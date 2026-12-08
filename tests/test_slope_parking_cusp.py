from types import SimpleNamespace

import pytest
from metacar import GearMode, VehicleControl

from aic.park24_service import InclineForwardDrive, ParkingGrade, SmoothSlopeParkingTask
from aic.parking_maneuver import ParkingManeuver
from aic.passing_feedback import ContinuousEchoFreshness
from aic.tasks import TaskOutput


def test_slope_cusp_keeps_p_until_acknowledged_hold_finishes():
    maneuver = ParkingManeuver(slope_trial=True)
    maneuver.slope_cusp = {"segment": 1, "requested_t_s": 50.0}
    vehicle = SimpleNamespace(gear=GearMode.DRIVE)
    msg = SimpleNamespace(main_vehicle=vehicle)
    state = SimpleNamespace(v=0.04, sim_t=50.03)

    control, _ = maneuver._hold_slope_cusp(msg, state, 0.033, 0.03, 0.02)
    assert control.gear == GearMode.PARKING
    assert maneuver.index == 0
    assert maneuver.settle == 0

    vehicle.gear = GearMode.PARKING
    state.sim_t = 50.08
    control, _ = maneuver._hold_slope_cusp(msg, state, 0.06, 0.03, 0.02)
    assert control.gear == GearMode.PARKING
    assert maneuver.slope_cusp["parking_feedback_t_s"] == 50.08
    assert maneuver.index == 0

    for time in (50.14, 50.20, 50.26):
        state.sim_t = time
        if maneuver.slope_cusp is not None:
            control, _ = maneuver._hold_slope_cusp(msg, state, 0.06, 0.03, 0.02)
            assert control.gear == GearMode.PARKING

    assert maneuver.slope_cusp is None
    assert maneuver.index == 1



def test_stale_incline_propulsion_cut_holds_until_brake_feedback_is_quiet():
    task = SmoothSlopeParkingTask.__new__(SmoothSlopeParkingTask)
    task.hold_stale_incline = True
    task.grade = ParkingGrade()
    task.grade.value = 0.18
    drive = InclineForwardDrive(task.grade)
    task.maneuver = SimpleNamespace(forward=drive)
    task.stale_hold_drive = None
    task.stale_hold_confirmed_at = None
    state = SimpleNamespace(v=-0.061, a=-1.248, sim_t=90.2764, x=0., y=0., yaw=0.)
    car = SimpleNamespace(gear=GearMode.DRIVE, brake=0.0, throttle=0.014)

    def guard(age):
        result = TaskOutput(VehicleControl(gear=GearMode.DRIVE, throttle=0.0141))
        task._limit_stale_control(state, car, result, age)
        return result.vc

    output = guard(0.1373)
    assert output.throttle == 0.0 and output.brake == 0.06
    assert drive.hill_start is None

    state.v = state.a = 0.0
    car.throttle = 0.0
    state.sim_t = 90.310
    output = guard(0.070)
    assert output.throttle == 0.0 and output.brake == 0.06
    assert drive.hill_start is None

    car.brake = 0.06
    state.sim_t = 90.344
    guard(0.070)
    state.sim_t = 90.377
    guard(0.120)
    assert drive.hill_start is None

    state.sim_t = 90.410
    guard(0.060)
    assert drive.hill_start is None
    state.sim_t = 90.444
    output = guard(0.060)
    assert output.throttle == 0.0 and output.brake == 0.06
    assert drive.hill_start == state.sim_t
    assert task.stale_hold_drive is None

    state.sim_t = 90.478
    throttle, brake = drive.step(state, car, 0.034, 1.12)
    assert 0.0 < throttle < 0.017
    assert brake == 0.06


def test_incline_guard_preserves_existing_rollback_brake():
    task = SmoothSlopeParkingTask.__new__(SmoothSlopeParkingTask)
    task.hold_stale_incline = True
    task.grade = ParkingGrade()
    drive = InclineForwardDrive(task.grade)
    task.maneuver = SimpleNamespace(forward=drive)
    task.stale_hold_drive = drive
    task.stale_hold_confirmed_at = None
    state = SimpleNamespace(v=-0.246, sim_t=90.410)
    drive.rollback = (state.sim_t, state.v, 0.036)
    car = SimpleNamespace(gear=GearMode.DRIVE)
    output = TaskOutput(VehicleControl(gear=GearMode.DRIVE, brake=0.12))
    task._limit_stale_control(state, car, output, 0.135)
    assert (output.vc.throttle, output.vc.brake) == (0.0, 0.12)
    assert task.stale_hold_drive is None



@pytest.mark.parametrize("echo_delay, accepted", [(0.050, True), (0.115, False)])
def test_incline_freshness_requires_a_timely_echo_of_the_hold_command(echo_delay, accepted):
    task = SmoothSlopeParkingTask.__new__(SmoothSlopeParkingTask)
    task.echo_clock = ContinuousEchoFreshness()
    task.echo_reanchors = 0
    task.clock_floor = 100.0
    task.maneuver = SimpleNamespace(acceptance={})
    car = SimpleNamespace(gear=GearMode.DRIVE, brake=0.0, throttle=0.014)
    state = SimpleNamespace(sim_t=12.0, x=0.0, y=0.0, v=-0.07)
    assert task._measure_frame_age(state, car, 0.033, 112.142) > 0.13
    task.record_control_sent(VehicleControl(gear=GearMode.DRIVE, brake=0.06), car, state.sim_t, 112.142)

    car.brake = 0.06
    car.throttle = 0.0
    state.sim_t = 12.033
    age = task._measure_frame_age(state, car, 0.033, 112.142 + echo_delay)
    if accepted:
        assert age == pytest.approx(echo_delay)
        assert task.maneuver.acceptance["causal_frame_age_reanchors"] == 1
    else:
        assert age > 0.13
        assert task.echo_reanchors == 0
