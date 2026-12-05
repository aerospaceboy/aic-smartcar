from types import SimpleNamespace

from metacar import GearMode, VehicleControl

from aic.parking_maneuver import ParkingManeuver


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


def test_reverse_traction_probe_releases_on_speed_and_does_not_repeat():
    maneuver = ParkingManeuver(slope_trial=True)
    vehicle = SimpleNamespace(gear=GearMode.REVERSE, brake=0.0, throttle=0.018)
    msg = SimpleNamespace(main_vehicle=vehicle)
    state = SimpleNamespace(v=0.004, a=0.0, sim_t=71.0, x=0.0, y=0.0)
    for frame in range(12):
        state.sim_t = 71.0 + frame * 0.1
        base = VehicleControl(gear=GearMode.REVERSE, throttle=0.018)
        control = maneuver._slope_reverse_torque(msg, state, 0.1, base, 0.90, 3.28)
    assert control.throttle == 0.021
    assert maneuver.slope_reverse_probe is not None

    state.sim_t += 0.1
    state.v = -0.26
    base = VehicleControl(gear=GearMode.REVERSE, throttle=0.018)
    assert maneuver._slope_reverse_torque(msg, state, 0.1, base, 0.90, 3.28).brake == 0.06
    assert maneuver.slope_reverse_probe["outcome"] == "pulse_completed"
    assert maneuver._slope_reverse_torque(msg, state, 0.1, base, 0.90, 3.28).throttle == 0.018
