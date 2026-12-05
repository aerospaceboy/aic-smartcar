from types import SimpleNamespace

from metacar import GearMode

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
