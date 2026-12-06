from types import SimpleNamespace

import pytest

from aic.drive_history_trial import DriveHistoryTrial


def step(trial, time, speed=4.783, pedal=.034, acceleration=0., dt=1/30, clear=True):
    state = SimpleNamespace(sim_t=time, v=speed, a=acceleration)
    return trial.update(state, pedal, dt, clear=clear)


def armed(mode):
    trial = DriveHistoryTrial(mode)
    step(trial, 0.)
    step(trial, .61)
    return trial


def test_eight_seconds_requires_actual_pedal_feedback():
    trial = armed("settled")
    for tick in range(1, 30):
        step(trial, .61+tick/30, pedal=.031)
    assert trial.hold_since is None
    start = 1.71
    step(trial, start, pedal=.026)
    assert trial.phase == "hold"
    step(trial, start+7.99, pedal=.026)
    assert trial.result is None
    step(trial, start+8.02, pedal=.026)
    assert trial.result == "history_hold_complete"


@pytest.mark.parametrize("change", [dict(dt=.161), dict(clear=False), dict(pedal=.8), dict(acceleration=4.)])
def test_refusal_cannot_rearm(change):
    trial = armed("recovered")
    assert step(trial,.65,**change) is None
    assert trial.phase == "stop" and trial.command == 0.
    assert step(trial,.69) is None


def test_recovery_qualified_by_rolling_entry_and_next_frame_forecast():
    trial = armed("recovered")
    assert step(trial,.66,speed=4.58,pedal=0.) == 0.
    assert 0. < step(trial,.70,speed=4.52,pedal=0.) < .003
    assert trial.prediction["horizon_s"] == .16
    assert step(trial,.734,speed=4.74,pedal=.001) is None
    assert trial.result == "outside_identified_response"


def test_no_entry_cannot_be_counted_as_hold():
    trial = DriveHistoryTrial("settled")
    assert step(trial,0.,clear=False) is None
    assert step(trial,40.1,clear=False) is None
    assert trial.result == "no_qualified_entry"


def test_changed_input_requires_matched_rolling_crossing():
    trial = armed("capture")
    t = 1.
    step(trial,t,speed=4.52,pedal=0.,acceleration=-.2)
    for tick in range(1,11):
        step(trial,t+tick/30,speed=4.52+.018*tick,pedal=trial.command,acceleration=.65)
    assert trial.pedal == .026 and trial.capture is None
    u = step(trial,t+11/30,speed=4.82,pedal=trial.command,acceleration=1.1)
    assert trial.pedal == .044 and trial.capture is not None and u < .026
    assert step(trial,t+12/30,speed=4.89,pedal=.05,acceleration=1.) is None
    assert trial.phase == "stop"
