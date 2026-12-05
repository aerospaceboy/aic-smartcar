import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from tools.check_longitudinal_replay import check
from tools.trace_training_longitudinal import trace_control_send


def archived_fixture():
    payload = Path(__file__).with_name("fixtures") / "longitudinal_safety.json"
    frames = json.loads(payload.read_bytes())["frames"]
    commands = [
        {"frame_index": i, "throttle": throttle, "brake": brake, "gear": gear}
        for i, (throttle, brake, gear) in enumerate((
            (.013, 0, "DRIVE"), (0, .18, "DRIVE"), (0, .08, "DRIVE"),
            (0, 0, "PARKING"), (0, 0, "PARKING"),
        ))
    ]
    return frames, commands


@pytest.mark.parametrize(("frame", "change", "violation"), (
    (1, {"brake": .02}, "supervisor_brake_not_preserved"),
    (1, {"throttle": .013}, "simultaneous_throttle_and_brake"),
    (2, {"gear": "PARKING"}, "park_requested_while_moving"),
    (4, {"gear": "DRIVE"}, "required_park_not_preserved"),
))
def test_replay_rejects_suppressed_safety_or_unsafe_park(frame, change, violation):
    frames, commands = archived_fixture()
    assert check(frames, commands)["command_checks_passed"]
    commands[frame].update(change)
    assert {"frame_index": frame, "reason": violation} in check(frames, commands)["violations"]


def test_send_probe_preserves_command_and_brackets_public_call():
    marks = iter((100, 110))
    frames = [{"parse_enter_ns": 90}]
    vehicle = SimpleNamespace(throttle=0, brake=.18, steering=.1, gear=SimpleNamespace(name="DRIVE"))
    returned = object()

    def send(api, control):
        assert api is None and control is vehicle
        assert frames[0]["sdk_send_enter_ns"] == 100
        assert "sdk_send_return_ns" not in frames[0]
        return returned

    wrapped = trace_control_send(send, frames, clock=lambda: next(marks))
    assert wrapped(None, vehicle) is returned
    assert frames[0]["sdk_send_return_ns"] == 110
    assert frames[0]["sent_brake"] == .18
