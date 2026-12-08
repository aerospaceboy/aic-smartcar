from tools.training_escape import TrainingEscape, _KeyboardEvent


def test_ignores_other_keys_key_releases_and_injected_escape():
    monitor = TrainingEscape()
    monitor._observe(0x0100, _KeyboardEvent(0x41, 0, 0, 10, 0))
    monitor._observe(0x0101, _KeyboardEvent(0x1B, 1, 0x80, 20, 0))
    monitor._observe(0x0100, _KeyboardEvent(0x1B, 1, 0x12, 30, 0))

    assert monitor.escape is None
    assert monitor.injected_escape["flags"] == 0x12
    assert monitor.injected_escape["event_time_ms"] == 30


def test_latches_first_non_injected_escape_key_down():
    monitor = TrainingEscape()
    monitor._observe(0x0100, _KeyboardEvent(0x1B, 1, 0, 10, 0))
    monitor._observe(0x0104, _KeyboardEvent(0x1B, 1, 0, 20, 0))

    assert monitor.escape == {"source": "win32_escape_keydown", "flags": 0,
                              "scan_code": 1, "event_time_ms": 10}
    assert monitor.injected_escape is None



def test_escape_closes_only_scoped_sdk_client_after_stopping_controller(monkeypatch, tmp_path):
    import json
    import subprocess
    from unittest.mock import Mock

    import pytest

    if not hasattr(subprocess, "CREATE_NO_WINDOW"):
        pytest.skip("The training window supervisor runs on Windows")
    from tools import observe_training_window as observer

    child = Mock(pid=427)
    child.poll.side_effect = [None, 1]

    def run(command, **kwargs):
        child.terminate.assert_called_once_with()
        child.wait.assert_called_once_with(timeout=8)
        assert json.loads(kwargs["input"]) == {
            "parent_pid": 427, "executable": str(tmp_path / "SmartCar.exe"),
        }
        assert ".CloseMainWindow()" in command[-1]
        return subprocess.CompletedProcess(command, 0, stdout="gentle_window_close\n")

    monkeypatch.setattr(observer.subprocess, "run", run)
    assert observer.stop_sdk_on_escape(child, tmp_path) == {
        "process_exit": "gentle_window_close", "controller_stopped": True,
    }


def test_escape_attempt_is_saved_without_scoring_or_advancing(monkeypatch, tmp_path):
    import json
    from pathlib import Path
    from types import SimpleNamespace

    import pytest

    pytest.importorskip("msvcrt")
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    import run_basic_unified

    args = SimpleNamespace(round=1, scene_id=None, launcher_pid=None, retry_startup=False, recheck_pending=False)
    profiles_file = tmp_path / "profiles.json"
    profiles_file.write_text("[]", encoding="utf-8")
    interrupted = {"attempt": "round-1/24/interrupted", "exit_code": 130}
    executed = []

    def run_profile(args, root, runtime, directory, revision, profile):
        executed.append(profile["id"])
        return 130, interrupted

    monkeypatch.setattr(run_basic_unified, "run_profile", run_profile)
    profiles = [{"id": sid, "mode": "sdk_client"} for sid in ("24", "25")]
    assert run_basic_unified.run_round(args, tmp_path, tmp_path, "revision", profiles, profiles_file, tmp_path) == 130
    checkpoint = json.loads((tmp_path / "checkpoint.json").read_bytes())
    assert executed == ["24"]
    assert checkpoint["scenes"] == {}
    assert checkpoint["operator_stops"] == {"24": [interrupted]}
