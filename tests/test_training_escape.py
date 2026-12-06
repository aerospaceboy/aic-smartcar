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
