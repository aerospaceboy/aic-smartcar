"""Exercise the clean-turn CLI and the real session validation before the SDK starts."""

import sys
from types import SimpleNamespace

import pytest

import run_scene
from aic import scene
from aic.l4_settlement import L4_SETTLEMENT_RESEARCH


class AtSimulatorLaunch(Exception):
    pass


def test_full_cli_reaches_simulator_launch(monkeypatch, tmp_path):
    def launch(key):
        assert key == "lianxu4"
        raise AtSimulatorLaunch

    monkeypatch.setenv("AIC_L4_CONTINUE_AFTER_TURN", "1")
    monkeypatch.setattr(sys, "argv", ["run_scene.py", "--scene", "lianxu4", "--l4-clean-turn",
                                      "--continuous-recovery-probe", L4_SETTLEMENT_RESEARCH])
    monkeypatch.setattr(run_scene, "subprocess", SimpleNamespace(run=lambda *args, **kw: None))
    monkeypatch.setattr(scene, "RUNS", tmp_path)
    monkeypatch.setattr(scene, "code_snapshot", dict)
    monkeypatch.setattr(scene, "launch_scene", launch)
    with pytest.raises(AtSimulatorLaunch):
        run_scene.main()


@pytest.mark.parametrize(("key", "task", "probe", "enabled"), [
    ("lianxu4", "", L4_SETTLEMENT_RESEARCH, "0"),
    ("lianxu4", "", "skip", "1"),
    ("lianxu4", "custom", L4_SETTLEMENT_RESEARCH, "1"),
    ("lianxu5", "", L4_SETTLEMENT_RESEARCH, "1"),
])
def test_unsupported_pair_fails_before_simulator(monkeypatch, key, task, probe, enabled):
    monkeypatch.setenv("AIC_L4_CONTINUE_AFTER_TURN", enabled)
    monkeypatch.setattr(scene, "code_snapshot", lambda: pytest.fail("unvalidated session reached startup"))
    with pytest.raises(ValueError):
        scene.SceneSession(key, task, continuous_recovery=probe, l4_clean_turn=True).run()
