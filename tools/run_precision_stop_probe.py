"""Test the existing StopTask terminal deceleration parameter in one isolated training process."""
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import sys


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    staged = Path(sys.argv[1]).resolve()
    project = Path(sys.argv[2]).resolve()
    run_id, *flags = sys.argv[3:]
    scene = "shangxiapotingche"
    if run_id != "16" or flags[:2] != ["--scene", scene] or "--task" in flags:
        raise ValueError("Expected the original scenario 16 StopTask")
    entry = staged / "extension_queue.py"
    reference = project / "logs/sprint-extension-5ec458a-launch.py"
    if entry.read_bytes() != reference.read_bytes():
        raise ValueError("Staged wrapper differs from the archived wrapper")
    sys.path.insert(0, str(staged))
    from aic.tasks import StopTask
    from aic.scene import code_snapshot

    snapshot = code_snapshot()
    expected = json.loads((project / "logs/sprint-extension-5ec458a-input.json").read_bytes())["source"]
    if snapshot != expected:
        raise ValueError("Unexpected runtime source snapshot")
    parameter = float(os.environ["AIC_PRECISION_STOP_DECEL"])
    baseline = StopTask.a_stop
    if not math.isfinite(parameter) or not 0 < parameter < baseline:
        raise ValueError("The requested experiment is a reduction of the existing terminal deceleration")
    settings = {"parameter": "StopTask.a_stop", "units": "m/s^2", "default": baseline, "value": parameter,
                "driver_revision": snapshot["revision"], "probe_sha256": sha(Path(__file__)),
                "original_wrapper_sha256": sha(entry), "scene": scene}
    print("[process-local training parameter]", json.dumps(settings), flush=True)
    runs = project / "logs/runs"
    before = set(runs.glob(f"*_{scene}_r1"))
    StopTask.a_stop = parameter
    sys.argv = [str(entry), str(project), run_id, *flags]
    try:
        runpy.run_path(str(entry), run_name="__main__")
    finally:
        StopTask.a_stop = baseline
        new = set(runs.glob(f"*_{scene}_r1")) - before
        if len(new) == 1:
            folder = new.pop()
            (folder / "trial_parameter.json").write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
