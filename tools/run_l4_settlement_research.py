"""Run the isolated L4 experiment under the already verified Escape supervisor."""

import argparse
from datetime import datetime
from importlib.metadata import version
import json
import os
from pathlib import Path
import subprocess
import sys
import time


CANDIDATE = Path(__file__).resolve().parents[1]
TIMEOUT_S = 1450
STARTUP_WALL_S = 75


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--clean-turn", action="store_true", help="Evaluate the separate L4 no-skip turn trial")
    parser.add_argument("--authorized-training", action="store_true")
    args = parser.parse_args()
    main = args.main_repo.resolve(strict=True)
    sys.path.insert(0, str(main / "tools"))
    from unified_regression_queue import (
        TrainingEscape, archive_incomplete_player_log, child_argv, idle_ports, save, scene_manifest,
        scene_registry, stop_client,
    )

    argv = [
        "--scene", "lianxu4", "--continuous-recovery-probe", "guarded-l4-settlement-research",
        "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(TIMEOUT_S), "--settlement-wait", "18",
        "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", "l4-settlement-research",
    ]
    if args.clean_turn:
        argv[2:4] = ["--l4-clean-turn"]
        argv[-1] = "l4-clean-turn-research"
    row = {"scene": "lianxu4", "task": "lianxu4", "argv": argv}
    if not args.authorized_training:
        subprocess.run(child_argv(row, live=False), cwd=CANDIDATE, check=True)
        print("L4 research CLI validated offline; simulator and training ports untouched.")
        return

    scene_dir, scene_version = scene_registry(row)
    log_root = main / "logs" / "l4-settlement-research"
    log_root.mkdir(exist_ok=True)
    # Use the established shared lock as well as the live port check.
    lock = main / "logs" / "unified25-live" / "active"
    lock.parent.mkdir(exist_ok=True)
    lock.mkdir()
    try:
        idle_ports()
        attempt = log_root / datetime.now().strftime("%Y%m%d-%H%M%S")
        attempt.mkdir()
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=CANDIDATE, text=True).strip()
        env = {k: v for k, v in os.environ.items() if not k.startswith("AIC_")}
        env["AIC_RESULT_AUDIT"] = "1"
        env["AIC_L4_WIDE_SIGNAL_VIEW"] = "1"
        save(attempt / "config.json", {
            "candidate": revision, "source": str(CANDIDATE), "sdk_version": version("metacar"),
            "scene_version": scene_version, "scene_manifest": scene_manifest(scene_dir), "argv": argv,
            "environment": {k: v for k, v in env.items() if k.startswith("AIC_")},
        })
        stop_reason = None
        with TrainingEscape() as escape, (attempt / "launcher.log").open("wb") as output:
            if escape.check() is not None:
                save(attempt / "stop.json", {"reason": "operator_escape", "escape_event": escape.escape})
                return
            child = subprocess.Popen(child_argv(row, live=True, attempt=str(attempt), scene_root=str(scene_dir.parent)),
                                     cwd=CANDIDATE, stdout=output, stderr=subprocess.STDOUT, env=env)
            started = time.monotonic()
            try:
                while child.poll() is None:
                    if escape.check() is not None:
                        stop_reason = "operator_escape"
                        break
                    elapsed = time.monotonic() - started
                    if elapsed > TIMEOUT_S * 2 + STARTUP_WALL_S + 45:
                        stop_reason = "wall_budget"
                        break
                    if elapsed > STARTUP_WALL_S and not (attempt / "handshake.json").is_file():
                        stop_reason = "startup_watchdog"
                        break
                    time.sleep(.10)
            except KeyboardInterrupt:
                stop_reason = "operator_stop"
            except RuntimeError:
                stop_reason = "stop_monitor_unavailable"
            if stop_reason is not None or child.returncode:
                stop_client(attempt, child, scene_dir)
        archive_incomplete_player_log(attempt)
        result = {"stop_reason": stop_reason, "exit_code": child.returncode, "escape_event": escape.escape,
                  "injected_escape_event": escape.injected_escape,
                  "summaries": [str(path) for path in attempt.glob("runs/*/summary.json")]}
        save(attempt / "execution.json", result)
        print(json.dumps(result, ensure_ascii=False))
    finally:
        lock.rmdir()


if __name__ == "__main__":
    main()
