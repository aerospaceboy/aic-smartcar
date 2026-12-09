"""Run a pinned L4 training build and verify its actual platform settlement."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, matches, score_folder


SCENE = "lianxu4"
TIMEOUT_S = 1450
SCORE_CEILING = 1668.0  # Element ceilings plus the upper bound on the whole-run time bonus.
SCENE_VERSION = 12
SCENE_TREE_SHA256 = "441543fda0925dc07bd7f87eee307228a4c99e5e5449412a7071561f56af93e1"
CONTROLS = {
    "AIC_L4_CONTINUE_AFTER_TURN": "1",
    "AIC_L4_TRACK_SPEED_CAP": "1",
    "AIC_L4_TRACK_CLEARANCE_CAP": "1",
    "AIC_L4_ROLLING_BACKLOG": "1",
    "AIC_L4_PRETURN_FRESHNESS": "1",
    "AIC_L4_HIGH_SPEED_ROUTE": "1",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--authorized-training", action="store_true")
    parser.add_argument("--early-straight", action="store_true")
    args = parser.parse_args()
    root = args.main_repo.resolve(strict=True)
    if args.authorized_training and shutil.disk_usage(root).free < 15 * 1024**3:
        raise RuntimeError("Insufficient space for original L4 training evidence")
    sys.path.append(str(root / "tools"))
    from unified_regression_queue import scene_manifest, scene_registry

    revision = git(root, "rev-parse", args.revision + "^{commit}")
    runtime = checkout(root, revision, pinned=True, fresh=args.authorized_training)
    scene_dir, version = scene_registry({"scene": SCENE})
    if version != SCENE_VERSION or scene_manifest(scene_dir)["tree_sha256"] != SCENE_TREE_SHA256:
        raise ValueError("Installed L4 resource differs from the verified training resource")
    argv = ["--scene", SCENE, "--l4-clean-turn", "--continuous-recovery-probe", "guarded-l4-settlement-research",
            "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(TIMEOUT_S), "--settlement-wait", "18",
            "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", "l4-full-settlement"]
    attempt = root / "logs" / "l4-settlement-research" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    controls = CONTROLS | ({"AIC_L4_EARLY_STRAIGHT": "1"} if args.early_straight else {})
    result = supervise(args, SCENE, argv, controls, "l4-settlement-research", runtime,
                       attempt_dir=attempt, hard_wall_s=2 * TIMEOUT_S + 120, terminal_ack_s=30.0)
    if not args.authorized_training or result == 130:
        return result
    runs = list(attempt.glob("runs/*/summary.json"))
    if len(runs) == 1:
        summary = json.loads(runs[0].read_bytes())
        if summary["code_revision"] != revision or summary["scene"] != SCENE:
            raise ValueError("L4 run summary is not bound to the pinned revision")
        if git(runtime, "rev-parse", "HEAD") != revision or not matches(runtime, summary.get("code_file_sha256")):
            raise ValueError("L4 runtime source no longer matches the recorded fingerprint")
        receipt = score_folder(runs[0].parent, SCORE_CEILING)
        print(json.dumps({"run": runs[0].parent.name, "status": receipt["status"],
                          "score": receipt.get("score"), "source": receipt.get("source")}), flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
