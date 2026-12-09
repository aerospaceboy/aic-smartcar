"""Run the original L5 training scenario from a detached, fingerprinted candidate."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, matches, score_folder


SCENE = "lianxu5"
RESOURCE = (10, "07bc2c70fc90a3d8e449640233a26aeddd47ca75503c810cfde318caf35a72a6")
# Rules, appendix 2, pp. 15–16 and 28–31. 2000 element points, 14 bonuses, 810s.
SCORE_CEILING = 2000 + 14 * 10 + .1 * 810
TIMEOUT_S = 2700


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--authorized-training", action="store_true")
    parser.add_argument("--launcher-pid", type=int)
    parser.add_argument("--launcher-exe", type=Path)
    args = parser.parse_args()
    if (args.launcher_pid is None) != (args.launcher_exe is None):
        parser.error("Choose both the official launcher PID and the executable for desktop training")
    desktop = (args.launcher_pid, args.launcher_exe) if args.launcher_pid is not None else None
    root = args.main_repo.resolve(strict=True)
    if args.authorized_training and shutil.disk_usage(root).free < 15 * 1024**3:
        raise RuntimeError("Insufficient space for original L5 evidence")
    sys.path.append(str(root / "tools"))
    from unified_regression_queue import scene_manifest, scene_registry

    revision = git(root, "rev-parse", args.revision + "^{commit}")
    runtime = checkout(root, revision, pinned=True)
    directory, version = scene_registry({"scene": SCENE})
    initial_manifest = scene_manifest(directory)

    def allowed(v, manifest):
        return (v, manifest["tree_sha256"]) == RESOURCE or v == 11

    if not allowed(version, initial_manifest):
        raise ValueError("Installed L5 training resource differs from the recorded version")
    argv = ["--scene", SCENE, "--continuous-recovery-probe", "guarded-l5-settlement-research",
            "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(TIMEOUT_S), "--settlement-wait", "12" if desktop else "18",
            "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", "l5-full-settlement"]
    if desktop:
        argv.append("--no-launch")
    attempt = root / "logs" / "l5-settlement-research" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    def record_launched_resource(attempt_dir):
        actual, installed = scene_registry({"scene": SCENE})
        manifest = scene_manifest(actual)
        if not allowed(installed, manifest):
            raise ValueError("Official desktop launched an unexpected L5 resource")
        (attempt_dir / "resource-at-launch.json").write_text(
            json.dumps({"version": installed, "manifest": manifest}), encoding="utf8")

    result = supervise(args, SCENE, argv, {}, "l5-settlement-research", runtime, attempt_dir=attempt,
                       desktop=desktop, on_desktop_launch=record_launched_resource, hard_wall_s=2 * TIMEOUT_S + 120, terminal_ack_s=30.)
    if not args.authorized_training or result == 130:
        return result
    for summary_path in attempt.glob("runs/*/summary.json"):
        summary = json.loads(summary_path.read_bytes())
        if (summary["scene"] != SCENE or summary["code_revision"] != revision
                or git(runtime, "rev-parse", "HEAD") != revision or not matches(runtime, summary["code_file_sha256"])):
            raise ValueError("L5 run does not match the source fingerprint of the pinned candidate")
        launch = (json.loads((attempt / "resource-at-launch.json").read_bytes()) if desktop else
                  {"version": version, "manifest": initial_manifest})
        actual, installed = scene_registry({"scene": SCENE})
        if installed != launch["version"] or scene_manifest(actual) != launch["manifest"]:
            raise ValueError("L5 resource changed after launch; settlement attribution requires review")
        receipt = score_folder(summary_path.parent, SCORE_CEILING)
        print(json.dumps({"run": summary_path.parent.name, "status": receipt["status"],
                          "score": receipt.get("score"), "source": receipt.get("source")}), flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
