"""Run an original continuous road from a detached, fingerprinted candidate."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, matches, score_folder


# Appendix 2. Maximum element points, per-element acceleration bonuses and whole-road time bonus.
ROADS = {
    "lianxu": (9, "a50af0a5c4aa8691bc94355be459b5e375c9ce4e64de1faacb8245078707abc1", 600 + 50 + 18, 950),
    "lianxu2": (9, "dfbb513de1786cf180889353431b09cfa415add473a8d71cac6c719c1a179484", 800 + 70 + 21, 1350),
    "lianxu3": (12, "f459beac9eb7fc8b37083094a14d5522c98e95f2eff62352664fb21bdf535693", 1000 + 80 + 28.5, 1550),
    "lianxu5": (10, "07bc2c70fc90a3d8e449640233a26aeddd47ca75503c810cfde318caf35a72a6", 2000 + 140 + 81, 2700),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--scene", choices=ROADS, default="lianxu5")
    parser.add_argument("--authorized-training", action="store_true")
    parser.add_argument("--launcher-pid", type=int)
    parser.add_argument("--launcher-exe", type=Path)
    args = parser.parse_args()
    if (args.launcher_pid is None) != (args.launcher_exe is None):
        parser.error("Choose both the official launcher PID and the executable for desktop training")
    desktop = (args.launcher_pid, args.launcher_exe) if args.launcher_pid is not None else None
    root = args.main_repo.resolve(strict=True)
    scene = args.scene
    label = "l" + (scene.removeprefix("lianxu") or "1")
    expected_version, expected_hash, ceiling, timeout = ROADS[scene]
    archive = label + "-settlement-research"
    if args.authorized_training and shutil.disk_usage(root).free < 15 * 1024**3:
        raise RuntimeError("Insufficient space for continuous training evidence")
    sys.path.append(str(root / "tools"))
    from unified_regression_queue import scene_manifest, scene_registry

    revision = git(root, "rev-parse", args.revision + "^{commit}")
    runtime = checkout(root, revision, pinned=True, fresh=args.authorized_training)
    directory, version = scene_registry({"scene": scene})
    initial_manifest = scene_manifest(directory)

    def allowed(v, manifest):
        return ((v, manifest["tree_sha256"]) == (expected_version, expected_hash)
                or (scene == "lianxu2" and v == 9 and manifest["files"] == 231 and manifest["installed_bytes"] == 445251341
                    and manifest["tree_sha256"] == "0f970942075361431f6090f3f22ec0dd5dcad75d7ff59fe6825d6a79635c5720")
                or (scene == "lianxu5" and v == 11
                    and manifest["tree_sha256"] == "732af4fc2774d7e0c76415b4e1e6c54bf3b9ebc366e42512f2a02ef13a864b84"))

    if not allowed(version, initial_manifest):
        raise ValueError(f"Unexpected {scene} training resource")
    mode = "guarded-l5-settlement-research" if scene == "lianxu5" else "guarded-continuous-settlement"
    argv = ["--scene", scene, "--continuous-recovery-probe", mode,
            "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(timeout), "--settlement-wait", "12" if desktop else "18",
            "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", label + "-full-settlement"]
    if desktop:
        argv.append("--no-launch")
    attempt = root / "logs" / archive / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    def record_launched_resource(attempt_dir):
        actual, installed = scene_registry({"scene": scene})
        manifest = scene_manifest(actual)
        if not allowed(installed, manifest):
            raise ValueError(f"Official desktop launched an unexpected {scene} resource")
        (attempt_dir / "resource-at-launch.json").write_text(
            json.dumps({"version": installed, "manifest": manifest}), encoding="utf8")

    result = supervise(args, scene, argv, {}, archive, runtime, attempt_dir=attempt,
                       desktop=desktop, on_desktop_launch=record_launched_resource, hard_wall_s=2 * timeout + 120, terminal_ack_s=30.)
    if not args.authorized_training or result == 130:
        return result
    for summary_path in attempt.glob("runs/*/summary.json"):
        summary = json.loads(summary_path.read_bytes())
        if (summary["scene"] != scene or summary["code_revision"] != revision
                or git(runtime, "rev-parse", "HEAD") != revision or not matches(runtime, summary["code_file_sha256"])):
            raise ValueError(f"{scene} source fingerprint mismatch")
        launch = (json.loads((attempt / "resource-at-launch.json").read_bytes()) if desktop else
                  {"version": version, "manifest": initial_manifest})
        actual, installed = scene_registry({"scene": scene})
        if installed != launch["version"] or scene_manifest(actual) != launch["manifest"]:
            raise ValueError(f"{scene} resource changed during the run")
        receipt = score_folder(summary_path.parent, ceiling)
        print(json.dumps({"run": summary_path.parent.name, "status": receipt["status"],
                          "score": receipt.get("score"), "source": receipt.get("source")}), flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
