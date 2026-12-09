"""Run a pinned VLA candidate with original GUI receipts and the shared physical Escape supervisor."""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, matches, score_folder


RESOURCES = {
    "vla_TextNavParking": (2, "0c9f515a8a72d82a47e67561fb09dfffb6fa9db20870a69f8f4b04787e601505", 1100),
    "vla_TextNavParking_02": (3, "4365fb252cc855c9b6c85d5c49c84a78057a5f5249babc80d5f97845b09c334c", 1100),
    "vla_IllegalParkingDetection": (2, "445026dab3941525414a1a650f624329584a07a12ee8238a7608216ad8d635c8", 1200),
    "vla_ZoneComplianceCheck": (2, "d89441bd3dedd711ce3ec0ff7500d36367759aab76512b3e3ab51977b8d175ae", 1200),
    "vla_TextNavParking_03": (1, "5b2502202922384611badb0f292f1049c98838475d38253fe7490c087ce87930", 1000),
    "vla_TextNavParking_04": (2, "75db392b52d7d9599be2c23b771e0b73a6f2cb8e9658d423cf1f1a4039d9f511", 1000),
    "vla_IllegalParkingDetection_02": (2, "c1e44a470fbe359b9cc72eaf0c8e60701a600da360c156c9ed6f091997f7d2a5", 1000),
    "vla_IllegalParkingDetection_03": (2, "c4c879e519ae46083ebdea266b74bbf18ed94f4d2e5fbbe12a6c7eb8ac55217e", 1000),
    "vla_ZoneComplianceCheck_02": (3, "84f0fb0647a61736b7de91a05cf0608ddeee9e1b17e69e4ee9809332663b0fb4", 1000),
    "vla_ZoneComplianceCheck_03": (2, "1d839f2bbe255c9ce9035f43f78edac4cb7626b5b59a8c6f2fcb175f380a109e", 1000),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--scene", choices=RESOURCES, required=True)
    parser.add_argument("--authorized-training", action="store_true")
    parser.add_argument("--launcher-pid", type=int)
    parser.add_argument("--launcher-exe", type=Path)
    parser.add_argument("--seconds", type=int, default=112)
    parser.add_argument("--candidate-args", nargs=argparse.REMAINDER, default=[])
    args = parser.parse_args()
    if not 5 <= args.seconds <= 270:
        parser.error("Expected a bounded original VLA task")
    if (args.launcher_pid is None) != (args.launcher_exe is None):
        parser.error("Desktop training needs the official launcher PID and executable together")
    for field in args.candidate_args:
        if field.split("=")[0] in {"--scene", "--image", "--secs", "--settlement-wait", "--ocr-python", "--no-launch"}:
            parser.error("Use the supervisor to select the scene, runtime, and launch route")
    desktop = (args.launcher_pid, args.launcher_exe) if args.launcher_pid is not None else None
    root = args.main_repo.resolve(strict=True)
    sys.path.insert(0, str(root / "tools"))
    from unified_regression_queue import scene_manifest, scene_registry
    revision = git(root, "rev-parse", "--verify", args.revision + "^{commit}")
    runtime = checkout(root, revision, pinned=True, fresh=args.authorized_training)
    target, version = scene_registry({"scene": args.scene})
    fingerprint = scene_manifest(target)
    expected_v, expected_hash, ceiling = RESOURCES[args.scene]
    if (version, fingerprint["tree_sha256"]) != (expected_v, expected_hash):
        raise ValueError("VLA package differs from the registered training resource")
    ocr = Path(os.environ["LOCALAPPDATA"]) / "AIC2026/vla-ocr/Scripts/python.exe"
    argv = ["--scene", args.scene, "--secs", str(args.seconds), "--max-images", "95",
            "--ocr-python", str(ocr.resolve(strict=True)), "--settlement-wait", "12", *args.candidate_args]
    if desktop:
        argv.append("--no-launch")
    attempt = root / "logs" / "vla-settlement-research" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    result = supervise(args, args.scene, argv, {}, "vla-settlement-research", runtime,
                       attempt_dir=attempt, desktop=desktop, vla=True, hard_wall_s=args.seconds + 130)
    if not args.authorized_training or result == 130:
        return result
    for report in attempt.glob("runs/*/summary.json"):
        summary = json.loads(report.read_bytes())
        if (summary["scene"] != args.scene or summary.get("code_revision") != revision
                or git(runtime, "rev-parse", "HEAD") != revision or not matches(runtime, summary.get("code_file_sha256"))):
            raise ValueError("VLA run does not match its pinned source")
        if scene_manifest(target) != fingerprint:
            raise ValueError("VLA resource changed during the run")
        receipt = score_folder(report.parent, ceiling)
        print(json.dumps({"run": report.parent.name, "source": receipt.get("source"), "score": receipt.get("score"),
                          "status": receipt["status"], "sdk_event": summary.get("sdk_end"),
                          "http": summary.get("finish_request_http_statuses", [])}), flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
