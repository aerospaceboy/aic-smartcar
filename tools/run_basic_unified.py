"""Run the pinned 01–27 basic driving profiles from one Git revision."""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path

from observe_training_window import supervise
from run_basic_autonomous import checkout, digest, git, read, score_folder, write


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--round", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--scene-id", action="append", choices=tuple(f"{n:02}" for n in range(1, 28)))
    parser.add_argument("--launcher-pid", type=int)
    parser.add_argument("--launcher-exe", type=Path)
    parser.add_argument("--survey-merge", action="store_true", help="Archive public merge geometry while parked")
    parser.add_argument("--authorized-training", action="store_true", required=True)
    args = parser.parse_args()
    if (args.launcher_pid is None) != (args.launcher_exe is None):
        parser.error("Supply both official launcher PID and executable")
    if args.survey_merge and (args.scene_id or args.launcher_pid is not None):
        parser.error("The parked merge survey selects its own scene and SDK launcher")
    return args


def run_profile(args, root, runtime, directory, revision, profile):
    from unified_regression_queue import scene_registry

    sid, scene = profile["id"], profile["scene"]
    if (git(runtime, "rev-parse", "HEAD") != revision
            or git(runtime, "rev-parse", "--abbrev-ref", "HEAD") != "HEAD"
            or git(runtime, "status", "--porcelain", "--", "aic", "run_scene.py", "tools")):
        raise ValueError(f"Scene {sid} runtime no longer matches its pinned commit")
    _, version = scene_registry({"scene": scene})
    if profile["scene_version"] is not None and version != profile["scene_version"]:
        raise ValueError(f"Scene {sid} resource version changed: {version}")
    attempt_dir = directory / sid / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    argv = list(profile["argv"])
    tag = f"basic-unified-r{args.round}-{sid}"
    if "--tag" in argv:
        argv[argv.index("--tag") + 1] = tag
    else:
        argv.extend(["--tag", tag])
    desktop = (args.launcher_pid, args.launcher_exe) if profile["mode"] == "official_desktop" else None
    print(f"{sid} {scene} {revision[:12]} {attempt_dir}", flush=True)
    status = supervise(args, scene, argv, profile["env"], "basic-unified", runtime,
                       attempt_dir=attempt_dir, desktop=desktop)
    evidence = {"attempt": attempt_dir.relative_to(root).as_posix(), "exit_code": status}
    runs = list((attempt_dir / "runs").glob("*_r1"))
    if len(runs) != 1 or not (runs[0] / "summary.json").is_file():
        return status, evidence
    run, = runs
    summary = read(run / "summary.json")
    if summary["code_revision"] != revision or summary["scene"] != scene:
        raise ValueError(f"Scene {sid} ran unexpected code or scene")
    receipt = score_folder(run, profile["ceiling"])
    config = read(attempt_dir / "config.json")
    if config["candidate"] != revision or config["argv"] != argv:
        raise ValueError(f"Scene {sid} launch evidence differs from the pinned profile")
    acceptance = summary["acceptance"]
    evidence.update({
        "run": run.relative_to(root).as_posix(), "receipt": receipt,
        "scene_version": config["scene_version"], "scene_manifest": config["scene_manifest"],
        "time_s": summary["task_time_s"], "accel_excess": summary["a_over_5"],
        "forbidden_overlap": acceptance.get("full_footprint_line_overlap_frames", {}),
        "participant_overlap": acceptance.get("nearby_traffic_observations", {}).get("footprint_overlap_frames_by_type", {}),
    })
    observed_resource = profile.get("scene_manifest")
    if observed_resource and evidence["scene_manifest"] != observed_resource:
        evidence["resource_changed"] = True
    return status, evidence


def main():
    import sys

    args = arguments()
    root = args.main_repo.resolve(strict=True)
    sys.path.insert(0, str(root / "tools"))
    revision = git(root, "rev-parse", args.revision + "^{commit}")
    runtime = checkout(root, revision, pinned=True)
    profile_path = runtime / "aic/basic_profiles.json"
    profiles = read(profile_path)
    if [item["id"] for item in profiles] != [f"{n:02}" for n in range(1, 28)]:
        raise ValueError("The unified profile list must contain all 27 scenes in order")
    if args.survey_merge:
        scene = profiles[25]["scene"]
        attempt = root / "logs" / "basic-unified" / revision[:12] / "merge-survey" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        argv = ["--scene", scene, "--rounds", "1", "--no-record", "--timeout", "6", "--settlement-wait", "2"]
        return supervise(args, scene, argv, {}, "basic-unified", runtime, attempt_dir=attempt, survey_seconds=2.0)
    directory = root / "logs" / "basic-unified" / revision[:12] / f"round-{args.round}"
    directory.mkdir(parents=True, exist_ok=True)
    checkpoint = directory / "checkpoint.json"
    binding = {"revision": revision, "profiles_sha256": digest(profile_path), "round": args.round}
    state = read(checkpoint) if checkpoint.is_file() else {**binding, "scenes": {}}
    if any(state[key] != value for key, value in binding.items()):
        raise ValueError("Round checkpoint belongs to another revision or profile set")
    selected = set(args.scene_id or [])
    for profile in profiles:
        sid = profile["id"]
        if (selected and sid not in selected) or sid in state["scenes"]:
            continue
        if profile["mode"] == "official_desktop" and (args.launcher_pid is None or len(selected) != 1):
            print(f"Scene {sid} requires selecting its official training launch", flush=True)
            return 0
        status, record = run_profile(args, root, runtime, directory, revision, profile)
        if status == 130:
            return status
        state["scenes"][sid] = record
        write(checkpoint, state)
        receipt = record.get("receipt", {})
        print(sid, receipt.get("status"), receipt.get("score"), record.get("forbidden_overlap"), flush=True)
    verified = [r["receipt"]["score"] for r in state["scenes"].values()
                if r.get("receipt", {}).get("status") == "verified"]
    print(f"Verified {len(verified)}/27, score {sum(verified):.2f}/4070", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
