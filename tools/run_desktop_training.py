"""Listen for one authorized scene launched from the official MetaPower training UI."""
import argparse
import math
from pathlib import Path

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, read, score_folder


SCENES = {
    "18": ("144729_shizilukoutongxing_r1", "shizilukoutongxing"),
    "19": ("150917_wubaohuzuozhuan_r1", "wubaohuzuozhuan"),
    "20": ("145052_youxingrenyouzhuan_r1", "youxingrenyouzhuan"),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--scene-id", choices=tuple(SCENES), required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--launcher-pid", type=int, required=True)
    parser.add_argument("--launcher-exe", type=Path, required=True)
    parser.add_argument("--authorized-training", action="store_true", required=True)
    parser.add_argument("--survey", action="store_true", help="Capture public inputs while holding P")
    parser.add_argument("--survey-seconds", type=float, default=7.0, help="Simulation duration of a stationary survey")
    parser.add_argument("--cruise", type=float, help="Measured candidate's legal cruise speed in m/s")
    args = parser.parse_args()
    if args.survey and (not math.isfinite(args.survey_seconds) or args.survey_seconds <= 0):
        parser.error("Survey duration must be a positive finite number")
    root = args.main_repo.resolve(strict=True)
    runtime = checkout(root, git(root, "rev-parse", args.revision + "^{commit}"))
    reference, scene = SCENES[args.scene_id]
    archive = root / "logs" / "desktop-training"
    previous = set(archive.glob("*/runs/*_r1"))
    launch = read(root / "logs" / "historical-launch-recovery.json")["runs"][reference]["argv"]
    argv = [item for item in launch[launch.index("run_scene.py") + 1:] if item != "--no-launch"]
    argv.append("--no-launch")
    environment = {}
    if not args.survey and args.scene_id in ("18", "19"):
        if not (runtime / "aic" / f"signal{args.scene_id}_release.py").is_file():
            raise ValueError(f"Drive only a scene {args.scene_id} candidate with live signal and clearance checks")
        environment[f"AIC_SIGNAL{args.scene_id}_RELEASE"] = "1"
        argv.extend(["--launch-mode", "plain", "--launch-throttle", "0.014"])
    if args.cruise is not None:
        if "--v-cruise" in argv:
            argv[argv.index("--v-cruise") + 1] = str(args.cruise)
        else:
            argv.extend(["--v-cruise", str(args.cruise)])
    status = supervise(args, scene, argv, environment, "desktop-training", runtime,
                       desktop=(args.launcher_pid, args.launcher_exe),
                       survey_seconds=args.survey_seconds if args.survey else None)
    if status or args.survey:
        return status
    results = set(archive.glob("*/runs/*_r1")) - previous
    if len(results) == 1:
        folder, = results
        if (folder / "summary.json").exists():
            receipt = score_folder(folder, 210)
            print(folder.name, receipt.get("score"), receipt["status"], flush=True)
    return status


if __name__ == "__main__":
    raise SystemExit(main())
