"""Reproduce the source- and parameter-matched scene 27 training candidate."""
import argparse
from pathlib import Path

from observe_training_window import supervise
from run_basic_autonomous import checkout, git, matches, read

REVISION = "e27cc5f169ac4ca8620e44ffde7412e8dd035679"
HISTORY = "150021_cheliangqiechu_r1"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo",type=Path,required=True)
    parser.add_argument("--authorized-training",action="store_true")
    options = parser.parse_args()
    root = options.main_repo.resolve(strict=True)
    runtime = checkout(root,REVISION)
    summary = read(root/"logs/runs"/HISTORY/"summary.json")
    if not matches(runtime,summary["code_file_sha256"]) or git(runtime,"rev-parse","HEAD")!=REVISION:
        raise ValueError("Scene 27 checkout does not match the archived full-score runtime")
    record = read(root/"logs/historical-launch-recovery.json")["runs"][HISTORY]
    argv = record["argv"][record["argv"].index("run_scene.py")+1:]
    print(f"Scene 27 | {REVISION} | {runtime}",flush=True)
    return supervise(options,"cheliangqiechu",argv,{},"autonomous-basic/replay27",runtime)


if __name__=="__main__":
    raise SystemExit(main())
