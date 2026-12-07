"""Supervise one reproducible scene 21 trial with isolated low-speed parking control."""
import argparse
from pathlib import Path

from observe_training_window import supervise
from run_basic_autonomous import argv_from_summary, checkout, git, read, score_folder

BASELINE = "181836_chunzhichedaoboche_r1"
SCENE = "chunzhichedaoboche"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo",type=Path,required=True)
    parser.add_argument("--revision",required=True)
    parser.add_argument("--authorized-training",action="store_true")
    options = parser.parse_args()
    root = options.main_repo.resolve(strict=True)
    revision = git(root,"rev-parse",options.revision+"^{commit}")
    runtime = checkout(root,revision)
    if not (runtime/"aic/park21_service.py").exists():
        raise ValueError("The selected candidate does not provide the isolated vertical-parking controller")
    summary = read(root/"logs/runs"/BASELINE/"summary.json")
    argv = argv_from_summary(summary,[])
    argv[argv.index("--tag")+1] = "park21-service"
    argv[argv.index("--timeout")+1] = "200.0"
    archive = root/"logs/park21-research"
    previous = set(archive.glob("*/runs/*_r1"))
    status = supervise(options,SCENE,argv,{"AIC_PARK21":"1"},"park21-research",runtime)
    if status or not options.authorized_training:
        return status
    new = set(archive.glob("*/runs/*_r1"))-previous
    if len(new)==1:
        folder, = new
        if (folder/"summary.json").exists():
            receipt = score_folder(folder,210)
            print(folder.name,receipt.get("score"),receipt["status"],flush=True)
    return status


if __name__=="__main__":
    raise SystemExit(main())
