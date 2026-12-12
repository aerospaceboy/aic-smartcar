"""Run the unchanged basic scenarios alongside the four opt-in turning comparisons."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
TURN_IDS = {"05", "07", "08", "17"}
FROZEN = {"14":"pass14-research", "15":"pass15-research", "23":"park23-research", "25":"signal25-research"}


def run(candidate, ids, live):
    sys.path.insert(0, str(candidate/"tools"))
    from run_ring08 import supervise

    queue = json.loads((ROOT/"docs/unified-regression-25.json").read_bytes())
    rows = {r["id"]:r for r in queue["rows"] if r["id"].isdigit() and r["id"] not in TURN_IDS}
    if not ids:
        ids = ["01","02","16", *sorted((set(rows) | set(FROZEN))-{"01","02","16"})]
    if len(ids) != len(set(ids)) or set(ids) - set(rows) - set(FROZEN):
        raise ValueError("Use unique basic scenario IDs outside the four turning comparisons")
    manifest = ROOT/"logs"/"turn-regression"/("series-"+datetime.now().strftime("%Y%m%d-%H%M%S-%f")+".json")
    events = []
    if live:
        manifest.parent.mkdir(exist_ok=True, parents=True)
    for number in ids:
        frozen = number in FROZEN
        archive = ROOT/"logs"/FROZEN.get(number,"turn-regression")
        previous = set(archive.glob("*/runs/*_r1"))
        print(f"Starting {number}",flush=True)
        if frozen:
            command = [sys.executable, str(ROOT/"tools"/f"run_verified_pass{number}.py")]
            if live:
                command.append("--authorized-training")
            status = subprocess.run(command, cwd=ROOT).returncode
        else:
            row = rows[number]
            args = argparse.Namespace(main_repo=ROOT,authorized_training=live)
            status = supervise(args,row["scene"],row["argv"],{},"turn-regression")
        if live:
            created = sorted(set(archive.glob("*/runs/*_r1")) - previous)
            events.append({"id":number, "frozen_entry":frozen, "return_code":status,
                           "runs":[d.relative_to(ROOT).as_posix() for d in created]})
            manifest.write_text(json.dumps(events,ensure_ascii=False,indent=2)+"\n",encoding="utf8")
            print(events[-1],flush=True)
        if status:
            return status
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True, help="clean turning-candidate worktree")
    parser.add_argument("--ids", nargs="+")
    parser.add_argument("--authorized-training",action="store_true")
    args=parser.parse_args()
    raise SystemExit(run(args.candidate.resolve(strict=True), args.ids, args.authorized_training))
