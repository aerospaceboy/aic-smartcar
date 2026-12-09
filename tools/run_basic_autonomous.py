"""Pin and run a resumable 01–27 real-GUI baseline for the best reproducible candidates."""
import argparse
import csv
import hashlib
import json
import msvcrt
import os
from pathlib import Path
import shutil
import subprocess
import sys
from uuid import uuid4

from observe_training_window import supervise
from training_worktrees import training_worktree_directory

TOOLS = Path(__file__).resolve().parent
FROZEN = {"08":"ring08-research", "14":"pass14-research", "15":"pass15-research",
          "23":"park23-research", "25":"signal25-research"}
TURN_REV = "0b94a73140ba8a3eba2b8715b61a88b856423efe"
TURN_REFERENCES = {"07":"195006", "17":"194910"}
FALLBACK_REV = "5ec458a039e68b5093179276a15b13e151eaa172"
PARSER_FLAGS = {"v_cruise":"--v-cruise", "a_lat_max":"--a-lat", "k_k":"--k-k",
                "smooth_window":"--smooth", "k_steer":"--k-steer", "turn_lookahead":"--turn-lookahead"}


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path,data):
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(data,ensure_ascii=False,indent=2)+"\n",encoding="utf8")
    pending.replace(path)


def git(root, *args):
    return subprocess.check_output(["git","-C",str(root),*args],encoding="utf8").strip()


def checkout(root, revision, *, pinned=False, fresh=False):
    listing = git(root, "worktree", "list", "--porcelain", "-z")
    if pinned:
        suffix = "-" + uuid4().hex[:12] if fresh else ""
        target = training_worktree_directory(listing) / f"aic-unified-runtime-{revision[:12]}{suffix}"
    else:
        target = training_worktree_directory(listing, "baselines") / f"aic-baseline-{revision[:10]}"
    for entry in listing.split("\0\0"):
        fields = dict(line.split(" ",1) for line in entry.split("\0") if " " in line)
        if fields.get("HEAD") == revision:
            tree = Path(fields["worktree"])
            if pinned and (tree != target or "detached" not in entry.split("\0")):
                continue
            if tree.is_dir() and (tree/"run_scene.py").exists() and not git(
                    tree, "status", "--porcelain", "--", "aic","run_scene.py","tools"):
                return tree
    git(root,"worktree","add","--detach","--no-checkout",str(target),revision)
    git(target,"sparse-checkout","set","--cone","aic","tools")
    git(target,"checkout","--detach",revision)
    return target


def matches(runtime, expected):
    if not expected:
        return False
    return all((runtime/file).is_file() and digest(runtime/file)==checksum for file, checksum in expected.items())


def argv_from_summary(summary, base_argv):
    settings = summary.get("run_settings")
    if not settings:
        return base_argv
    key = settings["task_key"]
    argv = ["--scene",summary["scene"],"--task",key,"--rounds","1","--no-record",
            "--tag",str(summary["tag"]),"--timeout",str(settings["requested_timeout_s"]),
            "--settlement-wait",str(settings["settlement_wait_s"]),
            "--launch-mode",summary["launch"]["mode"]]
    if summary["launch"]["mode"]=="plain":
        argv += ["--launch-throttle",str(summary["launch"]["plain_throttle"])]
    for name, flag in PARSER_FLAGS.items():
        argv += [flag,str(settings["parameters"][name])]
    return argv


def make_roster(root, keep_historical_turns=False):
    past = read(root/"TASK_QUEUE.json")
    recovery = read(root/"logs/historical-launch-recovery.json")["runs"]
    fallbacks = {r["id"]:r for r in read(root/"docs/unified-regression-25.json")["rows"]}
    rows = []
    for task in sorted((t for t in past["tasks"] if t["id"].isdigit()),key=lambda t:t["id"]):
        n, scene, historical = task["id"], task["scene"], task["evidence"]
        summary = read(root/"logs/runs"/historical/"summary.json")
        row = dict(id=n,scene=scene,name=task["name"],max=task["max"],history=task["official"],
                   reference=historical,revision=summary["code_revision"],mode="sdk")
        if n in FROZEN:
            row.update(mode="frozen",archive=FROZEN[n],source_verified=True)
        elif not keep_historical_turns and n in TURN_REFERENCES:
            run, = (root/"logs/turn-continuity-research").glob("*/runs/"+TURN_REFERENCES[n]+"*_r1")
            score = read(run/"auto_score.json") if (run/"auto_score.json").exists() else {}
            if score.get("score") == task["max"] and score.get("revision")==TURN_REV:
                row.update(mode="turn",revision=TURN_REV,reference=run.relative_to(root).as_posix(),
                           archive="turn-continuity-research",source_verified=True)
        if row["mode"]=="sdk":
            fallback = fallbacks[n]["argv"]
            recorded = recovery.get(historical,{}).get("argv")
            if recorded:
                argv = [v for v in recorded[recorded.index("run_scene.py")+1:] if v!="--no-launch"]
                if "--no-record" not in argv:
                    argv.append("--no-record")
            else:
                argv = argv_from_summary(summary,fallback)
            try:
                exact = matches(checkout(root,row["revision"]), summary.get("code_file_sha256"))
            except (OSError, subprocess.CalledProcessError):
                exact = False
            if not exact:
                row.update(revision=FALLBACK_REV,fallback_reason="historical source digest differs or unavailable")
                argv = fallback
            row.update(argv=argv, source_verified=exact)
        rows.append(row)
    if [r["id"] for r in rows] != [f"{n:02}" for n in range(1,28)]:
        raise ValueError("Incomplete first-pass roster")
    return rows


def score_folder(folder, ceiling):
    ocr_python = Path(os.environ["LOCALAPPDATA"])/"AIC2026/vla-ocr/Scripts/python.exe"
    python = ocr_python if ocr_python.is_file() else Path(sys.executable)
    env = dict(os.environ, PYTHONUTF8="1")
    result = subprocess.run([str(python),str(TOOLS/"verify_training_score.py"),str(folder),
                             "--ceiling",str(ceiling)],capture_output=True,encoding="utf8",env=env,timeout=75)
    receipt = folder/"auto_score.json"
    if result.returncode or not receipt.exists():
        return {"status":"verifier_error","score":None,"diagnostic":result.stderr[-500:]}
    return read(receipt)


def launch(root, row, job, number, live):
    opt = ["--authorized-training"] if live else []
    mode = row["mode"]
    if mode=="sdk":
        runtime = checkout(root,row["revision"])
        attempt = job/f"attempt-{number}"
        existing = sorted(attempt.glob("runs/*_r1"))
        if attempt.is_dir():
            done = attempt/"execution.json"
            if done.is_file():
                execution = read(done)
                status = 130 if execution.get("stop_reason")=="operator_escape" else (execution.get("exit_code") or 0)
                return status, existing
            if len(existing)==1 and (existing[0]/"summary.json").is_file():
                return 0, existing
            return 1, existing
        status = supervise(argparse.Namespace(main_repo=root,authorized_training=live),row["scene"],
                           row["argv"],{},"autonomous-basic",runtime,attempt_dir=attempt)
        return status,sorted(attempt.glob("runs/*_r1"))
    archive = root/"logs"/row["archive"]
    if mode=="frozen":
        command = [sys.executable,str(root/"tools"/f"run_verified_pass{row['id']}.py"),*opt]
        cwd = root
    else:
        cwd = checkout(root,row["revision"])
        command = [sys.executable,str(cwd/"tools/run_turn_continuity.py"),"--main-repo",str(root),
                   "--scene-id",row["id"],"--policy","continuous",*opt]
    previous = set(archive.glob("*/runs/*_r1"))
    status = subprocess.run(command,cwd=cwd,check=False).returncode
    return status,sorted(set(archive.glob("*/runs/*_r1"))-previous)


def facts(folder):
    if not folder:
        return {}
    summary = read(folder/"summary.json")
    config = folder.parent.parent/"config.json"
    runtime = read(config) if config.is_file() else {}
    evidence = summary["acceptance"]
    return {
        "source_revision":summary.get("code_revision"),
        "source_file_sha256":summary.get("code_file_sha256"),
        "scene_version":runtime.get("scene_version"),"sdk_version":runtime.get("sdk_version"),
        "argv":runtime.get("argv"),"settings":summary.get("run_settings"),
        "settlement":summary["settlement"],"vehicle_arrived":summary.get("arrived"),
        "time_s":summary.get("task_time_s"), "route_length_m":summary.get("route_length_m"),
        "route_progress_m":summary.get("progress_end_m"),"max_speed_mps":summary.get("max_speed_mps"),
        "acceleration_mps2":[summary.get("a_min"),summary.get("a_max")],
        "accel_excess_frames":summary.get("a_over_5"),"scenario_evidence":evidence,
        "original_windows":[p.name for p in sorted(folder.glob("original-window-*.png"))],
        "telemetry_csv_sha256":digest(folder/"frames.csv") if (folder/"frames.csv").exists() else None,
    }


def board(base, rows, outcomes):
    fields = ("id","name","max","history","evaluated_training_score","check","version",
              "natural_end","time_s","accel_excess_frames","run","status")
    path=base/"scoreboard.csv"
    temporary=path.with_suffix(".tmp")
    with temporary.open("w",newline="",encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle,fieldnames=fields)
        writer.writeheader()
        for row in rows:
            outcome=outcomes.get(row["id"],{})
            result=outcome.get("facts",{})
            source=outcome.get("score",{})
            writer.writerow(dict(id=row["id"],name=row["name"],max=row["max"],history=row["history"],
                                 evaluated_training_score=source.get("score"),check=source.get("source"),
                                 version=result.get("source_revision",row["revision"]),
                                 natural_end=(result.get("settlement",{}).get("sdk_event")=="platform_end") if result else None,
                                 time_s=result.get("time_s"),accel_excess_frames=result.get("accel_excess_frames"),
                                 run=outcome.get("run"),status=outcome.get("status","queued")))
    temporary.replace(path)


def execute(args):
    root = args.main_repo.resolve(strict=True)
    if not args.series or any(ch not in "abcdefghijklmnopqrstuvwxyz0123456789-" for ch in args.series):
        raise ValueError("Series must be a local alphanumeric ID")
    base=root/"logs/autonomous-basic"/args.series
    base.mkdir(parents=True,exist_ok=True)
    roster=base/"roster.json"
    status_file=base/"checkpoint.json"
    with (base/"coordinator.lock").open("a+b") as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        rows = read(roster) if roster.exists() else make_roster(root,args.historical_turns)
        if not roster.exists():
            write(roster,rows)
        outcomes=read(status_file) if status_file.exists() else {}
        if not args.authorized_training:
            print("Roster:",roster,flush=True)
            for row in rows:
                print(row["id"],row["scene"],row["mode"],row["revision"][:7],flush=True)
            return 0
        board(base,rows,outcomes)
        for row in rows:
            sid=row["id"]
            if sid in outcomes:
                if outcomes[sid]["status"]=="interrupted":
                    print("The physical Esc stop is latched in this series",flush=True)
                    return 130
                continue
            if shutil.disk_usage(root).free < 15*1024**3:
                print("Insufficient space for new evidence",flush=True)
                return 1
            print("Starting",sid,row["name"],row["revision"][:7],flush=True)
            job=base/sid
            job.mkdir(exist_ok=True)
            evidence=[]
            receipt={}
            data={}
            out=None
            for retry in (1,2):
                try:
                    rc, folders=launch(root,row,job,retry,True)
                except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                    if "busy" in str(exc) or isinstance(exc, FileExistsError):
                        raise
                    rc,folders=1,[]
                    evidence.append({"runner_error":f"{type(exc).__name__}: {exc}"})
                folder=folders[0] if len(folders)==1 and (folders[0]/"summary.json").exists() else None
                out=folder.relative_to(root).as_posix() if folder else None
                evidence.append({"return_code":rc,"run":out,"attempts":len(folders)})
                if folder:
                    data=facts(folder)
                    try:
                        receipt=score_folder(folder,row["max"])
                    except (OSError,subprocess.SubprocessError) as exc:
                        receipt={"status":"verifier_error","error":str(exc)}
                    if data["source_revision"] != row["revision"]:
                        receipt.update(score=None,source=None,status="runtime_revision_mismatch")
                if rc==130 or folder:
                    break
            score=receipt.get("score")
            outcome=("interrupted" if rc==130 else "verified_full" if score==row["max"]
                     else "verified_below_ceiling" if score is not None
                     else "score_pending" if data.get("settlement",{}).get("sdk_event")=="platform_end"
                     else "scenario_incomplete" if data else "startup_unresolved")
            outcomes[sid]=dict(status=outcome,attempts=evidence,run=out,facts=data,score=receipt)
            write(status_file,outcomes)
            board(base,rows,outcomes)
            print(sid,outcome,score,out,flush=True)
            if rc==130:
                return rc
    return 0


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo",required=True,type=Path)
    parser.add_argument("--series",default="first-pass")
    parser.add_argument("--historical-turns",action="store_true")
    parser.add_argument("--authorized-training",action="store_true")
    raise SystemExit(execute(parser.parse_args()))
