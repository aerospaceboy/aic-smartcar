"""Offline-first queue for the 25 archived score scenes on one pinned runtime."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
from hashlib import sha256
from importlib.metadata import version
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

from snapshot_training_environment import digest, scene_manifest
from training_escape import TrainingEscape


ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
REVISION = "5ec458a039e68b5093179276a15b13e151eaa172"
SCENE_ID = re.compile(r"(?:\d{2}|L[1-3])")
HTTP_400 = re.compile(r"HTTP(?:/[\d.]+)?\s*400|\b400\s+Bad Request", re.I)
CHILD = r"""
import json, os, pathlib, sys
from types import SimpleNamespace
cfg = json.loads(sys.argv[1])
if not cfg["live"]:
    def offline(event, args):
        if event in {"socket.connect", "socket.bind", "subprocess.Popen", "os.system", "os.startfile"}:
            raise RuntimeError("Offline queue attempted " + event)
    sys.addaudithook(offline)
sys.path.insert(0, str(pathlib.Path.cwd()))
import aic.scene as scene
from aic.tasks import REGISTRY
from aic.continuous import CONTINUOUS_KEYS, CONTINUOUS_PARK_AUDIT_SCENES
import run_scene
sys.argv = ["run_scene.py", *cfg["argv"]]
if not cfg["live"]:
    def parsed(args, **kwargs):
        assert args == ["taskkill", "/IM", "SmartCar.exe", "/F"]
        task = cfg["task"]
        parking_adapters = {"park-marking-lead", "park-parallel-adjust", "park-slope-parallel-adjust"}
        if (task not in REGISTRY and task not in CONTINUOUS_KEYS and task not in CONTINUOUS_PARK_AUDIT_SCENES
                and task not in parking_adapters):
            raise ValueError("Unknown task; pinned runner would silently fall back: " + task)
        sys.exit(0)
    run_scene.subprocess = SimpleNamespace(run=parsed)
else:
    import subprocess, time
    dest = pathlib.Path(cfg["attempt"])
    if scene.SCENES_ROOT.resolve() != pathlib.Path(cfg["scene_root"]).resolve():
        raise RuntimeError("Pinned launcher resolves to a different installed scene root")
    def mark(name, value):
        temp = dest / (name + ".tmp")
        temp.write_text(json.dumps(value), encoding="utf-8")
        temp.replace(dest / (name + ".json"))
    original_launch = scene.launch_scene
    def tracked_launch(key):
        log = scene.PLAYER_LOG
        prior = log.stat() if log.is_file() else None
        mark("log_start", {"path": str(log), "previous_mtime_ns": prior.st_mtime_ns if prior else None,
                           "started_ns": time.time_ns()})
        proc = original_launch(key)
        mark("client", {"pid": proc.pid, "parent_pid": os.getpid()})
        return proc
    original_api = scene.SceneAPI
    class ObservedAPI(original_api):
        def connect(self):
            connection = super().connect()
            mark("handshake", {"connected": True})
            return connection
    def guarded_startup_cleanup(args, **kwargs):
        # CLI's initial global cleanup is only a no-op when nothing is running.
        assert args == ["taskkill", "/IM", "SmartCar.exe", "/F"]
        check = subprocess.run(["tasklist", "/FI", "IMAGENAME eq SmartCar.exe", "/FO", "CSV", "/NH"],
                               capture_output=True, check=True)
        if b'"smartcar.exe"' in check.stdout.lower():
            raise RuntimeError("Shared training client appeared during launch")
        return SimpleNamespace(returncode=0)
    scene.SceneAPI = ObservedAPI
    scene.launch_scene = tracked_launch
    scene.RUNS = run_scene.RUNS = dest / "runs"
    run_scene.subprocess = SimpleNamespace(run=guarded_startup_cleanup)
raise SystemExit(run_scene.main())
"""


def read(path):
    return json.loads(path.read_bytes())


def save(path, data):
    path.write_bytes((json.dumps(data, ensure_ascii=False, indent=2) + "\n").encode("utf-8"))


def create_queue():
    roster = read(LOGS / "unified-training-5ec458a-roster25.json")
    originals = read(LOGS / "historical-launch-recovery.json")["runs"]
    pinned = read(LOGS / "sprint-final-5ec458a-launch.json")["queue"]
    environment = read(LOGS / "environment-afc04bd.json")
    scene_index = {row["id"]: row for row in roster["scenes"]}
    with (ROOT / "SCOREBOARD.csv").open(encoding="utf-8-sig", newline="") as handle:
        ceilings = {row["编号"]: float(row["理论满分"]) if row["理论满分"] else None
                    for row in csv.DictReader(handle)}
    order = ["01", "18", "17"] + [sid for sid in scene_index if sid.isdigit() and sid not in {"01", "18", "17"}]
    order += ["L1", "L2", "L3"]
    if len(order) != 25 or set(order) != set(scene_index) or roster["baseline"]["revision"] != REVISION:
        raise ValueError("Unexpected frozen roster")
    rows = []
    for sid in order:
        record = scene_index[sid]
        scene = record["scene"]
        history = record["historical"]
        proof = history["roster_original_proof"]
        if sid in pinned:
            options = pinned[sid]["run_scene_args"]
            origin = "exact_config_of_verified_5ec458a_run"
        elif sid == "17":
            previous, = record["same_source_live_runs"]
            settings = previous["settings"]["run_settings"]
            p = settings["parameters"]
            options = ["--scene", scene, "--task", settings["task_key"],
                       "--timeout", str(settings["requested_timeout_s"]),
                       "--settlement-wait", str(settings["settlement_wait_s"]),
                       "--v-cruise", str(p["v_cruise"]), "--a-lat", str(p["a_lat_max"]), "--k-k", str(p["k_k"]),
                       "--smooth", str(p["smooth_window"]), "--k-steer", str(p["k_steer"]),
                       "--turn-lookahead", str(p["turn_lookahead"])]
            origin = "exact_driving_settings_of_184617_same_source_score_missing"
        else:
            historical = originals[proof["run"]]["argv"]
            entry = next(i for i, arg in enumerate(historical) if Path(arg).name == "run_scene.py")
            options = historical[entry + 1:]
            origin = "historical_flags_on_pinned_runtime"
        pairs = {}
        for option in {"--scene", "--task", "--timeout", "--settlement-wait", "--launch-mode", "--rounds", "--tag"}:
            if option in options:
                pairs[option] = options[options.index(option) + 1]
        if pairs["--scene"] != scene or pairs.get("--rounds", "1") != "1":
            raise ValueError(f"Wrong scene or batch settings for {sid}")
        flags = iter(options)
        # A consistent launcher needs an automatically spawned, trackable client.
        selected = []
        for flag in flags:
            if flag in {"--tag", "--rounds"}:
                next(flags)
            elif flag not in {"--no-launch", "--no-record"}:
                selected.append(flag)
        selected.extend(("--rounds", "1", "--no-record", "--tag", f"unified25-{sid}"))
        if "--launch-mode" not in pairs:
            selected.extend(("--launch-mode", "pulse"))
        training_reference = history["roster_training_score"]
        verified = [r["score_evidence"] for r in record["same_source_live_runs"] if r["score_evidence"]]
        rows.append({
            "id": sid, "scene": scene, "task": pairs.get("--task", scene), "argv": selected, "configuration_source": origin,
            "changed_launch_mode": "--no-launch" in options,
            "historical_reference_training_score": training_reference, "historical_score_evidence": proof,
            "theoretical_training_ceiling": ceilings[sid],
            "previous_same_source_training_scores": verified, "previous_same_source_outcome": record["same_source_outcome"],
            "session_stop": {"startup_wall_s": 110, "hard_wall_s": 110 + 2 * max(float(pairs.get("--timeout", 0)), 200)
                             + float(pairs.get("--settlement-wait", 8)) + 55,
                             "startup_failure_attempt_limit": 2 if sid == "18" else 1},
            "installed_snapshot_reference": environment["scenes"][scene],
            "result": {"run_id": None, "training_score": None, "stability_accepted": False, "formal_score": None},
        })
    return {"historical_checkpoint": "4e1056e", "candidate": REVISION, "source_hashes": roster["baseline"]["original_runtime_file_sha256"],
            "source_manifest_sha256": roster["baseline"]["source_manifest_sha256"], "historical_training_sum": 4680,
            "prior_same_source_verified_subtotal": 1020, "sdk_version": "0.4.0", "python_version": "3.11.18", "rows": rows}


def candidate_checks(candidate, queue):
    revision = subprocess.check_output(["git", "-C", str(candidate), "rev-parse", "HEAD"], text=True).strip()
    files = [candidate / "run_scene.py", *(candidate / "aic").glob("*.py")]
    observed = {f.relative_to(candidate).as_posix(): digest(f) for f in files}
    if revision != queue["candidate"] or observed != queue["source_hashes"]:
        raise ValueError("Candidate checkout or runtime bytes do not match 5ec458a")
    if version("metacar") != queue["sdk_version"] or ".".join(map(str, sys.version_info[:3])) != queue["python_version"]:
        raise ValueError("Use the pinned aic2026 Python and SDK")
    for line in (ROOT / "requirements.txt").read_text(encoding="utf-8").splitlines():
        if "==" in line and not line.startswith("#"):
            name, expected = line.split("==", 1)
            if version(name) != expected:
                raise ValueError(f"Training dependency version mismatch: {name}")


def scene_registry(row):
    base = Path(os.environ["APPDATA"]) / "com.i-mylab.metapower-desktop/car"
    scene = row["scene"]
    installed = read(base / "downloaded-scenes.json")[scene]
    if installed["scene"] != scene or not (base / "scenes" / scene / "SmartCar.exe").is_file():
        raise ValueError(f"Wrong or missing scene package: {scene}")
    return base / "scenes" / scene, installed["version"]


def child_argv(row, **config):
    return [sys.executable, "-I", "-B", "-X", "utf8", "-c", CHILD, json.dumps(
        {"argv": row["argv"], "task": row["task"], **config}, ensure_ascii=False)]


def package_matches(row, package):
    archived = row["installed_snapshot_reference"]
    return all(archived[key] == value for key, value in package.items())


def check(queue, candidate, verify_package_bytes=False):
    candidate_checks(candidate, queue)
    checks = []
    for row in queue["rows"]:
        folder, installed = scene_registry(row)
        result = subprocess.run(child_argv(row, live=False), cwd=candidate, capture_output=True, timeout=25,
                                encoding="utf-8", errors="replace")
        if result.returncode:
            raise ValueError(f"{row['id']} candidate CLI validation failed: {result.stderr.strip()}")
        version_matches = installed == row["installed_snapshot_reference"]["version"]
        bytes_match = package_matches(row, scene_manifest(folder)) if verify_package_bytes else None
        checks.append((row["id"], version_matches, bytes_match))
    return checks


def idle_ports():
    active = subprocess.check_output(["tasklist", "/FI", "IMAGENAME eq SmartCar.exe", "/FO", "CSV", "/NH"])
    sockets = subprocess.check_output(["netstat", "-ano", "-p", "TCP"])
    listener = re.compile(rb"^\s*TCP\s+\S+:(5061|5063)\s+\S+\s+LISTENING\s+", re.M | re.I)
    if b'"smartcar.exe"' in active.lower() or listener.search(sockets):
        raise RuntimeError("Shared training client or SDK port is busy")


def stop_client(attempt, child, scene_dir):
    marker = attempt / "client.json"
    if marker.is_file():
        proc = read(marker)
        pid = int(proc["pid"])
        command = (f"Get-CimInstance Win32_Process -Filter 'ProcessId = {pid}' | "
                   "Select-Object Name,ExecutablePath,ParentProcessId | ConvertTo-Json -Compress")
        found = subprocess.check_output(["powershell", "-NoProfile", "-NonInteractive", "-Command", command], timeout=10).strip()
        if found:
            details = json.loads(found)
            exe = details.get("ExecutablePath")
            if (details["ParentProcessId"] == child.pid == proc["parent_pid"] and exe
                    and Path(exe).resolve() == (scene_dir / "SmartCar.exe").resolve()):
                subprocess.run(["taskkill", "/PID", str(pid)], capture_output=True, timeout=10)
    if child.poll() is None:
        try:
            child.wait(18)
        except subprocess.TimeoutExpired:
            child.terminate()
            child.wait(10)


def archive_incomplete_player_log(attempt):
    marker = attempt / "log_start.json"
    if not marker.is_file() or list((attempt / "runs").glob("*/summary.json")):
        return
    evidence = read(marker)
    source = Path(evidence["path"])
    if source.is_file():
        updated = source.stat().st_mtime_ns
        if updated >= evidence["started_ns"] and updated != evidence["previous_mtime_ns"]:
            shutil.copy2(source, attempt / "Player-incomplete.log")


def classify(attempt, row):
    base = attempt / "runs"
    runs = sorted(base.glob("*/summary.json"))
    result = {"run_id": None, "training_score": None, "score_evidence": None}
    note = attempt / "launcher.log"
    launcher_400 = bool(HTTP_400.search(note.read_text(encoding="utf-8", errors="replace")))
    if len(runs) != 1:
        if len(runs) > 1:
            raise ValueError("Unexpected multiple training summaries")
        dirs = list(base.iterdir()) if base.exists() else []
        result["run_id"] = dirs[0].name if len(dirs) == 1 else None
        handshake = (attempt / "handshake.json").is_file()
        archived_log = attempt / "Player-incomplete.log"
        finish_400 = False
        if archived_log.is_file():
            lines = archived_log.read_text(encoding="utf-8", errors="replace").splitlines()
            finish_400 = any("结束场景请求" in line and HTTP_400.search(line) for line in lines)
            result["incomplete_player_log"] = {"path": str(archived_log), "sha256": digest(archived_log)}
            result["http_400_in_incomplete_player_log"] = any(HTTP_400.search(line) for line in lines)
            result["http_400_in_finish_request"] = finish_400
        result["stage"] = "before_sdk_handshake"
        if handshake:
            result["stage"] = "settlement" if finish_400 else "execution_incomplete"
        result["http_400_in_launcher"] = launcher_400
        return result
    path, = runs
    summary = read(path)
    expected = read(attempt / "config.json")["source_manifest_sha256"]
    actual = sha256(json.dumps(summary["code_file_sha256"], sort_keys=True).encode()).hexdigest()
    if summary["scene"] != row["scene"] or summary["code_revision"] != REVISION or actual != expected:
        raise ValueError("Unexpected scene or runtime source bytes in result")
    sdk_event = summary["settlement"]["sdk_event"]
    log = path.with_name("Player.log")
    source = log.read_text(encoding="utf-8", errors="replace") if log.is_file() else ""
    lines = source.splitlines()
    finish_400 = any("结束场景请求" in line and HTTP_400.search(line) for line in lines)
    other_400 = any("结束场景请求" not in line and HTTP_400.search(line) for line in lines)
    result.update(run_id=path.parent.name, stage="settlement" if sdk_event == "platform_end" or finish_400 else "execution_incomplete",
                  sdk_end=sdk_event, http_400_in_finish_request=finish_400,
                  http_400_outside_finish_request_unclassified=other_400 or launcher_400,
                  summary={"path": str(path), "sha256": digest(path)})
    scores = re.findall(r"总分:\s*([0-9.]+)", source)
    if scores and summary["official_score"] == float(scores[-1]) and sdk_event == "platform_end":
        result.update(training_score=float(scores[-1]), score_evidence={"path": str(log), "sha256": digest(log)})
    elif sdk_event == "platform_end":
        result["score_status"] = "participant_ui_confirmation_required"
    return result


def run(queue, candidate, row, session):
    candidate_checks(candidate, queue)
    idle_ports()
    log_root = LOGS / "unified25-live"
    log_root.mkdir(exist_ok=True)
    if row["id"] != "01":
        gates = [read(p) for p in (log_root / session).glob("01-*/result.json")]
        if not any(r["training_score"] == 110 and r.get("sdk_end") == "platform_end" and r["score_evidence"]
                   and digest(Path(r["score_evidence"]["path"])) == r["score_evidence"]["sha256"] for r in gates):
            raise ValueError("Run 01 and confirm the same-session 110-point control first")
    seen = sorted((log_root / session).glob(f"{row['id']}-*"))
    if seen and (row["id"] != "18" or len(seen) >= 2 or not (seen[0] / "result.json").exists()
                 or read(seen[0] / "result.json")["stage"] != "before_sdk_handshake"):
        raise ValueError("No repeat in this session, except one before-handshake repeat of 18")
    scene_dir, installed = scene_registry(row)
    package = scene_manifest(scene_dir)
    if installed != row["installed_snapshot_reference"]["version"] or not package_matches(row, package):
        raise ValueError("Installed scene differs from planned version/fingerprint; review before training")
    lock = log_root / "active"
    lock.mkdir()  # Cooperative lock; never remove another process's lock.
    try:
        idle_ports()
        attempt = log_root / session / f"{row['id']}-{len(seen)+1}"
        attempt.mkdir(parents=True)
        cfg = {"candidate": REVISION, "source_manifest_sha256": queue["source_manifest_sha256"], "scene": row["scene"],
               "scene_version": installed, "scene_manifest": package, "sdk_version": queue["sdk_version"],
               "python": sys.executable, "python_version": queue["python_version"], "argv": row["argv"],
               "environment_overrides": {"AIC_RESULT_AUDIT": "1"},
               "utc_started": datetime.now(timezone.utc).isoformat()}
        save(attempt / "config.json", cfg)
        env = {k: v for k, v in os.environ.items() if not k.startswith("AIC_")}
        env["AIC_RESULT_AUDIT"] = "1"
        start = time.monotonic()
        stop_reason = None
        with TrainingEscape() as escape, (attempt / "launcher.log").open("wb") as output:
            if escape.check() is not None:
                save(attempt / "stop.json", {"reason": "operator_escape", "escape_event": escape.escape})
                raise RuntimeError("Escape key-down received before client launch")
            child = subprocess.Popen(child_argv(row, live=True, attempt=str(attempt), scene_root=str(scene_dir.parent)), cwd=candidate,
                                     stdout=output, stderr=subprocess.STDOUT, env=env)
            try:
                while True:
                    if escape.check() is not None:
                        stop_reason = "operator_escape"
                        break
                    if child.poll() is not None:
                        break
                    elapsed = time.monotonic() - start
                    budget = row["session_stop"]
                    if elapsed > budget["hard_wall_s"]:
                        stop_reason = "wall_budget"
                        break
                    if elapsed > budget["startup_wall_s"] and not (attempt / "handshake.json").is_file():
                        stop_reason = "startup_watchdog"
                        break
                    time.sleep(.1)
            except KeyboardInterrupt:
                stop_reason = "operator_stop"
            except RuntimeError:
                stop_reason = "stop_monitor_unavailable"
            if stop_reason or child.returncode:
                stop_client(attempt, child, scene_dir)
        archive_incomplete_player_log(attempt)
        result = classify(attempt, row)
        result.update(stop_reason=stop_reason, exit_code=child.returncode, escape_event=escape.escape,
                      injected_escape_event=escape.injected_escape)
        save(attempt / "result.json", result)
        print(json.dumps(result, ensure_ascii=False))
    finally:
        lock.rmdir()


def confirm_ui(row, session, score, reply):
    import math

    if score is None or not math.isfinite(score) or score < 0 or not reply or not reply.strip():
        raise ValueError("An actual participant score and confirmation are required")
    ceiling = row["theoretical_training_ceiling"]
    if ceiling is not None and score > ceiling:
        raise ValueError("Score exceeds the theoretical scenario ceiling")
    folder = LOGS / "unified25-live" / session
    attempts = sorted(folder.glob(f"{row['id']}-*"))
    if not attempts:
        raise ValueError("No attempt to confirm in this session")
    attempt = attempts[-1]
    path = attempt / "result.json"
    result = read(path)
    summary = result.get("summary")
    if result.get("sdk_end") != "platform_end" or not summary or digest(Path(summary["path"])) != summary["sha256"]:
        raise ValueError("UI receipt requires an intact normally ended run")
    run_dir = Path(summary["path"]).parent
    images = [p for p in (run_dir / "result.jpg", run_dir / "result.png") if p.is_file()]
    if len(images) != 1:
        raise ValueError("Place one original result.jpg or result.png beside this summary")
    ui = {"run": result["run_id"], "scene": row["scene"], "revision": REVISION, "score": score,
          "ui_sha256": digest(images[0]), "path": str(images[0]), "participant_reply": reply.strip()}
    receipt = run_dir / "ui_confirmation.json"
    if (result["training_score"] not in (None, score)) or (receipt.exists() and read(receipt) != ui):
        raise ValueError("Conflicting score or receipt")
    save(receipt, ui)
    if result["training_score"] is None:
        result.update(training_score=score, score_evidence={"path": str(receipt), "sha256": digest(receipt)},
                      score_status="participant_ui_confirmed")
        save(path, result)
    print(json.dumps(ui, ensure_ascii=False))


def session_status(queue, session):
    folder = LOGS / "unified25-live" / session
    entries = []
    for row in queue["rows"]:
        results = sorted(folder.glob(f"{row['id']}-*/result.json"))
        result = read(results[-1]) if results else {}
        evidence = result.get("score_evidence")
        if evidence and digest(Path(evidence["path"])) != evidence["sha256"]:
            raise ValueError(f"Score evidence changed for {row['id']}")
        entries.append({"id": row["id"], "run_id": result.get("run_id"),
                        "stage": result.get("stage", "not_run_or_attempt_incomplete"),
                        "confirmed_training_score": result.get("training_score") if evidence else None})
    scores = [row["confirmed_training_score"] for row in entries if row["confirmed_training_score"] is not None]
    return {"session": session, "candidate": REVISION, "verified_rows": len(scores), "session_training_subtotal": sum(scores),
            "previous_5ec458a_verified_subtotal": queue["prior_same_source_verified_subtotal"],
            "historical_training_best_subtotal": queue["historical_training_sum"], "rows": entries}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write-plan", type=Path)
    mode.add_argument("--check", action="store_true", help="Validate all launchers without calling the simulator")
    mode.add_argument("--run", metavar="ID", help="One authorized real attempt")
    mode.add_argument("--confirm-ui", metavar="ID", help="Record a participant-confirmed original UI score in the queue only")
    mode.add_argument("--status", action="store_true", help="Read this session's confirmed training scores")
    ap.add_argument("--candidate", type=Path)
    ap.add_argument("--verify-package-bytes", action="store_true", help="Include full package fingerprints in --check")
    ap.add_argument("--session")
    ap.add_argument("--authorized-training", action="store_true")
    ap.add_argument("--score", type=float)
    ap.add_argument("--participant-reply")
    args = ap.parse_args()
    queue = create_queue()
    if args.write_plan is not None:
        save(args.write_plan, queue)
        return
    if args.check:
        if args.candidate is None:
            ap.error("--candidate must point at the 5ec458a worktree")
        checks = check(queue, args.candidate.resolve(), args.verify_package_bytes)
        print(f"{len(checks)}/25 CLI validated offline")
        print("Registry versions differ from archived plan:", [sid for sid, match, _ in checks if not match])
        if args.verify_package_bytes:
            print("Package fingerprints differ from archived plan:", [sid for sid, _, match in checks if not match])
        return
    if not args.session or not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", args.session):
        ap.error("A valid session tag is required")
    if args.status:
        print(json.dumps(session_status(queue, args.session), ensure_ascii=False))
        return
    sid = args.run or args.confirm_ui
    if not SCENE_ID.fullmatch(sid):
        ap.error("A valid roster ID is required")
    row = next((value for value in queue["rows"] if value["id"] == sid), None)
    if row is None:
        ap.error("ID is not part of the frozen roster")
    if args.confirm_ui:
        confirm_ui(row, args.session, args.score, args.participant_reply)
    else:
        if not args.authorized_training or args.candidate is None:
            ap.error("Live training requires explicit authorization and --candidate")
        run(queue, args.candidate.resolve(), row, args.session)


if __name__ == "__main__":
    main()
