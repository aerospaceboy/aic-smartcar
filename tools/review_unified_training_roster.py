"""Audit a training roster against one exact archived runtime source snapshot."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import re

from audit_training import archived_score, load, sha
from review_unified_training import ROOT, inspect


REVISION = "5ec458a"
ANCHOR = "181530_straight_r1"


def relative(p):
    return p.relative_to(ROOT).as_posix()


def evidence_file(p):
    return {"file": relative(p), "sha256": sha(p)}


def score_proof(folder, data, ceiling):
    score, source, _ = archived_score(folder, data, ceiling)
    if score is None:
        return None
    names = ["ui_confirmation.json", "result.jpg"] if source.startswith("ui_confirmation.json") else ["Player.log"]
    if names[0] != "Player.log" and "＋Player.log" in source:
        names.append("Player.log")
    return {"run": folder.name, "training_score": score, "source": source,
            "original_evidence": [evidence_file(folder / name) for name in names]}


def arg_value(argv, key):
    index = argv.index(key) + 1 if key in argv else len(argv)
    return argv[index] if index < len(argv) else None


def extension_commands():
    output = {}
    for path in sorted((ROOT / "logs").glob(f"sprint-extension-{REVISION}-*.log")):
        entry = next((line.split("] ", 1)[1] for line in path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
                      if line.startswith("[extension command] ")), None)
        if entry:
            argv = json.loads(entry)
            scene, tag = arg_value(argv, "--scene"), arg_value(argv, "--tag")
            if scene and tag:
                output[tag] = {"scene": scene, "argv": argv, "evidence": evidence_file(path)}
    return output


def command_matches(data, argv):
    run, launch = data.get("run_settings") or {}, data.get("launch") or {}
    params = run.get("parameters") or {}
    fields = {"--scene": data["scene"], "--task": run.get("task_key"), "--tag": data.get("tag"),
              "--launch-mode": launch.get("mode"), "--launch-throttle": launch.get("plain_throttle"),
              "--timeout": run.get("requested_timeout_s"), "--settlement-wait": run.get("settlement_wait_s"),
              "--v-cruise": params.get("v_cruise"), "--a-lat": params.get("a_lat_max"),
              "--k-k": params.get("k_k"), "--smooth": params.get("smooth_window"),
              "--k-steer": params.get("k_steer"), "--turn-lookahead": params.get("turn_lookahead")}
    matched = {}
    for option, received in fields.items():
        specified = arg_value(argv, option)
        if specified is not None:
            matched[option] = (float(specified) == received if type(received) in (float, int) else specified == received)
    return matched


def documented_flags(folder):
    marker = folder.name.split("_")[0]
    path = ROOT / "PROJECT_HANDOFF.md"
    cites = []
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if marker not in line:
            continue
        inline = re.findall(r"`([^`]+)`", line)
        for snippet in inline:
            if "--" in snippet and ("python run_scene.py" in snippet or snippet.startswith("--")):
                cites.append({"file": relative(path), "line": n, "documented_command_or_flags": snippet})
    return cites


def settings(folder, data, manifest, extensions, baseline):
    effective = data.get("run_settings") or {}
    launch = data.get("launch") or {}
    complete = (baseline["run_settings"].keys() <= effective.keys()
                and baseline["run_settings"]["parameters"].keys() <= (effective.get("parameters") or {}).keys()
                and {"mode", "plain_throttle"} <= launch.keys())
    command = extensions.get(data.get("tag"))
    if command is None:
        entry = next((q for q in manifest["queue"].values()
                      if arg_value(q["run_scene_args"], "--tag") == data.get("tag")), None)
        if entry is not None:
            command = {"argv": entry["run_scene_args"], "evidence": evidence_file(ROOT / "logs/sprint-final-5ec458a-launch.json")}
    partial_docs = [] if complete else documented_flags(folder)
    return {"state": "effective_settings_recorded" if complete else "partial" if (launch or partial_docs or effective) else "missing",
            "summary_evidence": evidence_file(folder / "summary.json"), "run_settings": effective or None,
            "launch": launch or None, "original_invocation_record": command,
            "invocation_flags_vs_recorded_settings": command_matches(data, command["argv"]) if command and complete else None,
            "documented_flags_or_reproduction_commands": partial_docs}


def behavior(summary):
    acceptance = summary.get("acceptance") or {}
    return {"sdk_end": (summary.get("settlement") or {}).get("sdk_event"),
            "positional_arrival": acceptance.get("positional_arrival", summary.get("arrived")),
            "scenario_specific_completion": acceptance.get("complete"),
            "required_traffic_evidence": acceptance.get("required_traffic_evidence"),
            "traffic_rules_verified": acceptance.get("traffic_rules_verified"),
            "hard_line_overlap_frames": acceptance.get("full_footprint_line_overlap_frames"),
            "body_margin_m": acceptance.get("footprint_margin_m"), "stationary_hold_s": acceptance.get("hold_s"),
            "continuous_elements_expected": acceptance.get("elements_expected"),
            "continuous_checkpoints_completed": acceptance.get("elements_completed"),
            "acceleration_over_limit_frames": summary.get("a_over_5")}


def startup_failures(extensions):
    failures = defaultdict(list)
    for path in sorted((ROOT / "logs" / "runs").glob("*/launch_error.json")):
        data = load(path)
        folder = path.parent
        image_path = folder / "launch_error.jpg"
        command = [entry for entry in extensions.values() if entry["scene"] == data.get("scene")]
        if (len(command) == 1 and data.get("run") == folder.name and sha(image_path) == data.get("sha256")
                and not (folder / "summary.json").is_file()):
            failures[data["scene"]].append({"run": folder.name, "state": "startup_failed_without_runtime_snapshot",
                "visible_error": data.get("visible_error"), "score": None, "original_invocation_record": command[0],
                "evidence": [evidence_file(path), evidence_file(image_path)],
                "source_attribution": "Command references the candidate worktree. No runtime summary or exact per-file observation."})
    return failures


def review():
    runs = ROOT / "logs" / "runs"
    candidate = inspect(REVISION, [ANCHOR])
    base = load(runs / ANCHOR / "summary.json")
    files = base["code_file_sha256"]
    if len(files) != 35:
        raise ValueError("Expected the archived 35-file baseline")
    manifest = load(ROOT / "logs/sprint-final-5ec458a-launch.json")
    if manifest["runtime_source_revision"] != candidate["candidate_commit"]:
        raise ValueError("Baseline manifest and archived revision disagree")
    extensions = extension_commands()
    failure = startup_failures(extensions)
    ledger_path = ROOT / "SCOREBOARD.csv"
    with ledger_path.open(encoding="utf-8-sig", newline="") as fp:
        ledger = [r for r in csv.DictReader(fp) if r["状态"] == "OFFICIAL_SCORED" and r["官方得分"]]
    applicable = {row["scene"]: row for row in ledger}
    exact, historical, named_divergent = defaultdict(list), defaultdict(list), []
    inventoried, parse_failures = 0, []
    for folder in sorted(path.parent for path in (ROOT / "logs").rglob("summary.json")):
        try:
            s = load(folder / "summary.json")
        except (OSError, ValueError) as error:
            parse_failures.append({"summary": relative(folder / "summary.json"), "error": str(error)})
            continue
        inventoried += 1
        if not isinstance(s, dict):
            continue
        scene = s.get("scene")
        if s.get("code_file_sha256") == files:
            exact[scene].append((folder, s))
        elif s.get("code_revision") == candidate["candidate_commit"] or REVISION in str(s.get("tag", "")):
            named_divergent.append(relative(folder / "summary.json"))
        if scene in applicable and folder.parent == runs:
            row = applicable[scene]
            ceiling = float(row["理论满分"]) if row["理论满分"] else float("inf")
            proof = score_proof(folder, s, ceiling)
            if proof:
                historical[scene].append((folder, s, proof))

    results = []
    for row in ledger:
        scene = row["scene"]
        stated = float(row["官方得分"])
        prefix = re.search(r"\b\d{6}", row["验收说明"])
        records = historical[scene]
        ref = next((x for x in records if prefix and x[0].name.split("_")[0] == prefix.group()), None)
        best = max((x[2]["training_score"] for x in records), default=None)
        matches = []
        for folder, s in exact[scene]:
            proof = next((p for f, _, p in records if f == folder), None)
            matches.append({"run": folder.name, "source_bytes_match": True, "score_evidence": proof,
                            "outcome": "training_score_verified" if proof else "live_run_without_verified_score",
                            "settings": settings(folder, s, manifest, extensions, base), "observations": behavior(s)})
        settings_groups = Counter(json.dumps((r["settings"]["run_settings"], r["settings"]["launch"]), sort_keys=True)
                                  for r in matches if r["score_evidence"] and r["settings"]["state"] == "effective_settings_recorded")
        results.append({"id": row["编号"], "scene": scene, "name": row["名称"], "historical": {
            "roster_training_score": stated, "roster_original_proof": ref[2] if ref else None,
            "roster_original_score_verified": bool(ref and ref[2]["training_score"] == stated),
            "archived_max_verified_training_score": best,
            "archived_runs_tied_for_max_verified_score": [p["run"] for _, _, p in records if p["training_score"] == best],
            "archived_max_matches_roster": best == stated,
            "original_settings": settings(ref[0], ref[1], manifest, extensions, base) if ref else None,
            "original_observations": behavior(ref[1]) if ref else None},
            "same_source_live_runs": matches, "candidate_startup_failures": failure.get(scene, []),
            "same_source_outcome": ("training_score_verified" if any(r["score_evidence"] for r in matches) else
                                    "live_run_without_verified_score" if matches else
                                    "candidate_launch_failed_without_runtime_hashes" if failure.get(scene) else "no_exact_source_run_found"),
            "stability": {"stated_historical_status": row["状态"],
                          "max_verified_scored_repetitions_on_one_exact_configuration": max(settings_groups.values(), default=0),
                          "acceptance_status": "stable_task_acceptance_not_established_by_these_archives"}})
    return {"baseline": {"revision": candidate["candidate_commit"], "source_scope": ["run_scene.py", "aic/*.py"],
                          "source_file_count": len(files), "anchor_summary": evidence_file(runs / ANCHOR / "summary.json"),
                          "source_manifest_sha256": hashlib.sha256(json.dumps(files, sort_keys=True).encode()).hexdigest(),
                          "original_runtime_file_sha256": files},
            "search": {"summary_files_read": inventoried, "unreadable": parse_failures, "candidate_named_but_nonmatching": named_divergent,
                       "exact_source_run_directories": sorted(relative(p) for group in exact.values() for p, _ in group),
                       "roster_source": evidence_file(ledger_path)},
            "totals": {"roster_scenes": len(results), "historical_roster_training_sum": sum(r["historical"]["roster_training_score"] for r in results),
                       "historical_original_proofs_verified": sum(r["historical"]["roster_original_score_verified"] for r in results),
                       "same_source_scene_outcomes": dict(Counter(r["same_source_outcome"] for r in results)),
                       "same_source_best_verified_training_subtotal": sum(max((t["score_evidence"]["training_score"]
                           for t in r["same_source_live_runs"] if t["score_evidence"]), default=0.) for r in results)},
            "scope": "Original per-file bytes, original scoring evidence and recovered launch settings are separate observations. "
                     "These files do not establish identical simulator assets, external environment or formal competition scores.",
            "scenes": results}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    content = json.dumps(review(), ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.write_text(content, encoding="utf-8")
    else:
        print(content, end="")
