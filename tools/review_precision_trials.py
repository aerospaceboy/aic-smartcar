"""Build the per-scene training record from registered trials and original score evidence."""
import csv
import hashlib
import io
import json
from pathlib import Path
import subprocess

from audit_training import archived_score

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"
ORDER = "06 07 11 16 17 19 13 21 24 22 25 23 14 15 08".split()


def canonical(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def evaluate(run, scene, maximum):
    folder = LOGS / "runs" / run
    summary = json.loads((folder / "summary.json").read_bytes())
    if summary["scene"] != scene:
        raise ValueError(f"Scene mismatch in {run}")
    score, source, proof = archived_score(folder, summary, maximum)
    acceptance = summary["acceptance"]
    override = folder / "trial_parameter.json"
    return {"run": run, "source_revision": summary["code_revision"],
            "runtime_source_hash": canonical(summary["code_file_sha256"]),
            "parameters": summary["run_settings"], "launch": summary["launch"],
            "process_local_training_parameter": json.loads(override.read_bytes()) if override.exists() else None,
            "score": score, "confirmed_score_evidence": source, "score_file_sha256": proof or None,
            "points_below_maximum": maximum - score if score is not None else None,
            "scorer_itemization": None, "sdk_end": summary["settlement"]["sdk_event"],
            "arrived": summary["arrived"], "seconds": summary["task_time_s"], "closest_goal_m": summary["min_dist_to_goal_m"],
            "accel_peak_mps2": summary["a_max"], "accel_min_mps2": summary["a_min"], "accel_over_5_frames": summary["a_over_5"],
            "hard_line_overlap_frames": acceptance.get("full_footprint_line_overlap_frames"),
            "parking": {k: acceptance[k] for k in ("position_error_m", "heading_error_deg", "footprint_margin_m",
                                                    "min_obstacle_clearance_m", "hold_s") if k in acceptance} or None,
            "required_traffic_evidence": acceptance.get("required_traffic_evidence"),
            "nearby_traffic_observations": acceptance.get("nearby_traffic_observations"),
            "traffic_verified": acceptance.get("traffic_rules_verified"), "local_task_complete": acceptance.get("complete")}


def report():
    historical = subprocess.check_output(["git", "show", "4e1056e:SCOREBOARD.csv"], cwd=ROOT).decode("utf-8-sig")
    old = {row["编号"]: row for row in csv.DictReader(io.StringIO(historical))}
    previous = json.loads((LOGS / "unified-training-5ec458a-roster25.json").read_bytes())
    known = {r["id"]: r for r in previous["scenes"]}
    experiments = json.loads((LOGS / "precision-experiments.json").read_bytes())
    result = {}
    for number in ORDER:
        row = old[number]
        maximum = int(row["理论满分"])
        prior = known.get(number, {})
        case = experiments.get(number, {})
        trials = []
        best = None
        streak = 0
        longest_streak = 0
        last_settings = None
        for experiment in case.get("trials", []):
            data = evaluate(experiment["run"], row["scene"], maximum)
            settings = canonical([data["runtime_source_hash"], data["parameters"], data["launch"],
                                  data["process_local_training_parameter"]])
            if settings != last_settings:
                streak = 0
            streak = streak + 1 if data["score"] == maximum else 0
            longest_streak = max(longest_streak, streak)
            last_settings = settings
            if data["score"] is not None and (best is None or data["score"] > best["score"]):
                best = data
            trials.append({**experiment, **data, "consecutive_confirmed_full_same_config": streak})
        result[number] = {"scene": row["scene"], "name": row["名称"], "maximum": maximum,
            "historic_best_at_4e1056e": float(row["官方得分"]) if row["官方得分"] else None,
            "historic_evidence": prior.get("historical", {}).get("roster_original_proof"),
            "scored_unified_runs_before_sprint": [{"run": r["run"], "score": r["score_evidence"]["training_score"]}
                                                 for r in prior.get("same_source_live_runs", []) if r["score_evidence"]],
            "launch_attempts": case.get("launch_attempts", []),
            "trials": trials, "current_best_verified_trial": best["run"] if best else None,
            "current_best_score": best["score"] if best else None, "current_consecutive_full": streak,
            "longest_consecutive_full": longest_streak, "repeat_full_after_first": max(0, longest_streak - 1),
            "reproduce_best_training_candidate": case.get("reproduce"),
            "analysis": case.get("analysis"), "next_experiment": case.get("next_experiment"),
            "generalization": case.get("generalization"), "affected_scene_regression": case.get("regression"),
            "blocker": case.get("blocker")}
    return {"base": "4e1056e", "candidate": "5ec458a", "training_only": True,
            "scope": "Null itemization means unavailable. Missing scores break the confirmed streak. "
                     "Identical training runs do not establish generalization.", "scenes": result}


if __name__ == "__main__":
    (LOGS / "basic-precision.json").write_text(json.dumps(report(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
