"""Compare archived U-turn and hill-stop trials without opening a simulator."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from audit_training import archived_score
from review_precision_trials import canonical


ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "logs"


def sample(row):
    if row is None:
        return None
    fields = ("sim_t", "s", "v", "a", "e", "thr", "brk", "throttle_feedback", "brake_feedback")
    return {**{k: float(row[k]) for k in fields}, "gear_feedback": row["gear_feedback"]}


def intervals(rows, clock):
    delta_ms = np.diff([float(row[clock]) for row in rows]) * 1000
    return {k: round(float(v), 2) for k, v in
            zip(("min", "median", "p95", "max"), np.percentile(delta_ms, (0, 50, 95, 100)))}


def analyze(trial, maximum):
    folder = LOGS / "runs" / trial["run"]
    summary = json.loads((folder / "summary.json").read_bytes())
    with (folder / "frames.csv").open(encoding="utf-8-sig", newline="") as source:
        rows = list(csv.DictReader(source))
    settings = {"run_settings": summary["run_settings"], "launch": summary["launch"]}
    override = folder / "trial_parameter.json"
    if override.exists():
        settings["process_local_override"] = json.loads(override.read_bytes())
    score, source, proof = archived_score(folder, summary, maximum)
    hold = next((i for i, r in enumerate(rows) if "进入驻车保持" in r["note"]), None)
    violations = [sample(r) for r in rows if abs(float(r["a"])) > 5]
    if len(violations) != summary["a_over_5"]:
        raise ValueError(f"Acceleration count mismatch: {folder.name}")
    first = rows[0]
    launch_keys = ("thr", "throttle_feedback", "v")
    return {
        "run": folder.name, "label": trial["label"], "score": score, "score_source": source,
        "score_file_sha256": proof, "revision": summary["code_revision"],
        "driver_files_sha256": canonical(summary["code_file_sha256"]),
        "effective_settings_sha256": canonical(settings), "settings": settings,
        "frames_sha256": hashlib.sha256((folder / "frames.csv").read_bytes()).hexdigest(),
        "initial": {**sample(first), **{k: float(first[k]) for k in ("x", "y", "z", "yaw_deg", "steer")}},
        "sim_interval_ms": intervals(rows, "sim_t"), "wall_interval_ms": intervals(rows, "wall_s"),
        "first_launch_response": {k: sample(next((r for r in rows if float(r[k]) > threshold), None))
                                  for k, threshold in zip(launch_keys, (0, 0, 0.1))},
        "first_brake_command": sample(next((r for r in rows if float(r["brk"]) > 0), None)),
        "first_brake_feedback": sample(next((r for r in rows if float(r["brake_feedback"]) > 0), None)),
        "hold_entry": sample(rows[hold]) if hold is not None else None,
        "first_brake_feedback_after_hold": sample(next((r for r in rows[hold:]
                                                        if float(r["brake_feedback"]) > 0), None))
                                          if hold is not None else None,
        "goal_distance_min_m": summary["min_dist_to_goal_m"], "lateral_error_max_m": summary["max_abs_e_m"],
        "line_overlap": summary["acceptance"].get("full_footprint_line_overlap_frames"),
        "duration_s": summary["task_time_s"], "accel_min": summary["a_min"], "accel_max": summary["a_max"],
        "raw_accel_events": violations, "sdk_end": summary["settlement"]["sdk_event"],
    }


if __name__ == "__main__":
    trials = json.loads((LOGS / "precision-experiments.json").read_bytes())
    result = {case: [analyze(t, ceiling) for t in trials[case]["trials"]] for case, ceiling in
              (("06", 110), ("16", 210))}
    (LOGS / "precision-repeat-evidence.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
