"""Extract raw event windows and compare longitudinal behavior from saved training runs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

if __package__:
    from .audit_training import archived_score
else:
    from audit_training import archived_score


ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "logs/runs"
ROUTES = {"huandaoshirushichu": ((42, 48), (404.5, 414.9)), "uxingwan": ((66, 69),)}
CEILING = {"huandaoshirushichu": 110, "uxingwan": 110, "shangxiapotingche": 210}
THRESHOLD = {"thr": .005, "brk": .01}


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def transitions(rows, command):
    threshold = THRESHOLD[command]
    feedback = {"thr": "throttle_feedback", "brk": "brake_feedback"}[command]
    delays = []
    for i in range(1, len(rows)):
        old, new = rows[i - 1], rows[i]
        if float(old[command]) >= threshold or float(new[command]) < threshold or float(new[feedback]) >= threshold:
            continue
        for later in rows[i + 1:]:
            elapsed = float(later["sim_t"]) - float(new["sim_t"])
            if elapsed > .25:
                break
            if float(later[feedback]) >= threshold and elapsed > 0:
                delays.append(elapsed)
                break
            if float(later[command]) < threshold:
                break
    return {"matched_rises": len(delays),
            "median_s": round(float(np.median(delays)), 3) if delays else None,
            "p95_s": round(float(np.percentile(delays, 95)), 3) if delays else None}


def metrics(rows):
    mode = []
    throttle_returns = []
    for row in rows:
        pedal = "throttle" if float(row["thr"]) >= THRESHOLD["thr"] else (
            "brake" if float(row["brk"]) >= THRESHOLD["brk"] else None)
        if pedal is not None and (not mode or pedal != mode[-1]):
            net = row.get("trace_inverse_net")
            if mode and pedal == "throttle" and net:
                throttle_returns.append(float(net))
            mode.append(pedal)
    target = np.array([float(r["target"]) for r in rows])
    speeds = np.array([float(r["v"]) for r in rows])
    acceleration = np.array([float(r["a"]) for r in rows])
    return {
        "frames": len(rows), "entry_speed_mps": speeds[0],
        "time_s": round(float(rows[-1]["sim_t"]) - float(rows[0]["sim_t"]), 3),
        "over_5": int(np.count_nonzero(np.abs(acceleration) > 5)),
        "max_abs_a_mps2": float(np.max(np.abs(acceleration))),
        "mean_absolute_speed_error_mps": round(float(np.mean(np.abs(target - speeds))), 4),
        "target_range_mps": [float(target.min()), float(target.max())],
        "target_total_variation_mps": round(float(np.abs(np.diff(target)).sum()), 4),
        "pedal_mode_reversals": max(0, len(mode) - 1),
        "inverse_net_at_brake_to_throttle_mps2": throttle_returns if throttle_returns else None,
        "steer_at_or_above_0_98": sum(abs(float(r["steer"])) >= .98 for r in rows),
        "throttle_rise_delay": transitions(rows, "thr"), "brake_rise_delay": transitions(rows, "brk"),
    }


def load_trace(folder, rows):
    path = folder / "longitudinal_trace.csv"
    if not path.exists():
        for row in rows:
            row["target"] = row["v_target"]
        return None
    trace = read_csv(path)
    if len(trace) != len(rows):
        raise ValueError(f"Expected one trace per recorded frame in {folder.name}")
    for row, detail in zip(rows, trace):
        if abs(float(row["sim_t"]) - float(detail["sdk_t"])) > .00051:
            raise ValueError(f"Frame timestamps do not match in {folder.name}")
        row.update({f"trace_{key}": value for key, value in detail.items()})
        row["target"] = detail["target"] or row["v_target"]
    return hashlib.sha256(path.read_bytes()).hexdigest()


def hold_metrics(rows, hold):
    if hold is None:
        return None
    timestamp = float(rows[hold]["sim_t"])
    segment = rows[hold:]
    parked = next((i for i, r in enumerate(segment) if r["gear_feedback"] == "PARKING"), None)
    first_brake = next((r for r in segment if float(r["brk"]) > 0), None)
    entered = segment[0]
    after_switch = segment[1] if len(segment) > 1 else entered
    approach = [r for r in rows[:hold] if float(r["sim_t"]) >= timestamp - 2]
    release = [r for r in segment if float(r["sim_t"]) <= timestamp + 2]
    result = {"handover_s": timestamp, "speed_mps": float(entered["v"]),
              "reported_target_mps": float(entered["v_target"]), "controller_target_mps": float(entered["target"]),
              "brake_at_handover": float(entered["brk"]),
              "brake_on_next_frame": float(after_switch["brk"]),
              "throttle_at_handover": float(entered["thr"]),
              "max_accel_in_2s_before_mps2": max((float(r["a"]) for r in approach), default=None),
              "min_accel_in_2s_after_mps2": min(float(r["a"]) for r in release),
              "first_brake_command": float(first_brake["brk"]) if first_brake else None,
              "first_brake_command_delay_s": round(float(first_brake["sim_t"]) - timestamp, 3) if first_brake else None}
    if parked is not None:
        parked_rows = segment[parked:]
        start = parked_rows[0]
        distances = [np.hypot(float(r["x"]) - float(start["x"]), float(r["y"]) - float(start["y"]))
                     for r in parked_rows]
        result.update(park_feedback_delay_s=round(float(start["sim_t"]) - timestamp, 3),
                      max_speed_after_park_feedback_mps=max(abs(float(r["v"])) for r in parked_rows),
                      max_position_drift_after_park_feedback_m=round(max(distances), 4),
                      final_brake_feedback=float(parked_rows[-1]["brake_feedback"]))
    return result


def review(run, output):
    folder = RUNS / run
    summary = json.loads((folder / "summary.json").read_bytes())
    scene = summary["scene"]
    rows = read_csv(folder / "frames.csv")
    trace_hash = load_trace(folder, rows)
    times = np.array([float(r["sim_t"]) for r in rows])
    for i, row in enumerate(rows):
        delta = times[i] - times[i - 1] if i else None
        row["archived_dt_s"] = round(float(delta), 6) if delta is not None else ""
    event_indices = [i for i, row in enumerate(rows) if abs(float(row["a"])) > 5]
    hold = next((i for i, row in enumerate(rows) if "进入驻车保持" in row["note"]), None)
    centers = [(f"accel_{i+1}", times[index]) for i, index in enumerate(event_indices)]
    if hold is not None:
        centers.append(("hold_entry", times[hold]))
    windows = []
    for event, center in centers:
        mask = np.flatnonzero(np.abs(times - center) <= 2.000001)
        windows.extend({**rows[i], "event": event, "event_time_s": center,
                        "relative_seconds": round(float(times[i] - center), 6)}
                       for i in mask)
    if windows:
        fields = list(dict.fromkeys(key for row in windows for key in row))
        with (output / f"{run}-windows.csv").open("w", encoding="utf-8", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=fields)
            writer.writeheader()
            writer.writerows(windows)
    score, proof_kind, proof_hash = archived_score(folder, summary, CEILING[scene])
    return {
        "run": run, "source_revision": summary["code_revision"], "settings": summary["run_settings"],
        "trace_sha256": trace_hash, "target_source": "controller input" if trace_hash else "archived display target",
        "score": score, "score_evidence": proof_kind, "score_hash": proof_hash,
        "route_completion": summary["arrived"], "sdk_end": summary["settlement"]["sdk_event"],
        "footprint_overlaps": summary["acceptance"].get("full_footprint_line_overlap_frames"),
        "whole_run": metrics(rows),
        "regions": {f"{start:g}-{end:g}m": metrics(part) if part else None for start, end in ROUTES.get(scene, ())
                    for part in [[r for r in rows if start <= float(r["s"]) <= end]]},
        "hold": hold_metrics(rows, hold),
        "windows": len(centers),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {"timing": ("A command is formed after its row's feedback. Delays use positive-time rising edges "
                         "within 250 ms while the command is sustained. They include SDK sampling and rounding."),
              "legacy_limit": ("For archives without the diagnostic trace, unrounded SDK timestamps, PID outputs "
                               "and inverse-model targets were not recorded. Display target may differ from controller input."),
              "runs": [review(run, args.output) for run in args.runs]}
    (args.output / "comparison.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n",
                                                encoding="utf-8")
