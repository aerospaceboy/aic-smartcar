"""Audit control ordering and build offline replay fixtures from confirmed training archives."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

if __package__:
    from .audit_training import archived_score, sha
    from .compare_training_longitudinal import CEILING, RUNS, load_trace, read_csv
else:
    from audit_training import archived_score, sha
    from compare_training_longitudinal import CEILING, RUNS, load_trace, read_csv


CASES = {
    "13": ("203252_huandaoshirushichu_r1",),
    "16": ("194512_shangxiapotingche_r1", "204628_shangxiapotingche_r1"),
    "06": ("193333_uxingwan_r1", "193457_uxingwan_r1", "203924_uxingwan_r1",
           "204056_uxingwan_r1", "204342_uxingwan_r1"),
}
REFERENCE_CEILINGS = dict(CEILING, straight=110, stop=110, follow=110, emergencystop=110,
                         rightangleturn=110, xiansuxingshi=110)


def load_run(run):
    path = RUNS / run
    summary = json.loads((path / "summary.json").read_bytes())
    rows = read_csv(path / "frames.csv")
    observed = load_trace(path, rows)
    for i, row in enumerate(rows):
        row["frame_index"] = i
        row["time_s"] = float(row.get("trace_sdk_t", row["sim_t"]))
        row["speed_mps"] = float(row.get("trace_v", row["v"]))
        row["accel_mps2"] = float(row.get("trace_a", row["a"]))
        row["recomputed_a_mps2"] = None
        if observed and i:
            previous = rows[i - 1]
            dt = row["time_s"] - previous["time_s"]
            row["recomputed_a_mps2"] = (row["speed_mps"] - previous["speed_mps"]) / dt if dt > 0 else 0.0
    score, evidence, score_hash = archived_score(path, summary, REFERENCE_CEILINGS[summary["scene"]])
    recomputed = [r for r in rows if r["recomputed_a_mps2"] is not None]
    return rows, {
        "run": run, "source_revision": summary.get("code_revision"), "source_hashes": summary.get("code_file_sha256"),
        "settings": summary.get("run_settings"), "launch": summary.get("launch"),
        "score": score, "score_source": evidence, "score_sha256": score_hash,
        "frames_sha256": sha(path / "frames.csv"), "trace_sha256": observed,
        "raw_sdk_precision": bool(observed),
        "positive_deltas": sum(float(r.get("trace_sdk_dt") or 0) > 0 for r in rows) if observed else None,
        "max_abs_a_recompute_error_mps2": max((abs(r["accel_mps2"] - r["recomputed_a_mps2"])
                                              for r in recomputed), default=None),
        "over_5_recomputed": sum(abs(r["recomputed_a_mps2"]) > 5 for r in recomputed) if observed else None,
        "sdk_send_times_archived": any(r.get("trace_sdk_send_enter_ns") for r in rows),
    }


def detail(row):
    keys = ("target", "reference", "p", "i", "d", "integral_state", "trim", "a_cmd",
            "inverse_net", "throttle_request", "brake_request", "mode")
    return {
        "frame": row["frame_index"], "time_s": row["time_s"], "distance_m": float(row["s"]),
        "speed_mps": row["speed_mps"], "accel_mps2": row["accel_mps2"],
        "sdk_interval_s": float(row["trace_sdk_dt"]) if row.get("trace_sdk_dt") else None,
        "controller": {k: row[f"trace_{k}"] if k == "mode" else float(row[f"trace_{k}"])
                       for k in keys if row.get(f"trace_{k}")},
        "display_target_mps": float(row["v_target"]),
        "command": {"throttle": float(row["thr"]), "brake": float(row["brk"]), "gear": row["gear"],
                    "steering": float(row["steer"]), "sdk_send_enter_ns": row.get("trace_sdk_send_enter_ns")},
        "feedback": {"throttle": float(row.get("trace_throttle_feedback", row["throttle_feedback"])),
                     "brake": float(row.get("trace_brake_feedback", row["brake_feedback"])),
                     "gear": row["gear_feedback"]},
        "task_note": row["note"], "altitude_m": float(row["z"]),
    }


def nearest_event(rows, reference, match):
    row = next((r for r in rows if match(r)), None)
    if row is None:
        return None
    return {"relative_s": row["time_s"] - reference, **detail(row)}


def ring(rows):
    region = [r for r in rows if 404.5 <= float(r["s"]) <= 414.9]
    events = []
    last_brake = None
    mode = None
    for row in region:
        if float(row["brk"]) >= .01:
            last_brake, mode = row, "brake"
        if float(row["thr"]) < .005 or mode == "throttle" or last_brake is None:
            continue
        mode = "throttle"
        t = row["time_s"]
        i = row["frame_index"]
        after = [r for r in rows[i:] if r["time_s"] <= t + .52]
        before = rows[last_brake["frame_index"] + 1:i + 1]
        peak = max(after, key=lambda r: r["accel_mps2"])
        rise = {str(delta): nearest_event(after, t, lambda r: (
            r["speed_mps"] - rows[r["frame_index"] - 1]["speed_mps"] >= delta))
                for delta in (.02, .04, .06)}
        first_rise = rise["0.04"]
        if first_rise is not None:
            # Frozen straight-line fit, for a residual comparison only. No slope or transient model.
            feedback = first_rise["feedback"]
            first_rise["static_straight_fit_mps2"] = (186.0 * max(0.0, feedback["throttle"] - .012)
                                                      - 27.0 * feedback["brake"] - .05 * first_rise["speed_mps"])
        events.append({
            "start": detail(row), "last_brake_command": detail(last_brake),
            "below_threshold_command_frames": i - last_brake["frame_index"] - 1,
            "brake_feedback_release": nearest_event(before, t, lambda r: float(r["trace_brake_feedback"]) < .01),
            "throttle_feedback_at_0_005": nearest_event(after, t, lambda r: float(r["trace_throttle_feedback"]) >= .005),
            "throttle_feedback_at_0_012": nearest_event(after, t, lambda r: float(r["trace_throttle_feedback"]) >= .012),
            "first_frame_speed_rise": rise,
            "max_positive_a": {"relative_s": peak["time_s"] - t, **detail(peak)},
            "command_before_peak": detail(rows[peak["frame_index"] - 1]),
        })
    return events


def hill(rows):
    entry = next(r for r in rows if "进入驻车保持" in r["note"])
    i = entry["frame_index"]
    t = entry["time_s"]
    before = [r for r in rows[:i] if r["time_s"] >= t - 2]
    after = [r for r in rows[i:] if r["time_s"] <= t + 2]
    park = next(r for r in after if r["gear_feedback"] == "PARKING")
    tail = rows[park["frame_index"]:]
    return {
        "entry": detail(entry), "first_hold_command": detail(rows[i + 1]),
        "strongest_accel_before": detail(max(before, key=lambda r: r["accel_mps2"])),
        "strongest_decel_after": detail(min(after, key=lambda r: r["accel_mps2"])),
        "peak_speed_before": detail(max(before, key=lambda r: r["speed_mps"])),
        "first_park_command": detail(next(r for r in after if r["gear"] == "PARKING")),
        "first_park_feedback": detail(park), "final_feedback": detail(tail[-1]),
        "max_horizontal_drift_m": max(((float(r["x"]) - float(park["x"])) ** 2 +
                                       (float(r["y"]) - float(park["y"])) ** 2) ** .5 for r in tail),
    }


def uturn(rows):
    region = [r for r in rows if 65 <= float(r["s"]) <= 69]
    peak = max(region, key=lambda r: r["accel_mps2"])
    index = peak["frame_index"]
    return {
        "strongest_accel": detail(peak), "adjacent_frames": [detail(r) for r in rows[index - 3:index + 4]],
        "throttle_active_frames": sum(float(r["thr"]) >= .005 for r in region),
        "brake_active_frames": sum(float(r["brk"]) >= .01 for r in region),
        "target_speed_range_mps": [min(float(r["target"]) for r in region), max(float(r["target"]) for r in region)],
        "actual_speed_range_mps": [min(r["speed_mps"] for r in region), max(r["speed_mps"] for r in region)],
    }


def write_fixture(path, windows):
    rows = [{**row, "window": label} for label, group in windows for row in group]
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def replay_driver(rows, meta):
    """Reproduce the existing driver on measured inputs, with no model of vehicle motion."""
    if not meta["raw_sdk_precision"]:
        return None
    root = RUNS.parent.parent
    source_identity = {}
    for name in ("aic/longitudinal.py", "aic/pid.py", "aic/params.py"):
        raw = (root / name).read_bytes()
        expected = meta["source_hashes"][name]
        if hashlib.sha256(raw).hexdigest() == expected:
            source_identity[name] = "exact"
            continue
        lf = raw.replace(b"\r\n", b"\n")
        known_forms = (hashlib.sha256(lf).hexdigest(), hashlib.sha256(lf.replace(b"\n", b"\r\n")).hexdigest())
        if expected not in known_forms:
            raise ValueError(f"Replay source fingerprint differs for {name}")
        source_identity[name] = "line endings only"
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from aic import params
    from aic.longitudinal import LongitudinalController

    settings = meta["settings"]["parameters"]
    controller = LongitudinalController(**{k: settings[k] for k in ("v_cruise", "a_lim", "a_dec", "v_end")})
    original = params.LAUNCH_STRATEGY, params.PLAIN_LAUNCH_THR
    params.LAUNCH_STRATEGY, params.PLAIN_LAUNCH_THR = meta["launch"]["mode"], meta["launch"]["plain_throttle"]
    errors = []
    integral_errors = []
    try:
        for row in rows:
            if not row.get("trace_target"):
                continue
            dt = max(1e-3, float(row["trace_sdk_dt"])) if row["trace_sdk_dt"] else 1.0 / 30
            throttle, brake, accel = controller.step(row["speed_mps"], row["accel_mps2"], float(row["target"]), dt)
            errors.append([abs(value - float(row[f"trace_{key}"])) for key, value in
                           (("throttle", throttle), ("brake", brake), ("a_cmd", accel))])
            if row.get("trace_integral_state"):
                integral_errors.append(abs(controller.pid._i - float(row["trace_integral_state"])))
            if row.get("trace_sync_reference_after"):
                controller.sync_to(float(row["trace_sync_reference_after"]))
    finally:
        params.LAUNCH_STRATEGY, params.PLAIN_LAUNCH_THR = original
    return {
        "replayed_steps": len(errors),
        "source_identity": source_identity,
        "max_abs_error": dict(zip(("throttle", "brake", "a_cmd"), map(max, zip(*errors)))) if errors else None,
        "max_integral_error": max(integral_errors, default=None),
    }


def run_audit(output):
    output.mkdir(parents=True, exist_ok=True)
    findings = {}
    for case, runs in CASES.items():
        findings[case] = []
        for run in runs:
            rows, data = load_run(run)
            data["existing_controller_replay"] = replay_driver(rows, data)
            windows = []
            if case == "13":
                data["switches"] = ring(rows)
                anchors = [(f"brake_to_throttle_{i}", e["start"]["time_s"]) for i, e in enumerate(data["switches"], 1)]
            elif case == "16":
                data["hold"] = hill(rows)
                anchors = [("hold", data["hold"]["entry"]["time_s"])]
            else:
                data["bend"] = uturn(rows)
                anchors = [("65_to_69m_peak", data["bend"]["strongest_accel"]["time_s"])]
            for label, time in anchors:
                windows.append((label, [r for r in rows if abs(r["time_s"] - time) <= 2]))
            write_fixture(output / f"{run}.csv", windows)
            findings[case].append(data)
    report = {
        "interpretation": ("On the archived runs the exact SDK send timestamp is not recorded. "
                           "Control in a row follows the received state for that row. Speed-rise intervals "
                           "are observations at specified delta-v thresholds, without a causal attribution."),
        "checksum_scope": "Run source, original telemetry and archived score evidence.",
        "cases": findings,
    }
    (output / "findings.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n",
                                          encoding="utf-8", newline="\n")
    return findings


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    run_audit(parser.parse_args().output)
