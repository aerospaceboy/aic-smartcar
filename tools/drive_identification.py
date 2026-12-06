"""Identify longitudinal response from public pedal, GNSS and SDK speed observations."""
import argparse
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path

import numpy as np

RUNS = ("180552", "182339", "185213", "185945", "192508", "192716")
PROFILE_FILE = Path(__file__).resolve().parents[1] / "aic" / "drive_history_026.json"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_direct(root, run):
    p, = root.glob("*" + run + "/direct_frames.csv")
    with p.open(encoding="utf-8-sig", newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["phase"] == "recover"]
    cfg = json.loads((p.parent / "config.json").read_bytes())
    channels = ("t", "v", "a", "echo", "command", "x", "y", "brake_echo")
    values = {k: np.array([float(r[k]) for r in rows]) for k in channels}
    values["t"] -= values["t"][0]
    assert np.all(np.diff(values["t"]) > 0) and all(r["gear"] == "DRIVE" for r in rows)
    return p, cfg, values


def build_reference(root, run="190840"):
    src, cfg, a = read_direct(root, run)
    # Single fixed low-effort waveform at a matched rolling entry, no high-effort extrapolation.
    step = .05
    anchors = np.arange(31) * step
    def interval(t):
        sel = (a["t"] >= t - .10) & (a["t"] <= t + .26)
        return [float(np.min(a["a"][sel]) - .75), float(np.max(a["a"][sel]) + .75)]
    return dict(source=src.parent.name, frames_sha256=digest(src), revision=cfg["candidate"],
                input_pedal=float(cfg["argv"][-1]), initial_mps=float(a["v"][0]), bin_s=step,
                horizon_s=.16, speed_delta=(np.interp(anchors, a["t"], a["v"]) - a["v"][0]).tolist(),
                predicted_raw_acceleration=[interval(t) for t in anchors],
                scope="flat straight, drive, released brake, coast to 4.52 m/s, single matched pedal ramp over 0.70s")


def check_reference(ref, root, run):
    p, cfg, a = read_direct(root, run)
    anchors = np.arange(len(ref["speed_delta"])) * ref["bin_s"]
    checked, misses, largest, bad_speed = 0, 0, 0., 0.
    for i, t in enumerate(a["t"]):
        if t + ref["horizon_s"] > min(a["t"][-1], anchors[-1]):
            break
        b = min(len(anchors) - 1, int(t / ref["bin_s"]))
        future = a["a"][(a["t"] >= t) & (a["t"] <= t + ref["horizon_s"])]
        lo, hi = ref["predicted_raw_acceleration"][b]
        misses += int(np.min(future) < lo or np.max(future) > hi)
        largest = max(largest, abs(lo), abs(hi))
        expected = a["v"][0] + np.interp(t, anchors, ref["speed_delta"])
        bad_speed = max(bad_speed, abs(float(a["v"][i]) - expected))
        checked += 1
    return dict(run=p.parent.name, sha256=digest(p), code=cfg["candidate"], forecast_frames=checked,
                raw_future_outside=misses, max_prediction_abs_mps2=largest, max_speed_error_mps=bad_speed,
                entry_mps=float(a["v"][0]), peak_mps=float(np.max(a["v"])),
                raw_acceleration_range=[np.min(a["a"]), np.max(a["a"])])


def spans(mask):
    idx = np.flatnonzero(mask)
    return list(np.split(idx, np.flatnonzero(np.diff(idx) != 1) + 1)) if len(idx) else []


def archive(root, run, writer):
    f, = root.glob("*/runs/" + run + "_*/frames.csv")
    with f.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    enriched, trial, previous = [], [], None
    epoch = 0
    for i, row in enumerate(rows):
        tr = json.loads(row["longitudinal_trace"] or "{}")
        t, v, x, y = (float(row[k]) for k in ("sdk_element_time_s", "sdk_speed_mps", "x", "y"))
        dt, ds, gnss = None, None, None
        if previous:
            pt, pv, px, py, element = previous
            dt, ds = t-pt, math.hypot(x-px, y-py)
            if element != row["element"] or dt <= 0 or dt > .16 or abs(ds-.5*abs(v+pv)*dt) > .15:
                epoch += 1
            else:
                gnss = ds / dt
        previous = t, v, x, y, row["element"]
        command = tr.get("sdk_sent_throttle", row["thr"])
        brake = tr.get("sdk_sent_brake", row["brk"])
        writer.writerow((run, i, row["element"], epoch, t, row["wall_s"], tr.get("sdk_send_monotonic_s"),
                         dt, x, y, row["z"], row["yaw_deg"], ds, gnss, v, row["raw_acceleration_mps2"],
                         command, row["throttle_feedback"], brake, row["brake_feedback"], row["gear"],
                         row["gear_feedback"], row["turn_state"], tr.get("mode"), row["sdk_relative_age_ms"],
                         row["guard_conflict"], row["boundary_overlap"], row["gnss_speed_mps"], "post_send" if "sdk_sent_throttle" in tr else "csv"))
        if row["element"] != "连续转弯":
            continue
        a = float(row["raw_acceleration_mps2"] or 0)
        u = float(row["throttle_feedback"])
        enriched.append((t, v, a, u, float(command), float(row["brake_feedback"]), x, y, epoch, float(row["z"]), float(row["gnss_speed_mps"])))
        if "calibration_target" in tr or tr.get("straight_coast_phase") in ("coast", "reapply"):
            trial.append(len(enriched)-1)
    q = np.array(enriched)
    first, last = trial[0], trial[-1]
    last_eval = min(len(q)-1, last + 1)
    sel = q[first:last_eval+1]
    # Same raw poses and unrounded clocks, selected before either high-effort event.
    flat = q[(q[:,8]==q[first,8]) & (q[:,0]>10) & (q[:,0]<27)]
    distances = np.hypot(np.diff(flat[:,6]),np.diff(flat[:,7]))
    intervals = np.diff(flat[:,0])
    speeds = .5*(flat[1:,1]+flat[:-1,1])
    indices = np.arange(2,len(intervals)-2)
    gnss_clock_alignment = {}
    for lag in (-1,0,1):
        residual = np.abs(distances[indices]-speeds[indices]*intervals[indices+lag])
        gnss_clock_alignment[str(lag)] = dict(n=len(residual), mean_error_m=np.mean(residual),
                                              max_error_m=np.max(residual))
    holds = []
    for level in (.034, .037, .040, .043, .046, .048, .104, .115, .129, .142, .800):
        for g in spans((np.abs(sel[:, 3]-level)<.00055) & (np.abs(sel[:, 4]-level)<.00001)):
            seg = sel[g]
            duration = seg[-1, 0] - seg[0, 0]
            if duration < .5:
                continue
            holds.append(dict(pedal=level, duration_s=duration, sdk_kmh=float(np.median(seg[:,1])*3.6),
                              displacement_kmh=3.6*math.hypot(*(seg[-1,6:8]-seg[0,6:8]))/duration))
    cut = next((i for i in range(first, len(q)) if q[i,3]>.75 and q[i,4]==0), None)
    details = {}
    withdrew = {}
    if cut is not None:
        withdrew = dict(time_s=q[cut,0], previous_command=q[cut-1,4], echoed=q[cut,3],
                        raw_acceleration_pair=q[cut:cut+2,2].tolist())
    if cut is not None and max(q[cut:cut+2,2]) > 5.:
        high = next((g for g in spans((np.arange(len(q))>=cut) & (q[:,1]>=20/3.6))), [])
        onset = q[cut]
        peak = cut+int(np.argmax(q[cut:,1]))
        before = q[first:cut+1]
        details = dict(before_commands=q[cut-2:cut,4].tolist(), feedback=onset[3],
                       physics_channels_before_cut=dict(
                           sdk_mps=q[cut-4:cut+1,1].tolist(), gnss_velocity_mps=q[cut-4:cut+1,10].tolist(),
                           previous_frame_interval_s=float(onset[0]-q[cut-1,0])),
                       cut_s=onset[0], past_5s_raw_range=[min(q[(q[:,0]>=onset[0]-5)&(q[:,0]<onset[0]),2]),
                       max(q[(q[:,0]>=onset[0]-5)&(q[:,0]<onset[0]),2])],
                       pedal_integral_seconds=float(np.dot(before[:-1,3], np.diff(before[:,0]))),
                       consecutive_a=q[cut:cut+2,2].tolist(), feedback_after_cut=q[cut+1,3],
                       raw_speed_peak_kmh=3.6*q[peak,1], cut_to_peak_s=q[peak,0]-onset[0],
                       uninterrupted_above20_s=q[high[-1],0]-q[high[0],0] if len(high) else 0.,
                       protected_braking=True, brake_echo_at_and_after_cut=q[cut:cut+2,5].tolist())
    return dict(run=run, frame_sha256=digest(f), revision=json.loads((f.parent/"summary.json").read_bytes())["code_revision"],
                rows=len(rows), trial_s=[sel[0,0],sel[-1,0]], entry_mps=sel[0,1], trial_min_mps=min(sel[:,1]),
                peak_feedback=max(sel[:,3]), trial_delta_z_m=sel[-1,9]-sel[0,9],
                pose_clock_alignment=gnss_clock_alignment, plateau_holds=holds, withdrawal=withdrew, onset=details,
                trial_pedal_integral_s=float(np.dot(sel[:-1,3],np.diff(sel[:,0]))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--write-reference", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    ref = build_reference(args.root)
    upper_ref = build_reference(args.root, "190917")
    ref["upper_reference"] = upper_ref
    if args.write_reference:
        PROFILE_FILE.write_text(json.dumps(ref, indent=2)+"\n", encoding="utf-8")
    with gzip.open(args.output/"six-runs-aligned.csv.gz", "wt", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow("run frame element epoch sdk_s wall_s send_monotonic_s dt_s x y z yaw_deg ds_m gnss_mps sdk_mps raw_a sent_throttle echoed_throttle sent_brake echoed_brake sent_gear echoed_gear turn_state controller age_ms conflict overlap raw_gnss_velocity_mps command_source".split())
        results = [archive(args.root, run, writer) for run in RUNS]
    report = dict(runs=results, response_validation=check_reference(ref,args.root,"190956"),
                  upper_reference_validation=check_reference(upper_ref,args.root,"191037"),
                  note="GNSS intervals with ambiguous epoch/clock/pose have a blank derived speed; all original samples retained.")
    (args.output/"identification.json").write_text(json.dumps(report,ensure_ascii=False,indent=2), encoding="utf-8")
    print("runs",len(results),"aligned frames",sum(r["rows"] for r in results),report["response_validation"])


if __name__ == "__main__":
    main()
