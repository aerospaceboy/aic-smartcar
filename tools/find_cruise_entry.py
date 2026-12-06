"""Find measured, continuous forward-drive entry into 19–21 km/h in training telemetry."""
import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
import pandas as pd


def spans(mask):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return zip(np.where(edges == 1)[0], np.where(edges == -1)[0])


def search(root):
    columns = {"sim_t", "sdk_element_time_s", "x", "y", "z", "v", "sdk_speed_mps", "gear", "gear_feedback",
               "thr", "brk", "throttle_feedback", "brake_feedback", "element"}
    paths = subprocess.check_output(["rg", "--files", "--no-ignore", str(root), "-g", "frames.csv"],
                                    encoding="utf-8").splitlines()
    report = {"drive_logs": len(paths), "reached_19": [], "candidate_windows": [], "downhill_windows": [],
              "incomplete_feedback_runs_at_19": [], "goals_kmh": [19, 21]}
    for name in sorted(paths):
        file = Path(name)
        data = pd.read_csv(file, usecols=lambda col: col in columns, encoding="utf-8-sig")
        if len(data) < 2 or not {"x", "y", "v", "sim_t"} <= set(data):
            continue
        def values(preferred, fallback):
            return data[preferred].fillna(data[fallback]).to_numpy(float) if preferred in data else data[fallback].to_numpy(float)
        t = values("sdk_element_time_s", "sim_t")
        v = values("sdk_speed_mps", "v")
        x, y = data["x"].to_numpy(float), data["y"].to_numpy(float)
        dt = np.diff(t, prepend=t[0])
        ds = np.hypot(np.diff(x, prepend=x[0]), np.diff(y, prepend=y[0]))
        vprev = np.r_[v[0], v[:-1]]
        step = (dt > 0) & (dt <= .16) & (abs(ds-.5*(v+vprev)*dt) <= .075)
        if "element" in data:
            el = data["element"].fillna("").to_numpy()
            step[1:] &= el[1:] == el[:-1]
        # Search measured driving for alternative natural descents, including lower-speed runs.
        if {"gear_feedback", "z"} <= set(data):
            z = data["z"].to_numpy(float)
            grade_best = None
            for start, end in spans(step & (data["gear_feedback"] == "DRIVE").to_numpy() & (v > .4)):
                if end - start < 5:
                    continue
                station = np.cumsum(ds[start:end])
                offsets = np.searchsorted(station, station + 12.)
                valid = np.where(offsets < len(station))[0]
                if not len(valid):
                    continue
                ends = offsets[valid]
                grades = (z[start+valid]-z[start+ends])/(station[ends]-station[valid])
                finite = np.isfinite(grades)
                if not any(finite):
                    continue
                idx = np.argmax(np.where(finite, grades, -np.inf))
                if grades[idx] >= .015 and (grade_best is None or grades[idx] > grade_best["fraction"]):
                    j, k = start+valid[idx], start+ends[idx]
                    grade_best = {"fraction": float(grades[idx]), "t": float(t[j]), "xy": [x[j], y[j]],
                                  "z_endpoints": [z[j], z[k]], "speed_range_kmh": [min(v[j:k+1])*3.6, max(v[j:k+1])*3.6]}
            if grade_best:
                report["downhill_windows"].append({"run": file.parent.name, **grade_best})
        if not np.any(v*3.6 >= 19):
            continue
        label = str(file.relative_to(root))
        report["reached_19"].append(label)
        if not {"gear_feedback","throttle_feedback","brake_feedback","thr","brk"} <= set(data):
            report["incomplete_feedback_runs_at_19"].append(label)
            continue
        drive = (data["gear_feedback"] == "DRIVE").to_numpy() & (data["gear"] == "DRIVE").to_numpy()
        no_brake = (data["brk"] == 0).to_numpy() & (data["brake_feedback"] == 0).to_numpy()
        band = (v*3.6 >= 19.) & (v*3.6 <= 21.)
        for j, k in spans(band & drive & no_brake & step):
            pre = j
            while pre > 0 and step[pre] and t[j]-t[pre] < 1.:
                pre -= 1
            entered = (t[j]-t[pre] >= 1. and np.any(v[pre:j]*3.6 < 19.) and
                       np.all(drive[pre:j]) and np.all(no_brake[pre:j]))
            entry_acc = np.diff(v[pre:k])/dt[pre+1:k] if k-pre > 1 else []
            report["candidate_windows"].append(dict(run=file.parent.name, source=label, start=float(t[j]),
                    seconds=float(t[k-1]-t[j]), frames=k-j, distance_m=float(sum(ds[j+1:k])),
                    feedback_throttle_range=[float(data["throttle_feedback"].iloc[j:k].min()),
                                             float(data["throttle_feedback"].iloc[j:k].max())],
                    entered_from_below=bool(entered), max_abs_a_from_approach=max(map(abs,entry_acc),default=None)))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log_root", type=Path)
    parser.add_argument("result", type=Path)
    args = parser.parse_args()
    result = search(args.log_root)
    args.result.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    print("Logs / reached 19 / brake-free windows / verified natural entries / descents:",
          result["drive_logs"], len(result["reached_19"]), len(result["candidate_windows"]),
          sum(w["entered_from_below"] for w in result["candidate_windows"]), len(result["downhill_windows"]))

