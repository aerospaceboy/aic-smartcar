"""Compare high-amplitude steering reversals, tracking error and line overlap on 13."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def summarize(folder):
    summary = json.loads((folder / "summary.json").read_bytes())
    if summary["scene"] != "huandaoshirushichu":
        raise ValueError(f"Expected roundabout trial at {folder}")
    path = folder / "frames.csv"
    with path.open(encoding="utf-8-sig", newline="") as source:
        rows = list(csv.DictReader(source))
    moving = [row for row in rows if float(row["v"]) > 1]
    signs = []
    for row in moving:
        steer = float(row["steer"])
        if abs(steer) >= .8 and (not signs or signs[-1][0] != (steer > 0)):
            signs.append((steer > 0, float(row["sim_t"])))
    errors = np.array([float(row["e"]) for row in moving])
    event_fields = ("sim_t", "s", "v", "a", "v_target", "e", "thr", "brk", "steer",
                    "throttle_feedback", "brake_feedback")
    accel_events = []
    for i, row in enumerate(rows):
        if abs(float(row["a"])) <= 5:
            continue
        event = {k: float(row[k]) if row[k] else None for k in event_fields}
        event.update(frame_index=i, element=row["element"], gear_feedback=row["gear_feedback"],
                     note=row["note"], overlap=row["boundary_overlap"])
        if i:
            event["prior_frame"] = {k: float(rows[i - 1][k]) for k in ("sim_t", "v", "thr", "brk")}
        accel_events.append(event)
    return {
        "run": folder.name, "revision": summary.get("code_revision"),
        "csv_sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "moving_frames": len(moving),
        "moving_frames_abs_steer_ge_0_98": sum(abs(float(row["steer"])) >= .98 for row in moving),
        "steer_reversals_across_both_0_8_thresholds": max(0, len(signs) - 1),
        "median_seconds_between_reversals": float(np.median(np.diff([t for _, t in signs]))) if len(signs) > 1 else None,
        "p95_abs_lateral_error_m": round(float(np.percentile(abs(errors), 95)), 3) if len(errors) else None,
        "max_abs_lateral_error_m": max(abs(errors), default=None),
        "full_footprint_overlap": summary["acceptance"].get("full_footprint_line_overlap_frames"),
        "arrived": summary["arrived"], "seconds": summary["task_time_s"], "accel_over_5": summary["a_over_5"],
        "telemetry_accel_over_5_frames": accel_events,
    }


def plot_window(folders, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True, constrained_layout=True)
    for folder in folders:
        with (folder / "frames.csv").open(encoding="utf-8-sig", newline="") as source:
            rows = [r for r in csv.DictReader(source) if 120 <= float(r["s"]) <= 180]
        summary = json.loads((folder / "summary.json").read_bytes())
        gain = summary.get("run_settings", {}).get("parameters", {}).get("k_steer")
        label = f"{folder.name[:6]}  (gain {gain:g})" if gain is not None else folder.name[:6]
        for ax, field in zip(axes, ("steer", "e")):
            ax.plot([float(r["s"]) for r in rows], [float(r[field]) for r in rows], label=label)
    for ax in axes:
        ax.axhline(0, color="0.5", linewidth=.65)
        ax.grid(alpha=.2)
    axes[0].set_ylabel("Steering command")
    axes[0].legend()
    axes[1].set_ylabel("Lateral error (m)")
    axes[1].set_xlabel("Distance along the published route (m)")
    fig.suptitle("Scenario 13 / same 60 m of the roundabout")
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    if args.plot:
        plot_window(args.folders, args.plot)
    args.output.write_text(json.dumps([summarize(p) for p in args.folders], indent=2) + "\n", encoding="utf-8")
