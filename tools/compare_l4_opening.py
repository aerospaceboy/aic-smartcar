"""Compare the opening straight and its initial speed plateau in two archived L4 runs."""

import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def longest_plateau(frames, *, stop_at_20=True):
    """Use consecutive sample endpoints, optionally ending the search on first reaching 20 km/h."""
    longest = {"duration_s": 0., "start_s": None, "end_s": None, "frames": 0}
    start = None
    count = 0
    for row in frames:
        kmh = 3.6 * float(row["sdk_speed_mps"])
        if stop_at_20 and kmh >= 20.:
            break
        if not 17. <= kmh < 17.6:
            start = None
            count = 0
            continue
        t = float(row["sim_t"])
        if start is None:
            start = t
        count += 1
        if (t - start, count) > (longest["duration_s"], longest["frames"]):
            longest = {"duration_s": t - start, "start_s": start, "end_s": t, "frames": count}
    longest["duration_s"] = round(longest["duration_s"], 3)
    return longest


def sustained_20_start(frames):
    start = None
    for row in frames:
        if float(row["sdk_speed_mps"]) * 3.6 < 20.:
            start = None
            continue
        t = float(row["sim_t"])
        if start is None:
            start = t
        if t - start >= 1.:
            return start
    return None


def comfort(rows):
    values = [float(row["raw_acceleration_mps2"]) for row in rows]
    if not values or not all(map(math.isfinite, values)):
        raise ValueError("Missing or non-finite raw SDK acceleration")
    return {"frames": len(values), "over_5": sum(abs(v) > 5. for v in values),
            "min_mps2": round(min(values), 3), "max_mps2": round(max(values), 3)}


def time_at_station(rows, station):
    for a, b in itertools.pairwise(rows):
        sa, sb = float(a["s"]), float(b["s"])
        if sa <= station < sb:
            ta, tb = float(a["sim_t"]), float(b["sim_t"])
            return ta + (tb - ta) * (station - sa) / (sb - sa)
    return None


def measure(run):
    summary = read_json(run / "summary.json")
    records = summary["acceptance"]["element_evidence"]
    first, turn = records[:2]
    if (first["sdk_name"], turn["sdk_name"]) != ("车辆直行", "连续转弯"):
        raise ValueError(f"Unexpected opening elements in {run}")
    if first["outcome"] != "sdk_advanced_after_checkpoint_proximity" or first["clock_resets_in_element"]:
        raise ValueError(f"No uninterrupted opening handoff in {run}")
    frames_file = run / "frames.csv"
    with frames_file.open(encoding="utf-8-sig", newline="") as stream:
        groups = itertools.groupby(csv.DictReader(stream), key=lambda r: r["element"])
        first_name, rows = next(groups)
        opening = list(rows)
        turn_name, rows = next(groups)
        second = list(rows)
    if (first_name, turn_name) != (first["sdk_name"], turn["sdk_name"]):
        raise ValueError(f"Frame order disagrees with SDK element history in {run}")
    if len(opening) != first["pose_frames"] or len(second) != turn["pose_frames"]:
        raise ValueError(f"SDK summary and archived frame counts disagree in {run}")
    frames = opening + second
    if not all(math.isfinite(float(row["sdk_speed_mps"])) for row in frames):
        raise ValueError(f"Non-finite SDK speed in {run}")
    start = float(opening[0]["sim_t"])
    handoff = float(second[0]["sim_t"])
    if abs(handoff - first["exit"]["elapsed_s"]) > .001:
        raise ValueError(f"First turn frame and SDK handoff disagree in {run}")
    first17 = next((float(row["sim_t"]) for row in opening if float(row["sdk_speed_mps"]) * 3.6 >= 17.), None)
    first20 = next((row for row in frames if float(row["sdk_speed_mps"]) * 3.6 >= 20.), None)
    at25 = time_at_station(opening, 25.)
    plateau = longest_plateau(frames)
    return {
        "run": run.name, "revision": summary["code_revision"],
        "frames_sha256": hashlib.sha256(frames_file.read_bytes()).hexdigest(),
        "opening_time_s": round(handoff - start, 3),
        "opening_last_sdk_time_s": round(float(opening[-1]["sdk_element_time_s"]), 3),
        "opening_peak_kmh": round(3.6 * max(float(row["sdk_speed_mps"]) for row in opening), 3),
        "from_25m_to_handoff_s": round(handoff - at25, 3) if at25 is not None else None,
        "handoff_station_m": float(second[0]["s"]),
        "first17_s": first17, "first17_to_handoff_s": round(handoff - first17, 3) if first17 is not None else None,
        "first20_s": float(first20["sim_t"]) if first20 else None,
        "first20_station_m": float(first20["s"]) if first20 else None,
        "first20_element": first20["element"] if first20 else None,
        "sustained20_start_s": sustained_20_start(frames),
        "opening_plateau": longest_plateau(opening, stop_at_20=False), "startup_plateau": plateau,
        "startup_window_closed": first20 is not None,
        "opening_comfort": comfort(opening), "turn_comfort": comfort(second),
        "opening_checkpoint": first["outcome"], "turn_checkpoint": turn["outcome"],
        "opening_line_overlap": first["hard_line_overlap_frames"],
        "turn_line_overlap": turn["hard_line_overlap_frames"],
        "early_control": summary["acceptance"]["l4_clean_turn_trial"].get("opening_straight"),
        "official_score": summary["official_score"],
    }


def compare(reference, candidate):
    a, b = (read_json(run.parents[1] / "config.json") for run in (reference, candidate))
    if any(a[key] != b[key] for key in ("sdk_version", "scene_version", "scene_manifest", "argv", "escape_scope")):
        raise ValueError("SDK, scene, launch parameters, or supervision differ")
    env = dict(b["environment"])
    if env.pop("AIC_L4_EARLY_STRAIGHT", None) != "1" or env != a["environment"]:
        raise ValueError("Expected only the early-straight option to differ")
    summaries = [read_json(run / "summary.json") for run in (reference, candidate)]
    if summaries[0]["run_settings"] != summaries[1]["run_settings"]:
        raise ValueError("Runtime controller settings differ")
    for config, summary in zip((a, b), summaries):
        if config["candidate"] != summary["code_revision"]:
            raise ValueError("Launcher and runtime source revisions differ")
    geometry = [hashlib.sha256((run / "continuous_geometry.json").read_bytes()).hexdigest()
                for run in (reference, candidate)]
    if geometry[0] != geometry[1]:
        raise ValueError("Archived public route geometry differs")
    ref, trial = measure(reference), measure(candidate)
    return {"scene_version": a["scene_version"], "sdk_version": a["sdk_version"],
            "scene_sha256": a["scene_manifest"]["tree_sha256"], "geometry_sha256": geometry[0],
            "reference": ref, "candidate": trial}


def plot_runs(reference, candidate, report, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.sans-serif": ["Microsoft YaHei", "DejaVu Sans"], "axes.unicode_minus": False})
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), layout="constrained", sharey=True)
    cutoff = max(report[key]["first20_station_m"] or report[key]["handoff_station_m"]
                 for key in ("reference", "candidate")) + 4.
    for run, key, color, label in [(reference, "reference", "#475569", "参考"),
                                   (candidate, "candidate", "#007e78", "候选")]:
        with (run / "frames.csv").open(encoding="utf-8-sig", newline="") as f:
            rows = list(itertools.takewhile(
                lambda r: r["element"] in ("车辆直行", "连续转弯") and float(r["s"]) <= cutoff,
                csv.DictReader(f)))
        speeds = [3.6 * float(r["sdk_speed_mps"]) for r in rows]
        handoff = next(i for i, row in enumerate(rows) if row["element"] == "连续转弯")
        for ax, field in zip(axes, ("sim_t", "s")):
            x = [float(r[field]) for r in rows]
            ax.plot(x, speeds, color=color, lw=1.8, label=f"{label} {run.name.split('_')[0]}")
            ax.scatter(x[handoff], speeds[handoff], s=42, marker="D", color=color, zorder=5)
    for ax in axes:
        ax.axhspan(17., 17.6, color="#d89018", alpha=.20, label="17.0–17.6 km/h")
        ax.plot([], [], color="#333", marker="D", lw=0, label="自然切入第 2 项")
        ax.grid(axis="y", alpha=.22)
        ax.set_ylim(bottom=0)
    axes[0].set(xlabel="累计仿真时间（秒）", ylabel="SDK 实测速度（km/h）")
    axes[1].set_xlabel("公开路线里程（米）")
    axes[0].legend(loc="upper left", fontsize=9)
    fig.suptitle("L4 起步至连续转弯入口", fontsize=15)
    fig.savefig(output, dpi=155)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--plot", type=Path, help="Save the speed by simulation time and route distance")
    args = parser.parse_args()
    reference, candidate = args.reference.resolve(), args.candidate.resolve()
    report = compare(reference, candidate)
    if args.plot:
        plot_runs(reference, candidate, report, args.plot)
    print(json.dumps(report, ensure_ascii=False, indent=2))
