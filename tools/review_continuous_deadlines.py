"""Measure the first published element timeout on an unbroken SDK route."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.geometry import RoutePath


def review(directory):
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    acceptance = summary["acceptance"]
    route = RoutePath(json.loads((directory / "continuous_geometry.json").read_text(encoding="utf-8"))["route_xy"])
    if acceptance["unverified_gaps_m"] or abs(route.length - summary["route_length_m"]) > .01:
        raise ValueError("Raw SDK route and verified run arclength disagree")
    element = next(e for e in acceptance["element_evidence"] if e.get("first_clock_reset")
                   and e["first_clock_reset"]["reason"] == "sdk_timeout_near_deadline")
    begin = element["entry"]
    reset = element["first_clock_reset"]["pose"]
    with (directory / "frames.csv").open(encoding="utf-8-sig") as f:
        rows = [r for r in csv.DictReader(f) if r["element"] == element["sdk_name"]
                and begin["elapsed_s"] <= float(r["sim_t"]) < reset["elapsed_s"]]
    if len(rows) < 2 or float(rows[-1]["element_t"]) < element["sdk_time_limit_s"] - .2:
        raise ValueError("Missing the last advancing frame of the first attempt")
    entry_s = begin["route_s_m"]
    goal_s, goal_offset, _ = route.project(*element["sdk_checkpoint_xy"])
    if abs(goal_offset) > 1 or goal_s <= entry_s:
        raise ValueError("Checkpoint cannot be resolved on the forward reference")
    limit = element["sdk_time_limit_s"]
    seconds = defaultdict(float)
    saturated = 0.
    for a, b in zip(rows, rows[1:]):
        dt = float(b["sim_t"]) - float(a["sim_t"])
        if not 0 < dt <= .2:
            raise ValueError("Sampling gap across measured element")
        label = a["note"].partition("speed_constraint=")[2].split()
        seconds[label[0] if label else "unclassified"] += dt
        if abs(float(a["steer"])) >= .99:
            saturated += dt
    return dict(run=directory.name, element=element["index"], task=element["sdk_name"],
                limit_s=limit, route_to_checkpoint_m=round(goal_s-entry_s,3),
                required_mean_to_checkpoint_mps=round((goal_s-entry_s)/limit,3),
                observed_mean_progress_mps=round((float(rows[-1]["s"])-float(rows[0]["s"]))/sum(seconds.values()),3),
                remaining_route_m=round(goal_s-float(rows[-1]["s"]),3),
                actual_speed_p95_mps=round(float(np.percentile([float(r["v"]) for r in rows],95)),3),
                steering_at_99pct_or_more_s=round(saturated,3),
                command_constraint_s={key:round(value,3) for key,value in seconds.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = {"method": "Route to checkpoint centre, first attempt only. Percentile is an observation; "
                        "the SDK proximity radius and maximal feasible speed are not inferred.",
              "runs":[review(run) for run in args.runs]}
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
