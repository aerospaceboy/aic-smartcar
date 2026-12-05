"""Offline line-only comparison of two terminal parking manoeuvres in slot-relative frames."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from review_parking_lines import line_clearances


def read(folder, name):
    return json.loads((folder / name).read_text(encoding="utf-8"))


def terminal_window(folder, checkpoint):
    with (folder / "frames.csv").open(encoding="utf-8-sig") as f:
        rows = np.array([[float(r[k]) for k in ("x","y","yaw_deg","sim_t")] for r in csv.DictReader(f)])
    distance = np.linalg.norm(rows[:,:2] - checkpoint, axis=1)
    outside = np.flatnonzero(distance > 20)
    first = outside[-1]+1 if len(outside) else 0
    if len(rows)-first < 2 or distance[-1] > 2.5:
        raise ValueError("No measured terminal parking window near the published checkpoint")
    return rows[first:]


def compare(source, dest):
    src_map, dst_map = read(source, "parking_geometry.json"), read(dest, "continuous_geometry.json")
    src_goal = np.array(src_map["sub_scenes"][-1]["end_xyz"][:2])
    dst_goal = np.array(dst_map["sub_scenes"][-1]["end_xyz"][:2])
    src, dst = terminal_window(source, src_goal), terminal_window(dest, dst_goal)
    body = read(source, "summary.json")["acceptance"]["last_planning_geometry"]
    half_l, half_w = body["body_length_m"]/2, body["body_width_m"]/2
    delta = -np.deg2rad(dst[-1,2] - src[-1,2])
    rotation = np.array([[np.cos(delta),-np.sin(delta)],[np.sin(delta),np.cos(delta)]])
    placement = src.copy()
    placement[:,:2] = (src[:,:2]-src_goal) @ rotation.T + dst_goal
    placement[:,2] -= np.rad2deg(delta)
    centred = placement.copy()
    centred[:,:2] += dst[-1,:2] - placement[-1,:2]
    return dict(source=source.name, destination=dest.name,
                measured_source_end_to_checkpoint_m=float(np.linalg.norm(src[-1,:2]-src_goal)),
                measured_destination_end_to_checkpoint_m=float(np.linalg.norm(dst[-1,:2]-dst_goal)),
                method="Final contiguous 20m radial window; align SDK checkpoints and measured terminal "
                       "headings for geometric comparison only. Intermediate times are from each original run.",
                limitations="Fixed historical poses; no neighbouring vehicle sweep, live plan, approach "
                            "reachability, marking width, or training-score inference.",
                measured_source=line_clearances(src_map,src,half_l,half_w,source.name),
                measured_destination=line_clearances(dst_map,dst,half_l,half_w,dest.name),
                hypothetical_checkpoint_alignment=line_clearances(dst_map,placement,half_l,half_w,"offline only"),
                hypothetical_measured_terminal_alignment=line_clearances(dst_map,centred,half_l,half_w,"offline only"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source", type=Path)
    ap.add_argument("destination", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    args.output.write_text(json.dumps(compare(args.source,args.destination), indent=2)+"\n", encoding="utf-8")
