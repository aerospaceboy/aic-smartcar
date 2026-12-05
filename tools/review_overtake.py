"""Recalculate overtake evidence from local summary.json and frames.csv archives."""

from __future__ import annotations

import argparse
import ast
import csv
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic.overtake import CHANGE_LEN_MIN, GAP_CONFIRM_SEC, PASS_CLEAR, RETURN_STABLE_SEC, lane_change_duration


def _note_field(row: dict, key: str) -> str | None:
    match = re.search(rf"(?:^| ){key}=([^ ]+)", row["note"])
    return match.group(1) if match else None


def review_archive(run: Path, protected_checkpoint_m: float | None = None) -> dict:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    with (run / "frames.csv").open(encoding="utf-8", newline="") as file:
        frames = list(csv.DictReader(file))
    acceptance = summary["acceptance"]
    budget = acceptance.get("first_blocked_maneuver_budget")
    measured_cap = max((float(row["v"]) for row in frames), default=0.0)
    no_passing_time = (GAP_CONFIRM_SEC + 2.0 * lane_change_duration(measured_cap) + RETURN_STABLE_SEC
                       if measured_cap > 0.0 else None)
    advertised = None
    if budget and budget["sdk_time_left_s"] is not None:
        advertised = round(budget["t_s"] + budget["sdk_time_left_s"], 1)
    elif frames and frames[0].get("element_time_limit"):
        advertised = float(frames[0]["element_time_limit"])
    checkpoint = protected_checkpoint_m if protected_checkpoint_m is not None else summary["route_length_m"]
    pass_cutoff = checkpoint - CHANGE_LEN_MIN
    target_cutoff = pass_cutoff - PASS_CLEAR
    first_track = first_target_too_far = None
    latest_t = None

    target_motion_seen = False
    latest_rest = None
    first_left_unavailable = None
    first_restored_clear = None
    smallest_sampled_clearance = math.inf
    for row in frames:
        t = float(row["sim_t"])
        ego_s = float(row["s"])
        gap = float(row["gap"]) if row.get("gap") else None
        leader_v_hint = _note_field(row, "lead_v")
        if leader_v_hint is not None and gap is not None and ego_s < summary["route_length_m"] - 0.01:
            leader_v = float(leader_v_hint)
            track = _note_field(row, "target"), _note_field(row, "track")
            if first_track is None:
                first_track = track
            if track == first_track and first_target_too_far is None and ego_s + gap > target_cutoff:
                first_target_too_far = {"t_s": t, "ego_s_m": ego_s, "target_s_m": round(ego_s + gap, 3),
                                        "target_id": track[0], "target_track": track[1],
                                        "previous_observed_target_t_s": latest_t}
            if track == first_track:
                latest_t = t
            target_motion_seen |= leader_v > 0.5
            if target_motion_seen and abs(leader_v) <= 0.10:
                latest_rest = {"t_s": t, "target_s_m": round(ego_s + gap, 3),
                               "necessary_ego_s_for_retained_lead_m": round(ego_s + gap + PASS_CLEAR, 3)}

        left = _note_field(row, "left_clear")
        if left == "0" and first_left_unavailable is None:
            conflicts = re.search(r"(?:^| )left_conflicts=(\[[^\]]*\])", row["note"])
            first_left_unavailable = {
                "t_s": t, "ego_s_m": ego_s, "ego_speed_mps": float(row["v"]),
                "reported_conflicting_tracks": ast.literal_eval(conflicts.group(1)) if conflicts else None,
            }
        if left == "1" and first_left_unavailable and first_restored_clear is None:
            first_restored_clear = {"t_s": t, "ego_s_m": ego_s, "ego_speed_mps": float(row["v"]),
                                    "sdk_time_left_s": round(advertised - t, 3) if advertised is not None else None}
        clearance = _note_field(row, "clearance")
        if clearance is not None:
            smallest_sampled_clearance = min(smallest_sampled_clearance, float(clearance))

    return {
        "run": run.name,
        "scene": summary["scene"],
        "route_length_m": summary["route_length_m"],
        "actual_max_speed_mps": measured_cap,
        "official_score": summary["official_score"],
        "task_time_s": summary["task_time_s"],
        "end_progress_m": summary["progress_end_m"],
        "observed_left_lane": acceptance["observed_left_lane"],
        "observed_pass_clear": acceptance["observed_pass_clear"],
        "observed_stable_return": acceptance["observed_return"],
        "observed_line_overlap_frames_by_kind": acceptance.get("full_footprint_line_overlap_frames"),
        "recorded_projected_traffic_overlap": acceptance.get("observed_overlap"),
        "recalculated_minimum_logged_projected_gap_m": (round(smallest_sampled_clearance, 3)
                                                        if math.isfinite(smallest_sampled_clearance) else None),
        "exact_sampled_footprint_review": acceptance.get("independent_footprint_review"),
        "motion_budget_at_first_reject": budget,
        "sdk_time_limit_from_budget_s": advertised,
        "both_changes_plus_stability_at_observed_max_s_before_passing": (
            round(no_passing_time, 3) if no_passing_time is not None else None
        ),
        "last_observed_target_rest_on_path": latest_rest,
        "first_left_unavailable_frame": first_left_unavailable,
        "first_left_clear_after_conflict": first_restored_clear,
        "nominal_return_space": {"checkpoint_m": checkpoint, "min_return_motion_m": CHANGE_LEN_MIN,
                                 "retained_target_lead_m": PASS_CLEAR, "latest_ego_pass_clear_s_m": round(pass_cutoff, 3),
                                 "latest_target_s_m": round(target_cutoff, 3),
                                 "first_target_past_cutoff": first_target_too_far,
                                 "scope": "Optimistic geometry using the existing nominal lane-change distance. "
                                 "Ignores extra stable-return travel and is conditional on the recorded lead track."},
        "states": acceptance["states"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--protected-checkpoint-m", type=float,
                        help="Override the nominal checkpoint projection for the return-space recalculation")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = {
        "scope": (
            "Archived frames provide reported longitudinal gap and clearance; absent paired raw poses and shapes "
            "prevent independent exact footprint checks. SDK time is an observation, not an official score."
        ),
        "runs": [review_archive(run, args.protected_checkpoint_m) for run in args.runs],
    }
    text = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.output is None:
        print(text, end="")
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
