"""Replay longitudinal, actuator and rectangle evidence from archived overtake runs."""

from __future__ import annotations

import argparse
import ast
import csv
import hashlib
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aic.overtake import CHANGE_LEN_MIN, GAP_CONFIRM_SEC, PASS_CLEAR, RETURN_STABLE_SEC, lane_change_duration
from tools.review_overtake import _note_field


def number(row: dict, key: str) -> float | None:
    value = row.get(key)
    return float(value) if value else None


def rounded(value: float) -> float:
    return round(value, 3)


def track_row(row: dict) -> bool:
    return number(row, "gap") is not None and _note_field(row, "track") not in (None, "none")


def frame(row: dict) -> dict:
    result = {"t_s": number(row, "sim_t"), "ego_s_m": number(row, "s"), "ego_speed_mps": number(row, "v"),
              "lead_center_gap_m": number(row, "gap"), "target_id": _note_field(row, "target"),
              "target_track": _note_field(row, "track")}
    if track_row(row):
        result["lead_s_m"] = rounded(result["ego_s_m"] + result["lead_center_gap_m"])
    return result


def snapshot_rectangles(sample: dict) -> dict:
    """Recheck the one archived pose pair on all four separating axes."""
    x, y, ego_yaw = sample["ego_pose_xy_yaw_rad"]
    ox, oy, obstacle_yaw = sample["obstacle_pose_xy_yaw_rad"]
    ego_size = sample["ego_length_width_m"]
    obstacle_size = sample["obstacle_length_width_m"]

    def extent(dimensions, yaw, axis):
        return (dimensions[0] * abs(math.cos(yaw - axis)) + dimensions[1] * abs(math.sin(yaw - axis))) / 2.0

    gaps = []
    for axis in (ego_yaw, ego_yaw + math.pi / 2, obstacle_yaw, obstacle_yaw + math.pi / 2):
        center_separation = abs((ox - x) * math.cos(axis) + (oy - y) * math.sin(axis))
        gaps.append(center_separation - extent(ego_size, ego_yaw, axis) - extent(obstacle_size, obstacle_yaw, axis))
    return {"t_s": rounded(sample["t_s"]), "sdk_obstacle_id": sample["sdk_obstacle_id"],
            "obstacle_track": sample["obstacle_track"], "ego_axis_gaps_m": [rounded(gap) for gap in gaps[:2]],
            "obstacle_axis_gaps_m": [rounded(gap) for gap in gaps[2:]],
            "positive_area_overlap": max(gaps) < -1e-6}


def measured_controls(rows: list[dict]) -> dict | None:
    if not rows:
        return None

    def stats(key):
        values = [value for row in rows if (value := number(row, key)) is not None]
        return ({"n": len(values), "min": round(min(values), 4), "median": round(statistics.median(values), 4),
                 "max": round(max(values), 4)} if values else None)

    return {"first_t_s": number(rows[0], "sim_t"), "last_t_s": number(rows[-1], "sim_t"),
            **{key: stats(key) for key in ("v", "v_target", "thr", "brk", "throttle_feedback", "brake_feedback")},
            "published_v_limit_samples": sum(number(row, "v_limit") is not None for row in rows)}


def lane_conflict_intervals(rows: list[dict]) -> list[dict]:
    intervals = []
    blocked = None
    for row in rows:
        clear = _note_field(row, "left_clear")
        if clear == "0":
            if blocked is None:
                raw_conflicts = row["note"].partition("left_conflicts=")[2].partition(" return_conflicts=")[0]
                blocked = {"start": frame(row), "first_candidate_conflicts":
                           ast.literal_eval(raw_conflicts) if raw_conflicts else None}
            blocked["last_blocked"] = frame(row)
        elif blocked is not None:
            if clear == "1":
                blocked["first_clear"] = frame(row)
            intervals.append(blocked)
            blocked = None
    if blocked is not None:
        intervals.append(blocked)
    return intervals


def time_left_at(row: dict) -> float | None:
    elapsed = number(row, "element_t")
    limit = number(row, "element_time_limit")
    return None if elapsed is None or limit is None else limit - elapsed


def approximate_opening_forecast(budget: dict, dt: float) -> dict | None:
    """Recreate the recorded constant-speed forecast using the rounded input fields."""
    entry = budget["entry_speed_mps"]
    lead = budget["target_speed_mps"]
    ego = budget["effective_pass_speed_mps"]
    if min(entry, ego) <= 0 or ego <= lead:
        return None
    outbound_time = GAP_CONFIRM_SEC + lane_change_duration(entry)
    outbound_gain = (entry - lead) * outbound_time
    pass_time = max(0.0, budget["target_gap_m"] + PASS_CLEAR - outbound_gain) / (ego - lead)
    return_time = lane_change_duration(ego) + RETURN_STABLE_SEC
    distance = entry * outbound_time + ego * (pass_time + dt + return_time)
    return {"dt_s": dt, "closing_speed_during_pass_mps": rounded(ego - lead),
            "outbound_relative_gain_m": rounded(outbound_gain), "passing_time_s": rounded(pass_time),
            "total_m": rounded(distance), "total_s": rounded(outbound_time + pass_time + dt + return_time),
            "difference_from_archived_total_m": rounded(distance - budget["required_m"])}


def opening_bounds(rows: list[dict], budget: dict, observed_cap: float, route_length: float) -> dict:
    # The CSV road coordinate clamps at route_length. Discard endpoint-clamped rows.
    index = min(range(len(rows)), key=lambda i: abs(float(rows[i]["sim_t"]) - budget["t_s"]))
    current = rows[index]
    start = frame(current)
    dt = rounded(start["t_s"] - float(rows[index - 1]["sim_t"])) if index > 0 else 0.0
    remaining = time_left_at(current)
    if remaining is None:
        remaining = budget["sdk_time_left_s"]
    deadline = start["t_s"] + remaining if remaining is not None else math.inf
    protected_limit = budget["s_m"] + budget["available_m"]
    lead_trace = [frame(row) for row in rows if float(row["sim_t"]) >= start["t_s"] and track_row(row)
                  and _note_field(row, "track") == start["target_track"]
                  and _note_field(row, "target") == start["target_id"]
                  and float(row["s"]) < route_length - 0.01]

    def lead_bound(limit):
        # Grant instant access to the run's peak speed, zero clearance constraints,
        # and hold ego at the spatial cap while preserving the archive's lead.
        possible = [(min(limit, start["ego_s_m"] + observed_cap * (sample["t_s"] - start["t_s"]))
                     - sample["lead_s_m"], sample) for sample in lead_trace if sample["t_s"] <= deadline]
        if not possible:
            return None
        lead, sample = max(possible, key=lambda pair: pair[0])
        first_pass = next((
            {"t_s": point["t_s"], "target_s_m": point["lead_s_m"],
             "optimistic_ego_s_m": rounded(gain + point["lead_s_m"]), "optimistic_ego_lead_m": rounded(gain)}
            for gain, point in possible if gain > PASS_CLEAR
        ), None)
        return {"ego_coordinate_cap_m": rounded(limit), "maximum_optimistic_ego_lead_m": rounded(lead),
                "peak_sample_t_s": sample["t_s"], "target_s_m": sample["lead_s_m"],
                "first_sample_meeting_pass_clear": first_pass}

    return {"recorded_budget": budget, "travel_deficit_m": rounded(budget["required_m"] - budget["available_m"]),
            "time_deficit_s": (rounded(budget["required_s"] - budget["sdk_time_left_s"])
                               if budget["sdk_time_left_s"] is not None else None),
            "first_rejected_frame": start,
            "constant_speed_forecast_recomputed_with_rounded_inputs": approximate_opening_forecast(budget, dt),
            "deadline_on_simulation_clock_s": rounded(deadline) if math.isfinite(deadline) else None,
            "lead_axis_gain_by_first_conflict": None,
            "same_track_samples": len(lead_trace),
            "lead_bound_without_return_distance": lead_bound(protected_limit),
            "lead_bound_reserving_nominal_return_distance": lead_bound(protected_limit - CHANGE_LEN_MIN)}


def latest_clear_window(interval: dict, rows: list[dict], cap: float) -> dict | None:
    clear = interval.get("first_clear")
    if clear is None or clear["lead_center_gap_m"] is None or cap <= 0:
        return None
    row = next(row for row in rows if float(row["sim_t"]) == clear["t_s"])
    remaining = time_left_at(row)
    if remaining is None:
        return None
    needed = max(0.0, clear["lead_center_gap_m"] + PASS_CLEAR)
    pass_only = needed / cap
    pass_and_stable = pass_only + RETURN_STABLE_SEC
    pass_then_full_return = pass_and_stable + lane_change_duration(cap)
    return {
        "sdk_advertised_deadline_s": rounded(clear["t_s"] + remaining), "time_left_s": rounded(remaining),
        "relative_displacement_needed_m": rounded(needed),
        "pass_only_s_at_peak_with_stationary_lead": rounded(pass_only),
        "pass_plus_stability_with_zero_time_return_s": rounded(pass_and_stable),
        "pass_plus_stability_time_shortfall_s": rounded(pass_and_stable - remaining),
        "pass_then_existing_return_and_stability_s": rounded(pass_then_full_return),
        "existing_return_time_shortfall_s": rounded(pass_then_full_return - remaining),
    }


def audit(run: Path) -> dict:
    summary_file, frames_file = run / "summary.json", run / "frames.csv"
    summary = json.loads(summary_file.read_text(encoding="utf-8"))
    with frames_file.open(encoding="utf-8", newline="") as source:
        rows = list(csv.DictReader(source))
    acceptance = summary.get("acceptance", {})
    first = acceptance.get("first_blocked_maneuver_budget")
    intervals = lane_conflict_intervals(rows)
    cap = max(float(row["v"]) for row in rows)
    if intervals and intervals[-1].get("first_clear"):
        intervals[-1]["optimistic_time_check"] = latest_clear_window(intervals[-1], rows, cap)

    opening = opening_bounds(rows, first, cap, summary["route_length_m"]) if first else None
    if opening and intervals:
        initial = opening["first_rejected_frame"]
        conflict = intervals[0]["start"]
        if (conflict["t_s"] > initial["t_s"] and conflict["target_id"] == initial["target_id"]
                and conflict["target_track"] == initial["target_track"]):
            opening["lead_axis_gain_by_first_conflict"] = {
                "elapsed_s": rounded(conflict["t_s"] - initial["t_s"]),
                "ego_travel_m": rounded(conflict["ego_s_m"] - initial["ego_s_m"]),
                "lead_travel_m": rounded(conflict["lead_s_m"] - initial["lead_s_m"]),
                "gap_closed_m": rounded(initial["lead_center_gap_m"] - conflict["lead_center_gap_m"]),
                "confirmed_outbound_duration_s_from_forecast": first["outbound_time_s"],
            }

    states = acceptance.get("states", [])
    change = next((state for state in states if state["state"] == "CHANGE_LANE"), None)
    pass_clear = next((state for state in states if state["state"] == "CHECK_RETURN"), None)
    measured_pass = None
    if change and pass_clear:
        elapsed = pass_clear["t_s"] - change["t_s"]
        ego_travel = pass_clear["s_m"] - change["s_m"]
        gain = change["gap_m"] - pass_clear["gap_m"]
        measured_pass = {"change_to_pass_clear_s": rounded(elapsed), "ego_travel_m": rounded(ego_travel),
                         "relative_gain_m": rounded(gain),
                         "target_travel_m": rounded(ego_travel - gain),
                         "average_relative_gain_mps": rounded(gain / elapsed),
                         "pass_clear_past_nominal_checkpoint_m":
                         rounded(pass_clear["s_m"] - summary["route_length_m"])}

    overlap = acceptance.get("independent_footprint_review", {})
    sample = overlap.get("minimum_signed_clearance_sample")
    near_limit = [row for row in rows if track_row(row) and float(row["s"]) < summary["route_length_m"] - 0.01]
    control_start = first["t_s"] if first else change["t_s"] if change else None
    opening_controls = []
    if control_start is not None:
        control_end = min([control_start + 4.0] + [interval["start"]["t_s"] for interval in intervals])
        opening_controls = [row for row in rows if control_start <= float(row["sim_t"]) <= control_end]
    high_target = [row for row in rows if (number(row, "v_target") or 0) >= 5.95
                   and _note_field(row, "OT") in {"CHANGE_LANE", "PASS"}]
    return {
        "run": run.name, "scene": summary["scene"], "score": summary.get("official_score"),
        "inputs_sha256": {source.name: hashlib.sha256(source.read_bytes()).hexdigest()
                          for source in (summary_file, frames_file)},
        "route_length_m": summary["route_length_m"], "recorded_peak_speed_mps": cap,
        "actual_transitions": states, "observed_stable_return": acceptance.get("observed_return"),
        "observed_change_through_pass_clear": measured_pass,
        "closest_signed_target_gap_before_nominal_route_end": frame(min(near_limit, key=lambda row: float(row["gap"])))
        if near_limit else None,
        "opening": opening,
        "observed_projected_lane_conflict_intervals": intervals,
        "controls_at_opening_or_change_start": measured_controls(opening_controls),
        "controls_during_logged_6mps_target_outbound_or_pass": measured_controls(high_target),
        "controls_in_first_second_after_last_conflict": measured_controls([
            row for row in rows if intervals and (clear := intervals[-1].get("first_clear"))
            and clear["t_s"] <= float(row["sim_t"]) <= clear["t_s"] + 1.0]),
        "recorded_projected_overlap": acceptance.get("observed_overlap"),
        "recorded_full_footprint_line_overlap_frames": acceptance.get("full_footprint_line_overlap_frames"),
        "recorded_near_obstacles_frames": overlap.get("frames_with_nearby_published_objects"),
        "recorded_sampled_footprint_overlap_frames": overlap.get("sampled_footprint_overlap_frames"),
        "independent_rectangle_recheck_of_archived_minimum_sample": snapshot_rectangles(sample) if sample else None,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = {
        "assumptions": [
            "First-reject budget is the archived candidate forecast at measured entry and capped passing speeds. "
            "The sensitivity replay keeps the sampled same-target motion and grants instantaneous peak ego speed. "
            "It does not certify future traffic or motion with altered commands.",
            "The post-conflict check grants instant peak speed and a stationary lead. It compares against "
            "the published SDK time window, with passing clearance and stable return kept sequential.",
            "The rectangle recheck covers only the archived minimum sample. Other footprint counts are archived "
            "observations, with gaps between samples and no swept-motion proof.",
            "Command statistics and available feedback describe recorded behavior only, with no actuator hard-limit inference.",
        ],
        "constants": {"required_ego_lead_m": PASS_CLEAR, "nominal_return_travel_m": CHANGE_LEN_MIN,
                      "return_stability_s": RETURN_STABLE_SEC},
        "runs": [audit(run) for run in args.runs],
    }
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
