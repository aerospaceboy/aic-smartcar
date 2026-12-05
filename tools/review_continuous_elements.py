"""Export the public element ledger from named continuous runs, including unobserved elements."""
import argparse
import csv
import json
from pathlib import Path


def ledger(folder):
    run = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    acceptance = run["acceptance"]
    probe = acceptance.get("continuous_recovery_probe") or {}
    acknowledged_skips = {row["element_index"] for row in probe.get("skipped_elements", [])}
    written_skips = set()
    if probe.get("action") == "skip" and probe.get("request_frame_send_completed"):
        written_skips.add(probe["element_index"])
        if probe.get("confirmation_pose"):
            acknowledged_skips.add(probe["element_index"])
    if probe.get("mode") == "l3-guarded-recovery":
        for element, flag in ((4, "second_skip_frame_send_completed"),
                              (7, "lane_skip_frame_send_completed"),
                              (8, "terminal_skip_frame_send_completed")):
            if probe.get(flag):
                written_skips.add(element)
    for e in acceptance["element_evidence"]:
        entry, end = e["entry"] or {}, e["last_pose"] or {}
        reset = e.get("first_clock_reset") or {}
        sent = probe.get("element_index") == e["index"] and probe.get("request_frame_send_completed")
        next_retry = (probe.get("element_index") == e["index"]-1 and probe.get("retry_frame_send_completed"))
        time_limit, clock = e.get("sdk_time_limit_s"), end.get("sdk_element_time_s")
        overlap = e.get("hard_line_overlap_frames")
        closest = e.get("closest_checkpoint_pose") or {}
        yield {
            "run": folder.name, "scene": run["scene"], "launch_revision": run.get("code_revision"),
            "element": e["index"], "type": e["sdk_name"], "checkpoint_xy": e["sdk_checkpoint_xy"],
            "outcome": e["outcome"], "entry_s": entry.get("elapsed_s"), "duration_s": e["elapsed_s"],
            "last_route_s_m": end.get("route_s_m"), "closest_checkpoint_m": closest.get("checkpoint_distance_m"),
            "last_element_clock_s": clock, "sdk_limit_s": time_limit,
            "remaining_on_last_clock_s": round(time_limit-clock,3) if None not in (clock,time_limit) else None,
            "remaining_before_first_reset_s": (round(time_limit-reset["sdk_time_before_s"],3)
                                               if time_limit is not None and reset.get("sdk_time_before_s") is not None
                                               else None),
            "clock_resets": e.get("clock_resets_in_element"), "first_reset": json.dumps(reset) if reset else None,
            "first_candidate_failure": e.get("candidate_failure"),
            "hard_line_frames": json.dumps(overlap) if e.get("frames_with_nearby_lane_geometry") else None,
            "collision": "unverified", "checkpoint_exit": (e.get("exit") or {}).get("outcome"),
            "skip_request_written": int(e["index"] in written_skips),
            "retry_request_written": int(bool(next_retry or (sent and probe.get("action") == "retry"))),
            "skip_ack_observed": (e["index"] in acknowledged_skips if e["index"] in written_skips else None),
            "rule_points_for_acknowledged_skip": 0 if e["index"] in acknowledged_skips else None,
            "official_element_score": e.get("official_element_score"),
        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dirs", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    rows = [row for folder in args.run_dirs for row in ledger(folder)]
    with args.output.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
