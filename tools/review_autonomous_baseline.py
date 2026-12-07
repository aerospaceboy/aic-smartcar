"""Summarize basic replay results and rank evidence-backed follow-up work."""
import argparse
from collections import Counter
import json
from pathlib import Path

from audit_training import action_evidence, frame_facts, traffic_evidence
from run_basic_autonomous import read, write


def report(root, series):
    local = root/"logs/autonomous-basic"/series
    roster = read(local/"roster.json")
    checkpoint = read(local/"checkpoint.json")
    rows = []
    for planned in roster:
        sid = planned["id"]
        result = checkpoint.get(sid,{})
        raw = result.get("facts",{})
        receipt = result.get("score",{})
        evidence = raw.get("scenario_evidence",{})
        folder = root/result["run"] if result.get("run") else None
        state = result.get("status","queued")
        refreshed = folder/"auto_score.json" if folder else None
        if state=="score_pending" and refreshed and refreshed.is_file():
            replay = read(refreshed)
            if (replay["summary_sha256"]==receipt["summary_sha256"] and replay.get("status")=="verified"
                    and replay.get("revision")==raw.get("source_revision")):
                receipt = replay
                state = "verified_full" if replay["score"]==planned["max"] else "verified_below_ceiling"
        telemetry = frame_facts(folder/"frames.csv") if folder and (folder/"frames.csv").is_file() else {}
        score = receipt.get("score")
        row = dict(
            id=sid, scene=planned["scene"], name=planned["name"], history=planned["history"],
            ceiling=planned["max"], source_candidate=raw.get("source_revision",planned["revision"]),
            source_set_sha256=receipt.get("source_set_sha256"), mode=planned["mode"], state=state,
            score=score, score_source=receipt.get("source"), sdk_event=raw.get("settlement",{}).get("sdk_event"),
            process_exit=raw.get("settlement",{}).get("process_exit"),
            local_break=raw.get("settlement",{}).get("local_break"), score_validation=receipt.get("status"),
            time_s=raw.get("time_s"), route_progress_m=raw.get("route_progress_m"),
            max_speed_mps=raw.get("max_speed_mps"), raw_accel_over5_frames=raw.get("accel_excess_frames"),
            raw_accel_bounds=raw.get("acceleration_mps2"), prohibited_line_overlaps=evidence.get("full_footprint_line_overlap_frames"),
            traffic=traffic_evidence(evidence), task_action=action_evidence(sid,evidence,telemetry),
            signal_evidence=evidence.get("straight_signal_approach_observations"),
            live_overlap_alerts=(evidence.get("nearby_traffic_observations") or {}).get("footprint_overlap_frames_by_type"),
            archive=result.get("run"), scene_version=raw.get("scene_version"),sdk_version=raw.get("sdk_version"),
            argv=raw.get("argv"), attempts=result.get("attempts",[]), summary_sha256=receipt.get("summary_sha256"),
            frames_sha256=raw.get("telemetry_csv_sha256"),
            original_windows=[dict(file=w["file"],sha256=w["sha256"]) for w in receipt.get("windows",[])],
            proof_priority=None,
        )
        if row["state"] in {"startup_unresolved","scenario_incomplete"}:
            row["proof_priority"] = 0
        elif score is not None and score < row["history"]:
            row["proof_priority"] = 1
        elif score is not None and score < row["ceiling"]:
            row["proof_priority"] = 2
        elif row["state"]=="score_pending":
            row["proof_priority"] = 3
        elif score==row["ceiling"] and row["mode"]!="frozen":
            row["proof_priority"] = 4
        rows.append(row)
    queue=sorted((r for r in rows if r["proof_priority"] is not None),
                 key=lambda r:(r["proof_priority"],r["id"]))
    known = [x for x in rows if x["score"] is not None]
    return {
        "series":series, "completed_or_attempted":len(checkpoint), "expected":len(roster),
        "score_sources":dict(Counter(x["score_source"] for x in known)),
        "known_training_subtotal":sum(x["score"] for x in known),
        "possible_score_for_verified_rows":sum(x["ceiling"] for x in known),
        "full_score_single_run_count":sum(x["score"]==x["ceiling"] for x in known),
        "basic_ceiling":sum(x["ceiling"] for x in rows),
        "source_revisions_seen":sorted({r["source_candidate"] for r in rows if r["archive"]}),
        "queue":[r["id"] for r in queue], "rows":rows,
    }


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo",required=True,type=Path)
    parser.add_argument("--series",default="first-pass")
    parser.add_argument("--output",required=True,type=Path)
    args=parser.parse_args()
    result=report(args.main_repo.resolve(strict=True),args.series)
    write(args.output,result)
    print(json.dumps({k:v for k,v in result.items() if k!="rows"},ensure_ascii=False))
