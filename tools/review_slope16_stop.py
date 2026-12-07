"""Audit scene 16's physical stop using native-resolution SDK speed and time."""
import argparse
import json
from pathlib import Path

from run_basic_autonomous import digest, read


def bands(frames, predicate):
    start = end = None
    results = []
    for frame in frames:
        stamp = frame["t"]
        if not predicate(frame) or (end is not None and stamp-end > 0.075):
            if start is not None:
                results.append((start,end))
            start = end = None
        if predicate(frame):
            start = stamp if start is None else start
            end = stamp
    if start is not None:
        results.append((start,end))
    return results


def review(folder):
    raw = folder/"slope16-motion.jsonl"
    frames = [json.loads(l) for l in raw.read_bytes().splitlines()]
    summary = read(folder/"summary.json")
    score_file = folder/"auto_score.json"
    receipt = read(score_file) if score_file.exists() else {}
    derivative = [(new["v"]-old["v"])/(new["t"]-old["t"]) for old,new in zip(frames,frames[1:]) if new["t"]>old["t"]]
    strict = bands(frames,lambda f: abs(f["error"])<=0.20 and f["v"]==0.0 and f["a"]==0.0)
    parked = bands(frames,lambda f: abs(f["error"])<=0.20 and f["v"]==0.0 and f["a"]==0.0
                   and f["gear_feedback"]=="PARKING")
    park_requests = [f for f in frames if f["gear"]=="PARKING"]
    final = frames[-1]
    start = next((f for f in frames if abs(f["error"]) <= 0.2),None)
    stop_span = [f for f in frames if start is not None and f["t"] >= start["t"]]
    rollback = 0.0
    if stop_span:
        forward = stop_span[0]["s"]
        for f in stop_span:
            forward = max(forward,f["s"])
            rollback = max(rollback,forward-f["s"])
    hold = lambda windows: max((end-begin for begin,end in windows),default=0.0)
    return dict(run=folder.name,revision=summary["code_revision"],score=receipt.get("score"),
                score_source=receipt.get("source"),time_s=summary["task_time_s"],
                sdk_event=summary["settlement"]["sdk_event"], local_break=summary["settlement"]["local_break"],
                acceleration_mps2=[min(derivative),max(derivative)],
                raw_abs_over_5=sum(abs(a)>5 for a in derivative),
                position_error_m=summary["acceptance"]["position_error_m"],
                strict_hold_s=hold(strict),strict_p_feedback_hold_s=hold(parked),
                first_park_speed_mps=park_requests[0]["v"] if park_requests else None,
                first_park_command_s=park_requests[0]["t"] if park_requests else None,
                parking_feedback_s=summary["acceptance"]["parking_gear_feedback_s"],
                safety_stop_frames=summary["acceptance"]["safety_stop_frames"],
                last_error_m=final["error"],last_speed_mps=final["v"],
                rollback_after_entering_tolerance_m=rollback,
                prohibited_line_overlaps=summary["acceptance"]["full_footprint_line_overlap_frames"],
                sdk_motion_sha256=digest(raw),summary_sha256=digest(folder/"summary.json"),
                source_set_sha256=receipt.get("source_set_sha256"),
                independent_parking_rule_s=5.0)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders",nargs="+",type=Path)
    args=parser.parse_args()
    print(json.dumps([review(d) for d in args.folders],ensure_ascii=False,indent=2))
