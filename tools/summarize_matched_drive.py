"""Summarize the coast/recovery window using the unfiltered public SDK samples."""
import csv
import json
from math import hypot
from pathlib import Path
from statistics import median
import sys


def summarize(directory):
    with (directory / "direct_frames.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    config = json.loads((directory / "config.json").read_text(encoding="utf-8"))
    result = json.loads((directory / "direct_result.json").read_text(encoding="utf-8"))
    scene, requested = config["argv"][-2:]
    pedal = float(requested)
    result.update(scene=scene, pedal=pedal, revision=config["candidate"], run=directory.name,
                  sdk=config["sdk_version"], scene_version=config["scene_version"])
    sample = [{k: float(v) for k,v in r.items() if k not in ("phase", "reason", "gear")}
              for r in rows if r["phase"] == "recover"]
    if not sample:
        return result
    start = sample[0]["t"]
    r0, r1 = sample[0], sample[-1]
    # Limit steady-state claims to the actual feedback window.
    hold = [r for r in sample if abs(r["echo"]-pedal) < .0006 and abs(r["command"]-pedal)<1e-8]
    def speed_at(seconds):
        if r1["t"] - start < seconds:
            return None
        return min(sample, key=lambda r:abs(r["t"] - start - seconds))["v"]
    def gnss(segment):
        if len(segment) <= 1:
            return None
        a,b=segment[0],segment[-1]
        return hypot(b["x"]-a["x"],b["y"]-a["y"])/(b["t"]-a["t"])
    last_out = max((i for i,r in enumerate(sample) if abs(r["v"]-4.783)>.03), default=-1)
    stable = sample[last_out+1:]
    result.update(initial_mps=r0["v"], start_station=r0["station"], start_z=r0["z"],
                  duration_s=r1["t"]-start, peak_mps=max(r["v"] for r in sample),
                  peak_accel=max(r["a"] for r in sample), min_accel=min(r["a"] for r in sample),
                  v_at_025_050_100_s=[speed_at(s) for s in (.25,.5,1.)],
                  first_478_s=next((r["t"]-start for r in sample if r["v"]>=4.78),None),
                  observed_settle_s=stable[0]["t"]-start if stable and r1["t"]-stable[0]["t"]>=.3 else None,
                  hold_s=hold[-1]["t"]-hold[0]["t"] if hold else 0.,
                  final_v=r1["v"], hold_gnss_mps=gnss(hold), hold_sdk_median=median(r["v"] for r in hold) if hold else None,
                  send_count=len(sample), distinct_frames=len({r["t"] for r in sample}),
                  feedback_max=max(r["echo"] for r in sample), brake_echo_max=max(r["brake_echo"] for r in sample),
                  dt_median=median(r["dt"] for r in sample), dt_max=max(r["dt"] for r in sample),
                  gear_feedback=sorted({r["gear"] for r in rows if r["phase"]=="recover"}),
                  run_over_5=sum(abs(float(r["a"]))>5 for r in rows))
    return result


if __name__=="__main__":
    for name in sys.argv[1:]:
        directory=Path(name)
        report=summarize(directory)
        (directory/"direct_response.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        print(json.dumps(report))
