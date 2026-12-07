"""Recompute turning and startup metrics from archived public SDK samples and route geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def number(value):
    return round(float(value), 5)


def quantile(x, q):
    return number(np.quantile(x, q)) if len(x) else None


def intervals(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return zip(edges[::2], edges[1::2])


def route_curvature(points, station):
    # Use the original SDK route for both sides of A/B, including the two signs of an S bend.
    pts = np.asarray(points, dtype=float)
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    unique = np.r_[True, np.diff(dist) > 1e-7]
    pts, dist = pts[unique], dist[unique]

    def xy(s):
        return np.column_stack([np.interp(s, dist, col) for col in pts.T])

    a, b, c = xy(station - 2.5), xy(station), xy(station + 2.5)
    v, w = b-a, c-b
    denom = np.linalg.norm(v, axis=1) * np.linalg.norm(w, axis=1) * np.linalg.norm(c-a, axis=1)
    cross = v[:, 0] * w[:, 1] - v[:, 1] * w[:, 0]
    return np.divide(2*cross, denom, out=np.zeros_like(cross), where=denom > 1e-7), dist[-1]


def reversals(signed, mask):
    count = 0
    for lo, hi in intervals(mask):
        signs = np.sign(signed[lo:hi][np.abs(signed[lo:hi]) >= 0.002])
        count += int(np.count_nonzero(np.diff(signs)))
    return count


def review(folder):
    directory = next((folder/name for name in ("turn", "ring08") if (folder/name/"motion.jsonl").exists()))
    records = [json.loads(row) for row in (directory/"motion.jsonl").read_bytes().splitlines()]
    all_t = np.array([r["t"] for r in records])
    # Duplicate/non-advancing SDK times have no physical derivative.
    keep = np.r_[True, all_t[1:] > np.maximum.accumulate(all_t)[:-1]]
    rows = [r for r, valid in zip(records, keep) if valid]
    def col(key):
        return np.array([r[key] for r in rows], dtype=float)
    t, v, s, steer = map(col, ("t", "v", "s", "steer"))
    dt = np.diff(t)
    a = np.diff(v)/dt
    jerk = np.diff(a)/((dt[1:] + dt[:-1])/2)
    ds = np.diff(s)
    rate = np.diff(steer)/dt
    xy = np.column_stack((col("x"), col("y")))
    geom_file = directory/"geometry.json"
    geom = json.loads(geom_file.read_bytes())
    k, length = route_curvature(geom["route"], s)
    normal = (s >= 6.0) & (s <= length-6.0)
    bend = normal & (np.abs(k) >= 0.015)
    pedal = col("throttle") - col("brake")
    started = next((lo for lo, hi in intervals(v > 0.5/3.6) if t[hi-1]-t[lo] >= 0.15), len(t))
    stops = []
    for lo, hi in intervals(np.abs(v) <= 0.10):
        if lo <= started or t[hi-1]-t[lo] < 0.50:
            continue
        sample = rows[(lo+hi-1)//2]
        if length-s[lo] < 2.5:
            why = "goal"
        elif sample.get("traffic_cap", math.inf) <= 0.3:
            why = "traffic"
        elif sample.get("boundary_cap", math.inf) <= 0.3 or sample["margin"] <= 0.065:
            why = "boundary"
        elif sample["target"] > 0.5:
            why = "positive_target"
        else:
            why = "unattributed"
        stops.append({"from_s":number(t[lo]),"to_s":number(t[hi-1]),"station_m":number(s[lo]),"reason":why})
    margin = col("margin")
    center_step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    yaw_step = np.abs(np.diff(np.unwrap(col("yaw"))))
    radius = np.hypot(col("length"), col("width"))/2
    swept = np.minimum(margin[1:], margin[:-1]) - 0.5*(center_step + np.maximum(radius[:-1],radius[1:])*yaw_step)
    e = col("e")
    def speed_stats(mask):
        speed = 3.6*v[mask]
        return {"frames":int(mask.sum()),"mean_kmh":number(speed.mean()) if len(speed) else None,
                "min_kmh":quantile(speed,0),"std_kmh":number(speed.std()) if len(speed) else None,
                "p05_kmh":quantile(speed,.05),"max_kmh":quantile(speed,1),
                "pedal_reversals":reversals(pedal,mask)}
    changes = []
    for value in (0.5,5,10,17):
        crossings = np.flatnonzero(v >= value/3.6)
        changes.append(number(t[crossings[0]]-t[0]) if len(crossings) else None)
    summary = json.loads((folder/"summary.json").read_bytes())
    overlap = summary["acceptance"].get("full_footprint_line_overlap_frames")
    source = summary["code_file_sha256"]
    # Report raw jerk and a 0.20 s speed-difference jerk separately. No filtering in exceedance counts.
    centers = t[(t>=t[0]+.20)&(t<=t[-1]-.20)]
    jerk200 = (np.interp(centers+.20,t,v)-2*np.interp(centers,t,v)+np.interp(centers-.20,t,v))/.20**2
    bpair = bend[1:] & bend[:-1]
    output = {
        "run":folder.name, "revision":summary["code_revision"], "tag":summary["tag"],
        "sdk":summary["settlement"]["sdk_event"], "local_break":summary["settlement"]["local_break"],
        "arrived":summary["arrived"], "progress_m":number(s[-1]), "time_s":summary["task_time_s"],
        "curve":speed_stats(bend),"normal":speed_stats(normal),"left_bend_frames":int(np.count_nonzero(bend&(k>0))),
        "right_bend_frames":int(np.count_nonzero(bend&(k<0))),"stops":stops,
        "start_to_0p5_5_10_17_kmh_s":changes,"start_sustained_motion_s":number(t[started]-t[0]) if started<len(t) else None,
        "pedal_both_frames":int(np.count_nonzero((col("brake")>1e-6)&(col("throttle")>1e-6))),
        "curve_steer_rate_p95":quantile(np.abs(rate[bpair]),.95),"steer_rate_abs_max":quantile(np.abs(rate),1),
        "curve_e_rms_m":number(np.sqrt(np.mean(e[bend]**2))) if bend.any() else None,
        "e_abs_max_m":quantile(np.abs(e),1),"raw_a_min":quantile(a,0),"raw_a_max":quantile(a,1),
        "raw_a_over5":int(np.count_nonzero(np.abs(a)>5)), "raw_jerk_abs_p95":quantile(np.abs(jerk),.95),
        "raw_jerk_abs_max":quantile(np.abs(jerk),1), "jerk200_abs_p95":quantile(np.abs(jerk200),.95),
        "curve_a_abs_p95":quantile(np.abs(a[bpair]),.95),
        "curve_jerk_abs_p95":quantile(np.abs(jerk[bpair[1:]&bpair[:-1]]),.95),
        "frame_dt_p50_p95_max_s":[quantile(dt,q) for q in (.5,.95,1)],"nonadvancing_time_frames":int((~keep).sum()),
        "control_modes":sorted({r["phase"] for r in rows}),"max_projection_step_m":quantile(np.abs(ds),1),
        "footprint_marking_min_m":quantile(margin,0),"interframe_clearance_lower_m":quantile(swept,0),
        "line_overlaps":overlap,"contact_frames":summary["acceptance"].get("turn_policy",summary["acceptance"].get("ring08",{})).get("contact_frames"),
        "obstacle_frames":sum(bool(r["obstacles"]) for r in rows), "overspeed_frames":int(np.count_nonzero(v>col("limit")+1e-6)),
        "files":dict((file.name,digest(file)) for file in (geom_file,directory/"motion.jsonl",folder/"frames.csv",
                     folder/"summary.json",folder/"Player.log",folder/"original-window-2.png",folder.parent.parent/"config.json") if file.exists()),
        "source_files":len(source),"source_manifest_sha256":hashlib.sha256(json.dumps(source,sort_keys=True).encode()).hexdigest(),
    }
    return output


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders",type=Path,nargs="+")
    args=parser.parse_args()
    print(json.dumps([review(folder) for folder in args.folders],ensure_ascii=False,indent=2))
