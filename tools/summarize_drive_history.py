"""Measure a real rolling history experiment; raw frames and handshake stay authoritative."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def segments(t, mask):
    idx = np.flatnonzero(mask)
    if not len(idx):
        return []
    cuts = np.flatnonzero((np.diff(idx) != 1) | (np.diff(t[idx]) <= 0) | (np.diff(t[idx]) > .16)) + 1
    return np.split(idx,cuts)


def summarize(run):
    f = run / "frames.csv"
    with f.open(encoding="utf-8-sig", newline="") as stream:
        allrows = list(csv.DictReader(stream))
    rows = [r for r in allrows if r["element"] == "连续转弯"]
    tr = [json.loads(r["longitudinal_trace"] or "{}") for r in rows]
    t, v, a, x, y, z, echo, b = (np.array([float(r[k]) for r in rows]) for k in
                                  ("sdk_element_time_s","sdk_speed_mps","raw_acceleration_mps2",
                                   "x","y","z","throttle_feedback","brake_feedback"))
    data = json.loads((run/"summary.json").read_bytes())
    phases = np.array([p.get("history_phase", "") for p in tr])
    started = np.flatnonzero(np.isin(phases, ["settle_input","coast","reapply","hold"]))
    release = np.flatnonzero(phases == "stop")
    base = dict(run=run.name, code=data["code_revision"], frames=len(allrows),
                frames_sha256=hashlib.sha256(f.read_bytes()).hexdigest(), closure=data["end_reason"],
                score=data["official_score"], run_abs_accel_over_5=int(data["a_over_5"]),
                raw_run_acceleration=[data["a_min"],data["a_max"]], observed_line_frames=data["lane_cross_frames"])
    if not len(started):
        return {**base,"status":"no_active_history", "task": data["acceptance"].get("l4_clean_turn_trial")}
    begin=started[0]
    end=next((i for i in release if i>begin),started[-1])
    test=np.arange(begin,end+1)
    hold=np.flatnonzero(phases=="hold")
    stat=dict(protocol=tr[begin]["history_protocol"], sdk_duration=t[end]-t[begin],
              test_raw_accel=[a[test].min(),a[test].max()], minimum_speed_mps=v[test].min(),
              peak_mps=v[test].max(), max_age_ms=max(float(rows[i]["sdk_relative_age_ms"]) for i in test),
              limit_cause=data["acceptance"].get("l4_clean_turn_trial",{}).get("history_result"),
              prehold_peak_kmh=float(v[test].max()*3.6),
              max_raw_positive_horizon_prediction_mps2=max(
                  (tr[i]["history_prediction"]["raw_accel_upper"] for i in test if tr[i].get("history_prediction")),
                  default=None))
    if not len(hold):
        return {**base,**stat,"status":"did_not_reach_hold"}
    # The release frame is observed before its outgoing command. Count it as the
    # end of the last verified dwell interval only if the pedal still echoes and time is contiguous.
    expected_pedal = .044 if stat["protocol"]=="capture" else .026
    l, h = int(hold[0]),int(hold[-1])
    if h+1==end and abs(echo[end]-expected_pedal)<.0006 and b[end]<=.001:
        h=end
    H = np.arange(l,h+1)
    dt = np.diff(t[H])
    deltas = np.hypot(np.diff(x[H]),np.diff(y[H]))
    if len(H)<2 or t[h]<=t[l]:
        return {**base, **stat, "status": "single_echo_only"}
    # Six earlier flat-straight records independently select +1 sample for pose integration.
    # This retrospective check never supplies a future frame to the live control loop.
    expected_speed = (v[H[:-1]]+v[H[1:]])*.5
    simultaneous_residual = np.abs(deltas-dt*expected_speed)
    shifted_dt = np.diff(t[l+1:h+2])
    timed_pose = (len(shifted_dt)==len(dt) and np.all((shifted_dt>0)&(shifted_dt<=.16)))
    shifted_residual = np.abs(deltas-shifted_dt*expected_speed) if timed_pose else np.array([np.inf])
    sound = (len(H)>1 and np.array_equal(H[:-1],hold[:len(H)-1]) and np.all((dt>0)&(dt<=.16))
             and np.max(shifted_residual)<.15
             and np.all(np.abs(echo[H]-expected_pedal)<.0006) and np.all(b[H]<=.001)
             and all(rows[i]["gear_feedback"]=="DRIVE" and not rows[i]["guard_conflict"]
                     and not rows[i]["boundary_overlap"] for i in H)
             and all(abs(tr[i]["sdk_sent_throttle"]-expected_pedal)<1e-9 for i in H[:-1]))
    def dwell_bounds(kmh):
        mask=np.zeros(len(rows),dtype=bool)
        mask[H]=v[H]*3.6>kmh
        intervals=segments(t,mask)
        return max((float(t[g[-1]]-t[g[0]]) for g in intervals),default=0.)
    stat.update(hold_valid=bool(sound),hold_duration_s=t[h]-t[l],
                raw_same_frame_pose_error_max_m=float(simultaneous_residual.max()),
                independent_fixed_lag_pose_error_max_m=float(shifted_residual.max()),
                raw_same_frame_error_over_15cm=int((simultaneous_residual>.15).sum()),
                mean_sdk_kmh=3.6*np.trapezoid(v[H],t[H])/(t[h]-t[l]),
                gnss_kmh=3.6*deltas.sum()/(t[h]-t[l]),hold_distance_m=deltas.sum(),
                hold_speed_kmh_range=(3.6*v[H].min(),3.6*v[H].max()),
                hold_raw_accel=[a[H].min(), a[H].max()],hold_grade_delta_m=z[h]-z[l],
                echo_range=[echo[H].min(),echo[H].max()],max_brake_echo=float(max(b[H])),
                min_clearance_speed_cap_mps=min(float(rows[i]["measured_pose_cap_mps"]) for i in H),
                longest_held_input_above_kmh={str(k):dwell_bounds(k) for k in (17.22,17.45,18.,20.,21.,22.,25.,30.)})
    full_mask=np.zeros(len(rows),dtype=bool)
    full_mask[test]=(v[test]*3.6>17.45) & (abs(a[test])<=5.)
    stat["entire_trial_longest_above_17_45_s"]=max((t[g[-1]]-t[g[0]] for g in segments(t,full_mask)),default=0.)
    tail0=t[h]-5.
    if tail0>=t[l]:
        tail=np.flatnonzero((t[H]>tail0))+l
        ts=np.r_[tail0,t[tail]]
        vs=np.r_[np.interp(tail0,t[H],v[H]),v[tail]]
        xs=np.r_[np.interp(tail0,t[H],x[H]),x[tail]]
        ys=np.r_[np.interp(tail0,t[H],y[H]),y[tail]]
        stat.update(last_5s_sdk_kmh=3.6*np.trapezoid(vs,ts)/5.,
                    last_5s_gnss_kmh=3.6*np.hypot(np.diff(xs),np.diff(ys)).sum()/5.)
    status="eight_second_dwell" if sound and t[h]-t[l]>=8. and stat["limit_cause"]=="history_hold_complete" else "partial"
    return {**base,**stat,"status":status}


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("runs",type=Path,nargs="+")
    args=parser.parse_args()
    results=[summarize(f) for f in args.runs]
    args.out.write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf-8")
    for d in results:
        print(d["run"],d["status"],d.get("hold_duration_s"),d.get("last_5s_sdk_kmh"),
              d.get("last_5s_gnss_kmh"),d["run_abs_accel_over_5"])
