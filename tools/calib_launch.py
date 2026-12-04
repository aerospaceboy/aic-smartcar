"""起步（离合接合）专项标定探针。

回答两个问题：
  Q1 DRIVE + throttle=0 是否有怠速蠕行（若有则可零冲击起步）？
  Q2 从静止开始，哪个油门档位的接合冲击峰值 < 3 m/s²？

每档激励 2.5s，档间用 brake 0.15/0.25 停车 + PARKING 复位离合，保证每次都是静止起步。

用法: python tools/calib_launch.py
"""

from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
from metacar import GearMode, SceneAPI, VehicleControl

OUT = Path(r"F:\aic智能驾驶\logs\calib_launch")
OUT.mkdir(parents=True, exist_ok=True)

D, P = GearMode.DRIVE, GearMode.PARKING
SEQ: list[tuple[GearMode, float, float, float, str]] = [(P, 0.0, 0.0, 0.8, "park_reset")]
for lvl in (0.000, 0.013, 0.015, 0.017):
    SEQ.append((D, lvl, 0.0, 2.5, f"launch_{lvl:.3f}"))
    SEQ += [(D, 0.0, 0.15, 0.9, "stop_a"), (D, 0.0, 0.25, 0.6, "stop_b"), (P, 0.0, 0.0, 0.6, "park_reset")]
SEQ.append((P, 0.0, 0.0, 1.2, "done"))


def main() -> int:
    api = SceneAPI()
    api.connect()
    print(f"[起步标定] 场景: {api.get_scene_static_data().sub_scenes[0].name}")

    rows: list[dict] = []
    t0 = time.time()
    seg, seg_t0 = 0, 0.0
    prev_v = prev_t = None
    for msg, _frames in api.main_loop():
        now = time.time() - t0
        gear, thr, brk, dur, label = SEQ[seg]
        if now - seg_t0 >= dur and seg < len(SEQ) - 1:
            seg += 1
            seg_t0 = now
            gear, thr, brk, dur, label = SEQ[seg]
        api.set_vehicle_control(VehicleControl(gear=gear, throttle=thr, brake=brk, steering=0.0))

        v = float(msg.main_vehicle.speed)
        sim_t = float(msg.scene_status.used_time)
        a = 0.0 if prev_v is None or prev_t is None or sim_t <= prev_t else (v - prev_v) / (sim_t - prev_t)
        rows.append({"t": round(now, 3), "sim_t": round(sim_t, 4), "seg": seg, "label": label,
                     "thr": thr, "brk": brk, "v": round(v, 4), "a": round(a, 3),
                     "y": round(msg.pose_gnss.pos_y, 3)})
        prev_v, prev_t = v, sim_t

        if label == "done" and now - seg_t0 > 1.0:
            break
        if now > 45:
            break

    with (OUT / "launch_frames.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    summary: dict[str, dict] = {}
    for si, (_g, thr, _b, _d, label) in enumerate(SEQ):
        accs = [r["a"] for r in rows if r["seg"] == si]
        if not accs:
            continue
        seg_rows = [r for r in rows if r["seg"] == si]
        summary[label] = {
            "cmd_thr": thr,
            "a_max": round(max(accs), 2), "a_min": round(min(accs), 2),
            "v_start": seg_rows[0]["v"], "v_end": seg_rows[-1]["v"],
            "dy_m": round(seg_rows[-1]["y"] - seg_rows[0]["y"], 3),
            "n": len(accs),
        }
    (OUT / "launch_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"\n{'段':<16}{'thr':>6}{'v_start':>9}{'v_end':>8}{'dy(m)':>8}{'a_min':>8}{'a_max':>8}")
    for label, s in summary.items():
        if label.startswith("launch_") or label == "park_reset":
            print(f"{label:<16}{s['cmd_thr']:>6.3f}{s['v_start']:>9.3f}{s['v_end']:>8.3f}"
                  f"{s['dy_m']:>8.2f}{s['a_min']:>8.2f}{s['a_max']:>8.2f}")
    print(f"\n总帧 {len(rows)} | 结果: {OUT}")
    api._model_socket.close()
    api._streaming_socket.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
