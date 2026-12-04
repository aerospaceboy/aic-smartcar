"""真实场景执行器标定探针（临时工具，用于测量 throttle/brake 增益与滑行阻力）。

在「车辆直行」真实场景中按固定激励序列采集 30Hz 遥测，输出每档位的实测加速度，
标定结果写入 logs/calib/calib_summary.json，作为控制律参数依据。

用法: python tools/calib_probe.py
"""

from __future__ import annotations

import json
import statistics
import sys
import time
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)

from metacar import GearMode, SceneAPI, VehicleControl

OUT = Path(r"F:\aic智能驾驶\logs\calib")
OUT.mkdir(parents=True, exist_ok=True)

# (gear, throttle, brake, duration_s, label)
SEQ: list[tuple[GearMode, float, float, float, str]] = [(GearMode.PARKING, 0.0, 1.0, 0.6, "rest_baseline")]
for lvl in (0.01, 0.02, 0.03, 0.05, 0.08):
    SEQ.append((GearMode.DRIVE, lvl, 0.0, 0.5, f"thr_{lvl:.3f}"))
    SEQ.append((GearMode.DRIVE, 0.0, 1.0, 1.0, f"stop_after_{lvl:.3f}"))
# 巡航段：加速到约 2 m/s 后测滑行阻力与保持油门
SEQ += [
    (GearMode.DRIVE, 0.03, 0.0, 1.2, "accel_to_cruise"),
    (GearMode.DRIVE, 0.00, 0.0, 1.0, "coast_drag"),
    (GearMode.DRIVE, 0.02, 0.0, 1.0, "hold_0.02"),
    (GearMode.DRIVE, 0.05, 0.0, 1.0, "hold_0.05"),
    (GearMode.DRIVE, 0.00, 0.05, 0.4, "brake_0.05"),
    (GearMode.DRIVE, 0.00, 0.10, 0.4, "brake_0.10"),
    (GearMode.DRIVE, 0.00, 0.20, 0.4, "brake_0.20"),
    (GearMode.DRIVE, 0.00, 0.80, 1.5, "final_stop"),
]


def main() -> int:
    api = SceneAPI()
    api.connect()
    static = api.get_scene_static_data()
    print(f"[标定] 场景: {static.sub_scenes[0].name}")

    rows: list[dict] = []
    t_start = time.time()
    idx = 0
    prev_v: float | None = None
    prev_t: float | None = None
    seg = 0
    seg_t0 = 0.0

    for msg, _frames in api.main_loop():
        now = time.time() - t_start
        gear, thr, brk, dur, label = SEQ[seg]
        if now - seg_t0 >= dur:
            seg = min(seg + 1, len(SEQ) - 1)
            seg_t0 = now
            gear, thr, brk, dur, label = SEQ[seg]
        api.set_vehicle_control(VehicleControl(gear=gear, throttle=thr, brake=brk, steering=0.0))

        v = float(msg.main_vehicle.speed)
        sim_t = float(msg.scene_status.used_time) if msg.scene_status else 0.0
        a = 0.0 if prev_v is None or sim_t <= (prev_t or 0) else (v - prev_v) / (sim_t - prev_t)
        rows.append({"t": round(now, 3), "sim_t": round(sim_t, 4), "seg": seg, "label": label,
                     "cmd_gear": gear.name, "cmd_thr": thr, "cmd_brk": brk,
                     "fb_thr": float(msg.main_vehicle.throttle), "fb_brk": float(msg.main_vehicle.brake),
                     "v": round(v, 4), "a": round(a, 3),
                     "x": msg.pose_gnss.pos_x, "y": msg.pose_gnss.pos_y})
        prev_v, prev_t = v, sim_t
        idx += 1
        if seg == len(SEQ) - 1 and now - seg_t0 > 1.4:
            break
        if now > 40:
            break

    # 汇总：按段统计加速度中位数/极值（剔除每段前 3 帧过渡）
    summary: dict[str, dict] = {}
    for si, (_g, thr, brk, _d, label) in enumerate(SEQ):
        accs = [r["a"] for r in rows if r["seg"] == si][3:]
        if not accs:
            continue
        summary[label] = {
            "cmd_thr": thr, "cmd_brk": brk,
            "a_median": round(statistics.median(accs), 3),
            "a_max": round(max(accs), 3), "a_min": round(min(accs), 3),
            "v_median": round(statistics.median([r["v"] for r in rows if r["seg"] == si]), 3),
            "n": len(accs),
        }

    (OUT / "calib_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    with (OUT / "calib_frames.csv").open("w", encoding="utf-8", newline="") as f:
        import csv as _csv
        w = _csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    print(f"\n{'段':<18}{'thr':>6}{'brk':>6}{'v中位':>9}{'a中位':>9}{'a最小':>9}{'a最大':>9}")
    for label, s in summary.items():
        print(f"{label:<18}{s['cmd_thr']:>6.2f}{s['cmd_brk']:>6.2f}{s['v_median']:>9.2f}"
              f"{s['a_median']:>9.2f}{s['a_min']:>9.2f}{s['a_max']:>9.2f}")
    print(f"\n总帧数 {len(rows)} | 标定结果已存 {OUT}")
    api._model_socket.close()
    api._streaming_socket.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
