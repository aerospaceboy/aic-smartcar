"""起步脉冲（PWM）标定：验证能否在不连续给油的情况下把接合冲击压到 5 m/s² 以下。

对比三种起步激励：
  P_CONT : thr 0.013 连续保持 3s（已知峰值 ~8.2 m/s²，作为对照）
  P_PWM1 : thr 0.013 通 0.20s / 断 0.60s，循环 5 次
  P_PWM2 : thr 0.020 通 0.10s / 断 0.50s，循环 6 次

用法: python tools/calib_pwm.py
"""

from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
from metacar import GearMode, SceneAPI, VehicleControl

OUT = Path(r"F:\aic智能驾驶\logs\calib_pwm")
OUT.mkdir(parents=True, exist_ok=True)
D, P = GearMode.DRIVE, GearMode.PARKING


def build_seq() -> list[tuple[GearMode, float, float, float, str]]:
    seq: list[tuple[GearMode, float, float, float, str]] = [(P, 0.0, 0.0, 0.8, "reset")]

    def stop() -> None:
        seq.extend([(D, 0.0, 0.15, 0.9, "stop_a"), (D, 0.0, 0.25, 0.6, "stop_b"), (P, 0.0, 0.0, 0.7, "reset")])

    seq.append((D, 0.013, 0.0, 3.0, "P_CONT"))
    stop()
    for _ in range(5):                      # P_PWM1: 通0.2s / 断0.6s
        seq.append((D, 0.013, 0.0, 0.20, "P_PWM1_on"))
        seq.append((D, 0.0, 0.0, 0.60, "P_PWM1_off"))
    stop()
    for _ in range(6):                      # P_PWM2: 通0.1s / 断0.5s
        seq.append((D, 0.020, 0.0, 0.10, "P_PWM2_on"))
        seq.append((D, 0.0, 0.0, 0.50, "P_PWM2_off"))
    stop()
    seq.append((P, 0.0, 0.0, 1.0, "done"))
    return seq


def main() -> int:
    api = SceneAPI()
    api.connect()
    print(f"[PWM标定] 场景: {api.get_scene_static_data().sub_scenes[0].name}")
    seq = build_seq()

    rows: list[dict] = []
    t0 = time.time()
    seg, seg_t0 = 0, 0.0
    prev_v = prev_t = None
    for msg, _fr in api.main_loop():
        now = time.time() - t0
        gear, thr, brk, dur, label = seq[seg]
        if now - seg_t0 >= dur and seg < len(seq) - 1:
            seg += 1
            seg_t0 = now
            gear, thr, brk, dur, label = seq[seg]
        api.set_vehicle_control(VehicleControl(gear=gear, throttle=thr, brake=brk, steering=0.0))

        v = float(msg.main_vehicle.speed)
        sim_t = float(msg.scene_status.used_time)
        a = 0.0 if prev_v is None or prev_t is None or sim_t <= prev_t else (v - prev_v) / (sim_t - prev_t)
        rows.append({"t": round(now, 3), "sim_t": round(sim_t, 4), "seg": seg, "label": label,
                     "thr": thr, "v": round(v, 4), "a": round(a, 3), "y": round(msg.pose_gnss.pos_y, 3)})
        prev_v, prev_t = v, sim_t
        if label == "done" and now - seg_t0 > 0.9:
            break
        if now > 50:
            break

    with (OUT / "pwm_frames.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    groups = {"P_CONT": ("P_CONT",), "P_PWM1": ("P_PWM1_on", "P_PWM1_off"), "P_PWM2": ("P_PWM2_on", "P_PWM2_off")}
    summary = {}
    for name, labels in groups.items():
        sub = [r for r in rows if r["label"] in labels]
        if not sub:
            continue
        accs = [r["a"] for r in sub]
        summary[name] = {"a_max": round(max(accs), 2), "a_min": round(min(accs), 2),
                         "v_end": sub[-1]["v"], "dy_m": round(sub[-1]["y"] - sub[0]["y"], 3), "n": len(sub)}
    (OUT / "pwm_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n{'方案':<10}{'a_min':>8}{'a_max':>8}{'v_end':>8}{'dy(m)':>8}")
    for k, s in summary.items():
        print(f"{k:<10}{s['a_min']:>8.2f}{s['a_max']:>8.2f}{s['v_end']:>8.3f}{s['dy_m']:>8.2f}")
    print(f"\n总帧 {len(rows)} | 结果: {OUT}")
    api._model_socket.close()
    api._streaming_socket.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
