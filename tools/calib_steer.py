"""转向响应标定（合法训练场景 = 01 直行长直道，低速、短时激励、带边界自动终止）。

每档转向保持 1.2s，测量稳态曲率 κ = (Δψ/Δt) / v，输出：
  steer -> κ 映射、左右差异、死区、响应延迟、稳态最大曲率、最小转弯半径 R=1/|κ|。
安全带：|e|（相对参考路线横向偏差）> 1.20 m 或超时则立即回正并终止。

用法: python tools/calib_steer.py --v 2.0
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.controller import build_path  # noqa: E402
from aic.scene import SCENES_ROOT, TOKEN, _graceful_close  # noqa: E402

import subprocess  # noqa: E402

from metacar import GearMode, SceneAPI, VehicleControl  # noqa: E402

OUT = Path(r"F:\aic智能驾驶\logs\calib_steer")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--v", type=float, default=2.0, help="目标车速 m/s")
    ap.add_argument("--scene", default="straight")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    exe = SCENES_ROOT / a.scene / "SmartCar.exe"
    proc = subprocess.Popen([str(exe), "--token", TOKEN], cwd=str(exe.parent),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    api = SceneAPI()
    api.connect()
    static = api.get_scene_static_data()
    sub = static.sub_scenes[0]
    path = build_path(static, sub.end_point)

    LEVELS = [0.02, -0.02, 0.05, -0.05, 0.15, -0.15, 0.30, -0.30, 0.60, -0.60, 1.00, -1.00]
    HOLD = 1.2
    results = []
    rows = []
    t0 = time.time()
    idx, seg_t0 = 0, 0.0
    prev_yaw = prev_t = None
    abort = None

    for msg, _fr in api.main_loop():
        now = time.time() - t0
        steer = LEVELS[idx]
        if now - seg_t0 >= HOLD:
            idx += 1
            seg_t0 = now
            if idx >= len(LEVELS):
                break
            steer = LEVELS[idx]

        yaw = -math.radians(msg.pose_gnss.ori_z)
        v = float(msg.main_vehicle.speed)
        sim_t = float(msg.scene_status.used_time)
        s, e, _ = path.project(msg.pose_gnss.pos_x, msg.pose_gnss.pos_y)
        yaw_rate = 0.0
        if prev_yaw is not None and prev_t is not None and sim_t > prev_t:
            dy = (yaw - prev_yaw + math.pi) % (2 * math.pi) - math.pi
            yaw_rate = dy / (sim_t - prev_t)
        prev_yaw, prev_t = yaw, sim_t

        # 保持车速：简单比例油门/刹车
        if v < a.v - 0.15:
            cmd = VehicleControl(gear=GearMode.DRIVE, throttle=min(0.02, 0.006 + 0.004 * (a.v - v)), brake=0.0, steering=steer)
        elif v > a.v + 0.25:
            cmd = VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=0.05, steering=steer)
        else:
            cmd = VehicleControl(gear=GearMode.DRIVE, throttle=0.004, brake=0.0, steering=steer)
        api.set_vehicle_control(cmd)

        if abs(e) > 1.20:
            abort = f"横向偏差 {e:.2f} m 超限，安全终止于 seg={idx} steer={steer}"
            break

        rows.append({"t": round(now, 3), "sim_t": round(sim_t, 4), "seg": idx, "steer": steer,
                     "v": round(v, 3), "yaw": round(yaw, 4), "yaw_rate": round(yaw_rate, 4),
                     "kappa": round(yaw_rate / v, 4) if abs(v) > 0.5 else 0.0, "e": round(e, 3)})
        if now > 60:
            abort = "60s 超时安全终止"
            break

    api._model_socket.close()
    api._streaming_socket.close()

    # 每档取后半段稳态均值
    for i, lv in enumerate(LEVELS):
        sub_rows = [r for r in rows if r["seg"] == i and abs(r["v"]) > 0.8]
        if len(sub_rows) < 6:
            continue
        tail = sub_rows[len(sub_rows) // 2:]
        kappa = sum(r["kappa"] for r in tail) / len(tail)
        vv = sum(r["v"] for r in tail) / len(tail)
        results.append({"steer": lv, "v": round(vv, 3), "kappa": round(kappa, 4),
                        "R": round(1 / abs(kappa), 2) if abs(kappa) > 1e-3 else None, "n": len(tail)})

    summary = {"target_v": a.v, "scene": a.scene, "abort": abort, "results": results}
    if results:
        maxk = max(results, key=lambda r: abs(r["kappa"]))
        summary["max_abs_kappa"] = maxk["kappa"]
        summary["min_radius_m"] = maxk["R"]
        summary["steer_per_kappa"] = round(maxk["steer"] / maxk["kappa"], 2) if abs(maxk["kappa"]) > 1e-6 else None
    (OUT / "steer_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    with (OUT / "steer_frames.csv").open("w", encoding="utf-8") as f:
        import csv
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    _graceful_close(proc)

    print(f"{'steer':>7}{'v':>7}{'kappa':>9}{'R(m)':>9}")
    for r in results:
        print(f"{r['steer']:>7.2f}{r['v']:>7.2f}{r['kappa']:>9.4f}{str(r['R']):>9}")
    print(f"\n最大曲率 {summary.get('max_abs_kappa')} 1/m -> 最小半径 {summary.get('min_radius_m')} m"
          f" | steer/kappa ≈ {summary.get('steer_per_kappa')} | abort={abort}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
