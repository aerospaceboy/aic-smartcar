"""AIC 智能驾驶「01 车辆直行」真实场景运行器。

流程（每轮）：
  1) 启动 TCP 监听（SceneAPI 内置 127.0.0.1:5061/5063）——必须先于场景启动；
  2) 可选自动拉起 SmartCar.exe（--auto-launch），或由人工在元动力客户端点击启动；
  3) 读取静态地图/参考路线 → 构建 RoutePath → 闭环控制；
  4) 任务完成（到达终点/场景自动结束）后退出，等待平台结算并解析官方总分；
  5) 保存逐帧遥测、相机快照、控制曲线图与 summary.json。

用法：
  python run_scene.py                      # 只监听，等待人工启动场景
  python run_scene.py --auto-launch         # 自动拉起场景跑 1 轮
  python run_scene.py --auto-launch --rounds 5   # 连续 5 轮（稳定性验收）
  python run_scene.py --v-cruise 3.5        # 调整巡航车速
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from metacar import GearMode, SceneAPI, VehicleControl

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aic_control import Controller, RoutePath

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "logs" / "runs"
PLAYER_LOG = Path.home() / "AppData" / "LocalLow" / "SmartCar" / "SmartCar" / "Player.log"
SCENE_EXE = Path.home() / "AppData/Roaming/com.i-mylab.metapower-desktop/car/scenes/straight/SmartCar.exe"
TOKEN = "535e3fd6ccd5b3cfde7b6eff314f57402226ce02"

LANE_W = 3.75
VEH_W = 2.18


def save_jpg(path: Path, frame: np.ndarray) -> None:
    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    if ok:
        path.write_bytes(buf.tobytes())


def parse_score(since: float) -> tuple[float | None, str]:
    """从仿真器 Player.log 解析官方结算总分。"""
    if not PLAYER_LOG.exists() or PLAYER_LOG.stat().st_mtime < since - 1:
        return None, "Player.log 未更新"
    txt = PLAYER_LOG.read_text(encoding="utf-8", errors="ignore")
    hits = re.findall(r"总分:\s*([0-9.]+)", txt)
    if not hits:
        return None, "未找到结算记录"
    return float(hits[-1]), f"Player.log 解析（第 {len(hits)} 条结算记录）"


def launch_scene() -> subprocess.Popen:
    return subprocess.Popen([str(SCENE_EXE), "--token", TOKEN], cwd=str(SCENE_EXE.parent),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_round(args, rnd: int) -> dict:
    stamp = datetime.now().strftime("%H%M%S")
    out = RUNS / f"{stamp}_r{rnd}"
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    proc = launch_scene() if args.auto_launch else None

    api = SceneAPI()
    print(f"[R{rnd}] 监听 127.0.0.1:5061/5063，等待场景接入…")
    api.connect()
    static = api.get_scene_static_data()
    sub = static.sub_scenes[0]
    print(f"[R{rnd}] 已连接：{sub.name} | 路线 {len(static.route)} 点 | 时限 {static.sub_scenes[0].name}")
    path = RoutePath.from_route(static.route)
    ctrl = Controller(path, v_cruise=args.v_cruise)
    goal = sub.end_point
    print(f"[R{rnd}] 参考路线总长 {path.length:.2f} m | 终点 ({goal.x:.2f},{goal.y:.2f})")

    rows: list[dict] = []
    t0_wall = time.time()
    prev_v, prev_t = None, None
    shots: dict[str, str] = {}
    end_reason = "未知"
    arrived = False
    shot_marks = {0.0: "01_start", 0.25: "02_q1", 0.5: "03_mid", 0.75: "04_q3", 0.95: "05_final"}

    try:
        for msg, frames in api.main_loop():
            now = time.time()
            sim_t = float(msg.scene_status.used_time)
            dt = 1 / 30 if prev_t is None else max(1e-3, sim_t - prev_t)
            v = float(msg.main_vehicle.speed)
            a = 0.0 if prev_v is None or prev_t is None else (v - prev_v) / dt
            yaw = -math.radians(msg.pose_gnss.ori_z)
            d_goal = math.hypot(msg.pose_gnss.pos_x - goal.x, msg.pose_gnss.pos_y - goal.y)

            vc, s, e, remaining = ctrl.step(msg.pose_gnss.pos_x, msg.pose_gnss.pos_y, yaw, v, a, dt, d_goal)
            prog = 0.0 if path.length <= 0 else s / path.length

            for mark, name in list(shot_marks.items()):
                if prog >= mark and name not in shots:
                    fr = frames[0].frame if frames else None
                    if fr is not None and getattr(fr, "size", 0) and fr.shape[0] >= 64:
                        p = out / f"{name}_{int(prog * 100):02d}pct.jpg"
                        save_jpg(p, fr)
                        shots[name] = str(p)

            # 到达终点后：先轻制动降到低速，再驻车（避免高速直接挂 P 造成冲击）
            if remaining <= 0.4:
                arrived = True
                if v > 0.3:
                    vc = VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=0.15, steering=0.0)
                else:
                    vc = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0)
                    end_reason = "到达终点并驻车"
            api.set_vehicle_control(vc)

            rows.append({
                "sim_t": round(sim_t, 3), "wall_s": round(now - t0_wall, 3),
                "x": round(msg.pose_gnss.pos_x, 3), "y": round(msg.pose_gnss.pos_y, 3),
                "yaw_deg": round(msg.pose_gnss.ori_z, 2), "v": round(v, 4), "a": round(a, 3),
                "s": round(s, 3), "e": round(e, 3), "remain": round(remaining, 3), "prog": round(prog, 4),
                "thr": round(ctrl.lon.thr, 4), "brk": round(ctrl.lon.brk, 4),
                "steer": round(vc.steering, 4), "gear": vc.gear.name,
                "fb_thr": round(float(msg.main_vehicle.throttle), 3), "fb_brk": round(float(msg.main_vehicle.brake), 3),
            })
            prev_v, prev_t = v, sim_t

            if rows and rows[-1]["gear"] == "PARKING" and remaining <= 0.4:
                end_reason = "到达终点并驻车收尾"
            if len(rows) % 30 == 0:
                print(f"  t={sim_t:5.2f}s 进度={prog * 100:5.1f}% v={v:5.2f}m/s a={a:+5.2f} "
                      f"e={e:+5.2f}m thr={vc.throttle:.3f} brk={vc.brake:.3f} 距终点={remaining:5.2f}m")
            if remaining <= 0.4 and d_stop_reached(rows) >= 2.0:
                end_reason = "到达终点并驻车 2s"
                break
            if sim_t > args.timeout:
                end_reason = f"超时 {args.timeout}s 强制退出"
                break
    except Exception as exc:  # noqa: BLE001
        end_reason = f"异常退出 {type(exc).__name__}: {exc}"
    else:
        # main_loop 正常返回 = 场景终止了会话（车辆进入终点触发区后由场景发起结算）
        end_reason = "场景终点触发，平台已结算（连接正常结束）"
        arrived = True
    finally:
        api._model_socket.close()
        api._streaming_socket.close()

    time.sleep(5.0)  # 等平台异步结算（结束场景请求 -> 服务端评分）
    score, score_src = parse_score(started)

    vmax = max((r["v"] for r in rows), default=0.0)
    amax = max((r["a"] for r in rows), default=0.0)
    amin = min((r["a"] for r in rows), default=0.0)
    s_end = rows[-1]["s"] if rows else 0.0
    d_goal_min = min((r["remain"] for r in rows), default=99.0)
    crossed = sum(1 for r in rows if abs(r["e"]) > LANE_W / 2 - VEH_W / 2)
    summary = {
        "round": rnd, "scene": sub.name, "end_reason": end_reason,
        "official_score": score, "score_source": score_src,
        "route_length_m": round(path.length, 3), "progress_end_m": round(s_end, 3),
        "min_dist_to_goal_m": round(d_goal_min, 2),
        "arrived": bool(arrived),
        "task_time_s": rows[-1]["sim_t"] if rows else 0.0,
        "frames": len(rows), "max_speed_mps": round(vmax, 3), "max_speed_kmh": round(vmax * 3.6, 2),
        "a_max": round(amax, 2), "a_min": round(amin, 2),
        "a_over_5": sum(1 for r in rows if abs(r["a"]) > 5.0),
        "lane_cross_frames": crossed,
        "max_abs_e_m": round(max((abs(r["e"]) for r in rows), default=0.0), 3),
        "artifacts": {"frames_csv": str(out / "frames.csv"), "snapshots": shots},
    }
    with (out / "frames.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    if PLAYER_LOG.exists():
        shutil.copy2(PLAYER_LOG, out / "Player.log")

    plot(out / "control_report.png", rows, path.length)
    if proc is not None:
        time.sleep(0.5)
        try:
            proc.terminate()
        except Exception:
            pass
    print(f"[R{rnd}] 结束：{end_reason} | 官方得分 {score} | 进度 {s_end:.2f}/{path.length:.2f} m "
          f"| vmax {vmax:.2f} m/s | a∈[{amin:.2f},{amax:.2f}] | 超限帧 {summary['a_over_5']}")
    return summary


def d_stop_reached(rows: list[dict]) -> float:
    """到达终点后已驻车时长（秒），用于任务驱动的自然收尾。"""
    if not rows or rows[-1]["remain"] > 0.4:
        return 0.0
    t0 = rows[-1]["sim_t"]
    for r in reversed(rows):
        if r["remain"] > 0.4 or r["gear"] != "PARKING":
            break
        t0 = r["sim_t"]
    return rows[-1]["sim_t"] - t0


def plot(path_png: Path, rows: list[dict], total: float) -> None:
    if not rows:
        return
    t = [r["sim_t"] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    fig.suptitle("AIC 01 Straight Driving - real simulation log", fontsize=12)
    ax[0].plot(t, [r["v"] for r in rows], label="speed (m/s)")
    ax[0].plot(t, [r["prog"] * 10 for r in rows], "--", label="progress x10 (%)")
    ax[0].set_ylabel("v / progress"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(t, [r["thr"] for r in rows], label="throttle")
    ax[1].plot(t, [r["brk"] for r in rows], label="brake")
    ax[1].plot(t, [r["steer"] for r in rows], label="steering")
    ax[1].set_ylabel("actuator"); ax[1].legend(); ax[1].grid(alpha=.3)
    ax[2].plot(t, [r["a"] for r in rows], color="crimson", label="a_meas (m/s^2)")
    ax[2].axhline(5, ls=":", c="k"); ax[2].axhline(-5, ls=":", c="k")
    ax[2].set_ylabel("accel"); ax[2].set_xlabel("sim time (s)"); ax[2].legend(); ax[2].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(path_png, dpi=110)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="AIC 车辆直行真实场景运行器")
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--auto-launch", action="store_true")
    ap.add_argument("--v-cruise", type=float, default=4.0)
    ap.add_argument("--timeout", type=float, default=55.0)
    a = ap.parse_args()

    results = [run_round(a, i + 1) for i in range(a.rounds)]
    print("\n========== 汇总 ==========")
    for r in results:
        print(f"R{r['round']}: 得分={r['official_score']} 到达={r['arrived']} 用时={r['task_time_s']}s "
              f"vmax={r['max_speed_mps']}m/s a∈[{r['a_min']},{r['a_max']}] 超限帧={r['a_over_5']} "
              f"压线帧={r['lane_cross_frames']} 结束={r['end_reason']}")
    (RUNS / "all_rounds.json").write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
