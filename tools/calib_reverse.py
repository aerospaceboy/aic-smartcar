"""在独占仿真端口的条件下测量 R 档低速起步、制动与转向响应。

场景：01 车辆直行（长直道，安全且与转向标定同一合法入口）。
流程（重复 rounds 轮）：
    PARKING 静置 -> DRIVE 前进 fwd_sec -> 刹停 -> REVERSE + throttle 保持 rev_sec
    -> 刹停 -> PARKING 静置
逐 SDK 帧记录 pose/speed/yaw/accel 等到 logs/calib_reverse/frames.csv，并测量：
  1. 倒车速度响应 Δv/Δt（R 档油门段位姿差分速度的线性拟合斜率）；
  2. throttle/brake 语义是否反转（R 档油门是否使车沿车头反方向加速；刹车是否让倒车更快）；
  3. 换挡后速度开始变化的延迟帧数（REVERSE 指令帧 -> 首次 |v| 超阈值帧）；
  4. 倒车制动减速度（刹车段 v(t) 斜率）。
安全边界：|横向偏差 e| > max_e（默认 1.2 m）或 sim_t > max_t（默认 40 s）立即制动、
         转向回正并终止；|v| > 1.5 m/s 也立即终止。

用法（conda 环境 aic2026）：
    python tools/calib_reverse.py --rounds 3
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.controller import build_path, parse_state  # noqa: E402
from aic.scene import SCENES_ROOT, TOKEN, _graceful_close  # noqa: E402

from metacar import GearMode, SceneAPI, VehicleControl  # noqa: E402

OUT = Path(r"F:\aic智能驾驶\logs\calib_reverse")


def _slope(ts: list[float], vs: list[float]) -> float:
    """最小二乘斜率（vs 对 ts），样本不足返回 0。"""
    n = len(ts)
    if n < 2:
        return 0.0
    mt, mv = sum(ts) / n, sum(vs) / n
    den = sum((t - mt) ** 2 for t in ts)
    if den < 1e-12:
        return 0.0
    return sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / den


def _mean(xs: list[float]) -> float | None:
    return sum(xs) / len(xs) if xs else None


def analyse(rows: list[dict], rounds: int) -> dict:
    """从记录帧里算 4 个指标；v_geo 为沿车头方向的有符号位姿差分速度（倒车为负）。"""
    per_round = []
    for k in range(rounds):
        rev = [r for r in rows if r["round"] == k and r["phase"] == "REV"]
        stop = [r for r in rows if r["round"] == k and r["phase"] == "STOP2"]
        fwd = [r for r in rows if r["round"] == k and r["phase"] == "FWD"]
        if not rev:
            continue
        # 1) 倒车速度响应：REV 段前 0.6 s
        t0 = rev[0]["sim_t"]
        early = [r for r in rev if r["sim_t"] - t0 <= 0.6]
        dv_dt = _slope([r["sim_t"] for r in early], [r["v_geo"] for r in early])
        # 3) 换挡延迟：REVERSE 指令后首个 |v_geo| / |a| 超阈值的帧
        latency_frames, latency_s = None, None
        loop0 = rev[0]["loop"]
        for r in rev:
            if r["v_geo"] <= -0.05:
                latency_frames = r["loop"] - loop0
                latency_s = round(r["sim_t"] - rev[0]["sim_t"], 3)
                break
        # 4) 倒车制动减速度：STOP2 段 v_geo 斜率（>0 表示倒车被刹住）
        stop_dv_dt = _slope([r["sim_t"] for r in stop], [r["v_geo"] for r in stop])
        moving = [r for r in rev if r["v_geo"] <= -0.08]
        ds = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                 for a, b in zip(moving, moving[1:]))
        yaw_delta = (moving[-1]["yaw"] - moving[0]["yaw"] + math.pi) % (2 * math.pi) - math.pi if moving else 0
        curvature = -yaw_delta / ds if ds >= 0.12 else None
        a_rev = _mean([r["a"] for r in rev])
        a_stop = _mean([r["a"] for r in stop])
        per_round.append({
            "round": k,
            "rev_dv_dt_mps2": round(dv_dt, 3),                  # Δv/Δt（<0 = 向车后加速）
            "rev_speed_mean": round(_mean([abs(r["v_geo"]) for r in rev]) or 0.0, 3),
            "rev_speed_end": round(rev[-1]["v_geo"], 3),
            "rev_a_mean": round(a_rev or 0.0, 3),
            "reverse_distance_m": round(ds, 3),
            "steering": rev[0]["steer"],
            "signed_curvature_per_m": round(curvature, 4) if curvature is not None else None,
            "radius_m": round(1 / abs(curvature), 2) if curvature is not None and abs(curvature) > 0.001 else None,
            "brake_duration_s": round(stop[-1]["sim_t"] - stop[0]["sim_t"], 3) if stop else None,
            "speed_after_brake_mps": stop[-1]["v_geo"] if stop else None,
            "gear_latency_frames": latency_frames,
            "gear_latency_s": latency_s,
            "gear_feedback_latency_s": next((round(r["sim_t"] - t0, 3) for r in rev
                                             if r.get("gear_reported") == "REVERSE"), None),
            "rev_brake_dv_dt_mps2": round(stop_dv_dt, 3),       # >0 = 倒车被刹住
            "rev_brake_a_mean": round(a_stop or 0.0, 3),
            "fwd_moved_forward": bool(fwd and fwd[-1]["s"] > fwd[0]["s"] + 0.05),
            "throttle_inverted": dv_dt < -0.02,                 # R 档油门 -> 沿车头反向加速
            "brake_inverted": stop_dv_dt < -0.02,               # 刹车越刹越快 = 反转
        })
    agg = {}
    if per_round:
        def avg(key):
            vals = [r[key] for r in per_round if isinstance(r.get(key), (int, float))]
            return round(sum(vals) / len(vals), 3) if vals else None

        agg = {
            "rev_dv_dt_mps2": avg("rev_dv_dt_mps2"),
            "rev_speed_end": avg("rev_speed_end"),
            "gear_latency_frames": avg("gear_latency_frames"),
            "gear_latency_s": avg("gear_latency_s"),
            "rev_brake_dv_dt_mps2": avg("rev_brake_dv_dt_mps2"),
            "signed_curvature_per_m": avg("signed_curvature_per_m"),
            "radius_m": avg("radius_m"),
            "throttle_inverted_all": all(r["throttle_inverted"] for r in per_round),
            "brake_inverted_all": all(r["brake_inverted"] for r in per_round),
        }
    return {"per_round": per_round, "aggregate": agg}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="straight", help="标定场景（长直道）")
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--fwd-sec", type=float, default=1.0, help="前进段时长 s")
    ap.add_argument("--rev-sec", type=float, default=1.5, help="倒车油门段时长 s")
    ap.add_argument("--thr", type=float, default=0.02, help="倒车油门（> 死区 0.012）")
    ap.add_argument("--brk", type=float, default=0.10, help="刹停制动量")
    ap.add_argument("--max-e", type=float, default=1.2, help="横向偏差安全边界 m")
    ap.add_argument("--max-t", type=float, default=40.0, help="仿真时长安全边界 s")
    ap.add_argument("--fwd-thr", type=float, default=0.014, help="短距离前进油门")
    ap.add_argument("--steer", type=float, default=0.0, help="仅倒车加速段施加的转向指令")
    ap.add_argument("--out", type=Path, default=OUT, help="独立证据目录")
    a = ap.parse_args()
    if not -1 <= a.steer <= 1 or not 0 <= a.fwd_thr <= 0.025 or not 0 <= a.thr <= 0.025:
        ap.error("转向必须在 [-1,1] 内，标定油门必须在 [0,0.025] 内")
    a.out.mkdir(parents=True, exist_ok=True)

    exe = SCENES_ROOT / a.scene / "SmartCar.exe"
    proc = subprocess.Popen([str(exe), "--token", TOKEN], cwd=str(exe.parent),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    api = SceneAPI()
    api.connect()
    static = api.get_scene_static_data()
    sub = static.sub_scenes[0]
    path = build_path(static, sub.end_point)

    rows: list[dict] = []
    round_idx = 0
    phase = "PARK0"
    phase_t0 = 0.0
    loop = 0
    stop_frames = 0                 # 安全终止后的制动保持帧计数
    prev = None                     # (v, sim_t) for parse_state
    prev_pose = None                # (x, y, sim_t) for v_geo
    abort = None

    def control(gear, thr=0.0, brk=0.0, steer=0.0):
        return VehicleControl(gear=gear, throttle=thr, brake=brk, steering=steer)

    try:
        for msg, _frames in api.main_loop():
            loop += 1
            st = parse_state(msg, path, sub.end_point, prev)
            prev = (st.v, st.sim_t)
            now = st.sim_t
            dt = now - phase_t0 if now >= phase_t0 else 0.0

            v_geo = 0.0
            if prev_pose is not None and now > prev_pose[2]:
                dx, dy = st.x - prev_pose[0], st.y - prev_pose[1]
                v_geo = (dx * math.cos(st.yaw) + dy * math.sin(st.yaw)) / (now - prev_pose[2])
            prev_pose = (st.x, st.y, now)

            # ---- 阶段机：PARK0 -> FWD -> STOP1 -> REV -> STOP2 -> PARK1 -> 下一轮
            #      用 if/elif 保证每帧只执行当前阶段：换挡发生在下一帧，dt 总是新阶段的
            #      真实时长（否则 STOP1 耗时较长时会带着旧 dt 把 REV 段直接跳过）。
            command_phase = phase
            vc = control(GearMode.PARKING)
            if phase == "PARK0":
                vc = control(GearMode.PARKING)
                if dt >= 0.4:
                    phase, phase_t0 = "FWD", now
            elif phase == "FWD":
                vc = control(GearMode.DRIVE, thr=a.fwd_thr)
                if dt >= a.fwd_sec:
                    phase, phase_t0 = "STOP1", now
            elif phase == "STOP1":
                vc = control(GearMode.DRIVE, brk=a.brk, steer=0.0)
                if abs(st.v) < 0.05 or dt > 2.0:
                    phase, phase_t0 = "REV", now
            elif phase == "REV":
                vc = control(GearMode.REVERSE, thr=a.thr, steer=a.steer)
                if dt >= a.rev_sec:
                    phase, phase_t0 = "STOP2", now
            elif phase == "STOP2":
                vc = control(GearMode.REVERSE, brk=a.brk, steer=0.0)
                if abs(st.v) < 0.05 or dt > 2.0:
                    phase, phase_t0 = "PARK1", now
            elif phase == "PARK1":
                vc = control(GearMode.PARKING, brk=0.0, steer=0.0)
                if dt >= 0.4:
                    round_idx += 1
                    if round_idx >= a.rounds:
                        break
                    phase, phase_t0 = "PARK0", now

            # ---- 安全边界：横向偏差 / 总时长 / 意外车速 -> 制动 + 回正，停稳后终止
            if abort is None:
                if abs(st.e) > a.max_e:
                    abort = f"横向偏差 {st.e:+.2f} m 超限（>{a.max_e} m），安全终止"
                elif now > a.max_t:
                    abort = f"仿真时长 {now:.1f}s 超限（>{a.max_t}s），安全终止"
                elif abs(st.v) > 1.5:
                    abort = f"车速 {st.v:+.2f} m/s 异常（>1.5 m/s），安全终止"
            if abort is not None:
                stop_frames += 1
                stop_gear = GearMode.REVERSE if v_geo < -0.03 else GearMode.DRIVE
                api.set_vehicle_control(control(stop_gear, brk=0.22))
                if stop_frames >= 30 or abs(st.v) < 0.03:
                    break
                continue

            api.set_vehicle_control(vc)

            # 每 SDK 帧记录已发送指令，避免在换挡边沿误标阶段。
            rows.append({
                "wall_s": round(time.time(), 3), "sim_t": round(now, 4), "loop": loop,
                "round": round_idx, "phase": command_phase,
                "gear": vc.gear.name, "gear_reported": msg.main_vehicle.gear.name,
                "thr": round(vc.throttle, 4), "brk": round(vc.brake, 4),
                "steer": round(vc.steering, 4), "x": round(st.x, 5), "y": round(st.y, 5),
                "yaw": round(st.yaw, 6), "v": round(st.v, 4), "v_geo": round(v_geo, 4),
                "a": round(st.a, 3), "s": round(st.s, 4), "e": round(st.e, 3),
            })
    except Exception as exc:  # noqa: BLE001
        abort = f"异常 {type(exc).__name__}: {exc}"
    finally:
        try:
            api.set_vehicle_control(control(GearMode.PARKING, brk=0.10, steer=0.0))
        except Exception:  # noqa: BLE001
            pass
        api._model_socket.close()
        api._streaming_socket.close()

    _graceful_close(proc)

    if rows:
        with (a.out / "frames.csv").open("w", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    summary = {
        "scene": a.scene, "rounds_requested": a.rounds, "rounds_done": round_idx,
        "thr": a.thr, "fwd_thr": a.fwd_thr, "steering": a.steer, "brake": a.brk, "abort": abort,
        "frames": len(rows), **analyse(rows, a.rounds),
    }
    (a.out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"R 档标定：{round_idx}/{a.rounds} 轮 | 帧 {len(rows)} | abort={abort}")
    print(f"{'round':>5}{'dv/dt':>9}{'v_end':>8}{'lat_f':>7}{'lat_s':>7}{'brk_dv/dt':>11}{'thr_inv':>8}{'brk_inv':>8}")
    for r in summary["per_round"]:
        print(f"{r['round']:>5}{r['rev_dv_dt_mps2']:>9.3f}{r['rev_speed_end']:>8.3f}"
              f"{str(r['gear_latency_frames']):>7}{str(r['gear_latency_s']):>7}"
              f"{r['rev_brake_dv_dt_mps2']:>11.3f}{str(r['throttle_inverted']):>8}{str(r['brake_inverted']):>8}")
    print(f"汇总：{summary['aggregate']}")
    print(f"输出：{a.out / 'frames.csv'} / {a.out / 'summary.json'}")
    return 0 if round_idx == a.rounds and abort is None else 1


if __name__ == "__main__":
    sys.exit(main())
