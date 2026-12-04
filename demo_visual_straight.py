#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AIC 智能驾驶感知与决策仿真专项赛 - 「车辆直行」六阶段可视化实车控制演示脚本

演示流程 (总时长约 36 秒，严格在 60 秒场景时限内):
1. [STAGE1_INIT_HOLD]       初始静止 5.0 秒 (PARKING + 满制动，确认零速与通信稳定)
2. [STAGE2_SMOOTH_START]    平稳起步 4.0 秒 (0 -> 2.20 m/s 线性斜坡平滑提速，|a| < 1.0 m/s²)
3. [STAGE3_LOW_SPEED_DRIVE] 低速直线行驶 (稳定约 2.20 m/s ≈ 7.9 km/h 沿车道中心直行至 30.0 m 处)
4. [STAGE4_SMOOTH_DECEL]    平稳减速 (30.0 m -> 36.0 m 按运动学平方根曲线柔和制动，|a| ≈ 0.5 m/s²)
5. [STAGE5_PRECISE_STOP]    精准停车 (在距离起点 36.00 m 目标停车点处平稳刹停至零速)
6. [STAGE6_PARK_HOLD_10S]   驻车保持 10.0 秒 (切换 PARKING 档保持静止 10 秒，结束后保留仿真窗口不关闭)

运行方式:
    conda activate aic2026
    python -u demo_visual_straight.py --connect-timeout 600
"""

from __future__ import annotations

import argparse
import collections
import csv
import json
import logging
import math
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import metacar
from metacar import CameraFrame, GearMode, SceneAPI, SceneStaticData, Vector3, VehicleControl


def configure_utf8_stdout() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
        except Exception:
            pass


def save_image_unicode(img_path: Path, frame: np.ndarray) -> bool:
    """兼容中文路径 (F:\\aic智能驾驶) 的 JPEG 保存工具。"""
    ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        return False
    img_path.write_bytes(encoded.tobytes())
    return img_path.exists() and img_path.stat().st_size > 0


def setup_logging(out_dir: Path) -> tuple[logging.Logger, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    log_file = out_dir / "visual_demo.log"

    logger = logging.getLogger("aic_visual_demo")
    logger.setLevel(logging.DEBUG)
    logger.handlers.clear()

    fmt = logging.Formatter("%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s", "%H:%M:%S")

    fh = logging.FileHandler(log_file, mode="w", encoding="utf-8")
    fh.setLevel(logging.DEBUG)
    fh.setFormatter(fmt)

    sh = logging.StreamHandler(sys.stdout)
    sh.setLevel(logging.INFO)
    sh.setFormatter(fmt)

    logger.addHandler(fh)
    logger.addHandler(sh)

    sdk_logger = logging.getLogger("metacar")
    sdk_logger.setLevel(logging.DEBUG)
    sdk_logger.handlers.clear()
    sdk_logger.addHandler(fh)

    return logger, log_file


def calc_lane_keeping_steering(
    pos: Vector3,
    ori_z_deg: float,
    speed_mps: float,
    trajectory: list[Vector3],
    fallback_route: list[Vector3],
) -> float:
    """轻量 Stanley 航向与横向偏差保持控制，确保车辆严格沿车道中心直线行驶。"""
    ref_path = trajectory if len(trajectory) >= 2 else fallback_route
    if not ref_path or speed_mps < 0.12:
        return 0.0

    lookahead = max(3.5, 0.9 * speed_mps)
    target_pos = ref_path[-1]
    for pt in ref_path:
        if math.dist((pt.x, pt.y, pt.z), (pos.x, pos.y, pos.z)) >= lookahead:
            target_pos = pt
            break

    yaw_rad = -math.radians(ori_z_deg)
    theta = (target_pos - pos).yaw_rad()
    heading_err = (theta - yaw_rad) % (2.0 * math.pi)
    if heading_err > math.pi:
        heading_err -= 2.0 * math.pi

    raw_steering = math.degrees(-heading_err) / 45.0 * 1.5
    return max(-0.15, min(0.15, raw_steering))


def track_speed_gentle(current_speed: float, target_speed: float, max_throttle: float = 0.14) -> tuple[float, float]:
    """针对 SmartCar 实测动力学调校的柔和速度跟踪器，避免急加速与频繁点刹。"""
    err = target_speed - current_speed
    if err >= 0.02:
        throttle = min(max_throttle, 0.025 + 0.095 * err)
        return throttle, 0.0
    if err >= -0.06:
        throttle = max(0.0, 0.020 + 0.30 * err)
        return throttle, 0.0
    # 超出目标速度时轻柔制动 (SmartCar 刹车增益较高，0.04~0.16 即可平缓减速)
    brake = min(0.18, (-err - 0.04) * 0.16)
    return 0.0, max(0.0, brake)


def generate_trajectory_plot(
    out_dir: Path,
    static_data: SceneStaticData,
    records: list[dict[str, Any]],
    target_stop_dist: float,
) -> Path | None:
    """绘制四联实测车辆运动轨迹、位移、速度与控制指令分析图。"""
    if not records:
        return None

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    t = [r["sim_t"] for r in records]
    xs = [r["pos_x"] for r in records]
    ys = [r["pos_y"] for r in records]
    dists = [r["dist_from_start"] for r in records]
    speeds_mps = [r["speed_mps"] for r in records]
    speeds_kmh = [r["speed_kmh"] for r in records]
    throttles = [r["cmd_throttle"] for r in records]
    brakes = [r["cmd_brake"] for r in records]
    steerings = [r["cmd_steering"] for r in records]
    hz_vals = [r["inst_hz"] for r in records]

    fig, axes = plt.subplots(2, 2, figsize=(14, 9.5), dpi=140)
    fig.suptitle("AIC 智能驾驶「车辆直行」真实可视化演示 — 轨迹与控制遥测报告", fontsize=14, fontweight="bold")

    # 1. XY 平面轨迹对比图
    ax1 = axes[0, 0]
    if static_data.route:
        rx = [p.x for p in static_data.route]
        ry = [p.y for p in static_data.route]
        ax1.plot(ry, rx, "--", color="#888888", linewidth=1.8, label="全局参考路径 (route)")
    ax1.plot(ys, xs, "-", color="#1f77b4", linewidth=2.6, label="实测车辆轨迹")
    ax1.scatter([ys[0]], [xs[0]], color="#2ca02c", s=70, zorder=5, label=f"起点 ({xs[0]:.2f}, {ys[0]:.2f})")
    ax1.scatter([ys[-1]], [xs[-1]], color="#d62728", s=70, zorder=5, label=f"精准停车点 ({xs[-1]:.2f}, {ys[-1]:.2f})")
    ax1.set_title("1) 平面行驶轨迹与车道中心线对比")
    ax1.set_xlabel("纵向坐标 Y (m)")
    ax1.set_ylabel("横向坐标 X (m)")
    ax1.set_ylim(xs[0] - 1.875, xs[0] + 1.875)
    ax1.axhline(xs[0] + 1.875, color="#ff7f0e", linestyle=":", linewidth=1.0, label="车道左右边界 (±1.875m)")
    ax1.axhline(xs[0] - 1.875, color="#ff7f0e", linestyle=":", linewidth=1.0)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", fontsize=8.5)

    # 2. 行驶距离与目标停车点曲线
    ax2 = axes[0, 1]
    ax2.plot(t, dists, color="#2ca02c", linewidth=2.2, label="累计行驶距离 (m)")
    ax2.axhline(target_stop_dist, color="#d62728", linestyle="--", linewidth=1.5, label=f"目标停车距离 ({target_stop_dist:.1f} m)")
    ax2.set_title("2) 累计行驶位移曲线")
    ax2.set_xlabel("仿真时间 (s)")
    ax2.set_ylabel("距离起点位移 (m)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right", fontsize=9)

    # 3. 车速变化曲线与阶段标注
    ax3 = axes[1, 0]
    ax3.plot(t, speeds_mps, color="#1f77b4", linewidth=2.2, label="车速 (m/s)")
    ax3_twin = ax3.twinx()
    ax3_twin.plot(t, speeds_kmh, color="#1f77b4", alpha=0.0)
    ax3_twin.set_ylabel("车速 (km/h)")
    # 标注阶段切换竖线
    seen_stages: dict[str, float] = {}
    for r in records:
        if r["stage"] not in seen_stages:
            seen_stages[r["stage"]] = r["sim_t"]
    stage_short = {
        "STAGE1_INIT_HOLD": "1:静止5s",
        "STAGE2_SMOOTH_START": "2:起步",
        "STAGE3_LOW_SPEED_DRIVE": "3:匀速直行",
        "STAGE4_SMOOTH_DECEL": "4:减速",
        "STAGE5_PRECISE_STOP": "5:刹停",
        "STAGE6_PARK_HOLD_10S": "6:驻车10s",
    }
    ymax = max(speeds_mps) * 1.18 if max(speeds_mps) > 0 else 3.0
    ax3.set_ylim(-0.2, ymax)
    ax3_twin.set_ylim(-0.2 * 3.6, ymax * 3.6)
    for st_key, st_t in seen_stages.items():
        ax3.axvline(st_t, color="#666666", linestyle=":", linewidth=1.0)
        ax3.text(st_t + 0.25, ymax * 0.88, stage_short.get(st_key, st_key), fontsize=8, rotation=0)
    ax3.set_title("3) 实测车速与六阶段状态切换")
    ax3.set_xlabel("仿真时间 (s)")
    ax3.set_ylabel("车速 (m/s)")
    ax3.grid(True, alpha=0.3)

    # 4. 控制指令与实时通信频率
    ax4 = axes[1, 1]
    ax4.plot(t, throttles, color="#2ca02c", linewidth=1.8, label="油门指令 (0~1)")
    ax4.plot(t, brakes, color="#d62728", linewidth=1.8, label="刹车指令 (0~1)")
    ax4.plot(t, steerings, color="#9467bd", linewidth=1.4, label="方向盘指令 (-1~1)")
    ax4.set_ylim(-0.25, 1.15)
    ax4.set_xlabel("仿真时间 (s)")
    ax4.set_ylabel("控制量幅值")
    ax4_twin = ax4.twinx()
    ax4_twin.plot(t[5:], hz_vals[5:], color="#ff7f0e", alpha=0.55, linewidth=1.2, label="实时通信频率 (Hz)")
    ax4_twin.set_ylim(0, 45)
    ax4_twin.set_ylabel("通信频率 (Hz)")
    lines1, labels1 = ax4.get_legend_handles_labels()
    lines2, labels2 = ax4_twin.get_legend_handles_labels()
    ax4.legend(lines1 + lines2, labels1 + labels2, loc="center right", fontsize=8.5)
    ax4.set_title("4) 下发控制指令与实时通信频率")
    ax4.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plot_path = out_dir / "trajectory_report.png"
    fig.savefig(plot_path)
    plt.close(fig)
    return plot_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="AIC「车辆直行」六阶段可视化演示脚本")
    parser.add_argument("--connect-timeout", type=float, default=600.0, help="等待仿真场景接入超时时间 (秒)")
    parser.add_argument("--init-hold-sec", type=float, default=5.0, help="初始静止保持秒数 (默认 5.0s)")
    parser.add_argument("--start-ramp-sec", type=float, default=4.0, help="平稳起步加速斜坡秒数 (默认 4.0s)")
    parser.add_argument("--cruise-speed", type=float, default=2.20, help="低速直行目标车速 m/s (默认 2.20 m/s ≈ 7.9 km/h)")
    parser.add_argument("--decel-start-dist", type=float, default=30.0, help="开始平稳减速的行驶距离 m (默认 30.0m)")
    parser.add_argument("--target-stop-dist", type=float, default=36.0, help="精准停车目标距离 m (默认 36.0m，总长 50m)")
    parser.add_argument("--park-hold-sec", type=float, default=10.0, help="停车后驻车保持秒数 (默认 10.0s)")
    parser.add_argument("--out-dir", type=str, default="logs/visual_demo", help="图像、轨迹与日志输出目录")
    return parser.parse_args()


def main() -> int:
    configure_utf8_stdout()
    args = parse_args()

    base_dir = Path(__file__).resolve().parent
    out_dir = (base_dir / args.out_dir).resolve()
    logger, log_file = setup_logging(out_dir)

    logger.info("=" * 74)
    logger.info("启动 AIC「车辆直行」六阶段可视化控车演示服务")
    logger.info("Python=%s | MetaCar SDK=%s | 输出目录=%s", sys.version.split()[0], metacar.__version__, out_dir)
    logger.info(
        "演示参数: 初始静止=%.1fs -> 平稳起步=%.1fs -> 低速巡航=%.2fm/s(%.1fkm/h) -> %.1fm开始减速 -> %.1fm精准停车 -> 驻车保持=%.1fs",
        args.init_hold_sec,
        args.start_ramp_sec,
        args.cruise_speed,
        args.cruise_speed * 3.6,
        args.decel_start_dist,
        args.target_stop_dist,
        args.park_hold_sec,
    )

    api = SceneAPI()
    api._model_socket._raw_socket._sock.settimeout(args.connect_timeout)
    api._streaming_socket._raw_socket._sock.settimeout(args.connect_timeout)

    logger.info(
        "[READY] Python SDK 监听服务已就绪 (127.0.0.1:5061 / 5063)! 请在元动力客户端前台启动「车辆直行」场景 (等待上限 %.0fs)...",
        args.connect_timeout,
    )

    t0_wait = time.perf_counter()
    try:
        api.connect()
    except Exception as exc:
        logger.error("等待连接失败或超时: %s: %s", type(exc).__name__, exc)
        api._model_socket.close()
        api._streaming_socket.close()
        return 2

    wait_s = time.perf_counter() - t0_wait
    if api._model_socket._raw_socket._conn is not None:
        api._model_socket._raw_socket._conn.settimeout(10.0)
    if api._streaming_socket._raw_socket._conn is not None:
        api._streaming_socket._raw_socket._conn.settimeout(10.0)

    static_data = api.get_scene_static_data()
    sc_name = static_data.sub_scenes[0].name if static_data.sub_scenes else "未知场景"
    logger.info(
        "已成功连接前台仿真窗口! 等待耗时=%.2fs | 当前场景=%s | 参考路径点数=%d | 道路数=%d",
        wait_s, sc_name, len(static_data.route), len(static_data.roads),
    )

    stage = "STAGE1_INIT_HOLD"
    stage_enter_sim_t = 0.0
    first_wall = 0.0
    prev_wall: float | None = None
    prev_sim_t: float | None = None

    recent_walls: collections.deque[float] = collections.deque(maxlen=31)
    wall_dts_ms: list[float] = []
    sim_updated_count = 0
    full_cam_count = 0
    placeholder_cam_count = 0

    start_xyz: tuple[float, float, float] | None = None
    precise_stop_xyz: tuple[float, float, float] | None = None
    precise_stop_dist: float | None = None

    latest_full_img: np.ndarray | None = None
    saved_stage_snapshots: dict[str, str] = {}
    records: list[dict[str, Any]] = []

    decel_entry_speed = args.cruise_speed
    decel_span = max(1.0, args.target_stop_dist - args.decel_start_dist)

    csv_path = out_dir / "vehicle_trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as csv_f:
        writer = csv.writer(csv_f)
        writer.writerow([
            "frame_idx",
            "wall_s",
            "sim_t",
            "dt_wall_ms",
            "inst_hz",
            "stage",
            "pos_x",
            "pos_y",
            "pos_z",
            "dist_from_start",
            "lateral_offset_m",
            "yaw_deg",
            "speed_mps",
            "speed_kmh",
            "cmd_gear",
            "cmd_throttle",
            "cmd_brake",
            "cmd_steering",
            "fb_gear",
            "fb_throttle",
            "fb_brake",
            "fb_steering",
            "cam_shape",
        ])

        total_frames = 0
        for sim_car_msg, frames in api.main_loop():
            now_wall = time.perf_counter()
            total_frames += 1

            gnss = sim_car_msg.pose_gnss
            mv = sim_car_msg.main_vehicle
            st = sim_car_msg.scene_status
            cur_pos = Vector3(gnss.pos_x, gnss.pos_y, gnss.pos_z)

            if total_frames == 1:
                first_wall = now_wall
                stage_enter_sim_t = st.used_time
                start_xyz = (gnss.pos_x, gnss.pos_y, gnss.pos_z)
                logger.info(
                    ">>> [阶段 1/6 | 初始静止] 目标静止 %.1f 秒 | 起点=(%.3f, %.3f, %.3f) | 场景时限=%.1fs",
                    args.init_hold_sec, gnss.pos_x, gnss.pos_y, gnss.pos_z, st.time_limit,
                )

            recent_walls.append(now_wall)
            if len(recent_walls) >= 2 and (recent_walls[-1] - recent_walls[0]) > 1e-6:
                inst_hz = (len(recent_walls) - 1) / (recent_walls[-1] - recent_walls[0])
            else:
                inst_hz = 30.0

            dt_wall_ms = (now_wall - prev_wall) * 1000.0 if prev_wall is not None else 0.0
            if prev_wall is not None:
                wall_dts_ms.append(dt_wall_ms)
            if prev_sim_t is not None and st.used_time > prev_sim_t + 1e-6:
                sim_updated_count += 1
            prev_wall = now_wall
            prev_sim_t = st.used_time

            # 处理实时相机帧
            cam_shape_str = "none"
            if frames and frames[0].frame is not None and frames[0].frame.size > 0:
                h, w = frames[0].frame.shape[:2]
                cam_shape_str = f"{w}x{h}x{frames[0].frame.shape[2]}"
                if h >= 64 and w >= 64:
                    full_cam_count += 1
                    latest_full_img = frames[0].frame
                else:
                    placeholder_cam_count += 1

            dist_from_start = math.dist(start_xyz, (gnss.pos_x, gnss.pos_y, gnss.pos_z)) if start_xyz else 0.0
            lateral_offset = gnss.pos_x - (start_xyz[0] if start_xyz else gnss.pos_x)
            yaw_deg = -gnss.ori_z
            stage_sim_elapsed = st.used_time - stage_enter_sim_t
            remaining_time_budget = st.time_limit - st.used_time

            # 按阶段自动保存关键全分辨率实拍画面
            if latest_full_img is not None:
                if stage == "STAGE1_INIT_HOLD" and "01_init_hold" not in saved_stage_snapshots:
                    p = out_dir / "01_init_hold.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["01_init_hold"] = str(p)
                elif stage == "STAGE2_SMOOTH_START" and stage_sim_elapsed >= 1.5 and "02_smooth_start" not in saved_stage_snapshots:
                    p = out_dir / "02_smooth_start.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["02_smooth_start"] = str(p)
                elif stage == "STAGE3_LOW_SPEED_DRIVE" and dist_from_start >= 16.0 and "03_cruise_mid" not in saved_stage_snapshots:
                    p = out_dir / "03_cruise_mid.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["03_cruise_mid"] = str(p)
                elif stage == "STAGE4_SMOOTH_DECEL" and stage_sim_elapsed >= 1.2 and "04_decelerating" not in saved_stage_snapshots:
                    p = out_dir / "04_decelerating.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["04_decelerating"] = str(p)
                elif stage == "STAGE6_PARK_HOLD_10S" and stage_sim_elapsed >= 1.0 and "05_precise_stop_hold" not in saved_stage_snapshots:
                    p = out_dir / "05_precise_stop_hold.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["05_precise_stop_hold"] = str(p)

            # 六阶段状态切换逻辑
            if stage == "STAGE1_INIT_HOLD" and stage_sim_elapsed >= args.init_hold_sec:
                logger.info(
                    "<<< 完成 [阶段 1/6 | 初始静止]: 持续=%.2fs | 车速=%.4f m/s | 位置漂移=%.4f m",
                    stage_sim_elapsed, mv.speed, dist_from_start,
                )
                stage = "STAGE2_SMOOTH_START"
                stage_enter_sim_t = st.used_time
                stage_sim_elapsed = 0.0
                logger.info(
                    ">>> [阶段 2/6 | 平稳起步] %.1fs 柔和提速至 %.2f m/s (%.1f km/h)...",
                    args.start_ramp_sec, args.cruise_speed, args.cruise_speed * 3.6,
                )

            elif stage == "STAGE2_SMOOTH_START" and (
                stage_sim_elapsed >= args.start_ramp_sec or dist_from_start >= args.decel_start_dist
            ):
                logger.info(
                    "<<< 完成 [阶段 2/6 | 平稳起步]: 当前车速=%.2f m/s (%.1f km/h) | 已行驶=%.2f m",
                    mv.speed, mv.speed * 3.6, dist_from_start,
                )
                stage = "STAGE3_LOW_SPEED_DRIVE"
                stage_enter_sim_t = st.used_time
                stage_sim_elapsed = 0.0
                logger.info(
                    ">>> [阶段 3/6 | 低速直线行驶] 保持约 %.2f m/s 直行至 %.1f m 减速点...",
                    args.cruise_speed, args.decel_start_dist,
                )

            elif stage == "STAGE3_LOW_SPEED_DRIVE" and (
                dist_from_start >= args.decel_start_dist or remaining_time_budget <= (args.park_hold_sec + 5.5)
            ):
                decel_entry_speed = max(1.2, mv.speed)
                decel_span = max(1.0, args.target_stop_dist - dist_from_start)
                logger.info(
                    "<<< 完成 [阶段 3/6 | 低速直线行驶]: 已行驶=%.2f m | 当前车速=%.2f m/s | 横向偏差=%.4f m",
                    dist_from_start, mv.speed, lateral_offset,
                )
                stage = "STAGE4_SMOOTH_DECEL"
                stage_enter_sim_t = st.used_time
                stage_sim_elapsed = 0.0
                logger.info(
                    ">>> [阶段 4/6 | 平稳减速] 距目标停车点剩余 %.2f m，开始平滑制动...",
                    args.target_stop_dist - dist_from_start,
                )

            elif stage == "STAGE4_SMOOTH_DECEL":
                d_rem = args.target_stop_dist - dist_from_start
                if d_rem <= 0.18 or (d_rem <= 0.65 and mv.speed <= 0.10) or stage_sim_elapsed >= 8.0:
                    logger.info(
                        "<<< 完成 [阶段 4/6 | 平稳减速]: 当前位置距起点=%.2f m (剩余 %.2f m) | 车速=%.3f m/s",
                        dist_from_start, d_rem, mv.speed,
                    )
                    stage = "STAGE5_PRECISE_STOP"
                    stage_enter_sim_t = st.used_time
                    stage_sim_elapsed = 0.0
                    logger.info(">>> [阶段 5/6 | 精准停车] 执行终点微速柔和刹停锁定...")

            elif stage == "STAGE5_PRECISE_STOP" and (
                (abs(mv.speed) <= 0.02 and stage_sim_elapsed >= 0.35) or stage_sim_elapsed >= 2.0
            ):
                precise_stop_xyz = (gnss.pos_x, gnss.pos_y, gnss.pos_z)
                precise_stop_dist = dist_from_start
                stop_err = dist_from_start - args.target_stop_dist
                logger.info(
                    "<<< 完成 [阶段 5/6 | 精准停车]: 实际停车距离=%.3f m (目标=%.2f m, 误差=%+.3f m) | 横向偏差=%+.4f m | 车速=%.4f m/s",
                    dist_from_start, args.target_stop_dist, stop_err, lateral_offset, mv.speed,
                )
                stage = "STAGE6_PARK_HOLD_10S"
                stage_enter_sim_t = st.used_time
                stage_sim_elapsed = 0.0
                logger.info(
                    ">>> [阶段 6/6 | 驻车保持] 挂入 PARKING 档并保持静止 %.1f 秒...",
                    args.park_hold_sec,
                )

            elif stage == "STAGE6_PARK_HOLD_10S" and (
                stage_sim_elapsed >= args.park_hold_sec or remaining_time_budget <= 1.2
            ):
                # 兜底保存驻车全尺寸图
                if latest_full_img is not None and "05_precise_stop_hold" not in saved_stage_snapshots:
                    p = out_dir / "05_precise_stop_hold.jpg"
                    if save_image_unicode(p, latest_full_img):
                        saved_stage_snapshots["05_precise_stop_hold"] = str(p)

                logger.info(
                    "<<< 完成 [阶段 6/6 | 驻车保持]: 已静止保持 %.2f 秒 | 最终位置=(%.3f, %.3f, %.3f) m | 最终车速=%.4f m/s | 档位=%s",
                    stage_sim_elapsed, gnss.pos_x, gnss.pos_y, gnss.pos_z, mv.speed, mv.gear.name,
                )
                api.set_vehicle_control(
                    VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)
                )
                logger.info("全部六阶段可视化演示顺利完成！不关闭仿真窗口，保留当前前台画面。")
                break

            # 计算当前帧控制指令
            steer_cmd = calc_lane_keeping_steering(
                cur_pos, gnss.ori_z, mv.speed, sim_car_msg.trajectory, static_data.route
            )
            if stage == "STAGE1_INIT_HOLD":
                cmd = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)
            elif stage == "STAGE2_SMOOTH_START":
                ratio = min(1.0, max(0.0, stage_sim_elapsed / max(0.5, args.start_ramp_sec)))
                v_ref = args.cruise_speed * ratio
                th, br = track_speed_gentle(mv.speed, v_ref, max_throttle=0.12)
                cmd = VehicleControl(gear=GearMode.DRIVE, throttle=th, brake=br, steering=steer_cmd)
            elif stage == "STAGE3_LOW_SPEED_DRIVE":
                th, br = track_speed_gentle(mv.speed, args.cruise_speed, max_throttle=0.14)
                cmd = VehicleControl(gear=GearMode.DRIVE, throttle=th, brake=br, steering=steer_cmd)
            elif stage == "STAGE4_SMOOTH_DECEL":
                d_rem = max(0.0, args.target_stop_dist - dist_from_start)
                a_nom = (decel_entry_speed ** 2) / (2.0 * decel_span)
                v_ref = max(0.32, math.sqrt(2.0 * a_nom * d_rem))
                th, br = track_speed_gentle(mv.speed, v_ref, max_throttle=0.06)
                cmd = VehicleControl(gear=GearMode.DRIVE, throttle=th, brake=br, steering=steer_cmd)
            elif stage == "STAGE5_PRECISE_STOP":
                cmd = VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=0.55, steering=0.0)
            else:  # STAGE6_PARK_HOLD_10S
                cmd = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)

            api.set_vehicle_control(cmd)

            rec = {
                "frame_idx": total_frames,
                "wall_s": round(now_wall - first_wall, 4),
                "sim_t": round(st.used_time, 4),
                "dt_wall_ms": round(dt_wall_ms, 3),
                "inst_hz": round(inst_hz, 2),
                "stage": stage,
                "pos_x": round(gnss.pos_x, 4),
                "pos_y": round(gnss.pos_y, 4),
                "pos_z": round(gnss.pos_z, 4),
                "dist_from_start": round(dist_from_start, 4),
                "lateral_offset_m": round(lateral_offset, 4),
                "yaw_deg": round(yaw_deg, 3),
                "speed_mps": round(mv.speed, 4),
                "speed_kmh": round(mv.speed * 3.6, 3),
                "cmd_gear": cmd.gear.name,
                "cmd_throttle": round(cmd.throttle, 3),
                "cmd_brake": round(cmd.brake, 3),
                "cmd_steering": round(cmd.steering, 4),
                "fb_gear": mv.gear.name,
                "fb_throttle": round(mv.throttle, 3),
                "fb_brake": round(mv.brake, 3),
                "fb_steering": round(mv.steering, 4),
                "cam_shape": cam_shape_str,
            }
            records.append(rec)
            writer.writerow(list(rec.values()))

            # 每 15 帧 (~0.5s) 实时打印车辆遥测与通信频率
            if total_frames == 1 or total_frames % 15 == 0:
                logger.info(
                    "[帧%04d | t=%5.2fs | %-22s] 位置=(%6.2f, %6.2f) 位移=%5.2fm | 航向=%6.2f° | 车速=%4.2fm/s(%4.1fkm/h) | 油门=%.2f 刹车=%.2f 转向=%+.3f | 频率=%5.1fHz",
                    total_frames,
                    st.used_time,
                    stage,
                    gnss.pos_x,
                    gnss.pos_y,
                    dist_from_start,
                    yaw_deg,
                    mv.speed,
                    mv.speed * 3.6,
                    cmd.throttle,
                    cmd.brake,
                    cmd.steering,
                    inst_hz,
                )

    plot_path = generate_trajectory_plot(out_dir, static_data, records, args.target_stop_dist)

    total_wall = (prev_wall - first_wall) if (prev_wall and first_wall) else 0.0
    avg_hz = (len(wall_dts_ms) / total_wall) if total_wall > 0 else 0.0
    sim_hz = (sim_updated_count / total_wall) if total_wall > 0 else 0.0
    cam_hz = (full_cam_count / total_wall) if total_wall > 0 else 0.0

    final_rec = records[-1] if records else {}
    stop_dist_val = precise_stop_dist if precise_stop_dist is not None else final_rec.get("dist_from_start", 0.0)

    summary = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "scene_name": sc_name,
        "total_frames": len(records),
        "total_wall_duration_s": round(total_wall, 3),
        "total_sim_duration_s": final_rec.get("sim_t", 0.0),
        "avg_comm_frequency_hz": round(avg_hz, 2),
        "sim_data_update_frequency_hz": round(sim_hz, 2),
        "full_res_camera_frames": full_cam_count,
        "full_res_camera_hz": round(cam_hz, 2),
        "placeholder_2x2_frames": placeholder_cam_count,
        "frame_interval_ms": {
            "mean": round(statistics.mean(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "median": round(statistics.median(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "min": round(min(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "max": round(max(wall_dts_ms), 2) if wall_dts_ms else 0.0,
        },
        "motion_results": {
            "start_xyz_m": list(start_xyz) if start_xyz else None,
            "precise_stop_xyz_m": list(precise_stop_xyz) if precise_stop_xyz else None,
            "target_stop_dist_m": args.target_stop_dist,
            "actual_stop_dist_m": round(stop_dist_val, 4),
            "stop_position_error_m": round(stop_dist_val - args.target_stop_dist, 4),
            "max_speed_mps": round(max((r["speed_mps"] for r in records), default=0.0), 4),
            "max_speed_kmh": round(max((r["speed_kmh"] for r in records), default=0.0), 3),
            "max_abs_lateral_offset_m": round(max((abs(r["lateral_offset_m"]) for r in records), default=0.0), 4),
            "final_speed_mps": final_rec.get("speed_mps", 0.0),
            "final_gear": final_rec.get("fb_gear", "UNKNOWN"),
        },
        "artifacts": {
            "log_file": str(log_file),
            "trajectory_csv": str(csv_path),
            "trajectory_plot_png": str(plot_path) if plot_path else None,
            "stage_snapshots": saved_stage_snapshots,
        },
    }

    summary_path = out_dir / "visual_demo_summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    logger.info("=" * 74)
    logger.info("【可视化演示汇总】")
    logger.info(
        "- 总帧数=%d | 演示总用时=%.2fs | 平均通信频率=%.2f Hz | 全尺寸相机帧=%d (%.2f Hz)",
        len(records), total_wall, avg_hz, full_cam_count, cam_hz,
    )
    logger.info(
        "- 目标停车距离=%.2f m | 实际停车距离=%.3f m (误差=%+.3f m) | 最大横向偏移=%.4f m | 峰值车速=%.2f m/s (%.1f km/h)",
        args.target_stop_dist,
        stop_dist_val,
        stop_dist_val - args.target_stop_dist,
        summary["motion_results"]["max_abs_lateral_offset_m"],
        summary["motion_results"]["max_speed_mps"],
        summary["motion_results"]["max_speed_kmh"],
    )
    logger.info("- 轨迹分析图已保存: %s", plot_path)
    logger.info("- 逐帧轨迹CSV已保存: %s", csv_path)
    logger.info("- 阶段实拍画面数: %d 张 -> %s", len(saved_stage_snapshots), list(saved_stage_snapshots.values()))
    logger.info("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
