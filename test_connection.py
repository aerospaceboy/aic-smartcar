#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AIC 智能驾驶感知与决策仿真专项赛 - 真实仿真场景通信与基础控车联调脚本

功能:
1. 通过 MetaCar SceneAPI (TCP 127.0.0.1:5061 / 5063) 连接已启动的元动力仿真客户端。
2. 读取并输出允许访问的全部核心数据:
   - 场景任务信息 (静态子场景、VLA 标识、动态场景状态、剩余时间、起终点)
   - 参考路径与道路拓扑信息 (全局路线 route、道路 RoadInfo、车道 LaneInfo、边界线型、实时 trajectory)
   - 车辆位置、航向角及三维速度 (PoseGnss + MainVehicleInfo.speed)
   - 车辆控制与灯光状态反馈 (档位、油门、刹车、转向、转向灯/刹车灯/前照灯)
   - 摄像头传感器参数与实时图像帧 (分辨率、FOV、内参矩阵、图像解码校验与快照保存)
3. 按安全顺序执行四阶段实车控制测试:
   - 阶段 1 [HOLD]  : 保持车辆静止，验证数据接收与制动指令下发
   - 阶段 2 [CRUISE]: 低速直行闭环巡航 (默认目标车速 3.0 m/s ≈ 10.8 km/h，带航向保持)
   - 阶段 3 [DECEL] : 平稳减速制动
   - 阶段 4 [STOP]  : 完全停车并驻车保持，验证零速稳定状态
4. 记录真实逐帧遥测 CSV、运行日志与通信频率/数据更新率统计 JSON。

用法:
    conda activate aic2026
    python test_connection.py
"""

from __future__ import annotations

import argparse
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
import numpy as np
import metacar
from metacar import (
    CameraFrame,
    GearMode,
    SceneAPI,
    SceneStaticData,
    SimCarMsg,
    Vector3,
    VehicleControl,
)


def save_image_unicode(img_path: Path, frame: np.ndarray) -> bool:
    """兼容中文路径 (如 F:\\aic智能驾驶) 的图像保存函数，规避 Windows 下 cv2.imwrite 的编码限制。"""
    ok, encoded = cv2.imencode(".jpg", frame)
    if not ok:
        return False
    img_path.write_bytes(encoded.tobytes())
    return img_path.exists() and img_path.stat().st_size > 0


def diagnose_connect_timeout(logger: logging.Logger) -> None:
    """当等待连接超时时，自动检查元动力 SmartCar 日志与进程状态给出精确排障提示。"""
    player_log = Path.home() / "AppData" / "LocalLow" / "SmartCar" / "SmartCar" / "Player.log"
    if player_log.exists():
        try:
            tail = player_log.read_text(encoding="utf-8", errors="ignore")[-1500:]
            if "retry end" in tail:
                logger.error(
                    "排障定位: 检测到 SmartCar.exe 的 Player.log 已出现 'retry end'——"
                    "仿真场景启动后仅在约前 90 秒内尝试重连 10 次，超时后后台已停止重连（即使窗口仍显示“等待算法连接”）。"
                )
                logger.error(
                    "解决方法: 请【先运行 python test_connection.py 进入监听状态】，再在元动力客户端中重新启动仿真场景！"
                )
                return
        except Exception:
            pass
    logger.error("请确认元动力仿真客户端已启动训练场景，且本机 127.0.0.1:5061 / 5063 未被其他程序拦截。")


def configure_utf8_stdout() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8")
        except Exception:
            pass


def setup_logging(log_dir: Path) -> tuple[logging.Logger, Path]:
    log_dir.mkdir(parents=True, exist_ok=True)
    log_file = log_dir / "test_connection.log"

    logger = logging.getLogger("aic_sim_test")
    logger.setLevel(logging.DEBUG)
    logger.handlers.clear()

    fmt = logging.Formatter("%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s", "%Y-%m-%d %H:%M:%S")

    fh = logging.FileHandler(log_file, mode="w", encoding="utf-8")
    fh.setLevel(logging.DEBUG)
    fh.setFormatter(fmt)

    sh = logging.StreamHandler(sys.stdout)
    sh.setLevel(logging.INFO)
    sh.setFormatter(fmt)

    logger.addHandler(fh)
    logger.addHandler(sh)

    # 同时捕获 metacar SDK 内部日志写入文件
    sdk_logger = logging.getLogger("metacar")
    sdk_logger.setLevel(logging.DEBUG)
    sdk_logger.handlers.clear()
    sdk_logger.addHandler(fh)

    return logger, log_file


def calc_polyline_length_3d(points: list[Vector3]) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for a, b in zip(points[:-1], points[1:]):
        total += math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
    return total


def calc_gentle_steering(
    pos: Vector3,
    ori_z_deg: float,
    speed_mps: float,
    trajectory: list[Vector3],
    fallback_route: list[Vector3],
) -> float:
    """基于官方示例坐标系约定 (-radians(ori_z)) 的轻量横向保持控制，防止低速直行偏离车道。"""
    ref_path = trajectory if len(trajectory) >= 2 else fallback_route
    if not ref_path or speed_mps < 0.15:
        return 0.0

    lookahead = max(3.5, 0.8 * speed_mps)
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
    return max(-0.20, min(0.20, raw_steering))


def calc_smooth_cruise_cmd(
    current_speed: float,
    target_speed: float,
    ori_z_deg: float,
    pos: Vector3,
    trajectory: list[Vector3],
    fallback_route: list[Vector3],
) -> VehicleControl:
    """低速平稳巡航控制，限制最大油门以保证加速度远低于 5 m/s^2 舒适度阈值。"""
    vc = VehicleControl()
    vc.gear = GearMode.DRIVE
    err = target_speed - current_speed
    if err >= -0.05:
        # 平缓油门输出 (上限 0.32)
        vc.throttle = max(0.08, min(0.32, 0.14 + 0.12 * err))
        vc.brake = 0.0
    else:
        vc.throttle = 0.0
        vc.brake = max(0.0, min(0.35, -err * 0.30))

    vc.steering = calc_gentle_steering(pos, ori_z_deg, current_speed, trajectory, fallback_route)
    return vc


def log_static_data(logger: logging.Logger, static_data: SceneStaticData) -> dict[str, Any]:
    route_len = calc_polyline_length_3d(static_data.route)
    is_vla = static_data.vla_extension is not None

    logger.info("=" * 68)
    logger.info("【静态场景与道路数据读取结果】")
    logger.info("1) VLA 场景标识: %s", "是" if is_vla else "否（标准驾驶控制场景）")

    sub_scene_summaries = []
    logger.info("2) 子场景任务列表 (共 %d 个):", len(static_data.sub_scenes))
    for idx, sc in enumerate(static_data.sub_scenes, 1):
        sp = f"({sc.start_point.x:.2f}, {sc.start_point.y:.2f}, {sc.start_point.z:.2f})" if sc.start_point else "None"
        ep = f"({sc.end_point.x:.2f}, {sc.end_point.y:.2f}, {sc.end_point.z:.2f})" if sc.end_point else "None"
        logger.info("   - [%d] 名称=%s | 起点=%s | 终点=%s", idx, sc.name, sp, ep)
        sub_scene_summaries.append({"name": sc.name, "start_point": sp, "end_point": ep})

    if static_data.route:
        p0, p1 = static_data.route[0], static_data.route[-1]
        logger.info(
            "3) 全局参考路径 (route): 共 %d 个路径点 | 总长度=%.2f m | 起点=(%.2f, %.2f, %.2f) -> 终点=(%.2f, %.2f, %.2f)",
            len(static_data.route),
            route_len,
            p0.x, p0.y, p0.z,
            p1.x, p1.y, p1.z,
        )
    else:
        logger.info("3) 全局参考路径 (route): 空列表 (0 点)")

    total_lanes = sum(len(r.lanes) for r in static_data.roads)
    logger.info("4) 静态道路拓扑 (roads): 共 %d 条道路, 合计 %d 条车道", len(static_data.roads), total_lanes)
    road_summaries = []
    for idx, road in enumerate(static_data.roads[:5], 1):
        lane_desc = [
            f"{ln.id}(宽={ln.width:.2f}m, 左边界={ln.left_border.type.name}, 右边界={ln.right_border.type.name}, 中心点={len(ln.path_points)})"
            for ln in road.lanes
        ]
        logger.info(
            "   - 道路[%d] ID=%s | 类型=%s | 标志=%s | 车道=%s",
            idx,
            road.id,
            road.driving_type.name,
            road.traffic_sign_type.name,
            "; ".join(lane_desc),
        )
        road_summaries.append(
            {
                "id": road.id,
                "driving_type": road.driving_type.name,
                "traffic_sign_type": road.traffic_sign_type.name,
                "lane_count": len(road.lanes),
                "lanes": [
                    {
                        "id": ln.id,
                        "width": ln.width,
                        "left_border": ln.left_border.type.name,
                        "right_border": ln.right_border.type.name,
                        "center_points": len(ln.path_points),
                    }
                    for ln in road.lanes
                ],
            }
        )
    if len(static_data.roads) > 5:
        logger.info("   ... 其余 %d 条道路已省略显示", len(static_data.roads) - 5)

    return {
        "is_vla": is_vla,
        "sub_scenes": sub_scene_summaries,
        "route_point_count": len(static_data.route),
        "route_length_m": round(route_len, 3),
        "road_count": len(static_data.roads),
        "total_lane_count": total_lanes,
        "sampled_roads": road_summaries,
    }


def log_first_dynamic_frame(
    logger: logging.Logger,
    msg: SimCarMsg,
    frames: list[CameraFrame],
    log_dir: Path,
) -> dict[str, Any]:
    gnss = msg.pose_gnss
    mv = msg.main_vehicle
    st = msg.scene_status
    yaw_deg = -gnss.ori_z

    dist_to_end = None
    if st.end_point is not None:
        dist_to_end = math.dist((gnss.pos_x, gnss.pos_y, gnss.pos_z), (st.end_point.x, st.end_point.y, st.end_point.z))

    logger.info("=" * 68)
    logger.info("【首帧实时动态数据读取结果】")
    logger.info(
        "1) 场景任务状态: 子场景=%s | 已用时=%.3f s | 时限=%.1f s | 终点=%s | 距终点=%s",
        st.sub_scene_name,
        st.used_time,
        st.time_limit,
        f"({st.end_point.x:.2f}, {st.end_point.y:.2f}, {st.end_point.z:.2f})" if st.end_point else "None",
        f"{dist_to_end:.2f} m" if dist_to_end is not None else "N/A",
    )
    logger.info(
        "2) 车辆位姿与速度: 位置=(%.3f, %.3f, %.3f) m | 欧拉角=(%.2f°, %.2f°, %.2f°) [平面航向角=%.2f°] | 三轴速度=(%.3f, %.3f, %.3f) m/s | 主车车速=%.3f m/s (%.2f km/h)",
        gnss.pos_x, gnss.pos_y, gnss.pos_z,
        gnss.ori_x, gnss.ori_y, gnss.ori_z, yaw_deg,
        gnss.vel_x, gnss.vel_y, gnss.vel_z,
        mv.speed, mv.speed * 3.6,
    )
    logger.info(
        "3) 车辆控制与车身状态: 主车ID=%d | 尺寸=(长%.2fm×宽%.2fm×高%.2fm) | 档位=%s | 油门=%.3f | 刹车=%.3f | 方向盘=%.3f | 灯光(左转=%s, 右转=%s, 双闪=%s, 刹车灯=%s, 前灯=%s)",
        mv.id, mv.length, mv.width, mv.height,
        mv.gear.name, mv.throttle, mv.brake, mv.steering,
        mv.left_blinker_on, mv.right_blinker_on, mv.hazard_lights_on, mv.brake_lights_on, mv.headlights_on,
    )
    if msg.trajectory:
        t0, t1 = msg.trajectory[0], msg.trajectory[-1]
        logger.info(
            "4) 实时推荐轨迹 (trajectory): 共 %d 点 | 首点=(%.2f, %.2f, %.2f) -> 末点=(%.2f, %.2f, %.2f)",
            len(msg.trajectory), t0.x, t0.y, t0.z, t1.x, t1.y, t1.z,
        )
    else:
        logger.info("4) 实时推荐轨迹 (trajectory): 0 点")

    logger.info(
        "5) 周边环境感知真值: 障碍物数量=%d | 交通信号灯组数量=%d",
        len(msg.obstacles), len(msg.traffic_light_groups),
    )

    cam_meta_list = []
    logger.info(
        "6) 传感器与摄像头图像: 主车RGB相机配置=%d 路, V2X相机配置=%d 路, 实收图像帧=%d 路",
        len(msg.sensor.ego_rgb_cams), len(msg.sensor.v2x_cams), len(frames),
    )
    for cam_cfg in msg.sensor.ego_rgb_cams:
        intr_str = ", ".join(f"{v:.2f}" for v in cam_cfg.intrinsic_matrix)
        logger.info(
            "   - 相机配置 ID=%s | 分辨率=%dx%d | FOV=%.1f° | 安装位置=(%.2f, %.2f, %.2f) | 内参=[%s]",
            cam_cfg.id, cam_cfg.image_width, cam_cfg.image_height, cam_cfg.fov,
            cam_cfg.position.x, cam_cfg.position.y, cam_cfg.position.z, intr_str,
        )
        cam_meta_list.append(
            {
                "id": cam_cfg.id,
                "configured_resolution": f"{cam_cfg.image_width}x{cam_cfg.image_height}",
                "fov": round(cam_cfg.fov, 2),
                "mount_pos_m": [cam_cfg.position.x, cam_cfg.position.y, cam_cfg.position.z],
                "intrinsic_matrix": [round(v, 4) for v in cam_cfg.intrinsic_matrix],
            }
        )

    saved_images = []
    for idx, cf in enumerate(frames):
        if cf.frame is not None and isinstance(cf.frame, np.ndarray) and cf.frame.size > 0:
            img_path = log_dir / f"camera_initial_{idx}_{cf.id}.jpg"
            saved_ok = save_image_unicode(img_path, cf.frame)
            mean_val = float(cf.frame.mean())
            logger.info(
                "   - 实收图像[%d] ID=%s | shape=%s | dtype=%s | 像素均值=%.2f | 快照保存(%s): %s",
                idx, cf.id, cf.frame.shape, cf.frame.dtype, mean_val, "成功" if saved_ok else "失败", img_path,
            )
            saved_images.append(
                {
                    "id": cf.id,
                    "shape": list(cf.frame.shape),
                    "dtype": str(cf.frame.dtype),
                    "mean_pixel": round(mean_val, 2),
                    "saved_path": str(img_path) if saved_ok else None,
                }
            )
        else:
            logger.warning("   - 实收图像[%d] ID=%s 为空或解码异常!", idx, cf.id)
    logger.info("=" * 68)

    return {
        "sub_scene_name": st.sub_scene_name,
        "time_limit_s": st.time_limit,
        "initial_used_time_s": st.used_time,
        "initial_pos": [round(gnss.pos_x, 4), round(gnss.pos_y, 4), round(gnss.pos_z, 4)],
        "initial_euler_deg": [round(gnss.ori_x, 3), round(gnss.ori_y, 3), round(gnss.ori_z, 3)],
        "initial_speed_mps": round(mv.speed, 4),
        "vehicle_id": mv.id,
        "vehicle_size_m": [mv.length, mv.width, mv.height],
        "initial_gear": mv.gear.name,
        "trajectory_points": len(msg.trajectory),
        "obstacle_count": len(msg.obstacles),
        "traffic_light_group_count": len(msg.traffic_light_groups),
        "ego_cameras": cam_meta_list,
        "initial_frames": saved_images,
        "initial_dist_to_end_m": round(dist_to_end, 3) if dist_to_end is not None else None,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MetaCar 真实仿真场景通信与四阶段控车测试脚本")
    parser.add_argument("--connect-timeout", type=float, default=20.0, help="等待仿真客户端连接的超时秒数 (默认: 20s)")
    parser.add_argument("--hold-sec", type=float, default=2.0, help="阶段1 静止保持时长 (秒)")
    parser.add_argument("--cruise-sec", type=float, default=4.0, help="阶段2 低速直行时长 (秒)")
    parser.add_argument("--target-speed", type=float, default=3.0, help="阶段2 目标巡航速度 (m/s, 默认 3.0 m/s ≈ 10.8 km/h)")
    parser.add_argument("--decel-max-sec", type=float, default=3.0, help="阶段3 最大减速制动时长 (秒)")
    parser.add_argument("--stop-hold-sec", type=float, default=2.0, help="阶段4 停车保持验证时长 (秒)")
    parser.add_argument("--min-end-margin", type=float, default=18.0, help="距场景终点的安全提前减速余量 (米)")
    parser.add_argument("--log-dir", type=str, default="logs", help="日志与图像快照输出目录")
    return parser.parse_args()


def main() -> int:
    configure_utf8_stdout()
    args = parse_args()

    base_dir = Path(__file__).resolve().parent
    log_dir = (base_dir / args.log_dir).resolve()
    logger, log_file = setup_logging(log_dir)

    logger.info("启动 MetaCar 真实仿真通信联调测试 | SDK版本=%s | Python=%s", metacar.__version__, sys.version.split()[0])
    logger.info("Python 解释器路径: %s", sys.executable)
    logger.info("正在初始化 SceneAPI 本地监听服务端 (127.0.0.1:5061 JSON通道 / 127.0.0.1:5063 视频流通道)...")

    api = SceneAPI()
    # 设置监听与接收超时，避免异常情况下无限阻塞
    api._model_socket._raw_socket._sock.settimeout(args.connect_timeout)
    api._streaming_socket._raw_socket._sock.settimeout(args.connect_timeout)

    t_connect_start = time.perf_counter()
    try:
        logger.info("等待元动力仿真客户端发起连接 (超时=%.1fs)...", args.connect_timeout)
        api.connect()
    except Exception as exc:
        logger.error("连接仿真客户端失败: %s: %s", type(exc).__name__, exc)
        diagnose_connect_timeout(logger)
        api._model_socket.close()
        api._streaming_socket.close()
        return 2

    handshake_ms = (time.perf_counter() - t_connect_start) * 1000.0
    # 连接建立后为数据通道设置单帧超时保护
    if api._model_socket._raw_socket._conn is not None:
        api._model_socket._raw_socket._conn.settimeout(10.0)
    if api._streaming_socket._raw_socket._conn is not None:
        api._streaming_socket._raw_socket._conn.settimeout(10.0)

    logger.info("成功建立双通道 TCP 连接并接收静态地图配置! 握手耗时=%.2f ms", handshake_ms)

    static_data = api.get_scene_static_data()
    static_summary = log_static_data(logger, static_data)

    csv_path = log_dir / "telemetry_frames.csv"
    summary_path = log_dir / "connection_summary.json"

    stage = "STAGE1_HOLD"
    stage_start_wall = 0.0
    first_frame_wall = 0.0
    prev_frame_wall: float | None = None
    prev_sim_time: float | None = None

    wall_dts_ms: list[float] = []
    sim_dts_ms: list[float] = []
    sim_time_updated_steps = 0
    valid_image_steps = 0
    full_res_image_steps = 0
    placeholder_image_steps = 0
    saved_first_full_img_path: str | None = None
    last_full_frame: CameraFrame | None = None

    stage_stats: dict[str, dict[str, Any]] = {
        "STAGE1_HOLD": {"frames": 0, "max_speed_mps": 0.0, "min_speed_mps": 999.0},
        "STAGE2_CRUISE": {"frames": 0, "max_speed_mps": 0.0, "min_speed_mps": 999.0},
        "STAGE3_DECEL": {"frames": 0, "max_speed_mps": 0.0, "min_speed_mps": 999.0},
        "STAGE4_STOP_HOLD": {"frames": 0, "max_speed_mps": 0.0, "min_speed_mps": 999.0},
    }

    first_frame_summary: dict[str, Any] = {}
    start_pos_xyz: tuple[float, float, float] | None = None
    hold_end_pos_xyz: tuple[float, float, float] | None = None
    final_pos_xyz: tuple[float, float, float] | None = None
    final_speed_mps: float = 0.0
    final_frames: list[CameraFrame] = []
    total_frames = 0

    logger.info("进入仿真主循环，开始执行【静止 -> 低速直行 -> 减速 -> 停车】四阶段实车测试...")

    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "frame_idx",
            "wall_elapsed_s",
            "dt_wall_ms",
            "sim_used_time_s",
            "dt_sim_ms",
            "stage",
            "pos_x",
            "pos_y",
            "pos_z",
            "ori_z_deg",
            "speed_mps",
            "speed_kmh",
            "fb_gear",
            "fb_throttle",
            "fb_brake",
            "fb_steering",
            "cmd_gear",
            "cmd_throttle",
            "cmd_brake",
            "cmd_steering",
            "cam_count",
            "cam0_shape",
        ])

        for sim_car_msg, frames in api.main_loop():
            now_wall = time.perf_counter()
            total_frames += 1

            gnss = sim_car_msg.pose_gnss
            mv = sim_car_msg.main_vehicle
            st = sim_car_msg.scene_status
            cur_pos = Vector3(gnss.pos_x, gnss.pos_y, gnss.pos_z)

            if total_frames == 1:
                first_frame_wall = now_wall
                stage_start_wall = now_wall
                start_pos_xyz = (gnss.pos_x, gnss.pos_y, gnss.pos_z)
                first_frame_summary = log_first_dynamic_frame(logger, sim_car_msg, frames, log_dir)
                logger.info(">>> 进入 [STAGE1_HOLD] 保持车辆静止测试 (计划 %.1f s)...", args.hold_sec)

            dt_wall_ms = (now_wall - prev_frame_wall) * 1000.0 if prev_frame_wall is not None else 0.0
            dt_sim_ms = (st.used_time - prev_sim_time) * 1000.0 if prev_sim_time is not None else 0.0
            if prev_frame_wall is not None:
                wall_dts_ms.append(dt_wall_ms)
            if prev_sim_time is not None:
                sim_dts_ms.append(dt_sim_ms)
                if st.used_time > prev_sim_time + 1e-6:
                    sim_time_updated_steps += 1

            prev_frame_wall = now_wall
            prev_sim_time = st.used_time

            if frames and frames[0].frame is not None and frames[0].frame.size > 0:
                valid_image_steps += 1
                h, w = frames[0].frame.shape[:2]
                if h >= 64 and w >= 64:
                    full_res_image_steps += 1
                    last_full_frame = frames[0]
                    if saved_first_full_img_path is None:
                        first_full_p = log_dir / f"camera_initial_full_0_{frames[0].id}.jpg"
                        if save_image_unicode(first_full_p, frames[0].frame):
                            saved_first_full_img_path = str(first_full_p)
                            logger.info(
                                "已捕获首张全分辨率相机图像 (第 %d 帧, %dx%d): %s",
                                total_frames, w, h, first_full_p,
                            )
                else:
                    placeholder_image_steps += 1
            final_frames = frames

            stage_elapsed = now_wall - stage_start_wall
            dist_to_end = (
                math.dist((gnss.pos_x, gnss.pos_y, gnss.pos_z), (st.end_point.x, st.end_point.y, st.end_point.z))
                if st.end_point is not None
                else 999.0
            )

            # 状态机切换逻辑
            if stage == "STAGE1_HOLD" and stage_elapsed >= args.hold_sec:
                hold_end_pos_xyz = (gnss.pos_x, gnss.pos_y, gnss.pos_z)
                hold_drift = math.dist(start_pos_xyz, hold_end_pos_xyz) if start_pos_xyz else 0.0
                logger.info(
                    "<<< 完成 [STAGE1_HOLD]: 车速=%.3f m/s, 位置漂移=%.4f m | 反馈刹车=%.2f, 刹车灯=%s",
                    mv.speed, hold_drift, mv.brake, mv.brake_lights_on,
                )
                stage = "STAGE2_CRUISE"
                stage_start_wall = now_wall
                stage_elapsed = 0.0
                logger.info(
                    ">>> 进入 [STAGE2_CRUISE] 低速直行测试 (目标车速=%.2f m/s ≈ %.1f km/h, 计划 %.1f s)...",
                    args.target_speed, args.target_speed * 3.6, args.cruise_sec,
                )

            elif stage == "STAGE2_CRUISE" and (
                stage_elapsed >= args.cruise_sec or dist_to_end <= args.min_end_margin
            ):
                travel_so_far = math.dist(start_pos_xyz, (gnss.pos_x, gnss.pos_y, gnss.pos_z)) if start_pos_xyz else 0.0
                logger.info(
                    "<<< 完成 [STAGE2_CRUISE]: 当前车速=%.3f m/s (%.2f km/h), 累计行驶距离=%.2f m, 距终点=%.2f m",
                    mv.speed, mv.speed * 3.6, travel_so_far, dist_to_end,
                )
                stage = "STAGE3_DECEL"
                stage_start_wall = now_wall
                stage_elapsed = 0.0
                logger.info(">>> 进入 [STAGE3_DECEL] 平稳减速制动测试...")

            elif stage == "STAGE3_DECEL" and (
                (mv.speed <= 0.03 and stage_elapsed >= 0.5) or stage_elapsed >= args.decel_max_sec
            ):
                logger.info(
                    "<<< 完成 [STAGE3_DECEL]: 减速耗时=%.2f s, 当前车速=%.4f m/s",
                    stage_elapsed, mv.speed,
                )
                stage = "STAGE4_STOP_HOLD"
                stage_start_wall = now_wall
                stage_elapsed = 0.0
                logger.info(">>> 进入 [STAGE4_STOP_HOLD] 完全停车保持验证 (计划 %.1f s)...", args.stop_hold_sec)

            elif stage == "STAGE4_STOP_HOLD" and stage_elapsed >= args.stop_hold_sec:
                final_pos_xyz = (gnss.pos_x, gnss.pos_y, gnss.pos_z)
                final_speed_mps = mv.speed
                logger.info(
                    "<<< 完成 [STAGE4_STOP_HOLD]: 最终车速=%.4f m/s, 最终位置=(%.3f, %.3f, %.3f) m, 档位反馈=%s",
                    mv.speed, gnss.pos_x, gnss.pos_y, gnss.pos_z, mv.gear.name,
                )
                # 发送最后一帧驻车保持指令后安全退出测试循环
                stop_vc = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)
                api.set_vehicle_control(stop_vc)
                break

            # 计算当前阶段控制指令
            if stage == "STAGE1_HOLD":
                cmd = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)
            elif stage == "STAGE2_CRUISE":
                cmd = calc_smooth_cruise_cmd(
                    mv.speed,
                    args.target_speed,
                    gnss.ori_z,
                    cur_pos,
                    sim_car_msg.trajectory,
                    static_data.route,
                )
            elif stage == "STAGE3_DECEL":
                # 渐进平缓刹车 (0.35 -> 0.75)，避免急刹超限
                ramp_brake = min(0.75, 0.35 + 0.25 * stage_elapsed)
                steer = calc_gentle_steering(cur_pos, gnss.ori_z, mv.speed, sim_car_msg.trajectory, static_data.route)
                cmd = VehicleControl(gear=GearMode.DRIVE, throttle=0.0, brake=ramp_brake, steering=steer)
            else:  # STAGE4_STOP_HOLD
                cmd = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=1.0, steering=0.0)

            api.set_vehicle_control(cmd)

            # 更新阶段统计
            st_rec = stage_stats[stage]
            st_rec["frames"] += 1
            st_rec["max_speed_mps"] = max(st_rec["max_speed_mps"], mv.speed)
            st_rec["min_speed_mps"] = min(st_rec["min_speed_mps"], mv.speed)

            cam0_shape = (
                f"{frames[0].frame.shape[1]}x{frames[0].frame.shape[0]}x{frames[0].frame.shape[2]}"
                if (frames and frames[0].frame is not None and frames[0].frame.ndim == 3)
                else "none"
            )

            writer.writerow([
                total_frames,
                f"{now_wall - first_frame_wall:.4f}",
                f"{dt_wall_ms:.3f}",
                f"{st.used_time:.4f}",
                f"{dt_sim_ms:.3f}",
                stage,
                f"{gnss.pos_x:.4f}",
                f"{gnss.pos_y:.4f}",
                f"{gnss.pos_z:.4f}",
                f"{gnss.ori_z:.3f}",
                f"{mv.speed:.4f}",
                f"{mv.speed * 3.6:.3f}",
                mv.gear.name,
                f"{mv.throttle:.3f}",
                f"{mv.brake:.3f}",
                f"{mv.steering:.4f}",
                cmd.gear.name,
                f"{cmd.throttle:.3f}",
                f"{cmd.brake:.3f}",
                f"{cmd.steering:.4f}",
                len(frames),
                cam0_shape,
            ])

            # 每 30 帧 (~1 秒) 打印一次实时遥测心跳
            if total_frames % 30 == 0:
                logger.info(
                    "[帧 %03d | %s] sim_t=%.2fs | pos=(%.2f, %.2f) | yaw=%.2f° | v=%.2f m/s (%.1f km/h) | cmd=(T:%.2f, B:%.2f, S:%.3f) | dt=%.1fms",
                    total_frames,
                    stage,
                    st.used_time,
                    gnss.pos_x,
                    gnss.pos_y,
                    -gnss.ori_z,
                    mv.speed,
                    mv.speed * 3.6,
                    cmd.throttle,
                    cmd.brake,
                    cmd.steering,
                    dt_wall_ms,
                )

    # 保存停车阶段全分辨率图像快照
    stopped_img_path = None
    target_stop_cf = last_full_frame if last_full_frame is not None else (final_frames[0] if final_frames else None)
    if target_stop_cf is not None and target_stop_cf.frame is not None and target_stop_cf.frame.size > 0:
        out_p = log_dir / f"camera_stopped_full_0_{target_stop_cf.id}.jpg"
        if save_image_unicode(out_p, target_stop_cf.frame):
            stopped_img_path = str(out_p)

    total_wall_duration = (prev_frame_wall - first_frame_wall) if (prev_frame_wall and first_frame_wall) else 0.0
    avg_comm_hz = (len(wall_dts_ms) / total_wall_duration) if total_wall_duration > 0 else 0.0
    data_update_hz = (sim_time_updated_steps / total_wall_duration) if total_wall_duration > 0 else 0.0
    cam_full_res_hz = (full_res_image_steps / total_wall_duration) if total_wall_duration > 0 else 0.0
    total_distance_m = (
        math.dist(start_pos_xyz, final_pos_xyz)
        if (start_pos_xyz is not None and final_pos_xyz is not None)
        else 0.0
    )

    sorted_dts = sorted(wall_dts_ms)
    p95_dt_ms = sorted_dts[int(0.95 * (len(sorted_dts) - 1))] if sorted_dts else 0.0

    for k, v in stage_stats.items():
        if v["min_speed_mps"] == 999.0:
            v["min_speed_mps"] = 0.0
        v["max_speed_mps"] = round(v["max_speed_mps"], 4)
        v["min_speed_mps"] = round(v["min_speed_mps"], 4)

    summary = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "sdk_version": metacar.__version__,
        "python_version": sys.version.split()[0],
        "python_executable": sys.executable,
        "handshake_ms": round(handshake_ms, 2),
        "total_frames": total_frames,
        "valid_image_frames": valid_image_steps,
        "full_res_camera_frames": full_res_image_steps,
        "placeholder_2x2_camera_frames": placeholder_image_steps,
        "total_wall_duration_s": round(total_wall_duration, 3),
        "avg_comm_frequency_hz": round(avg_comm_hz, 2),
        "sim_data_update_frequency_hz": round(data_update_hz, 2),
        "camera_full_res_frequency_hz": round(cam_full_res_hz, 2),
        "sim_time_updated_ratio": f"{sim_time_updated_steps}/{max(1, total_frames - 1)}",
        "frame_interval_ms": {
            "mean": round(statistics.mean(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "median": round(statistics.median(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "stdev": round(statistics.stdev(wall_dts_ms), 2) if len(wall_dts_ms) > 1 else 0.0,
            "min": round(min(wall_dts_ms), 2) if wall_dts_ms else 0.0,
            "p95": round(p95_dt_ms, 2),
            "max": round(max(wall_dts_ms), 2) if wall_dts_ms else 0.0,
        },
        "motion_verification": {
            "start_pos_m": [round(x, 4) for x in start_pos_xyz] if start_pos_xyz else None,
            "hold_end_pos_m": [round(x, 4) for x in hold_end_pos_xyz] if hold_end_pos_xyz else None,
            "final_pos_m": [round(x, 4) for x in final_pos_xyz] if final_pos_xyz else None,
            "total_displacement_m": round(total_distance_m, 3),
            "peak_cruise_speed_mps": stage_stats["STAGE2_CRUISE"]["max_speed_mps"],
            "peak_cruise_speed_kmh": round(stage_stats["STAGE2_CRUISE"]["max_speed_mps"] * 3.6, 2),
            "final_stopped_speed_mps": round(final_speed_mps, 4),
            "stage_stats": stage_stats,
        },
        "static_scene": static_summary,
        "first_frame": first_frame_summary,
        "artifacts": {
            "log_file": str(log_file),
            "telemetry_csv": str(csv_path),
            "summary_json": str(summary_path),
            "initial_full_camera_snapshot": saved_first_full_img_path,
            "stopped_full_camera_snapshot": stopped_img_path,
        },
    }

    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    logger.info("=" * 68)
    logger.info("【真实仿真通信与四阶段控车测试汇总】")
    logger.info(
        "- 总收发帧数: %d 帧 | 全分辨率图像帧(640x480): %d 帧 (%.2f Hz) | 2x2占位同步帧: %d 帧 | 测试总时长: %.2f s",
        total_frames, full_res_image_steps, cam_full_res_hz, placeholder_image_steps, total_wall_duration,
    )
    logger.info("- 平均通信频率: %.2f Hz | 仿真数据更新频率: %.2f Hz", avg_comm_hz, data_update_hz)
    logger.info(
        "- 帧间隔统计 (ms): 均值=%.2f | 中位数=%.2f | P95=%.2f | 最小=%.2f | 最大=%.2f",
        summary["frame_interval_ms"]["mean"],
        summary["frame_interval_ms"]["median"],
        summary["frame_interval_ms"]["p95"],
        summary["frame_interval_ms"]["min"],
        summary["frame_interval_ms"]["max"],
    )
    logger.info(
        "- 实车运动验证: 峰值速度=%.2f m/s (%.2f km/h) | 总位移=%.2f m | 最终停车速度=%.4f m/s",
        summary["motion_verification"]["peak_cruise_speed_mps"],
        summary["motion_verification"]["peak_cruise_speed_kmh"],
        summary["motion_verification"]["total_displacement_m"],
        summary["motion_verification"]["final_stopped_speed_mps"],
    )
    logger.info("- 运行日志已保存至: %s", log_file)
    logger.info("- 逐帧遥测已保存至: %s", csv_path)
    logger.info("- 统计摘要已保存至: %s", summary_path)
    logger.info("=" * 68)

    return 0


if __name__ == "__main__":
    sys.exit(main())
