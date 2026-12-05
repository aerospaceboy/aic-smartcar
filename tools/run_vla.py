"""Capture real SDK camera frames and verify text reporting in a VLA scene."""

from __future__ import annotations

import argparse
import json
import logging
import os
import shutil
import subprocess
import sys
import time
from collections import Counter, deque
from concurrent.futures import Future, ThreadPoolExecutor
from datetime import datetime
from importlib.metadata import version
from pathlib import Path

import cv2
import numpy as np
from metacar import GearMode, ObstacleType, SceneAPI, VehicleControl, VLAExtensionOutput

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.scene import (PLAYER_LOG, ROOT, SCENES_ROOT, SDKEndEvidence, _graceful_close, code_snapshot,
                       finish_request_status_codes, launch_scene, parse_score)
from aic.vla import parse_instruction, save_debug, to_vla_output, yellow_board_candidates
from aic.vla_observe import BoardApproach
from aic.vla_submit import TextSubmission, assess_ocr_frame
from tools.vla_stationary_light import StationaryLightProbe

TEXT_SCENES = {"vla_TextNavParking", "vla_TextNavParking_02"}
VLA_SCENES = sorted(TEXT_SCENES | {"vla_IllegalParkingDetection", "vla_ZoneComplianceCheck"})
MAX_NAV_GEOMETRY = 128


def native_board_crop_bounds(image: np.ndarray) -> tuple[int, int, int, int] | None:
    """Select one complete and substantial yellow board in original camera pixels."""
    height, width = image.shape[:2]
    boxes = [
        (x, y, w, h) for x, y, w, h in yellow_board_candidates(image)
        if x > 2 and x + w < width - 2 and y > 2 and y + h < height - 2
        and w >= .15 * width and h >= .07 * height
        and .15 * width < x + w / 2 < .85 * width and y + h / 2 < .60 * height
    ]
    if len(boxes) != 1:
        return None
    x, y, w, h = boxes[0]
    pad = max(4, round(.06 * h))
    return max(0, x - pad), max(0, y - pad), min(width, x + w + pad), min(height, y + h + pad)


class LocalOCR:
    """Use the detector and Chinese/English recognizer bundled in the installed wheel."""

    def __init__(self, *, board_crop_ocr: bool = False) -> None:
        from rapidocr_onnxruntime import RapidOCR

        self.engine = RapidOCR(intra_op_num_threads=2, inter_op_num_threads=1)
        self.board_crop_ocr = board_crop_ocr

    def recognize(self, image: np.ndarray) -> list[dict]:
        result, _ = self.engine(image)
        return [
            {"box": box, "text": text, "confidence": float(confidence)}
            for box, text, confidence in result or []
        ]

    def recognize_with_quality(self, image: np.ndarray) -> tuple[list[dict], dict]:
        bounds = native_board_crop_bounds(image) if self.board_crop_ocr else None
        if bounds is None:
            detections = self.recognize(image)
        else:
            x0, y0, x1, y1 = bounds
            detections = self.recognize(image[y0:y1, x0:x1])
            for detection in detections:
                detection["box"] = (np.asarray(detection["box"], dtype=np.float32) + (x0, y0)).tolist()
        quality = assess_ocr_frame(image, detections)
        if self.board_crop_ocr:
            quality["accepted"] = quality["accepted"] and bounds is not None
            quality["preprocessing"] = {
                "method": "native_board_crop" if bounds is not None else "raw_diagnostic_without_unique_board",
                "source_crop_xyxy_px": list(bounds) if bounds is not None else None,
            }
        return detections, quality


def extract_instruction(detections: list[dict], *, structured_phrases: bool = False) -> tuple[str, VLAExtensionOutput | None]:
    text = "\n".join(detection["text"] for detection in detections if detection["confidence"] >= 0.55)
    # Use adjacent lines in the same frame, since the time and destination can wrap.
    inst = parse_instruction(text)
    if inst.time_phrase and inst.location_phrase and inst.action_phrase:
        return text, VLAExtensionOutput(text_info=to_vla_output(inst, structured_phrases=structured_phrases))
    return text, None


def save_json(path: Path, data) -> None:
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def published_pose(obj) -> dict:
    return {"position": [obj.pos_x, obj.pos_y, obj.pos_z],
            "orientation_deg": [obj.ori_x, obj.ori_y, obj.ori_z]}


def published_geometry(obj) -> dict:
    size = [obj.length, obj.width]
    height = getattr(obj, "height", None)
    if height is not None:
        size.append(height)
    return {"id": obj.id, **published_pose(obj), "size_m": size}


def recognize_file(ocr: LocalOCR, path: Path, *, structured_phrases: bool = False) -> int:
    image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"无法读取图像 {path}")
    detections, quality = ocr.recognize_with_quality(image)
    text, extension = extract_instruction(detections, structured_phrases=structured_phrases)
    print(json.dumps({"text": text, "detections": detections, "frame_quality": quality,
                      "eligible_for_submission_vote": extension is not None and quality["accepted"],
                      "output": extension.model_dump(by_alias=True) if extension else None},
                     ensure_ascii=False, indent=2))
    return 0 if detections else 1


class TextReportSession:
    """Scope each result to a unique name in the public SDK sub-scene list."""

    def __init__(self, published_names: list[str]):
        self.known_names = {name for name, count in Counter(published_names).items() if count == 1 and name.strip()}
        self.submissions: dict[str, TextSubmission] = {}
        self.current: TextSubmission | None = None
        self.active_name: str | None = None
        self.last_public_name: str | None = None
        self.epoch = 0
        self.closed = False
        self.transitions: list[dict] = []

    def update(self, name: str, sim_t: float, *, clock_regressed: bool) -> bool:
        if self.closed or (name == self.last_public_name and not clock_regressed):
            return False
        previous_name = self.last_public_name
        if self.current is not None:
            self.current.discard_pending()
        self.epoch += 1
        self.last_public_name = name
        self.active_name = name if name in self.known_names else None
        # The SDK does not publish a VLA attempt ID. Re-visiting a known name
        # keeps the previous write lock, even after a clock regression.
        if self.active_name is None:
            self.current = None
        else:
            self.current = self.submissions.get(name)
            if self.current is None:
                self.current = self.submissions[name] = TextSubmission()
        self.transitions.append({"epoch": self.epoch, "previous_public_name": previous_name,
                                 "public_name": name, "verified_name": self.active_name,
                                 "clock_regressed": clock_regressed, "sim_t": sim_t,
                                 "previous_write_lock_retained": bool(self.current and self.current.attempted)})
        return True

    def accepts_epoch(self, epoch: int) -> bool:
        return not self.closed and self.current is not None and self.epoch == epoch

    def finish(self) -> None:
        self.closed = True


def run_live(args, ocr: LocalOCR | None) -> int:
    exe = SCENES_ROOT / args.scene / "SmartCar.exe"
    if not exe.is_file():
        raise FileNotFoundError(f"仿真场景未安装 {exe}")
    out = ROOT / "logs" / "vla" / f"{datetime.now():%Y%m%d_%H%M%S_%f}_{args.scene}"
    out.mkdir(parents=True)
    approach_distance = args.approach_board or args.approach_parking
    summary = {"scene": args.scene, "capture_only": ocr is None, "parked_probe": not approach_distance,
               "transport_sent": 0, "outputs": [], "images": [], "reason": "", "official_score": None}
    summary["text_output_format"] = "structured_phrases" if args.structured_phrases else "legacy"
    summary["sdk_clock"] = {"max_s": None, "regressions": 0, "first_regression": None}
    summary["code"] = code_snapshot("tools/run_vla.py")
    if ocr is not None:
        summary["ocr_engine"] = {
            "rapidocr_onnxruntime": version("rapidocr_onnxruntime"),
            "onnxruntime": version("onnxruntime"),
        }
        summary["ocr_engine"]["board_crop_ocr"] = getattr(ocr, "board_crop_ocr", False)
    sampled_at: dict[str, float] = {}
    detections_log: list[dict] = []
    navigation_inputs = None
    parking_slots: dict[tuple, dict] = {}
    approach = None
    light_probe = StationaryLightProbe() if getattr(args, "stationary_light_probe", False) else None
    last_light_phase = None
    standstill_started = None
    ocr_views: deque[tuple[dict, np.ndarray]] = deque()
    pending: Future | None = None
    pending_frame = None
    reports = TextReportSession([])
    capture_counts: Counter[str | None] = Counter()
    api = None
    proc = None
    loop = None
    player_log_before = PLAYER_LOG.stat() if PLAYER_LOG.exists() else None
    started = time.time()
    sdk_end = SDKEndEvidence()
    sdk_logger = logging.getLogger("metacar.sceneapi")
    previous_level = sdk_logger.level
    sdk_logger.setLevel(logging.INFO)
    sdk_logger.addHandler(sdk_end)

    def collect(*, reporting_open: bool) -> None:
        nonlocal pending
        detections, quality = pending.result()
        pending = None
        text, extension = extract_instruction(detections, structured_phrases=args.structured_phrases)
        live_epoch = reports.accepts_epoch(pending_frame["report_epoch"])
        event = {**pending_frame, "live_epoch": live_epoch, "reporting_open": reporting_open,
                 "text": text, "detections": detections,
                 "frame_quality": quality,
                 "extension": extension.model_dump(by_alias=True) if extension else None}
        detections_log.append(event)
        if extension is not None and live_epoch and reporting_open:
            reports.current.observe(extension, pending_frame["image"], pending_frame["sim_t"], quality)

    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            # Serialized by the parent runner. Binding before launch avoids a missed handshake.
            subprocess.run(["taskkill", "/IM", "SmartCar.exe", "/F"], capture_output=True, check=False)
            api = SceneAPI()
            channels = (api._model_socket, api._streaming_socket)
            for channel in channels:
                channel._raw_socket._sock.settimeout(25.0)
            proc = launch_scene(args.scene)
            print(f"VLA 等待场景接入，证据目录 {out}", flush=True)
            api.connect()
            for channel in channels:
                channel._raw_socket._conn.settimeout(10.0)
            static = api.get_scene_static_data()
            if static.vla_extension is None:
                raise RuntimeError("SDK 未报告 VLA 扩展")
            published_names = [scene.name for scene in static.sub_scenes]
            reports = TextReportSession(published_names)
            if approach_distance:
                approach = BoardApproach(approach_distance, static.vla_extension.regions,
                                         parking_area=bool(args.approach_parking), gentle=args.gentle_approach,
                                         feedback=args.feedback_approach, plain=args.plain_approach)
            navigation_inputs = {
                "source": "MetaCar SceneStaticData.vla_extension, pose_gnss and PARKING_SLOT observations",
                "route_point_count": len(static.route),
                "road_count": len(static.roads),
                "sub_scenes_with_end_point": sum(s.end_point is not None for s in static.sub_scenes),
                "buildings": [{**published_geometry(b), "display_name": b.name}
                              for b in static.vla_extension.buildings[:MAX_NAV_GEOMETRY]],
                "regions": [{**published_geometry(r), "type": r.type.name}
                            for r in static.vla_extension.regions[:MAX_NAV_GEOMETRY]],
                "ego_initial_pose": None,
                "cameras": [],
            }
            summary["static"] = {
                "sub_scenes": published_names,
                "building_count": len(static.vla_extension.buildings),
                "region_count": len(static.vla_extension.regions),
                "route_point_count": len(static.route),
                "road_count": len(static.roads),
            }
            control = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0)
            capture_started = time.monotonic()
            deadline = capture_started + args.secs
            loop = api.main_loop()
            for message, frames in loop:
                if sdk_end.reason is not None:
                    summary["reason"] = "SDK 数据流结束"
                    break
                sim_t = float(message.scene_status.used_time)
                summary.setdefault("published_time_limit_s", float(message.scene_status.time_limit))
                wall_elapsed = time.monotonic() - capture_started
                clock = summary["sdk_clock"]
                peak = clock["max_s"]
                clock["max_s"] = sim_t if peak is None else max(peak, sim_t)
                previous = summary.get("last_sim_t")
                previous_name = reports.last_public_name
                sub_scene_name = message.scene_status.sub_scene_name
                clock_regressed = previous is not None and sim_t < previous - 0.5
                if clock_regressed:
                    clock["regressions"] += 1
                    if approach is not None:
                        approach.stop("SDK 时钟回退，结束取景前移")
                    standstill_started = None
                    if clock["first_regression"] is None:
                        clock["first_regression"] = {"previous_s": previous, "new_s": sim_t,
                                                     "capture_wall_s": round(wall_elapsed, 3),
                                                     "previous_scene_name": previous_name,
                                                     "new_scene_name": sub_scene_name,
                                                     "submission_already_attempted": bool(reports.current and reports.current.attempted)}
                if reports.update(sub_scene_name, sim_t, clock_regressed=clock_regressed):
                    sampled_at.clear()
                    ocr_views.clear()
                    if approach is not None and previous_name is not None and sub_scene_name != previous_name:
                        approach.stop("SDK 子场景改变，结束取景前移")
                        standstill_started = None
                if light_probe is not None:
                    if clock_regressed or (previous_name is not None and sub_scene_name != previous_name):
                        light_probe.stop("SDK 子场景或时钟改变，结束照度对照")
                    if time.monotonic() >= deadline:
                        light_probe.stop("达到驻车照度采样预算")
                    control = light_probe.step(message, wall_elapsed, sim_t)
                submission = reports.current
                summary["last_public_name"] = sub_scene_name
                summary["capture_wall_s"] = round(wall_elapsed, 3)
                summary["last_sim_t"] = sim_t
                if pending is not None and pending.done():
                    collect(reporting_open=time.monotonic() < deadline)
                if approach is not None:
                    if time.monotonic() >= deadline:
                        approach.stop("达到采样时间预算")
                    control = approach.step(message, frames, sim_t)
                report_now = time.monotonic()
                if submission is None:
                    api.set_vehicle_control(control, vla_extension=None)
                else:
                    submission.send(api, control, sim_t, report_now - capture_started,
                                    allow_extension=report_now < deadline)
                if light_probe is not None and light_probe.reason is not None:
                    summary["reason"] = light_probe.reason
                    break
                ocr_open = (ocr is not None and submission is not None and not submission.attempted
                            and submission.selected is None and report_now < deadline)

                if navigation_inputs["ego_initial_pose"] is None:
                    navigation_inputs["ego_initial_pose"] = published_pose(message.pose_gnss)
                    navigation_inputs["cameras"] = [
                        {"id": camera.id,
                         "position": [camera.position.x, camera.position.y, camera.position.z],
                         "orientation_deg": [camera.orientation.ori_x, camera.orientation.ori_y,
                                             camera.orientation.ori_z],
                         "fov_deg": camera.fov, "intrinsic_matrix": camera.intrinsic_matrix,
                         "image_size_px": [camera.image_width, camera.image_height]}
                        for camera in message.sensor.ego_rgb_cams[:MAX_NAV_GEOMETRY]
                    ]
                if len(parking_slots) < MAX_NAV_GEOMETRY:
                    for obstacle in message.obstacles:
                        if obstacle.type is not ObstacleType.PARKING_SLOT:
                            continue
                        # Several published slots can share ID -1. Retain distinct
                        # published geometry, not a semantic number or occupancy label.
                        key = (clock["regressions"], obstacle.id, round(obstacle.pos_x, 2),
                               round(obstacle.pos_y, 2), round(obstacle.length, 2),
                               round(obstacle.width, 2), round(obstacle.ori_z, 1))
                        if key in parking_slots:
                            continue
                        parking_slots[key] = {**published_geometry(obstacle), "first_seen_sim_t": sim_t,
                                              "clock_epoch": clock["regressions"]}
                        if len(parking_slots) >= MAX_NAV_GEOMETRY:
                            break
                light_images = {}
                if light_probe is not None:
                    phase = light_probe.capture_phase
                    if phase != last_light_phase:
                        sampled_at.clear()
                        last_light_phase = phase
                    complete_views = [frame for frame in frames if frame.frame is not None
                                      and min(frame.frame.shape[:2]) >= 64]
                    camera_ids = {str(frame.id) for frame in complete_views}
                    space_for_pair = capture_counts[None] + len(camera_ids) <= args.max_images
                    frames = complete_views if (phase is not None and len(complete_views) == 4
                                                and camera_ids == light_probe.expected_cameras and space_for_pair) else []
                for frame in frames:
                    image = frame.frame
                    if image is None or min(image.shape[:2]) < 64:
                        continue
                    camera = str(frame.id)
                    event = clock["first_regression"]
                    if event and camera == "0" and 0.5 <= sim_t <= 2 and "front_after_reset" not in event:
                        save_debug(out / "front_after_reset.png", image)
                        event["front_after_reset"] = "front_after_reset.png"
                    interval = 0.8
                    if approach is not None and approach.phase == "approach" and camera != "0":
                        if not (args.gentle_approach or args.feedback_approach or args.plain_approach) or camera not in {"1", "2"}:
                            continue
                        interval = 1.6
                    if sim_t - sampled_at.get(camera, -10.0) < interval:
                        continue
                    sampled_at[camera] = sim_t
                    capture_name = reports.active_name if ocr is not None else None
                    if capture_counts[capture_name] >= args.max_images:
                        continue
                    name = f"{len(summary['images']):03d}_{sim_t:06.2f}s.png"
                    save_debug(out / name, image)
                    capture_counts[capture_name] += 1
                    summary["images"].append({"file": name, "camera": camera, "sim_t": sim_t,
                                              "public_sub_scene": sub_scene_name, "report_epoch": reports.epoch,
                                              "shape": list(image.shape),
                                              "ego_pose": published_pose(message.pose_gnss),
                                              "approach_phase": approach.phase if approach else None})
                    if light_probe is not None:
                        summary["images"][-1].update(light_phase=light_probe.capture_phase,
                                                    headlights_feedback=message.main_vehicle.headlights_on)
                        light_images[camera] = name
                    if ocr_open and sim_t >= 0.4:
                        source = {"image": name, "camera": camera, "sim_t": sim_t,
                                  "clock_epoch": clock["regressions"], "report_epoch": reports.epoch,
                                  "public_sub_scene": sub_scene_name}
                        ocr_views.append((source, image.copy()))
                if light_probe is not None:
                    light_probe.record_camera_set(light_images, sim_t, wall_elapsed)
                if ocr_open and ocr_views and pending is None:
                    pending_frame, image = ocr_views.popleft()
                    pending = worker.submit(ocr.recognize_with_quality, image)
                if args.settle_after_survey and approach.phase == "parked":
                    if message.main_vehicle.gear is GearMode.PARKING and abs(message.main_vehicle.speed) <= 0.05:
                        if standstill_started is None:
                            standstill_started = (sim_t, wall_elapsed)
                    else:
                        standstill_started = None
                    if (standstill_started is not None and summary["images"]
                            and sim_t - standstill_started[0] >= 1.0 and wall_elapsed - standstill_started[1] >= 1.0):
                        summary["survey_capture_finish"] = {
                            "close_mode": "local_stop_after_park_ack", "scene_success": None,
                            "start_sim_s": standstill_started[0], "end_sim_s": sim_t,
                            "start_wall_s": round(standstill_started[1], 3), "end_wall_s": round(wall_elapsed, 3),
                            "observation_result": approach.reason,
                        }
                        summary["reason"] = "SDK 已回报驻车停稳，本地取景结束"
                        break
                if time.monotonic() >= deadline and (approach is None or approach.phase == "parked"
                                                     or time.monotonic() >= deadline + 3.0):
                    summary["reason"] = "采样时段结束"
                    break
            else:
                summary["reason"] = "SDK 数据流结束"
            reports.finish()
            if pending is not None:
                collect(reporting_open=False)
        except (AttributeError, OSError, RuntimeError, ValueError) as exc:
            summary["reason"] = f"{type(exc).__name__}: {exc}"
        finally:
            reports.finish()
            if loop is not None:
                loop.close()
            if api is not None:
                api._model_socket.close()
                api._streaming_socket.close()
            sdk_logger.removeHandler(sdk_end)
            sdk_logger.setLevel(previous_level)
            summary["sdk_end"] = sdk_end.reason
            if os.environ.get("AIC_RESULT_AUDIT") == "1":
                save_json(out / "stream_end.json", {"sdk_event": sdk_end.reason, "reason": summary["reason"]})
            summary["process"] = {}
            summary["scene_exited"] = _graceful_close(proc, evidence=summary["process"])
            summary["official_score"], summary["score_source"] = parse_score(started, player_log_before)
            summary["ocr_queued_remaining"] = len(ocr_views)
            summary["text_report_scope"] = {"transitions": reports.transitions,
                                            "verified_names": sorted(reports.known_names),
                                            "closed": reports.closed}
            summary["sub_scene_submissions"] = [
                {"public_sub_scene": name, **result.evidence()}
                for name, result in reports.submissions.items()
            ]
            final_submission = reports.current or next(reversed(reports.submissions.values()), None)
            summary["submission"] = (final_submission or TextSubmission()).evidence()
            summary["transport_sent"] = sum(result.written for result in reports.submissions.values())
            for name, result in reports.submissions.items():
                if result.selected is not None:
                    summary["outputs"].append({"image": result.frames[-1]["image"], "public_sub_scene": name,
                                               "extension": result.selected.model_dump(by_alias=True),
                                               "written_to_sdk_socket": result.written})
            if approach is not None:
                key = "parking_approach" if args.approach_parking else "board_approach"
                summary[key] = approach.evidence()
            if light_probe is not None:
                light_probe.stop(summary["reason"])
                summary["stationary_light_probe"] = light_probe.evidence()
            if PLAYER_LOG.exists() and PLAYER_LOG.stat().st_mtime >= started:
                log_path = out / "Player.log"
                shutil.copy2(PLAYER_LOG, log_path)
                summary["finish_request_http_statuses"] = finish_request_status_codes(log_path)
            statuses = summary.get("finish_request_http_statuses", [])
            summary["settlement"] = {"player_log_score": summary["official_score"],
                                     "http_error_observed": any(status >= 400 for status in statuses),
                                     "platform_end_event_observed": sdk_end.reason == "platform_end",
                                     "save_confirmed": None}
            if navigation_inputs is not None:
                navigation_inputs["observed_parking_slots"] = list(parking_slots.values())
                save_json(out / "navigation_inputs.json", navigation_inputs)
                summary["navigation_inputs"] = "navigation_inputs.json"
            save_json(out / "ocr.json", detections_log)
            save_json(out / "summary.json", summary)
    print(f"VLA {args.scene}：图像 {len(summary['images'])}，OCR {len(detections_log)}，"
          f"上报帧 {summary['transport_sent']}，日志得分 {summary['official_score']}，{summary['reason']}", flush=True)
    if summary["outputs"]:
        print(json.dumps(summary["outputs"][0], ensure_ascii=False), flush=True)
    if light_probe is not None:
        return int(not summary["stationary_light_probe"]["confirmed_paired_comparison"])
    return int(not (summary["images"] if ocr is None else summary["transport_sent"]))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=VLA_SCENES, default="vla_TextNavParking")
    parser.add_argument("--capture-only", action="store_true", help="采集合法 SDK 画面，默认保持驻车")
    parser.add_argument("--image", type=Path, help="对单张本地图像做离线 OCR，完全不启动仿真器")
    parser.add_argument("--structured-phrases", action="store_true",
                        help="启用独立格式候选，保留 OCR 的时间前缀、停车动作和速度约束")
    parser.add_argument("--board-crop-ocr", action="store_true",
                        help="唯一完整黄牌可见时使用原尺寸裁框，保留原相机框和质量门槛")
    parser.add_argument("--secs", type=float, default=16.0)
    parser.add_argument("--max-images", type=int, default=30, help="取景上限，文本模式按已核验子场景分别计数")
    approaches = parser.add_mutually_exclusive_group()
    approaches.add_argument("--approach-board", type=float, default=0.0, metavar="M",
                            help="功能区培训观察用，验证视觉近地通道并在区域外向说明牌接近至多 4 m")
    approaches.add_argument("--approach-parking", type=float, default=0.0, metavar="M",
                            help="停车区培训观察用，验证视觉近地通道并在公开停车区域外接近至多 4 m")
    pulse_profiles = parser.add_mutually_exclusive_group()
    pulse_profiles.add_argument("--gentle-approach", action="store_true", help="取景前移使用低速脉冲并补采两侧相机")
    pulse_profiles.add_argument("--feedback-approach", action="store_true",
                                help="收到稳定D挡后仅给油一帧，再观测实际响应并补采两侧相机")
    pulse_profiles.add_argument("--plain-approach", action="store_true",
                                help="在原有外侧保护内采样一次现有plain小油门起步，并补采两侧相机")
    parser.add_argument("--settle-after-survey", action="store_true", help="SDK 确认驻车且停稳后主动关闭本地取景，保留结算来源")
    parser.add_argument("--stationary-light-probe", action="store_true",
                        help="功能区只取景，以驻车状态配对四路相机的前灯关开关画面")
    args = parser.parse_args()
    if args.secs <= 0 or args.max_images < 1:
        parser.error("--secs 和 --max-images 必须为正数")
    if args.image is None and not args.capture_only and args.scene not in TEXT_SCENES:
        parser.error("非文本导航场景目前仅支持 --capture-only")
    if args.board_crop_ocr and args.image is None and args.capture_only:
        parser.error("--board-crop-ocr 需要启用文本OCR")
    if not 0.0 <= args.approach_board <= 4.0:
        parser.error("--approach-board 必须在 0 到 4 m 之间")
    if args.approach_board and (args.scene != "vla_ZoneComplianceCheck" or not args.capture_only or args.image):
        parser.error("--approach-board 仅支持功能区 --capture-only 训练观察")
    if not 0.0 <= args.approach_parking <= 4.0:
        parser.error("--approach-parking 必须在 0 到 4 m 之间")
    if args.approach_parking and (args.scene != "vla_IllegalParkingDetection" or not args.capture_only or args.image):
        parser.error("--approach-parking 仅支持停车区 --capture-only 训练观察")
    if args.stationary_light_probe and (args.scene != "vla_ZoneComplianceCheck" or not args.capture_only
                                       or args.image or args.approach_board or args.approach_parking
                                       or not 10 <= args.secs <= 12 or args.max_images < 24):
        parser.error("--stationary-light-probe 仅支持功能区驻车取景，限时10至12秒且至少24张图像")
    if (args.gentle_approach or args.feedback_approach or args.plain_approach or args.settle_after_survey) and not (
            args.approach_board or args.approach_parking):
        parser.error("脉冲候选和停稳结束选项仅支持两种取景前移模式")
    logging.basicConfig(level=logging.WARNING, format="%(message)s")
    ocr = LocalOCR(board_crop_ocr=args.board_crop_ocr) if args.image or not args.capture_only else None
    return (recognize_file(ocr, args.image, structured_phrases=args.structured_phrases)
            if args.image else run_live(args, ocr))


if __name__ == "__main__":
    sys.exit(main())
