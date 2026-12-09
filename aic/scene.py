"""SDK 通信与场景管理：启动/连接、主循环、遥测落盘、相机快照、官方得分解析。"""

from __future__ import annotations

import csv
import hashlib
import json
import logging
import math
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from metacar import GearMode, SceneAPI, SceneStaticData, VehicleControl

from . import params as P
from .acceptance import REQUIRED, RoadObservations
from .controller import build_path, parse_state
from .tasks import TaskBase, TaskOutput, build_task

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "logs" / "runs"
SCENES_ROOT = Path.home() / "AppData/Roaming/com.i-mylab.metapower-desktop/car/scenes"
PLAYER_LOG = Path.home() / "AppData/LocalLow/SmartCar/SmartCar/Player.log"
TOKEN = "535e3fd6ccd5b3cfde7b6eff314f57402226ce02"


def code_snapshot(entry: str = "run_scene.py") -> dict:
    """Record file identities at launch, also when testing an uncommitted candidate."""
    revision = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=False).stdout.strip() or None
    paths = [ROOT / entry, *sorted((ROOT / "aic").glob("*.py"))]
    return {"revision": revision, "file_sha256": {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in paths if p.is_file()
    }}


def save_jpg(path: Path, frame: np.ndarray) -> None:
    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    if ok:
        path.write_bytes(buf.tobytes())


def parse_score(since: float, before: os.stat_result | None = None) -> tuple[float | None, str]:
    """从仿真器 Player.log 解析官方结算总分（服务端评分结果）。"""
    if not PLAYER_LOG.exists():
        return None, "Player.log 未更新"
    current = PLAYER_LOG.stat()
    if current.st_mtime < since or (before is not None and current.st_mtime_ns == before.st_mtime_ns):
        return None, "Player.log 未更新"
    txt = PLAYER_LOG.read_text(encoding="utf-8", errors="ignore")
    hits = re.findall(r"总分:\s*([0-9.]+)", txt)
    if not hits:
        return None, "未找到结算记录"
    return float(hits[-1]), f"Player.log 解析（第 {len(hits)} 条结算记录）"


def finish_request_status_codes(log: Path) -> list[int]:
    """Read explicit HTTP status codes for finish requests in an archived Player.log."""
    entries = log.read_text(encoding="utf-8", errors="replace").splitlines()
    return [int(match.group(1)) for line in entries if "结束场景请求" in line
            if (match := re.search(r"HTTP/[\d.]+\s+(\d{3})", line))]


def launch_scene(scene_key: str) -> subprocess.Popen:
    exe = SCENES_ROOT / scene_key / "SmartCar.exe"
    return subprocess.Popen([str(exe), "--token", TOKEN], cwd=str(exe.parent),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class SDKEndEvidence(logging.Handler):
    """Observe the SDK's public scene-end and disconnect log messages."""

    events = {"场景结束": "platform_end", "连接中断，退出场景": "transport_disconnect"}

    def __init__(self):
        super().__init__(level=logging.INFO)
        self.reason = None

    def emit(self, record):
        self.reason = self.events.get(record.getMessage(), self.reason)


def _graceful_close(proc: subprocess.Popen | None, wait_natural: float = 8.0,
                    evidence: dict | None = None) -> bool:
    """等场景自行退出；不退出则发 WM_CLOSE（等价用户点关闭，非强杀），确保 Unity flush 日志。

    实测：Unity 只在进程正常退出时把 Player.log 落盘，强杀会丢掉「结束场景请求/总分」行。
    """
    trace = evidence if evidence is not None else {}
    if proc is None:
        trace["process_exit"] = "external_client"
        return True
    try:
        trace["process_returncode"] = proc.wait(timeout=wait_natural)
        trace["process_exit"] = "natural"
        return True
    except subprocess.TimeoutExpired:
        pass
    subprocess.run(["taskkill", "/PID", str(proc.pid)], capture_output=True)   # 温和关闭
    try:
        trace["process_returncode"] = proc.wait(timeout=15)
        trace["process_exit"] = "gentle_window_close"
        return True
    except subprocess.TimeoutExpired:
        trace["process_exit"] = "forced_process_cleanup"
        subprocess.run(["taskkill", "/PID", str(proc.pid), "/F"], capture_output=True)
        return False


def _sdk_geometry(static: SceneStaticData) -> dict:
    """Archive the public route, topology, and boundaries without SDK path metadata."""
    def xy(points):
        return [[point.x, point.y] for point in points]

    def xyz(point):
        return [point.x, point.y, point.z] if point is not None else None

    return {
        "route_xy": xy(static.route),
        "sub_scenes": [{"name": sub.name, "start_xyz": xyz(sub.start_point), "end_xyz": xyz(sub.end_point)}
                       for sub in static.sub_scenes],
        "roads": [{
            "id": road.id,
            "begin_xyz": xyz(road.begin_pos), "end_xyz": xyz(road.end_pos),
            "driving_type": road.driving_type.name,
            "traffic_sign_type": road.traffic_sign_type.name,
            "stop_line": xy(road.stop_line),
            "predecessor_ids": list(road.predecessor_ids), "successor_ids": list(road.successor_ids),
            "lanes": [{
                "id": lane.id, "width": lane.width,
                "left_lane_id": lane.left_lane_id, "right_lane_id": lane.right_lane_id,
                "center": xy(lane.path_points),
                "borders": [{"kind": border.type.name, "xy": xy(border.path_points)}
                            for border in (lane.left_border, lane.right_border)],
            } for lane in road.lanes],
        } for road in static.roads],
    }


def supports_l4_clean_turn(scene_key: str, task_key: str, recovery: str | None) -> bool:
    from .l4_settlement import L4_SETTLEMENT_RESEARCH

    return (scene_key == "lianxu4" and task_key in ("", scene_key)
            and (recovery is None or (recovery == L4_SETTLEMENT_RESEARCH
                                      and os.getenv("AIC_L4_CONTINUE_AFTER_TURN") == "1")))


@dataclass
class SceneSession:
    """一次真实场景会话。"""

    scene_key: str
    task_key: str = ""
    sp: P.SceneParams = field(default_factory=P.SceneParams)
    auto_launch: bool = True
    timeout: float = 0.0
    tag: str = ""
    settlement_wait: float = 8.0
    continuous_recovery: str | None = None
    signal25_diagnostics: bool = False
    l4_clean_turn: bool = False

    def run(self, rnd: int = 1) -> dict[str, Any]:
        from .continuous import (
            CONTINUOUS_KEYS, CONTINUOUS_PARK_AUDIT_SCENES, L2_PARK_AUDIT_KEY, ContinuousRecoveryProbe,
            ContinuousTask, ContinuousTerminalSkipProbe,
        )

        expected_scene = CONTINUOUS_PARK_AUDIT_SCENES.get(self.task_key)
        if expected_scene is not None and self.scene_key != expected_scene:
            raise ValueError(f"连续泊车候选 {self.task_key} 仅用于 {expected_scene}")
        if self.signal25_diagnostics and (self.scene_key, self.task_key) != ("lvdengjinxing", "signal-wait-25"):
            raise ValueError("停止线诊断仅用于场景25的停车等待候选")
        if self.l4_clean_turn and not supports_l4_clean_turn(self.scene_key, self.task_key, self.continuous_recovery):
            raise ValueError("L4 clean-turn research requires the original L4 task and an eligible recovery mode")
        recovery = junction_survey = None
        if self.continuous_recovery == "terminal-skip":
            if (self.scene_key, self.task_key) != ("lianxu2", L2_PARK_AUDIT_KEY):
                raise ValueError("末段跳关取证只用于 L2 驻车搜弧候选")
            recovery = ContinuousTerminalSkipProbe()
        elif self.continuous_recovery == "l3-guarded-recovery":
            if self.scene_key != "lianxu3" or self.task_key not in ("", self.scene_key):
                raise ValueError("经核验的续驶训练候选仅用于L3")
            from .l3_recovery import L3GuardedRecovery

            recovery = L3GuardedRecovery()
        elif self.continuous_recovery == "guarded-continuous-settlement":
            from .l5_settlement import LowerLevelSettlement

            if self.task_key not in ("", self.scene_key):
                raise ValueError("Guarded continuous training requires the original road")
            recovery = junction_survey = LowerLevelSettlement(self.scene_key)
        elif self.continuous_recovery == "guarded-l5-settlement-research":
            if self.scene_key != "lianxu5" or self.task_key not in ("", "lianxu5"):
                raise ValueError("L5 settlement training requires the original L5 continuous task")
            from .l5_settlement import L5Settlement

            recovery = junction_survey = L5Settlement()
        elif self.continuous_recovery == "l5-junction-survey":
            if self.scene_key != "lianxu5" or self.task_key not in ("", self.scene_key):
                raise ValueError("第6路口驻车取证仅用于L5原始连续道路任务")
            from .l5_junction_survey import L5GuardedJunctionSurvey

            recovery = junction_survey = L5GuardedJunctionSurvey()
        elif self.continuous_recovery in {"guarded-l4-follow-survey", "guarded-l4-follow-survey-low-cap",
                                          "guarded-l4-follow-reuse-03", "guarded-l4-follow-reuse-junction",
                                          "guarded-l4-settlement-research"}:
            if self.scene_key != "lianxu4" or self.task_key not in ("", self.scene_key):
                raise ValueError("环岛后跟车驻车核验仅用于L4原任务")
            from .l4_follow_survey import L4FollowSurvey

            recovery = L4FollowSurvey(self.continuous_recovery)
            if self.continuous_recovery in {"guarded-l4-follow-reuse-junction", "guarded-l4-settlement-research"}:
                junction_survey = recovery
        elif self.continuous_recovery in {"guarded-route-epoch", "guarded-route-epoch-retry"}:
            if self.scene_key not in {"lianxu4", "lianxu5"} or self.task_key not in ("", self.scene_key):
                raise ValueError("驻车路线世代实验只用于 L4/L5 原任务")
            from .route_epoch_recovery import RouteEpochRecovery

            recovery = RouteEpochRecovery(self.scene_key, self.continuous_recovery)
            if self.scene_key == "lianxu5":
                junction_survey = recovery
        elif self.continuous_recovery == "skip-retry-route":
            if self.scene_key not in {"lianxu3", "lianxu4", "lianxu5"} or self.task_key not in ("", self.scene_key):
                raise ValueError("跳关后路线核验仅用于 L3–L5 原始连续道路任务")
            from .continuous_recovery import ContinuousSkipRetryProbe

            recovery = ContinuousSkipRetryProbe()
        elif self.continuous_recovery is not None:
            if self.scene_key not in CONTINUOUS_KEYS or self.task_key not in ("", self.scene_key):
                raise ValueError("恢复诊断仅用于原始连续道路任务")
            recovery = ContinuousRecoveryProbe(self.continuous_recovery)
        out = RUNS / f"{datetime.now().strftime('%H%M%S')}_{self.scene_key}_r{rnd}"
        out.mkdir(parents=True, exist_ok=True)
        snapshot = code_snapshot()
        run_settings = {"task_key": self.task_key or self.scene_key, "parameters": asdict(self.sp),
                        "requested_timeout_s": self.timeout, "settlement_wait_s": self.settlement_wait,
                        "continuous_recovery": self.continuous_recovery,
                        "signal25_diagnostics": self.signal25_diagnostics,
                        "l4_clean_turn": self.l4_clean_turn,
                        "signal25_phase_capture": os.getenv("AIC_SIGNAL25_PHASE_CAPTURE") == "1",
                        "result_audit": os.getenv("AIC_RESULT_AUDIT") == "1"}
        started = time.time()
        before_log = PLAYER_LOG.stat() if PLAYER_LOG.exists() else None
        proc = launch_scene(self.scene_key) if self.auto_launch else None

        api = SceneAPI()
        print(f"[{self.scene_key} r{rnd}] 监听 127.0.0.1:5061/5063，等待场景接入…", flush=True)
        api.connect()
        if os.environ.get("AIC_DEBUG") == "1":
            # 诊断：确认与 5061/5063 建连的究竟是哪个进程（场景本身 or 桌面客户端转发）
            net_out = subprocess.run(["netstat", "-ano"], capture_output=True, text=True).stdout
            for line in net_out.splitlines():
                if ":5061" in line or ":5063" in line:
                    print("  [dbg netstat]", " ".join(line.split()), flush=True)
            pl = subprocess.run(["tasklist", "/FI", "IMAGENAME eq SmartCar.exe", "/FO", "CSV"],
                                capture_output=True, text=True).stdout
            print("  [dbg tasklist]", pl.strip().splitlines()[-1] if pl.strip() else "无", flush=True)
        static = api.get_scene_static_data()
        sub = static.sub_scenes[0]
        goal = sub.end_point
        path = build_path(static, goal)
        task_key = self.task_key or self.scene_key
        if self.l4_clean_turn:
            from .l4_clean_turn_trial import L4CleanTurnTrial

            task: TaskBase = L4CleanTurnTrial(path, goal, self.sp, static=static,
                                             track_speed_cap=os.getenv("AIC_L4_TRACK_SPEED_CAP") == "1",
                                             track_clearance_cap=os.getenv("AIC_L4_TRACK_CLEARANCE_CAP") == "1",
                                             rolling_backlog_recovery=os.getenv("AIC_L4_ROLLING_BACKLOG") == "1",
                                             verify_preturn_freshness=os.getenv("AIC_L4_PRETURN_FRESHNESS") == "1",
                                             straight_speed_trial=os.getenv("AIC_L4_STRAIGHT_30") == "1",
                                             probe_straight_pedal=os.getenv("AIC_L4_STRAIGHT_PEDAL_PROBE") == "1",
                                             calibrate_straight_drive=os.getenv("AIC_L4_CALIBRATE_STRAIGHT") == "1",
                                             pace_low_speed_drive=os.getenv("AIC_L4_PACE_LOW_SPEED") == "1",
                                             probe_straight_coast=os.getenv("AIC_L4_STRAIGHT_COAST") == "1",
                                             calibrate_high_drive=os.getenv("AIC_L4_CALIBRATE_HIGH") == "1",
                                             probe_drive_transition=os.getenv("AIC_L4_DRIVE_TRANSITION", ""),
                                             high_speed_trial=os.getenv("AIC_L4_HIGH_SPEED_TRIAL", ""),
                                             high_speed_route=os.getenv("AIC_L4_HIGH_SPEED_ROUTE") == "1",
                                             early_straight=os.getenv("AIC_L4_EARLY_STRAIGHT") == "1",
                                             continue_after_turn=recovery is not None)
        elif expected_scene is not None:
            task = ContinuousTask(path, goal, self.sp, static=static, parking_profile=task_key)
        else:
            task = build_task(task_key, path, goal, self.sp, static=static)
        frame_state = getattr(task, "frame_state", None)
        overtake = hasattr(task, "maneuver_evidence")
        manages_completion = bool(getattr(task, "manages_completion", False) or overtake or frame_state)
        if frame_state:
            path = task.path
        geometry_path = None
        if frame_state or hasattr(task, "maneuver"):
            geometry_path = out / ("continuous_geometry.json" if frame_state else "parking_geometry.json")
            geometry_path.write_text(json.dumps(_sdk_geometry(static), ensure_ascii=False), encoding="utf-8")
        if junction_survey is not None:
            junction_survey.configure_capture(out, _sdk_geometry(static), save_jpg)
        if self.l4_clean_turn and getattr(recovery, "mode", None) == "guarded-l4-settlement-research":
            from .l4_road_profile import prepare_road_profiles
            from .l4_roundabout_handoff import prepare_roundabout_profile

            task.later_road_profiles = prepare_road_profiles(task)
            task.roundabout_profile = prepare_roundabout_profile(task)
        if self.continuous_recovery in {"guarded-l5-settlement-research", "guarded-continuous-settlement"}:
            recovery.prepare(task)
        signal_diag = None
        if self.signal25_diagnostics:
            from .signal_diagnostics_25 import Signal25Diagnostics

            signal_diag = Signal25Diagnostics(out / "signal25_diagnostics", _sdk_geometry(static), save_jpg)
        route_length = getattr(task, "travel_length", path.length)
        result_audit = os.environ.get("AIC_RESULT_AUDIT") == "1"
        road_observer = RoadObservations(static, task_key) if manages_completion or task_key in REQUIRED or result_audit else None
        time_limit = float(getattr(sub, "time_limit", 0.0) or 0.0) or 60.0
        # 官方规则时限：05–08 弯道 100s、09–14 匝道/变道/辅路 200s；场景报文 TimeLimit 常为 60s，
        # 取两者较大值，等待平台结算或可验证的结束。
        official_limit = 200.0 if (self.scene_key in {
            "xiansuxingshi", "zadaoxingshi", "cheliangbiandao", "fulushirushichu",
            "huandaoshirushichu", "zuocechedaochaoche", "fuzalukuangchaoche",
            "chunzhichedaoboche", "pingxingchedaoboche", "yixingchedaoboche", "xiepoboche"} ) else 100.0
        timeout = self.timeout or max(time_limit, official_limit)
        print(f"[{self.scene_key} r{rnd}] {task.title} | 路线 {len(static.route)} 点/{path.length:.2f} m | "
              f"终点 ({goal.x:.2f},{goal.y:.2f}) | 时限 {time_limit:.0f}s | 障碍物 {len(static.roads)} 条道路",
              flush=True)

        rows: list[dict] = []
        t0 = time.time()
        prev: tuple[float, float] | None = None
        shots: dict[str, str] = {}
        marks = {0.0: "01_start", 0.25: "02_q1", 0.5: "03_mid", 0.75: "04_q3", 0.95: "05_final"}
        end_reason, arrived, done = "未知", False, False

        sdk_logger = logging.getLogger("metacar.sceneapi")
        end_evidence = SDKEndEvidence()
        logger_level = sdk_logger.level
        sdk_logger.setLevel(logging.INFO)
        sdk_logger.addHandler(end_evidence)
        local_break = None
        finish = {}
        recovery_request_archived = False
        terminal_request_archived = False
        previous_frame_done = time.perf_counter() if self.l4_clean_turn else 0.
        receive_camera = getattr(recovery, "receive_camera", None)
        record_live_control = getattr(recovery, "record_live_control", None)
        try:
            for msg, frames in api.main_loop():
                now = time.time()
                if self.l4_clean_turn:
                    received = time.perf_counter()
                    cpu_received = time.thread_time()
                st = frame_state(msg, prev) if frame_state else parse_state(msg, path, goal, prev)
                dt = 1.0 / 30 if prev is None else max(1e-3, st.sim_t - prev[1])
                prev = (st.v, st.sim_t)
                if self.l4_clean_turn:
                    state_done = time.perf_counter()
                # The recovery probe owns the parked vehicle after the first
                # refusal. Do not propagate that old failure into a new element.
                out_t: TaskOutput = (TaskOutput(VehicleControl(gear=GearMode.PARKING))
                                     if recovery is not None and recovery.owns_control else task.step(msg, st, dt))
                if recovery is not None:
                    if receive_camera is not None:
                        receive_camera(frames)
                    sdk_running = (end_evidence.reason is None and (proc is None or proc.poll() is None) and
                                   st.sim_t <= timeout and now - t0 <= 2 * timeout + 25)
                    out_t = recovery.step(api, task, msg, st, out_t, now=time.monotonic(), sdk_running=sdk_running)
                vc = out_t.vc
                if self.l4_clean_turn:
                    control_done = time.perf_counter()
                    control_sent_at = time.monotonic()
                    api.set_vehicle_control(vc)
                    send_done = time.perf_counter()
                    task.record_control_sent(vc, msg.main_vehicle, st.sim_t, control_sent_at)
                    if record_live_control is not None:
                        record_live_control(vc, msg.main_vehicle, st.sim_t, control_sent_at)
                observed_before = road_observer.geometry_near_frames if road_observer is not None else 0
                boundary_overlap = road_observer.observe(msg, st) if road_observer is not None else ()
                if road_observer is not None and hasattr(task, "observe_boundary"):
                    task.observe_boundary(boundary_overlap,
                                          nearby_geometry=road_observer.geometry_near_frames > observed_before)
                prog = 0.0 if route_length <= 0 else st.s / route_length
                if self.l4_clean_turn:
                    observe_done = time.perf_counter()

                for mark, name in list(marks.items()):
                    if prog >= mark and name not in shots:
                        fr = frames[0].frame if frames else None
                        if fr is not None and getattr(fr, "size", 0) and fr.shape[0] >= 64:
                            p = out / f"{name}_{int(prog * 100):02d}pct.jpg"
                            save_jpg(p, fr)
                            shots[name] = str(p)

                # 会话级安全兜底：已到点且完全停住 -> 驻车（防止带速挂 P 档造成冲击）
                if not manages_completion and st.d_goal <= 0.25 and abs(st.v) < 0.05:
                    vc = VehicleControl(gear=GearMode.PARKING, throttle=0.0, brake=0.0, steering=0.0)
                    arrived = True
                if self.l4_clean_turn:
                    screenshot_done = time.perf_counter()
                else:
                    control_sent_at = time.monotonic()
                    api.set_vehicle_control(vc)
                    if self.continuous_recovery in {"guarded-l5-settlement-research", "guarded-continuous-settlement"}:
                        record_live_control(vc, msg.main_vehicle, st.sim_t, control_sent_at)
                if recovery is not None:
                    recovery.record_control_sent()
                if junction_survey is not None:
                    junction_survey.observe_camera(msg, frames)
                if recovery is not None:
                    if (result_audit and not recovery_request_archived and
                            recovery.evidence.get("request_frame_send_completed")):
                        (out / "recovery_request.json").write_text(
                            json.dumps(recovery.evidence, ensure_ascii=False), encoding="utf-8")
                        recovery_request_archived = True
                    if (result_audit and not terminal_request_archived and
                            recovery.evidence.get("terminal_skip_frame_send_completed")):
                        (out / "terminal_recovery_request.json").write_text(
                            json.dumps(recovery.evidence, ensure_ascii=False), encoding="utf-8")
                        terminal_request_archived = True
                if signal_diag is not None and signal_diag.first_error is None:
                    try:
                        signal_diag.observe(msg, st, frames, task.signal_context)
                    except (OSError, TypeError, ValueError, cv2.error) as exc:
                        signal_diag.first_error = f"{type(exc).__name__}: {exc}"

                rows.append({
                    "sim_t": round(st.sim_t, 3), "wall_s": round(now - t0, 3),
                    "x": round(st.x, 3), "y": round(st.y, 3), "z": round(msg.pose_gnss.pos_z, 3),
                    "yaw_deg": round(st.ori_z_deg, 2),
                    "v": round(st.v, 4), "a": round(st.a, 3), "s": round(st.s, 3),
                    "e": round(st.e, 3), "remain": round(st.d_goal, 3), "prog": round(prog, 4),
                    "thr": round(vc.throttle, 4), "brk": round(vc.brake, 4), "steer": round(vc.steering, 4),
                    "gear": vc.gear.name, "v_target": round(out_t.v_target, 3),
                    "gear_feedback": msg.main_vehicle.gear.name,
                    "throttle_feedback": round(msg.main_vehicle.throttle, 4),
                    "brake_feedback": round(msg.main_vehicle.brake, 4),
                    "gap": "" if out_t.gap is None else round(out_t.gap, 3),
                    "v_limit": "" if out_t.speed_limit is None else round(out_t.speed_limit, 3),
                    "note": out_t.note, "element": msg.scene_status.sub_scene_name,
                    "element_t": round(msg.scene_status.used_time, 3),
                    "element_time_limit": msg.scene_status.time_limit,
                    "boundary_overlap": ",".join(boundary_overlap),
                })
                if self.l4_clean_turn:
                    rows[-1].update(
                        sdk_element_time_s=msg.scene_status.used_time,
                        sdk_speed_mps=st.v,
                        raw_acceleration_mps2=st.a,
                        gnss_speed_mps=math.hypot(msg.pose_gnss.vel_x, msg.pose_gnss.vel_y),
                        longitudinal_trace=json.dumps({**task.ctrl.lon.trace, **task.command_trace,
                                                       "sdk_sent_throttle": vc.throttle, "sdk_sent_brake": vc.brake,
                                                       "sdk_send_monotonic_s": control_sent_at,
                                                       "feedback_throttle": msg.main_vehicle.throttle,
                                                       "feedback_brake": msg.main_vehicle.brake}, separators=(",", ":")),
                        steering_feedback=msg.main_vehicle.steering,
                        sdk_relative_age_ms=round(task.frame_age_s * 1000, 3),
                        measured_pose_cap_mps=(round(task.clearance_cap, 4) if math.isfinite(task.clearance_cap) else ""),
                        turn_state=task.route_trial["state"],
                        guard_conflict=json.dumps(task.frame_conflict, ensure_ascii=False) if task.frame_conflict else "",
                        public_obstacles=json.dumps([
                            [obj.id, obj.type.name, obj.pos_x, obj.pos_y, obj.vel_x, obj.vel_y,
                             obj.ori_z, obj.length, obj.width] for obj in msg.obstacles
                        ], ensure_ascii=False, separators=(",", ":")),
                    )
                    record_done = time.perf_counter()
                    rows[-1].update(
                        sdk_receive_gap_ms=round((received - previous_frame_done) * 1000, 3),
                        state_ms=round((state_done - received) * 1000, 3),
                        control_ms=round((control_done - state_done) * 1000, 3),
                        sdk_send_ms=round((send_done - control_done) * 1000, 3),
                        boundary_audit_ms=round((observe_done - send_done) * 1000, 3),
                        screenshot_ms=round((screenshot_done - observe_done) * 1000, 3),
                        telemetry_ms=round((record_done - screenshot_done) * 1000, 3),
                        processing_thread_cpu_ms=round((time.thread_time() - cpu_received) * 1000, 3),
                    )

                if len(rows) % 90 == 0 and os.environ.get("AIC_DEBUG") == "1":
                    obs = [(o.id, o.type.name, round(o.pos_x, 1), round(o.pos_y, 1),
                            round(math.hypot(o.vel_x, o.vel_y), 1), o.extra_info) for o in msg.obstacles]
                    print(f"  [dbg obs] t={st.sim_t:.1f} n={len(obs)} {obs[:6]}", flush=True)

                if len(rows) % 60 == 0 and os.environ.get("AIC_PROGRESS") == "1":
                    print(f"  t={st.sim_t:5.2f}s 进度={prog * 100:5.1f}% v={st.v:5.2f} a={st.a:+5.2f} "
                          f"e={st.e:+5.2f} 距终点={st.d_goal:6.2f} gap={out_t.gap if out_t.gap is None else round(out_t.gap, 2)} "
                          f"thr={vc.throttle:.3f} brk={vc.brake:.3f} {out_t.note}", flush=True)
                if out_t.failure:
                    end_reason = f"候选任务未完成：{out_t.failure}"
                    local_break = "task_failure"
                    break
                if out_t.done:
                    done = True
                    if task_key != "park" and not hasattr(task, "maneuver"):
                        end_reason = "通过本地任务完成判据"
                        local_break = "local_acceptance"
                        break
                if st.sim_t > timeout or now - t0 > 2 * timeout + 25:
                    end_reason = f"脚本时限 {timeout:.0f}s 到达，任务未验证"
                    local_break = "session_timeout"
                    break
                if self.l4_clean_turn:
                    previous_frame_done = time.perf_counter()
        except Exception as exc:  # noqa: BLE001
            end_reason = f"异常退出 {type(exc).__name__}: {exc}"
            local_break = "exception"
        else:
            if end_reason == "未知":
                end_reason = {
                    "platform_end": "SDK 平台结束事件",
                    "transport_disconnect": "SDK 连接中断",
                }.get(end_evidence.reason, "SDK 数据流结束，原因未确认")
                if not manages_completion and rows:
                    arrived = arrived or (rows[-1]["remain"] <= 2.5 and rows[-1]["prog"] >= 0.93)
        finally:
            sdk_logger.removeHandler(end_evidence)
            sdk_logger.setLevel(logger_level)
            finish = {
                "sdk_event": end_evidence.reason,
                "local_break": local_break,
                "stream_end_wall_s": round(time.time() - t0, 3),
                "process_running_at_stream_end": proc.poll() is None if proc is not None else None,
            }
            api._model_socket.close()
            api._streaming_socket.close()

        # 场景在 socket 关闭后会发起「结束场景请求」，并只在进程退出时 flush Player.log，
        # 因此必须等它自行退出再解析得分（不要提前 terminate，否则结算行会丢）。
        finish["score_visible_before_process_cleanup"], _ = parse_score(started, before_log)
        finish["natural_exit_wait_s"] = self.settlement_wait
        if result_audit:
            # Read-only cue for archiving the visible result during normal shutdown.
            (out / "stream_end.json").write_text(json.dumps(finish), encoding="utf-8")
        scene_exited = _graceful_close(proc, wait_natural=self.settlement_wait, evidence=finish)
        finish["process_cleanup_wall_s"] = round(time.time() - t0, 3)
        score, score_src = None, "未找到结算记录"
        for _ in range(6):
            score, score_src = parse_score(started, before_log)
            if score is not None:
                break
            time.sleep(1.0)

        vmax = max((r["v"] for r in rows), default=0.0)
        amax = max((r["a"] for r in rows), default=0.0)
        amin = min((r["a"] for r in rows), default=0.0)
        gaps = [r["gap"] for r in rows if r["gap"] != ""]
        acceptance = dict(getattr(task, "acceptance", {}))
        if recovery is not None:
            recovery.record_stream_end(finish.get("sdk_event"))
            acceptance["continuous_recovery_probe"] = recovery.evidence
        if junction_survey is not None and junction_survey.signal is not None:
            acceptance["signal_wait_25"] = junction_survey.signal.acceptance["signal_wait_25"]
        if signal_diag is not None:
            acceptance["signal25_diagnostics"] = signal_diag.evidence
        if overtake:
            acceptance.update(task.maneuver_evidence())
            acceptance["maneuver_complete"] = task.maneuver_complete
            acceptance["checkpoint_after_maneuver"] = bool(task.maneuver_complete and rows and rows[-1]["remain"] <= 2.5)
            acceptance["complete"] = acceptance["checkpoint_after_maneuver"]
        if not manages_completion:
            acceptance["positional_arrival"] = bool(arrived or done)
        if road_observer is not None:
            acceptance.update(road_observer.evidence())
        acceptance["requires_scenario_evidence"] = manages_completion or task_key in REQUIRED
        summary = {
            "scene": self.scene_key, "task": task.title, "round": rnd, "tag": self.tag,
            "launch": {"mode": P.LAUNCH_STRATEGY, "plain_throttle": P.PLAIN_LAUNCH_THR},
            "end_reason": end_reason, "official_score": score, "score_source": score_src,
            "code_revision": snapshot["revision"], "code_file_sha256": snapshot["file_sha256"],
            "run_settings": run_settings,
            "settlement": finish,
            "route_length_m": round(route_length, 3),
            "acceptance": acceptance,
            "progress_end_m": round(rows[-1]["s"], 3) if rows else 0.0,
            "min_dist_to_goal_m": round(min((r["remain"] for r in rows), default=99.0), 2),
            "arrived": bool(acceptance.get("complete")) if manages_completion else bool(arrived or done),
            "task_time_s": rows[-1]["sim_t"] if rows else 0.0,
            "frames": len(rows),
            "max_speed_mps": round(vmax, 3), "max_speed_kmh": round(vmax * 3.6, 2),
            "a_max": round(amax, 2), "a_min": round(amin, 2),
            "a_over_5": sum(1 for r in rows if abs(r["a"]) > 5.0),
            "lane_cross_frames": sum(1 for r in rows if abs(r["e"]) > self.sp.lane_half),
            "max_abs_e_m": round(max((abs(r["e"]) for r in rows), default=0.0), 3),
            "min_gap_m": min(gaps) if gaps else None,
            "final_speed_mps": round(rows[-1]["v"], 4) if rows else None,
            "scene_exited": scene_exited,
            "scene_log_bytes": PLAYER_LOG.stat().st_size if PLAYER_LOG.exists() else None,
            "artifacts": {"dir": str(out), "frames_csv": str(out / "frames.csv"), "snapshots": shots},
        }
        if geometry_path is not None:
            summary["artifacts"]["sdk_geometry"] = str(geometry_path)
        if junction_survey is not None and junction_survey.capture is not None:
            summary["artifacts"]["l5_junction_diagnostics"] = str(junction_survey.capture.directory)
        if signal_diag is not None:
            summary["artifacts"]["signal25_diagnostics"] = str(signal_diag.directory)
        if rows:
            with (out / "frames.csv").open("w", encoding="utf-8", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
        if PLAYER_LOG.exists():
            log_path = out / "Player.log"
            shutil.copy2(PLAYER_LOG, log_path)
            if PLAYER_LOG.stat().st_mtime >= started:
                summary["settlement"]["finish_request_http_statuses"] = finish_request_status_codes(log_path)
        (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        plot(out / "control_report.png", rows, task.title)
        print(f"[{self.scene_key} r{rnd}] 结束：{end_reason} | 官方得分 {score} | 用时 {summary['task_time_s']}s "
              f"| vmax {vmax:.2f} m/s | a∈[{amin:.2f},{amax:.2f}] | 超限帧 {summary['a_over_5']} "
              f"| 参考线偏差帧 {summary['lane_cross_frames']} | min_gap {summary['min_gap_m']}", flush=True)
        return summary


def plot(path_png: Path, rows: list[dict], title: str) -> None:
    if not rows:
        return
    t = [r["sim_t"] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    fig.suptitle(f"{title} - real simulation log", fontsize=12)
    ax[0].plot(t, [r["v"] for r in rows], label="speed (m/s)")
    ax[0].plot(t, [r["prog"] * 10 for r in rows], "--", label="progress x10 (%)")
    if any(r["gap"] != "" for r in rows):
        ax[0].plot(t, [float(r["gap"]) if r["gap"] != "" else None for r in rows], label="gap (m)")
    if any(r["v_limit"] != "" for r in rows):
        ax[0].plot(t, [float(r["v_limit"]) if r["v_limit"] != "" else None for r in rows], ":", label="limit (m/s)")
    ax[0].set_ylabel("v / prog / gap"); ax[0].legend(); ax[0].grid(alpha=.3)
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
