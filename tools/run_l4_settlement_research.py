"""Run the isolated L4 experiment under the already verified Escape supervisor."""

import argparse
import ctypes
from ctypes import wintypes
from datetime import datetime
from importlib.metadata import version
import json
import os
from pathlib import Path
import subprocess
import sys
import time


CANDIDATE = Path(__file__).resolve().parents[1]
TIMEOUT_S = 1450
STARTUP_WALL_S = 75


def foreground_process_reader():
    user = ctypes.WinDLL("user32", use_last_error=True)
    user.GetForegroundWindow.argtypes = ()
    user.GetForegroundWindow.restype = wintypes.HWND
    user.GetWindowThreadProcessId.argtypes = (wintypes.HWND, ctypes.POINTER(wintypes.DWORD))
    user.GetWindowThreadProcessId.restype = wintypes.DWORD

    def read():
        window = user.GetForegroundWindow()
        pid = wintypes.DWORD()
        if window and user.GetWindowThreadProcessId(window, ctypes.byref(pid)):
            return pid.value
        return None

    return read


def scene_escape_monitor(base, foreground_pid):
    class SceneEscape(base):
        client_pid = None

        def __init__(self):
            super().__init__()
            self.ignored_other_window = None
            self.ignored_count = 0

        def _observe(self, message, event):
            if message in (0x0100, 0x0104) and event.virtual_key == 0x1B and not event.flags & 0x12:
                active_pid = foreground_pid()
                if self.client_pid and active_pid is not None and active_pid != self.client_pid:
                    self.ignored_count += 1
                    if self.ignored_other_window is None:
                        self.ignored_other_window = {"foreground_pid": active_pid, "event_time_ms": event.time_ms}
                    return
            super()._observe(message, event)

    return SceneEscape()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-repo", type=Path, required=True)
    parser.add_argument("--clean-turn", action="store_true", help="Evaluate the separate L4 no-skip turn trial")
    parser.add_argument("--authorized-training", action="store_true")
    parser.add_argument("--scene-escape-only", action="store_true",
                        help="Once SmartCar starts, accept Escape from its foreground window only")
    parser.add_argument("--track-speed-cap", action="store_true",
                        help="Evaluate earlier normal braking for a falling L4 turn speed cap")
    parser.add_argument("--track-clearance-cap", action="store_true",
                        help="Add a normal braking cap from the measured vehicle pose")
    parser.add_argument("--rolling-backlog-recovery", action="store_true",
                        help="Allow safe rolling recovery after a verified transient SDK backlog")
    parser.add_argument("--verify-preturn-freshness", action="store_true",
                        help="Check a bounded throttle response before entering the L4 turn")
    parser.add_argument("--straight-30", action="store_true",
                        help="Try a 30 km/h target on verified straights with the measured-pose cap active")
    parser.add_argument("--probe-straight-pedal", action="store_true",
                        help="Run one bounded pedal response measurement on a verified straight")
    parser.add_argument("--calibrate-straight-drive", action="store_true",
                        help="Run a gradual multi-level driving pedal calibration on a verified straight")
    parser.add_argument("--pace-low-speed-drive", action="store_true",
                        help="Pause repeated low-speed pedal increases while torque builds")
    parser.add_argument("--probe-straight-coast", action="store_true",
                        help="Measure recovery from a brief coast below the observed speed plateau")
    parser.add_argument("--calibrate-high-drive", action="store_true",
                        help="Test higher pedal levels briefly on a verified L4 straight without changing the cruise target")
    parser.add_argument("--probe-drive-transition", action="store_true",
                        help="Measure a bounded higher-pedal transition, then stop the diagnostic run")
    parser.add_argument("--drive-transition-wide", action="store_true",
                        help="With the isolated probe, extend above the previously measured 0.104")
    parser.add_argument("--onset-ceiling", choices=("800", "814"))
    parser.add_argument("--matched-scene", choices=("straight", "lianxu4"))
    parser.add_argument("--public-grade-scene", choices=("lianxu5", "lianxu4", "lianxu", "shangxiapotingche"),
                        help="Stationary survey of public XYZ route and XY lane/stop geometry")
    parser.add_argument("--matched-pedal", type=float, choices=(.026, .044))
    parser.add_argument("--drive-history", choices=("settled", "recovered", "capture"),
                        help="Run one low-effort rolling-entry experiment on the protected long straight")
    parser.add_argument("--official-feedback-kmh", choices=(25,30), type=int)
    parser.add_argument("--rolling-entry", action="store_true",
                        help="Apply moderate official feedback once a normal rolling recovery crosses the plateau")
    parser.add_argument("--wait-entry-response", action="store_true",
                        help="Wait for echoed ordinary torque and its motion response before increasing effort")
    parser.add_argument("--natural-cruise-entry", action="store_true",
                        help="Assess bounded feedback on normal acceleration from a single deeper coast")
    parser.add_argument("--upper-coast-once", action="store_true",
                        help="Within rolling entry, withdraw once near its peak and verify the zero echo before re-engaging")
    parser.add_argument("--high-speed-trial", default="",
                        help="Run independent sustained high-speed cruise trial, e.g. official-30 or nonlinear-25")
    parser.add_argument("--high-speed-route", action="store_true",
                        help="Use verified two-regime high-speed driver through L4 continuous turn")
    parser.add_argument("--early-straight", action="store_true",
                        help="Allow a guarded early upshift on the L4 opening straight")
    parser.add_argument("--continue-after-turn", action="store_true",
                        help="Continue into subsequent L4 elements after passing continuous-turn checkpoint")
    args = parser.parse_args()
    if args.early_straight and (not all((args.clean_turn, args.high_speed_route, args.track_clearance_cap,
                                        args.verify_preturn_freshness)) or args.high_speed_trial or args.matched_scene):
        parser.error("--early-straight requires the guarded high-speed L4 route with preturn freshness")
    if args.continue_after_turn and (not args.clean_turn or args.matched_scene or args.high_speed_trial):
        parser.error("--continue-after-turn requires the full --clean-turn route")
    if args.public_grade_scene and any(getattr(args, name) for name in vars(args)
                                       if name not in {"public_grade_scene", "authorized_training", "main_repo"}):
        parser.error("Stationary route survey accepts no driving or foreground-only options")
    if args.wait_entry_response and not args.natural_cruise_entry:
        parser.error("--wait-entry-response requires --natural-cruise-entry")
    if args.natural_cruise_entry and (args.official_feedback_kmh != 25 or args.rolling_entry):
        parser.error("--natural-cruise-entry requires its own guarded 25 km/h feedback configuration")
    if args.upper_coast_once and not args.rolling_entry:
        parser.error("--upper-coast-once requires --rolling-entry")
    if args.rolling_entry and args.official_feedback_kmh != 25:
        parser.error("--rolling-entry requires --official-feedback-kmh 25")
    if args.high_speed_trial and (not args.straight_30 or args.official_feedback_kmh or args.drive_history
                                  or args.onset_ceiling or args.probe_drive_transition or args.matched_scene):
        parser.error("--high-speed-trial requires --straight-30 without conflicting pedal trials")
    if args.official_feedback_kmh and (not args.straight_30 or args.onset_ceiling or args.probe_drive_transition
                                       or args.drive_history or args.calibrate_high_drive or args.probe_straight_coast
                                       or args.calibrate_straight_drive or args.probe_straight_pedal or args.matched_scene):
        parser.error("--official-feedback-kmh requires the isolated guarded long straight")
    if args.drive_history and (not args.straight_30 or args.onset_ceiling or args.probe_drive_transition
                               or args.calibrate_high_drive or args.probe_straight_coast
                               or args.calibrate_straight_drive or args.probe_straight_pedal or args.matched_scene):
        parser.error("--drive-history requires the isolated guarded straight-speed configuration")
    if bool(args.matched_scene) != bool(args.matched_pedal):
        parser.error("Matched experiments require both scene and pedal")
    if args.track_speed_cap and not args.clean_turn:
        parser.error("--track-speed-cap requires --clean-turn")
    if args.track_clearance_cap and not args.track_speed_cap:
        parser.error("--track-clearance-cap requires --track-speed-cap")
    if (args.rolling_backlog_recovery or args.verify_preturn_freshness) and not args.clean_turn:
        parser.error("L4 telemetry recovery options require --clean-turn")
    if args.straight_30 and not args.track_clearance_cap:
        parser.error("--straight-30 requires --track-clearance-cap")
    if args.probe_straight_pedal and not args.straight_30:
        parser.error("--probe-straight-pedal requires --straight-30")
    if args.calibrate_straight_drive and (not args.straight_30 or args.probe_straight_pedal):
        parser.error("--calibrate-straight-drive requires --straight-30 alone for pedal testing")
    if args.pace_low_speed_drive and not args.clean_turn:
        parser.error("--pace-low-speed-drive requires --clean-turn")
    if args.probe_straight_coast and (not args.straight_30 or args.probe_straight_pedal or args.calibrate_straight_drive):
        parser.error("--probe-straight-coast requires --straight-30 and a separate pedal run")
    if args.calibrate_high_drive and (not args.straight_30 or args.probe_straight_pedal
                                      or args.calibrate_straight_drive or args.probe_straight_coast):
        parser.error("--calibrate-high-drive requires --straight-30 and a separate pedal run")
    if args.probe_drive_transition and (not args.straight_30 or args.probe_straight_pedal
                                        or args.calibrate_straight_drive or args.probe_straight_coast
                                        or args.calibrate_high_drive):
        parser.error("--probe-drive-transition requires --straight-30 and a separate pedal run")
    if args.onset_ceiling and (not args.probe_drive_transition or args.drive_transition_wide or args.matched_scene):
        parser.error("--onset-ceiling requires an isolated transition probe")
    if args.drive_transition_wide and not args.probe_drive_transition:
        parser.error("--drive-transition-wide requires --probe-drive-transition")
    main = args.main_repo.resolve(strict=True)
    sys.path.insert(0, str(main / "tools"))
    from unified_regression_queue import (
        TrainingEscape, archive_incomplete_player_log, child_argv, idle_ports, save, scene_manifest,
        scene_registry, stop_client,
    )

    argv = [
        "--scene", "lianxu4", "--continuous-recovery-probe", "guarded-l4-settlement-research",
        "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(TIMEOUT_S), "--settlement-wait", "18",
        "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", "l4-settlement-research",
    ]
    if args.clean_turn:
        if args.continue_after_turn:
            argv = [
                "--scene", "lianxu4", "--l4-clean-turn", "--continuous-recovery-probe", "guarded-l4-settlement-research",
                "--v-cruise", "5.3", "--a-lat", "1.5", "--timeout", str(TIMEOUT_S), "--settlement-wait", "18",
                "--launch-mode", "pulse", "--rounds", "1", "--no-record", "--tag", "l4-full-settlement",
            ]
        else:
            argv[2:4] = ["--l4-clean-turn"]
            argv[-1] = "l4-clean-turn-research"
    row = {"scene": "lianxu4", "task": "lianxu4", "argv": argv}
    if args.matched_scene:
        row = {"scene": args.matched_scene, "task": args.matched_scene, "argv": ["--scene", args.matched_scene]}
        argv = [sys.executable, "-m", "tools.matched_sdk_drive", args.matched_scene, str(args.matched_pedal)]
    if args.public_grade_scene:
        key = args.public_grade_scene
        row = {"scene": key, "task": key, "argv": ["--scene", key]}
        argv = [sys.executable, "-m", "tools.survey_power_route", key]
    env = {k: v for k, v in os.environ.items() if not k.startswith("AIC_")}
    if args.continue_after_turn:
        env["AIC_L4_CONTINUE_AFTER_TURN"] = "1"
    if not args.authorized_training and args.public_grade_scene:
        scene_registry(row)
        print("Public route survey ready; no simulator started.")
        return
    if not args.authorized_training:
        subprocess.run(child_argv(row, live=False), cwd=CANDIDATE, env=env, check=True)
        print("L4 research CLI validated offline; simulator and training ports untouched.")
        return

    scene_dir, scene_version = scene_registry(row)
    direct_child = bool(args.matched_scene or args.public_grade_scene)
    log_root = main / "logs" / ("power-route-research" if args.public_grade_scene else "l4-settlement-research")
    log_root.mkdir(exist_ok=True)
    # Use the established shared lock as well as the live port check.
    lock = main / "logs" / "unified25-live" / "active"
    lock.parent.mkdir(exist_ok=True)
    lock.mkdir()
    try:
        idle_ports()
        attempt = log_root / datetime.now().strftime("%Y%m%d-%H%M%S")
        attempt.mkdir()
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=CANDIDATE, text=True).strip()
        env["AIC_RESULT_AUDIT"] = "1"
        env["AIC_L4_WIDE_SIGNAL_VIEW"] = "1"
        if args.track_speed_cap:
            env["AIC_L4_TRACK_SPEED_CAP"] = "1"
        if args.track_clearance_cap:
            env["AIC_L4_TRACK_CLEARANCE_CAP"] = "1"
        if args.rolling_backlog_recovery:
            env["AIC_L4_ROLLING_BACKLOG"] = "1"
        if args.verify_preturn_freshness:
            env["AIC_L4_PRETURN_FRESHNESS"] = "1"
        if args.straight_30:
            env["AIC_L4_STRAIGHT_30"] = "1"
        if args.probe_straight_pedal:
            env["AIC_L4_STRAIGHT_PEDAL_PROBE"] = "1"
        if args.calibrate_straight_drive:
            env["AIC_L4_CALIBRATE_STRAIGHT"] = "1"
        if args.pace_low_speed_drive:
            env["AIC_L4_PACE_LOW_SPEED"] = "1"
        if args.probe_straight_coast:
            env["AIC_L4_STRAIGHT_COAST"] = "1"
        if args.calibrate_high_drive:
            env["AIC_L4_CALIBRATE_HIGH"] = "1"
        if args.probe_drive_transition:
            env["AIC_L4_DRIVE_TRANSITION"] = "wide" if args.drive_transition_wide else "1"
        if args.onset_ceiling:
            env["AIC_L4_DRIVE_TRANSITION"] = "onset-" + args.onset_ceiling
        if args.drive_history:
            env["AIC_L4_DRIVE_TRANSITION"] = "history-" + args.drive_history
        if args.official_feedback_kmh:
            entry_mode = "-rolling" if args.rolling_entry else ""
            if args.natural_cruise_entry:
                entry_mode = "-natural-wait" if args.wait_entry_response else "-natural"
            if args.upper_coast_once:
                entry_mode = "-upper-coast"
            env["AIC_L4_DRIVE_TRANSITION"] = "example-" + str(args.official_feedback_kmh) + entry_mode
        if args.high_speed_trial:
            env["AIC_L4_HIGH_SPEED_TRIAL"] = args.high_speed_trial
        if args.high_speed_route:
            env["AIC_L4_HIGH_SPEED_ROUTE"] = "1"
        if args.early_straight:
            env["AIC_L4_EARLY_STRAIGHT"] = "1"
        save(attempt / "config.json", {
            "candidate": revision, "source": str(CANDIDATE), "sdk_version": version("metacar"),
            "scene_version": scene_version, "scene_manifest": scene_manifest(scene_dir), "argv": argv,
            "escape_scope": "smartcar_foreground" if args.scene_escape_only else "global",
            "environment": {k: v for k, v in env.items() if k.startswith("AIC_")},
        })
        stop_reason = None
        monitor = (scene_escape_monitor(TrainingEscape, foreground_process_reader())
                   if args.scene_escape_only else TrainingEscape())
        client_marker = attempt / "client.json"
        with monitor as escape, (attempt / "launcher.log").open("wb") as output:
            if escape.check() is not None:
                save(attempt / "stop.json", {"reason": "operator_escape", "escape_event": escape.escape})
                return 130
            command = (argv + [str(attempt)] if direct_child else
                       child_argv(row, live=True, attempt=str(attempt), scene_root=str(scene_dir.parent)))
            child = subprocess.Popen(command,
                                     cwd=CANDIDATE, stdout=output, stderr=subprocess.STDOUT, env=env)
            started = time.monotonic()
            try:
                while child.poll() is None:
                    if args.scene_escape_only and not escape.client_pid and client_marker.is_file():
                        client = json.loads(client_marker.read_text(encoding="utf-8"))
                        if client["parent_pid"] != child.pid:
                            raise RuntimeError("Unexpected SmartCar process owner")
                        escape.client_pid = client["pid"]
                    if escape.check() is not None:
                        stop_reason = "operator_escape"
                        break
                    elapsed = time.monotonic() - started
                    if elapsed > (95 if direct_child else TIMEOUT_S * 2 + STARTUP_WALL_S + 45):
                        stop_reason = "wall_budget"
                        break
                    if elapsed > STARTUP_WALL_S and not (attempt / "handshake.json").is_file():
                        stop_reason = "startup_watchdog"
                        break
                    time.sleep(.10)
            except KeyboardInterrupt:
                stop_reason = "operator_stop"
            except RuntimeError:
                stop_reason = "stop_monitor_unavailable"
            if stop_reason is not None or child.returncode:
                stop_client(attempt, child, scene_dir)
        archive_incomplete_player_log(attempt)
        result = {"stop_reason": stop_reason, "exit_code": child.returncode, "escape_event": escape.escape,
                  "injected_escape_event": escape.injected_escape,
                  "summaries": [str(path) for path in attempt.glob("runs/*/summary.json")]}
        if args.scene_escape_only:
            result["other_window_escape_events"] = escape.ignored_count
            result["first_other_window_escape"] = escape.ignored_other_window
        save(attempt / "execution.json", result)
        print(json.dumps(result, ensure_ascii=False))
        if stop_reason in ("operator_stop", "operator_escape"):
            return 130
        return child.returncode or int(stop_reason is not None)
    finally:
        lock.rmdir()


if __name__ == "__main__":
    sys.exit(main())
