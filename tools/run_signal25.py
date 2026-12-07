"""Run one supervised scene-25 training trial, archiving telemetry and original UI locally."""
import argparse
from datetime import datetime
from importlib.metadata import version
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import ctypes
from ctypes import wintypes
from PIL import Image, ImageGrab, ImageStat

ROOT = Path(__file__).resolve().parents[1]
SCENE = "lvdengjinxing"


def render_client(hwnd, width, height):
    """Ask the owning window to render into a private DIB, including when occluded."""
    user = ctypes.WinDLL("user32", use_last_error=True)
    gdi = ctypes.WinDLL("gdi32", use_last_error=True)
    handle = wintypes.HANDLE
    user.GetDC.argtypes, user.GetDC.restype = [handle], handle
    user.ReleaseDC.argtypes = [handle, handle]
    user.PrintWindow.argtypes = [handle, handle, wintypes.UINT]
    gdi.CreateCompatibleDC.argtypes, gdi.CreateCompatibleDC.restype = [handle], handle
    gdi.CreateDIBSection.argtypes = [handle, ctypes.c_void_p, wintypes.UINT,
                                     ctypes.POINTER(ctypes.c_void_p), handle, wintypes.DWORD]
    gdi.CreateDIBSection.restype = handle
    gdi.SelectObject.argtypes, gdi.SelectObject.restype = [handle, handle], handle
    gdi.DeleteObject.argtypes = gdi.DeleteDC.argtypes = [handle]
    header = ctypes.create_string_buffer(struct.pack(
        "<IiiHHIIiiII", 40, width, -height, 1, 32, 0, width * height * 4, 0, 0, 0, 0))
    bits = ctypes.c_void_p()
    source = user.GetDC(hwnd)
    dc = gdi.CreateCompatibleDC(source)
    bitmap = gdi.CreateDIBSection(dc, header, 0, ctypes.byref(bits), None, 0)
    previous = gdi.SelectObject(dc, bitmap) if dc and bitmap else None
    try:
        if previous and bits.value and user.PrintWindow(hwnd, dc, 3):
            data = ctypes.string_at(bits, width * height * 4)
            return Image.frombytes("RGB", (width, height), data, "raw", "BGRX")
    finally:
        if previous:
            gdi.SelectObject(dc, previous)
        if bitmap:
            gdi.DeleteObject(bitmap)
        if dc:
            gdi.DeleteDC(dc)
        if source:
            user.ReleaseDC(hwnd, source)
    return None

def capture_client(pid, dest):
    user = ctypes.WinDLL("user32",use_last_error=True)
    user.SetProcessDPIAware()
    user.GetForegroundWindow.restype = wintypes.HWND
    user.GetWindowThreadProcessId.argtypes = (wintypes.HWND,ctypes.POINTER(wintypes.DWORD))
    user.IsWindowVisible.argtypes = (wintypes.HWND,)
    user.GetClientRect.argtypes = (wintypes.HWND,ctypes.POINTER(wintypes.RECT))
    user.ClientToScreen.argtypes = (wintypes.HWND,ctypes.POINTER(wintypes.POINT))
    choices = []
    callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL,wintypes.HWND,wintypes.LPARAM)
    @callback_type
    def visit(hwnd,_):
        owner,rect = wintypes.DWORD(),wintypes.RECT()
        user.GetWindowThreadProcessId(hwnd,ctypes.byref(owner))
        if owner.value == pid and user.IsWindowVisible(hwnd) and user.GetClientRect(hwnd,ctypes.byref(rect)):
            area = rect.right*rect.bottom
            if area > 640*320:
                title = ctypes.create_unicode_buffer(256)
                user.GetWindowTextW(hwnd,title,255)
                choices.append((title.value=="SmartCar",hwnd==user.GetForegroundWindow(),area,hwnd))
        return True
    user.EnumWindows(visit,0)
    if choices:
        hwnd = max(choices)[-1]
        rect, origin = wintypes.RECT(), wintypes.POINT()
        if not user.GetClientRect(hwnd, ctypes.byref(rect)) or not user.ClientToScreen(hwnd, ctypes.byref(origin)):
            return False
        im = render_client(hwnd, rect.right, rect.bottom)
        if im is not None and max(ImageStat.Stat(im).stddev) > 3.:
            im.save(dest)
            return True
        user.WindowFromPoint.argtypes, user.WindowFromPoint.restype = [wintypes.POINT], wintypes.HWND
        user.GetAncestor.argtypes, user.GetAncestor.restype = [wintypes.HWND, wintypes.UINT], wintypes.HWND
        def exposed():
            if user.GetForegroundWindow() != hwnd:
                return False
            return all(user.GetAncestor(user.WindowFromPoint(wintypes.POINT(
                origin.x + rect.right * x // 10, origin.y + rect.bottom * y // 10)), 2) == hwnd
                       for x in (1, 3, 5, 7, 9) for y in (1, 3, 5, 7, 9))
        if exposed():
            im = ImageGrab.grab(bbox=(origin.x, origin.y, origin.x + rect.right, origin.y + rect.bottom),
                                all_screens=True)
            if exposed() and max(ImageStat.Stat(im.convert("RGB")).stddev) > 3.:
                im.save(dest)
                return True
    return False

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


def latest_decision(path):
    with path.open("rb") as stream:
        stream.seek(0, 2)
        stream.seek(max(0, stream.tell() - 12000))
        for line in reversed(stream.read().splitlines()):
            if line.startswith(b"{") and line.endswith(b"}"):
                return json.loads(line)
    return None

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
    scene_key = SCENE
    argv = ["--scene", SCENE, "--task", "signal-wait-25", "--v-cruise", "7.1",
            "--launch-mode", "plain", "--launch-throttle", "0.014", "--timeout", "200", "--rounds", "1",
            "--settlement-wait", "12", "--no-record", "--signal25-diagnostics", "--tag", "signal25-release"]
    experiment_env = {"AIC_SIGNAL25_RELEASE": "1", "AIC_SIGNAL25_PHASE_CAPTURE": "1", "AIC_SIGNAL25_APPROACH_VIEWS": "1"}
    archive_name = "signal25-research"
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--main-repo",type=Path,required=True)
    ap.add_argument("--authorized-training",action="store_true")
    args = ap.parse_args()
    main = args.main_repo.resolve(strict=True)
    sys.path.insert(0,str(main/"tools"))
    from unified_regression_queue import (TrainingEscape,archive_incomplete_player_log,child_argv,
                                          idle_ports,save,scene_manifest,scene_registry,stop_client)
    row = {"scene":scene_key,"task":scene_key,"argv":argv}
    env = {k:v for k,v in os.environ.items() if not k.startswith("AIC_")}
    env.update(experiment_env, AIC_RESULT_AUDIT="1", AIC_PROGRESS="1")
    if not args.authorized_training:
        subprocess.run(child_argv(row,live=False),cwd=ROOT,env=env,check=True)
        return 0
    scene,resource = scene_registry(row)
    lock = main/"logs/unified25-live/active"
    lock.parent.mkdir(exist_ok=True)
    lock.mkdir()
    try:
        idle_ports()
        subprocess.run(["taskkill","/IM","SmartCar.exe","/F"],capture_output=True)
        attempt = main/"logs"/archive_name/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        attempt.mkdir(parents=True)
        save(attempt/"config.json",{"candidate":subprocess.check_output(["git","rev-parse","HEAD"],cwd=ROOT,
             text=True).strip(),"scene":scene_key,"scene_version":resource,"scene_manifest":scene_manifest(scene),
             "sdk_version":version("metacar"),"argv":argv,"env":{k:v for k,v in env.items() if k.startswith("AIC_")}})
        print(attempt,flush=True)
        monitor = scene_escape_monitor(TrainingEscape,foreground_process_reader())
        stop = None
        shots = []
        hud = {}
        with monitor as esc, (attempt/"launcher.log").open("wb") as log:
            child = subprocess.Popen(child_argv(row,live=True,attempt=str(attempt),scene_root=str(scene.parent)),
                                     cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
            started = time.monotonic()
            ended = None
            try:
                while child.poll() is None:
                    marker = attempt/"client.json"
                    if marker.exists() and not esc.client_pid:
                        esc.client_pid = json.loads(marker.read_text(encoding="utf-8"))["pid"]
                    if esc.check() is not None:
                        stop = "operator_escape"
                        break
                    elapsed = time.monotonic()-started
                    if elapsed>75 and not (attempt/"handshake.json").exists() or elapsed>325:
                        stop = "startup_or_wall_watchdog"
                        break
                    if esc.client_pid and len(hud) < 4:
                        trace = next(attempt.glob("runs/*/signal25_release/decisions.jsonl"),None)
                        row_now = latest_decision(trace) if trace else None
                        if row_now:
                            state = row_now["state"]
                            if state in {"yield_to_exit_queue","wait_clear_and_green","restart","cross_intersection"} and state not in hud:
                                dest = trace.parent / ("hud-" + state + ".png")
                                try:
                                    saved = capture_client(esc.client_pid,dest)
                                except OSError:
                                    saved = False
                                if saved:
                                    hud[state] = {"before":row_now,"after":latest_decision(trace),"file":dest.name}
                                    save(trace.parent/"hud-index.json",hud)
                    stream = next(attempt.glob("runs/*/stream_end.json"),None)
                    if stream and esc.client_pid:
                        ended = ended or time.monotonic()
                        if len(shots)<3 and time.monotonic()-ended >= (1.2,3.,6.)[len(shots)]:
                            dest = stream.parent/f"original-window-{len(shots)+1}.png"
                            try:
                                ok = capture_client(esc.client_pid,dest)
                            except OSError:
                                ok = False
                            shots.append(dest.name if ok else None)
                    time.sleep(.12)
            finally:
                if child.poll() is None:
                    stop_client(attempt,child,scene)
        archive_incomplete_player_log(attempt)
        result = {"exit_code":child.poll(),"stop_reason":stop,"escape_event":esc.escape,"original_windows":shots}
        save(attempt/"execution.json",result)
        print(json.dumps(result),flush=True)
        return 130 if stop=="operator_escape" else child.returncode or int(stop is not None)
    finally:
        lock.rmdir()


if __name__ == "__main__":
    sys.exit(main())
