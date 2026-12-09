"""Serial Windows SmartCar supervision and original settlement capture."""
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


def stop_sdk_on_escape(child, scene_dir):
    # End command streaming first, including when the scene has no window yet.
    if child.poll() is None:
        child.terminate()
    try:
        child.wait(timeout=8)
    except subprocess.TimeoutExpired:
        pass

    identity = {"parent_pid": child.pid, "executable": str((scene_dir / "SmartCar.exe").resolve())}
    command = r'''
$ErrorActionPreference = 'Stop'
[Console]::InputEncoding = [Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
$expected = [Console]::In.ReadToEnd() | ConvertFrom-Json
$owned = @(Get-CimInstance Win32_Process -Filter "Name='SmartCar.exe' AND ParentProcessId=$($expected.parent_pid)" |
    Where-Object { $_.ExecutablePath -eq $expected.executable })
if ($owned.Count -eq 0) { 'no_owned_client'; exit 0 }
if ($owned.Count -ne 1) { 'ambiguous_client'; exit 0 }
$client = Get-Process -Id $owned[0].ProcessId -ErrorAction SilentlyContinue
if (-not $client) { 'natural_or_already_closed'; exit 0 }
if ([math]::Abs(($client.StartTime - $owned[0].CreationDate).TotalMilliseconds) -gt 2) {
    'client_identity_changed'; exit 0
}
$deadline = [DateTime]::UtcNow.AddSeconds(15)
do {
    if ($client.HasExited) { 'natural_or_already_closed'; exit 0 }
    $client.Refresh()
    if ($client.CloseMainWindow()) {
        if ($client.WaitForExit(12000)) { 'gentle_window_close'; exit 0 }
        break
    }
    Start-Sleep -Milliseconds 150
} while ([DateTime]::UtcNow -lt $deadline)
if ($client.HasExited) { 'natural_or_already_closed'; exit 0 }
'sdk_client_still_running'
'''
    result = subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", command],
        input=json.dumps(identity), capture_output=True, encoding="utf-8", timeout=32,
        check=True, creationflags=subprocess.CREATE_NO_WINDOW,
    )
    return {"process_exit": result.stdout.strip(), "controller_stopped": child.poll() is not None}


def supervise(args, scene_key, argv, experiment_env, archive_name, runtime, *, attempt_dir=None,
              desktop=None, survey_seconds=None, hard_wall_s=325, terminal_ack_s=None,
              on_desktop_launch=None, vla=False):
    main = args.main_repo.resolve(strict=True)
    sys.path.insert(0,str(main/"tools"))
    from unified_regression_queue import (CHILD,TrainingEscape,archive_incomplete_player_log,
                                          idle_ports,save,scene_manifest,scene_registry,stop_client)
    child_code = CHILD.replace("from aic.continuous import CONTINUOUS_KEYS, CONTINUOUS_PARK_AUDIT_SCENES",
                               "from aic import continuous\nCONTINUOUS_KEYS = continuous.CONTINUOUS_KEYS\n"
                               "CONTINUOUS_PARK_AUDIT_SCENES = getattr(continuous, 'CONTINUOUS_PARK_AUDIT_SCENES', {})")

    if not args.authorized_training and sys.platform == "win32":
        # NumPy queries the Windows version via cmd.exe if platform.uname is uncached.
        # Prime that standard-library value before the no-child-process application audit.
        child_code = child_code.replace('if not cfg["live"]:', 'if not cfg["live"]:\n    import platform\n    platform.uname()', 1)

    if desktop is not None:
        if "--no-launch" not in argv:
            raise ValueError("Official desktop supervision requires the SDK listener-only entry")
        desktop_settlement_wait = float(argv[argv.index("--settlement-wait") + 1]) if "--settlement-wait" in argv else 8.0
        if not 7.0 <= desktop_settlement_wait <= 15.0:
            raise ValueError("Desktop training needs a settlement window between 7 and 15 seconds")
        child_code = child_code.replace(
            "            connection = super().connect()",
            """            mark("listening", {"route": "official_desktop"})
            connection = super().connect()
            for _ in range(60):
                if (dest / "client.json").exists():
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("SDK peer was not attributed to the desktop-launched scene")""",
            1,
        )
        child_code = child_code.replace(
            "    scene.SceneAPI = ObservedAPI",
            """    log = scene.PLAYER_LOG
    prior = log.stat() if log.is_file() else None
    mark("log_start", {"path": str(log), "previous_mtime_ns": prior.st_mtime_ns if prior else None,
                       "started_ns": time.time_ns()})
    def desktop_close(proc, wait_natural=8, evidence=None):
        marker = dest / "desktop_closed.json"
        deadline = time.monotonic() + 35
        while not marker.exists() and time.monotonic() < deadline:
            time.sleep(0.1)
        result = json.loads(marker.read_bytes()) if marker.exists() else {"process_exit": "desktop_close_timeout"}
        if evidence is not None:
            evidence.update(result)
        return result["process_exit"] in {"natural_or_already_closed", "gentle_desktop_close"}
    scene._graceful_close = desktop_close
    scene.SceneAPI = ObservedAPI""",
            1,
        )

    if survey_seconds is not None:
        if desktop is None and (scene_key != "chelianghuiru" or not 0 < survey_seconds <= 3):
            raise ValueError("An SDK-launched survey is limited to three stationary seconds in the merge scene")
        tools_path = str(Path(__file__).resolve().parent)
        child_code = child_code.replace(
            "raise SystemExit(run_scene.main())",
            f"sys.path.insert(0, {tools_path!r})\n"
            "from desktop_training import install_stationary_survey\n"
            f"install_stationary_survey(scene, dest, {float(survey_seconds)!r})\n"
            "raise SystemExit(run_scene.main())",
            1,
        )

    if vla:
        child_code = child_code.replace(
            "raise SystemExit(run_scene.main())",
            """from tools import run_vla
if cfg["task"] not in run_vla.VLA_SCENES:
    raise ValueError("Unsupported VLA training scene")
if not cfg["live"]:
    sys.argv = ["run_vla.py", "--help"]
else:
    run_vla.SceneAPI = scene.SceneAPI
    run_vla._graceful_close = scene._graceful_close
    run_vla.launch_scene = scene.launch_scene
    run_vla.RUNS = dest / "runs"
raise SystemExit(run_vla.main())""", 1)

    def child_argv(row, **config):
        payload = {"argv":row["argv"],"task":row["task"],**config}
        return [sys.executable,"-I","-B","-X","utf8","-c",child_code,json.dumps(payload,ensure_ascii=False)]

    task = argv[argv.index("--task") + 1] if "--task" in argv else scene_key
    row = {"scene":scene_key,"task":task,"argv":argv}
    env = {k:v for k,v in os.environ.items() if not k.startswith("AIC_")}
    env.update(experiment_env, AIC_RESULT_AUDIT="1", AIC_PROGRESS="1")
    if not args.authorized_training:
        subprocess.run(child_argv(row,live=False),cwd=runtime,env=env,check=True)
        return 0
    scene,resource = scene_registry(row)
    lock = main/"logs/unified25-live/active"
    lock.parent.mkdir(exist_ok=True)
    lock.mkdir()
    try:
        (lock/"owner.json").write_text(json.dumps({"pid":os.getpid(),"runtime":str(runtime)}), encoding="utf8")
        idle_ports()
        subprocess.run(["taskkill","/IM","SmartCar.exe","/F"],capture_output=True)
        attempt = attempt_dir or (main/"logs"/archive_name/datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
        attempt.mkdir(parents=True)
        save(attempt/"config.json",{"runtime":str(runtime),"candidate":subprocess.check_output(["git","rev-parse","HEAD"],cwd=runtime,
             text=True).strip(),"scene":scene_key,"scene_version":resource,"scene_manifest":scene_manifest(scene),
             "sdk_version":version("metacar"),"argv":argv,
             "launch_route":"official_desktop" if desktop is not None else "sdk_client",
             "stationary_survey":survey_seconds is not None,"survey_seconds":survey_seconds,"env":{k:v for k,v in env.items() if k.startswith("AIC_")}})
        attached = None
        if desktop is not None:
            from desktop_training import DesktopTrainingClient
            attached = DesktopTrainingClient(*desktop, scene, attempt, save)
        print(attempt,flush=True)
        monitor = scene_escape_monitor(TrainingEscape,foreground_process_reader())
        stop = None
        shots = []
        settlement_views = []
        departure_views = []
        startup_window = None
        terminal_wait_views = []
        sdk_client_close = None
        next_startup_capture = 25.0
        with monitor as esc, (attempt/"launcher.log").open("wb") as log:
            child = subprocess.Popen(child_argv(row,live=True,attempt=str(attempt),scene_root=str(scene.parent)),
                                     cwd=runtime,env=env,stdout=log,stderr=subprocess.STDOUT)
            started = time.monotonic()
            ended = None
            try:
                while child.poll() is None:
                    marker = attempt/"client.json"
                    if attached is not None and attached.client is None and (attempt/"listening.json").is_file():
                        attached.discover()
                        if attached.client is not None and on_desktop_launch is not None:
                            on_desktop_launch(attempt)
                    if not esc.client_pid:
                        try:
                            esc.client_pid = json.loads(marker.read_text(encoding="utf-8"))["pid"]
                        except (FileNotFoundError, PermissionError):
                            pass  # The child publishes this marker with an atomic Windows rename.
                    if esc.check() is not None:
                        stop = "operator_escape"
                        break
                    elapsed = time.monotonic()-started
                    handshake = attempt / "handshake.json"
                    if (esc.client_pid and elapsed >= next_startup_capture
                            and not handshake.exists() and startup_window is None):
                        next_startup_capture = elapsed + 4.0
                        name = "startup-window.png"
                        try:
                            if capture_client(esc.client_pid,attempt/name):
                                startup_window = name
                        except OSError:
                            pass
                    if (elapsed > 85 and not handshake.exists()) or elapsed > hard_wall_s:
                        stop = "startup_watchdog" if not handshake.exists() else "wall_watchdog"
                        break
                    if esc.client_pid and len(departure_views) < 2 and handshake.exists():
                        age = time.time() - handshake.stat().st_mtime
                        if age >= (5., 12.)[len(departure_views)]:
                            name = f"departure-window-{len(departure_views)+1}.png"
                            try:
                                ok = capture_client(esc.client_pid, attempt / name)
                            except OSError:
                                ok = False
                            departure_views.append({"file": name if ok else None, "elapsed_from_handshake_s": age,
                                                    "utc_epoch_s": time.time()})
                            save(attempt / "departure-windows.json", departure_views)
                    stream = next(attempt.glob("runs/*/stream_end.json"),None)
                    if terminal_ack_s is not None and stream is None:
                        request = next(attempt.glob("runs/*/terminal_recovery_request.json"), None)
                        if request is not None:
                            age = time.time() - request.stat().st_mtime
                            count = len(terminal_wait_views)
                            timepoints = (4.0, 10.0, 18.0)
                            if esc.client_pid and count < len(timepoints) and age >= timepoints[count]:
                                target = request.parent / f"terminal-wait-window-{count + 1}.png"
                                try:
                                    captured = capture_client(esc.client_pid, target)
                                except OSError:
                                    captured = False
                                terminal_wait_views.append({"file": target.name if captured else None,
                                                            "client_pid": esc.client_pid,
                                                            "after_request_s": age, "utc_epoch_s": time.time()})
                            if age >= terminal_ack_s:
                                stop = "terminal_ack_watchdog"
                                break
                    if stream and esc.client_pid:
                        ended = ended or time.monotonic()
                        if len(shots)<3 and time.monotonic()-ended >= (1.2,3.,6.)[len(shots)]:
                            dest = stream.parent/f"original-window-{len(shots)+1}.png"
                            try:
                                ok = capture_client(esc.client_pid,dest)
                            except OSError:
                                ok = False
                            shots.append(dest.name if ok else None)
                            settlement_views.append({"file":dest.name if ok else None,"client_pid":esc.client_pid,
                                                     "after_stream_end_s":time.monotonic()-ended,"utc_epoch_s":time.time()})
                        if (attached is not None and len(shots) == 3 and time.monotonic() - ended >= desktop_settlement_wait
                                and not (attempt/"desktop_closed.json").exists()):
                            result = attached.close(request=True)
                            save(attempt/"desktop_closed.json", {"process_exit": result})
                            if result == "desktop_client_still_running":
                                stop = "desktop_close_failed"
                                break
                    time.sleep(.12)
                if stop is None and esc.check() is not None:
                    stop = "operator_escape"
            finally:
                if attached is not None:
                    if attached.client is None and (attempt/"listening.json").is_file():
                        attached.next_process_check = 0.0
                        attached.discover()
                    if attached.client is not None and not (attempt/"desktop_closed.json").exists():
                        save(attempt/"desktop_closed.json", {"process_exit": attached.close(request=True)})
                    if child.poll() is None:
                        try:
                            child.wait(6)
                        except subprocess.TimeoutExpired:
                            child.terminate()
                            child.wait(8)
                elif stop == "operator_escape":
                    try:
                        sdk_client_close = stop_sdk_on_escape(child, scene)
                    except (OSError, subprocess.SubprocessError) as exc:
                        sdk_client_close = {"process_exit": "cleanup_error", "error": str(exc),
                                            "controller_stopped": child.poll() is not None}
                elif child.poll() is None:
                    stop_client(attempt,child,scene)
        archive_incomplete_player_log(attempt)
        result = {"exit_code":child.poll(),"stop_reason":stop,"escape_event":esc.escape,"original_windows":shots,"settlement_windows":settlement_views,"startup_window":startup_window}
        if terminal_wait_views:
            result["terminal_wait_views"] = terminal_wait_views
        if sdk_client_close is not None:
            result["sdk_client_close"] = sdk_client_close
        save(attempt/"execution.json",result)
        print(json.dumps(result),flush=True)
        return 130 if stop=="operator_escape" else child.returncode or int(stop is not None)
    finally:
        (lock/"owner.json").unlink(missing_ok=True)
        lock.rmdir()
