"""Attach a supervised SDK run to the official desktop training launcher."""
import json
import ctypes
from ctypes import wintypes
from pathlib import Path
import subprocess
import time


def _processes(selector):
    command = (
        "[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false); "
        f"Get-CimInstance Win32_Process -Filter \"{selector}\" | "
        "Select-Object ProcessId,ParentProcessId,ExecutablePath,CreationDate | "
        "ConvertTo-Json -Compress"
    )
    result = subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", command],
                            capture_output=True, encoding="utf-8", errors="replace", timeout=6, check=True,
                            creationflags=subprocess.CREATE_NO_WINDOW)
    data = json.loads(result.stdout) if result.stdout.strip() else []
    return data if isinstance(data, list) else [data]


def _same_path(value, expected):
    return value and Path(value).resolve() == expected


def _close_primary_window(pid):
    """Send WM_CLOSE once to the owned Unity main window, excluding its secondary camera display."""
    user = ctypes.WinDLL("user32", use_last_error=True)
    callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    user.EnumWindows.argtypes = (callback_type, wintypes.LPARAM)
    user.GetWindowThreadProcessId.argtypes = (wintypes.HWND, ctypes.POINTER(wintypes.DWORD))
    user.GetWindowTextW.argtypes = (wintypes.HWND, wintypes.LPWSTR, ctypes.c_int)
    user.IsWindowVisible.argtypes = (wintypes.HWND,)
    user.PostMessageW.argtypes = (wintypes.HWND, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM)
    windows = []
    @callback_type
    def collect(hwnd, _):
        owner, title = wintypes.DWORD(), ctypes.create_unicode_buffer(128)
        user.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
        if owner.value == pid and user.IsWindowVisible(hwnd):
            user.GetWindowTextW(hwnd, title, len(title))
            if title.value == "SmartCar":
                windows.append(hwnd)
        return True
    user.EnumWindows(collect, 0)
    if len(windows) != 1:
        return None
    hwnd, = windows
    owner = wintypes.DWORD()
    user.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
    if owner.value == pid and user.PostMessageW(hwnd, 0x0010, 0, 0):
        return int(hwnd)
    return None


class DesktopTrainingClient:
    def __init__(self, launcher_pid, launcher_path, scene, attempt, save):
        launcher = _processes(f"ProcessId={int(launcher_pid)}")
        if len(launcher) != 1 or not _same_path(launcher[0]["ExecutablePath"], launcher_path.resolve(strict=True)):
            raise RuntimeError("The nominated process is not the official desktop launcher")
        self.launcher = launcher[0]
        self.scene_exe = (scene / "SmartCar.exe").resolve(strict=True)
        self.attempt = attempt
        self.save = save
        self.client = None
        self.next_process_check = 0.0
        self.close_window = None

    def discover(self):
        if time.monotonic() < self.next_process_check:
            return
        self.next_process_check = time.monotonic() + 0.8
        running = _processes("Name='SmartCar.exe'")
        if not running:
            return
        current, = _processes(f"ProcessId={int(self.launcher['ProcessId'])}")
        if current != self.launcher:
            raise RuntimeError("The official launcher changed during the scoped training start")
        if (len(running) != 1 or running[0]["ParentProcessId"] != self.launcher["ProcessId"]
                or not _same_path(running[0]["ExecutablePath"], self.scene_exe)):
            raise RuntimeError("Unexpected SmartCar process while waiting for desktop training")
        self.client, = running
        self.save(self.attempt / "client.json", {
            "pid": self.client["ProcessId"], "parent_pid": self.launcher["ProcessId"],
            "launch_route": "official_desktop", "creation": self.client["CreationDate"],
        })

    def close(self, *, request, timeout=15):
        if self.client is None:
            return None
        pid = int(self.client["ProcessId"])
        current = _processes(f"ProcessId={pid}")
        if current != [self.client]:
            return "natural_or_already_closed"
        if not request:
            return None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if _processes(f"ProcessId={pid}") != [self.client]:
                return "gentle_desktop_close"
            if self.close_window is None:
                self.close_window = _close_primary_window(pid)
                if self.close_window is not None:
                    self.save(self.attempt/"primary-close.json", {"pid": pid, "hwnd": self.close_window,
                              "title": "SmartCar", "message": "WM_CLOSE", "post_count": 1})
            time.sleep(0.25)
        return "desktop_client_still_running"



def install_stationary_survey(scene, archive, duration):
    """Record public SDK inputs while maintaining a stationary vehicle."""
    import cv2
    from aic.tasks import TaskOutput
    from metacar import GearMode, VehicleControl

    class SurveyCamera(scene.SceneAPI):
        def main_loop(self):
            image_dir = archive / "public-camera"
            image_dir.mkdir()
            last = float("-inf")
            index = 0
            with (image_dir / "frames.jsonl").open("w", encoding="utf-8", buffering=1) as stamps:
                for msg, frames in super().main_loop():
                    t = msg.scene_status.used_time
                    dimensions = {cam.id: (cam.image_height, cam.image_width) for cam in msg.sensor.ego_rgb_cams}
                    if t - last >= .18:
                        for frame in frames or ():
                            im = frame.frame
                            if im is None or im.shape[:2] != dimensions.get(frame.id) or min(im.shape[:2]) < 64:
                                continue
                            valid, encoded = cv2.imencode(".png", im, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                            if not valid:
                                continue
                            name = f"{index:05}.png"
                            (image_dir / name).write_bytes(encoded.tobytes())
                            stamps.write(json.dumps({"frame": name, "t": t, "camera_id": frame.id}) + "\n")
                            index += 1
                            last = t
                    yield msg, frames

    class StationarySurvey:
        title = "官方场景驻车取证"
        manages_completion = True

        def __init__(self, static):
            self.started = None
            self.log = (archive / "public-dynamic.jsonl").open("w", encoding="utf-8", buffering=1)
            (archive / "public-static.json").write_text(static.model_dump_json() + "\n", encoding="utf-8")

        def step(self, msg, st, dt):
            if self.started is None:
                self.started = st.sim_t
            if not self.log.closed:
                self.log.write(msg.model_dump_json() + "\n")
            stationary = abs(st.v) <= 0.045
            parked = msg.main_vehicle.gear == GearMode.PARKING
            control = VehicleControl(gear=GearMode.PARKING if stationary else msg.main_vehicle.gear, brake=1.0)
            complete = st.sim_t - self.started >= duration and stationary and parked
            if complete:
                self.log.close()
            return TaskOutput(control, note="公开 SDK 定点取证", failure="驻车取证结束" if complete else "")

    def build_task(task_key, path, goal, sp, *, static):
        return StationarySurvey(static)

    scene.build_task = build_task
    scene.SceneAPI = SurveyCamera
