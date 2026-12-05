"""Trace the frozen training driver without changing its commands or scoring."""
import csv
import hashlib
import json
from pathlib import Path
import runpy
import sys
from time import perf_counter_ns, time_ns


def main():
    staged, project = (Path(arg).resolve() for arg in sys.argv[1:3])
    scene_id, *flags = sys.argv[3:]
    scene = flags[1]
    if flags[0] != "--scene" or (scene_id, scene) not in {
        ("13", "huandaoshirushichu"), ("06", "uxingwan"), ("16", "shangxiapotingche")
    }:
        raise ValueError("Expected an isolated 13, 06, or 16 training trial")
    entry = staged / "extension_queue.py"
    if entry.read_bytes() != (project / "logs/sprint-extension-5ec458a-launch.py").read_bytes():
        raise ValueError("Training launcher differs from the archived launcher")
    sys.path.insert(0, str(staged))
    from aic import params
    from aic import scene as driver
    from aic.longitudinal import LongitudinalController
    from aic.pid import PID

    read_frame = driver.parse_state
    drive = LongitudinalController.step
    pid_step = PID.step
    frames = []
    current = {}
    pid_values = {}
    runs = project / "logs/runs"
    existing = set(runs.glob(f"*_{scene}_r1"))
    pending_markers = [66, 69] if scene_id == "06" else []

    def observe_frame(msg, path, goal, prev):
        state = read_frame(msg, path, goal, prev)
        car = msg.main_vehicle
        current.clear()
        current.update(sdk_t=state.sim_t, sdk_dt=state.sim_t - prev[1] if prev else None,
                       receive_ns=perf_counter_ns(), s=state.s, v=state.v, a=state.a,
                       lateral_error=state.e, gear_feedback=car.gear.name,
                       throttle_feedback=car.throttle, brake_feedback=car.brake)
        frames.append(current.copy())
        if pending_markers and state.s >= pending_markers[0]:
            run_dirs = set(runs.glob(f"*_{scene}_r1")) - existing
            if len(run_dirs) == 1:
                marker = pending_markers.pop(0)
                (run_dirs.pop() / f"capture_{marker}m.json").write_text(json.dumps({
                    "wall_unix_ns": time_ns(), "sdk_t": state.sim_t, "s": state.s,
                }), encoding="utf-8")
        return state

    def observe_pid(self, error, dt):
        previous = self._prev
        output = pid_step(self, error, dt)
        pid_values.update(p=self.kp * error, i=self.ki * self._i,
                          d=0.0 if previous is None else self.kd * (error - previous) / dt,
                          pid_output=output, integral_state=self._i)
        return output

    def observe_drive(self, v, a, target, dt):
        pid_values.clear()
        was_launched = self._launched
        throttle, brake, a_cmd = drive(self, v, a, target, dt)
        net = a_cmd + params.DRAG_PER_MPS * max(v, 0.0) + self.trim if pid_values else None
        if net is None:
            throttle_request = brake_request = None
        else:
            cap = params.THR_MID_CAP if v < params.V_MID else params.THR_MAX
            throttle_request = min(cap, params.THR_DEAD + net / params.K_THR) if net > 0 else 0.0
            brake_request = min(params.BRK_MAX, -net / params.K_BRK) if net < 0 else 0.0
        frames[-1].update(target=target, reference=self.v_ref_lim, mode=(
            "closed_loop" if self._launched else "settle" if self._cyc <= params.SETTLE_FRAMES else "launch"
        ), just_launched=self._launched and not was_launched, throttle=throttle, brake=brake,
            a_cmd=a_cmd, accel_feedback_used=self.a_f, trim=self.trim, inverse_net=net,
            throttle_request=throttle_request, brake_request=brake_request, **pid_values)
        return throttle, brake, a_cmd

    driver.parse_state = observe_frame
    LongitudinalController.step = observe_drive
    PID.step = observe_pid
    sys.argv = [str(entry), str(project), scene_id, *flags]
    try:
        runpy.run_path(str(entry), run_name="__main__")
    finally:
        driver.parse_state = read_frame
        LongitudinalController.step = drive
        PID.step = pid_step
        new = set(runs.glob(f"*_{scene}_r1")) - existing
        if len(new) == 1 and frames:
            folder = new.pop()
            names = list(dict.fromkeys(key for frame in frames for key in frame))
            with (folder / "longitudinal_trace.csv").open("w", encoding="utf-8", newline="") as output:
                writer = csv.DictWriter(output, names)
                writer.writeheader()
                writer.writerows(frames)
            (folder / "trace_identity.json").write_text(json.dumps({
                "wrapper_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "launcher_sha256": hashlib.sha256(entry.read_bytes()).hexdigest(),
                "recorded_frames": len(frames),
                "note": "Driver source fingerprint in summary.json. Feedback precedes output in each row.",
            }, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
