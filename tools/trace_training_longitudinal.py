"""Trace the frozen training driver without changing its commands or scoring."""
import csv
import hashlib
import json
from pathlib import Path
import runpy
import sys
from time import perf_counter_ns, time_ns


def trace_control_send(send, frames, clock=perf_counter_ns):
    """Record the public SDK call boundary, including the final safety-selected command."""
    def observe(api, control, *args, **kwargs):
        if not frames:
            return send(api, control, *args, **kwargs)
        frame = frames[-1]
        frame.update(sent_throttle=control.throttle, sent_brake=control.brake,
                     sent_steering=control.steering, sent_gear=control.gear.name)
        frame["sdk_send_enter_ns"] = clock()
        result = send(api, control, *args, **kwargs)
        frame["sdk_send_return_ns"] = clock()
        return result
    return observe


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
    send = driver.SceneAPI.set_vehicle_control
    drive = LongitudinalController.step
    sync = LongitudinalController.sync_to
    pid_step = PID.step
    frames = []
    current = {}
    pid_values = {}
    runs = project / "logs/runs"
    existing = set(runs.glob(f"*_{scene}_r1"))
    pending_markers = [66, 69] if scene_id == "06" else []

    def observe_frame(msg, path, goal, prev):
        parse_enter = perf_counter_ns()
        wall_enter = time_ns()
        state = read_frame(msg, path, goal, prev)
        car = msg.main_vehicle
        current.clear()
        current.update(sdk_t=state.sim_t, sdk_dt=state.sim_t - prev[1] if prev else None,
                       parse_enter_ns=parse_enter, parse_return_ns=perf_counter_ns(), host_wall_enter_ns=wall_enter,
                       s=state.s, v=state.v, a=state.a, z=msg.pose_gnss.pos_z,
                       lateral_error=state.e, gear_feedback=car.gear.name,
                       throttle_feedback=car.throttle, brake_feedback=car.brake,
                       steering_feedback=car.steering)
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

    def observe_sync(self, speed):
        before = (self.v_ref_lim, self.pid._i, self.trim)
        result = sync(self, speed)
        frames[-1].update(sync_reference_before=before[0], sync_integral_before=before[1], sync_trim_before=before[2],
                          sync_reference_after=self.v_ref_lim, sync_integral_after=self.pid._i, sync_trim_after=self.trim)
        return result

    driver.parse_state = observe_frame
    driver.SceneAPI.set_vehicle_control = trace_control_send(send, frames)
    LongitudinalController.step = observe_drive
    LongitudinalController.sync_to = observe_sync
    PID.step = observe_pid
    sys.argv = [str(entry), str(project), scene_id, *flags]
    try:
        runpy.run_path(str(entry), run_name="__main__")
    finally:
        driver.parse_state = read_frame
        driver.SceneAPI.set_vehicle_control = send
        LongitudinalController.step = drive
        LongitudinalController.sync_to = sync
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
                "note": ("Feedback precedes command in each row. Monotonic timestamps bracket parser entry "
                         "and public SDK send, with no timestamp from inside the simulator."),
            }, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
