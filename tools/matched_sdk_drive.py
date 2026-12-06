"""Matched short straight-line SDK transient experiment in the training client."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

from metacar import GearMode, SceneAPI, VehicleControl

from aic import scene
from aic.controller import build_path, parse_state
from aic.geometry import RoutePath
from aic.l4_clean_turn_trial import FrameBacklog
from aic.l4_forward_envelope import ForwardEnvelope
from aic.longitudinal import LongitudinalController
from aic.parking_plan import VehicleFootprint
from aic.tasks import read_speed_limit


def run(key, pedal, attempt):
    proc = scene.launch_scene(key)
    rows = []
    reason = "sdk_stream_end"
    phase = "approach"
    try:
        (attempt / "client.json").write_text(json.dumps(dict(pid=proc.pid, parent_pid=os.getpid())))
        api = SceneAPI()
        api.connect()
        (attempt / "handshake.json").write_text('{"connected": true}')
        static = api.get_scene_static_data()
        goal = static.sub_scenes[0].end_point
        path = build_path(static, goal)
        end_station = path.project(goal.x, goal.y)[0]
        path = RoutePath([point for i, point in enumerate(path.pts) if path.cum[i] < end_station]
                         + [path.point_at(end_station)])
        backlog = FrameBacklog()
        launch = LongitudinalController(v_cruise=5.2)
        guard = prev = ready = echo = None
        requested = 0.
        limit = 60 / 3.6
        for msg, _ in api.main_loop():
            received = time.monotonic()
            st = parse_state(msg, path, goal, prev)
            dt = st.sim_t - prev[1] if prev else 1 / 30
            prev = st.v, st.sim_t
            car = msg.main_vehicle
            if guard is None:
                guard = ForwardEnvelope(static, VehicleFootprint(car.length, car.width))
            backlog.observe(st.sim_t, received)
            sign = read_speed_limit(msg)
            if sign is not None:
                limit = min(limit, sign)
            # Always audit the actual vehicle and a forward stopping corridor.
            hazard = guard.first_stop_conflict(msg, st, path, max(.5, st.v))
            room = path.length - st.s
            yaw = path.project(st.x, st.y)[2]
            heading_error = abs(math.remainder(st.yaw - yaw, 2 * math.pi))
            age = backlog.observe(st.sim_t, time.monotonic())
            risk = ""
            if not (0 < dt <= .16) or age > .16:
                risk = "telemetry_age_or_clock"
            elif hazard or not guard.straight_sweep_clear(st, 1. + .4*st.v + st.v**2/3.):
                risk = "swept_clearance"
            elif abs(st.e) > .40 or heading_error > math.radians(4):
                risk = "alignment"
            elif room < 2. + .4 * st.v + st.v**2/3.:
                risk = "remaining_braking_distance"
            elif abs(st.a) >= (4.5 if phase == "approach" else 3.0) or st.v > min(limit, 6.2):
                risk = "acceleration_or_speed"
            elif phase in ("coast", "recover") and car.gear != GearMode.DRIVE:
                risk = "gear_feedback"
            if risk and phase != "stop":
                phase, reason = "stop", risk
            throttle = brake = 0.
            if phase == "approach":
                throttle, brake, _ = launch.step(st.v, st.a, 5.2, min(.05,dt))
                if car.gear == GearMode.DRIVE and 4.75 <= st.v <= 4.81 and abs(st.a) < .35:
                    ready = st.sim_t if ready is None else ready
                    if st.sim_t - ready >= .20:
                        phase, throttle, brake = "coast", 0., 0.
                else:
                    ready = None
            if phase == "coast" and st.v <= 4.52 and car.throttle <= .001 and car.brake <= .001:
                phase = "recover"
            if phase == "recover":
                if abs(st.a) < 1.8:
                    requested = min(pedal, requested + (pedal / .70) * min(.05, dt))
                throttle = requested
                if requested == pedal and abs(car.throttle - pedal) < .0006:
                    echo = st.sim_t if echo is None else echo
                    if st.sim_t - echo >= .90:
                        reason, phase = "pedal_hold_complete", "stop"
            if phase == "stop":
                throttle, brake = 0., .13 if risk and risk != "remaining_braking_distance" else .045
            gear = GearMode.PARKING if phase == "stop" and abs(st.v) < .06 else GearMode.DRIVE
            vc = VehicleControl(gear=gear, throttle=throttle, brake=1. if gear == GearMode.PARKING else brake)
            sent = time.monotonic()
            api.set_vehicle_control(vc)
            rows.append(dict(t=st.sim_t, dt=dt, rx=received, send=sent, phase=phase, reason=risk,
                             v=st.v, a=st.a, x=st.x, y=st.y, z=msg.pose_gnss.pos_z,
                             command=vc.throttle, echo=car.throttle, brake=vc.brake, brake_echo=car.brake,
                             gear=car.gear.name, station=st.s, end_room=room, error=st.e, age=age))
            if gear == GearMode.PARKING and car.gear == GearMode.PARKING:
                break
    finally:
        if rows:
            with (attempt / "direct_frames.csv").open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
        scene._graceful_close(proc, wait_natural=1.)
        (attempt / "direct_result.json").write_text(json.dumps(dict(reason=reason, frames=len(rows))))
    return 0


if __name__ == "__main__":
    sys.exit(run(sys.argv[1], float(sys.argv[2]), Path(sys.argv[3])))
