"""Stationary training survey of public 3-D route geometry for rolling-entry research."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

from metacar import GearMode, SceneAPI, VehicleControl

from aic import scene


def coordinates(points):
    return [[point.x, point.y, point.z] for point in points]


def geometry(static):
    data = scene._sdk_geometry(static)
    data["route_xyz"] = coordinates(static.route)
    for source, road in zip(static.roads, data["roads"], strict=True):
        road["stop_line_xyz"] = coordinates(source.stop_line)
        for original, lane in zip(source.lanes, road["lanes"], strict=True):
            lane["center_xyz"] = coordinates(original.path_points)
    return data


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def survey(key, attempt):
    proc = scene.launch_scene(key)
    samples = []
    result = {"scene": key, "reason": "stream_ended"}
    static = None
    try:
        save(attempt / "client.json", {"pid": proc.pid, "parent_pid": os.getpid()})
        api = SceneAPI()
        api.connect()
        save(attempt / "handshake.json", {"connected": True})
        static = api.get_scene_static_data()
        for msg, _ in api.main_loop():
            car, pose = msg.main_vehicle, msg.pose_gnss
            sim_time = float(msg.scene_status.used_time)
            stationary = math.isfinite(car.speed) and abs(car.speed) < .06
            gear = GearMode.PARKING if stationary else car.gear
            command = VehicleControl(gear=gear, throttle=0., brake=1. if stationary else .13)
            api.set_vehicle_control(command)
            samples.append(dict(sim_time=sim_time, wall=time.monotonic(), x=pose.pos_x,
                                y=pose.pos_y, z=pose.pos_z, heading=pose.ori_z, v=car.speed,
                                gear=car.gear.name, echo_throttle=car.throttle, echo_brake=car.brake,
                                sent_gear=gear.name, sent_throttle=command.throttle, sent_brake=command.brake))
            if len(samples) >= 10:
                last = samples[-10:]
                if all(r["gear"] == "PARKING" and abs(r["v"]) < .06 for r in last) and (
                    .25 <= last[-1]["sim_time"] - last[0]["sim_time"] <= .5
                    and math.dist((last[0]["x"], last[0]["y"]), (last[-1]["x"], last[-1]["y"])) < .02
                ):
                    result["reason"] = "stationary_geometry"
                    break
            if len(samples) >= 180:
                result["reason"] = "parking_feedback_budget"
                break
    finally:
        scene._graceful_close(proc, wait_natural=1., evidence=result)
        if samples:
            with (attempt / "survey_frames.csv").open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=samples[0])
                writer.writeheader()
                writer.writerows(samples)
        if static is not None:
            save(attempt / "public_geometry.json", geometry(static))
        result["frames"] = len(samples)
        save(attempt / "survey_result.json", result)
    return 0 if result["reason"] == "stationary_geometry" else 1


if __name__ == "__main__":
    sys.exit(survey(sys.argv[1], Path(sys.argv[2])))

