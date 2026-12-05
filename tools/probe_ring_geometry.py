"""Archive the public SDK route for the ring trial while holding at spawn."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from metacar import GearMode, SceneAPI, VehicleControl
from aic.scene import _graceful_close, _sdk_geometry, code_snapshot, launch_scene


def main():
    output = Path(sys.argv[1]).resolve()
    summary = {"scene": "huanxingzhuanwan", "code": code_snapshot("tools/probe_ring_geometry.py"),
               "frames": [], "process": {}}
    proc = launch_scene(summary["scene"])
    api = SceneAPI()
    stream = None
    try:
        api.connect()
        static = api.get_scene_static_data()
        summary["geometry"] = _sdk_geometry(static)
        stream = api.main_loop()
        for i, (msg, _) in enumerate(stream):
            speed = float(msg.main_vehicle.speed)
            gear = GearMode.PARKING if abs(speed) <= .05 else msg.main_vehicle.gear
            api.set_vehicle_control(VehicleControl(gear=gear, throttle=0, brake=1, steering=0))
            summary["frames"].append({"sim_t": msg.scene_status.used_time, "speed_mps": speed,
                                      "gear": msg.main_vehicle.gear.name, "position_xy": [msg.pose_gnss.pos_x, msg.pose_gnss.pos_y]})
            if i >= 29:
                break
    finally:
        if stream is not None:
            stream.close()
        _graceful_close(proc, wait_natural=3, evidence=summary["process"])
        output.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print("Public route points:", len(summary.get("geometry", {}).get("route_xy", [])),
          "stationary observation frames:", len(summary["frames"]))


if __name__ == "__main__":
    main()
