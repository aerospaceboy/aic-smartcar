"""场景数据探针：连接后打印合法静态/动态数据（路线、子场景、障碍物全字段），用于离线分析。

用法: python tools/probe_scene.py --scene chunzhichedaoboche --secs 3
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.scene import SCENES_ROOT, TOKEN, _graceful_close  # noqa: E402

from metacar import SceneAPI  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--secs", type=float, default=3.0)
    a = ap.parse_args()

    exe = SCENES_ROOT / a.scene / "SmartCar.exe"
    proc = subprocess.Popen([str(exe), "--token", TOKEN], cwd=str(exe.parent),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    api = SceneAPI()
    api.connect()
    static = api.get_scene_static_data()
    sub = static.sub_scenes[0]
    pts = [(round(p.x, 2), round(p.y, 2)) for p in static.route]
    print(f"=== {a.scene} ===")
    print(f"子场景: {sub.name} | 起点 {sub.start_point} | 终点 {sub.end_point}")
    print(f"路线: {len(pts)} 点, 总长 {sum(math.dist(pts[i], pts[i+1]) for i in range(len(pts)-1)):.2f} m")
    print(f"首点 {pts[0]} 末点 {pts[-1]} | 前5 {pts[:5]} | 后5 {pts[-5:]}")
    print(f"道路数 {len(static.roads)}")
    for r in static.roads[:4]:
        print(f"  road {r.id}: {r.traffic_sign_type.name} begin({r.begin_pos.x:.1f},{r.begin_pos.y:.1f}) "
              f"end({r.end_pos.x:.1f},{r.end_pos.y:.1f}) lanes={len(r.lanes)} stopline={len(r.stop_line)}")
    print(f"VLA: {static.vla_extension is not None}")

    seen = 0
    for msg, _fr in api.main_loop():
        if seen == 0:
            print(f"障碍物 {len(msg.obstacles)} 个:")
            for o in msg.obstacles:
                print(json.dumps({"id": o.id, "type": o.type.name, "pos": [round(o.pos_x, 2), round(o.pos_y, 2)],
                                  "vel": [round(o.vel_x, 2), round(o.vel_y, 2)], "ori_z": round(o.ori_z, 2),
                                  "L": round(o.length, 2), "W": round(o.width, 2), "H": round(o.height, 2),
                                  "extra": o.extra_info}, ensure_ascii=False))
            print(f"自车: pos({msg.pose_gnss.pos_x:.2f},{msg.pose_gnss.pos_y:.2f}) ori_z={msg.pose_gnss.ori_z:.2f} "
                  f"speed={msg.main_vehicle.speed:.2f} size=({msg.main_vehicle.length},{msg.main_vehicle.width})")
            print(f"场景状态: {msg.scene_status.sub_scene_name} used={msg.scene_status.used_time:.1f} "
                  f"limit={msg.scene_status.time_limit}")
        seen += 1
        if seen * 0.034 > a.secs:
            break
    api._model_socket.close()
    api._streaming_socket.close()
    _graceful_close(proc)
    return 0


if __name__ == "__main__":
    sys.exit(main())
