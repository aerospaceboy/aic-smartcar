"""Review the SDK roundabout road sequence against full-rate published poses."""
import argparse
import itertools
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from aic.geometry import RoutePath
from review_turn_continuity import review


def verify_road_sequence(folder):
    data = json.loads((folder/"roundabout-sdk-geometry.json").read_bytes())
    rows = [json.loads(l) for l in (folder/"turn/motion.jsonl").read_bytes().splitlines()]
    lanes = [(r["id"],lane["id"],lane["width"],RoutePath(lane["center"]))
             for r in data["roads"] for lane in r["lanes"]
             if len(lane["center"])>=2 and lane["width"]>0]
    successor = {r["id"]:set(r["successor_ids"]) for r in data["roads"]}

    def nearest_road(pose):
        best = math.inf
        ref = None
        for road_id,_,width,path in lanes:
            station,_,course = path.project(pose["x"],pose["y"])
            distance = math.dist((pose["x"],pose["y"]),path.point_at(station))
            if math.cos(pose["yaw"]-course)>0.45 and distance < min(best,width*0.7):
                best,ref = distance,road_id
        return ref

    sampled = [(nearest_road(pose),pose["s"]) for pose in rows[::12]]
    road_parts = []
    for road, observations in itertools.groupby(sampled,key=lambda x:x[0]):
        frames = list(observations)
        road_parts.append({"road":road,"start_s_m":frames[0][1],"finish_s_m":frames[-1][1],"samples":len(frames)})
    named = [key for key,_ in itertools.groupby(part["road"] for part in road_parts if part["road"] is not None)]
    motion = review(folder)
    motion.update(road_sequence=named,road_samples=road_parts,route_connectors_meet_graph=all(
        b in successor[a] for a,b in zip(named,named[1:])),roundabout_entry_road=named[0] if named else None,
        roundabout_exit_road=named[-1] if named else None,
        unobserved_lane_center_samples=sum(x["samples"] for x in road_parts if x["road"] is None),
        archive=folder.as_posix())
    return motion


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders",nargs="+",type=Path)
    args=parser.parse_args()
    print(json.dumps([verify_road_sequence(d) for d in args.folders],ensure_ascii=False,indent=2))
