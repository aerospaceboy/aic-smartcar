"""Independent scene-23 evidence from raw public telemetry, audited in world coordinates."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from aic.park23_space import AXLE_OFFSET, Space
from aic.parking_plan import Slot, VehicleFootprint


def audit(folder):
    read=lambda name:json.loads((folder/name).read_text(encoding="utf8"))
    summary=read("summary.json")
    with (folder/"frames.csv").open(encoding="utf8",newline="") as f:
        rows=list(csv.DictReader(f))
    slots_and_vehicles=[json.loads(r["public_objects"]) for r in rows]
    first=next(o for objects in slots_and_vehicles for o in objects if o[0]=="PARKING_SLOT")
    slot=Slot(first[1],first[2],-math.radians(first[3]),first[4],first[5])
    body=VehicleFootprint(*summary["acceptance"]["body"])
    raw=np.asarray([[float(r[k]) for k in ("sdk_x_m","sdk_y_m","sdk_yaw","sdk_speed_mps","raw_acceleration_mps2","sdk_time_s")] for r in rows])
    start=raw[0,:3]
    space=Space(read("parking_geometry.json"),slot,start,body,[])
    road,_=space.clearances(raw[:,:3])
    ingap=space.slot_gaps(raw[:,:3])
    clearance=np.full(len(rows),np.inf)
    groups={}
    for i,items in enumerate(slots_and_vehicles):
        obstacles=tuple((x,y,-math.radians(yaw),l,w) for kind,x,y,yaw,l,w,_,_ in items
                        if kind not in {"PARKING_SLOT","ROAD_MARK","TRAFFIC_SIGN","TRAFFIC_LIGHT","SPEED_LIMIT_SIGN"} and min(l,w)>0)
        groups.setdefault(obstacles,[]).append(i)
    for objects,idx in groups.items():
        _,clearance[idx]=space.clearances(raw[idx,:3],objects)
    motion=np.linalg.norm(np.diff(raw[:,:2],axis=0),axis=1)
    turn=np.abs(np.diff(np.unwrap(raw[:,2])))
    half_move=(motion+math.hypot(body.length,body.width)*turn/2)/2
    rlow=np.minimum(road[:-1],road[1:])-half_move
    olow=np.minimum(clearance[:-1],clearance[1:])-half_move
    yaw_error=np.abs((raw[:,2]-slot.psi+math.pi/2)%math.pi-math.pi/2)
    gear=[r["gear_feedback"] for r in rows]
    legal=(ingap>=0)&(raw[:,3]==0.)&(raw[:,4]==0.)&(yaw_error<math.radians(5))&(np.asarray(gear)=="PARKING")
    j=len(legal)
    while j and legal[j-1]:
        j-=1
    span=raw[-1,5]-raw[j,5] if j<len(legal) else 0.
    moving=(ingap>=0)&(yaw_error<math.radians(5))
    changes=[{"t":raw[i,5],"from":gear[i-1],"to":gear[i],"previous_speed":raw[i-1,3],"speed":raw[i,3]}
             for i in range(1,len(gear)) if gear[i]!=gear[i-1]]
    sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
    return dict(run=folder.name,commit=summary["code_revision"],sdk_event=summary["settlement"]["sdk_event"],
                last_stop=summary["acceptance"].get("stop"),frames=len(rows),time_s=raw[-1,5],
                raw_min=raw[:,4].min(),raw_max=raw[:,4].max(),raw_abs_over_5=int(sum(abs(raw[:,4])>5.)),
                actual_line_overlap_frames=summary["acceptance"].get("full_footprint_line_overlap_frames"),
                body_overlap_frames=int(sum(clearance<0.)),min_road_between_frames_m=float(rlow.min()),
                min_object_separating_gap_between_frames_m=float(olow.min()),final_slot_margin_m=ingap[-1],
                final_center_error_m=math.hypot(raw[-1,0]-slot.x,raw[-1,1]-slot.y),
                final_heading_error_deg=math.degrees(yaw_error[-1]),final_pose=raw[-1,:3].tolist(),
                fully_inside_since_s=float(raw[np.flatnonzero(moving)[0],5]) if np.any(moving) else None,
                measured_stationary_P_s=span,park_start_s=raw[j,5] if j<len(legal) else None,gear_changes=changes,
                original_png_sha256={f.name:sha(f) for f in sorted(folder.glob("original-window-*.png"))},
                frames_sha256=sha(folder/"frames.csv"),plan_sha256=sha(folder/"park23-plan.json"))


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder",type=Path)
    ap.add_argument("--save",action="store_true")
    args=ap.parse_args()
    output=json.dumps(audit(args.folder),ensure_ascii=False,indent=2)
    if args.save:(args.folder/"body-review.json").write_text(output+"\n",encoding="utf8")
    print(output)
