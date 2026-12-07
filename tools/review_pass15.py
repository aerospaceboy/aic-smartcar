"""Recompute scene-15 passing evidence from original SDK poses, independently of planner states."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from aic.parking_plan import VehicleFootprint, to_local
from tools.review_pass14 import lengthwise_gap


class Tracks:
    """Associate simultaneous bodies globally by predicted position, including shared SDK IDs."""
    def __init__(self):
        self.history={}
        self.serial=0

    def observe(self,time,objects):
        possible=[]
        for track,(prior,key,s,e,vs,ve) in self.history.items():
            dt=time-prior
            if not 0.<=dt<=.7:
                continue
            for i,(identity,x,y,_,_) in enumerate(objects):
                distance=math.hypot(x-s-vs*dt,y-e-ve*dt)
                if key==identity and distance<.65+15*dt:
                    possible.append((distance,track,i))
        matched={}
        assigned=set()
        for _,track,i in sorted(possible):
            if i not in matched and track not in assigned:
                matched[i]=track
                assigned.add(track)
        results=[]
        for i,(key,s,e,angle,body) in enumerate(objects):
            if i not in matched:
                self.serial+=1
                matched[i]=self.serial
            track=matched[i]
            prev=self.history.get(track)
            if prev is not None and time>prev[0]:
                dt=time-prev[0]
                vs=.6*prev[4]+.4*(s-prev[2])/dt
                ve=.6*prev[5]+.4*(e-prev[3])/dt
            else:
                vs=ve=0.
            self.history[track]=(time,key,s,e,vs,ve)
            results.append((track,s,e,angle,body,vs))
        return results


def review(folder):
    load=lambda path:json.loads(path.read_text(encoding="utf8"))
    summary=load(folder/"summary.json")
    geometry=load(folder/"pass_geometry.json")
    acc=summary["acceptance"]
    measured=acc["independent_footprint_review"]["minimum_signed_clearance_sample"]
    if measured is None:
        raise ValueError("no measured vehicle dimensions")
    body=VehicleFootprint(*measured["ego_length_width_m"])
    origin,end=geometry["route_xy"][0],geometry["route_xy"][-1]
    heading=math.atan2(end[1]-origin[1],end[0]-origin[0])
    def se(x,y):
        dx,dy=x-origin[0],y-origin[1]
        return dx*math.cos(heading)+dy*math.sin(heading),dy*math.cos(heading)-dx*math.sin(heading)
    lanes={lane["id"]:(se(*lane["center"][0])[1],lane["width"])
           for road in geometry["roads"] for lane in road["lanes"]}
    home=lanes[acc["home_lane"]]
    faster=[i for i,_,_ in acc["complex_pass"]["reachable_lanes"] if i!=acc["home_lane"]]
    tracking=Tracks()
    target=first_fast=passed=returned=last=None
    min_front=min_rear=min_sat=math.inf
    raw=[]
    overlaps=overspeeds=0
    stages={}
    per_track={}
    with (folder/"frames.csv").open(encoding="utf-8",newline="") as stream:
        for row in csv.DictReader(stream):
            tm=float(row["sim_t"])
            st,e=se(float(row["x"]),float(row["y"]))
            theta=-math.radians(float(row["yaw_deg"]))-heading
            ego=body.corners(st,e,theta)
            margin=home[1]/2-max(abs(y-home[0]) for _,y in ego)
            vs=float(row["sdk_speed_mps"])
            raw.append(float(row["raw_acceleration_mps2"]))
            limit=float(row["v_limit"]) if row["v_limit"] else 60/3.6
            overspeeds+=int(vs>limit+.01)
            objects=[]
            for oid,kind,x,y,vx,vy,yaw,l,w in json.loads(row["public_obstacles"]):
                if min(l,w)<=0:
                    continue
                os,oe=se(x,y)
                objects.append(((oid,kind),os,oe,-math.radians(yaw)-heading,VehicleFootprint(l,w)))
            observed=tracking.observe(tm,objects)
            if target is None:
                ahead=[(x-st,k) for k,x,y,_,_,_ in observed if x>st and abs(y-home[0])<home[1]/2]
                if ahead:
                    target=min(ahead)[1]
            full=next((key for key in faster if max(abs(y-lanes[key][0]) for _,y in ego)<=lanes[key][1]/2),None)
            if full and first_fast is None:
                first_fast={"lane":full,"t_s":tm,"s_m":round(st,3)}
            frame_collision=False
            for track,x,y,angle,obj,v_obj in observed:
                other=obj.corners(x,y,angle)
                sep=body.aabb_overlap(to_local((st,e,theta),other))
                min_sat=min(min_sat,sep)
                frame_collision|=sep < -1.e-6
                cut=lengthwise_gap(ego,other,x>st)
                if cut is not None:
                    if x>st:
                        min_front=min(min_front,cut)
                    else:
                        min_rear=min(min_rear,cut)
                state=per_track.setdefault(track,{"first_s":round(x,3),"first_e":round(y,3),"frames":0})
                state.update(last_s=round(x,3),last_e=round(y,3),last_seen_s=tm,frames=state["frames"]+1)
                if track==target and first_fast and passed is None:
                    body_lead=min(xy[0] for xy in ego)-max(xy[0] for xy in other)
                    if body_lead>=1.5 and e>y:
                        passed={"t_s":tm,"s_m":round(st,3),"body_lead_m":round(body_lead,3),
                                "ego_e":round(e,3),"target_e":round(y,3)}
            overlaps+=int(frame_collision)
            if passed and margin>=0. and returned is None:
                returned={"t_s":tm,"s_m":round(st,3),"inside_margin_m":round(margin,3)}
            if full and full not in stages:
                stages[full]=round(st,3)
            last={"t_s":tm,"s_m":round(st,3),"e_m":round(e,3),"goal_distance_m":float(row["remain"]),
                  "right_lane_margin_m":round(margin,3)}
    finite=lambda v:None if not math.isfinite(v) else round(v,3)
    return {"run":folder.name,"revision":summary["code_revision"],"sdk_event":summary["settlement"]["sdk_event"],
            "player_log_score":summary["official_score"],"raw_frames":len(raw),"raw_min":min(raw),"raw_max":max(raw),
            "raw_abs_over_5":sum(abs(a)>5. for a in raw),"time_s":summary["task_time_s"],"peak_kmh":summary["max_speed_kmh"],
            "overspeed_frames":overspeeds,"forbidden_line_frames":acc["full_footprint_line_overlap_frames"],
            "body_overlap_frames":overlaps,"minimum_axis_separation_m":finite(min_sat),"min_front_bumper_m":finite(min_front),
            "min_rear_bumper_m":finite(min_rear),"target_track":target,"tracks":per_track,"first_whole_fast_lane":first_fast,
            "visited_faster_lanes_m":stages,"full_pass":passed,"whole_return":returned,"final":last,
            "original_images":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(folder.glob("original-window-*.png"))}}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_folder",type=Path)
    print(json.dumps(review(parser.parse_args().run_folder),ensure_ascii=False,indent=2))
