"""Review one completed scene-14 run from recorded public SDK frames and unedited evidence."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from aic.parking_plan import VehicleFootprint


def slice_at(polygon, y):
    xs = [x for x,py in polygon if abs(py-y)<1e-8]
    for (x1,y1),(x2,y2) in zip(polygon,polygon[1:]+polygon[:1]):
        if min(y1,y2)<y<max(y1,y2):
            xs.append(x1+(y-y1)*(x2-x1)/(y2-y1))
    return min(xs),max(xs)


def lengthwise_gap(ego, other, other_ahead):
    """Minimum bumper gap measured on a shared lateral slice of both oriented cars."""
    low = max(min(y for _,y in poly) for poly in (ego,other))
    high = min(max(y for _,y in poly) for poly in (ego,other))
    if low>high:
        return None
    front,rear = (other,ego) if other_ahead else (ego,other)
    heights = [low,high]+[y for _,y in ego+other if low<y<high]
    return min(slice_at(front,y)[0]-slice_at(rear,y)[1] for y in heights)


def review(folder):
    read = lambda name: json.loads((folder/name).read_text(encoding="utf-8"))
    summary,geometry = read("summary.json"),read("pass_geometry.json")
    acceptance = summary["acceptance"]
    footprint = acceptance["independent_footprint_review"]
    near = footprint["minimum_signed_clearance_sample"]
    if not near or not acceptance["target_track"]:
        raise ValueError("missing public participant dimensions or track")
    body = VehicleFootprint(*near["ego_length_width_m"])
    origin,end = geometry["route_xy"][0],geometry["route_xy"][-1]
    yaw = math.atan2(end[1]-origin[1],end[0]-origin[0])
    def se(x,y):
        dx,dy = x-origin[0],y-origin[1]
        return dx*math.cos(yaw)+dy*math.sin(yaw),dy*math.cos(yaw)-dx*math.sin(yaw)
    home = next(lane for road in geometry["roads"] for lane in road["lanes"] if lane["id"]==acceptance["home_lane"])
    center = se(*home["center"][0])[1]
    front_gaps,rear_gaps,raw = [],[],[]
    first_right = last = None
    with (folder/"frames.csv").open(encoding="utf-8",newline="") as stream:
        for row in csv.DictReader(stream):
            st,e = se(float(row["x"]),float(row["y"]))
            theta = -math.radians(float(row["yaw_deg"]))-yaw
            corners = body.corners(st,e,theta)
            raw.append(float(row["raw_acceleration_mps2"]))
            gap = None
            for oid,kind,x,y,vx,vy,heading,length,width in json.loads(row["public_obstacles"]):
                if oid!=acceptance["target_id"]:
                    continue
                os,oe = se(x,y)
                other = VehicleFootprint(length,width).corners(os,oe,-math.radians(heading)-yaw)
                gap = lengthwise_gap(corners,other,os>st)
                if gap is not None:
                    (front_gaps if os>=st else rear_gaps).append(gap)
            margin = home["width"]/2-max(abs(py-center) for _,py in corners)
            last = {"s_m":round(st,3),"e_m":round(e,3),"t_s":float(row["sim_t"]),
                    "right_lane_margin_m":round(margin,3),"bumper_gap_in_shared_strip_m":None if gap is None else round(gap,3)}
            passed = acceptance["two_regime_pass"]["body_clear"]
            if passed and not first_right and last["t_s"] >= passed["t_s"] and margin>=0.:
                first_right = last
    files = sorted(folder.glob("original-window-*.png"))+list(folder.glob("participant-original.png"))
    return {"run":folder.name,"commit":summary["code_revision"],"sdk_event":summary["settlement"]["sdk_event"],
            "log_score":summary["official_score"],"task_time_s":summary["task_time_s"],"raw_samples":len(raw),
            "raw_min":min(raw),"raw_max":max(raw),"raw_abs_over_5":sum(abs(v)>5. for v in raw),
            "full_left":acceptance["two_regime_pass"]["full_left"],"full_pass":passed,"first_whole_car_back":first_right,
            "final_frame":last,"min_front_bumper_m":round(min(front_gaps),3) if front_gaps else None,
            "min_rear_bumper_m":round(min(rear_gaps),3) if rear_gaps else None,
            "obstacle_overlap_frames":footprint["sampled_footprint_overlap_frames"],
            "forbidden_line_overlap_frames":acceptance["full_footprint_line_overlap_frames"],
            "images_sha256":{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in files}}


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_folder",type=Path)
    parsed = parser.parse_args()
    print(json.dumps(review(parsed.run_folder),ensure_ascii=False,indent=2))
