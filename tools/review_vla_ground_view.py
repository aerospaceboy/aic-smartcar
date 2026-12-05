"""Bound ground visibility of the archived front-camera survey aperture on a flat plane."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.params import VEH_LEN, VEH_W
from aic.vla_observe import inspect_corridor


def review(folder):
    geometry = json.loads((folder / "navigation_inputs.json").read_text(encoding="utf-8"))
    summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    cam = next(c for c in geometry["cameras"] if str(c["id"]) == "0")
    if max(map(abs, cam["orientation_deg"])) > .001:
        raise ValueError("This planar check requires a level forward camera")
    frame = next(f for f in summary["images"] if str(f["camera"]) == "0")
    source = (folder / frame["file"]).read_bytes()
    image = cv2.imdecode(np.frombuffer(source, dtype=np.uint8), cv2.IMREAD_COLOR)
    width, height = cam["image_size_px"]
    if image is None or image.shape[:2] != (height, width):
        raise ValueError("SDK camera size differs from the archived image")
    crop = [round(width*.35), round(height*.595), round(width*.65)-1, round(height*.86)-1]
    fx, _, cx, _, fy, cy, *_ = cam["intrinsic_matrix"]
    forward, left, z = cam["position"]
    # Pixel centres. A point ahead by d from the optical centre projects to v=cy+fy*z/d.
    near = fy*z/(crop[3]-cy)
    far = fy*z/(crop[1]-cy)
    near_full_width = max(near, fx*(VEH_W/2-left)/(cx-crop[0]),
                          fx*(VEH_W/2+left)/(crop[2]-cx))
    nose = VEH_LEN/2
    return dict(run=folder.name, original_image=frame["file"],
                image_sha256=hashlib.sha256(source).hexdigest(),
                actual_image_observation=inspect_corridor(image), aperture_xyxy_inclusive=crop,
                front_bumper_m=nose, tested_body_width_m=VEH_W,
                nearest_evaluated_ground_ahead_of_bumper_m=round(forward+near-nose,3),
                full_car_width_first_within_aperture_ahead_of_bumper_m=round(forward+near_full_width-nose,3),
                farthest_ground_in_aperture_ahead_of_bumper_m=round(forward+far-nose,3),
                full_width_stationary_blind_strip_for_full_frame_m=round(max(0,forward+max(
                    fy*z/(height-1-cy), fx*(VEH_W/2-left)/cx, fx*(VEH_W/2+left)/(width-1-cx))-nose),3))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    report = dict(assumptions="水平地面、理想针孔、镜头无遮挡、定位中心到车头为车长一半。"
                  "仅界定取景条件；车头遮挡和地面起伏可进一步缩小视野。",
                  runs=[review(folder) for folder in args.runs])
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
