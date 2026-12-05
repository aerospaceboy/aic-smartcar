"""Audit native SDK PNGs and camera rays from a declared set of archived samples."""

from __future__ import annotations

import argparse
import hashlib
import inspect
import json
import math
import sys
from collections import Counter
from importlib.metadata import version
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from metacar import SceneAPI
from metacar.sockets import StreamingSocket

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from aic.vla import save_debug
from aic.vla_observe import region_forward_clearance
from tools.review_vla_ground_view import review as review_ground_view


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def read_image(path: Path) -> tuple[np.ndarray, bytes]:
    raw = path.read_bytes()
    array = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if array is None or not raw.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError(f"归档帧未能解码为原PNG {path}")
    return array, raw


def audit_decode_chain() -> dict:
    from tools.run_vla import run_live

    methods = {"sdk_main_loop": SceneAPI.main_loop, "sdk_frame_receive": StreamingSocket.recv,
               "project_capture": run_live, "project_save": save_debug}
    sources = {}
    for name, method in methods.items():
        path = Path(inspect.getsourcefile(method))
        sources[name] = {"module": method.__module__, "file_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                         "start_line": inspect.getsourcelines(method)[1]}
    shape = (11, 19, 3)
    original = np.arange(np.prod(shape), dtype=np.uint8).reshape(shape)
    ok, encoded = cv2.imencode(".png", original)
    if not ok:
        raise ValueError("本地SDK解码校验样本无法编码")
    receiver = StreamingSocket.__new__(StreamingSocket)
    receiver._raw_socket = SimpleNamespace(recv=encoded.tobytes)
    decoded = receiver.recv()
    source = inspect.getsource(StreamingSocket.recv)
    capture_source = inspect.getsource(run_live)
    return {"metacar": version("metacar"), "opencv_loaded": cv2.__version__, "sources": sources,
            "sdk_decodes_color_buffer": "imdecode" in source and "IMREAD_COLOR" in source,
            "explicit_resize_in_sdk_receive": "resize(" in source,
            "project_saves_frame_array": ("image = frame.frame" in capture_source
                                          and "save_debug(out / name, image)" in capture_source
                                          and "imencode" in inspect.getsource(save_debug)),
            "local_no_socket_decode_shape": list(decoded.shape),
            "local_no_socket_decode_exact_png_pixels": bool(np.array_equal(original, decoded)),
            "boundary": "SDK接收编码图并以OpenCV BGR返回，项目保存解码数组。没有留存真实传输编码字节，不能依据PNG判断仿真器编码或上游重采样。"}


def ray(camera: dict, x: float, y: float) -> tuple[float, float]:
    fx, skew, cx, _, fy, cy, *_ = camera["intrinsic_matrix"]
    if fx <= 0 or fy <= 0 or skew or any(abs(v) > .001 for v in camera["orientation_deg"][:2]):
        raise ValueError("角度报告仅支持零斜切且无相对俯仰/横滚的公开相机")
    right, down = (x - cx) / fx, (y - cy) / fy
    yaw = math.degrees(math.atan2(right, 1.0))
    depression = math.degrees(math.atan2(down, math.hypot(1.0, right)))
    return yaw, depression


def camera_audit(camera: dict) -> dict:
    width, height = camera["image_size_px"]
    _, _, cx, _, _, cy, *_ = camera["intrinsic_matrix"]
    h0, _ = ray(camera, -.5, cy)
    h1, _ = ray(camera, width - .5, cy)
    _, v0 = ray(camera, cx, -.5)
    _, v1 = ray(camera, cx, height - .5)
    yaw = (camera["orientation_deg"][2] + 180) % 360 - 180
    return {**camera, "nominal_horizontal_fov_deg": round(h1-h0, 4),
            "nominal_vertical_fov_deg": round(v1-v0, 4),
            "nominal_body_clockwise_sector_unwrapped_deg": [round(yaw+h0, 4), round(yaw+h1, 4)]}


def region_distance(geo: dict, pose: dict, camera: dict) -> list[dict]:
    """Compare distances along the public ego heading to each planar region edge."""
    if str(camera["id"]) != "0":
        return []
    x, y, _ = pose["position"]
    yaw = -math.radians(pose["orientation_deg"][2])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    forward, left, _ = camera["position"]
    camera_xy = (x + forward*cosine - left*sine, y + forward*sine + left*cosine)
    distances = []
    for region in geo["regions"]:
        lengths = region["size_m"]
        if len(lengths) < 2 or min(lengths[:2]) <= 0:
            continue
        center = region["position"]
        shape = SimpleNamespace(ori_z=region["orientation_deg"][2], pos_x=center[0], pos_y=center[1],
                                length=lengths[0], width=lengths[1])
        ego = region_forward_clearance(x, y, yaw, shape)
        optics = region_forward_clearance(*camera_xy, yaw, shape)
        if ego is not None and optics is not None:
            distances.append({"public_region_id": region["id"], "region_type": region["type"],
                              "ego_axis_to_public_edge_m": round(ego, 3),
                              "front_optics_axis_to_public_edge_m": round(optics, 3)})
    return distances


def edge_audit(gray: np.ndarray, crop: list[int]) -> dict:
    x0, y0, x1, y1 = crop
    height, width = gray.shape
    if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height and x1-x0 >= 6):
        raise ValueError("边缘剖面范围必须在原图内并至少覆盖六列")
    profile = np.median(gray[y0:y1, x0:x1], axis=0)
    dark, light = float(np.median(profile[:2])), float(np.median(profile[-2:]))
    result = {"source_roi_xyxy": crop, "native_median_column_gray": profile.tolist(),
              "endpoint_contrast_gray_levels": round(light-dark, 3), "approx_10_90_edge_span_px": None}
    if light-dark >= 35 and np.ptp(profile[:2]) <= 12 and np.ptp(profile[-2:]) <= 12:
        monotone = np.maximum.accumulate(profile)
        pixels = np.arange(x0, x1)
        cross = np.interp([dark + .1*(light-dark), dark + .9*(light-dark)], monotone, pixels)
        result["approx_10_90_edge_span_px"] = round(float(cross[1]-cross[0]), 3)
    return result


def sample_audit(folder: Path, config: dict, geo: dict, summary: dict, ocr=None) -> dict:
    name = config["image"]
    frame = next(f for f in summary["images"] if f["file"] == name)
    camera = next(c for c in geo["cameras"] if str(c["id"]) == str(frame["camera"]))
    image, raw = read_image(folder / name)
    x0, y0, x1, y1 = config["roi_xyxy"]
    height, width = image.shape[:2]
    if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
        raise ValueError(f"ROI 超出源图 {name}")
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    roi = gray[y0:y1, x0:x1]
    top_left = ray(camera, x0, y0)
    bottom_right = ray(camera, x1-1, y1-1)
    center = ray(camera, (x0+x1-1)/2, (y0+y1-1)/2)
    pose = frame.get("ego_pose", geo["ego_initial_pose"])
    result = {"run": folder.name, "source_image_sha256": hashlib.sha256(raw).hexdigest(),
              "camera": str(camera["id"]), "sim_t": frame["sim_t"], "ego_pose": pose,
              "roi_native_wh_px": [x1-x0, y1-y0],
              "roi_touches_right_or_left_edge": x0 == 0 or x1 == width,
              "left_center_right_ray_yaw_from_optical_axis_deg": [round(v, 5) for v in
                                                                 (top_left[0], center[0], bottom_right[0])],
              "center_ray_depression_from_camera_plane_deg": round(center[1], 5),
              "roi_gray_p95_minus_p5": round(float(np.percentile(roi, 95)-np.percentile(roi, 5)), 3),
              "known_public_region_axis_distances": region_distance(geo, pose, camera)}
    if min(roi.shape) >= 12:
        result["native_gray_laplacian_variance"] = round(float(cv2.Laplacian(roi, cv2.CV_64F).var()), 3)
    if "edge_scan_xyxy" in config:
        result["edge_scan"] = edge_audit(gray, config["edge_scan_xyxy"])
    if ocr is not None and config.get("ocr", False):
        enlarged = cv2.resize(image[y0:y1, x0:x1], None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC)
        result["offline_ocr_4x_unmodified"] = [
            {"text": row["text"], "confidence": round(row["confidence"], 4)} for row in ocr.recognize(enlarged)]
    return result


def full_audit(config: dict, *, ocr=None) -> dict:
    runs = {}
    for name, relpath in config["runs"].items():
        folder = ROOT / relpath
        geo = load_json(folder / "navigation_inputs.json")
        summary = load_json(folder / "summary.json")
        dimensions = {str(c["id"]): c["image_size_px"] for c in geo["cameras"]}
        counts = Counter()
        mismatches = []
        for f in summary["images"]:
            camera = str(f["camera"])
            image, _ = read_image(folder / f["file"])
            h, w, channels = image.shape
            counts[camera] += 1
            if dimensions.get(camera) != [w, h] or channels != 3 or f["shape"] != [h, w, channels]:
                mismatches.append(f["file"])
        runs[name] = {"archive": folder.name, "sdk_cameras": [camera_audit(c) for c in geo["cameras"]],
                      "native_frame_counts": dict(counts), "native_shape_mismatches": mismatches,
                      "public_buildings": len(geo["buildings"]), "public_regions": len(geo["regions"]),
                      "sdk_route_points": geo["route_point_count"], "sdk_roads": geo["road_count"],
                      "known_parking_slot_geometry_count": len(geo["observed_parking_slots"]),
                      "planar_forward_visibility": review_ground_view(folder)}
    samples = []
    for sample in config["samples"]:
        folder = ROOT / config["runs"][sample["run"]]
        geo = load_json(folder / "navigation_inputs.json")
        summary = load_json(folder / "summary.json")
        samples.append({"input": sample, **sample_audit(folder, sample, geo, summary, ocr)})
    return {"replay_config": config, "sdk_decoder": audit_decode_chain(), "runs": runs, "samples": samples,
            "measurement_boundary": "像素角度为SDK针孔名义值。规则牌边缘剖面只是原生局部清晰度，不能外推到两像素车贴。边界平面距离不是目标距离；不以角度重叠认定跨视角同车或号码。"}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--ocr", action="store_true", help="用既有隔离环境对标注ROI运行离线OCR")
    args = parser.parse_args()
    manifest = load_json(args.manifest)
    ocr = None
    if args.ocr:
        from tools.run_vla import LocalOCR

        ocr = LocalOCR()
    data = full_audit(manifest.get("replay_config", manifest), ocr=ocr)
    args.output.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
