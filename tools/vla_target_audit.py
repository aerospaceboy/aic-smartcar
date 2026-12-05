"""Audit archived OCR targets and illustrative straight-line risks offline."""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import unicodedata
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.parking_plan import GeometricPlanner, PathSegment, Slot, VehicleFootprint
from aic.vla_observe import inspect_corridor

SLOT_CODE = r"(?:[A-Z]{1,3}-?)?\d+(?:-\d+)?"
SLOT_TYPE = r"(?:停车位|车位|泊位)"
SLOT_NUMBERS = (
    re.compile(rf"(?P<number>{SLOT_CODE})号(?:的)?(?:空闲|空余|空)?{SLOT_TYPE}", re.I),
    re.compile(rf"{SLOT_TYPE}(?:编号|号码|号)[:：]?(?P<number>{SLOT_CODE})", re.I),
)
FREE_SLOT = re.compile(rf"(?:任意|任一|空闲|空余|空的|空|可用)(?:的)?{SLOT_TYPE}")
ENTRANCE = re.compile(r"(?P<unit>[\d一二三四五六七八九十]+单元)?(?P<door>门口|入口|大门)")


def compact(text: str) -> str:
    return re.sub(r"\s+", "", unicodedata.normalize("NFKC", text))


def match_target(output: dict, buildings: list[dict]) -> dict:
    location = compact(output.get("LocationText", ""))
    text = compact(output.get("OcrText", ""))
    number = next((match for source in (location, text) for pattern in SLOT_NUMBERS
                   if (match := pattern.search(source))), None)
    if number:
        return {"kind": "numbered_slot", "location": location, "printed_number": number["number"].upper(),
                "pose_verified": False, "reason": "需将可见车位编号与实际车位轮廓关联"}

    entrance = ENTRANCE.search(location)
    if entrance:
        matches = {str(b["id"]): b for b in buildings if b["display_name"]
                   and location.startswith(compact(b["display_name"]))}
        return {"kind": "building_entrance", "location": location, "unit": entrance["unit"],
                "door": entrance["door"], "entrance_pose_verified": False,
                "matched_building": next(iter(matches.values())) if len(matches) == 1 else None,
                "matching_building_ids": sorted(matches),
                "reason": "建筑名匹配只定位楼栋，单元/入口落点与车辆停靠范围需单独确认"}

    if FREE_SLOT.search(location) or FREE_SLOT.search(text):
        return {"kind": "any_empty_slot", "location": location, "pose_verified": False,
                "reason": "需从可见车位轮廓和占用证据确认可选空位"}
    return {"kind": "unresolved", "location": location, "pose_verified": False}


def envelope_interval(start, end, center, size, yaw_deg: float) -> tuple[float, float] | None:
    """Intersect a finite line segment with a hypothesized planar rectangle."""
    yaw = -math.radians(yaw_deg)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    x, y = start[0] - center[0], start[1] - center[1]
    dx, dy = end[0] - start[0], end[1] - start[1]
    origin = (cosine * x + sine * y, -sine * x + cosine * y)
    delta = (cosine * dx + sine * dy, -sine * dx + cosine * dy)
    near, far = 0.0, 1.0
    for position, direction, extent in zip(origin, delta, size):
        half = extent / 2
        if abs(direction) < 1e-9:
            if abs(position) > half:
                return None
        else:
            a, b = sorted(((-half - position) / direction, (half - position) / direction))
            near, far = max(near, a), min(far, b)
        if near > far:
            return None
    return near, far


def building_risks(start, target: dict, buildings: list[dict]) -> dict:
    end = target["position"][:2]
    total = math.dist(start, end)
    findings = []
    for building_id, b in {b["id"]: b for b in buildings}.items():
        length, width, height = b["size_m"]
        yaw = b["orientation_deg"][2]
        hypotheses = {
            "size_length_width__yaw_z": ((length, width), yaw),
            "size_length_height__yaw_z": ((length, height), yaw),
            "size_length_width__yaw_z_plus_90": ((length, width), yaw + 90),
            "size_length_height__yaw_z_plus_90": ((length, height), yaw + 90),
        }
        overlaps = {}
        for name, (size, angle) in hypotheses.items():
            if all(math.isfinite(a) and a > 0 for a in size):
                interval = envelope_interval(start, end, b["position"], size, angle)
                if interval:
                    overlaps[name] = [round(distance * total, 2) for distance in interval]
        if overlaps:
            findings.append({"id": building_id, "name": b["display_name"], "is_target": building_id == target["id"],
                             "sdk_orientation_deg": b["orientation_deg"], "sdk_size_m": b["size_m"],
                             "intersections_distance_from_ego_m": overlaps})
    findings.sort(key=lambda b: min(pair[0] for pair in b["intersections_distance_from_ego_m"].values()))
    return {"ego_xy_m": start, "building_center_xy_m": end, "length_m": round(total, 2), "findings": findings,
            "assumption": "SDK 报告的三维姿态和尺寸不能唯一确定地面包络。长度×宽度和长度×高度、两个平面朝向为风险假设。",
            "safety_limit": "该线终点为建筑体中心，仅检查示意风险。矩形未相交不代表途中可通行。"}


def sweep_rejections(start, finish, buildings: list[dict]) -> list[dict]:
    """Check a body hypothetically aligned with a line, under four footprint interpretations."""
    heading = math.atan2(finish[1] - start[1], finish[0] - start[0])
    segment = PathSegment("D", math.inf, math.dist(start, finish), (*start, heading), (*finish, heading), 0.0)
    planner, body = GeometricPlanner(), VehicleFootprint()
    issues = []
    for b in {b["id"]: b for b in buildings}.values():
        width_options = {"width": b["size_m"][1], "height": b["size_m"][2]}
        rejected = {}
        for name, width in width_options.items():
            for turn in (0, 90):
                yaw = -math.radians(b["orientation_deg"][2] + turn)
                rectangle = VehicleFootprint(b["size_m"][0], width).corners(*b["position"][:2], yaw)
                ok, detail = planner.path_collision_free([segment], [rectangle], body)
                if not ok:
                    rejected[f"length_by_{name}_yaw_plus_{turn}deg"] = detail
        if rejected:
            issues.append({"building_id": b["id"], "building_name": b["display_name"], "rejected": rejected})
    return issues


def probe_public_slots(geometry: dict, ego: dict) -> dict:
    start = ego["position"][:2]
    yaw = -math.radians(ego["orientation_deg"][2])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    four_m_ahead = start[0] + 4 * cosine, start[1] + 4 * sine
    front = next((c for c in geometry.get("cameras", []) if str(c["id"]) == "0"), None)
    slots = []
    for value in geometry["observed_parking_slots"]:
        aim = value["position"][:2]
        aim_yaw = math.atan2(aim[1] - start[1], aim[0] - start[0])
        slot = {"sdk_observation_id": value["id"], "unverified_center_xy_m": aim,
                "distance_m": round(math.dist(start, aim), 2), "visual_occupancy_verified": False,
                "heading_error_deg": round(abs(math.degrees(math.atan2(math.sin(aim_yaw - yaw), math.cos(aim_yaw - yaw)))), 2),
                "illustrative_aligned_line_body_sweep_rejections": sweep_rejections(start, aim, geometry["buildings"])}
        if front is not None and max(map(abs, front["orientation_deg"])) <= 0.05:
            fx, _, cx, _, fy, cy, *_ = front["intrinsic_matrix"]
            cam_x, cam_y, cam_z = front["position"]
            x, y, z = value["position"]
            rect = Slot(x, y, -math.radians(value["orientation_deg"][2]), *value["size_m"][:2])
            corners = []
            for mx, my in rect.slot_corners():
                dx, dy = mx - start[0], my - start[1]
                depth = cosine * dx + sine * dy - cam_x
                left = -sine * dx + cosine * dy - cam_y
                if depth > 0:
                    height = ego["position"][2] + cam_z - z
                    corners.append([round(cx - fx * left / depth, 2), round(cy + fy * height / depth, 2)])
            if len(corners) == 4:
                slot["camera0_nominal_corners_px"] = corners
                slot["camera0_nominal_vertical_span_px"] = round(max(c[1] for c in corners) - min(c[1] for c in corners), 2)
        slots.append(slot)
    return {"body_model_size_m": [VehicleFootprint().length, VehicleFootprint().width],
            "geometry_only": True, "autonomous_route_authorized": False,
            "forward_4m_known_building_sweep_rejections": sweep_rejections(start, four_m_ahead, geometry["buildings"]),
            "slot_candidates_unmatched": slots,
            "limits": "矩形取 SDK 尺寸与朝向假设，投影取零仰角针孔与车位平面。未建图区域、车身前盲带、可见边线和空位均不能由几何推断。"}


def audit(run: Path) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    geometry = json.loads((run / "navigation_inputs.json").read_text(encoding="utf-8"))
    front = {frame["file"]: frame for frame in summary["images"] if str(frame["camera"]) == "0"}
    observations = []
    locations = set()
    for result in summary["outputs"]:
        output = result["extension"].get("TextInfo")
        frame = front.get(result["image"])
        if not output or frame is None:
            continue
        target = match_target(output, geometry["buildings"])
        identity = target["kind"], target["location"], target.get("printed_number")
        if identity in locations:
            continue
        locations.add(identity)
        image = cv2.imdecode(np.frombuffer((run / frame["file"]).read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"无法读取归档图像 {run / frame['file']}")
        h, w = image.shape[:2]
        pavement = inspect_corridor(image)
        local = {"image": frame["file"], "camera": frame["camera"], "sim_t": frame["sim_t"],
                 "near_field_pixel_xyxy": [round(w * 0.35), round(h * 0.595), round(w * 0.65), round(h * 0.86)],
                 "pavement_fraction": pavement["pavement_fraction"],
                 "largest_non_pavement_fraction": pavement["other_max_area_fraction"],
                 "pavement_appearance_only": pavement["clear"], "board_pixel_xywh": pavement["board_px"],
                 "through_corridor_verified": False, "physical_width_verified": False,
                 "note": "仅记录相机中央低处可见铺装外观；楼群间缝、远侧遮挡和目标门前均未验证可通行。"}
        item = {"source_ocr": output, "target": target, "local_visual_evidence": local}
        if matched := target.get("matched_building"):
            origin = frame.get("ego_pose") or geometry["ego_initial_pose"]
            item["straight_to_building_center_risk"] = building_risks(origin["position"][:2], matched, geometry["buildings"])
        if target["kind"] in {"any_empty_slot", "numbered_slot"}:
            origin = frame.get("ego_pose") or geometry["ego_initial_pose"]
            item["short_route_geometry_probe"] = probe_public_slots(geometry, origin)
        observations.append(item)

    evidence = {"scene": summary["scene"], "observation_only": True,
                "route_point_count": geometry["route_point_count"], "road_count": geometry["road_count"],
                "published_parking_slot_ids_unmatched": sorted({slot["id"] for slot in geometry["observed_parking_slots"]}),
                "published_parking_slot_limit": "内部 SDK 观测 ID 与印刷编号、当前空闲状态均未经图像配对。",
                "observations": observations}
    output = run / "target_path_audit.json"
    output.write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    for run in parser.parse_args().runs:
        print(audit(run))


if __name__ == "__main__":
    main()
