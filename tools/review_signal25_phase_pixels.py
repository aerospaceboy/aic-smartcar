"""Compare the full SDK image across repeated stationary phase changes."""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic.signal25_phase_capture import CAPTURE_SPAN_S


def _rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def _light(row, road):
    matching = [light for group in row["traffic_light_groups"] for light in group["traffic_lights"]
                if light["road_id"] == road]
    return matching[0] if len(matching) == 1 else None


def _read(path):
    return cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)


def _aligned(frames, reference):
    gray = lambda image: cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    anchor = gray(reference)
    window = cv2.createHanningWindow((anchor.shape[1], anchor.shape[0]), cv2.CV_32F)
    images, diagnostics = [], []
    for image in frames:
        if image is None or image.shape != reference.shape:
            continue
        (dx, dy), response = cv2.phaseCorrelate(anchor.copy(), gray(image), window)
        if not all(map(math.isfinite, (dx, dy, response))) or abs(dx) > 4 or abs(dy) > 4 or response < 0.25:
            continue
        aligned = cv2.warpAffine(image, np.float32([[1, 0, -dx], [0, 1, -dy]]),
                                 (image.shape[1], image.shape[0]), borderMode=cv2.BORDER_REPLICATE)
        images.append(aligned)
        diagnostics.append([dx, dy, response])
    return np.median(images, axis=0) if images else None, diagnostics


def _channel_excess(frame, channel):
    other = [i for i in range(3) if i != channel]
    return frame[:, :, channel] - np.maximum(frame[:, :, other[0]], frame[:, :, other[1]])


def _peak(cycles, minimum):
    if not cycles:
        return None
    changes = np.stack([entry[0] for entry in cycles])
    values = np.stack([entry[1] for entry in cycles])
    support = np.sum((changes >= minimum) & (values >= minimum), axis=0)
    median = np.median(changes, axis=0)
    # Warped borders have no common support and are unsuitable for comparison.
    support[:5], support[-5:], support[:, :5], support[:, -5:] = 0, 0, 0, 0
    best = int(support.max())
    eligible = np.where(support == best, median, -np.inf) if best else median
    y, x = np.unravel_index(np.argmax(eligible), median.shape)
    required = max(2, math.ceil(len(cycles) * 0.7))
    matched = int(np.count_nonzero(support >= required))
    return {"peak_xy_px": [int(x), int(y)], "repeat_support": best, "median_chroma_change": float(median[y, x]),
            "pixels_with_repeat_support": matched}


def _bearing_pixel(row, camera, light):
    orient = camera["orientation"]
    if abs(orient["ori_x"]) > 0.1 or abs(orient["ori_y"]) > 0.1 or len(camera["intrinsic_matrix"]) != 9:
        return None
    yaw = row["ego_yaw_rad"]
    dx, dy = camera["position"]["x"], camera["position"]["y"]
    x = row["ego_xy"][0] + dx * math.cos(yaw) - dy * math.sin(yaw)
    y = row["ego_xy"][1] + dx * math.sin(yaw) + dy * math.cos(yaw)
    azimuth = yaw - math.radians(orient["ori_z"])
    rx, ry = light["position"]["x"] - x, light["position"]["y"] - y
    forward = rx * math.cos(azimuth) + ry * math.sin(azimuth)
    lateral = -rx * math.sin(azimuth) + ry * math.cos(azimuth)
    fx, _, cx = camera["intrinsic_matrix"][:3]
    return cx - fx * lateral / forward if forward > 0 else None


def review(run, road, minimum=6.0):
    directory = run / "signal25_diagnostics" / "phase_capture"
    sdk = {row["frame_id"]: row for row in _rows(directory / "frames.jsonl")}
    metadata = _rows(directory / "images.jsonl")
    events = [event for event in _rows(directory / "transitions.jsonl") if event["image_burst_requested"]]
    cameras = {}
    for camera_id in sorted({image["camera_id"] for image in metadata}):
        images = {image["frame_id"]: image for image in metadata if image["camera_id"] == camera_id}
        red, green, pair_info = [], [], []
        reference = None
        for event in events:
            f = event["frame_id"]
            after, before = _light(sdk[f], road), _light(sdk[f - 1], road)
            if (not after or not before or after["id"] != before["id"]
                    or {after["straight_state"], before["straight_state"]} != {1, 2}):
                continue
            phase_images = {1: [], 2: []}
            for index, photo in images.items():
                if abs(photo["sim_t"] - event["sim_t"]) > CAPTURE_SPAN_S or min(photo["shape"][:2]) < 64:
                    continue
                row = sdk[index]
                light = _light(row, road)
                if not light or light["straight_state"] not in phase_images or not row["stationary_in_stop_window"]:
                    continue
                image = _read(directory / images[index]["file"])
                if image is not None:
                    phase_images[light["straight_state"]].append(image)
            if any(not values for values in phase_images.values()):
                continue
            reference = reference if reference is not None else phase_images[1][0]
            red_img, red_alignment = _aligned(phase_images[1], reference)
            green_img, green_alignment = _aligned(phase_images[2], reference)
            if not red_alignment or not green_alignment:
                continue
            red_on, green_on = _channel_excess(red_img, 2), _channel_excess(green_img, 1)
            red.append((red_on - _channel_excess(green_img, 2), red_on))
            green.append((green_on - _channel_excess(red_img, 1), green_on))
            camera = next((item for item in sdk[f]["camera_metadata"] if item["id"] == camera_id), None)
            pair_info.append({"sim_t": event["sim_t"], "transition": [before["straight_state"], after["straight_state"]],
                              "pair_frames": [len(red_alignment), len(green_alignment)],
                              "worst_xy_registration_shift_px": max(math.hypot(x, y) for x, y, _ in red_alignment + green_alignment),
                              "image_shape": list(reference.shape), "ego_xy_yaw": [*sdk[f]["ego_xy"], sdk[f]["ego_yaw_rad"]],
                              "camera": camera, "sdk_light_base_u_px": _bearing_pixel(sdk[f], camera, after) if camera else None})
        resolutions = Counter("x".join(str(n) for n in photo["shape"][:2]) for photo in images.values())
        cameras[camera_id] = {"archived_resolutions_hw": resolutions, "aligned_transitions": pair_info,
                              "red": _peak(red, minimum), "green": _peak(green, minimum)}
    return {"run": run.name, "candidate_signal_road": road, "min_sensor_chroma_delta_8bit": minimum, "cameras": cameras,
            "association_scope": "All-pixel evidence from SDK-paired decoded images. Base-bearing projection uses the published "
            "camera mount and signal position; it does not predict the cantilever lamp-head pixel or verify orientation.",
            "authorizes_release": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--road", required=True, help="Road identifier of the signal candidate under review")
    parser.add_argument("--min-chroma", type=float, default=6.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = json.dumps(review(args.run, args.road, args.min_chroma), ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.write_text(result, encoding="utf-8")
    else:
        print(result, end="")
