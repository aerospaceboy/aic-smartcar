"""Inspect visible signs in saved VLA camera frames without starting a simulator."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic.vla import save_debug, yellow_board_candidates
from tools.run_vla import LocalOCR, save_json


def inspect(run: Path, max_frames: int) -> Path:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    ocr = LocalOCR()
    camera_frames_used: dict[str, int] = {}
    results = []
    frames = summary["images"]
    if summary.get("board_approach") or summary.get("parking_approach"):
        frames = sorted(frames, key=lambda frame: frame["sim_t"], reverse=True)
    for frame in frames:
        camera = str(frame["camera"])
        if frame["sim_t"] < 0.4 or camera_frames_used.get(camera, 0) >= max_frames:
            continue
        camera_frames_used[camera] = camera_frames_used.get(camera, 0) + 1
        path = run / frame["file"]
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"无法读取证据图像 {path}")
        result = {"image": path.name, "camera": camera, "sim_t": frame["sim_t"],
                  "full_image_ocr": ocr.recognize(image), "board_candidates": []}
        for index, (x, y, width, height) in enumerate(yellow_board_candidates(image)):
            roi = image[y:y + height, x:x + width]
            crop = cv2.resize(roi, None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC)
            name = f"{path.stem}_board_{index}.png"
            save_debug(run / "inspection" / name, crop)
            result["board_candidates"].append({"xywh_px": [x, y, width, height], "crop": name,
                                                "scale": 4, "crop_ocr": ocr.recognize(crop)})
        results.append(result)

    output = run / "inspection" / "visual_ocr.json"
    output.parent.mkdir(exist_ok=True)
    save_json(output, {"source": "saved MetaCar SDK RGB camera frames", "scene": summary["scene"],
                       "observation_only": True, "frames": results})
    print(f"VLA 图像复核：{len(results)} 帧，识别候选板 {sum(len(r['board_candidates']) for r in results)}，{output}")
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="tools/run_vla.py 生成的运行目录")
    parser.add_argument("--frames-per-camera", type=int, default=2)
    args = parser.parse_args()
    if args.frames_per_camera < 1:
        parser.error("--frames-per-camera 必须为正数")
    inspect(args.run, args.frames_per_camera)


if __name__ == "__main__":
    main()
