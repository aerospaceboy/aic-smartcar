"""Compare native pixels from one published camera at a fixed recorded ego pose."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def audit_roi(run: Path, camera: str, crop: tuple[int, int, int, int],
              start: float, end: float, *, ocr=None) -> dict:
    summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    frames = [f for f in summary["images"] if str(f["camera"]) == camera and start <= f["sim_t"] <= end]
    if len(frames) < 2 or any("ego_pose" not in f for f in frames):
        raise ValueError("需要至少两帧同路相机及相应公开位姿")
    pose = frames[0]["ego_pose"]
    if any(f["ego_pose"] != pose for f in frames):
        raise ValueError("所选帧公开位姿不同，不能直接比较静止像素")
    x0, y0, x1, y1 = crop
    if not (0 <= x0 < x1 and 0 <= y0 < y1):
        raise ValueError("像素裁剪范围无效")

    patches = []
    records = []
    for frame in frames:
        source = (run / frame["file"]).read_bytes()
        image = cv2.imdecode(np.frombuffer(source, np.uint8), cv2.IMREAD_COLOR)
        if image is None or x1 > image.shape[1] or y1 > image.shape[0]:
            raise ValueError(f"原图无法读取或尺寸不包含裁剪框 {frame['file']}")
        patch = image[y0:y1, x0:x1].copy()
        yellow = cv2.inRange(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV), (12, 75, 90), (42, 255, 255))
        _, _, boxes, _ = cv2.connectedComponentsWithStats(yellow)
        largest = max(boxes[1:], key=lambda row: row[cv2.CC_STAT_AREA], default=None)
        component = None
        if largest is not None and largest[cv2.CC_STAT_AREA] >= 4:
            x, y, w, h, area = (int(v) for v in largest)
            component = {"xywh_px": [x0 + x, y0 + y, w, h], "area_px": area}
        patches.append(patch)
        records.append({"image": frame["file"], "sim_t": frame["sim_t"],
                        "sha256": hashlib.sha256(source).hexdigest(), "largest_yellow_component": component})

    pixels = np.stack(patches)
    gray = np.stack([cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY) for patch in patches])
    span = np.ptp(gray, axis=0)
    median = np.median(gray, axis=0)
    result = {
        "run": run.name, "camera": camera, "crop_xyxy_px": list(crop), "recorded_fixed_pose": pose,
        "frame_count": len(frames), "distinct_native_patches": len({patch.tobytes() for patch in patches}),
        "mean_abs_gray_difference_to_temporal_median": round(float(np.mean(np.abs(gray - median))), 3),
        "gray_span_p95": round(float(np.percentile(span, 95)), 3),
        "fraction_pixels_with_gray_span_over_8": round(float(np.mean(span > 8)), 4),
        "frames": records,
        "interpretation": "同一公开位姿的原始像素对照；黄区仅测可见色块，不确认类别、车辆关联或贴纸编号。",
    }
    if ocr is not None:
        views = {"first": pixels[0], "last": pixels[-1], "median": np.median(pixels, axis=0).astype(np.uint8)}
        result["offline_ocr_4x"] = {
            key: [{"text": row["text"], "confidence": round(row["confidence"], 3)}
                  for row in ocr.recognize(cv2.resize(view, None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC))]
            for key, view in views.items()
        }
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--camera", required=True)
    parser.add_argument("--crop", type=int, nargs=4, required=True, metavar=("X0", "Y0", "X1", "Y1"))
    parser.add_argument("--start", type=float, required=True)
    parser.add_argument("--end", type=float, required=True)
    parser.add_argument("--ocr", action="store_true", help="使用现有隔离环境的本地OCR")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    ocr = None
    if args.ocr:
        from tools.run_vla import LocalOCR

        ocr = LocalOCR()
    result = audit_roi(args.run, args.camera, tuple(args.crop), args.start, args.end, ocr=ocr)
    rendered = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.output is None:
        print(rendered, end="")
    else:
        args.output.write_text(rendered, encoding="utf-8")


if __name__ == "__main__":
    main()
