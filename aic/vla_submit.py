"""Transport guard for a single text report from consistent camera observations."""

from __future__ import annotations

import unicodedata
from dataclasses import dataclass, field

import cv2
import numpy as np
from metacar import VLAExtensionOutput, VehicleControl


def assess_ocr_frame(image: np.ndarray, detections: list[dict]) -> dict:
    """Qualify the lines in a real frame without filling gaps in OCR text."""
    height, width = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    lines = []
    for detection in detections:
        if not detection["text"].strip():
            continue
        score = float(detection["confidence"])
        box = np.asarray(detection["box"], np.float32)
        score_finite = np.isfinite(score)
        line = {"confidence": round(score, 3) if score_finite else None, "line_height_px": None, "contrast": None,
                "edge_variance": None, "reasons": []}
        reasons = line["reasons"]
        if not score_finite or score < 0.85:
            reasons.append("low_ocr_confidence")
        if box.shape != (4, 2) or not np.isfinite(box).all():
            reasons.append("invalid_box")
        else:
            x, y, w, h = cv2.boundingRect(box)
            line_height = float(min(np.linalg.norm(box[0] - box[3]), np.linalg.norm(box[1] - box[2])))
            line["line_height_px"] = round(line_height, 2)
            if line_height < 12:
                reasons.append("small_text")
            if x < 2 or y < 2 or x + w > width - 2 or y + h > height - 2:
                reasons.append("clipped_text")
            elif w > 0 and h > 0:
                crop = gray[y:y + h, x:x + w]
                p5, p95 = np.percentile(crop, (5, 95))
                contrast = float(p95 - p5)
                edges = float(cv2.Laplacian(crop, cv2.CV_64F).var())
                line.update(contrast=round(contrast, 2), edge_variance=round(edges, 2))
                if contrast < 35 or edges < 120:
                    reasons.append("low_local_detail")
        lines.append(line)
    return {"accepted": bool(lines) and all(not line["reasons"] for line in lines),
            "lines": lines}


@dataclass
class TextSubmission:
    """Require two stable frames and attempt at most one SDK result write per run."""

    selected: VLAExtensionOutput | None = None
    frames: list[dict] = field(default_factory=list)
    signature: tuple[str, ...] | None = None
    attempted: bool = False
    written: bool = False
    submitted_at: dict | None = None
    write_error_type: str | None = None
    quality_rejections: int = 0

    def discard_pending(self) -> None:
        if not self.attempted:
            self.selected = None
            self.frames.clear()
            self.signature = None

    def observe(self, extension: VLAExtensionOutput, image: str, sim_t: float, quality: dict) -> None:
        if self.attempted or self.selected is not None or extension.text_info is None:
            return
        if not quality["accepted"]:
            self.quality_rejections += 1
            return
        text = extension.text_info
        fields = (text.ocr_text, text.time_phrase, text.location_phrase, text.action_phrase)
        key = tuple("".join(unicodedata.normalize("NFKC", item).split()) for item in fields)
        if not all(key):
            return
        if self.signature != key:
            self.frames.clear()
            self.signature = key
        if self.frames and (sim_t - self.frames[-1]["sim_t"] < 0.3 or image == self.frames[-1]["image"]):
            return
        self.frames.append({"image": image, "sim_t": sim_t, "quality": quality})
        if len(self.frames) >= 2:
            self.selected = extension

    def send(self, api, control: VehicleControl, sim_t: float, wall_s: float, *, allow_extension: bool = True) -> None:
        extension = self.selected if allow_extension and not self.attempted else None
        if extension is not None:
            # A failed socket write may have delivered some bytes. Do not retry this result.
            self.attempted = True
            self.submitted_at = {"sim_t": sim_t, "wall_s": round(wall_s, 3)}
        try:
            api.set_vehicle_control(control, vla_extension=extension)
        except (OSError, RuntimeError, ValueError) as exc:
            if extension is not None:
                self.write_error_type = type(exc).__name__
            raise
        if extension is not None:
            self.written = True

    def evidence(self) -> dict:
        if self.written:
            transport = "socket_write_returned"
        elif self.attempted:
            transport = "attempted_delivery_unconfirmed"
        elif self.selected is not None:
            transport = "candidate_not_attempted"
        else:
            transport = "no_qualified_candidate"
        return {"policy": "two_qualified_consistent_frames_once",
                "matching_frames": self.frames, "candidate_ready": self.selected is not None,
                "attempted": self.attempted, "written_to_sdk_socket": self.written,
                "transport_state": transport, "write_error_type": self.write_error_type,
                "attempt_at": self.submitted_at, "platform_ack_observed": False,
                "quality_rejected_candidates": self.quality_rejections}
