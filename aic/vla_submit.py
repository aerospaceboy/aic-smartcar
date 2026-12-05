"""Transport guard for a single text report from consistent camera observations."""

from __future__ import annotations

import unicodedata
from dataclasses import dataclass, field

from metacar import VLAExtensionOutput, VehicleControl


@dataclass
class TextSubmission:
    """Require two stable frames and attempt at most one SDK result write per run."""

    selected: VLAExtensionOutput | None = None
    frames: list[dict] = field(default_factory=list)
    signature: tuple[str, ...] | None = None
    attempted: bool = False
    written: bool = False
    submitted_at: dict | None = None

    def discard_pending(self) -> None:
        if not self.attempted:
            self.selected = None
            self.frames.clear()
            self.signature = None

    def observe(self, extension: VLAExtensionOutput, image: str, sim_t: float) -> None:
        if self.attempted or self.selected is not None or extension.text_info is None:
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
        self.frames.append({"image": image, "sim_t": sim_t})
        if len(self.frames) >= 2:
            self.selected = extension

    def send(self, api, control: VehicleControl, sim_t: float, wall_s: float) -> None:
        extension = self.selected if not self.attempted else None
        if extension is not None:
            # A failed socket write may have delivered some bytes. Do not retry this result.
            self.attempted = True
            self.submitted_at = {"sim_t": sim_t, "wall_s": round(wall_s, 3)}
        api.set_vehicle_control(control, vla_extension=extension)
        if extension is not None:
            self.written = True

    def evidence(self) -> dict:
        return {"policy": "two_consistent_frames_once",
                "matching_frames": self.frames, "candidate_ready": self.selected is not None,
                "attempted": self.attempted, "written_to_sdk_socket": self.written,
                "attempt_at": self.submitted_at, "platform_ack_observed": False}
