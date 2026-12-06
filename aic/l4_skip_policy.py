"""AI-designed task selection for isolated L4 research and training."""

import math
from enum import StrEnum
from typing import Literal


class Refusal(StrEnum):
    SIGNAL_UNVERIFIED = "signal_unverified_after_observation"
    OVERTAKE_UNBOUND = "overtake_checkpoint_lane_unverified"
    ROUTE_UNVERIFIED = "route_sweep_or_controller_unverified"
    EXCEEDS_TIME = "route_exceeds_time_at_allowed_speed"
    STALLED = "stalled_after_bounded_attempt"
    PARKING_FAILED = "parking_attempt_failed"


ElementIdentity = tuple[str, tuple[float, float]]
MINIMUM_REQUEST_MARGIN_S = 4.0


def decide_skip(
    *,
    current: ElementIdentity,
    successor: ElementIdentity | None,
    refusal_reason: Refusal,
    used_s: float,
    limit_s: float,
    parked_confirmed: bool,
    next_route_verified: bool,
    is_final: bool,
) -> Literal["hold", "skip_current"]:
    """Decide from verified refusal evidence and the live SDK time budget."""
    if (not parked_confirmed or not math.isfinite(limit_s) or not math.isfinite(used_s)
            or used_s < 0 or limit_s - used_s <= MINIMUM_REQUEST_MARGIN_S):
        return "hold"
    if not current[0] or not all(map(math.isfinite, current[1])):
        return "hold"
    if is_final:
        if successor is None and refusal_reason == Refusal.PARKING_FAILED:
            return "skip_current"
        return "hold"
    if (successor is None or successor == current or not next_route_verified
            or not successor[0] or not all(map(math.isfinite, successor[1]))):
        return "hold"
    if refusal_reason in (Refusal.SIGNAL_UNVERIFIED, Refusal.OVERTAKE_UNBOUND,
                          Refusal.ROUTE_UNVERIFIED, Refusal.EXCEEDS_TIME, Refusal.STALLED):
        return "skip_current"
    return "hold"
