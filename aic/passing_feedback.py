"""Pedal echo and frame-age checks used by the verified overtaking controllers."""
from __future__ import annotations

import math
from collections import deque

from metacar import GearMode

FRESH_FRAME_BACKLOG_S = .09
MAX_TELEMETRY_DT_S = .16


class RollingFreshness:
    """Confirm fresh forward motion before releasing a communications-only stop."""

    def __init__(self):
        self.first = self.last = None
        self.count = 0

    def ready(self, st, car, age, now):
        release_time = .08 + car.brake / .50
        estimated_rolling_speed = st.v + min(0., st.a) * release_time
        if (age > FRESH_FRAME_BACKLOG_S or car.gear != GearMode.DRIVE or st.v < .65
                or estimated_rolling_speed < .65
                or not 0 <= car.throttle <= .002 or car.brake < .02):
            self.first = self.last = None
            self.count = 0
            return False
        sample = now, st.sim_t, st.s, (st.x, st.y), st.v
        if self.last is not None:
            wall, sim, station, xy, speed = self.last
            dt = st.sim_t - sim
            continuous = (0 < now - wall <= .12 and 0 < dt <= .12 and st.s >= station - .025
                          and math.dist(sample[3], xy) <= max(st.v, speed) * dt + .10)
        else:
            continuous = False
        if not continuous:
            self.first = sample
            self.count = 0
        self.last = sample
        self.count += 1
        return self.count >= 5 and now - self.first[0] >= .20 and st.sim_t - self.first[1] >= .20


class FrameBacklog:
    """Estimate queued SDK time relative to the freshest frame in this run."""

    def __init__(self):
        self.best_offset = math.inf

    def observe(self, sim_t, received_at):
        offset = received_at - sim_t
        if not math.isfinite(offset):
            return math.inf
        self.best_offset = min(self.best_offset, offset)
        return offset - self.best_offset

    def bound_with_fresh_feedback(self, sim_t, sent_at):
        # The matching report can have been generated no earlier than the
        # command. Use the full wall-time exchange as its age upper bound.
        self.best_offset = sent_at - sim_t

    def advance_drift_floor(self, sim_t, sent_at):
        # Monotonic upward drift anchor: never lowers best_offset (so fresh frames
        # never gain an artificial positive age bias), while advancing past slow
        # sim_t clock drift when causal echo proves T_gen >= sent_at.
        candidate = sent_at - sim_t
        if not math.isfinite(self.best_offset) or candidate > self.best_offset:
            self.best_offset = candidate


class ContinuousEchoFreshness:
    """Causality-based clock drift anchor from unique echoed step changes in throttle or brake.

    Hardened against repeated/oscillating pedal values, genuine telemetry backlog,
    clock rollback, disconnects, and platform relocations:
    - Requires the newly commanded pedal to differ by >=0.024 from ALL commanded and
      echoed values observed in the preceding 0.45 s history window.
    - Only confirms when wall-time round-trip is within (0, 80 ms] and sim_t advances
      monotonically within (0, 100 ms].
    - Paired with FrameBacklog.advance_drift_floor (monotonic upward bound T_gen >= sent_at),
      which mathematically can never mask genuine telemetry backlog.
    """

    def __init__(self):
        self.history = deque(maxlen=24)  # (wall_t, cmd_thr, cmd_brk, echo_thr, echo_brk)
        self.pending_thr = None
        self.pending_brk = None
        self.last_pose = None

    def reset(self) -> None:
        self.history.clear()
        self.pending_thr = None
        self.pending_brk = None
        self.last_pose = None

    def record(self, control, car, sim_t: float, sent_at: float) -> None:
        from metacar import GearMode

        if not (math.isfinite(sim_t) and math.isfinite(sent_at)):
            self.reset()
            return
        if control.gear != GearMode.DRIVE or car.gear != GearMode.DRIVE:
            self.pending_thr = None
            self.pending_brk = None
            return
        thr = float(control.throttle)
        brk = float(control.brake)
        echo_thr = float(car.throttle)
        echo_brk = float(car.brake)
        recent = [h for h in self.history if 0.0 <= sent_at - h[0] <= 0.45]
        if all(abs(thr - h[1]) >= 0.024 and abs(thr - h[3]) >= 0.024 for h in recent) and abs(thr - echo_thr) >= 0.024:
            self.pending_thr = (sim_t, sent_at, thr)
        if all(abs(brk - h[2]) >= 0.024 and abs(brk - h[4]) >= 0.024 for h in recent) and abs(brk - echo_brk) >= 0.024:
            self.pending_brk = (sim_t, sent_at, brk)
        self.history.append((sent_at, thr, brk, echo_thr, echo_brk))

    def confirmed_send_time(self, car, sim_t: float, now: float, st=None) -> float | None:
        from metacar import GearMode

        if not (math.isfinite(sim_t) and math.isfinite(now)):
            self.reset()
            return None
        if st is not None:
            if not all(map(math.isfinite, (st.x, st.y, st.v))):
                self.reset()
                return None
            if self.last_pose is not None:
                prev_sim, px, py = self.last_pose
                dt = sim_t - prev_sim
                if dt <= 0.0 or dt > MAX_TELEMETRY_DT_S or math.hypot(st.x - px, st.y - py) > max(0.85, abs(st.v) * dt + 0.45):
                    self.reset()
                    self.last_pose = (sim_t, st.x, st.y)
                    return None
            self.last_pose = (sim_t, st.x, st.y)

        best = None
        if self.pending_thr is not None:
            p_sim, sent_at, target = self.pending_thr
            if not (0.0 < now - sent_at <= 0.080):
                self.pending_thr = None
            elif 0.0 < sim_t - p_sim <= 0.10 and car.gear == GearMode.DRIVE and abs(float(car.throttle) - target) <= 0.004:
                self.pending_thr = None
                best = sent_at
        if self.pending_brk is not None:
            p_sim, sent_at, target = self.pending_brk
            if not (0.0 < now - sent_at <= 0.080):
                self.pending_brk = None
            elif 0.0 < sim_t - p_sim <= 0.10 and car.gear == GearMode.DRIVE and abs(float(car.brake) - target) <= 0.004:
                self.pending_brk = None
                best = sent_at if best is None else max(best, sent_at)
        return best
