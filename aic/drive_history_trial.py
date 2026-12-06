"""Isolated longitudinal system identification on a qualified, level training straight."""
import json
import math
from pathlib import Path


class DriveHistoryTrial:
    """One eight-second equal-input hold, from steady speed or after one natural coast."""

    pedal = .026
    hold_seconds = 8.

    def __init__(self, history):
        if history not in ("settled", "recovered", "capture"):
            raise ValueError("Unknown experiment history")
        self.history = history
        self.profile = json.loads(Path(__file__).with_name("drive_history_026.json").read_bytes())
        self.capture = None
        self.phase = "waiting"
        self.started = self.ready_since = self.hold_since = self.recovery_start = None
        self.entry_v = None
        self.first_trial_frame = None
        self.command = 0.
        self.result = None
        self.prediction = None

    def stop(self, reason):
        self.ready_since = None
        if self.started is not None and self.result is None:
            self.result = reason
            self.phase = "stop"
            self.command = 0.

    def _response_matches(self, st, elapsed):
        profile = self.profile
        position = elapsed / profile["bin_s"]
        if elapsed + profile["horizon_s"] > (len(profile["speed_delta"])-1)*profile["bin_s"]:
            self.prediction = None
            return True
        i = max(0, int(position))
        j = min(len(profile["speed_delta"])-1, i+1)
        references = [profile]
        if self.capture is not None:
            references.append(profile["upper_reference"])
        predicted_speed = []
        lower, upper = [], []
        for reference in references:
            dv = reference["speed_delta"]
            predicted_speed.append(self.entry_v + dv[i] + (position-i)*(dv[j]-dv[i]))
            band = reference["predicted_raw_acceleration"][i]
            lower.append(band[0])
            upper.append(band[1])
        lo, hi = min(lower), max(upper)
        self.prediction = dict(horizon_s=profile["horizon_s"], expected_speed_interval=predicted_speed,
                               raw_accel_lower=lo, raw_accel_upper=hi)
        # The switched input lies between the two observed ramps. Their envelope
        # is a testable short-horizon hypothesis, never a mechanical guarantee.
        budget = 3.3 if self.capture is not None else 3.
        return (max(abs(lo),abs(hi)) < budget
                and min(predicted_speed)-.14 <= st.v <= max(predicted_speed)+.14)

    def update(self, st, feedback, dt, *, clear):
        if self.result is not None:
            return None
        if self.first_trial_frame is None:
            self.first_trial_frame = st.sim_t
        elif self.started is None and st.sim_t-self.first_trial_frame > 40.:
            self.result, self.phase = "no_qualified_entry", "stop"
            return None
        if self.prediction is not None and not (self.prediction["raw_accel_lower"] <= st.a
                                                <= self.prediction["raw_accel_upper"]):
            self.stop("observed_acceleration_outside_forecast")
            return None
        if (not clear or not all(map(math.isfinite,(st.v,st.a,st.sim_t,feedback,dt)))
                or not 0. < dt <= .16 or not 0. <= feedback <= (.045 if self.capture is not None else .037) or not 4.30 <= st.v <= 5.14 or abs(st.a) >= 2.7):
            self.stop("history_safety_margin")
            return None
        if self.phase == "waiting":
            if not (4.75 <= st.v <= 4.81 and .031 <= feedback <= .035 and abs(st.a) <= .25):
                self.ready_since = None
                return None
            if self.ready_since is None:
                self.ready_since = st.sim_t
            if st.sim_t - self.ready_since < .60:
                return None
            self.started = st.sim_t
            self.command = feedback
            self.phase = "settle_input" if self.history == "settled" else "coast"
        if st.sim_t-self.started > 16.:
            self.stop("history_duration_budget")
            return None
        if self.phase == "coast":
            self.command = 0.
            if st.v > 4.52 or feedback > .001:
                return self.command
            if abs(st.v-self.profile["initial_mps"]) > .035:
                self.stop("entry_outside_identified_region")
                return None
            self.phase, self.entry_v, self.recovery_start = "reapply", st.v, st.sim_t
        if (self.history=="capture" and self.phase=="reapply" and self.capture is None
                and st.v >= self.entry_v+.29 and st.a>=.35):
            self.capture = dict(clock=st.sim_t, speed_mps=st.v, pedal_feedback=feedback)
            self.pedal = .044
        if self.recovery_start is not None:
            if not self._response_matches(st, st.sim_t-self.recovery_start):
                self.stop("outside_identified_response")
                return None
        if self.phase == "reapply" and abs(st.a) < 1.8:
            self.command = min(self.pedal, self.command+(self.pedal/.70)*min(dt,.05))
        elif self.phase == "settle_input":
            self.command = max(self.pedal,self.command-.04*min(dt,.05))
        if abs(self.command-self.pedal)<1e-10 and abs(feedback-self.pedal)<=.0006:
            if self.history=="capture" and self.capture is None:
                self.stop("no_matched_rising_crossing")
                return None
            self.phase = "hold"
            if self.hold_since is None:
                self.hold_since = st.sim_t
            if st.sim_t-self.hold_since >= self.hold_seconds:
                self.stop("history_hold_complete")
                return None
        elif self.phase == "hold":
            self.stop("hold_pedal_echo_lost")
            return None
        return self.command
