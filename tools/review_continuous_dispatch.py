"""Read-only replay of public SDK transitions and optional participant action proposals."""

from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic.geometry import RoutePath
from aic.path_tools import project_segment


ACTIONS = {"hold", "retry", "skip", "resume", "approach_stop_line", "enter_junction"}
CONTROLLED_JUNCTIONS = {"绿灯禁行", "十字路口通行"}
MATCH_SECONDS = .07
PUBLIC_SIGNAL_EVIDENCE_KINDS = {"official_public_signal_mapping", "participant_public_camera_review"}


def _load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _xy(value):
    return tuple(value[:2]) if value is not None else None


def _ref(name, checkpoint):
    return name, _xy(checkpoint)


def _ref_obj(identity):
    return dict(name=identity[0], checkpoint_xy=identity[1])


def _feedback_park(frame):
    return (frame["gear"] == "PARKING" and abs(frame["speed"]) <= .06
            and frame["throttle"] <= .002 and frame["brake"] >= .02)


class Archive:
    def __init__(self, directory, signal_bindings=()):
        self.directory = directory
        self.signal_bindings = signal_bindings
        self.summary = _load(directory / "summary.json")
        self.acceptance = self.summary["acceptance"]
        self.records = self.acceptance["element_evidence"]
        self.recovery = self.acceptance.get("continuous_recovery_probe", {})
        geometry_file = directory / "continuous_geometry.json"
        self.geometry = _load(geometry_file) if geometry_file.is_file() else {}
        self.public_order = ([_ref(e["name"], e["end_xyz"]) for e in self.geometry["sub_scenes"]]
                             if self.geometry else [_ref(r["sdk_name"], r["sdk_checkpoint_xy"]) for r in self.records])
        self.by_identity = {_ref(r["sdk_name"], r["sdk_checkpoint_xy"]): r for r in self.records}
        if len(set(self.public_order)) != len(self.public_order) or len(self.by_identity) != len(self.records):
            raise ValueError("Ambiguous public scene-element identity")
        self.entries = sorted((r["entry"]["elapsed_s"], _ref(r["sdk_name"], r["sdk_checkpoint_xy"]))
                              for r in self.records if r.get("entry"))
        self.entry_times = [t for t, _ in self.entries]
        with (directory / "frames.csv").open(encoding="utf-8-sig", newline="") as file:
            self.frames = [self.frame(row) for row in csv.DictReader(file)]
        self.times = [row["t"] for row in self.frames]
        if not self.times or any(b < a for a, b in zip(self.times, self.times[1:])):
            raise ValueError("Missing or regressing cumulative scene clock")
        dynamic_file = directory / "signal25_diagnostics" / "phase_capture" / "frames.jsonl"
        self.junction_frames = ([json.loads(line) for line in dynamic_file.read_text(encoding="utf-8").splitlines()]
                                if dynamic_file.is_file() else [])

    @staticmethod
    def frame(row):
        return {"name": row["element"], "t": float(row["sim_t"]), "used": float(row["element_t"]),
                "deadline": float(row["element_time_limit"]), "route_s": float(row["s"]),
                "xy": (float(row["x"]), float(row["y"])), "speed": float(row["v"]),
                "yaw_sdk_deg": float(row["yaw_deg"]) if row.get("yaw_deg") else None,
                "acceleration": float(row["a"]) if row.get("a") else None,
                "sent_control": ({"gear": row["gear"], "throttle": float(row["thr"]),
                                  "brake": float(row["brk"]), "steering": float(row["steer"])}
                                 if all(row.get(key) for key in ("gear", "thr", "brk", "steer")) else None),
                "gear": row["gear_feedback"], "throttle": float(row["throttle_feedback"]),
                "brake": float(row["brake_feedback"]), "hard_line_overlap": bool(row.get("boundary_overlap"))}

    def nearest(self, target):
        start = bisect.bisect_left(self.times, target)
        matches = self.frames[max(0, start - 1):start + 1]
        best = min(matches, key=lambda row: abs(row["t"] - target), default=None)
        return best if best is not None and abs(best["t"] - target) <= MATCH_SECONDS else None

    def active(self, frame):
        index = bisect.bisect_right(self.entry_times, frame["t"] + .001) - 1
        if index >= 0 and self.entries[index][1][0] == frame["name"]:
            return self.entries[index][1]
        return None

    def element_progress(self, identity):
        entry = self.by_identity[identity]
        epoch = entry.get("first_clock_reset")
        start = entry["entry"]["elapsed_s"]
        end = epoch["pose"]["elapsed_s"] if epoch else math.inf
        following = next((t for t, other in self.entries if t > start and other != identity), math.inf)
        samples = [row for row in self.frames if start <= row["t"] < min(end, following) and row["name"] == identity[0]]
        if not samples or identity[1] is None:
            return None
        first, last = samples[0], samples[-1]
        used = last["used"]
        gap = math.dist(last["xy"], identity[1])
        distance = max(0., last["route_s"] - first["route_s"])
        duration = last["t"] - first["t"]
        progress_source = "continuous_route_s"
        # The normal archive's global s can remain frozen while a resumed adapter is moving.
        local = [row for row in self.junction_frames if start <= row["sim_t"] < min(end, following)]
        if len(local) >= 2 and self.by_identity[identity]["sdk_name"] in CONTROLLED_JUNCTIONS:
            distance = max(0., local[-1]["route_s_m"] - local[0]["route_s_m"])
            duration = local[-1]["sim_t"] - local[0]["sim_t"]
            progress_source = "junction_public_route_projection_after_verified_handoff"
        if distance <= .01 and math.dist(first["xy"], last["xy"]) > 2.5:
            distance = None
            progress_source = "route_projection_unverified"
        mean = distance / duration if distance is not None and duration > 0. else 0.
        return {"element": _ref_obj(identity), "trusted_samples": len(samples), "trusted_total_clock_s": [first["t"], last["t"]],
                "element_clock_s": used, "time_remaining_s": round(max(0., last["deadline"] - used), 3),
                "route_progress_m": round(distance, 3) if distance is not None else None, "progress_source": progress_source,
                "remaining_straight_lower_bound_m": round(gap, 3),
                "eta_s_at_observed_mean_before_curves_or_yield": round(gap / mean, 3) if mean > .01 else None,
                "hard_line_overlap_frames": sum(row["hard_line_overlap"] for row in samples),
                "automatic_timeout_reset": self._reset(epoch, last)}

    def _reset(self, epoch, previous):
        if epoch is None:
            return None
        index = bisect.bisect_left(self.times, epoch["pose"]["elapsed_s"] - .001)
        if index >= len(self.frames):
            return None
        after = self.frames[index]
        clock = after["t"] - previous["t"]
        req = self.recovery.get("request_pose", {})
        manual_same_tick = abs(req.get("elapsed_s", math.inf) - after["t"]) <= MATCH_SECONDS
        return {"observed_near_deadline": (0 < clock <= .20 and previous["deadline"] > 0
                and previous["used"] >= previous["deadline"] - .3 and after["name"] == previous["name"]
                and 0 <= after["used"] <= .5 and not manual_same_tick),
                "source_t_s": previous["t"], "new_t_s": after["t"], "clock_before_after_s": [previous["used"], after["used"]],
                "pose_jump_m": round(math.dist(previous["xy"], after["xy"]), 3)}

    def route_samples(self):
        rec = self.recovery
        samples = rec.get("route_samples", [])
        target = _ref(rec.get("target_sdk_name"), rec.get("target_checkpoint_xy"))
        if not samples or target not in self.by_identity or not self.geometry:
            return []
        path = RoutePath(self.geometry["route_xy"])
        start = _xy(self.by_identity[target]["sdk_start_xy"])
        low, high = path.project(*start)[0], path.project(*target[1])[0]
        if high <= low or max(math.dist(path.point_at(low), start), math.dist(path.point_at(high), target[1])) > 2.5:
            return []
        ack_pose = _xy(samples[0]["xy_m"])
        stale_sha = samples[0].get("trajectory_sha256") if math.dist(ack_pose, start) > 3.0 else None
        result = []
        for row in samples:
            digest = row.get("trajectory_sha256")
            points = rec.get("trajectory_snapshots", {}).get(digest, [])
            linked = [_ref(row["sdk_element"], row["sdk_checkpoint_xy"]) == target,
                      digest is not None and (stale_sha is None or digest != stale_sha),
                      bool(points) and hashlib.sha256(json.dumps(points, separators=(",", ":")).encode()).hexdigest() == digest]
            align = [project_segment(path, p[0], p[1], max(0., low - .5), high) for p in points[:20]]
            xy = _xy(row["xy_m"])
            near_route = (len(align) >= 3 and all(p is not None and abs(p[1]) <= .60 for p in align)
                          and align[-1][0] - align[0][0] >= 2.0
                          and all(b[0] >= a[0] - .05 for a, b in zip(align, align[1:])))
            pose = project_segment(path, *xy, low, min(high, low + 6.0))
            heading_ok = pose is not None and abs(math.remainder(row["yaw_deg"] - math.degrees(pose[2]), 360.0)) <= 12.0
            trace = self.nearest(row["elapsed_s"])
            pose_ok = bool(trace and self.active(trace) == target and _feedback_park(trace)
                           and math.dist(xy, start) <= 3.0 and math.dist(xy, _xy(points[0])) <= 3.0) if near_route else False
            result.append({"t_s": row["elapsed_s"], "element": _ref_obj(target), "trajectory_sha256": digest,
                           "new_public_trajectory_verified": bool(all(linked) and near_route and pose_ok and heading_ok)})
        return result

    def transition_motion(self, routes):
        rec = self.recovery
        ack = rec.get("confirmation_pose")
        if not ack:
            return None
        target = _ref(ack["sdk_element"], ack["sdk_checkpoint_xy"])
        first = self.nearest(ack["elapsed_s"])
        if first is None or self.active(first) != target:
            return None
        upstream_index = bisect.bisect_left(self.times, first["t"])
        prior = self.frames[upstream_index - 1] if upstream_index else None
        lo = bisect.bisect_right(self.times, first["t"])
        hi = bisect.bisect_right(self.times, first["t"] + 1.5)
        post = []
        previous = first
        for frame in self.frames[lo:hi]:
            if (self.active(frame) != target or frame["used"] < previous["used"] - .1
                    or frame["t"] - previous["t"] > .25):
                break
            post.append(frame)
            previous = frame

        def sample(frame, preceding):
            if frame is None:
                return None
            return {"t_s": frame["t"], "element_t_s": frame["used"], "xy_m": frame["xy"],
                    "yaw_sdk_deg": frame["yaw_sdk_deg"], "speed_mps": frame["speed"],
                    "raw_logged_acceleration_mps2": frame["acceleration"],
                    "gear_feedback": frame["gear"], "throttle_feedback": frame["throttle"],
                    "brake_feedback": frame["brake"], "current_frame_sent_control": frame["sent_control"],
                    "previous_frame_sent_control": preceding["sent_control"] if preceding else None}

        start = _xy(rec.get("target_start_xy"))
        relocated = next((i for i, frame in enumerate(post)
                          if start and math.dist(first["xy"], start) > 3.0 and math.dist(frame["xy"], start) <= 3.0), None)
        stopped = next((i for i, frame in enumerate(post) if relocated is not None and i > relocated
                        and _feedback_park(frame)), None)
        old_motion = [frame for frame in [first, *post] if frame["sent_control"] is not None
                      and (frame["sent_control"]["gear"] != "PARKING" or frame["sent_control"]["throttle"] > .002)]
        complete_commands = all(frame["sent_control"] is not None for frame in [first, *post])
        return {"ack": sample(first, prior), "element": _ref_obj(target), "target_start_xy": start,
                "archive_sha256": {name: hashlib.sha256((self.directory / name).read_bytes()).hexdigest()
                                   for name in ("summary.json", "frames.csv")},
                "ack_to_target_start_m": round(math.dist(first["xy"], start), 3) if start else None,
                "first_relocated": sample(post[relocated], first if relocated == 0 else post[relocated - 1])
                if relocated is not None else None,
                "first_relocated_park_sample": sample(post[stopped], post[stopped - 1]) if stopped is not None else None,
                "travel_after_relocation_to_first_park_m": round(math.dist(post[relocated]["xy"], post[stopped]["xy"]), 3)
                if stopped is not None else None,
                "first_verified_route_after_ack_s": next((row["t_s"] for row in routes
                    if row["new_public_trajectory_verified"] and row["t_s"] > first["t"]), None),
                "post_ack_frames": len(post), "first_nonpark_or_power_command_s": old_motion[0]["t"] if old_motion else None,
                "sampled_commands_complete": complete_commands,
                "scope": "1.5 s replay window, not a runtime delay. CSV records feedback before the command sent on the same row. "
                         "Command logs do not establish that the simulator invalidated queued controls. "
                         "The logged derivative is preserved across the relocation discontinuity and does not measure physical acceleration on that frame."}

    def _signal_binding_source(self, frame_id, snapshot_sha, element, road, action, group_id, signal_id):
        expected = {"run": self.directory.name, "frame_id": frame_id, "public_frame_sha256": snapshot_sha,
                    "approach_road_id": road, "sdk_element": element[0], "sdk_checkpoint_xy": element[1],
                    "action": action, "movement": "straight", "signal_group_id": group_id, "signal_id": signal_id}
        candidates = []
        for row in self.signal_bindings:
            checkpoint = row.get("sdk_checkpoint_xy")
            if isinstance(checkpoint, (tuple, list)):
                normalized = dict(row, sdk_checkpoint_xy=tuple(checkpoint))
                if all(normalized.get(key) == value for key, value in expected.items()):
                    candidates.append(row)
        if len(candidates) != 1:
            return None
        source = candidates[0].get("source", {})
        if (not isinstance(source, dict) or source.get("kind") not in PUBLIC_SIGNAL_EVIDENCE_KINDS
                or not isinstance(source.get("review_basis"), str) or not source["review_basis"].strip()
                or not isinstance(source.get("file"), str)):
            return None
        try:
            base = self.directory.resolve()
            path = (base / source["file"]).resolve()
            if not path.is_relative_to(base) or not path.is_file():
                return None
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
        except (OSError, RuntimeError):
            return None
        return source if digest == source.get("sha256") else None

    def traffic_gates(self, frame, element, action):
        site = self.acceptance.get("signal_wait_25", {})
        road = site.get("approach_road_id")
        snapshot = min(self.junction_frames, key=lambda r: abs(r["sim_t"] - frame["t"]), default=None)
        simultaneous = bool(snapshot and abs(snapshot["sim_t"] - frame["t"]) <= MATCH_SECONDS)
        fresh = bool(simultaneous and road is not None and snapshot["approach_road_id"] == road
                     and snapshot["front_to_line_m"] is not None and 0. <= snapshot["front_to_line_m"] <= 3.)
        signals = [(group["id"], light) for group in snapshot["traffic_light_groups"]
                   for light in group["traffic_lights"]] if simultaneous else []
        snapshot_sha = hashlib.sha256(json.dumps(snapshot, sort_keys=True, separators=(",", ":")).encode()).hexdigest() if simultaneous else None
        # Audited sensing results, when available, have to bind to this actual
        # element and archived SDK frame. A participant action cannot supply them.
        witnesses = [row for row in self.acceptance.get("traffic_gate_samples", []) if fresh
                     and row["frame_id"] == snapshot["frame_id"] and row["approach_road_id"] == road
                     and _ref(row["sdk_element"], row["sdk_checkpoint_xy"]) == element]
        witness = witnesses[0] if len(witnesses) == 1 else {}
        verified = []
        for group, light in signals if fresh else []:
            source = self._signal_binding_source(snapshot["frame_id"], snapshot_sha, element, road, action, group, light["id"])
            if source is not None:
                verified.append((group, light, source))
        group, head, binding = verified[0] if len(verified) == 1 else (None, None, None)
        checks = {"ego_signal_binding_verified": binding is not None,
                  "fresh_own_straight_green": head is not None and head["straight_state"] == 2,
                  "fresh_positive_exit_clearance": witness.get("exit_clearance_verified") is True,
                  "fresh_positive_crossing_clearance": witness.get("crossing_conflict_clearance_verified") is True}
        observation = {"frame_id": snapshot["frame_id"] if simultaneous else None, "public_frame_sha256": snapshot_sha,
                       "approach_road_id": road,
                       "same_road_candidates": [{"group_id": group, "signal_id": light["id"],
                                                  "straight_state": light["straight_state"]} for group, light in signals
                                                if light["road_id"] == road],
                       "bound_signal": ({"group_id": group, "signal_id": head["id"], "published_road_id": head["road_id"],
                                         "straight_state": head["straight_state"]} if head is not None else None),
                       "binding_status": "verified_from_attached_participant_evidence" if binding is not None else "unverified",
                       "binding_evidence_source": binding}
        return checks, observation

    def same_clock_epoch(self, earlier, frame, element):
        if earlier is None or earlier["t"] > frame["t"] or self.active(earlier) != element:
            return False
        window = self.frames[bisect.bisect_left(self.times, earlier["t"]):bisect.bisect_right(self.times, frame["t"])]
        clocks_contiguous = all(b["t"] - a["t"] <= .25 and b["used"] >= a["used"] - .1 for a, b in zip(window, window[1:]))
        cumulative_delta = frame["t"] - earlier["t"]
        element_delta = frame["used"] - earlier["used"]
        return bool(window and clocks_contiguous and all(self.active(row) == element for row in window)
                    and abs(element_delta - cumulative_delta) <= .20)

    def check_action(self, proposal, routes, *, observed=False):
        if set(proposal) - {"t_s", "action", "element", "target"} or proposal.get("action") not in ACTIONS:
            raise ValueError("Action must use the declared schema and allowed action names")
        if any(set(proposal[k]) != {"name", "checkpoint_xy"} for k in ("element", "target") if k in proposal):
            raise ValueError("Element identity uses only public name and checkpoint_xy")
        def identity(value):
            return _ref(value["name"], value["checkpoint_xy"])
        element = identity(proposal["element"])
        action = proposal["action"]
        frame = self.nearest(float(proposal["t_s"]))
        correct = frame is not None and self.active(frame) == element and element in self.public_order
        checks = {"active_public_element": correct}
        traffic_observation = None
        if correct and action in {"skip", "retry"}:
            order = self.public_order.index(element)
            expected = element if action == "retry" else next(iter(self.public_order[order + 1:]), None)
            target = identity(proposal["target"]) if "target" in proposal else None
            checks.update(park_feedback=_feedback_park(frame), expected_public_destination=target == expected,
                          distinct_from_deadline=frame["deadline"] <= 0 or frame["deadline"] - frame["used"] > 3.0)
            if observed:
                rec = self.recovery
                ack = rec.get("confirmation_pose", {})
                ack_key = _ref(ack.get("sdk_element"), ack.get("sdk_checkpoint_xy"))
                ack_frame = self.nearest(ack["elapsed_s"]) if "elapsed_s" in ack else None
                checks["observed_matching_ack"] = bool(rec.get("request_frame_send_completed") and ack_key == expected
                    and ack_frame and self.active(ack_frame) == expected and ack_frame["t"] > frame["t"]
                    and (action == "skip" or (ack_frame["used"] < frame["used"] - .1)))
                if action == "retry":
                    origin = _xy(self.by_identity[element]["sdk_start_xy"])
                    checks["retry_near_public_origin"] = bool(ack_frame and origin and math.dist(ack_frame["xy"], origin) <= 2.5)
        if correct and action in {"resume", "approach_stop_line", "enter_junction"}:
            rec = self.recovery
            checks["fresh_route_after_reentry"] = any(r["new_public_trajectory_verified"]
                and r["t_s"] <= min(frame["t"], float(proposal["t_s"]))
                and identity(r["element"]) == element and self.same_clock_epoch(self.nearest(r["t_s"]), frame, element)
                for r in routes)
            if action in {"resume", "approach_stop_line"}:
                checks["feedback_precedes_action"] = frame["t"] <= float(proposal["t_s"])
                checks["park_feedback_at_resume"] = _feedback_park(frame)
            lane = rec.get("verified_entry_lane", {})
            checks["verified_entry_footprint"] = (checks["fresh_route_after_reentry"]
                                                   and lane.get("min_border_clearance_m", -math.inf) >= .15)
            controlled = element[0] in CONTROLLED_JUNCTIONS
            if action == "approach_stop_line":
                checks["bounded_stop_line_approach"] = bool(controlled and rec.get("junction_site") and rec.get("marking")
                     and rec.get("junction_crossing_authorized") is False)
            if action == "enter_junction" or (action == "resume" and controlled):
                traffic_checks, traffic_observation = self.traffic_gates(frame, element, action)
                checks.update(traffic_checks)
        return {"input": proposal, "recorded_sdk_request": observed, "checks": checks, "traffic_observation": traffic_observation,
                "evidence_review_passed": all(checks.values())}

    def report(self, proposals):
        routes = self.route_samples()
        rec = self.recovery
        request = rec.get("request_pose")
        observed = []
        if request and rec.get("action") in {"skip", "retry"}:
            observed.append(self.check_action({"t_s": request["elapsed_s"], "action": rec["action"],
                "element": _ref_obj(_ref(request["sdk_element"], request["sdk_checkpoint_xy"])),
                "target": _ref_obj(_ref(rec.get("target_sdk_name"), rec.get("target_checkpoint_xy")))}, routes, observed=True))
        return {"run": self.directory.name, "scene": self.summary["scene"],
                "progress": [self.element_progress(key) for _, key in self.entries], "route_samples": routes,
                "transition_motion": self.transition_motion(routes),
                "observed_requests": observed, "reported_sdk_calls": rec.get("sdk_calls", 0),
                "training_rule_effect": ({"observed_skipped_element_points": 0, "whole_scenario_time_bonus_eligible": False}
                if any(row["evidence_review_passed"] and row["input"]["action"] == "skip" for row in observed) else None),
                "participant_actions": [self.check_action(row, routes) for row in proposals],
                "scope": "Named public fields and archived evidence checks only. No participant code execution or selected driving policy."}


def signal_axes(directory):
    summary = _load(directory / "summary.json")
    site = summary["acceptance"]["signal_wait_25"]
    capture = directory / "signal25_diagnostics" / "phase_capture"
    static = _load(directory / "signal25_diagnostics" / "geometry.json")
    roads = {road["id"]: road for road in static["roads"]}
    approach, receiving = site["approach_road_id"], site["receiving_lane"]["road_id"]
    def heading(road):
        a, b = road["begin_xyz"], road["end_xyz"]
        return math.atan2(b[1] - a[1], b[0] - a[0])
    opposite = [rid for rid in roads[approach]["successor_ids"] if rid != receiving
                and math.cos(heading(roads[receiving]) - heading(roads[rid])) < -.95]
    same = Counter()
    for row in map(json.loads, (capture / "frames.jsonl").read_text(encoding="utf-8").splitlines()):
        if row["front_to_line_m"] is None or not 0. <= row["front_to_line_m"] <= 3.:
            continue
        lights = {}
        for group in row["traffic_light_groups"]:
            for light in group["traffic_lights"]:
                lights.setdefault(light["road_id"], []).append(light["straight_state"])
        same["near_line_frames"] += 1
        same["unique_approach_road_state_present"] += len(lights.get(approach, [])) == 1
        if len(opposite) == 1 and len(lights.get(receiving, [])) == len(lights.get(opposite[0], [])) == 1:
            same["same_axis_states_available"] += 1
            same["same_axis_disagree"] += lights[receiving] != lights[opposite[0]]
    return {"run": directory.name, "approach": approach, "receiving": receiving, "opposite_receiving_candidates": opposite,
            "near_line_observations": same, "direct_facing_or_control_assignment_in_sdk": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "An action record has t_s, action, and element with name and checkpoint_xy. "
        "Skip and retry also take target with the same public identity fields."))
    parser.add_argument("runs", type=Path, nargs="*")
    parser.add_argument("--actions", type=Path, help="JSON array of participant proposals at archived SDK times, for one run")
    parser.add_argument("--signal-bindings", type=Path,
                        help="Separate participant-reviewed signal bindings tied to a public frame, action, and hashed archive source")
    parser.add_argument("--signal-run", type=Path, action="append", default=[])
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if (args.actions or args.signal_bindings) and len(args.runs) != 1:
        parser.error("--actions and --signal-bindings require exactly one archive")
    actions = _load(args.actions) if args.actions else []
    if not isinstance(actions, list) or any(not isinstance(action, dict) for action in actions):
        parser.error("--actions must contain a JSON array of action objects")
    bindings = _load(args.signal_bindings) if args.signal_bindings else []
    if not isinstance(bindings, list) or any(not isinstance(binding, dict) for binding in bindings):
        parser.error("--signal-bindings must contain a JSON array of binding objects")
    results = {"dispatch_replay": [Archive(run, bindings).report(actions) for run in args.runs],
               "near_line_signal_replay": [signal_axes(run) for run in args.signal_run]}
    text = json.dumps(results, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.write_text(text, encoding="utf-8")
    else:
        print(text, end="")
