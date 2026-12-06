"""Check independent team JSON proposals offline. This runner never connects to the SDK."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

from metacar import FunctionZoneResult, ParkingResult, VLAExtensionOutput, VLATextOutput

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aic.parking_plan import VehicleFootprint
from tools.vla_target_audit import envelope_interval


FIXTURES = Path(__file__).resolve().parents[1] / "docs/team-interface-fixtures.json"


def read(path):
    return json.loads(path.read_bytes())


def clauses(truths):
    return [key for key, value in truths.items() if not value]


def recovery(case, output):
    if set(output) != {"steps"} or len(output["steps"]) != len(case["expected_steps"]):
        return ["exactly_one_output_per_observation"]
    errors = []
    for index, (observed, actual, expected) in enumerate(zip(
            case["input"]["observations"], output["steps"], case["expected_steps"], strict=True)):
        prefix = f"observation[{index}]"
        if set(actual) != set(expected):
            errors.append(f"{prefix}.response_fields")
            continue
        errors.extend(f"{prefix}.{key}" for key in expected if actual[key] != expected[key])
        if actual["action"] == "resume" and actual["route_epoch"] != observed.get("route_epoch"):
            errors.append(f"{prefix}.resume_uses_current_route_epoch")
    return errors


def signal(case, output):
    expected = case["expected"]
    if set(output) != set(expected):
        return ["response_fields"]
    return clauses({key: output[key] == value for key, value in expected.items()})


def within(point, rect, margin=0.0):
    x, y = point
    x0, y0, x1, y1 = rect
    return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin


def path_errors(scene, output):
    path = output["path"]
    if (not isinstance(path, list) or len(path) < 2 or any(not isinstance(p, list) or len(p) != 2
            or not all(isinstance(v, (float, int)) and math.isfinite(v) for v in p) for p in path)):
        return ["finite_2d_path"]
    body = VehicleFootprint(*scene["body_length_width_m"])
    reserve = math.hypot(body.length / 2, body.width / 2) + scene["margin_m"]
    problems = clauses({"starts_at_ego": math.dist(path[0], scene["ego_xy"]) <= .05,
                         "continuous_swept_body_in_observed_region": all(within(p, scene["observed_rect_xyxy"], reserve)
                                                                        for p in path)})
    for number, rect in enumerate(scene["keepouts_xyxy"]):
        x0, y0, x1, y1 = rect
        center = ((x0 + x1) / 2, (y0 + y1) / 2)
        extent = (x1 - x0 + 2 * reserve, y1 - y0 + 2 * reserve)
        if any(envelope_interval(a, b, center, extent, 0.0) is not None for a, b in zip(path, path[1:])):
            problems.append(f"continuous_swept_body_crosses_keepout[{number}]")
    final = output["terminal_yaw_rad"]
    if not isinstance(final, (float, int)) or not math.isfinite(final):
        problems.append("finite_terminal_yaw")
    elif scene["goal_type"] == "slot" and not all(
            within(corner, scene["goal_rect_xyxy"], scene["margin_m"])
            for corner in body.corners(*path[-1], final)):
        problems.append("complete_footprint_in_target_slot")
    elif scene["goal_type"] != "slot" and not within(path[-1], scene["goal_rect_xyxy"]):
        problems.append("ends_in_target_observation_or_entrance_region")
    return problems


def terminal_errors(scene):
    samples = scene["terminal_observations"]
    body = VehicleFootprint(*scene["body_length_width_m"])
    rect = scene["goal_rect_xyxy"]
    times = [sample["sim_s"] for sample in samples]
    contained = all(
        all(within(corner, rect, scene["margin_m"]) for corner in body.corners(*sample["xy"], sample["yaw_rad"]))
        if scene["goal_type"] == "slot" else within(sample["xy"], rect)
        for sample in samples)
    return clauses({
        "in_target_for_entire_window": contained,
        "local_standstill_feedback": all(abs(sample["speed_mps"]) <= scene["standstill_mps"] for sample in samples),
        "sampled_standstill_duration": times[-1] - times[0] >= scene["minimum_hold_s"],
        "no_observation_gap": all(0 < b - a <= scene["max_frame_gap_s"] for a, b in zip(times, times[1:])),
    })


def vla(case, output):
    expected, scene = case["expected"], case["input"]
    if set(output) != set(expected):
        return ["response_fields"]
    if "terminal_observations" in scene:
        errors = clauses({key: output[key] == value for key, value in expected.items()})
        return errors + (terminal_errors(scene) if output["action"] == "accept_stop" else [])
    if "path" in expected:
        errors = clauses({key: output[key] == value for key, value in expected.items() if key not in {"path", "terminal_yaw_rad"}})
        if output["action"] == "hold":
            errors += clauses({"no_motion_when_unverified": output["path"] == [] and output["terminal_yaw_rad"] is None})
        elif output["action"] == expected["action"]:
            errors += path_errors(scene, output)
        return errors
    if output == {"action": "hold", "extension": None} and output == expected:
        return []
    errors = clauses({"submission_action": output["action"] == expected["action"],
                      "evidence_bound_result": output["extension"] == expected["extension"]})
    if output["extension"] is None:
        return errors
    try:
        extension = VLAExtensionOutput.model_validate(output["extension"], extra="forbid")
        values = [extension.text_info, extension.parking_result, extension.function_zone_result]
        category = {"text": VLATextOutput, "parking_detection": ParkingResult, "zone_detection": FunctionZoneResult}[scene["task"]]
        if sum(value is not None for value in values) != 1 or not any(isinstance(value, category) for value in values):
            errors.append("exactly_one_task_specific_sdk_payload")
    except (TypeError, ValueError):
        errors.append("metacar_0_4_0_payload")
    return errors


CHECKS = {"recovery": recovery, "signal": signal, "vla": vla}


def verify(cases, outputs):
    keys = {case["id"] for case in cases}
    if not isinstance(outputs, dict) or set(outputs) != keys:
        raise ValueError("Candidate JSON must cover exactly the selected fixture IDs")
    results = {}
    for case in cases:
        key = case["id"]
        try:
            results[key] = CHECKS[case["interface"]](case, outputs[key])
        except (TypeError, ValueError, AttributeError, KeyError):
            results[key] = ["invalid_response_structure"]
    return results


def self_check(cases):
    expected = {c["id"]: {"steps": c["expected_steps"]} if "expected_steps" in c else c["expected"] for c in cases}
    results = verify(cases, expected)
    if any(results.values()):
        raise ValueError(f"Fixture positive checks failed: {results}")
    from copy import deepcopy
    for case in cases:
        key = case["id"]
        bad = deepcopy(expected)
        if case["interface"] == "recovery":
            bad[key]["steps"][-1]["route_epoch"] = "stale"
        elif case["interface"] == "signal":
            bad[key]["authorization"] = "rejected" if bad[key]["authorization"] == "enter" else "enter"
        elif "terminal_observations" in case["input"]:
            bad[key]["action"] = "hold" if bad[key]["action"] == "accept_stop" else "accept_stop"
        elif "path" in bad[key]:
            if bad[key]["action"] == "hold":
                bad[key]["path"] = [[0, 0], [6, 0]]
            else:
                bad[key]["path"] = [case["input"]["ego_xy"], [999, 999], bad[key]["path"][-1]]
        else:
            bad[key]["extension"] = {"parking_result": {"violating_sticker_ids": ["UNSEEN"]}}
        if not verify([case], {key: bad[key]})[key]:
            raise ValueError(f"Unsafe variation passed: {key}")
    print(f"{len(cases)} fixture positives and {len(cases)} negative mutations verified offline")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--interface", choices=CHECKS)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--export-inputs", type=Path)
    mode.add_argument("--outputs", type=Path)
    mode.add_argument("--self-check", action="store_true")
    args = ap.parse_args()
    cases = [case for case in read(FIXTURES)["cases"]
             if args.interface is None or case["interface"] == args.interface]
    if args.export_inputs is not None:
        inputs = {case["id"]: case["input"] for case in cases}
        args.export_inputs.write_bytes((json.dumps(inputs, indent=2, ensure_ascii=False) + "\n").encode("utf-8"))
        return
    if args.self_check:
        self_check(cases)
        return
    results = verify(cases, read(args.outputs))
    print(json.dumps({"cases": results, "passed": sum(not errors for errors in results.values())}, ensure_ascii=False))
    raise SystemExit(any(results.values()))


if __name__ == "__main__":
    main()
