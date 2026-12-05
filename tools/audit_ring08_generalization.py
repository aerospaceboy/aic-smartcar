"""Replay the archived 08 time envelope under independent coordinate and cap changes."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from aic.geometry import RoutePath
from aic.path_tools import PathTools
from tools.audit_ring_geometry_budget import review


def transform(geometry, scale, angle_deg, translation):
    anchor_x, anchor_y = geometry["route_xy"][0]
    angle = math.radians(angle_deg)
    cos_angle, sin_angle = math.cos(angle), math.sin(angle)

    def move(point):
        x = scale[0] * (point[0] - anchor_x)
        y = scale[1] * (point[1] - anchor_y)
        return [anchor_x + translation[0] + cos_angle * x - sin_angle * y,
                anchor_y + translation[1] + sin_angle * x + cos_angle * y, *point[2:]]

    return {"route_xy": [move(point) for point in geometry["route_xy"]],
            "sub_scenes": [dict(item, start_xyz=move(item["start_xyz"]), end_xyz=move(item["end_xyz"]))
                           for item in geometry["sub_scenes"]]}


def summarize(budget, deadline):
    profile, = (row for row in budget["profiles"] if row["smooth_m"] == 4.0)
    length, cap = budget["route_m"], budget["peak_basis_mps"]
    # Same boundary assumptions as the existing replay, with the curvature cap removed.
    accel, decel, finish_speed = 1.5, 1.2, 1.2
    accel_distance = cap ** 2 / (2 * accel)
    decel_distance = (cap ** 2 - finish_speed ** 2) / (2 * decel)
    if cap <= finish_speed or length < accel_distance + decel_distance:
        raise ValueError("This comparison requires a reachable constant-speed segment")
    acceleration_bound = length / cap + cap / (2 * accel) + (cap - finish_speed) ** 2 / (2 * decel * cap)
    return {"route_length_m": length, "cap_mps": cap, "model_time_s": profile["ideal_s"],
            "deadline_margin_model_s": deadline - profile["ideal_s"],
            "needed_reference_average_mps": length / deadline,
            "speed_cap_only_lower_bound_s": length / cap,
            "longitudinal_envelope_lower_bound_without_curvature_s": acceleration_bound,
            "max_abs_curvature_per_m": profile["max_curvature_per_m"],
            "peak_curvature_station_m": profile["peak_curvature_station_m"],
            "curvature_capped_distance_m": profile["distance_where_curvature_caps_speed_m"],
            "lateral_demand_against_2m_comparator_mps2": profile["max_lateral_demand_against_2m_curvature_mps2"]}


def run(probe, deadline):
    baseline = review(probe)
    nominal = summarize(baseline, deadline)
    geometry = probe["geometry"]
    path = RoutePath(geometry["route_xy"])
    station = np.linspace(0, path.length, math.ceil(path.length / 0.5) + 1)
    source_curvature = PathTools(path, smooth_window=4.0)
    cases = [
        ("rotation", (1.0, 1.0), 37.0, (0.0, 0.0), 1.0),
        ("translation", (1.0, 1.0), 0.0, (431.25, -283.75), 1.0),
        ("rotation_and_translation", (1.0, 1.0), 137.0, (-8120.0, 3180.0), 1.0),
        ("scale_both_minus_5pct", (0.95, 0.95), 0.0, (0.0, 0.0), 1.0),
        ("scale_both_plus_5pct", (1.05, 1.05), 0.0, (0.0, 0.0), 1.0),
        ("scale_x_minus_5pct", (0.95, 1.0), 0.0, (0.0, 0.0), 1.0),
        ("scale_x_plus_5pct", (1.05, 1.0), 0.0, (0.0, 0.0), 1.0),
        ("scale_y_minus_5pct", (1.0, 0.95), 0.0, (0.0, 0.0), 1.0),
        ("scale_y_plus_5pct", (1.0, 1.05), 0.0, (0.0, 0.0), 1.0),
        ("cap_minus_5pct", (1.0, 1.0), 0.0, (0.0, 0.0), 0.95),
        ("cap_plus_5pct", (1.0, 1.0), 0.0, (0.0, 0.0), 1.05),
    ]
    results = {}
    for name, scale, angle_deg, translation, cap_scale in cases:
        modified = transform(geometry, scale, angle_deg, translation)
        budget = review({"geometry": modified}, peak=nominal["cap_mps"] * cap_scale)
        values = summarize(budget, deadline)
        values.update(axis_scale_xy=scale, rotation_deg=angle_deg, translation_xy_m=translation,
                      speed_cap_scale=cap_scale, time_delta_s=values["model_time_s"] - nominal["model_time_s"])
        if scale[0] == scale[1]:
            # Under a uniform map scale, curvature scales inversely when stations and
            # the diagnostic sampling window are also scaled. The time replay keeps 4 m.
            scaled_path = RoutePath(modified["route_xy"])
            factor = scale[0]
            transformed_curvature = PathTools(scaled_path, smooth_window=4.0 * factor)
            error = max(abs(transformed_curvature.curvature_at(float(s) * factor)
                            - source_curvature.curvature_at(float(s)) / factor) for s in station)
            values["matched_station_signed_curvature_residual_per_m"] = error
            if error > 1e-8:
                raise AssertionError(f"Curvature changed under the expected similarity transform: {name}")
        if scale == (1.0, 1.0) and cap_scale == 1.0 and abs(values["time_delta_s"]) > 1e-7:
            raise AssertionError(f"Budget changed under a rigid transform: {name}")
        results[name] = values
    return {"baseline": nominal, "independent_perturbations": results,
            "assumptions": {"geometry_deadline_s": deadline, "smoothing_m": 4.0,
                            "forward_curvature_preview_m": baseline["preview_m"],
                            "lateral_envelope_mps2": 1.8, "longitudinal_acceleration_mps2": 1.5,
                            "longitudinal_deceleration_mps2": 1.2, "final_speed_cap_mps": 1.2,
                            "published_reference_points": baseline["published_points"]}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    geometry_path = ROOT / "logs/ring08-public-geometry.json"
    inputs = [geometry_path, Path(__file__), ROOT / "tools/audit_ring_geometry_budget.py",
              ROOT / "aic/geometry.py", ROOT / "aic/controller.py", ROOT / "aic/path_tools.py"]
    probe = json.loads(geometry_path.read_bytes())
    result = run(probe, deadline=100.0)
    observed = []
    for name in ("211929_huanxingzhuanwan_r1", "212201_huanxingzhuanwan_r1"):
        path = ROOT / "logs/runs" / name / "summary.json"
        inputs.append(path)
        summary = json.loads(path.read_bytes())
        settings = summary["run_settings"]
        params = settings["parameters"]
        if ((params["smooth_window"], params["turn_lookahead"], params["a_lat_max"]) != (4.0, 8.0, 1.8)
                or settings["requested_timeout_s"] != 100.0
                or abs(summary["route_length_m"] - result["baseline"]["route_length_m"]) > 0.001):
            raise ValueError(f"Archived comparator settings differ from this replay: {name}")
        observed.append({"run": name, "sdk_event": summary["settlement"]["sdk_event"],
                         "task_time_s": summary["task_time_s"], "peak_vehicle_speed_mps": summary["max_speed_mps"],
                         "observed_margin_to_100_s": 100.0 - summary["task_time_s"],
                         "nominal_model_minus_observed_s": result["baseline"]["model_time_s"] - summary["task_time_s"]})
    result.update(observed_unchanged_geometry_runs=observed,
                  archived_static_road_signs=sorted({road["traffic_sign_type"] for road in probe["geometry"]["roads"]}),
                  scope=["Only the public planar reference and checkpoints are transformed using positive scales. No simulator map, lane widths, obstacle observations or vehicle dimensions are altered.",
                         "All cases vary geometry or the speed cap independently. The +5% cap is a counterfactual above the measured baseline, and achievable speed and live limit compliance were not tested.",
                         "The modeled curvature envelope and terminal speed are different from an observed platform finish. Use the results for sensitivity and conditional time bounds.",
                         "The 2 m curvature comparison is a diagnostic of smoothing sensitivity. It is not measured vehicle lateral acceleration."],
                  input_sha256={p.resolve().relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in inputs})
    with args.output.open("x", encoding="utf-8", newline="\n") as output:
        json.dump(result, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write("\n")


if __name__ == "__main__":
    main()
