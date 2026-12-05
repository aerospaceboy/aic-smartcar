"""Compare 08 curvature and stopping envelopes against the unchanged public route."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from metacar import Vector3

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from aic.controller import build_path
from aic.path_tools import PathTools


def review(probe, peak=4.997):
    geo = probe["geometry"]
    route = [Vector3(x=x, y=y, z=0) for x, y in geo["route_xy"]]
    end = Vector3(x=geo["sub_scenes"][0]["end_xyz"][0], y=geo["sub_scenes"][0]["end_xyz"][1],
                  z=geo["sub_scenes"][0]["end_xyz"][2])
    static = type("ObservedRoute", (), {"route": route})()
    path = build_path(static, end)
    station = np.linspace(0, path.length, math.ceil(path.length / .5) + 1)
    ds = float(station[1] - station[0])
    preview = math.ceil(8.0 / ds)
    prior = None
    profiles = []
    for smoothing in (2.0, 3.0, 4.0, 6.0):
        tools = PathTools(path, smooth_window=smoothing)
        kappa = np.array([abs(tools.curvature_at(float(s))) for s in station])
        if prior is None:
            prior = kappa
        cap = np.array([min(peak, math.sqrt(1.8 / max(1e-9, float(max(kappa[i:i+preview+1])))))
                        for i in range(len(station))])
        speed = cap.copy()
        speed[0] = 0.0
        for i in range(1, len(speed)):
            speed[i] = min(speed[i], math.sqrt(speed[i-1] ** 2 + 2 * 1.5 * ds))
        speed[-1] = min(1.2, speed[-1])
        for i in range(len(speed) - 2, -1, -1):
            speed[i] = min(speed[i], math.sqrt(speed[i+1] ** 2 + 2 * 1.2 * ds))
        peak_index = int(np.argmax(kappa))
        profiles.append({"smooth_m": smoothing, "ideal_s": float(np.sum(2 * ds / (speed[1:] + speed[:-1]))),
                         "max_curvature_per_m": float(kappa[peak_index]), "peak_curvature_station_m": float(station[peak_index]),
                         "distance_where_curvature_caps_speed_m": float(np.count_nonzero(cap < peak) * ds),
                         "max_lateral_demand_against_2m_curvature_mps2": float(np.max(prior * speed ** 2)),
                         "route_probe_m": [{"s_m": float(station[i]), "curvature_per_m": float(kappa[i]),
                                            "planned_speed_mps": float(speed[i])} for i in np.linspace(0, len(station)-1, 12, dtype=int)]})
    return {
        "route_m": path.length, "published_points": len(route), "peak_basis_mps": peak, "preview_m": 8.0,
        "required_average_mps": path.length / 100, "profiles": profiles,
        "scope": ("Ideal kinematic replay using the existing curvature evaluator, measured peak and nominal "
                  "accel/decel. No drag, tracking errors, or boundary or collision guarantees. The 2m "
                  "profile is a common diagnostic comparator for lateral demand, not ground truth."),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("probe", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    result = review(json.loads(args.probe.read_bytes()))
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8", newline="\n")
