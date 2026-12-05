"""Exercise existing turn controllers on synthetic, rigidly transformed public route geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.params import SceneParams
from aic.tasks import TurnTask, UTurnTask


def probe(radius, offset, speed, angle, translation, profile="06"):
    def world(x, y):
        return (translation[0] + math.cos(angle) * x - math.sin(angle) * y,
                translation[1] + math.sin(angle) * x + math.cos(angle) * y)
    arc = [i * math.pi / 120 for i in range(121)]
    points = [world(radius * math.sin(a), radius * (1 - math.cos(a))) for a in arc]
    path = RoutePath(points)
    task = (TurnTask(path, None, SceneParams(k_steer=4.5, a_lat_max=1.5))
            if profile == "13" else UTurnTask(path, None, SceneParams()))
    output = []
    for i, a in enumerate(arc[2:-2], 2):
        x, y = world((radius - offset) * math.sin(a), radius - (radius - offset) * math.cos(a))
        # Reuse the known arc station to isolate the control response from projection tie-breaking.
        yaw = a + angle
        s = path.cum[i]
        state = VehicleState(x, y, yaw, -math.degrees(yaw), speed, 0., s, offset,
                             math.dist((x, y), points[-1]), i / 30)
        step = task.step(None, state, 1 / 30)
        output.append((step.vc.steering, step.vc.throttle, step.vc.brake, step.v_target))
    return output


def review(profile="06"):
    cases = []
    for radius in ((12., 30., 50.) if profile == "13" else (35., 50., 65.)):
        for offset in (-0.2, 0., 0.2):
            for speed in (2.5, 4.5):
                base = probe(radius, offset, speed, 0., (0., 0.), profile)
                variant = probe(radius, offset, speed, 1.13, (137., -82.), profile)
                differences = [max(abs(x - y) for x, y in zip(u, v)) for u, v in zip(base, variant)]
                cases.append(dict(radius_m=radius, offset_m=offset, speed_mps=speed,
                                  frames=len(base), max_command_difference=max(differences)))
    return {"profile": profile, "scope": "Synthetic open-loop controller observations at prescribed states; no actuator dynamics, "
                     "official scenario changes or platform scores.",
            "channels": ["steering", "throttle", "brake", "target_speed_mps"],
            "source_file_sha256": {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in
                                   ["aic/tasks.py","aic/controller.py","aic/geometry.py","aic/path_tools.py",
                                    "aic/longitudinal.py","aic/params.py"]}, "cases": cases}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--profile", choices=("06", "13"), default="06")
    args = parser.parse_args()
    data = review(args.profile)
    args.output.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(max(c["max_command_difference"] for c in data["cases"]))
