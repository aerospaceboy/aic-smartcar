"""Replay archived observations and controlled perturbations without driving the simulator."""
import csv
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from aic.parking_maneuver import slot_margin
from aic.parking_plan import Slot, VehicleFootprint, to_local


def read_run(name):
    folder = ROOT / "logs" / "runs" / name
    summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    with (folder / "frames.csv").open(encoding="utf-8-sig", newline="") as f:
        return summary, list(csv.DictReader(f))


def parking(name):
    summary, frames = read_run(name)
    geometry = summary["acceptance"]["last_planning_geometry"]
    corners = geometry["slot_corners"]
    x, y = (sum(p[axis] for p in corners) / 4 for axis in (0, 1))
    yaw = math.atan2(corners[3][1] - corners[0][1], corners[3][0] - corners[0][0])
    length, width = math.dist(corners[0], corners[3]), math.dist(corners[0], corners[1])
    body = VehicleFootprint(geometry["body_length_m"], geometry["body_width_m"])
    frames_pose = [(float(f["x"]), float(f["y"]), -math.radians(float(f["yaw_deg"]))) for f in frames]
    px, py, angle = frames_pose[-1]
    margins = {}
    for label, side, heading, shrink in [
        ("observed", 0, 0, 0), ("shift_left_2cm", .02, 0, 0), ("shift_right_2cm", -.02, 0, 0),
        ("yaw_plus_half_degree", 0, .5, 0), ("yaw_minus_half_degree", 0, -.5, 0),
        ("slot_4cm_narrower", 0, 0, .04),
    ]:
        slot = Slot(x, y, yaw, length, width - shrink)
        pose = (px - side * math.sin(yaw), py + side * math.cos(yaw), angle + math.radians(heading))
        margins[label] = round(slot_margin(slot, body, pose), 5)
    if abs(margins["observed"] - summary["acceptance"]["footprint_margin_m"]) > .002:
        raise ValueError(f"{name}: terminal body margin disagrees with telemetry")
    # Translate and rotate the entire map by the same rigid transform, preserving relative pose.
    turn = math.radians(37)
    def transform(a, b):
        return (41 + math.cos(turn)*a - math.sin(turn)*b, -19 + math.sin(turn)*a + math.cos(turn)*b)
    moved_slot = Slot(*transform(x, y), yaw + turn, length, width)
    moved_margin = slot_margin(moved_slot, body, (*transform(px, py), angle + turn))
    assert abs(margins["observed"] - moved_margin) < .00001
    # Minimum over recorded samples using the single published planning snapshot.
    # Shift each fixed neighbour laterally as a group. This is a replay, not a replanned drive.
    gaps = {}
    for shift in (0, .02, -.02):
        shapes = [[(a - shift*math.sin(yaw), b + shift*math.cos(yaw)) for a,b in shape]
                  for shape in geometry["obstacle_corners"]]
        gaps[str(shift)] = round(min(body.aabb_overlap(to_local(pose, shape))
                                      for pose in frames_pose for shape in shapes), 5)
    if abs(gaps["0"] - summary["acceptance"]["min_obstacle_clearance_m"]) > .005:
        raise ValueError(f"{name}: baseline obstacle reconstruction disagrees with telemetry")
    return dict(run=name, final_slot_margins_m=margins, transformed_margin_m=round(moved_margin, 5),
                sampled_fixed_obstacle_gap_by_lateral_shift_m=gaps)


def ring(name):
    summary, frames = read_run(name)
    length = summary["route_length_m"]
    duration = float(frames[-1]["sim_t"]) - float(frames[0]["sim_t"])
    required = length / 100
    cruise = max(float(f["v_target"]) for f in frames)
    groups = {}
    peak = summary["max_speed_mps"]
    # Disjoint descriptions of recorded intervals. Loss is signed relative to required pace.
    first_cruise = next(float(f["sim_t"]) for f in frames if float(f["v"]) >= required)
    for prev, cur in zip(frames, frames[1:]):
        dt = float(cur["sim_t"]) - float(prev["sim_t"])
        ds = float(cur["s"]) - float(prev["s"])
        if dt <= 0:
            raise ValueError("Clock discontinuity in ring telemetry")
        if float(prev["sim_t"]) < first_cruise:
            group = "launch_until_required_speed"
        elif "边界限速" in prev["note"]:
            group = "near_boundary_reported"
        elif abs(float(prev["steer"])) >= .99:
            group = "steering_saturated"
        elif float(prev["v_target"]) < cruise - .05:
            group = "reduced_command_target"
        else:
            group = "cruise_target"
        row = groups.setdefault(group, dict(seconds=0, progress_m=0, signed_deficit_m=0))
        row["seconds"] += dt
        row["progress_m"] += ds
        row["signed_deficit_m"] += required*dt-ds
    groups = {key:{k:round(v,3) for k,v in value.items()} for key,value in groups.items()}
    return dict(run=name, time_s=duration, required_mps=required, actual_peak_mps=peak,
                remaining_m=round(length - float(frames[-1]["s"]),3), first_required_speed_s=first_cruise,
                groups=groups, observed_cross_frames=summary["lane_cross_frames"])


def traffic_windows():
    # Reuse the SDK-shaped straight-lane fixture; no simulator connection.
    sys.path.insert(0, str(ROOT / "tests"))
    from test_overtake_task import _task, _slow_vehicle
    from aic.controller import VehicleState

    results = []
    for checkpoint in (65, 115):
        for seconds in (8, 50):
            for speed in (0, 2, 4):
                task = _task(checkpoint_m=checkpoint)
                car = _slow_vehicle()
                msg = SimpleNamespace(main_vehicle=SimpleNamespace(length=4.814, width=2.18),
                                      scene_status=SimpleNamespace(time_limit=seconds), obstacles=[car])
                for frame in range(9):
                    t = frame / 10
                    x = 12 + 4*t
                    car.pos_x = 32 + speed*t
                    state = VehicleState(x, 0, 0, 0, 4, 0, x, 0, checkpoint-x, t)
                    task.step(msg, state, .1)
                budget = task.maneuver_evidence()["last_maneuver_budget"]
                results.append(dict(checkpoint_m=checkpoint, time_limit_s=seconds,
                                    target_speed_mps=speed, decision=budget["reason"]))
    return results


if __name__ == "__main__":
    result = dict(scope="Offline replay of real frames plus synthetic variations; no platform score.",
                  parking=[parking(name) for name in ("152949_pingxingchedaoboche_r1",
                                                       "160954_pingxingchedaoboche_r1")],
                  ring=ring("135629_huanxingzhuanwan_r1"), traffic_windows=traffic_windows())
    path = ROOT / "logs" / "training-sensitivity-992e04a.json"
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(path.name)
