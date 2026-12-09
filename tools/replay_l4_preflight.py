"""Replay the L4 training safety evidence and compare candidate element budgets."""

import argparse
import csv
from collections import deque
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
from time import perf_counter
from types import SimpleNamespace as Data

import cv2
import numpy as np
from metacar import DrivingType, GearMode, LineType, ObstacleType

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aic.continuous import _angle_difference
from aic.controller import VehicleState
from aic.geometry import RoutePath
from aic.l4_axle_geometry import STEERING_CURVATURE_GAIN
from aic.l4_clean_turn_trial import L4CleanTurnTrial
from aic.l4_follow_survey import L4FollowSurvey
from aic.l4_handoff_speed import MotionClockPair, bounded_forward_increment
from aic.l4_junction_release import _L4StoppedCameraWitness
from aic.signal25_camera import signal_mount
from aic.l4_road_profile import L4RoadProfileDrive, prepare_road_profiles
from aic.l4_roundabout_handoff import prepare_roundabout_profile
from aic.l4_overtake_handoff import L4DynamicOvertake
from aic.l4_settlement import ConnectedRouteEntry, L4Settlement, handoff_corridor_clear
from aic.params import SceneParams, SPEED_LIMIT_KMH


def point(x, y, z=0.):
    return Data(x=x, y=y, z=z)


def static_geometry(archive):
    data = json.loads((archive / "continuous_geometry.json").read_bytes())

    def border(info):
        return Data(type=LineType[info["kind"]], path_points=[point(*xy) for xy in info["xy"]])

    def lane(info):
        return Data(id=info["id"], width=info["width"], left_lane_id=info["left_lane_id"],
                    right_lane_id=info["right_lane_id"], path_points=[point(*xy) for xy in info["center"]],
                    left_border=border(info["borders"][0]), right_border=border(info["borders"][1]))

    roads = [Data(id=info["id"], driving_type=DrivingType[info["driving_type"]],
                  predecessor_ids=info["predecessor_ids"], successor_ids=info["successor_ids"],
                  stop_line=[point(*xy) for xy in info["stop_line"]], lanes=[lane(entry) for entry in info["lanes"]])
             for info in data["roads"]]
    elements = [Data(name=info["name"], start_point=point(*info["start_xyz"]), end_point=point(*info["end_xyz"]))
                for info in data["sub_scenes"]]
    return Data(roads=roads, sub_scenes=elements, route=[point(*xy) for xy in data["route_xy"]])


def archive_frames(archive):
    with (archive / "frames.csv").open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def pose_from_row(row, path):
    x, y, yaw, v, sim_t = (float(row[key]) for key in ("x", "y", "yaw_deg", "v", "sim_t"))
    station, error, _ = path.project(x, y)
    return VehicleState(x, y, -math.radians(yaw), yaw, v, 0., station, error, 0., sim_t)


def side_tail_replay(profile, goal, params, rows):
    """Seed measured poses and command delay into a calibrated rear-axle rollout."""
    path = profile.path
    trigger = next(row for row in rows if "Route tracking or speed guard triggered" in row["note"])
    trigger_pose = pose_from_row(trigger, path)
    entry_row = next(row for row in rows if float(row["element_t"]) >= float(trigger["element_t"]) - 13.)
    initial = pose_from_row(entry_row, path)
    stop = path.length - 1.
    empty = Data(obstacles=())
    results = []
    for delay in (.15, .25, .35):
        drive = L4RoadProfileDrive(profile, goal, replace(params, v_cruise=profile.straight_ceiling, k_steer=6.))
        step = .05
        commands = deque([float(entry_row["steering_feedback"])] * round(delay / step))
        state = replace(initial)
        maximum_error = 0.
        maximum_heading = 0.
        elapsed = 0.
        wall = perf_counter()
        while state.s < stop and elapsed < 40.:
            yaw = state.yaw
            maximum_error = max(maximum_error, abs(state.e))
            maximum_heading = max(maximum_heading, abs(_angle_difference(yaw, path.vehicle_heading_at(state.s))))
            if maximum_error > .75 or maximum_heading > math.radians(12) or not profile.guard.legal_footprint(state):
                raise ValueError(f"Side-road replay failed at {state.s:.2f} m with {delay:.2f} s steering delay")
            station = float(np.interp(state.s, profile.cumulative, profile.station))
            preview = profile.braking_preview_at(station, state.v)
            feedback_steering = commands[0]
            margin = .35 if preview > .65 else 0.
            clearance = profile.guard.approach_speed_cap(state, preview + margin, decel_mps2=1.5, reaction_s=.32,
                                                         curvature=feedback_steering * STEERING_CURVATURE_GAIN,
                                                         arc_reaction=True)
            speed = min(preview, max(0., clearance - margin),
                        drive.ctrl.taper_speed(math.hypot(state.x - goal.x, state.y - goal.y)))
            braking = not profile.guard.can_stop(empty, state, path, max(.35, state.v), steering=feedback_steering)
            requested = drive.last_steering if braking else drive._steering(state, step)
            drive.last_steering = requested
            commands.append(requested)
            applied = commands.popleft()
            acceleration = -2. if braking else max(-1.85, min(1.35, (speed - state.v) / .38))
            velocity = max(0., state.v + acceleration * step)
            travel = (state.v + velocity) * step / 2.
            next_yaw = yaw - .25 * applied * travel
            middle = (yaw + next_yaw) / 2.
            x = state.x + travel * math.cos(middle) + 1.44 * (math.cos(next_yaw) - math.cos(yaw))
            y = state.y + travel * math.sin(middle) + 1.44 * (math.sin(next_yaw) - math.sin(yaw))
            progress, error, _ = path.project(x, y)
            elapsed += step
            state = replace(state, x=x, y=y, yaw=next_yaw, s=progress, e=error, v=velocity, a=acceleration)
        if state.s < stop:
            raise ValueError(f"Side-road replay did not clear the final curve with {delay:.2f} s steering delay")
        results.append({"steering_delay_s": delay, "elapsed_s": round(elapsed, 2), "wall_s": round(perf_counter() - wall, 2),
                        "maximum_error_m": round(maximum_error, 3), "maximum_heading_deg": round(math.degrees(maximum_heading), 3)})
    trigger_legal = profile.guard.legal_footprint(trigger_pose)
    if not trigger_legal or not profile.guard.can_stop(empty, trigger_pose, path, trigger_pose.v):
        raise ValueError("The archived tracking stop is not safe to downgrade after braking")
    begin = int(np.searchsorted(profile.cumulative, initial.s))
    nominal = profile.travel_time(profile.cumulative[begin:], profile.speed[begin:])
    model_penalty = max(0., max(item["elapsed_s"] for item in results) - nominal)
    return results, model_penalty


def paired_motion_replay(archive, task, ring):
    """Replay the two recorded timing gaps; archived pose rows have no dynamic obstacle stream."""
    rows = archive_frames(archive)
    reports = []
    body = ring.guard.body
    follow = L4FollowSurvey()
    section = follow.ring._locate_route(task.sections, task.elements[3])
    marking, _, _ = follow._follow_corridor(task, body, section)
    for index, element, marker, path in (
        (3, task.elements[2], "Position increment", ring.path),
        (4, task.elements[3], "跟车期间SDK定位或时间连续性失效", marking.path),
    ):
        trigger = next(i for i, row in enumerate(rows)
                       if row["element"] == element.name and marker in row["note"])
        previous, first, second = rows[trigger - 1:trigger + 2]
        poses = [pose_from_row(row, path) for row in (previous, first, second)]
        initial, delayed, recovered = poses
        dt = delayed.sim_t - initial.sim_t
        wall = float(first["sdk_receive_gap_ms"]) / 1000.
        travel = bounded_forward_increment(initial, delayed, dt, wall)
        if travel is None:
            raise ValueError(f"Element {index} delayed position was rejected")
        pair = MotionClockPair(delayed, travel, dt, initial.v, wall)
        dt = recovered.sim_t - delayed.sim_t
        travel = bounded_forward_increment(delayed, recovered, dt, float(second["sdk_receive_gap_ms"]) / 1000.)
        if travel is None or not pair.add(recovered, travel, dt, delayed.v):
            raise ValueError(f"Element {index} pose clock did not recover")
        for start, end in zip(poses, poses[1:]):
            steps = max(1, math.ceil(math.hypot(end.x - start.x, end.y - start.y) / .14))
            angle = _angle_difference(end.yaw, start.yaw)
            for i in range(steps + 1):
                fraction = i / steps
                midpoint = replace(start, x=start.x + (end.x - start.x) * fraction,
                                   y=start.y + (end.y - start.y) * fraction, yaw=start.yaw + angle * fraction)
                clear = (ring.guard.legal_footprint(midpoint) if index == 3 else
                         marking.pose_safe(body.corners(midpoint.x, midpoint.y, midpoint.yaw), body,
                                           (midpoint.x, midpoint.y, midpoint.yaw), on_approach=True))
                if not clear:
                    raise ValueError(f"Element {index} footprint between samples was rejected")
        if index == 3 and any(
            not ring.guard.can_stop(Data(obstacles=()), pose, path, pose.v, steering=float(row["steering_feedback"]))
            for pose, row in zip(poses[1:], (first, second))
        ):
            raise ValueError("Ring braking footprint was rejected after the timing gap")
        if index == 4 and any(
            not marking.stopping_envelope_safe(body, (pose.x, pose.y, pose.yaw), pose.v, 1., on_approach=True)
            for pose in poses[1:]
        ):
            raise ValueError("Following braking footprint was rejected after the timing gap")
        reports.append({"element": index, **pair.prior, "cumulative_distance_error_m": round(pair.error, 3)})
    return reports


def opening_window_replay(archive, opening):
    if opening is None:
        raise ValueError("The pinned candidate did not bind the opening controller")
    summary = json.loads((archive / "summary.json").read_bytes())
    observed = summary["acceptance"]["l4_clean_turn_trial"]["opening_straight"]
    first_t, last_t = observed["first_upshift"]["sim_t"], observed["yielded"]["sim_t"]
    samples = []
    for row in archive_frames(archive):
        if not first_t - .002 <= float(row["sim_t"]) <= last_t + .002:
            continue
        st = pose_from_row(row, opening.path)
        st = replace(st, a=float(row["a"]))
        car = Data(gear=GearMode[row["gear_feedback"]], length=opening.guard.body.length,
                   width=opening.guard.body.width, brake=float(row["brake_feedback"]))
        opening.prepare(Data(main_vehicle=car, obstacles=()), st, 1. / 30,
                        float(row.get("sdk_relative_age_ms") or 0.) / 1000., .16)
        samples.append({"t_s": st.sim_t, "target_mps": opening.target, "reserve_m": opening.reserve,
                        "veto": opening.reason})
        if len(samples) == 1 and opening.target is not None:
            opening.engaged = True
    opening.engaged = False
    if not samples or (samples[0]["target_mps"] == observed["first_upshift"]["target_mps"]
                       and any(sample["veto"] == "road_or_stop_line_in_reserve" for sample in samples[1:])):
        raise ValueError("The archived opening still initiates a pulse that immediately loses braking reserve")
    return samples


def junction_optical_replay(archive, task):
    """Recheck lamp association using original images and the separate full-rate motion archive."""
    directory = archive / "signal25_diagnostics"
    observations = [json.loads(line) for line in (directory / "observations.jsonl").read_text(encoding="utf-8").splitlines()]
    frames = {round(float(row["sim_t"]), 3): row for row in archive_frames(archive)}
    details = json.loads((archive / "summary.json").read_bytes())["acceptance"]
    junction = details["continuous_recovery_probe"]["follow_handoff"]["successor_junction"]
    road_id, lane_id = junction["junction_site"]["receiving_road_lane"]
    road = next(road for road in task.static.roads if road.id == road_id)
    lane = next(lane for lane in road.lanes if lane.id == lane_id)
    mouth, next_point = lane.path_points[:2]
    yaw = math.atan2(next_point.y - mouth.y, next_point.x - mouth.x)
    span = junction["last_release_sample"]["storage"]
    end = mouth.x + math.cos(yaw) * span, mouth.y + math.sin(yaw) * span
    left = -math.sin(yaw), math.cos(yaw)
    approach = Data(road_id=road.id, width=lane.width)
    sequence = {round(o["sim_t"], 3): o for o in observations if o["images"]}
    if not sequence or not sequence.keys() <= frames.keys():
        raise ValueError("A junction image has no actual synchronized pose row")
    witness = _L4StoppedCameraWitness()
    phase_frames = 0
    for t, row in frames.items():
        if not min(sequence) - 1. <= t <= max(sequence):
            continue
        st = VehicleState(float(row["x"]), float(row["y"]), -math.radians(float(row["yaw_deg"])),
                          float(row["yaw_deg"]), float(row["v"]), float(row["a"]), 0., 0., 0., t)
        car = Data(gear=GearMode[row["gear_feedback"]], throttle=float(row["throttle_feedback"]),
                   brake=float(row["brake_feedback"]), height=2.)
        raw = sequence.get(t)
        if raw is None:
            witness.observe(Data(main_vehicle=car), st, (), None, None, (), (), (), 0.)
            continue
        cams = [Data(**(item | {"position": Data(**item["position"]), "orientation": Data(**item["orientation"])}))
                for item in raw["ego_cameras"]]
        obstacles = [Data(**(item | {"type": Data(name=item["type_name"])})) for item in raw["obstacles_within_55m"]]
        groups = []
        for group in raw["traffic_light_groups"]:
            lights = []
            for item in group["traffic_lights"]:
                state = {key: Data(name={1: "RED", 2: "GREEN"}.get(item[key], "OTHER"))
                         for key in ("left_state", "straight_state", "right_state")}
                lights.append(Data(**(item | state | {"position": Data(**item["position"])})))
            groups.append(Data(traffic_lights=lights))
        msg = Data(main_vehicle=car, sensor=Data(ego_rgb_cams=cams), obstacles=obstacles, traffic_light_groups=groups)
        camera_samples = [Data(id=item["camera_id"], frame=cv2.imdecode(
            np.fromfile(directory / item["file"], dtype=np.uint8), cv2.IMREAD_COLOR)) for item in raw["images"]]
        light, mast = signal_mount(msg, approach, mouth.x, mouth.y, yaw)
        if witness.observe(msg, st, camera_samples, light, mast, (mouth.x, mouth.y), end, left, 1.29) is not None:
            phase_frames += 1
    if not witness.established or not phase_frames:
        raise ValueError("The archived junction images did not verify phase association with the new witness")
    return {"phase_verified_images": phase_frames, "image_count": len(sequence),
            "last_proof": witness.proof, "exit_clearance": "not_tested_from_sparse_images"}


def passing_handoff_replay(archive, task):
    summary = json.loads((archive / "summary.json").read_bytes())["acceptance"]
    natural = summary["continuous_recovery_probe"]["follow_handoff"]["settlement"]["natural_advances"][0]
    index = natural["to"] - 1
    element = task.elements[index]
    section = ConnectedRouteEntry._locate_route(task.sections, element)
    _, path, _, _ = section
    all_rows = archive_frames(archive)
    first = next(i for i, row in enumerate(all_rows) if row["element"] == element.name)
    rows = [all_rows[i] for i in (first - 1, first, first + 2, first + 3)]
    previous, pose, refreshed, active = [pose_from_row(row, path) for row in rows]
    recovery = L4Settlement(index)
    recovery.natural_source_pose = previous.x, previous.y
    car = Data(gear=GearMode.DRIVE, length=4.814, width=2.18, height=1.5,
               steering=float(rows[1]["steering_feedback"]), throttle=float(rows[1]["throttle_feedback"]),
               brake=float(rows[1]["brake_feedback"]))
    status = Data(sub_scene_name=element.name, end_point=element.end_point, used_time=0., time_limit=200.)
    msg = Data(main_vehicle=car, scene_status=status, obstacles=(), trajectory=[],
               sensor=Data(ego_rgb_cams=[], v2x_cams=[]))
    task.observed_index = index
    wait = recovery._natural_entry(None, task, msg, pose, 1.)
    if wait.failure or wait.vc.gear != GearMode.DRIVE or wait.vc.throttle or wait.vc.brake > .038:
        raise ValueError("A stale passing prefix forced a hard brake despite the checked forward corridor")
    obstruction = Data(id="replay-vehicle", type=ObstacleType.CAR, pos_x=pose.x + 7., pos_y=pose.y,
                       length=4.8, width=2.1, ori_z=0., vel_x=0., vel_y=0.)
    msg.obstacles = [obstruction]
    if handoff_corridor_clear(task, msg, pose, section, wait=True):
        raise ValueError("The passing handoff accepted an actual obstacle in the coasting corridor")
    msg.obstacles = ()
    # Supply a refreshed prefix from the public route. The original dynamic
    # prefix and full world obstacles were not retained in the frame archive.
    msg.trajectory = [point(*path.point_at(refreshed.s + i)) for i in range(16)]
    status.used_time = float(rows[2]["sdk_element_time_s"])
    armed = recovery._natural_entry(None, task, msg, refreshed, 1.066)
    drive = recovery.active
    if armed.failure or drive is None or not isinstance(drive.controller, L4DynamicOvertake):
        raise ValueError("The passing controller did not arm on the refreshed public prefix")
    status.used_time = float(rows[3]["sdk_element_time_s"])
    driven, refusal = drive.step(msg, active, 1.099)
    if driven.failure or refusal is not None or driven.vc.gear != GearMode.DRIVE or driven.vc.brake > .038:
        raise ValueError(f"The first active passing frame did not remain comfortable: {driven}")
    return {"entry_speed_mps": pose.v, "stale_prefix_brake": wait.vc.brake,
            "first_active_brake": driven.vc.brake, "rolling": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--approach-archive", type=Path, required=True)
    parser.add_argument("--settled-archive", type=Path, required=True)
    parser.add_argument("--timing-archive", type=Path)
    parser.add_argument("--turn-timing-archive", type=Path)
    parser.add_argument("--ring-timing-archive", type=Path)
    parser.add_argument("--paired-motion-archive", type=Path)
    parser.add_argument("--opening-archive", type=Path)
    parser.add_argument("--junction-archive", type=Path)
    parser.add_argument("--passing-handoff-archive", type=Path)
    args = parser.parse_args()
    archives = args.approach_archive, args.settled_archive
    summaries = [json.loads((archive / "summary.json").read_bytes())["acceptance"] for archive in archives]
    frames = [archive_frames(archive) for archive in archives]
    timing = (json.loads((args.timing_archive / "summary.json").read_bytes())["acceptance"]
              if args.timing_archive is not None else None)
    turn_timing = (json.loads((args.turn_timing_archive / "summary.json").read_bytes())["acceptance"]
                   if args.turn_timing_archive is not None else timing)
    ring_timing = (json.loads((args.ring_timing_archive / "summary.json").read_bytes())["acceptance"]
                   if args.ring_timing_archive is not None else None)
    static = static_geometry(archives[0])
    params = SceneParams(v_cruise=5.3, a_lat_max=1.5)
    task = L4CleanTurnTrial(RoutePath.from_route(static.route), static.sub_scenes[0].end_point, params, static=static,
                            high_speed_route=True, continue_after_turn=True, early_straight=True,
                            track_speed_cap=True, track_clearance_cap=True, verify_preturn_freshness=True)
    ring, side = prepare_roundabout_profile(task), prepare_road_profiles(task)[8]
    if isinstance(ring, str) or isinstance(side, str) or task.profile is None:
        raise ValueError(f"Could not prepare the live profiles: {ring if isinstance(ring, str) else side if isinstance(side, str) else task.route_trial}")
    previous = summaries[0]
    old_turn = previous["l4_clean_turn_trial"]["planned_time_s"]
    old_ring = previous["continuous_recovery_probe"]["roundabout_route"]["planned_time_s"]
    select = lambda i: (0 if i <= 9 else 1)
    results = {}
    for i, item in enumerate(static.sub_scenes, 1):
        source = select(i)
        event = summaries[source]["element_evidence"][i - 1]
        rows = [r for r in frames[source] if r["element"] == item.name]
        if not rows or event["sdk_name"] != item.name or event["hard_line_overlap_frames"]:
            raise ValueError(f"Element {i} lacks matching legal archived telemetry")
        if any(not all(math.isfinite(float(r[key])) for key in ("x", "y", "yaw_deg", "v", "sim_t")) for r in rows):
            raise ValueError(f"Element {i} has invalid motion in the archive")
        seconds = event["elapsed_s"]
        basis = event["outcome"]
        if i in (2, 3):
            profile, old = (task.profile, old_turn) if i == 2 else (ring, old_ring)
            seconds += profile.evidence["planned_time_s"] - old
            if i == 2 and turn_timing is not None:
                measured = turn_timing["element_evidence"][i - 1]["elapsed_s"]
                planned = turn_timing["l4_clean_turn_trial"]["planned_time_s"]
                seconds = max(seconds, measured + profile.evidence["planned_time_s"] - planned)
            if i == 3 and ring_timing is not None:
                event = ring_timing["element_evidence"][i - 1]
                if event["outcome"] == "sdk_advanced_after_checkpoint_proximity":
                    planned = ring_timing["continuous_recovery_probe"]["roundabout_route"]["planned_time_s"]
                    seconds = event["elapsed_s"] + profile.evidence["planned_time_s"] - planned
                else:
                    event = summaries[source]["element_evidence"][i - 1]
            basis = "new sweep-checked profile plus measured execution overhead"
        if i == 9:
            checks, tail_penalty = side_tail_replay(side, item.end_point, params, rows)
            seconds = side.evidence["planned_time_s"] + 8. + tail_penalty
            basis = "full sweep-checked profile plus launch and transition reserve and delayed tail replay"
            if timing is not None:
                latest = timing["element_evidence"][i - 1]
                if latest["outcome"] == "sdk_advanced_after_checkpoint_proximity":
                    old = timing["continuous_recovery_probe"]["follow_handoff"]["settlement"]["road_profiles"]["9"]
                    seconds = max(seconds, latest["elapsed_s"] + side.evidence["planned_time_s"] - old["planned_time_s"])
                    basis += " with complete-run overhead cross-check"
        if i == 6:
            basis = "existing checked refusal and successor handoff; no passing credit"
        if i == 12:
            basis = "same archived parking strategy and natural SDK end"
        ceiling = min(event["sdk_time_limit_s"], 175. if i == 9 else 180.)
        results[i] = {"frame_count": len(rows), "expected_s": round(seconds, 3), "ceiling_s": ceiling, "basis": basis}
    posted = [float(r["v_limit"]) for r in frames[0] if r["element"] == static.sub_scenes[8].name and r["v_limit"]]
    speed_limit = min(posted, default=SPEED_LIMIT_KMH / 3.6)
    if max(side.speed) >= speed_limit or any(r["expected_s"] >= r["ceiling_s"] for r in results.values()):
        raise ValueError(json.dumps(results, ensure_ascii=False))
    inputs = [path.name for path in archives]
    if args.timing_archive is not None:
        inputs.append(args.timing_archive.name)
    if args.turn_timing_archive is not None:
        inputs.append(args.turn_timing_archive.name)
    if args.ring_timing_archive is not None:
        inputs.append(args.ring_timing_archive.name)
    paired = []
    if args.paired_motion_archive is not None:
        inputs.append(args.paired_motion_archive.name)
        paired = paired_motion_replay(args.paired_motion_archive, task, ring)
    opening = []
    if args.opening_archive is not None:
        inputs.append(args.opening_archive.name)
        opening = opening_window_replay(args.opening_archive, task.opening_straight)
    junction = {}
    if args.junction_archive is not None:
        inputs.append(args.junction_archive.name)
        junction = junction_optical_replay(args.junction_archive, task)
    passing = {}
    if args.passing_handoff_archive is not None:
        inputs.append(args.passing_handoff_archive.name)
        passing = passing_handoff_replay(args.passing_handoff_archive, task)
    print(json.dumps({"archives": inputs, "elements": results, "side_tail": checks, "paired_motion": paired,
                      "junction_optics": junction, "passing_handoff": passing,
                      "opening_window": opening, "side_plan_s": side.evidence["planned_time_s"],
                      "side_limit_mps": speed_limit}, ensure_ascii=False))


if __name__ == "__main__":
    main()
