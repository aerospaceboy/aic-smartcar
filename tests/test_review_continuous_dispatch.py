import csv
import hashlib
import json

import pytest

from tools.review_continuous_dispatch import Archive


def _archive(path, order, ids):
    semantics = {"west": ("repeat", (0., 0.), (10., 0.)),
                 "east": ("repeat", (10., 0.), (20., 0.)),
                 "middle": ("curve", (20., 0.), (30., 0.))}
    name, start, goal = semantics[order[0]]
    target_name, target_start, target_goal = semantics[order[1]]
    old = [[start[0] + i, 0., 0.] for i in range(4)]
    new = [[target_start[0] + i, 0., 0.] for i in range(4)]
    hash_points = lambda points: hashlib.sha256(json.dumps(points, separators=(",", ":")).encode()).hexdigest()
    old_hash, new_hash = hash_points(old), hash_points(new)
    identity = lambda n, p: {"name": n, "checkpoint_xy": p}
    sdk_pose = lambda n, p, t, at: {"sdk_element": n, "sdk_checkpoint_xy": p, "elapsed_s": t, "xy_m": at, "yaw_deg": 0.}
    report = {"scene": "fixture", "acceptance": {"element_evidence": [
        {"index": ids[k], "sdk_name": semantics[k][0], "sdk_start_xy": semantics[k][1], "sdk_checkpoint_xy": semantics[k][2],
         "entry": {"elapsed_s": 0. if k == order[0] else .1} if k in order[:2] else None}
        for k in reversed(order)], "continuous_recovery_probe": {
            "action": "skip", "sdk_calls": 1, "request_frame_send_completed": True,
            "request_pose": sdk_pose(name, goal, .05, start), "confirmation_pose": sdk_pose(target_name, target_goal, .1, start),
            "target_sdk_name": target_name, "target_checkpoint_xy": target_goal,
            "trajectory_snapshots": {old_hash: old, new_hash: new}, "route_samples": [
                {**sdk_pose(target_name, target_goal, .1, start), "trajectory_sha256": old_hash},
                {**sdk_pose(target_name, target_goal, .5, target_start), "trajectory_sha256": new_hash}]}}}
    route = [[x, 0] for x in range(31)]
    geometry = {"route_xy": route, "sub_scenes": [
        {"id": ids[k], "name": semantics[k][0], "start_xyz": semantics[k][1], "end_xyz": semantics[k][2]} for k in order]}
    for fn, data in (("summary.json", report), ("continuous_geometry.json", geometry)):
        (path / fn).write_text(json.dumps(data), encoding="utf-8")
    rows = []
    for t, label, pos, clock in ((0., name, start, 1.), (.05, name, start, 1.05), (.1, target_name, start, 0.),
                                 (.5, target_name, target_start, .4)):
        rows.append(dict(element=label, sim_t=t, element_t=clock, element_time_limit=10., s=pos[0],
                         x=pos[0], y=pos[1], v=0, gear_feedback="PARKING", throttle_feedback=0, brake_feedback=1))
    with (path / "frames.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return identity(name, goal), identity(target_name, target_goal)


@pytest.mark.parametrize("order,ids", [
    (("west", "east", "middle"), {"west": 99, "east": -2, "middle": 9}),
    (("east", "middle", "west"), {"west": 0, "east": 801, "middle": 2}),
])
def test_skip_binds_public_order_and_position_not_display_number(tmp_path, order, ids):
    before, after = _archive(tmp_path, order, ids)
    replay = Archive(tmp_path)
    requested = {"t_s": .05, "action": "skip", "element": before, "target": after}
    wrong = dict(requested, target=before)
    result = replay.report([requested, wrong])
    assert [r["evidence_review_passed"] for r in result["participant_actions"]] == [True, False]
    assert result["observed_requests"][0]["checks"]["observed_matching_ack"]
    assert [r["new_public_trajectory_verified"] for r in result["route_samples"]] == [False, True]
    assert result["training_rule_effect"]["whole_scenario_time_bonus_eligible"] is False


def test_lamp_on_opposite_road_and_missing_fresh_clearance_do_not_pass(tmp_path):
    _, dst = _archive(tmp_path, ("west", "east", "middle"), {"west": 1, "east": 2, "middle": 3})
    replay = Archive(tmp_path)
    replay.acceptance["signal_wait_25"] = {"approach_road_id": "ego"}
    sdk = {"frame_id": 7, "sim_t": .5, "approach_road_id": "ego", "front_to_line_m": 1.5,
           "traffic_light_groups": [{"id": "g", "traffic_lights": [{"id": "head", "road_id": "other", "straight_state": 2}]}]}
    replay.junction_frames.append(sdk)
    action = {"t_s": .5, "action": "enter_junction", "element": dst}
    checks = replay.report([action])["participant_actions"][0]["checks"]
    assert not checks["fresh_own_straight_green"] and not checks["fresh_positive_exit_clearance"]
    sdk["traffic_light_groups"][0]["traffic_lights"][0]["road_id"] = "ego"
    replay.acceptance["traffic_gate_samples"] = [{"frame_id": 6, "approach_road_id": "ego", "sdk_element": dst["name"],
        "sdk_checkpoint_xy": dst["checkpoint_xy"], "exit_clearance_verified": True, "crossing_conflict_clearance_verified": True}]
    row = replay.report([action])["participant_actions"][0]
    assert row["traffic_observation"]["same_road_candidates"][0]["straight_state"] == 2
    assert not row["checks"]["fresh_own_straight_green"] and not row["checks"]["fresh_positive_crossing_clearance"]
    replay.acceptance["traffic_gate_samples"][0]["frame_id"] = 7
    replay.recovery["verified_entry_lane"] = {"min_border_clearance_m": .25}
    row = replay.report([action])["participant_actions"][0]
    assert row["checks"]["fresh_positive_exit_clearance"] and row["checks"]["fresh_positive_crossing_clearance"]
    assert not row["checks"]["ego_signal_binding_verified"] and not row["evidence_review_passed"]

    source = tmp_path / "public_binding.md"
    source.write_text("Fixture for a participant review of the controlling straight head.", encoding="utf-8")
    digest = hashlib.sha256(json.dumps(sdk, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    witness = {"run": tmp_path.name, "frame_id": sdk["frame_id"], "public_frame_sha256": digest,
               "approach_road_id": "ego", "sdk_element": dst["name"], "sdk_checkpoint_xy": dst["checkpoint_xy"],
               "action": "enter_junction", "movement": "straight", "signal_group_id": "g", "signal_id": "head",
               "source": {"kind": "participant_public_camera_review", "file": source.name, "review_basis": "Fixture",
                          "sha256": hashlib.sha256(source.read_bytes()).hexdigest()}}
    replay.signal_bindings = [dict(witness, action="resume")]
    assert not replay.report([action])["participant_actions"][0]["evidence_review_passed"]
    replay.signal_bindings = [dict(witness, movement="left")]
    assert not replay.report([action])["participant_actions"][0]["evidence_review_passed"]
    replay.signal_bindings = [witness]
    assert replay.report([action])["participant_actions"][0]["evidence_review_passed"]
    source.write_text("Different unverified bytes.", encoding="utf-8")
    assert not replay.report([action])["participant_actions"][0]["evidence_review_passed"]


def test_resume_fails_closed_if_same_element_clock_restarts_after_route_capture(tmp_path):
    _, dst = _archive(tmp_path, ("west", "east", "middle"), {"west": 1, "east": 2, "middle": 3})
    replay = Archive(tmp_path)
    replay.recovery["verified_entry_lane"] = {"min_border_clearance_m": .25}
    last_frame = replay.frames[-1]
    replay.frames.extend([dict(last_frame, t=.55, used=.45), dict(last_frame, t=.6, used=0.),
                          dict(last_frame, t=.66, used=.06)])
    replay.times = [frame["t"] for frame in replay.frames]
    before = {"t_s": .55, "action": "resume", "element": dst}
    after = dict(before, t_s=.66)
    reviewed = replay.report([before, after])["participant_actions"]
    assert reviewed[0]["evidence_review_passed"]
    assert reviewed[1]["checks"]["active_public_element"]
    assert not reviewed[1]["checks"]["fresh_route_after_reentry"]
    assert not reviewed[1]["evidence_review_passed"]


def test_resume_needs_current_park_feedback_after_new_route(tmp_path):
    _, dst = _archive(tmp_path, ("west", "east", "middle"), {"west": 1, "east": 2, "middle": 3})
    replay = Archive(tmp_path)
    replay.recovery["verified_entry_lane"] = {"min_border_clearance_m": .25}
    stopped = replay.frames[-1]
    replay.frames.append(dict(stopped, t=.55, used=.45, speed=2.9))
    replay.times = [frame["t"] for frame in replay.frames]
    resume = {"action": "resume", "element": dst}
    early, stationary, moving = replay.report([dict(resume, t_s=time) for time in (.49, .5, .55)])["participant_actions"]
    assert not early["checks"]["feedback_precedes_action"] and not early["evidence_review_passed"]
    assert stationary["evidence_review_passed"]
    assert moving["checks"]["fresh_route_after_reentry"] and not moving["checks"]["park_feedback_at_resume"]
    assert not moving["evidence_review_passed"]
