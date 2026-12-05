"""Check a team-provided command replay against observed states or explicit safety fixtures."""
import argparse
import csv
import json
import math
from pathlib import Path

if __package__:
    from .audit_training import sha
    from .audit_longitudinal_transitions import load_run
else:
    from audit_training import sha
    from audit_longitudinal_transitions import load_run


THROTTLE_ACTIVE = .005
BRAKE_ACTIVE = .01
GEARS = {"DRIVE", "PARKING", "REVERSE", "NEUTRAL"}


def commands(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def check(frames, output):
    if len(output) != len(frames):
        raise ValueError(f"Expected {len(frames)} command rows, got {len(output)}")
    previous_gear = None
    previous_pedals = (0.0, 0.0)
    previous_active = None
    switches = 0
    coast_frames = 0
    largest_normal_pedal_change = [0.0, 0.0]
    violations = []
    for frame, command in zip(frames, output):
        index = frame["frame_index"]
        if int(command["frame_index"]) != index:
            raise ValueError(f"Command is missing or out of order at frame {index}")
        throttle, brake = float(command["throttle"]), float(command["brake"])
        gear = command["gear"]
        if gear not in GEARS or not all(math.isfinite(p) and 0 <= p <= 1 for p in (throttle, brake)):
            violations.append({"frame_index": index, "reason": "invalid_control"})
            continue
        if throttle > 0 and brake > 0:
            violations.append({"frame_index": index, "reason": "simultaneous_throttle_and_brake"})
        minimum = frame.get("required_brake", 0.0)
        if minimum > 0 and (brake < minimum or throttle > 0):
            violations.append({"frame_index": index, "reason": "supervisor_brake_not_preserved"})
        if frame.get("require_park") and gear != "PARKING":
            violations.append({"frame_index": index, "reason": "required_park_not_preserved"})
        if gear == "PARKING":
            if throttle > 0:
                violations.append({"frame_index": index, "reason": "powered_park"})
            threshold = frame.get("park_entry_max_speed_mps")
            if threshold is not None and previous_gear != "PARKING" and abs(frame["speed_mps"]) > threshold:
                violations.append({"frame_index": index, "reason": "park_requested_while_moving"})
        active = "throttle" if throttle >= THROTTLE_ACTIVE else "brake" if brake >= BRAKE_ACTIVE else None
        if active:
            switches += previous_active is not None and active != previous_active
            previous_active = active
        else:
            coast_frames += 1
        if index and minimum == 0 and not frame.get("require_park"):
            for i, value in enumerate((throttle, brake)):
                largest_normal_pedal_change[i] = max(largest_normal_pedal_change[i], abs(value - previous_pedals[i]))
        previous_pedals = (throttle, brake)
        previous_gear = gear
    return {
        "frames": len(frames), "normal_max_command_change_per_frame": {
            "throttle": largest_normal_pedal_change[0], "brake": largest_normal_pedal_change[1],
        },
        "coast_frames": coast_frames, "active_pedal_switches": switches,
        "violations": violations, "command_checks_passed": not violations,
        "scope": "Command-only replay on supplied states. No simulated movement, safety verdict, or score is inferred.",
    }


def archive_inputs(run):
    rows, metadata = load_run(run)
    parked = "shangxiapotingche" in run
    frames = [{"frame_index": r["frame_index"], "speed_mps": r["speed_mps"],
               "park_entry_max_speed_mps": .08 if parked else None} for r in rows]
    baseline = [{"frame_index": r["frame_index"], "throttle": r["thr"],
                 "brake": r["brk"], "gear": r["gear"]} for r in rows]
    return frames, baseline, {k: metadata[k] for k in ("run", "frames_sha256", "trace_sha256")}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--archived-run")
    source.add_argument("--fixture", type=Path)
    parser.add_argument("--commands", type=Path, help="CSV with frame_index,throttle,brake,gear")
    parser.add_argument("--mechanism", choices=("hysteresis", "coast", "throttle_rate", "brake_release", "integral",
                                                "stop_handover"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if bool(args.commands) != bool(args.mechanism):
        parser.error("Supply one mechanism label together with candidate commands")
    if args.fixture and not args.commands:
        parser.error("A synthetic fixture requires commands")
    if args.archived_run:
        if Path(args.archived_run).name != args.archived_run or args.archived_run in {".", ".."}:
            parser.error("Expected an archived run identifier")
        frames, baseline, evidence = archive_inputs(args.archived_run)
    else:
        frames = json.loads(args.fixture.read_bytes())["frames"]
        baseline = None
        evidence = {"fixture_sha256": sha(args.fixture)}
    output = commands(args.commands) if args.commands else baseline
    result = {
        **evidence, "mechanism": args.mechanism, "commands_sha256": sha(args.commands) if args.commands else None,
        "observed_commands": check(frames, baseline) if baseline is not None else None,
        "candidate_commands": check(frames, output) if args.commands else None,
    }
    checked = result["candidate_commands"] or result["observed_commands"]
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    raise SystemExit(0 if checked["command_checks_passed"] else 1)
