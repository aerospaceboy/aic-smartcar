"""Measure the uninterrupted end of a scene-23 parking run from public SDK frames."""
import argparse
import csv
import json
import math
from pathlib import Path


def measure(folder):
    summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    slot = summary["acceptance"]["slot"]
    length, width = summary["acceptance"]["body"]
    cosine, sine = math.cos(slot["psi"]), math.sin(slot["psi"])
    starts = {"inside": None, "stationary": None, "stationary_P": None}
    previous = None
    traveled = 0.0
    frames = 0
    exact_frames = 0
    peak_hold_gap = 0.0
    max_accel_difference = 0.0

    with (folder / "frames.csv").open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            timestamp, x, y, yaw, speed, logged_accel = (
                float(row[key]) for key in (
                    "sdk_time_s", "sdk_x_m", "sdk_y_m", "sdk_yaw",
                    "sdk_speed_mps", "raw_acceleration_mps2",
                )
            )
            dx, dy = x - slot["x"], y - slot["y"]
            along, across = cosine * dx + sine * dy, -sine * dx + cosine * dy
            angle = yaw - slot["psi"]
            c, s = abs(math.cos(angle)), abs(math.sin(angle))
            inside = (2 * abs(along) + length * c + width * s <= slot["length"]
                      and 2 * abs(across) + length * s + width * c <= slot["width"])
            delta = timestamp - previous[0] if previous is not None else None
            # A missing interval of more than two nominal frames splits the observation.
            continuous = delta is not None and 0 < delta <= 2.1 / 30
            if not continuous:
                starts = dict.fromkeys(starts)
            if previous is not None:
                traveled += math.hypot(x - previous[2], y - previous[3])
                if delta > 0:
                    derived = (speed - previous[1]) / delta
                    max_accel_difference = max(max_accel_difference, abs(derived - logged_accel))
            quiet = (inside and continuous and speed == 0.0
                     and previous[1] == 0.0 and logged_accel == 0.0)
            flags = {"inside": inside, "stationary": quiet,
                     "stationary_P": quiet and row["gear_feedback"] == "PARKING"}
            if quiet and starts["stationary"] is not None:
                exact_frames += 1
                peak_hold_gap = max(peak_hold_gap, delta)
            else:
                exact_frames = int(quiet)
                peak_hold_gap = 0.0
            for key, active in flags.items():
                if active:
                    if starts[key] is None:
                        starts[key] = timestamp
                else:
                    starts[key] = None
            frames += 1
            previous = (timestamp, speed, x, y)

    if not frames:
        raise ValueError(f"Empty telemetry in {folder}")
    durations = {key + "_s": previous[0] - start if start is not None else 0.0
                 for key, start in starts.items()}
    return {
        **durations,
        "five_seconds_measured": durations["stationary_s"] >= 5.0,
        "last_stationary_frames": exact_frames,
        "max_terminal_frame_interval_s": peak_hold_gap,
        "max_speed_difference_accel_error_mps2": max_accel_difference,
        "actual_gnss_path_m": traveled,
        "sdk_last_time_s": previous[0],
        "frames": frames,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(measure(args.run), indent=2, allow_nan=False))
