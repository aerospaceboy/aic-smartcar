"""Summarize the boundary-speed annotation and issued controls from recorded CSVs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def review(folder):
    csv_path = folder / "frames.csv"
    summary = json.loads((folder / "summary.json").read_bytes())
    with csv_path.open(encoding="utf-8-sig", newline="") as source:
        rows = list(csv.DictReader(source))
    flagged = [r for r in rows if "边界限速" in r["note"]]
    driven = [r for r in flagged if float(r["v"]) > float(r["v_target"]) and float(r["thr"]) > 0.01]
    def sample(row):
        return {k: row[k] for k in ("sim_t", "s", "v", "v_target", "thr", "brk", "steer", "note", "boundary_overlap")}
    return {
        "run": folder.name, "scene": summary["scene"], "revision": summary.get("code_revision"),
        "csv_sha256": hashlib.sha256(csv_path.read_bytes()).hexdigest(),
        "frames": len(rows), "annotated_frames": len(flagged),
        "above_reported_speed_and_throttle_over_0_01": len(driven),
        "first_such_frame": sample(driven[0]) if driven else None,
        "overlap_during_annotation": sum(bool(r["boundary_overlap"].strip()) for r in flagged),
        "max_annotated_speed_mps": max((float(r["v"]) for r in flagged), default=None),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    values = [review(folder) for folder in args.folders]
    args.output.write_text(json.dumps(values, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
