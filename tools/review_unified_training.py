"""Verify that named training runs used the same source, then list independent score evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def digest(data):
    return hashlib.sha256(data).hexdigest()


def inspect(revision, runs):
    commit = subprocess.check_output(["git", "rev-parse", "--verify", revision + "^{commit}"],
                                     cwd=ROOT, text=True).strip()
    records = []
    observed_sources = None
    for run in runs:
        if Path(run).name != run:
            raise ValueError("Expected a run-directory name")
        folder = ROOT / "logs/runs" / run
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        files = summary["code_file_sha256"]
        if observed_sources is None:
            names = subprocess.check_output(["git", "ls-tree", "--name-only", "-r", commit, "aic", "run_scene.py"],
                                            cwd=ROOT, text=True).splitlines()
            expected = {p for p in names if p == "run_scene.py" or (p.endswith(".py") and p.count("/") == 1)}
            if files.keys() != expected:
                raise ValueError("Run source snapshot has a different file set from the candidate")
            for name, recorded in files.items():
                blob = subprocess.check_output(["git", "show", commit + ":" + name], cwd=ROOT)
                lf = blob.replace(b"\r\n", b"\n")
                if recorded not in {digest(blob), digest(lf), digest(lf.replace(b"\n", b"\r\n"))}:
                    raise ValueError(f"{run} differs from candidate in {name}")
            observed_sources = files
        elif files != observed_sources:
            raise ValueError(f"{run} has different actual source bytes")
        screenshot = folder / "result.jpg"
        image_sha = digest(screenshot.read_bytes()) if screenshot.exists() else None
        score = summary["official_score"]
        evidence = "Player.log" if score is not None else None
        if score is not None:
            log = (folder / "Player.log").read_text(encoding="utf-8", errors="replace")
            totals = re.findall(r"总分\s*[:：]\s*(-?\d+(?:\.\d+)?)", log)
            if not totals or float(totals[-1]) != score:
                raise ValueError(f"{run} has no matching terminal score in Player.log")
        if (folder / "ui_confirmation.json").exists():
            receipt = json.loads((folder / "ui_confirmation.json").read_text(encoding="utf-8"))
            if (not image_sha or receipt["ui_sha256"] != image_sha or receipt["run"] != run
                    or receipt["scene"] != summary["scene"] or receipt["revision"] != summary["code_revision"]
                    or not receipt["participant_reply"].strip() or score not in (None, receipt["score"])):
                raise ValueError(f"{run} has an inconsistent confirmation receipt")
            score, evidence = receipt["score"], "ui_confirmation.json"
        a = summary["acceptance"]
        records.append(dict(run=run, scene=summary["scene"], launch_head=summary["code_revision"],
                            sdk_event=summary["settlement"]["sdk_event"], seconds=summary["task_time_s"],
                            settings=summary["run_settings"], launch=summary["launch"],
                            local_arrival=summary["arrived"], parking_complete=a.get("complete"),
                            body_margin_m=a.get("footprint_margin_m"), min_obstacle_m=a.get("min_obstacle_clearance_m"),
                            hold_s=a.get("hold_s"), line_frames=a.get("full_footprint_line_overlap_frames"),
                            score=score, evidence=evidence, result_image_sha256=image_sha))
    return dict(candidate_commit=commit,
                common_source_sha256=digest(json.dumps(observed_sources, sort_keys=True).encode()),
                scope="Same actual Python source bytes, per-run settings. Separate runs; no formal score.",
                runs=records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("runs", nargs="+")
    args = parser.parse_args()
    report = json.dumps(inspect(args.revision, args.runs), indent=2, ensure_ascii=False) + "\n"
    if args.output:
        args.output.write_text(report, encoding="utf-8")
    else:
        print(report, end="")
