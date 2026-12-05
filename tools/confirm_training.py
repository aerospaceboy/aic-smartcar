"""Register participant-confirmed training UI scores, never inferred telemetry."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from aic import report


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def register(run, score, confirmation):
    if not confirmation.strip() or Path(run).name != run:
        raise ValueError("需要原始运行名和参赛者确认记录")
    folder = ROOT / "logs/runs" / run
    result = folder / "result.jpg"
    s = read(folder / "summary.json")
    board = ROOT / "SCOREBOARD.csv"
    queue = ROOT / "TASK_QUEUE.json"
    q = read(queue)
    with board.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    row = next(r for r in rows if r["scene"] == s["scene"])
    ceiling = float(row["理论满分"]) if row["理论满分"] else math.inf
    if (not (row["编号"].isdigit() or row["编号"].startswith("L"))
            or not s["code_revision"] or s["settlement"]["sdk_event"] != "platform_end"
            or not math.isfinite(score) or not 0 <= score <= ceiling
            or s["official_score"] not in (None, score)):
        raise ValueError("结束事件、版本或成绩不匹配")
    source = "参赛者人工确认训练结束界面"
    entry = {"run": run, "scene": s["scene"], "revision": s["code_revision"],
             "ui_sha256": hashlib.sha256(result.read_bytes()).hexdigest(),
             "score": score, "source": source, "participant_reply": confirmation}
    receipt = folder / "ui_confirmation.json"
    if receipt.exists() and read(receipt) != entry:
        raise ValueError("已有不同的确认记录")
    save(receipt, entry)
    # Keep the original SDK summary and nullable Player.log score intact.
    data = report._load()
    existing = [r for r in data.get(s["scene"], {}).get("runs", [])
                if r.get("dir") == s["artifacts"]["dir"]]
    if not existing:
        report.record(dict(s, official_score=score, score_source=source))
        data = report._load()
        existing = [data[s["scene"]]["runs"][-1]]
    for record in existing:
        record.update(score=score, score_source=source, revision=s["code_revision"])
    report._save(data)
    if score >= float(row["官方得分"] or 0):
        status = "OFFICIAL_PASS" if score > 0 else "OFFICIAL_ZERO"
        if score > 0 and row["编号"].startswith("L"):
            status = "OFFICIAL_SCORED"
        overlap = s["acceptance"].get("full_footprint_line_overlap_frames")
        row.update({"官方得分":score, "状态":status, "用时s":s["task_time_s"],
                    "路长m":s["route_length_m"], "压线":sum(overlap.values()) if overlap is not None else "",
                    "a>5":s["a_over_5"], "a_min":s["a_min"],
                    "验收说明":run+" 参赛者核对训练UI；动作与交通证据见逐轮档案，未判稳定"})
        for item in q["tasks"]:
            if item["scene"] == s["scene"]:
                item.update(status=status, official=score, evidence=run)
    q["official_total"] = sum(float(r["官方得分"] or 0) for r in rows if r["编号"].isdigit())
    q["continuous_training_total"] = sum(float(r["官方得分"] or 0) for r in rows if r["编号"].startswith("L"))
    q["counts"] = dict(Counter(t["status"] for t in q["tasks"] if t["id"].isdigit()))
    q["updated"] = datetime.now().isoformat(timespec="seconds")
    q.setdefault("training_ui_confirmations", {})[run] = entry
    with board.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    save(queue, q)
    print(run, score, q["official_total"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument("score", type=float)
    parser.add_argument("--participant-reply", required=True)
    args = parser.parse_args()
    register(args.run, args.score, args.participant_reply)
