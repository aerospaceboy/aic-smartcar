"""Register training scores from a participant-confirmed UI or an attributed Player.log."""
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
from tools.audit_training import SCORE_LINE


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def register(run, score, confirmation=None, *, from_player_log=False):
    if Path(run).name != run or (not from_player_log and not (confirmation or "").strip()):
        raise ValueError("需要原始运行名和对应来源")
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
    entry = {"run": run, "scene": s["scene"], "revision": s["code_revision"], "score": score}
    if from_player_log:
        raw = (folder / "Player.log").read_bytes()
        totals = SCORE_LINE.findall(raw.decode("utf-8", errors="replace"))
        if (not totals or float(totals[-1]) != score or s["official_score"] != score
                or "Player.log" not in str(s.get("score_source"))):
            raise ValueError("本轮日志、摘要与请求登记的训练分不一致")
        source = s["score_source"]
        entry.update(source=source, log_sha256=hashlib.sha256(raw).hexdigest())
        registry = "training_log_confirmations"
    else:
        source = "参赛者人工确认训练结束界面"
        entry.update(source=source, ui_sha256=hashlib.sha256(result.read_bytes()).hexdigest(),
                     participant_reply=confirmation)
        receipt = folder / "ui_confirmation.json"
        if receipt.exists() and read(receipt) != entry:
            raise ValueError("已有不同的确认记录")
        save(receipt, entry)
        registry = "training_ui_confirmations"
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
        status = "OFFICIAL_SCORED" if score > 0 else "OFFICIAL_ZERO"
        overlap = s["acceptance"].get("full_footprint_line_overlap_frames")
        row.update({"官方得分":score, "状态":status, "用时s":s["task_time_s"],
                    "路长m":s["route_length_m"], "压线":sum(overlap.values()) if overlap is not None else "",
                    "a>5":s["a_over_5"], "a_min":s["a_min"],
                    "验收说明":run+" "+source+"；动作与交通证据见逐轮档案，未判稳定"})
        for item in q["tasks"]:
            if item["scene"] == s["scene"]:
                item.update(status=status, official=score, evidence=run, verification=row["验收说明"])
    q["official_total"] = sum(float(r["官方得分"] or 0) for r in rows if r["编号"].isdigit())
    q["continuous_training_total"] = sum(float(r["官方得分"] or 0) for r in rows if r["编号"].startswith("L"))
    q["counts"] = dict(Counter(t["status"] for t in q["tasks"] if t["id"].isdigit()))
    q["updated"] = datetime.now().isoformat(timespec="seconds")
    q.setdefault(registry, {})[run] = entry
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
    method = parser.add_mutually_exclusive_group(required=True)
    method.add_argument("--participant-reply")
    method.add_argument("--from-player-log", action="store_true")
    args = parser.parse_args()
    register(args.run, args.score, args.participant_reply, from_player_log=args.from_player_log)
