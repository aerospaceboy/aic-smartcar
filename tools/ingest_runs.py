"""把 logs/runs 下所有 summary.json 汇入计分板，并打印 27 场景汇总表。"""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from aic import report

runs = Path(r"F:\aic智能驾驶\logs\runs")
existing = report._load()
for d in sorted(runs.iterdir()):
    f = d / "summary.json"
    if not f.is_file():
        continue
    s = json.loads(f.read_text(encoding="utf-8"))
    key = s.get("scene")
    if not key:
        continue
    # 只收录有官方得分的轮次（无得分记录会在表中显示为未计分）
    if s.get("official_score") is None:
        continue
    dirs = {r.get("dir") for r in existing.get(key, {}).get("runs", [])}
    if s.get("artifacts", {}).get("dir") in dirs:
        continue
    report.record(s)

print(report.render_markdown())
