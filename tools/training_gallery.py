"""Build an offline index of original SDK-end training captures for review."""
import csv
import hashlib
import json
from collections import defaultdict
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def gallery():
    with (ROOT/"SCOREBOARD.csv").open(encoding="utf-8-sig") as f:
        labels = {r["scene"]: r["编号"]+" "+r["名称"] for r in csv.DictReader(f)}
    groups = defaultdict(list)
    for jpg in (ROOT/"logs/runs").glob("*/result.jpg"):
        directory = jpg.parent
        s = json.loads((directory/"summary.json").read_text(encoding="utf-8"))
        receipt = directory/"ui_confirmation.json"
        prefix = "runs/"+escape(directory.name)+"/"
        h = hashlib.sha256(jpg.read_bytes()).hexdigest()
        code = escape(s["code_revision"][:7])
        group, proof = "待核图", ""
        if receipt.is_file():
            r = json.loads(receipt.read_text(encoding="utf8"))
            if (r["ui_sha256"] != h or r["run"] != directory.name or
                    r["revision"] != s["code_revision"] or not r["participant_reply"]):
                raise ValueError("UI evidence mismatch at "+directory.name)
            group = "参赛者已确认"
            proof = f'<a href="{prefix}ui_confirmation.json">{r["score"]:g} 分</a>'
        elif s.get("official_score") is not None:
            group = "日志记录"
            proof = f'<a href="{prefix}Player.log">{s["official_score"]:g} 分</a>'
        label = escape(labels[s["scene"]])
        card = (f'<article><b>{label}</b> {proof}<a class="view" href="{prefix}result.jpg">'
                f'<img src="{prefix}result.jpg" alt="{label}训练结束原图"></a>'
                f'<a href="{prefix}summary.json">{directory.name[:6]} · {code}</a>'
                f' · <a href="{prefix}frames.csv">遥测</a></article>')
        groups[group].append((label, card))
    body = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>AIC 训练结束画面</title>
<style>body{font:16px system-ui;background:#f4f5f8;color:#18223c;margin:2em}
section{display:grid;gap:14px;grid-template-columns:repeat(auto-fill,minmax(260px,1fr))}
article{background:white;border-radius:12px;padding:14px}a{color:#1154a3}
.view{display:block;height:145px;overflow:hidden;position:relative;margin:10px 0;border-radius:6px}
img{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);width:1280px}</style>
<h1>AIC 训练结束画面</h1>
<p>点击画面查看未裁剪原图，点击轮次查看代码指纹与 SDK 结束事件。训练分按场景取最高值，重复轮次不累加。仅确认训练得分，不替代动作、交通规则、稳定性或正式赛成绩。</p>"""
    for group in ("待核图", "参赛者已确认", "日志记录"):
        if groups[group]:
            body += f"<h2>{group}</h2><section>"+"".join(c for _, c in sorted(groups[group]))+"</section>"
    (ROOT/"logs/training_ui.html").write_text(body+"</html>", encoding="utf8")
    print({k:len(v) for k,v in groups.items()})


if __name__ == "__main__":
    gallery()
