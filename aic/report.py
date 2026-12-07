"""自动化验收与评分分析：27 道场景登记表 + 计分板（best/avg/连续满分）。"""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BOARD = ROOT / "logs" / "scoreboard.json"

# (编号, 场景目录 key, 名称, 基础满分)；key 为 None 表示本地尚未下载该训练场景
SCENES: list[tuple[str, str | None, str, int]] = [
    ("01", "straight", "车辆直行", 100),
    ("02", "stop", "车辆停止", 100),
    ("03", "follow", "车辆跟随", 100),
    ("04", "emergencystop", "车辆紧急停止", 100),
    ("05", "rightangleturn", "直角转弯", 100),
    ("06", "uxingwan", "U 型弯", 100),
    ("07", "lianxuzhuanwan", "连续转弯", 100),
    ("08", "huanxingzhuanwan", "环形转弯", 100),
    ("09", "xiansuxingshi", "限速行驶", 100),
    ("10", "zadaoxingshi", "匝道行驶", 100),
    ("11", "cheliangbiandao", "车辆变道", 100),
    ("12", "fulushirushichu", "辅路驶入、驶出", 100),
    ("13", "huandaoshirushichu", "环岛驶入、驶出", 100),
    ("14", "zuocechedaochaoche", "左侧车道超车", 100),
    ("15", "fuzalukuangchaoche", "复杂路况超车", 200),
    ("16", "shangxiapotingche", "上下坡驻车", 200),
    ("17", "dingzilukoutongxing", "丁字路口通行", 200),
    ("18", "shizilukoutongxing", "十字路口通行", 200),
    ("19", "wubaohuzuozhuan", "无保护左转", 200),
    ("20", "youxingrenyouzhuan", "有行人右转", 200),
    ("21", "chunzhichedaoboche", "垂直车道泊车", 200),
    ("22", "pingxingchedaoboche", "平行车道泊车", 200),
    ("23", "yixingchedaoboche", "异形车道泊车", 200),
    ("24", "xiepoboche", "斜坡泊车", 200),
    ("25", "lvdengjinxing", "绿灯禁行", 200),
    ("26", "chelianghuiru", "车辆汇入", 100),
    ("27", "cheliangqiechu", "车辆切出", 100),
]
SMOOTH_BONUS = 10


def _load() -> dict:
    if BOARD.exists():
        return json.loads(BOARD.read_text(encoding="utf-8"))
    return {}


def _save(data: dict) -> None:
    BOARD.parent.mkdir(parents=True, exist_ok=True)
    BOARD.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def telemetry_status(summary: dict) -> str:
    evidence = summary.get("acceptance") or {}
    if evidence.get("complete") is True and evidence.get("requires_scenario_evidence"):
        if not evidence.get("full_footprint_lane_geometry_available") or evidence.get("traffic_rules_verified") is False:
            return "REAL_COMPLETE_RULES_UNVERIFIED"
        if evidence.get("full_footprint_line_overlap_frames"):
            return "REAL_COMPLETE_WITH_LINE_OVERLAP"
        return "REAL_COMPLETE"
    if (evidence.get("status") == "geometric_sequence_complete" or evidence.get("elements_completed", 0)
            or evidence.get("observed_left_lane") or evidence.get("observed_pass_clear")):
        return "REAL_PARTIAL"
    if summary.get("arrived") or evidence.get("position_error_m", float("inf")) <= 0.50:
        return "REAL_PARTIAL"
    return "REAL_FAILED" if summary.get("frames", 0) else "UNVERIFIED"


def record(summary: dict) -> dict:
    """把一轮真实运行结果写入计分板。"""
    data = _load()
    key = summary["scene"]
    ent = data.setdefault(key, {"runs": [], "status": "", "loss_reason": ""})
    ent["runs"].append({
        "ts": datetime.now().isoformat(timespec="seconds"),
        "score": summary.get("official_score"),
        "score_source": summary.get("score_source"),
        "tag": summary.get("tag"),
        "telemetry_status": telemetry_status(summary),
        "acceptance": summary.get("acceptance", {}),
        "time_s": summary.get("task_time_s"),
        "arrived": summary.get("arrived"),
        "a_over_5": summary.get("a_over_5"),
        "lane": summary.get("lane_cross_frames"),
        "min_gap": summary.get("min_gap_m"),
        "max_kmh": summary.get("max_speed_kmh"),
        "end_reason": summary.get("end_reason"),
        "dir": summary.get("artifacts", {}).get("dir"),
    })
    reasons = []
    evidence = summary.get("acceptance") or {}
    if evidence.get("requires_scenario_evidence") and not evidence.get("complete"):
        reasons.append("场景专用完成条件待验证")
    elif not summary.get("arrived"):
        reasons.append("未证实到达")
    if summary.get("a_over_5"):
        reasons.append(f"加速度超限 {summary['a_over_5']} 帧")
    overlap = evidence.get("full_footprint_line_overlap_frames", {})
    if overlap:
        reasons.append("车身线框重叠 " + ", ".join(f"{key} {count}帧" for key, count in overlap.items()))
    elif not evidence.get("full_footprint_lane_geometry_available") and summary.get("lane_cross_frames"):
        reasons.append(f"参考线偏差超阈 {summary['lane_cross_frames']} 帧")
    if "observed_overlap" in evidence:
        if evidence["observed_overlap"]:
            reasons.append("观测到车辆轮廓重叠")
    elif summary.get("min_gap_m") is not None and 0 <= summary["min_gap_m"] < 5.0:
        reasons.append(f"最小间距 {summary['min_gap_m']:.2f}m <5m")
    ent["loss_reason"] = "；".join(reasons) or "无"
    data[key] = ent
    _save(data)
    return ent


def _stat(key: str, ent: dict) -> dict:
    all_runs = ent.get("runs", [])
    runs = [r for r in all_runs if r.get("score") is not None]
    top = next((base + SMOOTH_BONUS for _, scene, _, base in SCENES if scene == key), float("inf"))
    if not runs:
        return {"best": None, "avg": None, "streak": 0, "n": len(all_runs)}
    scores = [r["score"] for r in runs]
    streak = 0
    for run in reversed(all_runs):
        score = run.get("score")
        if score is not None and score >= top:
            streak += 1
        else:
            break
    return {"best": max(scores), "avg": round(sum(scores) / len(scores), 1), "streak": streak, "n": len(all_runs)}


def render_markdown() -> str:
    data = _load()
    lines = [
        "| 编号 | 场景 | 基础满分 | 理论满分 | 当前最高分 | 平均分 | 连续满分次数 | 运行次数 | 状态 | 主要失分原因 |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- | :--- |",
    ]
    total_best = 0
    for sid, key, name, base in SCENES:
        top = base + SMOOTH_BONUS
        st = _stat(key, data.get(key, {})) if key else {"best": None, "avg": None, "streak": 0, "n": 0}
        ent = data.get(key, {}) if key else {}
        if st["best"] is None:
            latest = next(iter(reversed(ent.get("runs", []))), {})
            status = {
                "REAL_COMPLETE": "真实完成，官方待确认",
                "REAL_COMPLETE_RULES_UNVERIFIED": "真实完成，规则证据不全",
                "REAL_COMPLETE_WITH_LINE_OVERLAP": "真实完成，有线框重叠观测",
                "REAL_PARTIAL": "真实部分完成",
                "REAL_FAILED": "真实未完成",
                "UNVERIFIED": "未取得遥测",
            }.get(latest.get("telemetry_status"), "历史遥测待核验" if st["n"] else ("未开始" if key else "未下载"))
            best_s = avg_s = "-"
            streak = "-"
        else:
            best_s = f"{st['best']:.1f}"
            avg_s = f"{st['avg']:.1f}"
            streak = str(st["streak"])
            status = "已满分" if st["best"] >= top else ("可完成" if st["best"] >= base else "未达标")
            total_best += st["best"]
        reason = ent.get("loss_reason", "-") if key else "-"
        lines.append(f"| {sid} | {name} | {base} | {top} | {best_s} | {avg_s} | {streak} | {st['n']} | {status} | {reason} |")
    lines.append("")
    lines.append(f"**当前已实现总分：{total_best:.1f}**")
    return "\n".join(lines)


if __name__ == "__main__":
    print(render_markdown())
