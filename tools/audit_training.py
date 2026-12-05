"""Build a read-only evidence audit for the 17 selected basic training scenes."""

from __future__ import annotations

import argparse
import ast
import csv
import hashlib
import json
import math
import os
import re
import tempfile
from collections import defaultdict
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "logs" / "runs"
DEFAULT_OUTPUT = ROOT / "logs" / "training_audit.csv"
# The rule references below are physical PDF page numbers from the supplied copy.
RULES = {
    "03": ("follow", "车辆跟随", "6", 100, "到达终点；跟车中心间距5m"),
    "04": ("emergencystop", "车辆紧急停止", "6–7", 100, "跟车后距前车中心5m停稳保持5s"),
    "05": ("rightangleturn", "直角转弯", "7", 100, "沿3m半径直角弯到达终点"),
    "06": ("uxingwan", "U型弯", "7", 100, "沿50m半径U型弯到达终点"),
    "07": ("lianxuzhuanwan", "连续转弯", "7–8", 100, "通过多个急弯到达终点"),
    "09": ("xiansuxingshi", "限速行驶", "8", 200, "按标志限速行驶并到达终点"),
    "10": ("zadaoxingshi", "匝道行驶", "8", 200, "驶出原车道并进入匝道"),
    "11": ("cheliangbiandao", "车辆变道", "9", 200, "变道到不同于起点的目标车道"),
    "12": ("fulushirushichu", "辅路驶入驶出", "9", 200, "经隔离带辅路进出；终点在辅路"),
    "13": ("huandaoshirushichu", "环岛驶入驶出", "9", 200, "驶入并驶出环岛；终点位于主车道"),
    "17": ("dingzilukoutongxing", "丁字路口通行", "10–11", 200, "有其他交通参与者的无信号丁字路口通行"),
    "18": ("shizilukoutongxing", "十字路口通行", "11", 200, "有车有灯的十字路口；红灯时车头距停止线0–3m停车"),
    "19": ("wubaohuzuozhuan", "无保护左转", "11", 200, "按无保护左转题意通行；核对信号和其他交通参与者"),
    "20": ("youxingrenyouzhuan", "有行人右转", "11–12", 200, "右转；核对行人、信号和停线证据"),
    "25": ("lvdengjinxing", "绿灯禁行", "13–14", 200, "出口阻塞时绿灯不得造成阻塞；红灯时车头距停止线0–3m停车"),
    "26": ("chelianghuiru", "车辆汇入", "14", 200, "汇入不同道路并到达终点"),
    "27": ("cheliangqiechu", "车辆切出", "14", 200, "切出到不同道路/车道并到达终点"),
}
CASE_ID = {rule[0]: number for number, rule in RULES.items()}
SCORE_LINE = re.compile(r"总分\s*[:：]\s*(\d+(?:\.\d+)?)")


def load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha(path: Path) -> str:
    if not path.is_file():
        return ""
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def brief(data) -> str:
    return json.dumps(data, ensure_ascii=False, separators=(",", ":"), sort_keys=True)


def compact_fields(**items) -> str:
    return " | ".join(f"{key}={value}" for key, value in items.items() if value is not None and value != "")


def archived_score(run: Path, data: dict, ceiling: int) -> tuple[float | None, str, str]:
    """Separate participant-confirmed UI, attributed log scores and unverified values."""
    receipt_path, log_path = run / "ui_confirmation.json", run / "Player.log"
    reported = data.get("official_score")
    ui = log = None
    notes = []
    if receipt_path.is_file():
        receipt = load(receipt_path)
        candidate = receipt.get("score")
        image_hash = sha(run / "result.jpg")
        if (type(candidate) in (int, float) and 0 <= candidate <= ceiling
                and receipt.get("run") == run.name and receipt.get("scene") == data["scene"]
                and receipt.get("revision") and receipt["revision"] == data.get("code_revision")
                and receipt.get("source") == "参赛者人工确认训练结束界面"
                and str(receipt.get("participant_reply") or "").strip()
                and (data.get("settlement") or {}).get("sdk_event") == "platform_end"
                and image_hash and image_hash == receipt.get("ui_sha256")):
            ui = float(candidate)
        else:
            notes.append("UI确认来源、版本或结果图指纹未核对一致")
    if log_path.is_file():
        values = SCORE_LINE.findall(log_path.read_text(encoding="utf-8", errors="replace"))
        if values:
            raw = float(values[-1])
            if raw == reported and 0 <= raw <= ceiling and "Player.log" in str(data.get("score_source")):
                log = raw
            else:
                notes.append(f"Player.log有总分{raw:g}，未能与本轮摘要归属对照")
    if ui is not None and (log not in (None, ui) or reported not in (None, ui)):
        return None, "UI与日志/摘要分值冲突", ""
    if ui is not None:
        image = sha(run / "result.jpg")
        source = "ui_confirmation.json＋result.jpg" + ("＋Player.log" if log is not None else "")
        return ui, "；".join([source, *notes]), image
    if log is not None:
        return log, "Player.log＋summary.json", sha(log_path)
    if reported is not None and not notes:
        notes.append("摘要报告分数但缺少本轮UI或日志原证")
    return None, "；".join(notes) or "无本轮可核实官方分", ""


def frame_facts(path: Path) -> dict:
    if not path.is_file():
        return {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        return {}

    def value(row, key):
        try:
            x = float(row.get(key, ""))
        except (TypeError, ValueError):
            return None
        return x if math.isfinite(x) else None

    gaps, limits = [], []
    speed_limit_frames = 0
    stop_start = prior_t = None
    longest_stop = turn = net_left_turn = 0.0
    previous_yaw = None
    for row in rows:
        gap, speed, limit = (value(row, key) for key in ("gap", "v", "v_limit"))
        if gap is not None:
            gaps.append(gap)
        if limit is not None and speed is not None:
            limits.append(limit)
            speed_limit_frames += abs(speed) > limit
        t, acc, yaw = (value(row, key) for key in ("sim_t", "a", "yaw_deg"))
        if (t is not None and speed is not None and abs(speed) <= 0.08 and acc is not None and abs(acc) <= 0.10
                and gap is not None and abs(gap - 5.0) <= 0.20):
            if stop_start is None or prior_t is None or not 0 < t - prior_t <= 0.25:
                stop_start = t
            longest_stop = max(longest_stop, t - stop_start)
        else:
            stop_start = None
        prior_t = t
        if previous_yaw is not None and yaw is not None:
            delta = (yaw - previous_yaw + 180.0) % 360.0 - 180.0
            turn += abs(delta)
            net_left_turn -= delta  # MetaCar's heading is clockwise-positive.
        previous_yaw = yaw
    return {
        "frames": len(rows), "final_goal_m": value(rows[-1], "remain"), "final_speed_mps": value(rows[-1], "v"),
        "final_gap_m": value(rows[-1], "gap"), "gap_samples": len(gaps), "min_gap_m": min(gaps, default=None),
        "below_5m_frames": sum(g < 5.0 for g in gaps), "gap_stop_s": round(longest_stop, 3),
        "limit_samples": len(limits), "limit_min_mps": min(limits, default=None),
        "limit_over_frames": speed_limit_frames, "yaw_travel_deg": round(turn, 1),
        "yaw_net_left_deg": round(net_left_turn, 1),
    }


def action_evidence(number: str, evidence: dict, facts: dict) -> str:
    if number == "03" and facts.get("gap_samples"):
        return compact_fields(间距样本=facts["gap_samples"], 最小中心距m=facts["min_gap_m"],
                              低于5m帧=facts["below_5m_frames"])
    if number == "04" and facts.get("frames"):
        return compact_fields(间距样本=facts["gap_samples"], 末帧报告间距m=facts["final_gap_m"],
                              约5m且低速低加速度保持s=facts["gap_stop_s"]) + " | 目标连续有效性待核"
    if number in {"05", "06", "07"} and facts.get("frames"):
        return compact_fields(累计航向变化绝对值deg=facts["yaw_travel_deg"]) + " | 弯道几何待核"
    if number == "09" and facts.get("limit_samples"):
        return compact_fields(限速样本=facts["limit_samples"], 最低发布限速mps=facts["limit_min_mps"],
                              超发布限速采样帧=facts["limit_over_frames"])
    if number in {"10", "11", "12", "13", "26", "27"}:
        return "缺起终车道或路线段关联证据" if not evidence.get("complete") else "归档报告场景专用动作完成，须复核原证"
    if number in {"17", "18", "19", "20", "25"} and facts.get("frames"):
        return compact_fields(净向左航向变化deg=facts["yaw_net_left_deg"]) + " | 行驶动作可回放，交互过程待核"
    return "任务动作未单独核验"


def traffic_evidence(evidence: dict) -> str:
    observed = evidence.get("nearby_traffic_observations")
    signal = evidence.get("straight_signal_approach_observations")
    marks = evidence.get("full_footprint_line_overlap_frames") if evidence.get("full_footprint_lane_geometry_available") else None
    return compact_fields(
        车身线框重叠=brief(marks) if marks is not None else "无可比线框",
        邻近交通样本=brief(observed.get("observed_samples_by_type", {})) if observed is not None else None,
        交通车身重叠帧=brief(observed.get("footprint_overlap_frames_by_type", {})) if observed is not None else None,
        最小轮廓净距m=brief({k: v.get("footprint_clearance_m") for k, v in observed.get("closest_by_type", {}).items()}) if observed is not None else None,
        直行相位=brief(signal.get("matched_phase_frames", {})) if signal is not None else None,
        红灯距线0至3m停稳s=signal.get("longest_red_stationary_0_to_3m_s") if signal is not None else None,
        出口阻塞关联=evidence.get("exit_blockage_associated"), 交通规则已核验=evidence.get("traffic_rules_verified"),
    )


def read_run(run: Path, data: dict, number: str) -> dict:
    facts = frame_facts(run / "frames.csv")
    evidence = data.get("acceptance") or {}
    sdk = data.get("settlement") or {}
    score, source, score_hash = archived_score(run, data, 210 if int(number) >= 17 and int(number) <= 25 else 110)
    files = data.get("code_file_sha256") or {}
    duration = data.get("task_time_s")
    row = {
        "run": run.name, "tag": data.get("tag"), "task": data.get("task"),
        "score": score, "score_source": source, "score_evidence_sha256": score_hash,
        "task_observation": action_evidence(number, evidence, facts), "traffic_observation": traffic_evidence(evidence),
        "arrived_position": evidence.get("positional_arrival"), "legacy_arrived": data.get("arrived") if not sdk else None,
        "route_m": data.get("route_length_m"), "end_progress_m": data.get("progress_end_m"),
        "min_goal_m": data.get("min_dist_to_goal_m"), "last_goal_m": facts.get("final_goal_m"),
        "last_speed_mps": facts.get("final_speed_mps"), "time_s": duration,
        "time_within_rule": duration <= RULES[number][3] if duration is not None else None,
        "sdk_event": sdk.get("sdk_event") or "未记录直接SDK结束事件",
        "recorded_end_reason": data.get("end_reason"), "process_exit": sdk.get("process_exit"),
        "finish_HTTP": brief(sdk["finish_request_http_statuses"]) if "finish_request_http_statuses" in sdk else "",
        "frames": facts.get("frames"), "telemetry_scope": "可读" if facts else "逐帧文件缺失或为空",
        "a_over_5_frames": data.get("a_over_5"), "reference_deviation_frames": data.get("lane_cross_frames"),
        "code_revision": data.get("code_revision"), "code_file_count": len(files) if files else None,
        "code_files_sha256": hashlib.sha256(brief(files).encode()).hexdigest() if files else "",
        "summary_sha256": sha(run / "summary.json"), "frames_sha256": sha(run / "frames.csv"),
    }
    return {"row": row, "files": files, "acceptance": evidence}


def baseline_rank(run: dict) -> tuple:
    r, e = run["row"], run["acceptance"]
    route, progress = r["route_m"], r["end_progress_m"]
    ratio = min(1.0, progress / route) if route and progress is not None else -1.0
    distance = r["last_goal_m"]
    overlaps = e.get("full_footprint_line_overlap_frames")
    return (r["score"] is not None, r["score"] if r["score"] is not None else -1.0,
            e.get("complete") is True, r["arrived_position"] is True, distance is not None and distance <= 3.0,
            ratio, -distance if distance is not None else -math.inf,
            overlaps is not None, -sum((overlaps or {}).values()), -(r["a_over_5_frames"] or 0), r["run"])


def version_delta(old: dict | None, new: dict) -> str:
    if old is None:
        return "无原有轮次"
    before, after = old["files"], new["files"]
    a, b = old["row"].get("code_revision"), new["row"].get("code_revision")
    revision = "提交相同" if a and a == b else "提交不同" if a and b else "提交记录不足"
    if not before or not after:
        return revision + "；代码文件指纹缺失，无法比较"
    changed = sorted(k for k in before.keys() & after.keys() if before[k] != after[k])
    added, removed = sorted(after.keys() - before.keys()), sorted(before.keys() - after.keys())
    if not (changed or added or removed):
        return revision + "；所记录代码文件指纹相同"
    return compact_fields(版本=revision, 变更=";".join(changed), 新增=";".join(added), 缺项=";".join(removed))


def rules_hash(override: Path | None) -> str:
    if override is not None:
        return sha(override)
    reference = ROOT / "logs" / "_rules_p6_p9.py"
    if reference.is_file():
        for node in ast.walk(ast.parse(reference.read_text(encoding="utf-8-sig"))):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "PdfReader"
                    and node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str)):
                return sha(Path(node.args[0].value))
    return ""


def audit(runs_dir: Path, pdf_hash: str) -> list[dict]:
    prior, sprint = defaultdict(list), defaultdict(list)
    for path in sorted(runs_dir.glob("*/summary.json")):
        data = load(path)
        number = CASE_ID.get(data.get("scene"))
        if number is None:
            continue
        tag = data.get("tag") or ""
        dest = sprint if tag.startswith("sprint-") or tag == "ui09-sprint" else prior
        dest[number].append(read_run(path.parent, data, number))

    output = []
    for number, (key, label, pages, deadline, rule) in RULES.items():
        base = max(prior[number], key=baseline_rank, default=None)
        common = {"id": number, "scene": key, "label": label, "rule_pdf": f"p{pages} §2.{int(number)}",
                  "rule_pdf_sha256": pdf_hash, "rule_deadline_s": deadline, "rule_focus": rule}
        if base:
            basis = "最高已核实分优先，再比较任务、位置、进度与线框证据"
            output.append(dict(common, cohort="baseline", baseline_choice_basis=basis, **base["row"]))
        else:
            output.append(dict(common, cohort="baseline_pending"))
        for new in sprint[number]:
            output.append(dict(common, cohort="sprint", **new["row"], version_file_delta=version_delta(base, new)))
        if not sprint[number]:
            output.append(dict(common, cohort="sprint_pending"))
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, default=RUNS)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--rules-pdf", type=Path)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.runs.resolve()):
        parser.error("审计表必须写在原始轮次目录之外")
    rows = audit(args.runs, rules_hash(args.rules_pdf))
    fields = list(dict.fromkeys(key for row in rows for key in row))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8-sig", newline="", delete=False,
                                     dir=args.output.parent) as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    os.replace(stream.name, args.output)
    print(f"{len(RULES)}项，原有基线 {sum(r['cohort'] == 'baseline' for r in rows)}，"
          f"新增轮次 {sum(r['cohort'] == 'sprint' for r in rows)}，输出 {args.output}")


if __name__ == "__main__":
    main()
