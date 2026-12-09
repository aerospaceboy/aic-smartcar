#!/usr/bin/env python3
"""AIC 场景运行器（薄 CLI）：真实 GUI 场景 + 任务状态机 + 官方得分解析 + 计分板。

用法：
  python run_scene.py --scene straight --rounds 1          # 自动拉起场景跑 1 轮
  python run_scene.py --scene stop --rounds 3              # 连续 3 轮验收
  python run_scene.py --scene follow --no-launch           # 只监听，人工在元动力客户端点启动
  python run_scene.py --board                              # 打印 27 场景计分板
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time

from aic import params, report
from aic.continuous import CONTINUOUS_KEYS, CONTINUOUS_PARK_AUDIT_SCENES, L2_PARK_AUDIT_KEY
from aic.params import SceneParams
from aic.l4_follow_survey import L4_FOLLOW_SURVEY_CAPS
from aic.route_epoch_recovery import RECOVERY_PAIRS, ROUTE_EPOCH_MODES
from aic.scene import ROOT, RUNS, SceneSession, supports_l4_clean_turn


def main() -> int:
    ap = argparse.ArgumentParser(description="AIC 场景运行器")
    ap.add_argument("--scene", default="straight", help="场景 key（= 场景目录名）")
    parking_task_scenes = {**CONTINUOUS_PARK_AUDIT_SCENES, "park-slope-parallel-adjust": "xiepoboche"}
    park_options = "、".join(f"{key} 仅用于 {scene}" for key, scene in parking_task_scenes.items())
    ap.add_argument("--task", default="", help=f"任务 key（默认同 scene；{park_options}）")
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--no-launch", action="store_true", help="不自动拉起场景（人工启动）")
    ap.add_argument("--v-cruise", type=float, default=4.0)
    ap.add_argument("--timeout", type=float, default=0.0, help="0=按场景时限自动")
    ap.add_argument("--board", action="store_true", help="打印计分板")
    ap.add_argument("--no-record", action="store_true", help="不写入计分板")
    # 横向参数（弯道批量标定用）
    ap.add_argument("--a-lat", type=float, default=1.8)
    ap.add_argument("--k-k", type=float, default=0.6)
    ap.add_argument("--smooth", type=float, default=2.0)
    ap.add_argument("--k-steer", type=float, default=9.0)
    ap.add_argument("--turn-lookahead", type=float, default=14.0)
    ap.add_argument("--settlement-wait", type=float, default=8.0,
                    help="SDK 结束后等待自发退出的秒数")
    ap.add_argument("--continuous-recovery-probe", choices=("retry", "skip", "terminal-skip", "skip-retry-route",
                                                            "l3-guarded-recovery", "l5-junction-survey",
                                                            "guarded-l5-settlement-research", "guarded-continuous-settlement",
                                                            *ROUTE_EPOCH_MODES,
                                                            *L4_FOLLOW_SURVEY_CAPS),
                    help="连续道路训练诊断，包括L2末项结算、L3安全续驶与L5路口驻车取证")
    ap.add_argument("--l4-clean-turn", action="store_true", help="L4连续转弯不跳关的专项训练实验")
    ap.add_argument("--signal25-diagnostics", action="store_true", help="保存场景25的公开灯态、障碍和停稳后相机图像")
    ap.add_argument("--tag", default="", help="本次运行标签（写入 summary，便于批量分析）")
    ap.add_argument("--launch-mode", choices=("pulse", "plain"), help="单次运行的起步策略")
    ap.add_argument("--launch-throttle", type=float, help="plain 起步油门已标定候选值")
    a = ap.parse_args()

    if a.board:
        print(report.render_markdown())
        return 0

    if not 0 <= a.settlement_wait <= 120:
        ap.error("--settlement-wait 必须在 0 至 120 秒")
    if a.launch_throttle is not None and (a.launch_mode != "plain" or not 0 < a.launch_throttle <= 0.025):
        ap.error("--launch-throttle 仅用于 plain 起步，范围 (0,0.025]")
    expected_scene = parking_task_scenes.get(a.task)
    if expected_scene is not None and a.scene != expected_scene:
        ap.error(f"--task {a.task} 仅用于 --scene {expected_scene}")
    if a.continuous_recovery_probe:
        if a.continuous_recovery_probe == "terminal-skip":
            if (a.scene, a.task, a.rounds) != ("lianxu2", L2_PARK_AUDIT_KEY, 1):
                ap.error("末段跳关取证只用于 L2 驻车搜弧候选且只运行一轮")
        elif a.continuous_recovery_probe == "l3-guarded-recovery":
            if a.scene != "lianxu3" or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("经核验的续驶训练候选仅用于L3且只运行一轮")
        elif a.continuous_recovery_probe == "guarded-continuous-settlement":
            if a.scene not in {"lianxu", "lianxu2", "lianxu3"} or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("连续道路候选仅用于 L1 至 L3 的原始任务单轮训练")
        elif a.continuous_recovery_probe in ("l5-junction-survey", "guarded-l5-settlement-research"):
            if a.scene != "lianxu5" or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("L5训练候选仅用于原始连续道路任务且只运行一轮")
        elif a.continuous_recovery_probe in L4_FOLLOW_SURVEY_CAPS:
            if a.scene != "lianxu4" or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("环岛后跟车驻车核验仅用于L4原任务单轮")
        elif a.continuous_recovery_probe in ROUTE_EPOCH_MODES:
            if a.scene not in RECOVERY_PAIRS or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("驻车路线世代实验只用于 L4/L5 原任务并单独运行一轮")
        elif a.continuous_recovery_probe == "skip-retry-route":
            if a.scene not in {"lianxu3", "lianxu4", "lianxu5"} or a.task not in ("", a.scene) or a.rounds != 1:
                ap.error("跳关后路线核验仅用于 L3–L5 原始连续场景且只运行一轮")
        elif a.scene not in CONTINUOUS_KEYS or a.task not in ("", a.scene) or a.rounds != 1:
            ap.error("恢复诊断仅用于原始连续场景且只运行一轮")
        a.no_record = True
    if a.l4_clean_turn:
        if a.rounds != 1 or not supports_l4_clean_turn(a.scene, a.task, a.continuous_recovery_probe):
            ap.error("L4连续转弯实验仅支持原始L4单轮和已启用的过点交接模式")
        a.no_record = True
    if a.signal25_diagnostics:
        if a.scene != "lvdengjinxing" or a.task != "signal-wait-25" or a.rounds != 1:
            ap.error("停止线诊断仅用于场景25停车等待候选，且只运行一轮")
        a.no_record = True

    # 清理上一轮残留的仿真进程（每轮单独拉起，避免端口/凭据冲突）
    subprocess.run(["taskkill", "/IM", "SmartCar.exe", "/F"], capture_output=True)

    sp = SceneParams(v_cruise=a.v_cruise, a_lat_max=a.a_lat, k_k=a.k_k,
                     smooth_window=a.smooth, k_steer=a.k_steer, turn_lookahead=a.turn_lookahead)
    results = []
    launch_defaults = params.LAUNCH_STRATEGY, params.PLAIN_LAUNCH_THR
    try:
        if a.launch_mode:
            params.LAUNCH_STRATEGY = a.launch_mode
        if a.launch_throttle is not None:
            params.PLAIN_LAUNCH_THR = a.launch_throttle
        for i in range(a.rounds):
            sess = SceneSession(scene_key=a.scene, task_key=a.task, sp=sp,
                                auto_launch=not a.no_launch, timeout=a.timeout, tag=a.tag, settlement_wait=a.settlement_wait,
                                continuous_recovery=a.continuous_recovery_probe, signal25_diagnostics=a.signal25_diagnostics,
                                l4_clean_turn=a.l4_clean_turn)
            res = sess.run(rnd=i + 1)
            if not a.no_record:
                report.record(res)
            results.append(res)
            time.sleep(1.0)
    finally:
        params.LAUNCH_STRATEGY, params.PLAIN_LAUNCH_THR = launch_defaults

    print("\n========== 汇总 ==========")
    for r in results:
        print(f"R{r['round']}: 得分={r['official_score']} 到达={r['arrived']} 用时={r['task_time_s']}s "
              f"vmax={r['max_speed_mps']}m/s a∈[{r['a_min']},{r['a_max']}] 超限={r['a_over_5']} "
              f"参考线偏差帧={r['lane_cross_frames']} min_gap={r['min_gap_m']} 结束={r['end_reason']}")
    (RUNS / "last_{}.json".format(a.scene)).write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n" + report.render_markdown())
    return 0


if __name__ == "__main__":
    sys.exit(main())
