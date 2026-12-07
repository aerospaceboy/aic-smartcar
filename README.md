# AIC 智能驾驶感知与决策仿真专项赛 — 工程仓库

元动力（MetaCar）仿真平台的 Python 接入与算法工程，覆盖 27 道基础场景 + 连续道路 + 多模态 + 多车协同。

## 快速开始
```powershell
conda activate aic2026
cd "F:\aic智能驾驶"
python -m pytest tests -q                        # 运行当前分支的离线回归
python run_scene.py --scene straight --rounds 1  # 01 车辆直行（官方 110）
python run_scene.py --board                      # 27 题计分板
```

## 文档入口
- **当前状态快照（先读这个）**：[PROJECT_HANDOFF.md](PROJECT_HANDOFF.md)
- 各 Agent 工作记录：[docs/AGENT_HISTORY.md](docs/AGENT_HISTORY.md)
- 已知问题与证据：[KNOWN_ISSUES.md](KNOWN_ISSUES.md)
- 人工待办：[HUMAN_ACTIONS.md](HUMAN_ACTIONS.md)
- 标定数据：[CALIB_STEER.md](CALIB_STEER.md) / [ALGORITHM_STRAIGHT.md](ALGORITHM_STRAIGHT.md)
- 设计稿（待审查）：[DESIGN_PARKING.md](DESIGN_PARKING.md) / [DESIGN_OVERTAKE.md](DESIGN_OVERTAKE.md)
- 环境配置：[ENVIRONMENT.md](ENVIRONMENT.md) / [SIMULATION_TEST.md](SIMULATION_TEST.md)

## 成绩口径
- 01、02、16 的稳定回归基准合计 **420 分**（110、110、200）。
- 逐场训练最高分见 `SCOREBOARD.csv`，同一候选的复现范围和本轮连续道路结果见 `PROJECT_HANDOFF.md`。
- 遥测通过待官方 UI 确认：见 `SCOREBOARD.csv`
- 不得把遥测推算分记为官方分。
