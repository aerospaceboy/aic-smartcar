# AGENTS.md — 本仓库开发约束（面向 AI/Agent 协作者）

## 硬约束
1. 只使用官方合法接口字段（`metacar` 模型 + 场景报文）；**禁止**修改仿真器/评分器、读取裁判真值、硬编码答案、利用评分漏洞。
2. **不得虚构测试或成绩**：官方分只能来自 `Player.log` 的 `总分:` 或参赛者人工 UI 确认；遥测推算必须标注「未确认」。
3. 仿真端口唯一：同一时刻只允许一个 `SmartCar.exe`；每轮开始前 `taskkill /IM SmartCar.exe /F`，结束用 `aic.scene._graceful_close`（温和关窗，非强杀）。
4. 稳定基线不得破坏：tag `v1-straight-110`、提交 `1165e6b`、`08ad698`。**公共控制器改动后必须回归 01/02/16**（110/110/200）。
5. 不关闭系统安全防护、不修改其他项目、不付费/不调用需授权 API、不上传本地数据。
6. 核心算法（控制律、标定、泊车/超车决策）须形成**独立候选 + 审查材料**，最终由参赛者审查；AI 仅辅助实现与测试。

## 工作流
`规则分析 → 辅助实现 → 单测 → 真实仿真 → 失败定位 → 针对性优化 → 回归 → 更新 SCOREBOARD/PROGRESS/EXPERIMENT_LOG → git commit`

## 环境
`conda activate aic2026`（Python 3.11.18，metacar 0.4.0，numpy/scipy/opencv/matplotlib/pandas/pytest）。根目录 `F:\aic智能驾驶`。

从任一工作树启动时，新建的运行副本、基线和临时实验工作树分别存入主工作树的 `.worktrees/runtimes/`、`.worktrees/baselines/`、`.worktrees/experiments/`。

## 测试
`python -m pytest tests -q`（当前 74 passed）；单场景真实仿真见 `PROJECT_HANDOFF.md` 第 8 节。
