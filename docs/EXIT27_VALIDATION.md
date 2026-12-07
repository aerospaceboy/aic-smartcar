# 第 27 题车辆切出复测

首轮 27 题排查中，`5ec458a` 在 `203931` 连续出动约 100 s 后仅前进 2.131 m。前 8 s 的油门脉冲下发次数和反馈次数与历史 110 分轮 `150021` 相同。历史轮在 7.96 s 后开始持续建立速度，本轮一直接近静止。两份版本的纵向控制、转向、车辆状态解析逻辑逐行相同，保留早期版本的完整运行环境差别，当前证据尚不足以确定轮间动力差异的单一原因。

从历史归档按文件逐个恢复全部 26 个原始源码 SHA-256，建立回放提交 `e27cc5f169ac4ca8620e44ffde7412e8dd035679`。使用原启动参数和公开 SDK，运行首轮加连续三轮。四轮均由 SDK 自然结束，公开轨迹从起点到另一道路终点，差分加速度和公开禁止标线重叠均为 0。训练分由本机双 OCR 在多张原图上核验。

| 结算原图 | 训练分 | 用时 s | 原始差分加速度 m/s² | 超限帧 | 禁止标线重叠帧 |
|---|---:|---:|---|---:|---:|
| [204246](../logs/autonomous-basic/replay27/20261207-204245-630543/runs/204246_cheliangqiechu_r1/original-window-2.png) | 110 | 37.203 | -1.05 至 +3.54 | 0 | 0 |
| [204541](../logs/autonomous-basic/replay27/20261207-204540-456669/runs/204541_cheliangqiechu_r1/original-window-2.png) | 110 | 36.739 | -1.05 至 +3.27 | 0 | 0 |
| [204650](../logs/autonomous-basic/replay27/20261207-204648-682129/runs/204650_cheliangqiechu_r1/original-window-2.png) | 110 | 40.943 | -1.05 至 +2.39 | 0 | 0 |
| [204802](../logs/autonomous-basic/replay27/20261207-204800-980440/runs/204802_cheliangqiechu_r1/original-window-2.png) | 110 | 37.842 | -1.08 至 +2.55 | 0 | 0 |

冻结标签 `train-27-machine-stable-110-204802`。复现入口在 `codex/aic-autonomous` 分支，`aic2026` 环境运行 `python tools/run_verified_pass27.py --main-repo "F:/aic智能驾驶" --authorized-training`。省略最后选项可核验原始源码和启动参数。冻结候选 0.5 m/s 的起步时间实测为 9.36–13.32 s，仍有变慢空间。保留四轮原图、全轨迹和文件指纹。[复验原证索引](exit27-stable-evidence.json)
