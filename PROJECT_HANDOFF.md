# AIC 2026 智能驾驶工程交接

更新于 2026-12-12，分支 `aerospaceboy`。本次交接已停止冲分，用户已清除长期目标。**当前先离线接手。新一轮真实训练须有新的用户指令。** 最后一次启动为 L5 `963abb7`，监督器在场景接入前退出。进程已结束，尚无这版的道路表现或结算分。

## 1. 范围与验收

项目用 Python 通过官方 `metacar` 接入 SmartCar，包含 27 个基础场景、L1–L5 连续道路、VLA 和多车协同。最近一轮目标是在基础统一版 4070.00 的前提下，提高各条连续道路的可复现训练最高分。下表汇总不同固定提交的已核验成绩。VLA 和多车协同另列，未计入合计。

| 项目 | 核验分 / 上限 | Git 冻结标签 | 提交 | 核验轮次和结果 |
|---|---:|---|---|---|
| 基础 27 题 | 4070.00 / 4070 | `train-basic-unified-4070-r1` | `15865c0` | 同一版本 round-1，27/27 |
| L1 `lianxu` | 630.00 / 668 | `train-l1-630-001021` | `1bac89a` | 001021，前四项推进，末项入位，346.407 s |
| L2 `lianxu2` | 430.00 / 891 | `train-l2-430-093008` | `5c6efc7` | 093008，#03、#05 缺自然过点证据，#07 泊车未完成，258.278 s |
| L3 `lianxu3` | 1040.00 / 1108.5 | `train-l3-1040-074923` | `8c7df63` | 074923，8/8，746.288 s |
| L4 `lianxu4` | 1380.00 / 1668 | `train-l4-1380-221127` | `28b96ff` | 221127，11/12，#06 跳关，896.980 s |
| L5 `lianxu5` | 1848.23 / 2221 | `train-l5-1848.23-103610` | `f3eb1a4` | 103610，13/14，仅 #10 跳关，1533.679 s |

**连续道路 5328.23，含基础 9398.23。** 相对本轮起点 4808.22 增加 520.01。原阶段 1–2 的单项与 5200 合计门槛已达到。原阶段 3 仍差 171.77，终极合计仍差 471.77。下表保留原先约定，供后续授权时使用。

| 阶段 | L1 | L2 | L3 | L4 | L5 | 连续 / 含基础 |
|---|---:|---:|---:|---:|---:|---:|
| 1–2 | 630 | 服务异常保持 430 | 1030，8/8 | 1380 | 1720，#09、#12、#14 同过 | 5200 / 9270 |
| 3 | 630 | 恢复后 700 | 1050 | 1550，12/12 | 1850，13/14 | 5500 / 9570 |
| 终极 | 645 | 恢复后 780 | 1060 | 1600 | 2000，14/14 | 5800 / 9870 |

**分数口径。** 按用户指定的固定提交与整场回执汇总。L1 的 001021 回执及标签指向 `1bac89a`，旧记录中列出的 `8de1f09` 与它有代码差异。`SCOREBOARD.csv` 的 L2 行另存 165245 人工确认 520，缺本轮所用的同版机核链，故这里采用 093008 的 430。L4 早期同分 `c51fe15` 保留，当前复现选 `28b96ff`。无自然结算记 `score=null`。逐项通过依据 SDK 推进、检查点、末端轨迹与驻车反馈，平台只给整场分。末项可能因平台先结束而在 `element_evidence` 显示 `incomplete`，要核对实际入位和 `platform_end`。`lane_cross_frames` 与整车硬线重叠是两种统计。

## 2. 代码组织与运行链

**主分支保存公共框架、工具、记录和审查材料。实际参赛代码按上表标签取出。** 运行器独立固定在 `handoff-20261212-runner`（`ceab65f`）。三个版本角色必须分清，主分支的 `run_scene.py` 不支持所有连续道路实验模式。运行器解析 Git 提交，在主仓 `.worktrees/runtimes/` 创建隔离副本，再用该版本的 `run_scene.py` 与 `aic/` 驾驶。

| 位置 | 职责 |
|---|---|
| 主仓 `run_scene.py`、`aic/scene.py`、`aic/report.py` | 命令行、SDK 会话、主循环、遥测、关闭和计分板。Python 在本机 5061/5063 监听，客户端接入 |
| `aic/params.py`、`controller.py`、`geometry.py`、`path_tools.py`、`longitudinal.py`、`lateral.py`、`tasks.py` | 参数、状态解析、弧长投影、曲率预瞄、纵横控制和任务分派，文件均在 `aic/` 下 |
| 基础标签 `aic/basic_profiles.json` | 27 题的启动参数、场景和实现来源。18–20 需要官方桌面训练入口 |
| L4/L5 标签 `aic/l4_settlement.py`、`l4_skip_policy.py`、`l4_forward_envelope.py` | 元素进入与交接、停车和跳关条件、整车标线及实时障碍制动检查 |
| 连续道路标签 `aic/l4_road_profile.py`、`l4_turn_profile.py`、`high_speed_cruise.py`、`l4_handoff_speed.py` | 速度规划、动力区切换、时序和带速衔接。通用动力标定见 [转向标定](CALIB_STEER.md) 和 [纵向验证](docs/LONGITUDINAL_VALIDATION.md) |
| `aic/l4_roundabout_handoff.py`、`l4_junction_release.py`、`l4_overtake_handoff.py`、`l4_parking_handoff.py` | 环岛、路口、动态超车、泊车接管。每条道路依其标签版本组织 |
| L3/L5 标签 `aic/l5_settlement.py` | L3 用 `LowerLevelSettlement`、`_L3ReceivingLaneStop` 和 `_L3RampDrive`。L5 用 `L5Settlement` 调度 `_L5RingDrive`、坡道、辅路和末项泊车 |
| `aic/vla*.py`、`aic/fleet.py`、`tools/run_vla.py`、`tools/fleet_demo.py` | VLA 指令、识别与提交，多车规划与离线演示。未核验这两项的正分闭环 |
| 运行器标签 `tools/run_l5_full.py`、`run_l4_full.py`、`run_basic_unified.py` | 校验资源、启动单实例、保存实测。`observe_training_window.py` 监督，`verify_training_score.py` 核分 |
| `tests/`、`docs/`、`logs/` | 各提交自己的 pytest、项目证据索引、本机原始档案。`.worktrees/experiments/` 放实验树，`.worktrees/baselines/` 放基线树 |

## 3. 已完成与本轮改动

- **此前工作。** Agent 1 从空白工程完成 Conda 环境、双通道接入、01/02/16、控制框架和首轮全景基线。后续工作完成统一基础版本、受控连续道路调度及封存。基础统一首轮 4070，公共控制器单项回归标准为 01/02/16 各 110/110/200。历史记录见 [Agent 历史](docs/AGENT_HISTORY.md)。
- **L3 从 930 到 1040。** `ef4d3b0` 在实际 P 挡确认后依据公开静止车位置重规划 #07，`f289b69`、`8c7df63` 处理匝道停车包络和起步冲量。实现与回归位于该标签的 `aic/l5_settlement.py`、`tests/test_l5_settlement.py`。
- **L5 从 1438.22 到 1848.23。** `ed90b80` 在 `aic/l4_junction_release.py` 等处处理 #09 相机间隙与实时净空。`454ea49`、`c473425` 涉及 `continuous_park23.py`、`park23_space.py`、`park23_trial.py`和 `l4_road_profile.py`，改进 #14 进位空间和 #12 后轴接缝。`39a6a11` 至 `69aa00d` 在 `l4_turn_profile.py`、`lower_junction_turn.py` 与 `l5_settlement.py` 完成 #05 全车覆盖、滚动入口、转向和无信号让行。`94750e0`、`f3eb1a4` 分别处理辅路与坡道的短暂时钟错配。相关测试见 `tests/test_l5_settlement.py`。103610 已同场通过 #05、#06、#09、#12、#14。
- **主仓。** `tools/training_worktrees.py` 统一解析主工作树路径，`tools/run_verified_pass08.py` 及同系列 14、15、23、25 入口使用独立运行目录。`SCOREBOARD.csv`、`PROGRESS.md`、`EXPERIMENT_LOG.md`、`EXPERIMENT_LOG.jsonl` 和 [逐轮检查点](docs/UNATTENDED_CHECKPOINT.md) 保存过程。`.gitignore` 将本机训练档案、导出包和旧嵌套副本排除在新增文件之外。历史已跟踪文件仍由 Git 管理。`tools/run_turn_regression.py` 是归档的基础题对照工具，依赖含 `tools/run_ring08.py` 的候选树，交接只检查了帮助入口。
- **最近两份候选审查材料。** [L3 变道源码与单测](docs/candidates/l3-yield-aea31a4.patch) 和 [L5 环形让行源码与单测](docs/candidates/l5-ring-963abb7.patch) 分别相对 `8c7df63`、`f3eb1a4` 生成，已在临时索引中核对应用后的 Git 树与原提交完全相同。可直接查看候选标签，无须重复打补丁。

## 4. 未完成、已排除的方案和风险

| 目标 | 已有证据与后续决策 |
|---|---|
| L5 #05 时间余量 | 103610 在 199.782 s 才到 0.994 m，111413 在 199.994 s 仍余 1.201 m 后重置。122614 第 12505 行约 92.395 s，速度 1.636 m/s、加速度 −2.714 m/s²、制动 0.06。`963abb7` 仅在实测持续减速、净空至少 0.50 s、额外停车余量至少 0.50 m 时将后段制动降到 0.045，保留完整 1 s 放行等待。132634 启动看门狗退出，尚无道路实测 |
| L5 #06、#11 与 #12 | `c6c5425` 的 #12 滚动接管实测 184.038 s，较冻结轮短 10.388 s，但 #06 失分，整场 1640。`e649fdf` 在 #06 停于 21.698 m 处，`3b024b2` 复验仍被净空拦下，随后 #11 位移 0.900 m、接收间隔 0.016 s 导致中止。本组已熔断，回到 `f3eb1a4` 派生 |
| L3 附加分 | `b1cc060` 仍为 930。`1297bc8` 首轮 1030、复验 830，`0e204ce` 及 `aea31a4` 均为 1040。最新 125200 的 #07 用时 23.942 s，超限由 16 减至 2 帧，残余在 0.200 与 0.267 s，见第 17758、17760 行。原让行组结束，下一调查点为 #06 末段制动回授 |
| L4 #06、L5 #10 | L4 `d5e6647` 同分 1380，`track_4` 和消失后车的可达范围阻塞回道。L5 动态跟车或 `track_7/8` 拒止。仅有前视画面时不能由目标消失推定后方安全，需要新的公开观测和完整轨迹证明 |
| L2 与 L1 | L2 单次探测 `20261212-000644-571706` 启动画面显示 HTTP 400，未握手。服务恢复证据出现前跳过。恢复后按 #03 环岛、#07 平行泊车、#05 左侧超车排查。L1 放在最后 |
| 其他 | VLA 曾遇到 HTTP 400 和未自然结算，见 [提交排查](docs/vla-finish-400-support.json)。多车缺本轮正式结算证据。未建立全赛项多轮同版稳定性结论 |

## 5. 环境、编译和离线核对

本机 Windows PowerShell、Python 3.11.18、metacar 0.4.0。项目没有独立的原生编译步骤。依赖见 [环境说明](ENVIRONMENT.md)、`environment.yml` 与 `requirements.txt`。使用专用解释器，先核对当前目录和提交。

```powershell
$repo = 'F:\aic智能驾驶'
$py = 'D:\anaconda\anaco\envs\aic2026\python.exe'
Set-Location -LiteralPath $repo
git status --short --branch
git remote -v
git worktree list
git fetch origin --tags
git rev-parse 'train-l5-1848.23-103610^{commit}'
& $py -m compileall -q aic tools tests run_scene.py
& $py -m pytest tests -q
& $py .\run_scene.py --help
```

交接复核时主仓编译检查通过，186 项测试通过。各版本测试数量不同。L3 `aea31a4` 为 333 项，L5 `f3eb1a4` 为 366 项，`963abb7` 为 367 项。L5 冻结版 01/02/16 实测回归 110/110/200。测试通过只能证明对应提交的离线检查结果。

## 6. 在新机器或原机取出运行器

```powershell
$runner = Join-Path $repo '.worktrees\experiments\aic-autonomous-recovered-ceab65f'
if (-not (Test-Path -LiteralPath $runner)) {
    git worktree add --detach $runner handoff-20261212-runner
}
if ((git -C $runner rev-parse HEAD) -ne 'ceab65fd10b2549a834cd3be257c5f59365e8ba0') {
    throw '运行器提交不符'
}
git -C $runner status --short
& $py "$runner\tools\run_l5_full.py" --help
& $py "$runner\tools\run_l4_full.py" --help
& $py "$runner\tools\run_basic_unified.py" --help
```

若工作树含本地改动，先核对归属。新开发从相应冻结标签创建独立分支，例如在尚未使用的路径执行 `git worktree add -b codex/l5-ring-review .worktrees/experiments/l5-ring-review train-l5-1848.23-103610`。进入该树后再执行该版本的 `& $py -m pytest tests -q`。

## 7. 证据定位

本机目录为 `logs/lN-settlement-research/<批次>/runs/<轮次>/`，N 取 1–5。进入下列目录后查 `auto_score.json`、`summary.json`、`frames.csv` 和结算原图。原始档案保留在本机，GitHub 提供代码、证据索引、历史与审查材料。

| 道路 | 批次 | 轮次 |
|---|---|---|
| L1 | `20261211-001019-051206` | `001021_lianxu_r1` |
| L2 | `20261210-093006-285992` | `093008_lianxu2_r1` |
| L3 | `20261212-074920-875373` | `074923_lianxu3_r1` |
| L4 | `20261209-221124-854865` | `221127_lianxu4_r1` |
| L5 | `20261212-103608-729770` | `103610_lianxu5_r1` |

本次复查五份回执均为 `verified`、`platform_end`，提交与标签一致。逐个重算 summary 和 15 张结算原图 SHA256，核对回执中 RapidOCR 与 Windows OCR 的同分记录。五轮整车硬线重叠均为空。基础版按 [27 题清单](docs/BASIC_UNIFIED_SCOREBOARD.csv) 复核同版 27 份回执，详见 [统一证据](docs/basic-unified-evidence.json)。L5 回归在 `logs/l5-1848.23-shared-regression/`。查扣分先读元素的 `element_evidence`、`continuous_recovery_probe`，再按元素时钟、s/e、速度、航向、指令与回授对照逐帧记录。

## 8. 真实训练入口与限制

**以下是获得训练授权后的单场模板。每次只选一条。** 先检查磁盘可用空间（连续道路运行器要求至少 15 GiB）、`Get-Process SmartCar -ErrorAction SilentlyContinue`、`Get-NetTCPConnection -LocalPort 5061,5063 -State Listen -ErrorAction SilentlyContinue` 和 `logs/unified25-live/active` 的所有者。已有用户或其他运行器在跑时等其结束，严禁抢占。独占后按 [AGENTS.md](AGENTS.md) 做启动前清理；结束用 `aic.scene._graceful_close`。实体 Esc 或用户停止后即停。

```powershell
& $py "$runner\tools\run_l5_full.py" --main-repo $repo --revision f3eb1a4 --scene lianxu5 --authorized-training
```

同一入口的 `--scene` 与 `--revision` 成对替换为 `lianxu / 1bac89a`、`lianxu2 / 5c6efc7` 或 `lianxu3 / 8c7df63`。L2 须先确认服务恢复。审查 `963abb7` 后验证该候选时，只替换 L5 的提交。

```powershell
& $py "$runner\tools\run_l4_full.py" --main-repo $repo --revision 28b96ff --authorized-training --early-straight
```

基础题单场示例。`--round` 仅取 1、2、3，先查轮次目录以免重复。18–20 另需官方启动器 PID 和路径，使用单题桌面模式。网页手动接入时，在对应源码树运行 `& $py .\run_scene.py --scene straight --rounds 1 --no-launch --no-record`，看到监听提示后再点网页启动。不要与自动运行器同时使用。

```powershell
& $py "$runner\tools\run_basic_unified.py" --main-repo $repo --revision 15865c0 --round 2 --scene-id 01 --authorized-training
```

## 9. 给下一位 Agent 的接手顺序

1. **先核实启动失败。** 读取本机 `logs/l5-settlement-research/20261212-132634-555559/` 内的 `config.json`、`launcher.log`、`execution.json` 和 `Player-incomplete.log`。记录仅到监听阶段，`startup_window=null`。没有证据把这次启动失败归因于 HTTP 400 或环形算法。先检查运行器、客户端、场景资源和监听归属。
2. **有新授权后先验证现成候选。** 使用 `963abb7` 单开一次，比较 #05 让行减速、200 s 内过点、#06、#09、#12、#14 和整场回执。保留原限速、整车碰撞及标线检查。若无法提升，从 `f3eb1a4` 重新派生。
3. **按剩余收益转项。** 有可信后方证据时优先 L4 #06，再看 L5 #10。无可证实窗口时先查 L3 交接冲量。L2 只在恢复后纳入。优化时优先复用已有模块，待各条道路有同版证据后再考虑合并时钟、接管等重复逻辑。
4. **逐轮闭环。** 每轮只改一个有失败帧支持的问题，加针对性测试，全量通过后固定提交实测。新高且原稳定元素无退化才追加冻结标签。低分或新退化立即恢复冻结工作树；同一点两轮无实质推进即停，最多三轮。按轮写入 [检查点](docs/UNATTENDED_CHECKPOINT.md)，更新计分表和实验日志。
5. **保护边界。** 只读公开 SDK 字段。禁止硬编码答案、改评分器或仿真器、读取裁判真值、上传本地训练数据或绕过安全监督。保留 `v1-straight-110`、`1165e6b`、`08ad698`、基础 `15865c0` 与各冻结标签。改公共控制器必须真实回归 01/02/16。核心算法须保留独立候选及审查材料，交参赛者审查。按参赛者提供的培训要求，正式比赛期间禁止 AI 调试。

## 10. Git 定位

- 远端 `origin` 为 `https://github.com/aerospaceboy/aic-smartcar.git`，分支 `aerospaceboy`。交接前主仓 `0b911a1`，推送前远端 `c1c5d56`。本次交接提交题名 `chore: update project progress and handoff`，在主仓执行 `git log -1 --format="%H %s" -- PROJECT_HANDOFF.md` 取得快照提交 ID。以 `git ls-remote origin refs/heads/aerospaceboy` 核对远端。
- `train-*` 用于已核验版本。交接标签统一前缀 `handoff-20261212-`，后缀 `runner`、`l5-ring`、`l3-yield`、`l5-restart`、`l3-exit`、`l3-stop`、`l4-pass`、`l3-start`、`l5-start` 分别对应 `ceab65f`、`963abb7`、`aea31a4`、`3b024b2`、`0e204ce`、`1297bc8`、`d5e6647`、`b1cc060`、`d53167a`。交接标签只用于取回代码。
- 交接时本机 L3 实验树 `.worktrees/experiments/l3-roundabout-checked-tail` 在 `8c7df63`，L5 树 `.worktrees/experiments/l5-crossroad-verified-launch` 在 `963abb7`。不要在主仓直接切换覆盖历史改动。旧版交接全文可用 `git show 0b911a1:PROJECT_HANDOFF.md` 查看。
