# 进度记录

以下历史快照保留供核对。当前计分以 SCOREBOARD.csv、TASK_QUEUE.json 和逐轮摘要为准。

## 历史快照（2026-12-05T01:25:01）

- **官方确认总分：420**（01=110、02=110、16=200×2 次）
- 真实仿真覆盖：28/27
- 官方确认：3 | 遥测通过待确认：18 | 未通过：7

| 场景 | 官方 | 状态 | 用时s | 路长m | 压线 | a>5 | a_min |
|---|---:|---|---:|---:|---:|---:|---:|
| 车辆变道 |  | TELEMETRY_PASS | 12.67 | 49.99 | 0 | 5 | -1.9 |
| 车辆汇入 |  | TELEMETRY_PASS | 24.298 | 30.996 | 0 | 0 | -1.8 |
| 车辆切出 |  | TELEMETRY_PASS | 40.847 | 99.787 | 0 | 0 | -1.7 |
| 垂直车道泊车 |  | FAILED | 95.002 | 34.261 | 2064 | 2 | -98.0 |
| 丁字路口通行 |  | TELEMETRY_PASS | 20.245 | 53.871 | 0 | 20 | -4.6 |
| 车辆紧急停止 |  | TELEMETRY_PASS | 22.468 | 70.0 | 0 | 6 | -4.3 |
| 车辆跟随 |  | TELEMETRY_PASS | 17.899 | 80.0 | 0 | 5 | -1.1 |
| 辅路驶入驶出 |  | TELEMETRY_PASS | 109.989 | 444.923 | 0 | 0 | -2.1 |
| 复杂路况超车 |  | FAILED | 195.02 | 148.0 | 0 | 1245 | -95.1 |
| 环岛驶入驶出 |  | FAILED | 146.403 | 443.743 | 73 | 19 | -5.4 |
| 环形转弯 |  | TELEMETRY_PASS | 55.016 | 452.856 | 0 | 7 | -1.7 |
| 连续转弯 |  | TELEMETRY_PASS | 55.012 | 152.605 | 0 | 31 | -2.8 |
| 绿灯禁行 |  | TELEMETRY_PASS | 28.934 | 74.19 | 0 | 0 | -1.1 |
| 平行车道泊车 |  | FAILED | 95.026 | 33.306 | 0 | 3 | -121.8 |
| 直角转弯 |  | TELEMETRY_PASS | 30.954 | 75.124 | 0 | 4 | -1.8 |
| 上下坡驻车 | 200.0 | OFFICIAL_PASS | 36.517 | 80.0 | 0 | 1 | -6.2 |
| 十字路口通行 |  | TELEMETRY_PASS | 28.194 | 70.0 | 0 | 0 | -1.7 |
| 车辆停止 | 110.0 | OFFICIAL_PASS | 19.515 | 50.0 | 0 | 6 | -4.3 |
| 车辆直行 | 110.0 | OFFICIAL_PASS | 27.123 | 50.0 | 0 | 0 | -1.6 |
| U型弯 |  | TELEMETRY_PASS | 45.671 | 141.873 | 0 | 7 | -1.8 |
| 无保护左转 |  | TELEMETRY_PASS | 47.711 | 85.296 | 0 | 4 | -3.5 |
| 限速行驶 |  | TELEMETRY_PASS | 33.709 | 80.003 | 0 | 0 | -1.6 |
| 斜坡泊车 |  | FAILED | 28.766 | 40.535 | 210 | 6 | -5.7 |
| 异形车道泊车 |  | FAILED | 95.003 | 32.514 | 0 | 2 | -91.9 |
| 有行人右转 |  | TELEMETRY_PASS | 39.595 | 56.425 | 0 | 0 | -1.7 |
| 匝道行驶 |  | TELEMETRY_PASS | 77.295 | 286.967 | 0 | 0 | -1.5 |
| 左侧车道超车 |  | FAILED | 195.008 | 80.0 | 0 | 1244 | -7.4 |
| 车辆直行 |  | TELEMETRY_PASS | 28.082 | 48.96 | 0 | 0 | -1.6 |


## 自主开发当轮进度
R 档已有五组有效响应。21/14 候选已进仿真，分别到达预对齐机动和换道状态，仍未完整通过。VLA 已获得真实相机图像并重放 OCR。历史官方累计 420。
- VLA 第三轮 20 张真实图像、200 帧 SDK 写入、官方 0，停车探针局部验证。
- L1 实跑 272.872 m，2/5 个元素的本地完成证据，未有官方分。
- R 档反馈测试完成。21 预对齐位置误差降至 0.04 m，航向仍未达标；14/15 已真实跑测，尚未完成超车。
- 新候选21达到厘米级入位和0.05°航向，停稳仍差约0.65秒。22–24均已实跑且未完整通过。
- 01/16 当前版本复跑确认110/200，02 停稳但本轮官分待确认；历史总计420。
- 14 真正超越，回道未过；15 冲突中止。VLA第四轮203次SDK写入，官方0。
- L1 长测完成 1008.173m、3/5 个元素，穿过908m历史异常点；无实测加速度超限或已发布线框重叠。
- 14检查点防护实测未越过断面。15停后恢复实测触发前向保护，未通过。21制动对照已回退。
- L2–L5入口通过连接和遥测检查。L2 连续小油门试验前进111.15m；后三级暂只完成20秒入口跑测。
- 22/23 提前制动复跑已在障碍前停住。24 上坡机动仍未完成。
- L1在约200s的第4元素处重置。保留s1144.772m最后可信轨迹，正在复测时间预算。
- L1最佳已通过第4元素时间预算并到达末段泊车。停车姿态达标，4.046秒止流，未确认全程官方分。92项单测通过。

- 21 轮次 130836 收到 SDK 平台结束，无本地 break；3.981s 本地保持，进程等8s后温和退出，前后均无得分。首次重叠 road4/lane9 左侧 MIDDLE_LINE，实图为道路双黄实线。

## 20. 本地训练取证冲刺（aerospaceboy，起点 ba4b021）

09 144505、18 144729 结束原图获参赛者确认，共新增320分，首批累计740。每轮记录版本、源码与原图哈希，代码最新提交用 git log -1 --oneline 核对。设置 `$env:AIC_RESULT_AUDIT=1`，`python run_scene.py --scene shizilukoutongxing --no-record --settlement-wait 10`。生成 stream_end.json 后，在正常关窗前保存可见结束图。只有参赛者核图确认后才执行 `python tools/confirm_training.py 运行名 分数 --participant-reply 原话`。

第一批训练 UI 原图见 logs/UI_batch1.png。参赛者确认02、03、04、05各110，11为100，17为180，20为210，去重新增820分，累计1560分。02更新当前回归。23/24历史停滞对照见 logs/parking_stall_review.json。

VLA 145437 真实双帧+单次结构结果上报，145521/145553未提交未经核实的编号。145553的R02规则已在原图及增强图交叉读出。三轮未完成，日志均0。命令、来源与HTTP对照见 logs/vla/VLA_1454_REAL_AUDIT.md。

第二批基础训练结束证据见 logs/UI_batch2.png。19的150917显示200，但最近终点距4.10m，保持本地动作待审。25的151034车头在线前1.599m保持54.515秒，相位缺失未继续。

21的151230与22的151322在许可车道内提前制动确认P。将SDK真姿态和各自旧邻车图离线交叉复算，详见 logs/early_stage_replay.json。独立参数 --task park-marking-lead / park-parallel-adjust 要求整段引导都在同向道路内，额外直行净空不少于1.31m且全程上限33m，运动保护不变。

21 152344 三段执行、全车入位、UI200。命令 `python run_scene.py --scene chunzhichedaoboche --task park-marking-lead --v-cruise 1.1 --launch-mode plain --launch-throttle 0.0165 --timeout 110 --no-record`。完整地图复算见同轮 line_review.json。22 152514 在R/R同挡交界复现P/R来回切换。25信号归因见 logs/signal25-phase-evidence.json。

超车 --task overtake-safety-review --v-cruise 6 真实轮次152732、152833零观测碰撞，均未完成超越回道。复算已计入换道中的纵向相对运动。

22 152949成功执行D/D/R/R/D，位置0.151m、航向0.54°、边距0.010m、净空0.182m、停稳约4.01秒，UI200。命令 `python run_scene.py --scene pingxingchedaoboche --task park-parallel-adjust --v-cruise 0.8 --launch-mode plain --launch-throttle 0.0165 --timeout 100 --no-record`。21/22全图逐帧复算中线/边线零重叠，可用 `python tools/review_parking_lines.py 该轮目录` 重现。

L1 153130 以 `python run_scene.py --scene lianxu --v-cruise 4.8 --a-lat 1.5 --timeout 400 --no-record` 收到Code5且UI620。4次明确检查点切换，末项入位0.022m/0°/边距0.160m、保持4.253s，386帧中线重叠。L1训练成绩单列。

L2 153759 首次在末段P挡完整记录实际车位与邻车。`python run_scene.py --scene lianxu2 --task continuous-l2-park-audit --v-cruise 4.5 --a-lat 1.5 --launch-mode plain --launch-throttle 0.0165 --timeout 465 --no-record`。全程6次检查点切换，无主动重开/跳关。

第二至第四批均已由参赛者检查原图确认，基础第01–27项取最高后2880分，较ba4b021增加2460。连续L1 620分单列。正式赛分、动作审计和稳定性均另计。按 `python tools/training_gallery.py` 更新原图索引，`python tools/audit_training.py` 重建17项审计。

L4 155119 --v-cruise 5.3 --a-lat 1.5 第二项剩余98.695m仍超时，无重开指令。VLA 155533质量门+双帧单发，155607低加速度反馈脉冲未有效前进。日志0，均无400。新增时间限制内后缀解析，离线修正留在time_phrase_replay.json。

24 155644 沿道路3车道7真实停在y9.974m，轨迹总长超33m被拒。按该轮四角重验见 logs/24_stage_replay.json，超位参数改4.15m，仅限24。11/17对照轮155847/155751无截图，未记分。

L1 155929 --task continuous-l1-park-slow --v-cruise 4.8 --a-lat 1.5 --timeout 480 未通过，距位66.16m确认P。保持153130已确认620分为最好证据。

21/22重复实车160824/160954均全车入位、SDK硬标线复算无交集。两次结束图不可用，未重复记分。17 161137 `--v-cruise 3.2 --k-steer 4.5` UI200、侧线重叠19帧。

24 161416 在坡道D/R两次收到P回执，成功执行到第5段，全程零硬线重叠，但末帧−0.096m/s车角越界0.008m，平台结束，无可核对分数。

第五批经参赛者核图，17由180升至200，24新增200，02再次确认110。最终基础22/27项有分、3100（+2680），L1训练620单列。01/02/16的161625/161956/161758共420，重复项只取最高。24命令 `python run_scene.py --scene xiepoboche --task park-slope-parallel-adjust --v-cruise 0.8 --launch-mode plain --launch-throttle 0.0165 --timeout 135 --no-record`。162045全车入位0.155m/0.52°/边距0.077m/邻车净距0.366m，P挡保持4.264s，零硬线交叠。151项回归通过。成绩状态OFFICIAL_SCORED只表明训练分。版本以轮次源码指纹为准，最新本地提交用git log -1 --oneline查询。
