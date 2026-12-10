# 进度记录

以下历史快照保留供核对。当前计分以 SCOREBOARD.csv、TASK_QUEUE.json 和逐轮摘要为准。

## 2026-12-09 赛前冲刺

L4 训练最高 1380.00 已冻结到 `train-l4-1380-183555`。公开 SDK 自然结束，结算截图双 OCR 一致。仅第 6 项跳过。修订 `965187b` 同口径 1370.00。新候选 `28b96ff` 以连续三个位置校验他车异常初速，通过 314 项测试，实跑以各轮回执为准。L5 独立候选由该提交派生。

## 2026-12-09 L4 攻坚续接

基础驾驶统一 4070 版本保留。L4 `060558` 在 `5736469` 取得 1170.00 分，比 530.00 基线提高 640 分。车辆完整入位，驻车 4.565 秒时 SDK 自然结束。第 3、6、9 项仍跳关，同版稳定性与独立五秒驻车观测待补。[无人值守记录](docs/L4_UNATTENDED_PROGRESS.md)

## 2026-12-08 L4 结算与停测

L4 `183458` 在 `309768e` 上 SDK 自然结算，平台原图双 OCR 为 530.00，作为机器核验单列。连续转弯 184.254 秒自然过点。十字路口候选 `5efb4da` 尚未实测。用户要求暂停，SmartCar 和 SDK 监听均已释放。[停测交接](docs/L4_STOP_HANDOFF_20261208.md)

## 2026-12-08 恢复第 24、25 题实测

候选 `1fdc25a` 的第 24 题同版连续三轮自然结算 210，关联回归 01、02、16、21、22 均为满分。上次中断的第 25 题补跑取得 210。新版统一首轮已核验 7 题，合计 1270 分，全量稳定性验收待续。[第 24 题逐轮实测](docs/PARK24_VALIDATION.md#统一候选-1fdc25a-恢复实测)

## 2026-12-08 实体 Esc 停测

第 06 题复测继续取得 110 分，原始差分零超限。第 25 题灯头修正已独立实测 210 分，第 24 题新的坡道接合试验触发后溜保护。组合复测收到实体 Esc，现场进程已退出。统一稳定性复验暂停，版本和失败证据均已归档。[停测检查点](PROJECT_HANDOFF.md#实体-esc-停测检查点)

## 2026-12-08 基础驾驶统一候选首轮 4070 分

同一源码 `15865c0`、固定分场景参数的 27 道基础题首轮均自然结算满分，合计 4070。历史由参赛者核分的累计成绩 5570 单独保留。第 06 题起步尖峰的修复连续三轮 110，原始速度差分零超限，起步达到 9 km/h 用时 3.981–4.377 秒。统一复验中第 18 题偶发灯头确认超时，独立修正 `8c58f71` 已实测两轮 210 分，同提交的全量回归正在进行。[逐题计分](docs/BASIC_UNIFIED_SCOREBOARD.csv) · [完整状态](PROJECT_HANDOFF.md)

## 2026-12-08 车辆跟随同版四轮满分

第 03 题 `89cf76b` 四轮 110，导航末端之后仍能识别同一道路前车，四轮最小纵向车距 21.843 m。[第 03 题实测](docs/FOLLOW03_VALIDATION.md)

## 2026-12-08 车辆停止同版四轮满分

第 02 题 `e2ef4bc` 四轮 110，最终停车误差 2.7–3.7 厘米，P 挡回执不满 5 秒，严格保持待独立核实。[第 02 题实测](docs/STOP02_VALIDATION.md)

## 2026-12-08 有行人右转新版稳定满分

第 20 题冻结 `a2c9f4f`，四轮机器核验 210。基础驾驶 27 道题均取得各自候选的本轮满分，最佳小计 4070 分。[第 20 题实测](docs/JUNCTION20_VALIDATION.md) · [机器核验台账](docs/AUTONOMOUS_SCOREBOARD.csv)

## 2026-12-08 无保护左转新版稳定满分

第 19 题版本 7 已恢复官方 SDK 接入，独立候选 `28389d2` 四轮自然结束并核验 210，冻结 `train-19-left-stable-210-073447`。当前逐题机器核验最佳为 26 道基础题、3860 分。[验收记录](docs/JUNCTION19_VALIDATION.md) · [本轮机器核验台账](docs/AUTONOMOUS_SCOREBOARD.csv)

## 2026-12-07 实时复测

第 08 题四轮人工核验 110，实测 80.229–80.551 s。历史基础 3990 分，加连续道路 1580 分，共 5570 分。全量真实复测与机器核分在本机 `logs/autonomous-basic/first-pass/` 更新。转弯末段修复、独立源码及自动复测进度见交接文档。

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

最终VLA真跑162748采用106秒墙钟，对同一G栋二单元任务只发1次。99.934秒回0（墙钟100.093秒），SDK名称及前摄OCR内容不变，无Code5。日志0分且4次HTTP400，训练保存未确认。匿名车位按几何与时钟轮次记录；本次两时段各只见同一组坐标。

训练基线按运行指纹封存，22 鲁棒性与 08 配速损失已用归档复算，见 docs/GENERALIZATION_992e04a.md。

VLA文本02 165059 双帧一致单次写入。新空位距90.44m，沿直线的车身扫掠与建筑相交，未驶入。停车区170143平滑起步位移0.431m，差分加速度7.035m/s²触发保护，无可核验ID，未上报。两轮日志0分，无训练正分。

23静态探针和25相位配对真跑均已归档；L4出现两次SDK接入前400。

L3/L4均有官方包更新提示，其余三道连续场景可启动，依据已落盘。

参赛者已核图确认 L2 165245 训练 520。基础 3100，连续两项 1140，历史逐场累计 4240，本轮增加 520。第7项未泊入，不计完成。

L5 171218 实过4个检查点，第5环形超时后跳一次，首个第6元素报文仍为旧位姿和旧轨迹，0.033s后重定位，约0.338s时轨迹相符。制动P位稳定，第5项超时自动重开1次、主动retry 0次；第6绿灯禁行未完成，训练分缺失。L3/L4已获授权并经官方客户端更新，各8个文件变化，原件备份在本机。

更新后L3 172342重新成功握手；前2/8检查点，第3超时后单次跳至第4。首报仍为旧位姿，0.034s后重定位，P位稳定，第3项超时自动重开1次、主动retry 0次，无分。VLA 173024 在同一文本02场景和同一8栋建筑几何中，牌面改为B栋一单元。真实单发，双帧稳定地错读“并目”，日志0。新生命周期的跨名/迟到隔离仅已离线验证。

统一源码 93115bd 的六场已核对到相同逐文件哈希。01和16日志110/200。02 170824、21 173114、22 173245、24 173655结束原图110/200/200/200已留档待核。三次泊车末姿全车余量0.130/0.008/0.080m，局部保持4.084/4.118/3.577s，沿程复算中线与侧线各0帧重叠。22重复取得小于1cm的入位余量。

L4 173907 更新后正常握手，公开路网与155119逐字节一致；前1/12，第2连续转弯199.981s距检查点98.850m时重置。跳一次，先到第3元素名后到新位姿，再见本地推荐轨迹；未重试、无训练分。

参赛者已核对并确认02 170824为110、21 173114为200、22 173245为200、24 173655为200。合并01 170729日志110和16 170913日志200，六个独立场景相同驾驶源码已复现1020训练分。四张回执与原图SHA-256已入库，重复不增加历史总分4240。

L3 174404 第1/2/5/6项有检查点证据（4/8）；3/4/7跳关后观测到下一项，第8实际泊车尝试安全拒绝后发末项跳关，收到Code5；参赛者确认整场训练440。历史逐场训练合计4680（基础3100、连续1580），相对992e04a增加960。

175445 原生牌框OCR在新措辞G栋训练02实测，双图合格一次写入，四字段及原图已存。SDK时钟19.930s，墙钟20.031s，保持P，未到100s任务期限，无Code5或平台保存确认，日志0。整帧和裁框均误读“最迟”为“最退”。

L5 175536 第5项自动超时后主动跳一次，重验路线再驶至第6停止线，车头线前1.599m，停25.133s。进向96未匹配，出口实际被车占据；未越线、未跳第6、无分。功能区180705四路48幅P挡同位姿原图，前灯反馈关/开/关配对成功，零名单上报，日志0。

最终统一训练候选5ec458a全部六轮收到SDK平台结束事件并温和关闭。01/16日志110/200；参赛者确认02/21/22/24新图分别110/200/200/200。六场独立合计1020分。35个运行源码和逐场参数核验通过；启动环境、仅用于归档的目录重定向见 logs/sprint-final-5ec458a-launch.json。三轮泊车末姿边距0.131/0.010/0.075m，局部记录保持4.053/4.283/3.725s。全量172项测试通过。历史逐场累计4680，最终统一候选只确认上述六场小计。

## afc04bd 后的验证

25场历史训练原证和25套实际源码可逐项核验。统一候选仍为六场1020，扩展17正常结束待分、18接入前报错。用户选择仅继续离线。详见PROJECT_HANDOFF第22节。

第三轮阶段检查点。L4 102906 在跳关后安全验证新路线与驻车，环岛未通行或结算。14 102654/102806同一运行源码验证油门短时速度效应，未超车。15 103440取得同ID独立真实轨迹，仍无完整安全窗。VLA 103359预载前移0.238m，保护触发，日志0。五轮真实证据已压缩并核验原始SHA256。L5 103613正在验证第二种恢复策略。历史确认训练总分4720。

L5 103613，guarded-route-epoch-retry。完成前4个检查点，第5元素主动跳过一次。路线和停稳双窗口核验后进入第6元素停车线取证，未触发追加retry。首个重定位车速8.325m/s，SDK停车样本后仍等新路线核验。最终车头停车线前1.612m稳停25.084s，观测出口占用452帧，近线787帧无本车进向信号。正常保持停车，未越线、未结算。原始归档sceneL5-real.json，对照复算route-epoch-ab-real.json。

第三轮按实体Esc停止。L4跟车接续真实前移13.30m，L5保持在线前1.612m安全停车，训练总账仍4720。低速跟车对照105512尚未接入SDK，保留独立候选8c1e80a待恢复。

## 2026-12-07　L4 自然过点与跟车接管

实验分支 `exp/high-speed-sustained-l4` 的 `e5e6ea2` 修通完整入口，`f922a16` 修正跟车起步辨识。`131925` 第 2 项自然过点（末帧 185.702 s），第 4 项实驶约 74.9 m 后由 SDK 切入路口，第 8 项自然切入第 9 项。公开跳过第 3、5、6、7、9 项，第 9 项另重开一次。第 10 项驻车后动态轨迹方向未获验证，实跑在 462.189 s 结束。两轮有摘要的实跑均无官方总分，历史训练确认分仍为 4720。中止轮、逐帧统计、源码及证据哈希见 `EXPERIMENT_LOG.jsonl`。下一步与复现命令见 `PROJECT_HANDOFF.md` 开头。

## 2026-12-07　L4 开局直行

独立提速候选 `134322` 相对 `131925` 将起步 17 km/h 平台缩短 10.057 s（81.8%），第 1 项缩短 3.566 s，从路线 25 m 到切项缩短 1.250 s。两轮前两项均自然通过，均无原始绝对加速度超过 5 m/s²。候选在第 8 项结束，整场分未确认。复现命令、逐帧对照和运行边界见 `PROJECT_HANDOFF.md` 开头。

## 2026-12-07　第 14 题

实跑 `142802` 的参赛者结算原图确认 100 分，独立候选 `481db92` 完成左道超越与右道到达，用时 12.936 s，15 帧加速度超限。历史训练确认总计 4820。下一项验收为第 14 题加速度加分及同版本复验。

第 14 题后续已取得 110 分并通过同版本三轮复验。冻结 `21b6e54`，三轮均取得真实 110 分，原始加速度超限为 0、1、0 帧。该题对历史训练合计的净增量为 110 分，累计 4830 分。两轮恢复验证均回到原车道，结算原图均显示 110 且原始超限 0 帧。[复现入口及逐轮证据](docs/PASS14_VALIDATION.md)

## 2026-12-07　第 15 题复杂路况超车

`151743` 获得参赛者核验的首个 210 分。冻结版本 `b87ebfd` 在 `152305` 和连续复验 `152420/152514/152611` 四轮均取得 210 分，四轮的原始绝对加速度超限帧数均为 0。实测均从左侧完整超越，回到原车道并自然结算。第 15 题净增 210 分，历史确认训练总分达到 **5040 分**。冻结标签为 `train-15-stable-210-152611`。[复现入口与逐轮验收](docs/PASS15_VALIDATION.md)

## 2026-12-07　第 23 题异形车道泊车

`154217` 人工确认 200 分，`154658` 人工确认 210 分。首组稳定满分保存在 `train-23-stable-210-162430`。平顺版 `54efb00` 的首轮 `163156` 和同版三轮 `163520/163639/163756` 全部 210 分，零车身相交、零禁止标线重叠、零差分加速度超限。默认冻结为 `train-23-smooth-210-163756`。第 23 题净增 210 分，历史确认总分 **5250**。默认四轮只观察到 3.179–3.549 s 连续零速零差分加速度，五秒驻车证据继续单列待核。[四轮原图与证据](docs/PARK23_VALIDATION.md)

## 2026-12-07　第 25 题绿灯禁行

`171801` 确认 200 分，`173542` 确认首次 210 分。`492d7b0` 的 `180451` 和同版连续三轮 `180642/180804/180925` 全部确认为 210 分。四轮均绿灯遇堵停车、核验出口后通行，路口内静止、轮廓相交、禁止标线重叠及差分加速度超限均为 0 帧。冻结为 `train-25-stable-210-180925`。第 25 题净增 210 分，历史确认训练总计 **5460 分**。[结算图、数据与复现入口](docs/SIGNAL25_VALIDATION.md)

## 2026-12-09　lianxu4　221127_lianxu4_r1

训练版本 `28b96ff`，1380.00 分，用时 896.98 秒。仅第 6 项跳关，整车硬线重叠 0 帧。 [原始回执](logs/l4-settlement-research/20261209-221124-854865/runs/221127_lianxu4_r1/auto_score.json)

## 2026-12-09　lianxu4　225936_lianxu4_r1

训练版本 `ec3465b`，1360.00 分，用时 1044.038 秒。仅第 6 项跳关，硬线 0 帧。保持准备间距 4529 帧，最后在距终点约 60 米处驻车，直到时限仍无完整安全窗口。1380 冻结线保留。 [原始回执](logs/l4-settlement-research/20261209-225934-345381/runs/225936_lianxu4_r1/auto_score.json)

## 2026-12-09　lianxu4　231920_lianxu4_r1

训练版本 `7cfc353`，1380.00 分，用时 1047.287 秒。完整停车走廊允许提速 551 帧，第 6 项实测峰值 12.344 m/s；第 6 项仍未取得安全超车回道窗口而驻车跳关。第一波两轮额度已用完。 [原始回执](logs/l4-settlement-research/20261209-231918-183975/runs/231920_lianxu4_r1/auto_score.json)

## 2026-12-09　lianxu5　233832_lianxu5_r1

训练版本 `a2d15b8`，本轮无可核分回执，用时 263.841 秒。版本 11 接通，2 项到点。第 6 项验证绿灯与出口后通过路口，末段偏离路线。第 8 项单次合法重开后以 8.30 m/s 出现在新起点，持续驻车制动后停在起点前方 5.34 m，超出原 3 m 判据。SDK 未发整场结束。 [原始回执](logs/l5-settlement-research/20261209-233830-036716/runs/233832_lianxu5_r1/auto_score.json)

## 2026-12-09　lianxu5　234827_lianxu5_r1

训练版本 `411af70`，本轮无可核分回执，用时 528.536 秒。第 8 项重开交接已通过，实际到达末项，整场硬线重叠 0 帧；第 13 项到点后在旧终点附近依法停车，距末项起点 5.33 m，停车控制尚未接管。无整场结束回执。 [原始回执](logs/l5-settlement-research/20261209-234824-989603/runs/234827_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　000125_lianxu5_r1

训练版本 `4be0fb2`，本轮无可核分回执，用时 236.407 秒。自然到点证据 1/14，硬线重叠 0 帧。安全跳关元素 1, 3, 4, 5, 6。控制器结束状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-000123-094852/runs/000125_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu　000711_lianxu_r1

训练版本 `546ebc7`，本轮无可核分回执，用时 146.877 秒。自然到点证据 2/5，硬线重叠 0 帧。安全跳关元素 3, 4, 5。控制器结束状态 terminal_platform_end_observed。 [原始回执](logs/l1-settlement-research/20261210-000709-148467/runs/000711_lianxu_r1/auto_score.json)

## 2026-12-10　001047_lianxu2_r1

首项连续转弯驻车跳关，第二项车辆直行自然到点，第三项环岛交接未通过。客户端运行期间版本均为 9、文件数和总字节相同，包内容 SHA256 从 dfbb513d 变为 0f970942，运行目录留存原图、SDK 日志与源码指纹，未计分。 [运行原件](logs/l2-settlement-research/20261210-001045-294731/runs/001047_lianxu2_r1/summary.json)

## 2026-12-10　lianxu3　001633_lianxu3_r1

训练版本 `546ebc7`，730.00 分，实跑记录 415.087 秒。相对历史参赛者核对 440 分提高 290 分。第 2、3、7 项驻车跳过，末项按公开车位倒入并停稳，距标记 0.21 米，车身最小车位边距 0.119 米，整车硬线重叠 0 帧；原始压线指示 442 帧。 [原始回执](logs/l3-settlement-research/20261210-001630-792517/runs/001633_lianxu3_r1/auto_score.json)

## 2026-12-10　vla_TextNavParking　20261210_002434_857233_vla_TextNavParking

训练版本 `2fdc6fa`，本轮无可核分回执，公开 SDK 时钟最高 99.94758 秒。公开相机原图 260 张，SDK 写入扩展 1 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 1.2690646896008317 米。结束请求状态 []，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-002432-513066/runs/20261210_002434_857233_vla_TextNavParking/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection　20261210_002653_083378_vla_IllegalParkingDetection

训练版本 `2fdc6fa`，本轮无可核分回执，公开 SDK 时钟最高 127.939362 秒。公开相机原图 380 张，SDK 写入扩展 0 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 3.9727321246795584 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-002650-549160/runs/20261210_002653_083378_vla_IllegalParkingDetection/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck　20261210_002935_789340_vla_ZoneComplianceCheck

训练版本 `2fdc6fa`，本轮无可核分回执，公开 SDK 时钟最高 127.918045 秒。公开相机原图 380 张，SDK 写入扩展 0 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 2.832923854244584 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-002933-424333/runs/20261210_002935_789340_vla_ZoneComplianceCheck/auto_score.json)

## 2026-12-10　lianxu5　003218_lianxu5_r1

训练版本 `467fd27`，本轮无可核分回执，实跑记录 548.849 秒。通过坡道并进入第 14 项，末项接管处在标记前 5.32 米，整场硬线重叠 0。泊车第一段速度 2.783 m/s 时，制动走廊与道路边界的净距降到 0.0297 米，低于 0.073 米要求，触发保护，未获得整场分。 [原始回执](logs/l5-settlement-research/20261210-003216-187844/runs/003218_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection　20261210_004801_583948_vla_IllegalParkingDetection

训练版本 `79a4123`，本轮无可核分回执，公开 SDK 时钟最高 183.9352 秒。官方训练客户端建立本场并确认 SDK 握手，行进 16.39 米。第一次视觉停车后重新取得净空并继续行驶；第二次光学净空不足后保持停车。无合格违规贴纸写入，本轮结束日志中未见 HTTP 错误，也无自然结算。 [原始回执](logs/vla-settlement-research/20261210-004758-604240/runs/20261210_004801_583948_vla_IllegalParkingDetection/auto_score.json)

## 2026-12-10　lianxu5　005350_lianxu5_r1

训练版本 `1aeb323`，本轮无可核分回执，实跑记录 248.49 秒。坡道末端制动期间读到反向速度，控制器触发保护后温和关窗。实跑 248.49 秒，硬线 0 帧，未到末项。已针对上轮实录的泊车位置降低提前制动速度，尚无该版末项实跑结果。 [原始回执](logs/l5-settlement-research/20261210-005347-826747/runs/005350_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection　20261210_010651_054375_vla_IllegalParkingDetection

训练版本 `15427d0`，本轮无可核分回执，公开 SDK 时钟最高 None 秒。监听和官方客户端子进程均有记录，75 秒内没有完成 SDK 握手，未取得首帧。此轮只记录启动超时。 [原始回执](logs/vla-settlement-research/20261210-010648-080946/runs/20261210_010651_054375_vla_IllegalParkingDetection/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection　20261210_010903_506754_vla_IllegalParkingDetection

训练版本 `15427d0`，本轮无可核分回执，公开 SDK 时钟最高 154.8855 秒。公开相机原图 650 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 8.618411617417001 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-010901-046685/runs/20261210_010903_506754_vla_IllegalParkingDetection/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck　20261210_011212_519964_vla_ZoneComplianceCheck

训练版本 `15427d0`，本轮无可核分回执，公开 SDK 时钟最高 144.898056 秒。公开相机原图 520 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 3.4539636535820577 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-011209-927138/runs/20261210_011212_519964_vla_ZoneComplianceCheck/auto_score.json)

## 2026-12-10　vla_TextNavParking_02　20261210_011511_833310_vla_TextNavParking_02

训练版本 `15427d0`，本轮无可核分回执，公开 SDK 时钟最高 99.97249 秒。公开相机原图 520 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 2.1458660022771654 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-011509-025778/runs/20261210_011511_833310_vla_TextNavParking_02/auto_score.json)

## 2026-12-10　lianxu5　011811_lianxu5_r1

训练版本 `717dfc0`，本轮无可核分回执，实跑记录 552.393 秒。实测自然到点记录 3/14，整车硬线重叠 415 帧，安全跳关 1, 3, 4, 5, 6, 8, 9, 10, 11, 12, 14，末状态 terminal_platform_end_observed。 [原始回执](logs/l5-settlement-research/20261210-011808-826609/runs/011811_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu　012921_lianxu_r1

训练版本 `c5b61c1`，530.00 分，实跑记录 182.444 秒。实测自然到点记录 3/5，整车硬线重叠 0 帧，安全跳关 4，末状态 hold。 [原始回执](logs/l1-settlement-research/20261210-012919-306011/runs/012921_lianxu_r1/auto_score.json)

## 2026-12-10　lianxu2　013324_lianxu2_r1

训练版本 `c5b61c1`，本轮无可核分回执，实跑记录 69.799 秒。实测自然到点记录 2/7，整车硬线重叠 0 帧，安全跳关 1, 3, 4, 5，末状态 safety_stop。 [原始回执](logs/l2-settlement-research/20261210-013321-886838/runs/013324_lianxu2_r1/auto_score.json)

## 2026-12-10　lianxu3　013532_lianxu3_r1

训练版本 `546ebc7`，本轮无可核分回执，实跑记录 313.39 秒。实测自然到点记录 3/8，整车硬线重叠 0 帧，安全跳关 2, 3, 5，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-013530-745896/runs/013532_lianxu3_r1/auto_score.json)

## 2026-12-10　20261210_014152_253660_vla_ZoneComplianceCheck_02

原版首次启动后资源树指纹改变，新增写入时间对应 3 个 mapfile 运行文件。未计分。公开时钟 129.8796 秒，SDK 写入 0 次，结束 HTTP 状态 [400]。真实行进 2.69 米。多帧规则 R02 7 帧,R01 4 帧。 [运行原件](logs/vla-settlement-research/20261210-014149-539800/runs/20261210_014152_253660_vla_ZoneComplianceCheck_02/summary.json)

## 2026-12-10　20261210_014429_610321_vla_IllegalParkingDetection_02

原版首次启动后资源树指纹改变，新增写入时间对应 3 个 mapfile 运行文件。未计分。公开时钟 129.872849 秒，SDK 写入 0 次，结束 HTTP 状态 [400]。真实行进 0.00 米。 [运行原件](logs/vla-settlement-research/20261210-014427-234626/runs/20261210_014429_610321_vla_IllegalParkingDetection_02/summary.json)

## 2026-12-10　20261210_014705_700225_vla_TextNavParking_03

原版首次启动后资源树指纹改变，新增写入时间对应 3 个 mapfile 运行文件。未计分。公开时钟 24.95525 秒，SDK 写入 1 次，结束 HTTP 状态 [400, 400, 400, 400]。真实行进 0.00 米。 [运行原件](logs/vla-settlement-research/20261210-014703-189248/runs/20261210_014705_700225_vla_TextNavParking_03/summary.json)

## 2026-12-10　lianxu5　015242_lianxu5_r1

训练版本 `01c6724`，本轮无可核分回执，实跑记录 243.81 秒。实测自然到点记录 2/14，整车硬线重叠 100 帧，安全跳关 1, 3, 4, 5, 6，末状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-015239-789365/runs/015242_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu2　015837_lianxu2_r1

训练版本 `5fe1385`，本轮无可核分回执，实跑记录 85.444 秒。实测自然到点记录 2/7，整车硬线重叠 0 帧，安全跳关 1, 3, 4, 5, 7，末状态 terminal_platform_end_observed。 [原始回执](logs/l2-settlement-research/20261210-015834-914195/runs/015837_lianxu2_r1/auto_score.json)

## 2026-12-10　lianxu3　020115_lianxu3_r1

训练版本 `5fe1385`，本轮无可核分回执，实跑记录 260.376 秒。实测自然到点记录 4/8，整车硬线重叠 0 帧，安全跳关 2, 3，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-020113-132985/runs/020115_lianxu3_r1/auto_score.json)

## 2026-12-10　lianxu4　020643_lianxu4_r1

训练版本 `0ee2588`，本轮无可核分回执，实跑记录 862.475 秒。自然通过 9/12，整车硬线重叠 0 帧。左侧观察限速 225 帧，第 6 项仍因完整并线走廊受限安全跳关，第 11 项触发航向保护。整场未自然结算。 [原始回执](logs/l4-settlement-research/20261210-020640-989905/runs/020643_lianxu4_r1/auto_score.json)

## 2026-12-10　vla_TextNavParking_03　20261210_022243_131365_vla_TextNavParking_03

训练版本 `3758e3d`，本轮无可核分回执，公开 SDK 时钟最高 99.9527054 秒。公开相机原图 540 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 0.10500000000001819 米。结束请求状态 []，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-022240-516941/runs/20261210_022243_131365_vla_TextNavParking_03/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck_03　20261210_022515_099320_vla_ZoneComplianceCheck_03

训练版本 `3758e3d`，本轮无可核分回执，公开 SDK 时钟最高 135.89386 秒。复核首启新增的三个地图文件，前后其余文件逐一匹配。SDK 写入 0 次，状态 wall_deadline，取景前进 3.30 米，结束请求状态 []。 [原始回执](logs/vla-settlement-research/20261210-022512-471278/runs/20261210_022515_099320_vla_ZoneComplianceCheck_03/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection_03　20261210_022758_256207_vla_IllegalParkingDetection_03

训练版本 `3758e3d`，本轮无可核分回执，公开 SDK 时钟最高 135.93 秒。复核首启新增的三个地图文件，前后其余文件逐一匹配。SDK 写入 0 次，状态 reverse_staging_feedback_guard，取景前进 0.00 米，结束请求状态 [400, 400, 400, 400]。 [原始回执](logs/vla-settlement-research/20261210-022755-830723/runs/20261210_022758_256207_vla_IllegalParkingDetection_03/auto_score.json)

## 2026-12-10　vla_TextNavParking_04　20261210_023047_362225_vla_TextNavParking_04

训练版本 `3758e3d`，本轮无可核分回执，公开 SDK 时钟最高 99.93488 秒。公开相机原图 540 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 2.061463534581155 米。结束请求状态 []，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-023044-511591/runs/20261210_023047_362225_vla_TextNavParking_04/auto_score.json)

## 2026-12-10　lianxu5　023322_lianxu5_r1

训练版本 `fc323c4`，410.00 分，实跑记录 546.864 秒。实测自然到点记录 3/14，整车硬线重叠 68 帧，安全跳关 1, 3, 4, 5, 6, 8, 9, 10, 11, 12, 14，末状态 terminal_platform_end_observed。 [原始回执](logs/l5-settlement-research/20261210-023320-577345/runs/023322_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_IllegalParkingDetection_02　20261210_024419_524474_vla_IllegalParkingDetection_02

训练版本 `3758e3d`，本轮无可核分回执，公开 SDK 时钟最高 135.918976 秒。公开相机原图 550 张，SDK 写入扩展 0 帧。导航状态 stop，原因 reverse_staging_corridor_blocked，已沿已查路线前进 0.0 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-024416-854819/runs/20261210_024419_524474_vla_IllegalParkingDetection_02/auto_score.json)

## 2026-12-10　lianxu　024708_lianxu_r1

训练版本 `47f19a5`，420.00 分，实跑记录 255.974 秒。实测自然到点记录 4/5，整车硬线重叠 0 帧，安全跳关 5，末状态 terminal_platform_end_observed。 [原始回执](logs/l1-settlement-research/20261210-024706-240931/runs/024708_lianxu_r1/auto_score.json)

000711_lianxu_r1 原始等待窗复核。关闭同一 PID 的训练客户端前，三个时间点的原图均显示测试结束，双 OCR 一致读得 210.00 分。 [原始回执](logs/l1-settlement-research/20261210-000709-148467/runs/000711_lianxu_r1/auto_score.json)

015837_lianxu2_r1 原始等待窗复核。关闭同一 PID 的训练客户端前，三个时间点的原图均显示测试结束，双 OCR 一致读得 210.00 分。 [原始回执](logs/l2-settlement-research/20261210-015834-914195/runs/015837_lianxu2_r1/auto_score.json)

003218_lianxu5_r1 原始等待窗复核。关闭同一 PID 的训练客户端前，三个时间点的原图均显示测试结束，双 OCR 一致读得 410.00 分。 [原始回执](logs/l5-settlement-research/20261210-003216-187844/runs/003218_lianxu5_r1/auto_score.json)

011811_lianxu5_r1 原始等待窗复核。关闭同一 PID 的训练客户端前，三个时间点的原图均显示测试结束，双 OCR 一致读得 410.00 分。 [原始回执](logs/l5-settlement-research/20261210-011808-826609/runs/011811_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu2　025244_lianxu2_r1

训练版本 `47f19a5`，210.00 分，实跑记录 93.643 秒。实测自然到点记录 2/7，整车硬线重叠 0 帧，安全跳关 1, 3, 4, 5, 7，末状态 terminal_platform_end_observed。 [原始回执](logs/l2-settlement-research/20261210-025242-153717/runs/025244_lianxu2_r1/auto_score.json)

## 2026-12-10　lianxu4　025531_lianxu4_r1

训练版本 `28b96ff`，1380.00 分，实跑记录 1047.179 秒。实测自然到点记录 10/12，整车硬线重叠 0 帧，安全跳关 6，末状态 executing_element。 [原始回执](logs/l4-settlement-research/20261210-025529-198380/runs/025531_lianxu4_r1/auto_score.json)

## 2026-12-10　lianxu5　031441_lianxu5_r1

训练版本 `0e26abf`，本轮无可核分回执，实跑记录 164.143 秒。实测自然到点记录 0/14，整车硬线重叠 0 帧，安全跳关 无，末状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-031438-850303/runs/031441_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu　031938_lianxu_r1

训练版本 `9375b4f`，530.00 分，实跑记录 184.661 秒。实测自然到点记录 3/5，整车硬线重叠 0 帧，安全跳关 4，末状态 hold。 [原始回执](logs/l1-settlement-research/20261210-031936-420165/runs/031938_lianxu_r1/auto_score.json)

## 2026-12-10　lianxu3　032524_lianxu3_r1

训练版本 `546ebc7`，本轮无可核分回执，实跑记录 278.762 秒。实测自然到点记录 4/8，整车硬线重叠 0 帧，安全跳关 2, 3，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-032522-416270/runs/032524_lianxu3_r1/auto_score.json)

## 2026-12-10　vla_TextNavParking_03　20261210_075446_181726_vla_TextNavParking_03

训练版本 `55f9a73`，本轮无可核分回执，公开 SDK 时钟最高 99.9949341 秒。公开相机原图 540 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 0.0 米。结束请求状态 []，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-075443-138133/runs/20261210_075446_181726_vla_TextNavParking_03/auto_score.json)

## 2026-12-10　lianxu2　075736_lianxu2_r1

训练版本 `467b539`，320.00 分，实跑记录 238.54 秒。实测自然到点记录 3/7，整车硬线重叠 0 帧，安全跳关 3, 4, 5, 7，末状态 terminal_platform_end_observed。 [原始回执](logs/l2-settlement-research/20261210-075734-395442/runs/075736_lianxu2_r1/auto_score.json)

## 2026-12-10　lianxu3　080322_lianxu3_r1

训练版本 `467b539`，本轮无可核分回执，实跑记录 378.195 秒。实测自然到点记录 4/8，整车硬线重叠 0 帧，安全跳关 2, 5，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-080320-839518/runs/080322_lianxu3_r1/auto_score.json)

## 2026-12-10　lianxu5　081059_lianxu5_r1

训练版本 `074d9a4`，400.00 分，实跑记录 744.381 秒。实测自然到点记录 3/14，整车硬线重叠 84 帧，安全跳关 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14，末状态 terminal_platform_end_observed。 [原始回执](logs/l5-settlement-research/20261210-081056-752175/runs/081059_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu　082558_lianxu_r1

训练版本 `9d36c00`，530.00 分，实跑记录 183.087 秒。实测自然到点记录 3/5，整车硬线重叠 0 帧，安全跳关 4，末状态 hold。 [原始回执](logs/l1-settlement-research/20261210-082555-861396/runs/082558_lianxu_r1/auto_score.json)

## 2026-12-10　vla_TextNavParking_03　20261210_083009_564156_vla_TextNavParking_03

训练版本 `2a66dc8`，本轮无可核分回执，公开 SDK 时钟最高 99.97518 秒。公开相机原图 540 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 3.045000000000016 米。结束请求状态 []，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-083007-012290/runs/20261210_083009_564156_vla_TextNavParking_03/auto_score.json)

## 2026-12-10　lianxu3　083242_lianxu3_r1

训练版本 `5dd10cd`，本轮无可核分回执，实跑记录 422.959 秒。实测自然到点记录 4/8，整车硬线重叠 0 帧，安全跳关 2, 5，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-083240-359268/runs/083242_lianxu3_r1/auto_score.json)

## 2026-12-10　lianxu5　084144_lianxu5_r1

训练版本 `9bb3cb7`，本轮无可核分回执，实跑记录 79.56 秒。实测自然到点记录 0/14，整车硬线重叠 0 帧，安全跳关 无，末状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-084142-255040/runs/084144_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　084520_lianxu5_r1

训练版本 `75603a9`，本轮无可核分回执，实跑记录 202.069 秒。实测自然到点记录 2/14，整车硬线重叠 0 帧，安全跳关 3，末状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-084518-743739/runs/084520_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　085310_lianxu5_r1

训练版本 `aeab090`，本轮无可核分回执，实跑记录 201.436 秒。实测自然到点记录 2/14，整车硬线重叠 0 帧，安全跳关 无，末状态 natural_entry_unverified。 [原始回执](logs/l5-settlement-research/20261210-085308-040072/runs/085310_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck_02　20261210_090224_605896_vla_ZoneComplianceCheck_02

训练版本 `5102edf`，本轮无可核分回执，公开 SDK 时钟最高 135.891708 秒。公开相机原图 550 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 0.0 米。结束请求状态 [400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-090221-566028/runs/20261210_090224_605896_vla_ZoneComplianceCheck_02/auto_score.json)

## 2026-12-10　lianxu5　090649_lianxu5_r1

训练版本 `2487c69`，本轮无可核分回执，实跑记录 523.467 秒。实测自然到点记录 3/14，整车硬线重叠 80 帧，安全跳关 3, 4, 5, 6，末状态 safety_stop。 [原始回执](logs/l5-settlement-research/20261210-090647-786573/runs/090649_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck_02　20261210_091801_792495_vla_ZoneComplianceCheck_02

训练版本 `5102edf`，本轮无可核分回执，公开 SDK 时钟最高 135.918991 秒。公开相机原图 550 张，SDK 写入扩展 0 帧。导航状态 stop，原因 measured_motion_guard，已沿已查路线前进 0.0 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-091758-587513/runs/20261210_091801_792495_vla_ZoneComplianceCheck_02/auto_score.json)

## 2026-12-10　lianxu5　092133_lianxu5_r1

训练版本 `414af2e`，本轮无可核分回执，实跑记录 368.621 秒。实测自然到点记录 3/14，整车硬线重叠 0 帧，安全跳关 3, 4, 5，末状态 natural_entry_unverified。 [原始回执](logs/l5-settlement-research/20261210-092131-318972/runs/092133_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu2　093008_lianxu2_r1

训练版本 `5c6efc7`，430.00 分，实跑记录 258.278 秒。实测自然到点记录 4/7，整车硬线重叠 0 帧，安全跳关 3, 5, 7，末状态 terminal_platform_end_observed。 [原始回执](logs/l2-settlement-research/20261210-093006-285992/runs/093008_lianxu2_r1/auto_score.json)

## 2026-12-10　lianxu5　093549_lianxu5_r1

训练版本 `30c22a4`，本轮无可核分回执，实跑记录 370.114 秒。实测自然到点记录 3/14，整车硬线重叠 0 帧，安全跳关 3, 4, 5，末状态 natural_entry_unverified。 [原始回执](logs/l5-settlement-research/20261210-093547-527759/runs/093549_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_ZoneComplianceCheck_02　20261210_094425_512233_vla_ZoneComplianceCheck_02

训练版本 `994ece3`，本轮无可核分回执，公开 SDK 时钟最高 135.911621 秒。公开相机原图 550 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 2.686236861951905 米。结束请求状态 [400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-094422-442987/runs/20261210_094425_512233_vla_ZoneComplianceCheck_02/auto_score.json)

## 2026-12-10　lianxu5　094752_lianxu5_r1

训练版本 `ec90594`，700.00 分，实跑记录 1040.886 秒。实测自然到点记录 5/14，整车硬线重叠 0 帧，安全跳关 3, 4, 5, 6, 9, 10, 11, 12, 14，末状态 terminal_platform_end_observed。 [原始回执](logs/l5-settlement-research/20261210-094750-499926/runs/094752_lianxu5_r1/auto_score.json)

## 2026-12-10　vla_TextNavParking_03　20261210_100752_407750_vla_TextNavParking_03

训练版本 `2e10fad`，本轮无可核分回执，公开 SDK 时钟最高 99.93341 秒。公开相机原图 540 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 3.929000000000002 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 [原始回执](logs/vla-settlement-research/20261210-100749-508423/runs/20261210_100752_407750_vla_TextNavParking_03/auto_score.json)

## 2026-12-10　lianxu3　101117_lianxu3_r1

训练版本 `5c6efc7`，本轮无可核分回执，实跑记录 429.409 秒。实测自然到点记录 5/8，整车硬线重叠 0 帧，安全跳关 2，末状态 safety_stop。 [原始回执](logs/l3-settlement-research/20261210-101114-574326/runs/101117_lianxu3_r1/auto_score.json)

## 2026-12-10　lianxu5　101943_lianxu5_r1

训练版本 `49eeccc`，本轮无可核分回执，实跑记录 513.533 秒。实测自然到点记录 4/14，整车硬线重叠 0 帧，安全跳关 3, 4, 5, 6，末状态 natural_entry_unverified。 [原始回执](logs/l5-settlement-research/20261210-101940-982937/runs/101943_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　103342_lianxu5_r1

训练版本 `ec90594`，本轮无可核分回执，实跑记录 185.627 秒。未改控制器。01 自然到点后，02 第 6.019 秒在 s=813.779、e=-0.051 米、yaw=357.42°、v=0 保持 P 挡，出现自然交接等待超时。首次公开障碍采集未行至 04。 [原始回执](logs/l5-settlement-research/20261210-103340-367134/runs/103342_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　104156_lianxu5_r1

训练版本 `ec90594`，本轮无可核分回执，实跑记录 407.604 秒。04 在 9.517 秒保持 P 挡，s=1322.989、e=+0.147 米、航向 0°、速度 0。公开报文三次确认两个共用 ID -1 的静止物位于 (1134.0,-6.2) 与 (1150.2,-2.1)，后者在原车道、前者在接收车道且落后自车 2.141 米。06 在距终点 7.209 米处触发原定位速度时钟保护，整场无分。 [原始回执](logs/l5-settlement-research/20261210-104153-796325/runs/104156_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　105312_lianxu5_r1

训练版本 `4df880d`，本轮无可核分回执，实跑记录 534.66 秒。04 在 11.562 秒自然过点，距终点最近帧 1.063 米，过点前速度 2.171 m/s。实物尺寸 0.26×0.26 米，整条变道车身净距保守下界 2.192 米。整场硬线重叠 0 帧。04→05 在新起点前停下，05 驻车跳关；06→07 也未完成自然交接。10 在元素时刻 40.327 秒因 SDK 位姿时序缺口的制动走廊保护结束，平台无结算。已回退至 ce8e5bb，Git 树与 700 分版 ec90594 完全相同。 [原始回执](logs/l5-settlement-research/20261210-105310-401371/runs/105312_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　111406_lianxu5_r1

训练版本 `0038483`，本轮无可核分回执，实跑记录 537.549 秒。08 自然到点后进入 09，09 第 3.006 秒停在 s=4016.963、e=+0.002 米、航向 90.27°、速度 -0.015 m/s，已请求 P 挡但回显仍为 D，缺少稳定驻车证据，接近段未接管。整场 537.549 秒，4/14 过点，无有效回执。 [原始回执](logs/l5-settlement-research/20261210-111404-292348/runs/111406_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　112908_lianxu5_r1

训练版本 `9476ab9`，本轮无可核分回执，实跑记录 407.037 秒。固定候选 9476ab9。自然到点 2/14、硬线重叠 0 帧；06 元素第 196.376 秒在 s=3108.092、e=+0.260 米、航向 359.94°、v=0，距终点 1.355 米，P 挡触发路口定位速度时钟保护。整场 407.037 秒，未到 09，无 SDK 结算分。 [原始回执](logs/l5-settlement-research/20261210-112906-009503/runs/112908_lianxu5_r1/auto_score.json)

## 2026-12-10　lianxu5　114211_lianxu5_r1

训练版本 `549793f`，本轮无可核分回执，实跑记录 296.354 秒。两个右侧边线缺口在原图回放均通过。实测进入环岛并通过这两处，0 硬线重叠。03 元素第 95.977 秒在 s=1238.708、e=-0.010 米、航向 308.25°、v≈0，距终点 77.235 米。前帧 SDK 位移 0.519 米超出步长预算，收包间隔 0.047 秒，停车并退出。整场无有效回执。 [原始回执](logs/l5-settlement-research/20261210-114209-365368/runs/114211_lianxu5_r1/auto_score.json)
