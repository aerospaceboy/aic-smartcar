# PROJECT_HANDOFF — AIC 智能驾驶专项赛工程交接（当前状态快照）

## 2026-12-08　基础驾驶统一候选及验收顺序

27 道基础题各自已有平台满分，逐题最佳合计 **4070 分**，历史确认训练总分 **5570 分**单列。当前优先完成同一提交下的 01–27 全量实测及稳定性回归，之后依次开展 L4、L5、L1–L3、VLA 和多车协同。连续四轮平台满分且没有实际安全或交规问题的独立版本保留冻结，偶发原始加速度超限和 SDK 自然结束前的五秒驻车证据缺口分别记录。

统一候选 `9e09786` 位于 `codex/basic-unified-27`。`aic/basic_profiles.json` 固定每题原受测提交、场景资源、启动参数和原始证据索引。实际验收由同一提交执行，统一档案按版本和轮次存储。第 16 题接入 `0274972` 的 210 分策略，公共改动的旧关联回归 200 分基线另行保留。分场景候选挂接在 `SceneSession` 当前入口，历史冻结标签可独立复现。

自动化分支 `codex/aic-autonomous` 的 `tools/run_basic_unified.py` 负责串行实测、保存窗口原图和逐帧遥测、核分及写入 `logs/basic-unified/<提交前12位>/round-<轮次>/checkpoint.json`。18–20 用官方桌面训练页启动，其他场景由 SDK 正常启动。每轮保留单实例监督和物理 Esc。平台原图机器核分、实体停测和独立安全指标分别留证。首轮 02 的一次平台失分和 26 历史整车边线重叠纳入专项复核，统一 4070 分以实测结果为准。

修正候选 `6d3303f60626` 已推送至 `codex/basic-unified-fixes`。第 02 题改用低扭矩起步并延迟巡航交接，沿用已验证的停车包络，`104151` 得 110 分。第 18 题原版因低对比灯头无法确认而停在停止线前，修正用同高度邻灯对照和多帧相位分布确认，`104443` 绿灯越线并结算 210 分。第 26 题按 SDK 的虚线通道和接收车道规划，`104246` 得 110 分，最小禁线净距 0.290 米，整车最终在接收车道。三轮均零差分超限，26 当轮没有触发动态让行。

第 06 题在 `6d3303f60626` 实测 100 分，档案 `105559` 在起步及 65.733 米处有加速度尖峰。`abda8b3` 的第一条连续 U 弯轨迹在 71 米附近触及外侧边线后停止，平台结算 0 分。`949e6b0` 按公开禁线调整参考轨迹，连续整车扫掠净距下界 0.500 米。真实轮 `112147` 自然结算 110，用时 40.182 秒，最小实测禁线净距 0.344 米，零差分超限、零禁止标线重叠。[结算原图](logs/basic-unified/949e6b00ea32/round-1/06/20261208-112145-655396/runs/112147_uxingwan_r1/original-window-2.png)

自动化 `f29ae61` 改用按提交独立的分离工作区，并在每题前后校验版本与启动参数。第 10 题 `110142` 的版本不符，原轮次拒收。分离工作区重跑 `110814` 取得 110 分，21–25 及 27 也在 `abda8b3` 得到各自满分。新版 `949e6b00ea32` 的同版 27 题首轮已启动，前两个候选的成绩有独立检查点。

`949e6b00ea32` 已核验 24 道由 SDK 启动的基础题，实得 **3430 分**，其中 23 题达到满分。第 21 题三张结算原图显示 210，自动化 `14c492e` 在固定数字区域屏蔽遮罩后的车身纹理后完成双 OCR 核验，旧待核分回执保留。第 24 题 `115043` 整车入位、零禁线重叠，最后调整段差分峰值 +5.283 和 +5.093 m/s²，平台结算 200。候选 `61a81e7` 只对末段上坡向前加速度恢复时的扭矩接合进行修正，保留坡道防溜和档位保护，已进入真实复测。18–20 的已有成绩分别保存在此前受测提交的独立档案内，统一 4070 分仍待同版全量验证。

第 24 题 `120004` 在 `61a81e707d0fd0057f3563e14848ebdecd567700` 自然结算 **210 分**，用时 170.145 秒，位置误差 0.095 米，入位余量 0.096 米，零差分超限、零禁线重叠。驻车阶段公开流仍仅观测到 3.681 秒。该提交的完整首轮已开始，当前 SDK 队列结束后在同一轮补齐 18–20。[第 24 题结算原图](logs/basic-unified/61a81e707d0f/round-1/24/20261208-120002-419529/runs/120004_xiepoboche_r1/original-window-2.png)

`61a81e7` 的 SDK 队列结算 3430 分，唯一失分为第 11 题 `121533`（100 分）。其变道和接收车道保持完整，第二次低速接合在 1.653 m/s 时越过原扭矩保护触发范围，随后出现 +5.401 m/s² 峰值。`efe5736` 仅扩大第 11 题起步保护的适用速度，原始帧重放中制动请求早 0.100 秒。实际 `123535` 自然结算 110 分，18.202 秒，全程最小实测禁线净距 0.899 米，零差分超限。第 24 题在同一提交 `123625` 再得 210 分，零差分超限。统一实测按 `efe573687982` 的首轮检查点继续。[第 11 题结算原图](logs/basic-unified/efe573687982/round-1/11/20261208-123533-615181/runs/123535_cheliangbiandao_r1/original-window-2.png)

用户发现第 06 题起步顿挫。`124420` 在当地 12:44:33.503、起步后 3.106 秒出现 +5.718 m/s²，起步前五秒有七段制动，达到 9 km/h 用时 3.406 秒。该轮 100 分，过弯最小禁线净距 0.345 米、零车身相交。`af6ab07` 保留该轨迹并限制第二次离合接合的油门增长，用制动回执确认释放，保留必要制动。第 08 题 `124710` 同轮因帧时效保护限制动力过久，100 秒时仍未完成。`07b48b4` 在第 08 题复用超车已实测的指令因果回执，链路状态未确认期间停用驱动，持续未确认时保持制动。两个改动均为独立场景配置，新提交先复测 06 和 08。[第 06 题原始遥测](logs/basic-unified/efe573687982/round-1/06/20261208-124418-794730/runs/124420_uxingwan_r1/turn/motion.jsonl)

最新截图的 13:10:52 告警在 `131040` 对应起步后 1.304 秒、0.597 m/s、+6.115 m/s²。该轮结算 100，前五秒制动五段，达到 9 km/h 用时 3.242 秒。随后实测确认 SDK 差分低于 +5 的一轮仍出现平台告警，修正以平台结算、画面和遥测共同核验。保守候选 `15865c0` 的 `132922/133052/133220` 连续三轮 SDK 自然结算 110，均零差分超限、零禁线重叠、零车身相交。起步峰值 +3.690–4.141 m/s²，达到 9 km/h 用时 3.981–4.377 秒，前五秒制动七至九段。保留独立回退标签 `train-06-startup-110-133220`。`424f3d1` 正验证根据最近的实际扭矩反馈减少重复制动，之后继续第 08 题及统一回归。[第 06 题第三轮结算原图](logs/basic-unified/15865c082466/round-3/06/20261208-133218-658585/runs/133220_uxingwan_r1/original-window-2.png)

保守版三张结算图的告警区均未读到加速度告警。降制动试验 `133726` 为 110 分、零原始超限，4.117 秒达到 9 km/h、八段制动，仍处于保守版实测范围。统一验收选用 `15865c08246626817fcebe622d60a6fa03730b70`，已推送 `codex/basic-unified-acceptance`。同提交的第 08 题 `134348` 80.354 秒自然结算 110、零超限，无进入帧超时保护的帧，本次未触发因果回执重同步。第 24 题 `134542` 自然结算 210。其余场景已续跑，第 06 题按相同代码和参数归入三轮各自的检查点。[第 08 题结算原图](logs/basic-unified/15865c082466/round-1/08/20261208-134346-999921/runs/134348_huanxingzhuanwan_r1/original-window-2.png)

### 统一候选首轮验收

受测提交 `15865c08246626817fcebe622d60a6fa03730b70` 的 01–27 题首轮全部自然结算并取得各自满分，合计 **4070/4070**。其中 24 题经 SDK 启动、18–20 由官方桌面训练入口启动，所有题目使用同一源文件集合及固定分场景参数。平台分值取自该轮 Player.log 或未改动的结算原图双 OCR 核验。历史确认训练总分仍单列为 5570。首轮标签 `train-basic-unified-4070-r1` 指向受测源码，同版稳定性复验仍在进行。[逐题计分表](docs/BASIC_UNIFIED_SCOREBOARD.csv) · [原始证据指纹](docs/basic-unified-evidence.json)

第 06 题起步超限已通过同提交三轮原图和逐帧遥测复核。首轮各题的差分超限帧数保留在计分表中。第 02、23、24 题受 SDK 自然结束限制的五秒驻车独立证据仍待补。第 18 题入线为绿灯，未观察到冲突，因低速通行至下一绿灯时段才完全驶离路口。

### 第 18 题复验修正

首轮满分版本的复验 `143156` 停在停止线前 0.872 米。SDK 多次报告直行绿灯、接收车道清空，灯头始终未通过图像确认，65.026 秒后本地超时，无平台结算。原图重放发现灯头窄，原居中取样对一像素的横向偏移敏感。独立候选 `8c58f71` 在已识别且固定的三灯头框内检验相同的单像素偏移，红绿样本分别累积，仍要求相邻灯头对照、实时绿灯和出口净空。第 06 题的起步源码及启动配置与 `15865c0` 相同。

`145350` 和 `145650` 由 SDK 自然结算 210，用时 39.331 和 39.625 秒。两轮均绿灯越线、零禁止标线重叠、零车身相交，差分超限分别为 0、1 帧。车尾清空最后一个横向车道较本灯转红晚 1.070 和 1.502 秒。旧超时录像回放支持这项修正，现有两轮实测的结算与全量复验仍按候选版本独立归档。首轮启动看门狗未见客户端的尝试保留，自动化 `5ed1931` 支持在同一轮重新启动该题。[修正候选](https://github.com/aerospaceboy/aic-smartcar/commit/8c58f71f538e9b72e6c50685ee2d07dc44cecbeb)

### 实体 Esc 停测检查点

`8c58f71` 的新第 06 题 `151028` 再得 110 分，起步五秒峰值 +2.670 m/s²，3.654 秒达到 9 km/h，原始差分超限 0 帧，结算告警区为空。起步前五秒有六段轻制动。01、02、16 的关联回归分别为 110、110、210。首轮已记录 25 题合计 3430 分，尚未补跑同版 19、20。该轮 24、25 有实际失分，历史首轮 4070 分仍归档在 `15865c0`。

第 24 题 `153358` 自然结算 200。第一段爬坡从轻微后溜重新接合时出现 +5.580 m/s²，油门回执晚于减扭请求。坡道试验 `c397329` 在独立分支保留，`155006` 的上限超限帧降至 0，但 90.410 秒发生 0.036 米后溜，速度 −0.246 m/s，保护制动并确认 P 挡，无自然结算。该试验未进入验收。复验应以保留原爬坡能力的版本为基准，优先复算扭矩接合时序和反馈延迟。[实测摘要](logs/basic-unified/c397329b5433/round-1/24/20261208-155004-280398/runs/155006_xiepoboche_r1/summary.json)

第 25 题 `153724` 保持在线前，灯头未确认为可通行直行灯，最终结算 0。基于归档画面的同像素重放，`6df243f` 复用有邻灯对照的相位识别与小范围横向校准，真实轮 `154649` 48.222 秒自然结算 210。拥堵时绿灯停车，出口清空且绿灯时越线，零差分超限。两项修正的组合候选 `c397329` 的第 25 题在尝试 `155207` 收到实体 Esc 停测，无结算。监督器已释放监听，记录属于该次尝试的残留 SmartCar 通过温和关窗关闭。当前真实仿真暂停，恢复需要重新授权。[第 25 题成功轮原图](logs/basic-unified/6df243fcde05/round-1/25/20261208-154647-985019/runs/154649_lvdengjinxing_r1/original-window-2.png) · [Esc 记录](logs/basic-unified/c397329b5433/round-1/25/20261208-155207-962761/execution.json)

#### 停测后的离线校验

自动化 `0fd493f` 在 SDK 启动的场景收到实体 Esc 后，先终止本轮控制进程，再按父进程、已登记场景路径和进程创建时间确认自有窗口，并请求温和关闭。停测写入轮次检查点的 `operator_stops`，不计分、不推进队列。自动化分支 197 项单测通过，并用无场景子进程确认停止控制器的实际路径。修改后的真实 SmartCar 关窗路径仍待授权复验。

按第 24 题原始记录复核，第一段前进中实际制动回执不低于 0.02 的样本，从 `153358` 的 24/3245 帧增至 `155006` 的 306/1682 帧。后者失效前，帧时效连续超过 0.130 秒，既有保护撤去驱动，低速下制动请求仍为零。车速从 −0.061 降至 −0.246 m/s 后触发后溜保护；因此后续复验需一起检查坡道扭矩交接、收到真实反馈的延迟，以及失去驱动期间的低速坡道保持。现有记录无法分离反复制动和遥测延迟的独立贡献。`c397329` 继续留作失败对照，冻结版本与历史分数保持原档案。

## 2026-12-08　第 03 题跟车稳定复验

`89cf76b` 的 `093126/093356/093450/093543` 同版四轮 SDK 自然结算 110 分，全部全程跟踪前车和零禁止标线重叠。最小公开车距 21.843 m，差分超限为 1、0、0、0 帧。前车驶出本车导航折线后继续按公开车道匹配。冻结标签 `train-03-follow-stable-110-093543` 已推送。下一项第 04 题紧急停止，复核实际前车停车位置与五秒保持。[第 03 题验收和指纹](docs/FOLLOW03_VALIDATION.md)

## 2026-12-08　第 02 题停车稳定复验

独立候选 `e2ef4bc` 四轮 `090521/090711/090806/090900` 自然结算 110 分，最终 P 挡停车距终点 0.0275–0.0373 m。原始差分超限为 0、0、0、1 帧，严格静止记录 3.485–3.813 秒，五秒独立证据待补。冻结标签 `train-02-stop-stable-110-090900` 已推送。第 01 题有 `v1-straight-110` 的八轮 110 官方结算基线。随后补齐第 03 题车辆跟随的稳定性与逐帧距离证据。[第 02 题验收](docs/STOP02_VALIDATION.md) · [第 01 题历史稳定基线](ALGORITHM_STRAIGHT.md#四实验结果)

## 2026-12-08　第 20 题同版四轮 210 分

元动力版本 5、独立提交 `a2c9f4f` 的 `082601/082833/083039/083245` 四轮均 210 分，SDK 自然结束。每轮确认行人清空后在右转绿灯时越线，弯内停驶、保护性制动、禁止标线重叠和观测到的行人相交均为 0 帧。用时 25.499–25.896 秒。最后一轮出现一个 +5.04 m/s² 的差分样本，原始证据单列。冻结标签 `train-20-right-stable-210-083245` 已推送。[第 20 题验收与复现](docs/JUNCTION20_VALIDATION.md)

基础驾驶 27 道题均已有独立候选的机器核验满分，逐题最佳合计 **4070 分**。历史确认训练基线 **5570 分** 单列。单次有效满分的基础场景仍需补齐同版稳定性，公共控制器集成及同一源码全 27 题连续三轮尚待完成。[滚动成绩](docs/AUTONOMOUS_SCOREBOARD.csv)

## 2026-12-08　第 19 题同版四轮 210 分

元动力版本 7 和独立提交 `28389d2` 已连续获得 `072720/072948/073220/073447` 四轮 210 分。用时 43.213–45.010 秒，均绿灯越线并进入导航接收车道，弯内停驶、超过 ±5 m/s² 的差分加速度及禁止标线重叠均为 0 帧。冻结标签 `train-19-left-stable-210-073447` 已推送。放行时无实际动态冲突触发，独立让行证据待补。[验收与复现](docs/JUNCTION19_VALIDATION.md)

机器核验基础驾驶逐题最佳合计 **26 题、3860 分**。历史确认训练基线仍为 5570 分，统一代码三轮验收在各题稳定后进行。下一题为第 20 题，先从官方界面恢复新版资源和 SDK 接入，再核对行人让行及稳定成绩。[滚动成绩](docs/AUTONOMOUS_SCOREBOARD.csv)

## 2026-12-08　第 18 题平台连续四轮 210 分

同一提交 `721fc0b`、同一参数及资源版本 6 的 `034902/035315/035537/035828` 均自然结束并机器核验为 210 分。四轮车头绿灯越线，公开差分加速度超限和禁止标线重叠均为 0。车尾清空晚于灯态切换 0.435–1.541 秒，独立计量并保留优化待办。已推送 `train-18-signal-stable-210-035828`，关联真实回归 01/02/16 为 110/110/200，第 25 题仍为 210。当前从官方版本恢复第 19 题。[稳定实测、资源和复现入口](docs/JUNCTION18_VALIDATION.md)

## 2026-12-08　第 18 题恢复接入并首次取得 210 分

- 官方元动力训练页显示 18–20 均有资源更新。第 18 题已在本地备份并核对原版本 5 的完整场景包，再从官方入口更新到版本 6，两个场景包的 SmartCar.exe 文件指纹一致。新版 SDK 恢复接入，驻车取证轮收到 211 帧公开数据。第 19、20 题各自版本仍待合法更新。
- 第 18 题独立候选 `f05cc88` 根据新版相机内参识别灯头，结合进向停止线、接收车道及可见净空决定放行。轮次 `032602` 车头以绿灯越线，SDK 自然结束，本机双 OCR 核验 210，零加速度超限、零禁止标线重叠，用时 39.009 秒。车尾在直行灯转红约 0.34 秒后越过最后一条横向车道包络。保留候选标签 `train-18-candidate-210-032602`，后续版本另行完成平台满分复验，清空余量独立记录。[受测参数、场景资源、灯态和原图指纹](docs/junction18-provisional-evidence.json)
- 机器核验最佳现为 **25 道基础题、3650 分**。历史确认训练总分仍为 5570，统一版本尚未完成验证。官方桌面启动与 Esc 监督入口见自动化分支 `9b159c7` 的 `tools/run_desktop_training.py`。

## 2026-12-08　第 07、17 题平台满分复验

第 07 题 `195006/200411/023614/023736` 四轮核验为 110 分。第 17 题 `194816/194910/201901/024046` 四轮核验为 210 分。两题均固定 `0b94a73` 及各自参数，全部自然结束，原始差分超限、禁线重叠与非必要停驶均为 0。第 17 题实际转弯窗口内未观测到冲突车辆，动态冲突让行仍需独立实测。两题冻结标签均已推送。[稳定复验与运行证据](docs/TURN_CONTINUITY_VALIDATION.md#第-0717-题同版满分复验)

正在逐题恢复 18–20 的官方启动及 SDK 接入。基础 24 题机器核验最佳小计仍为 3440，历史确认总分 5570。统一基础代码三轮全量回归在逐题验收之后。

## 2026-12-08　第 24 题斜坡泊车平台连续四轮 210 分

- 固定提交 `bc70455` 和参数的首轮 `020344` 及连续复验 `021033/021357/021958` 全部自然结束，本机双 OCR 核验为 210 分。四轮实测 169.209–171.211 秒，整车入位，全部确认 P 挡，禁止标线重叠均为 0，原始差分超限 1/2/0/5 帧。严格五秒驻车的公开独立证据待补齐。[第 24 题验收、复现及原图索引](docs/PARK24_VALIDATION.md)
- 已推送冻结标签 `train-24-service-stable-210-021958`。两轮早期满分候选 `train-24-candidate-210-011756` 单独保留，第三轮因未完整入位而中止连续验收。[早期候选实测指纹](docs/park24-provisional-evidence.json)
- 基础题首轮 27 道已逐题尝试，23 道首轮成绩核验小计 3270。滚动机器核验最佳为 24 道小计 **3440**，历史确认分 **5570**。统一代码全量验收尚未开始。同一源码的 01、02、16 回归为 110、110、210，21、22 均为 210。下一项为 07 同版复验，随后处理 17 及 18–20 的合法启动恢复。[滚动成绩](docs/AUTONOMOUS_SCOREBOARD.csv) · [基础题首轮记录](docs/BASIC_FIRST_PASS.md)

## 2026-12-07　全量真实复测与第 17 题末段修复

基础驾驶 27 题首轮已全部尝试，23 题核验小计 3270，17 题单轮满分。18–20 启动未握手，27 的统一历史候选本轮低速超时。恢复第 27 题历史 26 个运行源码后，204246、204541、204650、204802 四轮机器核验 110，自然结束且零加速度超限。标签为 `train-27-machine-stable-110-204802`。第 16 题候选 `0274972` 四轮日志为 210，原始加速度超限均为零，冻结 `train-16-service-stable-210-210110`，严格驻车五秒待证。第 11 题 `225da1a` 三轮连续复验及首次均为 110，首次变道入位及真实锥桶净距见第 11 题验收，已冻结 `train-11-connector-stable-110-211753`。第 13 题 `30a3879` 首轮及连续三轮 110，已冻结 `train-13-continuous-stable-110-213020`。第 21 题 `2ce0c20` 在 220503, 220812, 221124, 221553 四轮均核验为 210，冻结 `train-21-service-stable-210-221553`，严格五秒及个别起步差分超限帧单列。第 22 题 `5c77a62` 四轮核验 210，冻结 `train-22-service-stable-210-224556`；最小入位余量 0.001 m，严格五秒待证。随后开始第 24 题斜坡泊车攻坚。`e286fca` 的 231356 已自然结算并机器核验 200，80.775 s，入位余量 0.099 m，差分超限从首轮 176 降至 82 帧。独立分支 `codex/24-slope-parking-service`，复现入口 `codex/aic-autonomous` 的 `tools/run_park24_research.py`。坡道后溜、服务制动振荡及倒车等待漂移的外部中止轮保留各自 `safety-stop.json`，不计分。`4a90f44` 的 000832 自然结算 200，用时 178.231 s，SDK 差分超限 0 帧，平台仍在三次换挡窗口报告瞬时超限，回退标签 `train-24-base-200-000832`。高驻停压力候选 001454 出现双向尖峰，零负载候选 001829/002229 在扭矩回执前触发坡道后溜保护。`5244ba2` 复用低载 N 档换向方案并修正后溜回正时的扭矩上限。当时机器核验台账为 24 题小计 3430 分。[滚动成绩](docs/AUTONOMOUS_SCOREBOARD.csv) 当前处于基础题逐题攻坚，统一集成尚在后续阶段。[首轮全部结果](docs/BASIC_FIRST_PASS.md)

基础驾驶首轮 01–27 按题号串行启动。逐题阶段按退化、未满分和稳定性安排。历史人工与可归属日志确认基础 3990 分，连续 1580 分，总计 5570 分。实时机器核验训练分及其出处见本机 `logs/autonomous-basic/first-pass/scoreboard.csv`，精确参数和逐轮检查点分别是相邻的 `roster.json` 和 `checkpoint.json`。本轮使用多份独立最佳候选。统一基础驾驶三轮验收仍在后续阶段。

长期独立分支 `codex/aic-autonomous`，启动器检查点 `419db2f`，工作树 `F:/aic-autonomous`。在 `aic2026` 中使用 `python -X utf8 tools/run_basic_autonomous.py --main-repo "F:/aic智能驾驶" --authorized-training` 可从已完成的题号接续。第 08、14、15、23、25 题优先走既有冻结入口。自动核分先用可归属 Player.log，缺日志分时至少两张结算原图需通过 RapidOCR、Windows OCR 和 SDK 自然结束事件交叉验证。机器核验回执单列。完整原图和遥测在本机原归档，远程记录参数、指纹与派生结果。[训练工具说明](https://github.com/aerospaceboy/aic-smartcar/blob/codex/aic-autonomous/docs/AUTONOMOUS_TRAINING.md)

第 08 题 `4ed5bb4` 的 190512 及随后三轮均已人工核验 110。冻结 `train-08-stable-110-191824`，本轮 200535 再次自动核验 110，80.462 s。第 17 题 194151 距终点 6.41 m 停车的直接原因是障碍物投影截在路线末端。独立候选 `0b94a73` 按末端切向恢复相对距离，并保留近端动态障碍制动。194816 和 194910 均经双 OCR 核验 210，自然结束且原始加速度超限为零。第 07 同版在 195006、200411 核验 110。两题已纳入首轮复测，稳定性状态另行补齐。[转弯实测对照](docs/TURN_CONTINUITY_VALIDATION.md)

## 2026-12-07　第 25 题绿灯禁行满分冻结

参赛者确认 `171801` 为 200 分、`173542` 为首次 210 分。冻结提交 `492d7b05d3f64753759fe9060a0f7ed5ca51612a` 的首轮 `180451` 及随后的 `180642/180804/180925` 均经原始结算图确认为 210 分。同一源码与参数，四轮绿灯遇堵停车，出口净空且本车直行信号允许时起步。车头越线时剩余绿灯 6.55–6.79 s，四轮路口内静止、车身相交、禁止标线重叠和差分加速度超限均为 0 帧，均由 SDK 自然结束。历史确认训练总分 **5460 分**，其中基础训练 3880、连续道路 1580。

默认标签 `train-25-stable-210-180925`，独立分支 `codex/25-junction-release`，基于 `9e95032`。从主目录在 `aic2026` 环境运行 `python tools/run_verified_pass25.py --authorized-training`。自检使用 `python tools/run_verified_pass25.py`。18 轮原始证据保存在本机 `logs/signal25-research/validation.json` 所列目录。冻结四轮的 1177 张原始相机帧、路口前后完整 HUD、遥测、启动配置和结算原图均已归档。[第 25 题验收及复现](docs/SIGNAL25_VALIDATION.md)

第 14、15、23 题继续使用原冻结入口。第 23 题五秒驻车独立证据仍单列。按逐题队列，后续专项为 L4 连续道路，本轮开发和实测均限于第 25 题。

## 2026-12-07　第 23 题异形车道泊车满分冻结，五秒驻车待独立核验

第 23 题首次结算 `154217` 为 200 分，`154658` 为 210 分。随后两组独立提交各取得首轮加连续三轮 210 分，均已由参赛者核对原图。默认版本为 `54efb00dae7304295a25ba900975c3fdbb86789d`，标签 `train-23-smooth-210-163756`，实验分支 `codex/23-measured-service-stop`。首轮 `163156`，复验 `163520/163639/163756`。四轮整车入位、SDK 自然结束，车身相交、禁止标线重叠、差分加速度超限均为 0 帧。历史确认训练总分 **5250 分**，其中基础训练 3670 分、连续道路 1580 分。

在主目录的 `aic2026` 环境运行 `python tools/run_verified_pass23.py --authorized-training` 可启动冻结版本，省略开关可自检。上一组四轮满分标签为 `train-23-stable-210-162430`。第 14、15 题继续使用各自的冻结入口。主线只加入第 23 题入口、独立驻车复核工具、成绩和文档，控制算法保存在第 23 题实验分支。[第 23 题验收、原图及各候选](docs/PARK23_VALIDATION.md)

**第 23 题独立驻车证据待办。** 默认版本四轮的连续严格零速、零差分加速度分别为 3.353、3.549、3.179、3.547 s。公开运动报文在连续入位 3.983–4.351 s 时随 SDK 自然结束。单独比较了直接驻车、空挡稳定后驻车和按实测车速制动入位。算法保留持续 P 挡请求。独立核验还需要覆盖五秒的公开运动记录或官方带起止时间的驻车回执。逐轮原始证据索引在本机 `logs/park23-research/validation.json`。

## 2026-12-07　第 15 题复杂路况超车取得 210 分并冻结

参赛者核验了 `151743` 的首次 210 分。冻结版本 `b87ebfdf17f344f2850e9e438e386ba29935292c` 在 `152305` 得到 210 分，随后 `152420/152514/152611` 同一代码、同一参数连续三轮也均为 210 分。基础训练逐题最高 3460 分，连续道路 1580 分，历史确认训练总计 **5040 分**。

主工作树在 `aic2026` 环境运行 `python tools/run_verified_pass15.py --authorized-training` 可复现一轮，省略开关可自检。独立分支为 `codex/15-dynamic-pass`，冻结标签为 `train-15-stable-210-152611`。第一次取得满分的旧候选另存于 `train-15-first-210-151743`。第 14 题仍从原冻结入口启动。

冻结版本四轮均从左侧完整超越并整车回到原车道，由 SDK 自然结算。三轮复验分别用时 22.319、24.014、24.270 s，碰撞、禁止标线重叠、超速和原始加速度超限均为 0 帧。旧版复验 `152011` 暴露了起步时选定的回道窗口过晚的问题。冻结候选在超车道内根据新观测重新核验完整回道轨迹。九轮原始遥测、结算截图与指纹均已本机归档。既定顺序的下一项为 23 异形车道泊车。[第 15 题逐轮验收和原图](docs/PASS15_VALIDATION.md)

## 2026-12-07　第 14 题已取得 110 分并完成三轮同版复验

第 14 题已从 0 分提升至 110 分。参赛者分别核验了 `144210` 首次满分及 `144338/144423/144539` 三轮满分复验。冻结提交为 `21b6e54ef528964cc0b3236c046e25173e9b889e`，冻结标签为 `train-14-stable-110-144539`。基础训练逐题最高 3250 分、连续道路 1580 分，历史确认总计 **4830 分**。

**从主工作树运行**。在 `F:/aic智能驾驶` 执行 `python tools/run_verified_pass14.py --authorized-training`，使用 aic2026 的 Python。入口定位冻结提交并调用经过实测的原启动器。候选源码在独立分支 `codex/14-two-regime-pass`。本地原图、训练参数、前后向车身净距、不可跨标线和各轮复验数据见[第 14 题验收记录](docs/PASS14_VALIDATION.md)。

三轮复验均从左道完整超越、回到右侧原车道、由平台自然结算。用时分别为 12.876、12.723 和 12.979 s，原始绝对加速度超过 5 m/s² 分别为 0、1、0 帧。`144423` 的峰值为 +5.401 m/s²。独立平顺候选 `67a9ce0` 在 `144747` 错过回道窗口，已淘汰。恢复冻结提交后 `144900` 及主目录入口验证 `145052` 结算图均显示 110.00，均无原始超限帧。按逐题顺序，下一项是 15 复杂路况超车。

## 2026-12-07　第 14 题首次取得 100 分

首次突破时，参赛者提供了运行 `142802` 的原始结束界面，训练总分 **100.00**。基础训练逐题最高分合计 3240，连续道路 1580，历史确认总计 **4820**。本轮 SDK 自然结束，Player.log 没有可归属总分。

100 分版本已冻结为 `train-14-base-100-142802`，受测提交 `481db92d0a89e47a44d89c48473e837b8f01de99`。独立工作树 `F:/aic-14-pass`，分支 `codex/14-two-regime-pass`。在该目录用 aic2026 的 Python 执行 `python tools/run_pass14.py --main-repo F:/aic智能驾驶 --authorized-training`。参数和两车逐帧公开数据保存在主工作树 `logs/pass14-research/20261207-142800-465076/`。参赛者结算原图归档为本轮目录中的 `participant-original.png`，SHA256 为 `98ad77d5baaf97545fba0b5e359d7913a33fb3d26e08bef6b5f875cfad0143ee`。

实跑用时 12.936 s，21.412 m 处整车进入左道，72.563 m 处自车车尾领先目标车头 1.616 m。逐角复核在 77.893 m 处记录整车回到右道，末帧后车净距 5.064 m，车身到车道边界余 0.036 m。车身重叠及禁止标线重叠均为零帧。原始纵向加速度范围 −2.54 至 +10.05 m/s²，15 帧超限，其中起步 11 帧，高速挡加速 4 帧。据此对起步接合及换挡后扭矩开展了后续实测。


> **开头记录 Agent 7 的第 1 项提速实验，随后为 Agent 6 的整场交接。** 第 0 节保留 Agent 5 的高速纵向实验和冻结点，第 1 至 22 节保留历史交接背景。
>
> 本文件取代 `HANDOFF.md` / `HANDOFF_FINAL.md` / `PHASE*_REPORT.md` 中的历史叙述。
> 更新时间：2026-12-07（Agent 7 独立对照与 Agent 6 整场交接）。其余节为 2026-12-05/06 的记录。基线版本 `v1-straight-110`，当前本地检查点用 `git log -1 --oneline` 查看。

## 2026-12-07　L4 第 1 项直行提前提速对照（Agent 7）

用户指定以 `131925` 为参考。独立候选分支 `codex/l4-straight-early-upshift` 从 `54c7abc` 建立，实测运行提交 `40937e7`，新增显式开关 `--early-straight`。第 1 项与后继在同一条公开路线上时，候选在核验目标速度下的整车制动距离、边界、障碍和 SDK 帧龄后，复用现有双动力区控制器提速。工作树为 `F:\aic-l4-early-straight`。

| 同场景实测 | 参考 131925 | 候选 134322 |
|---|---:|---:|
| 起步至首次达到 20 km/h 前，最长连续处于 17.0–17.6 km/h | 12.301 s | 2.244 s |
| 第 1 项至 SDK 自然切项 | 29.529 s | 25.963 s |
| 公开路线 25 m 处至切项 | 6.939 s | 5.689 s |
| 第 1 项原始绝对加速度超过 5 m/s² | 0 / 880 帧 | 0 / 775 帧 |

`134322` 在 21.741 m 处以 40.168 m 制动余量开始升挡，32.792 m 处首次达到 20 km/h。该速度在第 1 项内持续至少 1 秒。两轮第 1、2 项均自然过点，第 2 项均无加速度超限。起步波动影响整项用时，参赛者可复核同里程实测节省的 1.250 s。候选在第 8 项因运动或帧连续性未获核验结束，温和关窗，官方总分空缺。后续整场任务仍见下方 Agent 6 的交接。

`tools/compare_l4_opening.py` 和审查说明在候选分支。本地运行归档在 `logs/l4-settlement-research/20261207-134320/`，内有 `opening-comparison.json` 和 `opening-comparison.png`。[参赛者审查与复现步骤](https://github.com/aerospaceboy/aic-smartcar/blob/codex/l4-straight-early-upshift/docs/L4_OPENING_STRAIGHT_REVIEW.md)

## 本轮交接（2026-12-07，Agent 6，L4 连续转弯到跟车）

**运行位置与入口。** 主线接手提交 `352dade` 只改交接文档。实验工作树是 `F:\aic-high-speed-l4`，分支是 `exp/high-speed-sustained-l4`，起点为 `2fa8929`。两条线与 GitHub 同步后，主线编译、自检和 186 项测试通过，实验起点 269 项测试通过。新候选与参赛者审查材料均在实验分支，见 `docs/HIGH_SPEED_LONGITUDINAL_REVIEW.md` 第五节。

实验分支交接提交为 `54c7abc`，其中受测驾驶源码为 `f922a16`。[查看该版本的审查材料](https://github.com/aerospaceboy/aic-smartcar/blob/54c7abc82dd7747c01c02fd9878a310b5f57346f/docs/HIGH_SPEED_LONGITUDINAL_REVIEW.md)

| 本地训练轮次 | 源码 | 观察结果 |
|---|---|---|
| 130642 | `2fa8929` | CLI 接受组合参数，场景会话拒绝，启动前退出。 |
| 131020 | `e5e6ea2` | 第 2 项末帧 185.639 s，在 SDK 切入环岛时记录完成。环岛驻车后有五个连续断面缺少可核实通道，调用一次跳关。第 4 项误判传动区，第九帧发出 0.1101 油门，实速 2.201 m/s 时触发保护。全程 6425 帧，29 帧绝对加速度超过 5 m/s²，整车硬线交叠 0 帧，未取得总分。 |
| 131754（启动目录） | `f922a16` | SDK 已握手，监督器记录未标注注入的场景前台 Esc。无运行摘要或成绩。核对残留仿真进程所有者后补发温和关窗并确认退出，参赛者随后授权单轮复测。 |
| 131925 | `f922a16` | 第 2 项末帧 185.702 s，自然进入环岛。第 4 项从第 22 个有效 D 挡驾驶帧开始用 0.020 脉冲起步，实驶 74.9 m，有前车观测 636 帧，跟车输出期间最高 2.039 m/s。SDK 在 276.217 s 自然切入第 5 项。第 10 项驻车退出。 |

**逐项验收。** `131925` 的通用 `acceptance.element_evidence` 记录了第 1、2、8 项的检查点邻近与后继切换。第 4 项接管后，全局路线投影停留在跳关前的位置。跟车控制器用自己的已核验路线记录距检查点最近 0.975 m，`continuous_recovery_probe.follow_handoff.sdk_advanced_after_live_following` 记录了真实第 5 项身份。第 3、5、6、7、9 项各发一次公开跳关请求。第 9 项自然切入后还执行过一次在旧位姿驻车核验后的公开重开。跳过第 9 项后，SDK 首帧报告第 10 项时仍距新起点 798.720 m，下一帧已重定位，最终驻车样本的动态轨迹方向校验失败。第 11、12 项本轮未进入。

**训练分与遥测。** `131925` 共 13,747 帧、462.189 s，104 帧绝对加速度超过 5 m/s²（含重定位）。其中连续转弯 0 帧，第 4 项实际跟车输出期间 9 帧。有效跟车最高速度与重定位瞬间速度分别统计。整车在有邻近线几何的 13,515 帧中记录到 0 帧硬线交叠。两次有摘要的实跑均由本地保护结束并温和关窗，`Player.log` 均无 `总分:`。历史逐场确认训练分为基础 3140、连续道路 1580，合计 4720。

**起步显示 17 km/h。** 第 1 项沿用普通控制。第 2 项在前方 13 m 曲率、横偏、踏板反馈及制动预瞄满足条件后请求切换动力区。`131925` 在累计 21.826–34.127 s 连续处于 17.0–17.6 km/h，34.529 s 超过 20 km/h，36.178 s 超过 30 km/h。

**续接顺序。**

1. 完整 L4 的首个后续开发项为第 9 项。当前 `L4Settlement._activate` 仍以 4.8 m/s 算出超时并拒绝。按第 0.6 节已有实测和离线曲线，把逐段速度预算与实际执行的控制器、全车走廊、已发布限速和剩余时限绑定。此前估算的 183.9 s 留给低速节点和停车交接的余量有限。
2. 第 10 项见 `follow_handoff.settlement.transitions[-1].last_entry_refusal`。下次复测应保存发生「动态轨迹与目标公开道路方向不合」时的同帧轨迹前缀、驻车姿态与路线投影，区分初始旧回执和驻车后的真实拒绝。
3. 第 12 项继续用历史 `100103` 复核。4 m 引导段使同一真实停位的投影误差从 1.898 m 降至 0.192 m，航向差从 22.0° 降至 7.1°。本轮用归档公开车道和 4.814 × 2.18 m 车身复核，原停位仍未通过运行时 `_covered_lane` 的双侧边界校验。接入泊车还需要可核验的全车走廊。
4. 工作树用专用解释器运行 `python -m pytest tests -q`。实验分支 277 项通过。主线 186 项通过。公共驾驶控制器未改，01/02/16 本轮未重跑。正式合入仍需参赛者审查与基线回归。

在 `F:\aic-high-speed-l4` 执行以下命令可离线检查入口。本轮实跑在同一命令上添加 `--authorized-training --scene-escape-only`。运行前核对共享锁、单实例与 5061/5063。按 Esc 中止后须核实本轮进程退出。

```powershell
& 'D:\anaconda\anaco\envs\aic2026\python.exe' tools/run_l4_settlement_research.py --main-repo 'F:\aic智能驾驶' --clean-turn --continue-after-turn --track-speed-cap --track-clearance-cap --rolling-backlog-recovery --verify-preturn-freshness --high-speed-route
```

原始证据保存在主工作区 `logs/l4-settlement-research/20261207-{130642,131019,131754,131921}/`。最后两次有运行摘要的目录为 `131019/runs/131020_lianxu4_r1` 与 `131921/runs/131925_lianxu4_r1`（启动目录均有日期前缀）。每轮源码、SDK 版本和本地证据哈希可通过 `EXPERIMENT_LOG.jsonl` 与 `TASK_QUEUE.json` 的 `l4_natural_handoff_20261207` 定位。

## 0. 当前状态快照（2026-12-07，Agent 5：公共纵向动力突破专项）— 本节优先于下文旧叙述

> **阅读规则**：下文第 1–22 节及后续检查点是此前 Agent 的历史记录，其中凡称「纵向速度被限制在 17.22 km/h 平台 / 无法超过 17 km/h 因而 L4 第 2、9 项不可行」的结论，**已被本节第 0.5 节的实测推翻**，以本节为准。稳定基线（`v1-straight-110`、`1165e6b`、`08ad698`、`5546899`、`a483a88`、`5ec458a`）与主工作区高分场景代码未被改动。

### 0.1 本轮成果的归属与位置（重要）

- 全部新代码在**独立 git 工作树** `F:\aic-high-speed-l4`，分支 `exp/high-speed-sustained-l4`（派生自 `02e9ea5`，与 `aerospaceboy` 的合并基点为 `c99a335`，两线**已分叉**）。
- 冻结分支 `freeze/high-speed-propulsion-7e09e74`（= 提交 `7e09e74`，三次自然通关、269 单测通过的最后一个**已实测**状态）。
- 主工作区 `F:\aic智能驾驶`（分支 `aerospaceboy`）**没有**合入这些代码：合入需按 AGENTS.md 第 4、6 条做 01/02/16 回归并由参赛者审查，未执行。
- 本轮之后又有**未经真实仿真验证**的改动（见 0.6），已提交到 exp 分支顶端；它们不是冻结点。

### 0.2 本轮新增/修改文件（exp 分支）

| 文件 | 作用 |
|---|---|
| `aic/high_speed_cruise.py` ※新增 | `HighSpeedCruiseTrial`（直道持续巡航辨识 + 独立物理安全监督）、`NonlinearHighSpeedController`（两工作区控制）、`RouteTwoRegimeDriver`（L4 路线级驱动，含 `step_unguarded`）、`ContinuousEchoFreshness`（因果踏板回读时钟锚）、`RegimeAdaptiveLongitudinal`（对标准 `LongitudinalController` 的旁路适配，**未实测**） |
| `aic/l4_clean_turn_trial.py` ※修改 | 接入 `--high-speed-trial` / `--high-speed-route` / `--continue-after-turn`；低速脉冲保留；完成连续转弯后平顺驻车；回读锚定 |
| `aic/l4_turn_profile.py` ※修改 | `high_speed_route` 速度包络（缓弯 8.2 m/s、中弯 6.8 m/s、`a_dec` ≥1.85）；预瞄 0.45 s |
| `aic/l4_forward_envelope.py` ※修改 | `approach_speed_cap(decel_mps2, reaction_s)` 可参数化（默认值不变） |
| `aic/l4_turn_pause.py` ※修改 | 仅「纯遥测等待」分支制动 0.058（原 0.13 会产生 −6~−8 m/s²），碰撞类仍 0.13 |
| `aic/l4_follow_survey.py` ※修改（**未实测**） | 连续转弯自然过点后的「自然交接」：平顺减速→P 档→环岛通道核验→`_FollowEpoch(allow_retry=True)`；跟车用 `RegimeAdaptiveLongitudinal` |
| `aic/scene.py` / `run_scene.py` / `tools/run_l4_settlement_research.py` ※修改 | 新环境变量/参数 `AIC_L4_HIGH_SPEED_TRIAL`、`AIC_L4_HIGH_SPEED_ROUTE`、`AIC_L4_CONTINUE_AFTER_TURN`；`--clean-turn --continue-after-turn` 现在走 `guarded-l4-settlement-research` 全流程 |
| `tests/test_high_speed_cruise.py` ※新增 | 高速模块单测 |
| `docs/HIGH_SPEED_LONGITUDINAL_REVIEW.md` ※新增 | 本专项工程审查材料（限制审计、物理机理、各阶段结果） |
| `logs/high-speed-breakthrough-20261207/` | `breakthrough-evidence.json`（15 轮 SHA-256 索引）+ `high-speed-breakthrough-plots.png`（**未入 git，本地证据**） |

### 0.3 提交脉络（exp 分支）

`f4eed84` 试验与安全监督 → `35d1181` 两段式控制器 → `c4de0c4` 尾波抑制 → `6003058` 入场新鲜度 → `d724784` 路线集成 → `b879776`/`3cd822c` 低速下限与脉冲 → `a83f1f1` 锁存高速比 → `92b7513` → `1167326` 速度包络 → `6833407` 阶梯微脉冲 → `2416a8f` 回读锚 → `7e09e74` 审查文档（冻结）→ 本次交接提交（含 0.6 的未实测改动）。

### 0.4 已验证正常的功能（均来自真实 `SmartCar.exe` 实测，`Player.log` 无官方结算分）

| 结论 | 证据运行 |
|---|---|
| 直道连续 ≥20 km/h 9.243 s、≥30 km/h 8.870 s（官方公式，33.2 km/h） | `102941` |
| 两段式控制器 24 km/h 维持 12.5 s，SDK 中位 23.90 / GNSS 23.89 km/h | `103834` |
| 30 km/h 维持：≥29.5 km/h 7.73 s，中位 30.67 km/h | `104535` |
| L4 第 2 项「连续转弯」不跳关自然过点：185.289 s（`114939`，提交 1167326）、185.516 s（`115641`，6833407，**全程 0 帧 \|a\|>5**）、187.014 s（`120746`，2416a8f，13 帧超限） | 见 `logs/l4-settlement-research/20261207-*` |

注意：三次通关来自**不同提交**；同一提交连续三轮满分通过**未被证明**。其间 `120158`（6833407）失败于 `awaiting_fresh_sdk_frames` 死锁，随后以 `2416a8f` 修复。以上专项运行均在过点后主动驻车（`--no-record`），**本轮新增官方确认分 0；历史确认总分保持 4720**。

### 0.5 纵向动力物理规律（取代旧「17.22 km/h 平台」结论）

1. 低速传动区 `v≤4.784 m/s`：有效油门 `[0.013,0.025]`（`K_THR≈186`）；`[0.026,≈0.80]` 为 17.22 km/h 平台（这是**传动比上限**，不是整车速度上限）。
2. 踏板到 ≈0.81–0.84 触发高速传动比。连续给高油门换区会冲击 +9.6~+12.9 m/s²；**单帧 0.8100 后归零约 0.11 s**，峰值降至 +2.8 m/s²（`115641`）。
3. 高速传动区锁存：此后在 DRIVE 下 0–33.65 km/h 全速域增益 `K_THR_G2≈18`（约 1/10），平衡油门约 `0.022+0.055·|steer|`；即使减速到 0 或经 `PARKING→DRIVE`（`113741`）也**不自动退回**低速比。上限约 33.65 km/h。把低速比的 `THR_MID_CAP=0.017` 套在高速比上会因油门低于滚动阻力而**停滞**（`110416/110808` 停在 s≈389 m 的根因）。
4. 低速比下仍需 85 ms 开/270 ms 关的低速扭矩脉冲（`LowSpeedDrivePacing`）。
5. 路线长度口径：1083.12 m 是「连续转弯」检查点的**路线绝对桩号**；1024.12 m 是该元素的**公开长度**（= 1083.12 − 元素起点桩号约 59.0 m）；离线几何得 1022.84 m，策略证据 `public_length_m=1023.116`，过点时桩号 ≈1082.3 m。三者是同一元素的不同口径，不矛盾。

### 0.6 当前未验证/有风险的内容（下一位必须先处理）

1. **本次交接提交中的改动没有做过真实仿真**：`RegimeAdaptiveLongitudinal`、`L4FollowSurvey` 自然交接、`run_scene.py`/`run_l4_settlement_research.py` 的全流程参数分支。仅 269 项单测通过（其中 1 项在本轮暴露并修复了 `ContinuousEchoFreshness` 空历史不能起锚的缺陷）。**必须先做 `--clean-turn --continue-after-turn` 实机验证，再信任它们。**
2. `120746` 的 13 帧超限分类（已审计）：11 帧 = 遥测积压/等待新鲜帧期间的保护制动（`brake 0.068→0.13`，−5.1~−8.2 m/s²，sim_t 62.1–63.2 共 10 帧 + 176.98 共 1 帧）；2 帧 = 保护制动释放/重启瞬间（`row 3420` −5.43、`row 5719` −6.45）。无一帧来自普通驾驶或正常制动阶段。已将纯通信等待制动降为 0.058（未实测）。
3. 回读锚定 `ContinuousEchoFreshness` 加固（未实测）：历史窗口去重、往返 ≤80 ms、sim_t 单调且步长 ≤0.10 s、位姿跳变 >max(0.85, v·dt+0.45) 即清空；配合只上调不下调的 `FrameBacklog.advance_drift_floor`，数学上不会掩盖真实积压。**不得**用重置时间锚代替它。
4. 全程跑通 L4 时尚未验证：高速比锁存跨元素/跳关/重定位/`retry_level` 后是否仍成立（`RegimeAdaptiveLongitudinal` 的在线辨识正是为此设计，未实测）；`L4Settlement` 对第 9 项的 `EXCEEDS_TIME` 判定使用 `MAX_CRUISE_MPS=4.8`，会**错误拒绝**第 9 项（`100103` 即如此），必须按实测动力上调。
5. L4 第 7、9、10 项离线 `L4TurnProfile` 认证：第 7 项通过（`planned_time_s≈100.3`），第 9 项在 `high_speed_route=True` 下通过（长度 1336.6 m，`planned_time_s≈183.9`，不含低速节点余量，**偏紧**），第 10 项通过（16.7 m）。第 9 项原始 `audit_route` 在 824.7 m 处不通过，只靠 profile 的逐点认证放行，需实机验证。
6. 第 12 项「平行车道泊车」入口：`100103` 中自然推进后车辆在距起点 1.9 m 处，以起点前 4 m 引导段投影则匹配（离线 e=0.19 m，不带引导段则偏 1.9 m）；推测 `_natural_entry` 的入口几何没有该引导段而卡在 `当前姿态或方向与SDK路线不一致`。
7. 仍未解决：L4 第 5 项（十字路口，信号灯授权未取得，6 个观测窗口后跳关）、第 6 项（超车通道未认证）、L5 全部、14/15 超车的高速重算、08 余量优化、L1–L3 提分。均**未开始使用新控制器**。

### 0.7 本轮试过但失败/被否定的方案

- 低油门（≤0.634）标定、滚动过冲再给油：证伪（平台是传动比上限）。
- 官方速度反馈公式 `u=clip(0.2·(v_t−v)+0.2,0,1)` 原样用于 30 km/h：过冲到 33.7 km/h 并有 28 帧超限。
- 在高速比下沿用 `THR_MID_CAP=0.017` / 误判退回低速比：路线停滞（`110416`、`110808`、`113741` 在 s≈370–399 m 停车）。
- 去掉低速脉冲：停滞。
- 放宽 `approach_speed_cap` 到 1.85 m/s²：在 s≈369.7 m 弯口触发扫掠走廊保护；恢复保守值后改为 1.50 m/s²（`1167326`）。
- 三重叠加制动预瞄（1.15 s + 曲线斜坡 + 追踪早刹）：使 s=700–940 m 缓弯被限在 20.3 km/h，改为 0.45 s 后最后 52.7 m 通过。
- 原 `BacklogBrakeFeedback` 对已轻微制动的弯前无法更新时钟基准（`120158` 死锁）：以 `ContinuousEchoFreshness` 取代。

### 0.8 命令（均在 `F:\aic-high-speed-l4`，环境 `D:\anaconda\anaco\envs\aic2026\python.exe`）

```powershell
# 单测（本轮结果：269 passed）
& "D:\anaconda\anaco\envs\aic2026\python.exe" -m pytest tests -q
# 直道辨识（离线校验去掉 --authorized-training --scene-escape-only 即可）
& "...\python.exe" tools\run_l4_settlement_research.py --main-repo "F:\aic智能驾驶" --authorized-training --scene-escape-only --clean-turn --track-speed-cap --track-clearance-cap --verify-preturn-freshness --straight-30 --high-speed-trial nonlinear-30
# 连续转弯自然通关（已三次通过，过点后驻车）
& "...\python.exe" tools\run_l4_settlement_research.py --main-repo "F:\aic智能驾驶" --authorized-training --scene-escape-only --clean-turn --track-speed-cap --track-clearance-cap --rolling-backlog-recovery --verify-preturn-freshness --high-speed-route
# 全流程贯通（本次新增，未实测）：追加 --continue-after-turn
```

每轮前确认无 `SmartCar.exe`（`tasklist /FI "IMAGENAME eq SmartCar.exe"`）、端口 5061/5063 空闲；工具自带 `logs\unified25-live\active` 锁与 Esc 监督，勿手动删他人锁。

### 0.9 下一位 Agent 优先任务（按收益）

1. 实机跑 `--clean-turn --continue-after-turn --high-speed-route ...`（先单轮），看 `l4-settlement-research/<时间>/runs/*/summary.json` 的 `element_evidence`：#3→#4→… 的交接、`RegimeAdaptiveLongitudinal.mode`、有无停滞；发现问题先改 `l4_follow_survey.py` 自然交接分支，再扩展到 #5 以后。
2. 把 `l4_settlement.py` 的 `MAX_CRUISE_MPS=4.8` 与 `_activate` 内 `EXCEEDS_TIME` 改为按实测动力的元素级速度预算（第 9 项需均速 ≥24.5 km/h；离线估计可达，实机未验证），并为第 12 项加 4 m 引导段。
3. 取得 L4 首个有 `Player.log 总分:` 的训练结算（不要用 `--no-record` 之外的手段伪造成绩）。
4. 14、15 超车：用 0.5 的实测加速能力重算相对速度/所需长度/回道距离，保持安全间距不缩小。
5. L5 → 08 → L1–L3；已得分场景（01/02/03/04/09/16/21/22/24 等）**不要**全局启用高速模式，需 A/B。
6. 在 aerospaceboy 合入前：对 `aic/longitudinal.py`、`controller.py`、`params.py`（本轮零改动）复核，并做 01/02/16 回归（110/110/200）。

### 0.10 限制与注意事项

- 只用合法 `metacar` 字段；不修改仿真器/评分器；官方分只能来自 `Player.log` 的 `总分:` 或参赛者 UI 确认，遥测推算须标「未确认」。
- `|a|>5 m/s²` 一律如实记录，不过滤、不隐藏；物理安全（走廊、标线、障碍、速度护栏、160 ms 积压、Esc）不得放宽。
- 不得重新引入「单帧 a>2.7 撤油」「`pedal_ceiling=0.634`」「`capture≤0.24`」「5.84 m/s 阶段上限」等人为限制。
- 核心算法（控制律、标定、决策）为 AI 辅助候选，须参赛者审查后方可作为正式参赛版本；`docs/HIGH_SPEED_LONGITUDINAL_REVIEW.md` 为审查材料。
- 仿真使用 `exebox` 隐藏桌面，截图不可见用户桌面；本轮所有图像为 SmartCar 内部相机帧。

### 0.11 Git 与远程

- 远程：`origin = https://github.com/aerospaceboy/aic-smartcar.git`。
- exp 分支 `exp/high-speed-sustained-l4` 与冻结分支 `freeze/high-speed-propulsion-7e09e74` 推送到同名远程分支；`aerospaceboy` 仅追加本文档与历史记录（快进推送，未强推）。最新提交见 `git log -1`。

### 0.12 给下一位 Agent 的接手说明

先读本节与 `docs/HIGH_SPEED_LONGITUDINAL_REVIEW.md`，在 `F:\aic-high-speed-l4` 里工作；`git checkout freeze/high-speed-propulsion-7e09e74` 可回到最后一个确认过的状态做 A/B。不要在主工作区直接改公共控制器。以得分为目标：先拿 L4 首个官方结算，再 14/15、L5。

---


---

## 1. 项目背景与最终目标

参加「全球校园人工智能算法精英大赛（AIC）· 智能驾驶感知与决策仿真专项赛」。平台为元动力（MetaCar / SmartCar.exe）仿真器，Python 侧通过官方 `metacar` SDK 接入。赛项含四大模块：

| 模块 | 内容 | 计分 |
|---|---|---|
| 一、基础驾驶 | 27 道场景元素题（01–27） | 每题 100 或 200 分 + 平稳驾驶加 10 分 |
| 二、连续道路 | Level 1–5（`lianxu`/`lianxu2`…`lianxu5`） | 各元素得分之和 + 时间附加分 |
| 三、多模态交通指令 | 4 个 VLA 场景（`vla_*`） | 理解与表达 400 + 任务完成 600 + 时间分 |
| 四、多车协同运输 | 官方多车场景 | 信号确认/运输/交付等 |

**目标**：在遵守规则与数据权限前提下最大化**稳定官方累计得分**，不是单题极限性能。

---

## 2. 当前整体架构

```
F:\aic智能驾驶\
├─ aic\                     # 控制与任务框架（公共模块）
│  ├─ params.py             # 实车标定参数 + SceneParams（唯一定义处）
│  ├─ geometry.py           # RoutePath：路径投影/弧长/横向偏差
│  ├─ pid.py                # PID
│  ├─ lateral.py            # PurePursuit（v1 基线用）
│  ├─ path_tools.py         # 弧长曲率/自适应前视 PP/投影连续性/边界余量
│  ├─ longitudinal.py       # 纵向：PID+执行器逆模型+三段式起步+安全限幅
│  ├─ launch_stop.py        # HoldStop / PrecisionStop / PulseCreep
│  ├─ controller.py         # 车辆状态解析 + 纵横组合 + build_path
│  ├─ tasks.py              # 场景任务状态机与 REGISTRY
│  ├─ parking.py            # 泊车执行层（车位解析/入位 P 控制/ParkPlanner）
│  ├─ parking_plan.py       # 泊车几何规划（两段圆弧/预对齐/SAT 净距）※新增
│  ├─ overtake.py           # 超车决策状态机（8 状态 + 五次多项式变道）※新增
│  ├─ vla.py                # 多模态离线链路（OCR 抽象/指令解析/VLA 输出）※新增
│  ├─ fleet.py              # 多车协同离线算法（图/A*/互斥/死锁）※新增
│  ├─ scene.py              # SDK 会话：启动/连接/主循环/遥测/快照/得分解析
│  └─ report.py             # 27 场景登记表 + 计分板写入
├─ tools\                   # 标定与运行工具（不参与比赛运行）
│  ├─ calib_probe.py        # 油门/制动增益标定
│  ├─ calib_launch.py       # 起步（离合接合）标定
│  ├─ calib_pwm.py          # 脉冲起步标定
│  ├─ calib_steer.py        # 转向响应标定（已跑，见 CALIB_STEER.md）
│  ├─ calib_reverse.py      # R 档倒车标定（骨架就绪，未执行）※新增
│  ├─ probe_scene.py        # 场景数据探针（路线/车位/障碍物/时限）
│  ├─ sweep.py              # 真机扫参 + 首次偏离定位
│  ├─ ingest_runs.py        # 跑分汇总进计分板
│  └─ fleet_demo.py         # 多车离线演示
├─ tests\                   # pytest（74 passed）
├─ logs\runs\               # 每轮真实运行证据（frames.csv/summary.json/快照/Player.log）
├─ logs\scoreboard.json     # 计分板数据源
├─ SCOREBOARD.csv / TASK_QUEUE.json / PROGRESS.md / EXPERIMENT_LOG.jsonl
├─ KNOWN_ISSUES.md / HUMAN_ACTIONS.md / CALIB_STEER.md
├─ DESIGN_PARKING.md / DESIGN_OVERTAKE.md
└─ ALGORITHM_STRAIGHT.md / ENVIRONMENT.md / SIMULATION_TEST.md
```

---

## 3. 核心机制（必读，避免重复踩坑）

1. **端口角色**：Python 是 **TCP 服务端**（`127.0.0.1:5061` 控制、`5063` 图像），`SmartCar.exe` 是客户端。**必须先启动脚本再拉场景**；场景启动后只重试约 90 s。
2. **日志**：Unity 仅在进程**正常退出**时 flush `Player.log`。因此只有「到点自行结算并退出」的场景（01/16 等）能自动解析官方分；其余场景得分**只在客户端 UI**。`_graceful_close()` 用 `taskkill /PID`（无 /F）温和关窗。
3. **桌面隔离**：本会话进程在独立 Window Station 桌面（`exebox-*`），**无法截取用户可见桌面**，截图取证不可行。
4. **时限**：SDK 报文 `TimeLimit` 常为 60 s，但官方规则 05–08 为 100 s、09–14 为 200 s；脚本超时已按 `max(报文, 官方)−5 s` 处理。
5. **车辆动力学（实测）**：`a ≈ (throttle−0.012)×186`、`a ≈ −27×brake`，阻力 `≈0.05·v`；油门死区 0.012；**起步必有 8–18 m/s² 冲击**（脉冲起步可降到 3–4，但非必然）；`brake≥0.25` 会抱死振荡；历史报文曾出现8.328 m/s，现已核实发生在位姿重置帧，不能作为受控巡航上限。
6. **转向（实测）**：`κ ≈ 0.25·steer`，无死区、左右对称、`steer>0→κ<0`；R_min 外推 3.6–4.0 m（未实测）。道路跟踪 `k_steer=9.0` 保留（A/B 改 4.0 会让 17 退化）。
7. **Pure Pursuit 几何**（已修）：`α = atan2(Ty−Py, Tx−Px) − yaw`，`κ=2sinα/‖T−P‖`（弦长），`steer=clip(−k·κ)`。早期用「路径切线航向差」是 05 切弯的根因。

---

## 4. 第一位 Agent（Agent 1）已完成

- 环境：`aic2026`（Python 3.11.18 + metacar 0.4.0），`environment.yml`/`requirements.txt`/`check_environment.py`/`ENVIRONMENT.md`。
- 通信联调：`test_connection.py`、`demo_visual_straight.py`，确认双通道协议与单位约定。
- 01 车辆直行：从 0 分迭代到 **官方 110 分 ×9 轮**，冻结 tag `v1-straight-110`；给出完整标定参数与 ALGORITHM_STRAIGHT.md。
- 02 车辆停止：**官方 110**（UI 人工确认）。
- 框架重构（`aic/` 十模块）、任务状态机、计分板、批量扫参工具。
- 16 上下坡驻车：**官方 200**（Player.log 自动解析，2 次确认）。
- 27 题全景首轮真实基线；08/13/14/15/21–24 未通过。

---

## 5. Agent 2 本轮新增完成

1. **计分板修复**：删除中文名重复键，统一 scene id 主键，27 行，分类计数 3 官方 / 18 遥测 / 6 失败 / 0 未测。
2. **转向标定（真机）**：`logs/calib_steer/*` + `CALIB_STEER.md`；`κ≈0.25·steer`，R 203/83.6/27.5/13.65/5.90 m；A/B 后保 `k_steer=9.0`。
3. **泊车执行层**：`aic/parking.py` + `ParkTask`（车位解析/阶段机/入位 P 控制/净空保护）。21 完成：位置 0.26 m、压线 0、无碰撞、**航向 26° 不达标**；22/23/24 需倒车。
4. **L1 连续道路定位与修复**：发现并修复 `build_path` 在 L1 追加 886 m 虚假路段；定位首次异常在 `s≈82.6 m / t=27.95 s`（`|e|` 单调增至 1.67 m、未按曲率降速），记录根因2=元素间跳变稀释曲率。
5. **四个并行模块（新增代码 + 单测，均为离线）**：
   - A `aic/vla.py`（22 测试）：帧预处理、指令正则解析、`VLATextOutput` 生成、违停/功能区结果解析、OCR 抽象（`StubOCR` 可跑，Tesseract 未装）。
   - B `aic/parking_plan.py`（9 测试）：两段圆弧闭式解、预对齐位姿、SAT 净距、平行泊车可行性 `m ≥ 4R_min sinφ`；21 预对齐 (-3.85,-0.12,0) 净距 0.75 m；22 在 R_min=4 下规格预对齐无解。
   - C `aic/overtake.py`（11 测试）：8 状态超车机 + 五次多项式变道 + 中止回收 + 目标丢失不加速。
   - D `aic/fleet.py`（7 测试）+ `tools/fleet_demo.py`：Dijkstra/A*、封路重规划、贪心分配、区域互斥、等待图死锁检测与让行、交付状态机（**明确标注离线模拟，非官方场景**）。
6. 工具：`tools/probe_scene.py`（场景数据探针）、`tools/calib_reverse.py`（R 档标定骨架）。

---

## 6. 本轮新增/修改文件清单

| 文件 | 作用 |
|---|---|
| `aic/parking.py` ※新增 | 泊车执行层：`SlotInfo`/`find_slot`/`car_clearance`/`dock_command`/`ParkPlanner` |
| `aic/parking_plan.py` ※新增 | 泊车几何规划：`VehicleFootprint`/`Slot`/`PathSegment`/`GeometricPlanner` |
| `aic/overtake.py` ※新增 | 超车决策：`LaneGraph`/`LeaderObservation`/`OvertakeMachine`/`lane_change_offset` |
| `aic/vla.py` ※新增 | 多模态离线链路 |
| `aic/fleet.py` ※新增 | 多车离线算法 |
| `aic/tasks.py` ※修改 | 新增 `ParkTask`（注册 21–24）；14/15 回到 TurnTask 兜底 |
| `aic/controller.py` ※修改 | `build_path` 仅当终点距路线末端 <20 m 时补点（修 L1 假路段） |
| `aic/params.py` ※修改 | `k_steer` 注释与实测依据；`gap_target=5.15` |
| `tests/test_vla.py`/`test_parking_plan.py`/`test_overtake.py`/`test_fleet.py` ※新增 | 49 项离线单测 |
| `tools/probe_scene.py`/`calib_steer.py`/`calib_reverse.py`/`fleet_demo.py` ※新增 | 工具 |
| `CALIB_STEER.md`/`DESIGN_PARKING.md`§8/`KNOWN_ISSUES.md`#13–16 ※更新 | 证据与结论 |

---

## 7. 当前已验证正常的功能

- `pytest tests -q` → **74 passed**（无网络、无需仿真器）。
- 真实仿真可稳定运行：01（110）、02（110）、16（200）、05、17、18、26、27、09、10、11、12 等 18 题遥测通过（`SCOREBOARD.csv`）。
- 01 最近回归 **110.0**（`a∈[−1.74,2.12]`、0 超限 0 压线）。
- 场景启动/连接/遥测落盘/相机快照/温和关窗/得分解析链路稳定。

---

## 8. 运行与测试命令

```powershell
conda activate aic2026; cd "F:\aic智能驾驶"

python -m pytest tests -q                                   # 74 passed
python aic_control.py --selftest                            # 兼容自检

python run_scene.py --scene straight --rounds 1             # 单场景（自动拉起）
python run_scene.py --scene <key> --rounds 3 --v-cruise 4.5 --a-lat 1.6 --smooth 1.5
python run_scene.py --scene <key> --no-launch               # 人工在客户端启动
python run_scene.py --board                                 # 计分板
python tools/probe_scene.py --scene <key> --secs 2          # 场景数据探针
python tools/calib_steer.py --v 2.0                         # 转向标定
python tools/calib_reverse.py --rounds 3                    # R 档倒车标定（未执行过）
python tools/sweep.py --scene <key> --grid k_k=0.6,1.0 --fixed a_lat=1.6
```
场景 key 与场景目录名一致（`straight/stop/follow/emergencystop/rightangleturn/uxingwan/lianxuzhuanwan/huanxingzhuanwan/xiansuxingshi/zadaoxingshi/cheliangbiandao/fulushirushichu/huandaoshirushichu/zuocechedaochaoche/fuzalukuangchaoche/shangxiapotingche/dingzilukoutongxing/shizilukoutongxing/wubaohuzuozhuan/youxingrenyouzhuan/chunzhichedaoboche/pingxingchedaoboche/yixingchedaoboche/xiepoboche/lvdengjinxing/chelianghuiru/cheliangqiechu` + `lianxu`…`lianxu5` + 4×`vla_*`）。

---

## 9. 仍然存在的问题与风险

| # | 问题 | 证据 | 影响 |
|---|---|---|---|
| R1 | 泊车 21 航向误差 26° 不达标 | `logs/runs/*chunzhiche*/frames.csv` 末段 | 21 不能算完整通过 |
| R2 | 22/23/24 需倒车入库，未实现；R_min=4 时规格预对齐无解，22 场景净空仅 7.95 m（按 4.814 m 邻车估） | `DESIGN_PARKING.md`§8 | 800 分缺口 |
| R3 | L1 元素间跳变导致曲率估计失真、未按曲率降速，跑到 82.6 m 后偏出 | `logs/runs/103319_lianxu_r1` | 连续道路模块不可用 |
| R4 | 超车状态机仅离线单测，未接入 14/15 | `aic/overtake.py` | 300 分缺口 |
| R5 | VLA 仅有离线链路，未用真实帧验证；OCR 依赖未安装 | `requirements_vla.txt` | 多模态模块未真机验证 |
| R6 | 多车协同**无官方场景**（35 项场景清单无 multi/transport），仅离线算法 | `KNOWN_ISSUES.md`#15 | 模块四无法真机 |
| R7 | 官方得分仅 420 分可自动取证；其余需 UI 人工确认 | `HUMAN_ACTIONS.md` | 成绩统计不全 |
| R8 | 08 环形 452.86 m / 100 s 时限余量 0.03 s | `KNOWN_ISSUES.md`#11/12 | 高风险 0 分 |
| R9 | SDK 位姿参考点是否为后轴中心未知 | 接口无说明 | 泊车几何中心假设 |
| R10 | 13 环岛压线 73 帧（参考路线非环岛中心线） | `logs/runs/*huandao*` | 扣分 |

---

## 10. 本轮尝试但失败的方案（不要重复）

| 方案 | 结果 |
|---|---|
| `k_steer=4.0`（实测增益）全局替换 | 17 丁字路口压线 0→21 帧 → 已回退 9.0 |
| 极低速改用脉冲蠕行入位 | 21 的 min_dist 0.23→0.80 m、a>5 11→73 → 已回退 |
| ACC(FollowTask) 兜底超车 14/15 | a>5 达 1244 帧、min_gap 4.41–4.69 m → 已回退 TurnTask |
| `StopTask` 兜底泊车 | 压线 200+ 帧、入位失败 → 已换 `ParkTask` |
| 08 用 `a_lat=1.9` 挤时间 | 时间不变（99.96 s）、压线 6→25 → 回退 1.6 |
| 全油门提速（v_cruise=12） | 08 场景 vmax 仍 4.99 m/s（该场景限速），L1 的8.33m/s报文来自重置瞬间 |

---

## 11. 尚未完成

- 倒车标定执行（`tools/calib_reverse.py` 已就绪未跑）→ 22/23/24、21 两段式摆正。
- `parking_plan` 接入 `ParkTask`（预对齐 + 倒车段跟踪）。
- 超车状态机接入 14/15 并真机验证。
- L1 元素边界修复 + 重跑；L2–L5 未探测。
- VLA 真机帧识别（需真实帧 + 期望结果）。
- 多车协同：仅离线。
- 18 道遥测通过场景的官方 UI 确认。

---

## 12. 需要继续优化/重构

- `aic/tasks.py` 已偏大（~600 行），可把 ParkTask/超车分支拆到独立模块。
- `build_path` 的补点策略需配合「元素跳变检测」（`|ΔP|>5 m` 分段），两者应统一在 `RoutePath` 层。
- `scene.py` 的 `else` 覆盖问题已修，但 `end_reason` 语义仍建议改为枚举。
- 计分板验收判据仍是通用阈值（压线/a_min/到达），需按题定制（泊车判航向、超车判真实超越、路口判信号灯…）。

---

## 13. 下一位 Agent 优先任务（按收益排序）

1. **跑 `tools/calib_reverse.py`**（约 1 分钟）→ 获得 R 档速度/转向/换挡延迟 → 决定 22 是否可行。
2. **接入泊车规划**：用 `parking_plan.pre_align_pose` 生成预对齐位姿，接入 `ParkTask` 的 ALIGN/INSERT，目标 21 航向 ≤5°、位置 ≤0.2 m；再用 `path_collision_free` 复核后试 22。
3. **L1 修复**：在 `RoutePath` 检测 `|ΔP|>5 m` 元素边界，分段跟踪 + 边界前后重置曲率窗口；重跑 `--scene lianxu --timeout 400`。
4. **超车接入**：按 `aic/overtake.py` 的 3 行伪代码在 14 分支接入 `OvertakeMachine` + `LaneGraph`，真机跑 14。
5. **VLA 真机**：跑 `vla_TextNavParking` 一帧存图（`logs/` 下已有快照机制），用 `aic/vla.py` 的 `read_frames` + `StubOCR(注入已知文本)` 验证解析链路，再评估离线 OCR 安装。
6. 全部改动后回归 01/02/16（420 分不得退化）。

---

## 14. 推荐实施顺序

`倒车标定 → 21 预对齐/倒车 → 21 复测 → 22 → 23/24 → L1 修复 → L1 复测 → 超车 14 → 15 → VLA 真机 → 连续 L2–L5 → 多车（待场景）`

---

## 15. 开发限制与注意事项

1. 只能使用官方合法接口字段；**禁止**修改仿真器/评分器、读取裁判真值、硬编码答案、利用评分漏洞。
2. 不得虚构成绩：官方分必须是 `Player.log` 的 `总分:` 或人工 UI 确认；遥测推算不得计入官方。
3. 仿真端口唯一：同一时间只允许一个 `SmartCar.exe`；每轮前 `taskkill /IM SmartCar.exe /F`，结束后 `_graceful_close`。
4. 保留基线：`v1-straight-110`、`1165e6b`、`08ad698` 不得破坏；公共模块改动后必须回归 01/02/16。
5. 不要关闭系统安全防护、不要修改其他项目、不要付费或上传本地数据。
6. 泊车/超车等核心算法变更需保留为**独立候选 + 审查材料**（`DESIGN_*.md`、`CALIB_STEER.md`），由参赛者最终审查。
7. 每次真实测试后更新 `PROGRESS.md` / `SCOREBOARD.csv` / `EXPERIMENT_LOG.jsonl` 并提交检查点。

---

## 16. Git 与远程

- 当前开发分支：`aerospaceboy`。以本地 `git log -1 --oneline` 为最新检查点。
- 本轮起点：`f756438`，并行会话已补本地检查点 `6ec8eaf` / `1ae7696`。
- 本轮前序提交：`4f1b7f7`（L1 路径修复）、`1f0077d`（L1 探测/极速修正/多车资源结论）
- 历史基线 tag：`v1-straight-110`
- 按参赛者要求，本轮以本地 Git 和留存证据交接，远程同步不作为依赖。

---

## 17. 给下一位 Agent 的接手说明

1. **先跑一次 `python -m pytest tests -q`（应 74 passed）**，确认环境完好。
2. **再跑一次 01 回归**：`python run_scene.py --scene straight --rounds 1`，期望官方 **110**（会写入 `logs/runs/`）。若不为 110，先排查再动其他模块。
3. 阅读顺序：本文件 → `SCOREBOARD.csv`（每题状态）→ `KNOWN_ISSUES.md`（#13–16 是本轮新结论）→ `CALIB_STEER.md` → `DESIGN_PARKING.md`§8 / `DESIGN_OVERTAKE.md`。
4. 不要重读历史报告（`PHASE*_REPORT.md`、`HANDOFF*.md`、`ALGORITHM_STRAIGHT.md` 仅作背景）；以代码和 `logs/runs` 证据为准。
5. 每完成一项：更新 `SCOREBOARD.csv`/`PROGRESS.md`/`EXPERIMENT_LOG.jsonl` → `git add -A && git commit`。
6. 官方得分人工确认清单在 `HUMAN_ACTIONS.md`，不要因为缺少 UI 分而停开发。

---

## 18. 追加：11:40 并行协作会话的新增（已随本提交入库）

在 Agent 2 完成交接文档后，工作区出现了另一并行会话提交的未提交改动，经 `pytest` 验证（**80 passed**）与导入检查（`aic.tasks/scene/report/overtake` 均可导入）后一并入库：

| 文件 | 作用 |
|---|---|
| `aic/overtake_task.py` ※新增 | 超车任务执行层：车道线型判据、目标跟踪、换道冲突检查（把 `overtake.py` 的决策接到 `VehicleController`） |
| `aic/parking_maneuver.py` ※新增 | 泊车机动执行层（预对齐/倒车段落执行候选） |
| `aic/continuous.py` ※新增 | 连续道路协调器候选（元素识别与行为切换） |
| `aic/tasks.py`/`aic/scene.py`/`aic/report.py` ※修改 | 与之配套的注册、记录与验收判据调整 |
| `logs/calib_reverse/`、`logs/vla/`、`logs/runs/114103_*` | 倒车标定、VLA 帧样本与一次真实运行证据 |

**状态**：单测 80 passed；这些模块尚未完成真机复测，属于「已实现、待真实仿真验证」，不要视为已通过。


## 19. 自主开发检查点

- R 档五个舵角各有一轮实测响应，原始数据见 `logs/calib_reverse/steer_*/`。R 油门沿车头反向加速，0.10 制动减速，直倒末速 1.14 m/s，运动出现延迟 0.067–0.501 s，制动段 0.267–0.367 s，满舵半径 3.61 m。后续准备补独立单轮实测档位反馈。
- `114103_chunzhichedaoboche_r1` 执行三段预对齐泊车，51.05 s 净空保护停车。末段前航向残差约 45°，最终距目标 3.44 m。新版候选校验换段位姿，待再次实跑。
- `114301_zuocechedaochaoche_r1` 已识别同向左车道、虚线和目标车，并在 14.988 s 进入 CHANGE_LANE。未完整占左道、超越或返回，按未完成记录。
- `vla_TextNavParking` 前两轮官方分 0，四路真实图像已采集。第三轮真实图像 OCR 解析后成功写入 200 帧 SDK 输出，官方仍为 0 分。该轮保持驻车，导航未验证。证据 `logs/vla/20261205_114456_894768_vla_TextNavParking/summary.json`。
- L1 新候选读取道路和后继关系以验证路径连接，累计 SDK 子场景时间。首轮 75 s 行驶 272.872 m，2/5 元素有完成证据。82.66 m 处横偏 0.125 m、车速 3.671 m/s，193 m 后仍稳定。250 s 长测到1008.173 m，908.002 m 横偏0.057 m，3/5元素有完成证据，仍未有官方分。
- 官方基础分保留 420。08 历史的约 100 s 两轮仍距终点逾 100 m，取消遥测通过标签。真实候选与官方得分各自留档。
- 新增 R 档反馈轮次已完成（反馈 0.033 s，运动 0.500 s），复核 21 第二轮预对齐姿态和 14/15 原始障碍消息后，训练候选在试验后轴代理与逐帧轨迹关联。正式确认分仍为 420。
- 21 后轴跟踪候选两次实际入位。0.015 m / 0.05° 的最佳姿态带有正车身边距，停稳4.345 s，SDK流结束，无官方分；中线重叠未消除。22、23、24均已真实试跑且未完成。已准备提早检查障碍物和斜坡小幅补偿。
- 公共会话本轮回归 01/16 分别重新确认 110/200。02 已停稳（终点最近0.03 m），本轮无评分行；保留历史 UI 110。证据键 TASK_QUEUE.json 的 runtime_regression。
- 超车V3：14 完成全车入左道及超越，终点断面前未完成安全回道；15 实际左道冲突触发中止，未超越。新防护禁止未回道时继续外推。VLA第四轮203帧上报、官方0，SDK发布8栋建筑及1个车位，路线、道路和子场景终点均为空。
- 21用行车制动延迟挂P的对照轮未积累有效驻车，已回退保留后轴最佳候选。14新防护实测在s77.49停住。15停后准备实测启用一次，原道预测冲突时取消，保留安全阈值。
- L2–L5入口实际启动。L2默认脉冲20s仅0.045m，连续0.0165油门28s达到111.15m，6帧加速度超限。复现候选：python run_scene.py --scene lianxu2 --v-cruise 4.5 --a-lat 1.5 --launch-mode plain --launch-throttle 0.0165 --timeout 28 --no-record。L3/4/5短测分别18.61/31.33/22.54m。
- 22/23 提前规划和制动对照轮在正净空0.174/0.097m停车。24 补偿实跑到90s仍卡在前进末段，已回退坡道补偿。15 停后准备实验用 --task overtake-retry-15 显式启用。
- L1 4.5m/s全程对照：第4元素累计78.401–278.424s，s1144.772m后出现约533.142m位姿跳回，集中故障停车，仍为3/5项。原8.328m/s出现在旧档案用时清零和174.59m位姿跳变同一帧，属于平台重置后的速度观测。
- L1 最佳候选4.8m/s。第4元素190.946s到达检查点，5个元素均接入，前4个检查点有完成证据，最后停车全车入位（0.047m、0.01°、车身边距0.158m），SDK在停稳4.046s时结束。官方分未确认。复现：python run_scene.py --scene lianxu --v-cruise 4.8 --a-lat 1.5 --timeout 390 --tag continuous-element-time-budget --no-record。证据：logs/runs/122849_lianxu_r1/summary.json。


## 20. 真实结算与全赛项验收

- 21 轮次 130836 收到 SDK 平台结束，无本地 break；3.981s 本地保持，进程等8s后温和退出，前后均无得分。首次重叠 road4/lane9 左侧 MIDDLE_LINE，实图为道路双黄实线。
- L1 轮次 131007 用 `python run_scene.py --scene lianxu --v-cruise 4.8 --a-lat 1.5 --timeout 390 --tag sdk-finish-evidence-l1 --no-record` 通过前四个检查点。末项车身边距 0.149 m、位置误差 0.061 m、航向误差 0.15°，停稳 4.320 s 后平台结束，温和退出前后均无得分。逐元素时间及边界证据在 `logs/runs/131007_lianxu_r1/summary.json`。
- 21 轮次 131834 使用同候选和 `--settlement-wait 35`，平台结束后持续读取 `Player.log`，无得分。桌面客户端只显示训练列表，未见对应轮次的成绩弹窗。
- 三项 VLA 均已实测。文字导航轮次 131728 真图识别后向 SDK 写入333帧，仍为驻车探针；停车区轮次130641采集20帧，车贴不可辨；功能区轮次131646前移0.716 m，54帧，规则识别仍有错字，保护停车。三项日志均为0分。文字导航使用隔离 OCR 环境运行 `python tools/run_vla.py --scene vla_TextNavParking --secs 24 --max-images 24`，功能区复现加 `--capture-only --approach-board 4 --secs 24 --max-images 54`。
- 22 轮次 132039 用 `python run_scene.py --scene pingxingchedaoboche --task park-audit --v-cruise 3 --timeout 80 --tag safe-geometry-22 --no-record` 完成 D/R 两段入位，误差 0.088 m / 0.01°，车身边距 0.099 m，最小障碍净空 0.252 m。停稳 4.345 s 时平台结束，未获取分数，观测到中线和侧线重叠。
- 14 轮次132201提前到6.048秒进入间隙评估。首个有实测速度的整套动作估计需127.35m，可用55.48m，候选保持原车道，未超越或通过任务。复现 `python run_scene.py --scene zuocechedaochaoche --v-cruise 6 --timeout 45 --tag overtake-full-window-14 --no-record`。
- VLA 文本格式候选用 `tools/run_vla.py --structured-phrases` 显式启用。实际归档离线重放补齐时间前缀、停车及限速。`python tools/vla_target_audit.py <运行目录>` 检查观察到的目标语义及公开建筑包络。131728楼门任务唯一匹配B栋，车到建筑中心的示意直线穿过D栋，尚未定位单元门或验证通行路线。
- L2 完整长度轮次132311运行402.979s至1,544.752m，SDK推进前6/7个检查点，未重开，最后平行泊车碰撞模型预估0.04m净空，安全拒绝。复现用 `python run_scene.py --scene lianxu2 --v-cruise 4.5 --a-lat 1.5 --launch-mode plain --launch-throttle 0.0165 --timeout 435 --tag continuous-l2-evidence --no-record`。
- 23 轮次133019重复同步搜索未找到轨迹，记录约0.4s墙钟停顿、其间多帧制动反馈为0及负轮廓净空。该试验无分数。后续只在车辆停稳并反馈确认后搜索。
- 15 轮次133112区分两辆共用SDK ID的车辆，实际观测左道冲突并原车道等待。左道转清后，候选仍受整套动作时间预算限制，未变道。复现 `python run_scene.py --scene fuzalukuangchaoche --v-cruise 6 --timeout 60 --tag overtake-full-window-15 --no-record`。
- 停车区远景新增有边界的取景候选 `tools/run_vla.py --scene vla_IllegalParkingDetection --capture-only --approach-parking 4 --secs 24 --max-images 54`，保持同样的近地遮挡和加速度保护。
- 23 新候选用 `python run_scene.py --scene yixingchedaoboche --task park-stationary-audit --v-cruise 3 --timeout 85 --no-record`，制动和P档反馈后只做一次现有弧族筛选。
- 24 轮次133243找到两段路径，D段抵达换向点误差约0.03m，后续 D/P 请求反复切换，未进入R段。坡道候选改为P档反馈且连续停稳后才换段，待同参数复测 `python run_scene.py --scene xiepoboche --task park-slope-probe --v-cruise 3 --timeout 90 --no-record`。
- L3 完整预算轮次133445通过前两检查点，第三元素在200秒SDK自动重开。最后可信进度1257.627m，距离该检查点161.62m，位姿跳变480.195m后候选安全停。复现 `python run_scene.py --scene lianxu3 --v-cruise 4.5 --a-lat 1.5 --timeout 690 --tag continuous-l3-evidence --no-record`。
- VLA 轮次134124用隔离 OCR 环境运行 `python tools/run_vla.py --scene vla_TextNavParking --structured-phrases --secs 112 --max-images 24`，真实写入1665帧，动作含停车与30km/h。日志解析0分，结束请求随后四次返回HTTP 400，成绩保存待核对。
- 21轮次134340实际绑定SDK车道链14/32→13/29→12/26→11/23，无压线。起步满舵仅移动约0.07m，后续启用同一候选 `--task park-marking-audit --v-cruise 3.2` 核查起步后再转向。
- 23 轮次134527确认制动反馈、停稳及P挡后单次扫掠33个候选，停车距目标19.686m、邻车净空13.244m，未找到合格弧。实际0.10制动约1.47m停车，后续按实测调整预对齐停车时机，保留障碍应急包络。
- 24 轮次134613验证坡顶P挡锁存后成功进入R段。最小障碍净空0.842m，R档末段确认实际油门0.018、制动0、近零速，仍距目标3.443m、航向误差41.71°。后续复核倒车驱动力与实际车身轨迹。
- 当前公共会话真实回归：01轮次134815日志110分，02轮次134901最终0m/s且离检查点0.036m，SDK结束但无分数，16轮次134945日志200分。历史420分保留，当前取得310分回归证据。
- 两类VLA近拍完成真实复测。停车区135046在6.570m/s²的速度差分触发保护，54幅。功能区135127前移1.618m，规则牌像素约144×60，速度差分5.161m/s²触发保护，54幅；真实OCR仍有错字，未上报违规，两项 `Player.log` 均0分。
- L4轮次135214按4,718.488m完整路线预算启动，第一检查点确认；第二元素连续转弯在200秒回退，最后可信s909.705m，距检查点140.311m，位姿跳回659.391m后停车。复现 `python run_scene.py --scene lianxu4 --v-cruise 4.5 --a-lat 1.5 --timeout 1250 --tag continuous-l4-evidence --no-record`。
- 08 轮次135629用 `python run_scene.py --scene huanxingzhuanwan --v-cruise 5.1 --a-lat 1.8 --smooth 2.0 --turn-lookahead 8 --timeout 100 --tag ring-lookahead-8 --no-record`，100秒沿原路线推进392.909m，剩59.947m，平均约3.930m/s，峰5.087m/s。完整路线需要4.529m/s平均，未取得分数。
- 17/18/19/20/25用既有入口逐项真实取证，运行编号135834、135917、140012、140117、140212。17/18/20有位置到达证据，19/25未到达。18实测有绿灯停止线接触帧，25实测有红灯停止线接触帧且未见0–3m红灯停稳，全组无官方新增分。
- L5轮次140309按7,226.977m完整预算启动。第一元素在200秒自动重开，最后可信s756.056m，距检查点55.449m，无官方分。复现用 `python run_scene.py --scene lianxu5 --v-cruise 4.5 --a-lat 1.5 --timeout 1900 --tag continuous-l5-evidence --no-record`。
- 21轮次140804沿合法车道到达预对齐并找到合格弧族。同步搜弧后积压造成制动反馈延迟，实际轨迹偏离并保护停车。全车未触碰已确认双黄中线，观测到远离车位入口的86帧侧线重叠。
- 23轮次140933先停在距车位15.757m，再用0.219秒搜索获得经查D/R/R路径。车身障碍净空9.317m。路径未执行，旧换挡超时在约33ms墙钟内将25帧积压误算为0.8秒响应等待。
- L5 轮次141024在起步无有效进展后实报P挡。37.022秒只发送一次公开跳关接口请求，37.055秒SDK确认进入第2元素并报告新检查点，主车坐标原地不变。诊断驻车退出，确认跳关规则效果为第1元素0分且无时间附加分。复现命令在本轮 `summary.json` 对照输入所对应的 `TASK_QUEUE.json`，含 `--continuous-recovery-probe skip`。
- 21 轮次141446用 `--task park-marking-stationary --v-cruise 3.2`，全程未观测到中线或侧线重叠，保守障碍包络在距位约15m开始制动，确认P后仍距13.387m，单次搜弧无解。低速对照保留同一安全阈值，使用 `--v-cruise 2.0`。
- 23 轮次141536双时钟修正后已确认D挡并执行D段，最小障碍净空0.276m，最终距目标6.035m。前进末段在距换向点约2.45m处停滞，出现246帧SDK侧线重叠；图像显示路缘。尚未进入倒车或取得分数。
- L5轮次141735用 `python run_scene.py --scene lianxu5 --v-cruise 4.8 --a-lat 1.5 --launch-mode plain --launch-throttle 0.0165 --timeout 1900 --tag continuous-l5-48-plain --no-record`。原首元素在185.189秒通过检查点，推进共4/14检查点、可信s2007.246m。第5环形转弯200秒重开，距检查点139.005m，无得分。
- 21 `--task park-marking-stationary --v-cruise 2.0` 的142752及143041两轮都合法接近、P挡静止且无标线重叠，实际距离8.784/8.775m。扫掠拒绝记录0.177/0.168m，低于0.180m现有余量。保留前者定点参数，归档两个完整真测。
- 24 轮次143329确认坡顶换向再次成功。R档0.021油门实际下发约1.014s，车身只移动0.052m，随后重新停滞，因收益不足撤回脉冲候选。轨迹归档记录实验版本。保留坡顶P档反馈和R档切换修正。
- 本轮从 `91e32da` 起保存的真实证据见 `TASK_QUEUE.json`、`SCOREBOARD.csv` 和各轮 `summary.json`。历史官方确认420分，增量0，01/16回归重证310分，02当前回归无得分行。当前候选127项测试通过，仿真端口已释放。待人工或赛方核查的事项见 `HUMAN_ACTIONS.md`。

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

## 21. 992e04a 后的训练冲刺（aerospaceboy）

本地标签 training-baseline-992e04a 指向冻结版；23 条确认记录来自 16 个代码提交。Git 原始文件哈希及逐轮源码指纹入口见 logs/training-baseline-992e04a.json。泛化报告 docs/GENERALIZATION_992e04a.md 可用 python tools/training_sensitivity.py 重算；模块来源及正式参赛边界见 docs/MODULE_PROVENANCE.md。最新提交执行 git log -1 --oneline。

L2 165245 前六项检查点切换，末项泊车拒绝、P挡后在总仿真 t=370.343 s 发一次公开 skip_level；收到 Code5，未另收跳关回执。主窗结束图显示训练 520，递交参赛者核图。源码按轮次 summary 指纹。复跑 python run_scene.py --scene lianxu2 --task continuous-l2-park-audit --continuous-recovery-probe terminal-skip --v-cruise 4.5 --a-lat 1.5 --launch-mode plain --launch-throttle 0.0165 --timeout 465 --settlement-wait 25 --no-record。

VLA文本02 165059 双帧一致单次写入。新空位距90.44m，沿直线的车身扫掠与建筑相交，未驶入。停车区170143平滑起步位移0.431m，差分加速度7.035m/s²触发保护，无可核验ID，未上报。两轮日志0分，无训练正分。

25 170239 全帧记录证实出口容纳区有实车占用140帧，最长近线停稳60.817s，未确认本车灯相位。23 171030 原地121帧只见与检查点同中心的一个车位，未公布停止线。复算原护栏下全部终姿边界见 logs/sdk-archive-gates-review.json。L4启动170442/170621两次都在SDK接入前出现HTTP 400，原图各在该轮 launch_error.jpg。

171123 L3启动在SDK握手前400。官方元动力训练列表中 L3/L4 同时显示“更新场景”，L1/L2/L5 显示“启动场景”，原图 logs/continuous-training-update-ui.jpg。L2及L5取得过本轮握手。更新记录与错误同时存在，具体因果待通过官方更新后复测。

统一训练源码已封存于 93115bd。170729直行、170824停车、170913坡道的启动代码逐文件相同，复核命令 python tools/review_unified_training.py --revision 93115bd 170729_straight_r1 170824_stop_r1 170913_shangxiapotingche_r1。01/16日志110/200，02结束图110待核；均是原已得分项目。

参赛者已核图确认 L2 165245 训练 520。基础 3100，连续两项 1140，历史逐场累计 4240，本轮增加 520。第7项未泊入，不计完成。

L5 171218 实过4个检查点，第5环形超时后跳一次，首个第6元素报文仍为旧位姿和旧轨迹，0.033s后重定位，约0.338s时轨迹相符。制动P位稳定，第5项超时自动重开1次、主动retry 0次；第6绿灯禁行未完成，训练分缺失。L3/L4已获授权并经官方客户端更新，各8个文件变化，原件备份在本机。

更新后L3 172342重新成功握手；前2/8检查点，第3超时后单次跳至第4。首报仍为旧位姿，0.034s后重定位，P位稳定，第3项超时自动重开1次、主动retry 0次，无分。VLA 173024 在同一文本02场景和同一8栋建筑几何中，牌面改为B栋一单元。真实单发，双帧稳定地错读“并目”，日志0。新生命周期的跨名/迟到隔离仅已离线验证。

统一源码 93115bd 的六场已核对到相同逐文件哈希。01和16日志110/200。02 170824、21 173114、22 173245、24 173655结束原图110/200/200/200已留档待核。三次泊车末姿全车余量0.130/0.008/0.080m，局部保持4.084/4.118/3.577s，沿程复算中线与侧线各0帧重叠。22重复取得小于1cm的入位余量。

L4 173907 更新后正常握手，公开路网与155119逐字节一致；前1/12，第2连续转弯199.981s距检查点98.850m时重置。跳一次，先到第3元素名后到新位姿，再见本地推荐轨迹；未重试、无训练分。

参赛者已核对并确认02 170824为110、21 173114为200、22 173245为200、24 173655为200。合并01 170729日志110和16 170913日志200，六个独立场景相同驾驶源码已复现1020训练分。四张回执与原图SHA-256已入库，重复不增加历史总分4240。

L1 153130 原轨迹末段20m全车复算命中中线386帧。将21 173114已有实测末段仅作刚体几何对照，分别对齐公开检查点和实测末姿后，在L1原始路网上两种摆放均无中/侧线重叠，两类线最差连续下界为0.103m/0.383m。L1末姿距其公开检查点0.366m，而泊车位姿验收记录为0.022m；检查点不能代替车位几何。没有可验证的L1邻车同帧扫掠或可执行接管，不能把21固定轨迹下发。

L3 174404 第1/2/5/6项有检查点证据（4/8）；3/4/7跳关后观测到下一项，第8实际泊车尝试安全拒绝后发末项跳关，收到Code5；参赛者确认整场训练440。历史逐场训练合计4680（基础3100、连续1580），相对992e04a增加960。

175445 原生牌框OCR在新措辞G栋训练02实测，双图合格一次写入，四字段及原图已存。SDK时钟19.930s，墙钟20.031s，保持P，未到100s任务期限，无Code5或平台保存确认，日志0。整帧和裁框均误读“最迟”为“最退”。

两项新增训练成绩已补核源码与UI回执。L2 165245启动HEAD为992e04a，30文件实测指纹330bf732c9ae，当前冲刺提交序列中未找到整组完全相同的源码，不能将520归为干净992e04a的复现。L3 174404启动HEAD为6b7c574，33文件指纹ee2fe85a0e4a，吻合已提交源码。

L5 175536 第5项自动超时后主动跳一次，重验路线再驶至第6停止线，车头线前1.599m，停25.133s。进向96未匹配，出口实际被车占据；未越线、未跳第6、无分。功能区180705四路48幅P挡同位姿原图，前灯反馈关/开/关配对成功，零名单上报，日志0。

功能区180705相机灯反馈确认，严格相同位姿四路图关/开/关为3/4/4组。牌面文字开灯与后关灰度中值相同；车贴色块12×2像素，仍无可核验编号。L5动态复算入口 logs/l5-junction-live-evidence-175536.json。

L2 180746 前六检查点；本轮由正常预对齐窗口触发制动，未复现165245远处遇障早停。P确认后1.209s持续观测，距目标16.913m，新鲜车位唯一、邻车2辆（同SDK ID，轮廓不同）；一次搜索33次扫掠未得到可执行轨迹，记录的首次拒绝为第2段0.175m<0.180m。未跳关，无新训练分。

L2 165245 的30个启动文件中，29个 aic 模块已逐字节恢复并对照真实运行的 SHA-256 全数匹配，压缩档 logs/training-source-165245.zip。未找回该轮 run_scene.py 的完全相同字节，不能声称整套CLI已复现。

L2 180746、153759的整车停在16→15道路接缝，道路16缺已发布外侧边线。以L2实际车道另做4.5m超位姿态静态复算，22原适配器的32条轨迹均未通过硬标线；见 logs/l2-parallel-adapter-three-run-replay.json。

最终统一训练候选5ec458a全部六轮收到SDK平台结束事件并温和关闭。01/16日志110/200；参赛者确认02/21/22/24新图分别110/200/200/200。六场独立合计1020分。35个运行源码和逐场参数核验通过；启动环境、仅用于归档的目录重定向见 logs/sprint-final-5ec458a-launch.json。三轮泊车末姿边距0.131/0.010/0.075m，局部记录保持4.053/4.283/3.725s。全量172项测试通过。历史逐场累计4680，最终统一候选只确认上述六场小计。

## 22. afc04bd 后的验证检查点

分支 `aerospaceboy`。冻结标签 `training-evidence-afc04bd`、`training-unified-5ec458a`。本节检查点使用 `training-offline-afc04bd-review`，后续更新用 `git log -1 --oneline` 核对。

25场历史训练原证已复核。逐场累计4680，统一5ec458a六场得分1020，本轮新增确认分和稳定验收均为0。17运行184617到点后SDK主动结束、温和退出，缺训练总分和结束图。第一次SIDE_LINE车身重叠在道路9车道18，与历史161137发生在相同线段，两轮首次重叠位置相隔约0.023m。18运行184429在握手前显示HTTP 400。参赛者选择继续离线，17和18的缺证均保留。

复现入口为 `logs/unified-training-5ec458a-roster25.json`。25个历史轮次的运行源码由 `logs/historical-sources-afc04bd.zip` 和 `logs/historical-source-supplement.zip` 共同保存。按主清单每轮的路径→SHA映射从两份ZIP取同名成员。共694条文件引用、79个不同字节流，全部与原运行摘要一致。L2另有路径完整的 `logs/training-source-165245-complete.zip`。环境清单覆盖当前安装的37个训练包、两套解释器和三份OCR权重。历史运行的场景二进制版本无法用今天的安装包倒推。官方日志、UI原件、回执、原始遥测与启动记录另封存在 `logs/score-originals-afc04bd-extension.zip`。

离线检查使用 aic2026 环境，在项目根目录运行 `python tools/recover_l2_training_source.py --verify`、`python tools/review_unified_training_roster.py --output logs/unified-training-5ec458a-roster25.json` 和 `python -m pytest tests -q`。176项测试通过。连续道路回放及动作输入格式见 `tools/review_continuous_dispatch.py --help`；VLA输入/错误因果见 `logs/vla-task-causality-and-interface-audit.json`。23/L2约束和三次成功泊车的实际跟踪误差分别见 `logs/parking-reserves-afc04bd.json`、`logs/parking-tracking-afc04bd.json`。参赛者暂无独立调度、导航巡检和进向灯关联实现。

25个历史轮次的原始启动参数已按标签、运行目录和实际用时对应到原stdout，见 `logs/historical-launch-recovery.json`。在独立临时目录以原始源码验证时，25/25可编译、显示CLI帮助并解析各自真实参数。复核命令为 `python tools/validate_training_archives.py --output logs/historical-cli-offline-check.json`；程序在解析处退出。原始进程的未记录环境变量和历史场景包字节仍有缺口。

精细化06从4e1056e启动，统一驾驶源码5ec458a。基线193027及三轮同配置110/110/100/110，轮次193217/193333/193457为复测。另两次连续小油门均100。基础历史最高合计3110，06同配置未通过连续复测满分验收。原证及命令见logs/basic-precision.json，下一场07。

07三轮193852/194026/194159训练均确认100并到点。仅对照弯速参数1.8/1.65/2.0，耗时56.965/59.260/54.360s。未改全局，保留基线。

11基线194324和降低巡航请求的194409各确认100。两轮均到点，最大参考线横偏0.098m；实测超限7/5帧。保留历史最佳，转16。

16 坡道驻车 194512 基线由 Player.log 确认210，194623/194727/194955三次复测均200。195107隔离降低末段参数后200，未采用。历史基础3120/4070，含连续道路逐场历史合计4700。

17 两轮人工核对200。基线195225侧线26帧，对照195328见 logs/basic-precision.json。TurnTask 边界标注滞后于实际纵向指令，独立复核见 logs/precision-turn-boundary.json。

19 运行195438官方SDK未接入，105s未收静态数据，无驾驶帧和成绩，已温和关闭。启动异常与已评分实验分开登记。176项现有单测通过。

13 运行195730与参赛者行驶截图已归档。大幅反向83次、近满舵942帧、整车压侧线245帧；正在比较单独降低转向增益的真实轮次。

13 单场景参数 --k-steer 4.5 --a-lat 1.5。195730/200026由参赛者确认80/100，本题提高20，历史基础3140/4070，累计4720。反向83→2、侧线245→0、P95横偏0.785→0.212m，未判稳定。

13 对照200348保持转向增益4.5，弯速参数1.8。正常SDK结束，侧线0，加速度超限3帧；结束图只有“正在获取成绩”，不登记分数。保留已确认100的200026。

21 200643/200908入位边距0.129/0.130m，航向误差0.31/0.21°，侧线均无交叠。B全程加速度超限55→63帧，保留原车速。A无可核成绩，B训练结束图留待人工核图。

离线续接：证据基点231e747，已保留后续诊断82f980b。13训练100候选标签 training-13-100-200026，完整核查与单变量对照见 EXPERIMENT_LOG.md 最后一节。24运行201306本地预对齐失败、无可核成绩，进程已退出。等待用户明确恢复桌面与真实仿真。

13 训练续跑203252/203546分别比较14m和12m纵向预瞄。同一驾驶源码5ec458a，横向增益4.5、弯速参数1.5。原始200026七个前后2s窗口已导出。历史SDK时间只到毫秒，缺PID及逆模型；新跑同指纹采集未舍入SDK时间、PID和指令。两轮均到点、无本地标线交叠、大幅反向各2次；超限8→2、峰值7.08→5.16m/s²、油刹切换115→61、用时128.792→124.133s。12m的42m进场车速0.912→3.115，出环411–416m近满舵5→11帧，按条件保留14m。两张训练UI显示100，参赛者回执单独登记。已观察到14m在出环11次交替，其中6次恢复油门的逆模型正净需求为0.054–0.102m/s²；有清晰低速油刹切换方向。平台满分未达，核心滞环设计及不影响安全保护的验证转交参赛队。证据见 logs/precision-13-longitudinal。

06 在203924的66m窗口保存加速度超上限画面，日志时钟与采集工作站在同一秒。沿程65.762m收到+5.43m/s²，之后才发出0.02制动，实际制动反馈下一帧出现。204056只调a_lat 1.8→1.6，两取证点无警告，结算图110；204221、204342、204504复测均显示100，故保留原候选。204342在65.692m有+5.93，204221异常另见83.493m。训练UI分待独立回执。见 logs/precision-06-16-longitudinal。

参赛者核对确认13运行203252/203546各100，06运行203924/204056/204221/204342/204504为100/110/100/100/100。14m候选和06原参数保留。16运行204628的原Player.log确认200。交接前0.172s有+5.145，加速度峰值后才下发0.02制动。交接实际PID输入0.642m/s，UI遥测输出目标字段0，由状态机切换产生。车辆交接速度1.240，制动下一帧由0.0285变为0.08，并在后续一帧收到对应反馈；随后最低−6.18m/s²。P挡反馈延迟0.335s，之后最大位移13mm，最后实际制动1.0。详见 logs/precision-06-16-longitudinal；保留驻车保护，独立无扰切换候选待参赛队提供。基础历史确认3140，含连续道路历史4720，均为训练。

后续逐题对照：07运行204806加长预瞄至16m，新增侧线重叠34帧、UI显示80，退回既有100配置。11运行204951仅改起步为连续0.013，峰值14.53降至9.42但超限帧7增至11，UI显示100，保留脉冲配置。新UI总分待核。

后续三轮人工核分07运行204806为80，11运行204951为100，17运行205050为200。17的2.4m/s配置路口让行证据仍待补齐；整车侧线重叠由8降至0，路径横偏0.684m。保留为单场景试验候选，需复测。

19运行205203在其他训练场景正常结算后重启，本题仍停在SDK等待接入。无公开静态数据、车辆帧和总分，已温和关闭并释放本轮监听端口。历史200分留存。

用户按实体Esc结束本轮桌面操作。21运行205313收到正常平台结束后，场景正常温和退出。整车入位边距0.131m、航偏0.24°、最小障碍净距0.213m、侧线重叠0、保持4.146s；缺结算图与总分，仍保留已确认200的历史候选。恢复需用户明确授权，续跑24、22。

纵向专项从fc8efaf离线核查13、16、06，复算和命令检查见 docs/LONGITUDINAL_VALIDATION.md。待参赛队提供独立候选，并等用户明确授权仿真。现有训练分和驾驶程序保持现状。后续评分取证顺序21、24、22，再07、11、17、19。

25 运行210959在车头距线约1.599m处停稳，保持55.293s，SDK无平台结束，成绩留空。本轮新增两种进场公开原生视角（6.633m、2.600m）与38张阶段图像。2240帧未见本车进向道路0的灯态；独立复算观察到157帧CAR出口占用。停车保护验证有效，完整通行需参赛队提供合法进向灯绑定与路口安全验证。

23 专项公开几何复算81972b0，确认车位约0.452m²跨道路侧线，末端补点航向偏差3.59°。需判明可通行范围及队员可达轨迹；保留既有实测，停止重复扫掠。

14 超车离线复算提交a10f5a6。当前实测目标与自车速度条件下，不预留回道距离也达不到原领先安全约束；未强行放行。

15 超车在同ID不同轨迹的真实冲突窗口中安全等待。左道重新清空后连乐观的超越及稳定时间都不够；需要独立核心行为候选。

08 运行211208采用4.5转向增益，100s沿全路进度412.685m，同比历史+19.776m，大幅转向反向88→0，整车标线重叠0。本轮未到点，结算图0，待核。剩余40.171m，曲率减速区是主要观测时间损失。

L4 合法调度核验a5b8c43。跳关首个ACK仍离新起点704.876m，下一帧才重定位至0.270m。第3项入口已停稳，环岛全程条件不足暂缓。

L5 合法调度核验a5b8c43。第5项重新开始前余130.183m且有硬线重叠，末段候选停车安全、仍不能进入路口。避免重复旧失效用例。

VLA文本运行20261205_211558_286904_vla_TextNavParking在真实100s处跨同名时钟重置，写入锁保留，SDK只写1次。Player.log为0，无400；车辆驻车，导航停车未执行。首次确认真实重置下不重复写入，不能据此推出平台已保存指令。

08 运行211929只将4.5增益候选曲率平滑窗口从2m改为4m，使用完整452.856m路线，99.217s平台结束，整车标线重叠0，结算原图显示100。Player.log缺总分，人工确认待办，历史已确认训练分未变。保留同配置与原始图哈希，继续串行复测。

08 运行212201复现完整结束，99.186s，整车线0，训练结算图显示110待确认。本地差分6帧加速度超限，记录依证据分开。已启动满分画面后的同配置连续复测。

08 运行212430同配置99.203s到点，训练界面回落至100。截止本轮还没有连续满分。

08 同配置repeat3运行212647，平台正常结束99.195s，整车标线0，原图110待确认。

08 同配置repeat4运行212904，平台正常结束99.203s，整车标线0，原图100待确认。

25 追加运行213132验证修正后的三处取景带。三处均取得原生全帧，车头线前1.594m停稳，SDK仍缺进向灯匹配，按保护停车且无结算。继续开发的入口见 TASK_QUEUE.json。

无人值守第一轮已处理25、23、14、15、08、L4、L5及VLA。08候选五轮SDK到点且整车标线0，结算图100/110/100/110/100待参赛者核对，实车余量0.783–0.814s，离线尺度与速度敏感性见logs/ring08-generalization-offline.json。确认历史总分仍为基础3140、累计4720。本轮最后SDK端口与仿真进程已释放。

## 零分场景第二轮检查点（2026-12-06）

分支 `aerospaceboy`，起点 `ada1aa1`，工具与证据提交 `21195dd`。183 项单测通过。本轮只复核历史真实运行，新增训练确认分 0。基础历史 3140，连续道路历史 1580，累计 4720。仿真进程未运行，待办与启动条件见 `TASK_QUEUE.json` 的 `zero_score_sprint_round2`。08 五张原图逐一通过原存档 SHA256 核对，保留训练源码 `5ec458a` 及原参数，五轮分数待参赛者确认。

- L4/L5 对齐跳关 ACK、前一帧控制、重定位、反馈停稳和新路线。历史 173907、171218、175536 的 ACK 后 33–34 ms 重定位，仍反馈 P 挡，车速 8.186–8.196 m/s，约 0.54 s 后首次观测到停稳样本，重定位后到该样本又移动 1.870–1.886 m。L5 175536 首次非驻车或带动力指令在 521.775s，晚于 521.742s 的新路线驻车证据。能核对已记录的发出指令，平台是否清除内部缓冲仍待确认。L4 待队员环岛走廊及冲突判断，L5 待本车灯、交叉冲突及出口证据。
- 25 对运行 213132 的 424/490/559 三张原生帧手工标记可见灯杆底部。公开 `road_id=1` 是各帧唯一横向落在画幅内的坐标，可见底部最小残差 15.16–17.75 px。该投影依赖公开相机模型且不包含灯头朝向，保持停车保护。参赛队需用合法几何、灯头朝向和同帧相位建立进向绑定。
- 23 运行 141536 的历史第一段规划在段内 6.268 m 首次采样与 SDK 侧线重叠，规划车身中心 (-9.207, 7.559)，实车首个重叠中心 (-9.216, 7.520)。当处远离车位入口，旧规划整车侧线重叠成立。保留线路及物理障碍余量，待新独立轨迹并审核车位内 SDK 侧线语义。附录 §2.23 要求停稳 5 秒并规定压线扣分，SDK 线宽和入口语义仍待确认。[赛题官网](https://www.aicomp.cn/tracks/6181.html)
- 14 的 15 m 在 `fe81c73` 引入，代码以车身中心站距判断，公开两车长度换算的同轴净领先约 10.593 m。进向变道阶段已计入相对位移，两净空约束取最大值。使用 152732 可见的目标车运动并令自车瞬时达到实测峰速，省去回道距离仍仅可达到约 0.493 m 车身净领先，低于当前 1.50 m 冲突保护余量。15 在 152833 左道最后解除冲突后仅剩 5.310 s，乐观估计仅追越与稳定确认就需 5.591 s，仍需回道。两个证据均依赖各自归档工况。
- VLA 运行 211558 的现有 OCR 单写一次。利用原图和公开车位重放得到，当前前视裁框在车头前 1.383–5.016 m 才包含全车宽对应地面；42.10 m 外公开车位垂直投影约 2.09 像素，无法从该视角确认空闲。四个建筑平面包络假设均拒绝从当前位置直连目标；独立安全路线、占用观测和停车闭环待队员提供。两类巡检等待主动观察候选。

离线复查可以在 `aic2026` 环境中直接运行。

```powershell
python tools/review_continuous_dispatch.py logs/runs/173907_lianxu4_r1 logs/runs/171218_lianxu5_r1 logs/runs/175536_lianxu5_r1 logs/runs/141024_lianxu5_r1 --output logs/continuous-post-ack-motion-review.json
python tools/review_signal25_phase_pixels.py logs/runs/213132_lvdengjinxing_r1 --approach-anchors logs/signal25-approach-pole-anchors-213132.json --output logs/signal25-approach-pole-review-213132.json
python tools/review_parking_lines.py logs/runs/141536_yixingchedaoboche_r1 --planned-arcs --output logs/parking23-archived-arc-sweep-141536.json
```

队员提交试验轨迹后，泊车工具支持 `--candidate-arcs <JSON>`，格式同 `141536` 的 `summary.json` 中 `acceptance.segments`。连续道路工具支持 `--actions <JSON>`，动作记录用公开元素名称与检查点坐标标识，格式见 `--help`。

## 零分及低分专项第三轮实跑检查点

主分支 aerospaceboy，从 c99a335 启动。4720 为历史确认训练基线，基础 3140，连续道路 1580。主赛项控制维持基线，试验代码各在独立工作区。阶段证据的原始字节、各文件校验和及命令见 logs/zero-low-c99a335/stage1-real.json 和 scene15-real.json。

- L4 102906，010db65 的 guarded-route-epoch。第二元素超时后仅跳过该元素，收到环岛 ACK 时位置仍距新起点704.706m。1.235秒后验证环岛新路线世代和驻车，起点车身边界余量0.410m。环岛交通和连续走廊未证实，保持停车，无结算。
- 14 102654/102806 实测拉高油门与原控制的成对观察，36个运行源码哈希完全一致。实报0.030油门时达5.086m/s并触发3.6m/s²保护；5.182m/s出现在开始制动后。原控制峰4.994m/s。均未变道或取得分数。
- 15 103440 原车道试跑连续记录同ID独立车体。7.958秒首投影冲突，同轨迹后续真实测得的位置复算5秒净空仍小于既有保护。166个早窗均未验证完整安全超越。无训练分。
- VLA 103359 使用制动预载探针前移0.238m，5.192m/s²触发原保护，随后确认驻车。20幅原图，无结果上报，Player.log为0，结束请求HTTP400四次。待独立提前切扭对照。
- L5 恢复B的运行 103613 已启动。若会话中断，检查既有运行及物理Esc状态，避免重复占端口。该轮未见结束前不登记成绩。

08 的5ec458a及原始证据继续冻结。赛前仍须由参赛队独立完成核心并披露实验来源。

L5 103613，guarded-route-epoch-retry。完成前4个检查点，第5元素主动跳过一次。路线和停稳双窗口核验后进入第6元素停车线取证，未触发追加retry。首个重定位车速8.325m/s，SDK停车样本后仍等新路线核验。最终车头停车线前1.612m稳停25.084s，观测出口占用452帧，近线787帧无本车进向信号。正常保持停车，未越线、未结算。原始归档sceneL5-real.json，对照复算route-epoch-ab-real.json。

### 第三轮最终恢复点（2026-12-06）

实体 Esc 停止训练与桌面操作。105512 用 8c1e80a，在等待 SDK 握手时中止，未产生车辆帧或评分。SmartCar 已温和关闭，确认只属于该轮的 Python 接入进程也已停止，5061/5063 无监听。恢复授权后先对照 104744 运行 1.6m/s 跟车候选，原实速上限仍为 2.20m/s。

L4 运行104744以803dfd1验证两次各自有证据的公开跳关，并确认下一跟车的新坐标和路线。真实前车连续451帧，前进13.30m后驻车。249.942秒已反馈油门0，但实速2.204m/s触发2.20m/s护栏。跟车检查点尚余约62.56m。新低速控制仅降命令上限，无真实效果结论。两个过渡的真实证据已归档、未有效结算。

L5 103613 的追加retry条件未成立，单次跳关后沿实证路线驶抵第6停止线，线前1.612m稳停25.084s。787个近线样本无本车进向灯，354帧同轴出向信号不同。保持停车并结束目标诊断，没有完成结算。

VLA 105244 先行切扭对照，油门反馈归零后仍测到5.160m/s²，前移0.160m并保护停车。两轮真实20幅各自独立，均未发送检测认定，Player.log分别为0。c3f2b01 的双弯观察路径通过静态建筑包络筛查，原图只证实局部铺装；绕障、动态可通行和空位确认仍缺。

25 的8e20203在三视图视差下复算灯杆位置，并比较两轮七个切换配对。真实可见远灯头裁框既无重复红色响应也无重复绿色响应。焦距假设改变侧向位置残差，不能据此确定进向灯。

23 的8a2fe5a在本地0.20m中心容差、完整车身及25mm槽边余量下，真实欧氏侧线净距的连续上界0.05361m，仍小于0.15m保护。旧0.15770m见证要求中心偏0.33060m，不能作为该组条件下的完整终姿。主线和现有车模、净空保护未改。

主线183项测试通过；L4最末隔离候选196项。底账确认训练累计4720，整个阶段八轮真实运行未有效结算，一轮在SDK握手前中止。未采用无有效训练画面的界面取证；正式赛无新增成绩。

## 统一候选离线验收包（以 4e1056e 为对照）

`aerospaceboy` 集成 `d3dd736`。独立基线分支 `codex/unified-offline-4e1056e` 保存 `e67b0bc`。25 场队列使用 `5ec458a` 和 MetaCar 0.4.0，全部离线核对 CLI、场景包注册版本及完整指纹。按 01 → 18 → 17 → 其余基础场景 → L1/L2/L3 串行。无新增真实运行或训练分。4e1056e 对照的历史 4680 分与 5ec458a 已确认的六场 1020 分分别登记。

运行命令、三类队员验收接口及正式参赛准入见 [验收说明](docs/TEAM_ACCEPTANCE_4e1056e.md)。授权后从 01 开始，队员提供独立实现后按导出的输入夹具生成结果，再与真实归档对照。VLA 技术支持包见 [故障证据](docs/vla-finish-400-support.json)，留作按授权提交。
