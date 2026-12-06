# 统一训练回归与参赛队验收

本轮从 `4e1056e` 的归档出发。历史确认训练为基础 3100、连续道路 1580、合计 4680。统一候选 `5ec458a` 已有六场共 1020 的训练确认；25 场统一运行、稳定验收和正式赛成绩另记。原 694 条源码引用、79 份字节和 25 套启动档案沿用既有索引。

## 25 场统一训练回归

机器可读队列在 [unified-regression-25.json](unified-regression-25.json)。六场沿用同源码已确认的配置，17 沿用同源码 `184617` 的行驶配置，其余沿用历史参数并由统一源码解释默认值。09 从原人工启动改为统一自动启动，以便绑定进程和证据。历史分是对照期望值。L2、L3 的跳关模式单列，按公开规则核算跳过项及时间附加分，动作和交通合规仍需复核。

按 01 → 18 → 17 → 其余基础场景 → L1/L2/L3 串行。获得实跑授权后先核对训练包入口、5061/5063 和客户端状态。01 必须在同一批确认 110 分才推进。18 若握手前失败，只在确认场景入口和连接条件后复测一次；有握手、执行或结算异常就保存证据转人工诊断。17 保留正常结束画面与整车压线数据，有图时由参赛者确认训练分。 [MetaCar 场景 API](https://autodrive-api-python.readthedocs.io/zh-cn/latest/api/scene.html)

`aic2026` 环境下，在项目根目录运行。现有独立候选工作区如下。如其已移除，先根据 `git worktree list` 核对登记位置，再用 `git worktree add --detach <独立目录> 5ec458a` 恢复并更新变量。检查在启动仿真前退出。

```powershell
$candidate = Join-Path $env:LOCALAPPDATA 'Temp/aic-final-5ec458a-d6ace01d'
python tools/unified_regression_queue.py --check --candidate "$candidate"
```

增加 `--verify-package-bytes` 可离线校验完整场景包指纹。

获得实跑授权后使用同一批次标签，每次执行队列中的一个 ID。01 的命令如下，后续只替换 ID。执行时校验运行源码、SDK/依赖、当前包版本及目录指纹，保存唯一运行编号、配置、客户端和 SDK 握手凭据、结束事件、原始日志及评分来源。接入超时、实体 Esc 或 Ctrl+C 会触发停止，工具只尝试温和关闭本轮受控客户端。各真实运行的结果位于 `logs/unified25-live/<批次>/<场景ID>-<尝试次数>/`，训练总账保持独立。

```powershell
python tools/unified_regression_queue.py --run 01 --candidate "$candidate" --session unified-a --authorized-training
```

SDK 正常结束后如仅能在界面取证，把本轮原图命名为 `result.jpg` 或 `result.png` 存在该轮 `summary.json` 旁。收到参赛者实际分数及回执后使用 `--confirm-ui <ID> --session <批次> --score <分数> --participant-reply <原话>` 核对并入本批记录。使用 `--status --session <批次>` 读取当批已确认成绩。早退若无运行摘要，只备份本轮新写的客户端日志供诊断。出现 HTTP 400 且未握手时列为启动失败。握手后缺结束的故障保留执行阶段，日志若明确记录结束请求失败则归入结算阶段。来源模糊的 400 单独留档。18 对照档案为 [184429 启动故障](../logs/runs/184429_shizilukoutongxing_r1/launch_error.json)，17 对照为 [184617 正常结束但缺分](../logs/runs/184617_dingzilukoutongxing_r1/summary.json)。

## 参赛队三类接口

本工具用输入夹具与队员独立生成的输出 JSON 验证接口。夹具全是合成数据，原始证据链接单列。每个输出以用例 ID 为键，单类可独立运行。使用 `--export-inputs` 时只导出输入。候选输出由队员运行实现后生成，工具不导入候选代码，也不与平台通信。

```powershell
python tools/check_team_interfaces.py --interface recovery --export-inputs recovery-inputs.json
python tools/check_team_interfaces.py --interface recovery --outputs recovery-proposals.json
python tools/check_team_interfaces.py --self-check
```

`signal` 和 `vla` 用相同命令替换接口名。合并输出可省略接口名。通过夹具是进入回放和实跑核验的前置条件。现有真实归档可用 `tools/review_continuous_dispatch.py <运行目录> --actions <动作记录> --signal-bindings <证据绑定>` 复核，该命令只读取档案。

### 连续道路恢复

- **问题与事实**　跳关确认可以早于物理重定位。元素名可能重复，需联合检查点与时钟世代识别。SDK 的 retry/skip 在下一次发送控制时通知场景。跳过元素计零且全场失去时间附加分，重开保留累计时钟。 [MetaCar 场景 API](https://autodrive-api-python.readthedocs.io/zh-cn/latest/api/scene.html) · [官方附件二](https://www.aicomp.cn/tracks/6181.html)
- **合法输入**　公开 `SubSceneInfo`、`SceneStatus`、`PoseGnss`、主车档位/制动/速度反馈、`SimCarMsg.trajectory` 与车道边界。请求发送、路线世代和可达性标记由队员在本地记录。
- **独立接口**　按帧输出 `steps`，每步提供 `stage`、`action`、`route_epoch`。对外阶段区分执行、制动停车、请求、确认、重定位、重规划和阈值失效时安全停止。使用已核验的公开元素身份，队员在自己的算法内决定是否依法请求。
- **最小验证**　`recovery` 八例覆盖正常切换、同名重开、旧位姿 ACK、重定位后仍在动、轨迹缺失、旧轨迹、暂不可达、超时和无请求确认。只有已停稳且新路线属于本世代并覆盖现车时可恢复。L4 用 `173907` 检查驻车与环岛通道，L5 用 `175536` 检查驻车与停止线，缺少可通行走廊、进向灯或交通证据继续停车。
- **待官方确认**　公开报文是否提供可绑定的请求回执或路线世代，以及重定位与旧指令失效的可观测顺序。

### 进向灯关联

- **问题与事实**　25 的 1850 个同步样本，以及 L5 的 784 个近线样本已留档。L5 对向同轴出向灯不同相位有 350 帧。SDK 的 `TrafficLightInfo.road_id` 定义为道路 ID，`position` 和各转向灯态需结合受控进向验证。[既有样本索引](../logs/continuous-dispatch-replay-review.json) · [MetaCar 数据模型](https://autodrive-api-python.readthedocs.io/zh-cn/latest/api/models.html#trafficlightinfo)
- **合法输入**　公开车道与前后继、停止线、车头距线、GNSS 航向、灯组 ID、灯头 ID、坐标、方向相位与剩余时间，以及合法相机标定与图像。停止线、车头、路线投影与灯位保留同一 SDK 世界坐标和米制单位；相机像素使用公开内外参投影，并独立核对俯仰、偏航和相机位置。交叉项和出口净空使用新鲜的可核验车辆轮廓。
- **独立接口**　输出 `binding`（或空值）及 `authorization`。绑定携带当前帧、路由世代、灯组及灯头。连续道路回放要求把备查的相机或公开映射证据绑定到该帧及方向。
- **最小验证**　`signal` 八例覆盖已绑定本车绿灯、同轴误归属、歧义、相反相位、掉帧、旧绑定、出口未知与交叉冲突。只有经验证的本车允许相位和两个同时有效的净空判断均成立时允许进入。
- **待官方确认**　现行包灯位、方向及 `road_id` 如何映射到受控进向。保护保持到证据闭合。

### VLA 导航、停车与主动巡检

- **问题与事实**　已验 179 幅为原生 640×480，极小车贴不能据像素猜测编号。SDK 的 VLA 普通道路、参考路线及检查点可为空。建筑中心不足以定位入口，车位轮廓不足以确认空闲。 [MetaCar VLA 指南](https://autodrive-api-python.readthedocs.io/zh-cn/latest/vla.html)
- **合法输入**　公开 `VLAExtension.buildings/regions`、车位轮廓和观测、GNSS、相机图像和标定，以及正式题包允许的可观测障碍物几何。楼栋/门口和指定车位分别绑定；动态轨迹及车牌、车贴、规则归属应可追溯到可见记录。
- **独立接口**　几何提案输出 `target_id`、`action`、起点到目标的 `path` 及 `terminal_yaw_rad`。停车和观察站位各有独立目标类型。识别上报输出 `action` 与仅含适用任务分支的 `VLAExtensionOutput`。分阶段输出通行范围、动态冲突、脚印、停稳及编号与规则归属证据。无覆盖或未证实空位时保持安全状态。
- **最小验证**　`vla` 十一例涵盖建筑绕行、空位未知、动态封堵、入口与车位分类、观察站位、三类报文及实际停车观测。规划使用全车外接圆保守扫掠与合成冲突包络。停车确认另查位置、速度及采样连续性，按入口区域位置或全车入位分别验收。夹具停稳窗用于验证接口，实跑按适用题目规则验收。检测完成必要覆盖并核验、去重后提交，结果逐项追溯到可见证据。 [官方附件三](https://www.aicomp.cn/tracks/6181.html)
- **待官方确认**　各题公开字段白名单与训练回执语义。文本按公开接口逐子场景单次提交；停车区及功能区最终结果写入会立即触发评分和子场景结束。 [MetaCar VLA 指南](https://autodrive-api-python.readthedocs.io/zh-cn/latest/vla.html)

## 泊车约束与平台支持

- **23**　整车静态见证仅验证目标附近的车身/边界关系。物理约束比较车身与已观测邻车的轮廓；标线约束比较完整扫掠与禁止跨越线，需确认车位入口适用语义。车型尺寸和定位参考点误差单列，定位和跟踪误差用回放与实际误差证据另界定。规划余量最后计入，不从静态见证反推可执行路径。 [终姿归档](../logs/sdk-archive-gates-review.json) · [泊车误差归档](../logs/parking-tracking-afc04bd.json)
- **L2**　首拒绝弧段的已观测净距为 0.175 m，规划余量为 0.180 m，尚无依据把 5 mm 差距解释为观测偏差或降低保护。等待新合法几何、已证实的建模错误或队员独立候选。 [泊车余量证据](../logs/parking-reserves-afc04bd.json)
- **平台支持**　[最小故障包](vla-finish-400-support.json) 绑定 162748 的一次文本写入、130641/145553 的零写入和 170143 的零写入对照，只包含运行编号、原文件指纹、事件位置和可核实问题。零写入即有首个结算 400。请平台按运行编号查第一次拒绝的状态、缺参及回零前后服务端试次和保存回执。无新证据时不用重复请求。

## 正式参赛候选准入

参赛队独立完成核心，提交可追溯的设计、实现与变更记录并核实权属。披露生成式工具参与、第三方库和模型的数据来源、版本、许可及权重指纹。正式场景按题包校验 SDK、允许字段、输出格式、资源约束和自动控制要求。候选须先通过相应接口离线验证与真实归档回放，再经授权完成真实场景验收并达到相应的安全与多轮一致性要求。训练成绩、人工核图、正式运行封存及正式记分分别归档。 [模块来源](MODULE_PROVENANCE.md) · [官方规则第四节](https://www.aicomp.cn/tracks/6181.html)
