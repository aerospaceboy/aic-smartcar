# 无人值守训练断点

开发树为 `F:/aic-l4-full-settlement`，官方训练、原始回执和运行副本归档在 `F:/aic智能驾驶`。每轮开始前检查 SmartCar 及监听端口，已有训练自然退出后再运行。每个运行目录绑定独立 Git 提交。文内得分来自对应原始回执或注明的历史人工核对记录。

| 赛项 | 已核对的最好成绩或状态 | 证据与下一步 |
| --- | --- | --- |
| 基础驾驶 | 27 项统一版 4070 | 保护冻结版。公共控制器若有变更，回归 01、02、16。 |
| L4 | 1380.00，`28b96ff`，标签 `train-l4-1380-221127`；同分 `c51fe15` | [221127 回执](../logs/l4-settlement-research/20261209-221124-854865/runs/221127_lianxu4_r1/auto_score.json)。896.98 秒，11/12，自然结算，仅复杂路况超车跳关，整车硬线重叠 0 帧。第一波限两轮。 |
| L5 | 本波三次运行已归档，暂无可核验整场分 | [本轮回执](../logs/l5-settlement-research/20261210-000123-094852/runs/000125_lianxu5_r1/auto_score.json)。自然到点证据 1/14，硬线重叠 0 帧。安全跳关元素 1, 3, 4, 5, 6。控制器结束状态 safety_stop。 下一步 复测 L1、L2、L3，第二波复查本场实际未通过项。 |
| L1、L2、L3 | L1、L2 历史训练 UI 人工核对 620、520；L3 机核 730.00，冻结 `train-l3-730-001633` | L3 原 440，本轮提高 290 分。[三帧双 OCR 回执](../logs/l3-settlement-research/20261210-001630-792517/runs/001633_lianxu3_r1/auto_score.json)。末项倒车入库，距目标 0.21 米、停车航向误差 0.74°。 |
| VLA | 三个优先场景原归档为 0 | 复核公开提交和结束生命周期，先跑文本导航、停车区检测、功能区审查。 |
| 多车 | 12 月 9 日 23:51，公开训练分类加载完毕后有分页、无场景卡片，本机清单也未发现对应安装包 | 同一次访问可正常列出 10 项 VLA 训练样题，文本导航详情为版本 2。第二波核对官方客户端本机 47 个已登记训练包，其中 VLA 10 个，多车条目 0 个。[多车训练分类](https://www.i-mylab.com/icv/index.html?category=multi_vehicle_coordination) |

## 当前执行位置

第二波 L5 的第三次实跑已归档，正轮换 L1、L2 与 L3 冻结版复验。VLA 的文本样题二已写入识别结果，训练结束请求仍出现 400；两类检测继续使用原图取证。

## 逐轮记录

| 波次 | 赛项与轮次 | 实证、已排除的原因与下一步 |
| --- | --- | --- |
| 1-A | 开始，新增实跑 0/2 | `221127` 三组原图由 RapidOCR 和 Windows OCR 一致读出 1380.00，SDK 为 `platform_end`。23–36 秒公开帧回放的最后拒绝原因为前车轨迹 4 共 162 帧、轨迹 1 共 16 帧、轨迹 2 共 14 帧、未确认速度 2 帧。左侧车辆最后一次实测在自车后 19.887 米，之后失去观测。先检查能否在已观测的交通与完整制动距离下完成变道，并在独立提交上实跑。 |
| 1-A 起点 | [221127_lianxu4_r1](../logs/l4-settlement-research/20261209-221124-854865/runs/221127_lianxu4_r1/auto_score.json)，`28b96ff` | 1380.00 分，平台用时 896.98 秒。仅第 6 项跳关，整车硬线重叠 0 帧。 下步复验超车准备距离与进入窗口。 |
| 1-A 轮 1/2 | [225936_lianxu4_r1](../logs/l4-settlement-research/20261209-225934-345381/runs/225936_lianxu4_r1/auto_score.json)，`ec3465b` | 1360.00 分，平台用时 1044.038 秒。仅第 6 项跳关，硬线 0 帧。保持准备间距 4529 帧，最后在距终点约 60 米处驻车，直到时限仍无完整安全窗口。1380 冻结线保留。 下步第 2 轮 7cfc353 在完整停车扫掠通过时提前接近。L5 版本 11 已安装，资源 SHA256 为 732af4fc2774d7e0c76415b4e1e6c54bf3b9ebc366e42512f2a02ef13a864b84。 |
| 1-A 轮 2/2 → 1-B | [231920_lianxu4_r1](../logs/l4-settlement-research/20261209-231918-183975/runs/231920_lianxu4_r1/auto_score.json)，`7cfc353` | 1380.00 分，平台用时 1047.287 秒。完整停车走廊允许提速 551 帧，第 6 项实测峰值 12.344 m/s；第 6 项仍未取得安全超车回道窗口而驻车跳关。第一波两轮额度已用完。 下步切换官方 L5 版本 11，实跑 a2d15b8。 |
| 1-B L5 首轮 | [233832_lianxu5_r1](../logs/l5-settlement-research/20261209-233830-036716/runs/233832_lianxu5_r1/auto_score.json)，`a2d15b8` | 本轮无可核分回执，平台用时 263.841 秒。版本 11 接通，2 项到点。第 6 项验证绿灯与出口后通过路口，末段偏离路线。第 8 项单次合法重开后以 8.30 m/s 出现在新起点，持续驻车制动后停在起点前方 5.34 m，超出原 3 m 判据。SDK 未发整场结束。 下步验证重定位后制动轨迹和停车入道，再运行。 |
| 1-B L5 第二轮 | [234827_lianxu5_r1](../logs/l5-settlement-research/20261209-234824-989603/runs/234827_lianxu5_r1/auto_score.json)，`411af70` | 本轮无可核分回执，平台用时 528.536 秒。第 8 项重开交接已通过，实际到达末项，整场硬线重叠 0 帧；第 13 项到点后在旧终点附近依法停车，距末项起点 5.33 m，停车控制尚未接管。无整场结束回执。 下步按自然到点证据连接末项合法入库；比较可见车位与整车倒车空间。 |
| 1-B L5 第三轮 | [000125_lianxu5_r1](../logs/l5-settlement-research/20261210-000123-094852/runs/000125_lianxu5_r1/auto_score.json)，`4be0fb2` | 本轮无可核分回执，平台用时 236.407 秒。自然到点证据 1/14，硬线重叠 0 帧。安全跳关元素 1, 3, 4, 5, 6。控制器结束状态 safety_stop。 下步复测 L1、L2、L3，第二波复查本场实际未通过项。 |
| 1-C L1 第一轮 | [000711_lianxu_r1](../logs/l1-settlement-research/20261210-000709-148467/runs/000711_lianxu_r1/auto_score.json)，`546ebc7` | 本轮无可核分回执，平台用时 146.877 秒。自然到点证据 2/5，硬线重叠 0 帧。安全跳关元素 3, 4, 5。控制器结束状态 terminal_platform_end_observed。 下步复测 L2。 |
| 1-C L2 第一轮 | [001047_lianxu2_r1](../logs/l2-settlement-research/20261210-001045-294731/runs/001047_lianxu2_r1/summary.json)，`546ebc7` | 首项连续转弯驻车跳关，第二项车辆直行自然到点，第三项环岛交接未通过。客户端运行期间版本均为 9、文件数和总字节相同，包内容 SHA256 从 dfbb513d 变为 0f970942，运行目录留存原图、SDK 日志与源码指纹，未计分。 下步先复测 L3，下一波用官方客户端安装来源复核 L2 运行包。 |
| 1-C L3 新高 | [001633_lianxu3_r1](../logs/l3-settlement-research/20261210-001630-792517/runs/001633_lianxu3_r1/auto_score.json)，`546ebc7` | 730.00 分，实跑记录 415.087 秒。相对历史参赛者核对 440 分提高 290 分。第 2、3、7 项驻车跳过，末项按公开车位倒入并停稳，距标记 0.21 米，车身最小车位边距 0.119 米，整车硬线重叠 0 帧；原始压线指示 442 帧。 下步转入三个优先 VLA 场景，其后同版复验。 |
| 1-D VLA vla_TextNavParking | [20261210_002434_857233_vla_TextNavParking](../logs/vla-settlement-research/20261210-002432-513066/runs/20261210_002434_857233_vla_TextNavParking/auto_score.json)，`2fdc6fa` | 本轮无可核分回执，公开 SDK 时钟最高 99.94758 秒。公开相机原图 260 张，SDK 写入扩展 1 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 1.2690646896008317 米。结束请求状态 []，仿真结束依据 None。 下步实跑vla_IllegalParkingDetection。 |
| 1-D VLA vla_IllegalParkingDetection | [20261210_002653_083378_vla_IllegalParkingDetection](../logs/vla-settlement-research/20261210-002650-549160/runs/20261210_002653_083378_vla_IllegalParkingDetection/auto_score.json)，`2fdc6fa` | 本轮无可核分回执，公开 SDK 时钟最高 127.939362 秒。公开相机原图 380 张，SDK 写入扩展 0 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 3.9727321246795584 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 下步实跑vla_ZoneComplianceCheck。 |
| 1-D VLA vla_ZoneComplianceCheck | [20261210_002935_789340_vla_ZoneComplianceCheck](../logs/vla-settlement-research/20261210-002933-424333/runs/20261210_002935_789340_vla_ZoneComplianceCheck/auto_score.json)，`2fdc6fa` | 本轮无可核分回执，公开 SDK 时钟最高 127.918045 秒。公开相机原图 380 张，SDK 写入扩展 0 帧。导航状态 stop，原因 camera_speed_or_feedback_guard，已沿已查路线前进 2.832923854244584 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 下步第二波优先 L5，再比较官方客户端 VLA 启动的结算结果。 |

| 2 L5 第一次 | [003218_lianxu5_r1](../logs/l5-settlement-research/20261210-003216-187844/runs/003218_lianxu5_r1/auto_score.json)，`467fd27` | 本轮无可核分回执，实跑记录 548.849 秒。通过坡道并进入第 14 项，末项接管处在标记前 5.32 米，整场硬线重叠 0。泊车第一段速度 2.783 m/s 时，制动走廊与道路边界的净距降到 0.0297 米，低于 0.073 米要求，触发保护，未获得整场分。 下步在连续道路泊车候选内按未来净距提前限速并留足制动裕量。 |
| 2 VLA 停车区第二轮 | [20261210_004801_583948_vla_IllegalParkingDetection](../logs/vla-settlement-research/20261210-004758-604240/runs/20261210_004801_583948_vla_IllegalParkingDetection/auto_score.json)，`79a4123` | 本轮无可核分回执，公开 SDK 时钟最高 183.9352 秒。官方训练客户端建立本场并确认 SDK 握手，行进 16.39 米。第一次视觉停车后重新取得净空并继续行驶；第二次光学净空不足后保持停车。无合格违规贴纸写入，本轮结束日志中未见 HTTP 错误，也无自然结算。 下步复查四侧原图上实际可读的贴纸和公开区域位置，同时实跑 L5 泊车限速候选。 |
| 2 L5 第二次 | [005350_lianxu5_r1](../logs/l5-settlement-research/20261210-005347-826747/runs/005350_lianxu5_r1/auto_score.json)，`1aeb323` | 本轮无可核分回执，实跑记录 248.49 秒。坡道末端制动期间读到反向速度，控制器触发保护后温和关窗。实跑 248.49 秒，硬线 0 帧，未到末项。已针对上轮实录的泊车位置降低提前制动速度，尚无该版末项实跑结果。 下步轮换 VLA；下一次 L5 检验坡道反向反馈与停车锁，保留移动保护。 |
| 2 VLA 停车区客户端启动 | [20261210_010651_054375_vla_IllegalParkingDetection](../logs/vla-settlement-research/20261210-010648-080946/runs/20261210_010651_054375_vla_IllegalParkingDetection/auto_score.json)，`15427d0` | 本轮无可核分回执，本次未取得首帧。监听和官方客户端子进程均有记录，75 秒内没有完成 SDK 握手，未取得首帧。此轮只记录启动超时。 下步相同固定提交经官方 SDK 入口重试停车区，随后实跑功能区与文本导航样题二。 |
| 2 VLA vla_IllegalParkingDetection | [20261210_010903_506754_vla_IllegalParkingDetection](../logs/vla-settlement-research/20261210-010901-046685/runs/20261210_010903_506754_vla_IllegalParkingDetection/auto_score.json)，`15427d0` | 本轮无可核分回执，公开 SDK 时钟最高 154.8855 秒。公开相机原图 650 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 8.618411617417001 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 下步实跑vla_ZoneComplianceCheck。 |
| 2 VLA vla_ZoneComplianceCheck | [20261210_011212_519964_vla_ZoneComplianceCheck](../logs/vla-settlement-research/20261210-011209-927138/runs/20261210_011212_519964_vla_ZoneComplianceCheck/auto_score.json)，`15427d0` | 本轮无可核分回执，公开 SDK 时钟最高 144.898056 秒。公开相机原图 520 张，SDK 写入扩展 0 帧。导航状态 stop，原因 wall_deadline，已沿已查路线前进 3.4539636535820577 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 下步实跑vla_TextNavParking_02。 |
| 2 VLA vla_TextNavParking_02 | [20261210_011511_833310_vla_TextNavParking_02](../logs/vla-settlement-research/20261210-011509-025778/runs/20261210_011511_833310_vla_TextNavParking_02/auto_score.json)，`15427d0` | 本轮无可核分回执，公开 SDK 时钟最高 99.97249 秒。公开相机原图 520 张，SDK 写入扩展 1 帧。导航状态 stop，原因 public_scene_or_clock_changed，已沿已查路线前进 2.1458660022771654 米。结束请求状态 [400, 400, 400, 400]，仿真结束依据 None。 下步轮换 L5 坡道驻车和末段倒车入库。 |
| 2 L5 第三轮 | [011811_lianxu5_r1](../logs/l5-settlement-research/20261210-011808-826609/runs/011811_lianxu5_r1/auto_score.json)，`717dfc0` | 本轮无可核分回执，实跑记录 552.393 秒。实测自然到点记录 3/14，整车硬线重叠 415 帧，安全跳关 1, 3, 4, 5, 6, 8, 9, 10, 11, 12, 14。415 帧为 SIDE_LINE，首帧在绿灯禁行段 169.895 秒，车速 13.338 m/s，路口保护已制动。第 14 项泊车前进段 1.118 m/s 时预测停车净距 0.0553 米，未达到 0.073 米。SDK 结束事件在看门狗关窗后到达，本轮没有自然结算。 下步轮换 L1、L2 新候选与 L3 冻结版复验。 |
| 2 L1 第二轮 | [012921_lianxu_r1](../logs/l1-settlement-research/20261210-012919-306011/runs/012921_lianxu_r1/auto_score.json)，`c5b61c1` | 530.00 分，实跑记录 182.444 秒。实测自然到点记录 3/5，整车硬线重叠 0 帧，安全跳关 4，末状态 hold。 下步复测 L2 入环岛交接和末项平行泊车。 |
| 2 L2 第二轮 | [013324_lianxu2_r1](../logs/l2-settlement-research/20261210-013321-886838/runs/013324_lianxu2_r1/auto_score.json)，`c5b61c1` | 本轮无可核分回执，实跑记录 69.799 秒。实测自然到点记录 2/7，整车硬线重叠 0 帧，安全跳关 1, 3, 4, 5，末状态 safety_stop。 下步同版复验 L3 的 730 分提交。 |
| 2 L3 冻结版复验 | [013532_lianxu3_r1](../logs/l3-settlement-research/20261210-013530-745896/runs/013532_lianxu3_r1/auto_score.json)，`546ebc7` | 本轮无可核分回执，实跑记录 313.39 秒。实测自然到点记录 3/8，整车硬线重叠 0 帧，安全跳关 2, 3, 5，末状态 safety_stop。 下步按新增赛项得分和未通过原因轮换后续候选。 |
