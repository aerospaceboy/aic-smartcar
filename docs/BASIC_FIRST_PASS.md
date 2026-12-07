# 基础驾驶 27 题首轮真实复测

以 27 题顺序逐一进入真实训练启动流程。历史基础最高分 3990，理论上限 4070。当前 23 题取得可追溯的本轮成绩，已核验小计 **3270 分**，其中 17 题单轮达到上限。项目使用 7 份候选源码完成本轮。每轮启动资源版本、SDK 版本、运行参数、原始加速度与现场证据均按运行号记录。

成绩来源为两轮可归属 Player.log 和 21 轮本机双 OCR。历史确认表继续保留人工回执与原始日志。第 07 题 110 与第 17 题 210 各比历史上限高 10 分，合计机器核验新增 20 分。当前台账记录两种来源。第 10、12、14 题原始图在第二轮识别复核中通过。

| 题号 | 场景 | 历史 | 本轮 / 上限 | 用时 s | 原始加速度超限帧 | 运行记录 |
|---|---|---:|---:|---:|---:|---|
| 01 | 车辆直行 | 110 | 110 / 110 | 25.869 | 0 | [195338_straight_r1](../logs/autonomous-basic/first-pass/01/attempt-1/runs/195338_straight_r1/summary.json) |
| 02 | 车辆停止 | 110 | 110 / 110 | 19.504 | 5 | [195428_stop_r1](../logs/autonomous-basic/first-pass/02/attempt-1/runs/195428_stop_r1/summary.json) |
| 03 | 车辆跟随 | 110 | 110 / 110 | 17.895 | 6 | [200006_follow_r1](../logs/autonomous-basic/first-pass/03/attempt-1/runs/200006_follow_r1/summary.json) |
| 04 | 车辆紧急停止 | 110 | 110 / 110 | 22.506 | 5 | [200056_emergencystop_r1](../logs/autonomous-basic/first-pass/04/attempt-1/runs/200056_emergencystop_r1/summary.json) |
| 05 | 直角转弯 | 110 | 110 / 110 | 22.342 | 4 | [200150_rightangleturn_r1](../logs/autonomous-basic/first-pass/05/attempt-1/runs/200150_rightangleturn_r1/summary.json) |
| 06 | U型弯 | 110 | 110 / 110 | 40.143 | 7 | [200244_uxingwan_r1](../logs/autonomous-basic/first-pass/06/attempt-1/runs/200244_uxingwan_r1/summary.json) |
| 07 | 连续转弯 | 100 | 110 / 110 | 48.802 | 0 | [200411_lianxuzhuanwan_r1](../logs/turn-continuity-research/20261207-200409-837893/runs/200411_lianxuzhuanwan_r1/summary.json) |
| 08 | 环形转弯 | 110 | 110 / 110 | 80.462 | 0 | [200535_huanxingzhuanwan_r1](../logs/ring08-research/20261207-200533-822597/runs/200535_huanxingzhuanwan_r1/summary.json) |
| 09 | 限速行驶 | 110 | 110 / 110 | 34.059 | 0 | [200731_xiansuxingshi_r1](../logs/autonomous-basic/first-pass/09/attempt-1/runs/200731_xiansuxingshi_r1/summary.json) |
| 10 | 匝道行驶 | 110 | 110 / 110 | 74.668 | 0 | [200834_zadaoxingshi_r1](../logs/autonomous-basic/first-pass/10/attempt-1/runs/200834_zadaoxingshi_r1/summary.json) |
| 11 | 车辆变道 | 100 | 100 / 110 | 16.526 | 6 | [201020_cheliangbiandao_r1](../logs/autonomous-basic/first-pass/11/attempt-1/runs/201020_cheliangbiandao_r1/summary.json) |
| 12 | 辅路驶入驶出 | 110 | 110 / 110 | 107.307 | 0 | [201108_fulushirushichu_r1](../logs/autonomous-basic/first-pass/12/attempt-1/runs/201108_fulushirushichu_r1/summary.json) |
| 13 | 环岛驶入驶出 | 100 | 100 / 110 | 129.414 | 8 | [201328_huandaoshirushichu_r1](../logs/autonomous-basic/first-pass/13/attempt-1/runs/201328_huandaoshirushichu_r1/summary.json) |
| 14 | 左侧车道超车 | 110 | 110 / 110 | 12.379 | 1 | [201613_zuocechedaochaoche_r1](../logs/pass14-research/20261207-201611-831988/runs/201613_zuocechedaochaoche_r1/summary.json) |
| 15 | 复杂路况超车 | 210 | 210 / 210 | 22.340 | 0 | [201700_fuzalukuangchaoche_r1](../logs/pass15-research/20261207-201658-263460/runs/201700_fuzalukuangchaoche_r1/summary.json) |
| 16 | 上下坡驻车 | 210 | 200 / 210 | 40.078 | 3 | [201755_shangxiapotingche_r1](../logs/autonomous-basic/first-pass/16/attempt-1/runs/201755_shangxiapotingche_r1/summary.json) |
| 17 | 丁字路口通行 | 200 | 210 / 210 | 22.682 | 0 | [201901_dingzilukoutongxing_r1](../logs/turn-continuity-research/20261207-201859-855910/runs/201901_dingzilukoutongxing_r1/summary.json) |
| 18 | 十字路口通行 | 210 | 启动未接入 / 210 | — | — | [启动日志](../logs/autonomous-basic/first-pass/18/attempt-2/execution.json) |
| 19 | 无保护左转 | 200 | 启动未接入 / 210 | — | — | [启动日志](../logs/autonomous-basic/first-pass/19/attempt-2/execution.json) |
| 20 | 有行人右转 | 210 | 启动未接入 / 210 | — | — | [启动日志](../logs/autonomous-basic/first-pass/20/attempt-2/execution.json) |
| 21 | 垂直车道泊车 | 200 | 200 / 210 | 61.162 | 52 | [203025_chunzhichedaoboche_r1](../logs/autonomous-basic/first-pass/21/attempt-1/runs/203025_chunzhichedaoboche_r1/summary.json) |
| 22 | 平行车道泊车 | 200 | 200 / 210 | 72.677 | 87 | [203200_pingxingchedaoboche_r1](../logs/autonomous-basic/first-pass/22/attempt-1/runs/203200_pingxingchedaoboche_r1/summary.json) |
| 23 | 异形车道泊车 | 210 | 210 / 210 | 46.687 | 1 | [203346_yixingchedaoboche_r1](../logs/park23-research/20261207-203344-317234/runs/203346_yixingchedaoboche_r1/summary.json) |
| 24 | 斜坡泊车 | 200 | 200 / 210 | 94.304 | 176 | [203506_xiepoboche_r1](../logs/autonomous-basic/first-pass/24/attempt-1/runs/203506_xiepoboche_r1/summary.json) |
| 25 | 绿灯禁行 | 210 | 210 / 210 | 48.984 | 0 | [203714_lvdengjinxing_r1](../logs/signal25-research/20261207-203713-067990/runs/203714_lvdengjinxing_r1/summary.json) |
| 26 | 车辆汇入 | 110 | 110 / 110 | 24.356 | 1 | [203837_chelianghuiru_r1](../logs/autonomous-basic/first-pass/26/attempt-1/runs/203837_chelianghuiru_r1/summary.json) |
| 27 | 车辆切出 | 110 | 未完成 / 110 | 100.009 | 0 | [203931_cheliangqiechu_r1](../logs/autonomous-basic/first-pass/27/attempt-1/runs/203931_cheliangqiechu_r1/summary.json) |

## 当前逐题顺序

- **27 车辆切出**。5ec458a 本轮在启动后长期低速爬行，约 100 s 时仅前进 2.131 m，脚本超时。恢复历史 150021 的全部 26 个源码文件，独立受测提交为 `e27cc5f`。恢复首轮 204246 自然结束，37.203 s，双 OCR 核验 110 且原始差分超限为 0。连续同参复验进入执行。
- **16 上下坡驻车**。本轮日志 200 分。第 16 题问卷规则要求 5 s 静止与停在目标附近。重新核对 201755，约距终点 0.30 m 出现 +5.491 m/s²，随后固定服务制动使差分最低 −6.120 m/s²。后续独立分析终点前扭矩、服务制动和 P 挡前的停车条件。[竞赛规则第 10 页](https://www.aicomp.cn/wp-content/uploads/2026/11/附件：AIC·智能驾驶感知与决策仿真专项赛竞赛规则.pdf#page=10)
- **11、13、21、22、24**。已达到基础分，继续检查变道起步、环岛出口油刹切换、泊车的低速驱动和制动交接。
- **18、19、20**。各尝试两次，无 SDK 握手或驾驶遥测，暂移待办队列末尾。18、19 的本地场景包版本为 5、6，字节指纹与旧安装快照一致。第 20 题启动原图显示 HTTP 400，第 21–27 题其后均能握手。具体服务异常原因尚需通过官方入口复核。[第 20 题启动原图](../logs/autonomous-basic/first-pass/20/attempt-1/startup-window.png)

第 08、14、15、23、25 题按既有冻结入口复测，均获得满分。第 23 题本轮有 1 帧原始加速度超限，五秒驻车仍保留独立证据缺项。第 07 和 17 题的候选使用相同源码分别取得 110 与 210，本轮前后的稳定性验证继续单列。

完整现场证据位于本机 `logs/autonomous-basic/first-pass/` 和冻结入口的原档案目录。原始 PNG、遥测与详细日志保留本机。本页附派生索引，可复算运行指纹、训练分来源和证据路径。[派生索引](basic-first-pass-evidence.json)
