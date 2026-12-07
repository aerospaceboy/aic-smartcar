# 第 13 题环岛驶入驶出验收

旧版本的主要扣分信号在出环。历史 `200026` 用时约 128 s，404.5–414.9 m 出环段油刹换向 12 次，差分加速度绝对值峰值 6.93 m/s²。全量复测 `201328` 为 100、八帧超限，符合历史失分表现。

`30a3879` 复用经过实测的连续路径、曲率预瞄和纵向加加速度限幅，使用签名踏板状态及滑行区，并保留实时整车边界和交通走廊制动。四轮均沿发布路线自然结束，机器核验每轮 110。根据同向中心线和公开连接关系，轨迹从入口道路 7 进入环内道路 3、5，最后从道路 9 驶出。少量连接段样本没有唯一车道中心对应。全程整车标线复核均未重叠。公开报文这四轮未观测到与本车冲突的动态车辆。

| 本机原始结算图 | 得分 | 完赛时间 s | 差分加速度区间 m/s² | 整车标线采样间净距下界 m | 出环油刹换向 |
|---|---:|---:|---|---:|---:|
| [212123](../logs/roundabout13-research/20261207-212122-509048/runs/212123_huandaoshirushichu_r1/original-window-2.png) | 110 | 132.134 | -2.64 至 +4.23 | 0.473 | 0 |
| [212441](../logs/roundabout13-research/20261207-212440-533412/runs/212441_huandaoshirushichu_r1/original-window-2.png) | 110 | 132.394 | -2.43 至 +3.78 | 0.473 | 0 |
| [212730](../logs/roundabout13-research/20261207-212729-461742/runs/212730_huandaoshirushichu_r1/original-window-2.png) | 110 | 133.916 | -2.61 至 +4.59 | 0.473 | 0 |
| [213020](../logs/roundabout13-research/20261207-213019-196184/runs/213020_huandaoshirushichu_r1/original-window-2.png) | 110 | 131.287 | -2.46 至 +3.60 | 0.473 | 0 |

四轮均零加速度超限、零禁止标线重叠、零已观测车身接触。已冻结 `train-13-continuous-stable-110-213020`。在 `codex/aic-autonomous` 工作树使用 `python tools/run_roundabout13_research.py --main-repo "F:/aic智能驾驶" --revision train-13-continuous-stable-110-213020 --authorized-training` 复现。公开路网、逐帧轨迹、启动和三图结算证据可按本机路径复算。[完整复验索引](roundabout13-stable-evidence.json)
