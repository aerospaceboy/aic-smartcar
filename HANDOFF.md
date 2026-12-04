# HANDOFF（断点续接入口）

## 当前最佳版本
- Git：`4bc7aee`（checkpoint）。更早基线：`v1-straight-110`（01/02 满分冻结版，`91a6d8f`）、`1165e6b`（Pure Pursuit 几何修复）。
- 横向候选基线：`1165e6b` 的 PP 几何（`aic/path_tools.py::AdaptivePurePursuit`，α=车辆→前视点方位角、弦长）
- 官方已确认：**01=110、02=110（累计 220）**

## 运行命令
```powershell
conda activate aic2026; cd "F:\aic智能驾驶"
python -m pytest tests -q                      # 25 项单测
python run_scene.py --scene <key> --rounds 1 --v-cruise 4.5 --a-lat 1.5 --smooth 1.5
python tools/sweep.py --scene rightangleturn --grid k_k=0.6,1.0 --fixed a_lat=1.5
python run_scene.py --board                    # 计分板
```
场景 key：straight/stop/follow/emergencystop/rightangleturn/uxingwan/lianxuzhuanwan/huanxingzhuanwan/xiansuxingshi/zadaoxingshi/cheliangbiandao/fulushirushichu/huandaoshirushichu/zuocechedaochaoche/fuzalukuangchaoche/chelianghuiru/cheliangqiechu/shangxiapotingche/dingzilukoutongxing/shizilukoutongxing/wubaohuzuozhuan/youxingrenyouzhuan/chunzhichedaoboche/pingxingchedaoboche/yixingchedaoboche/xiepoboche/lvdengjinxing（另 lianxu1–5 连续场景）

## 已知环境约束（重要，避免重复研究）
1. 仿真器为 **TCP 客户端**，Python 侧是服务端（`127.0.0.1:5061` 控制 / `5063` 图像）；必须先启动脚本再拉起场景，场景启动后仅重试约 90 s。
2. Unity **只在进程正常退出时 flush `Player.log`**；`01` 到点自行退出故有 `总分` 行；02/03/04 等场景不自行退出，**官方得分只在客户端 UI**，需人工确认。`_graceful_close()` 已实现温和关窗。
3. 本会话进程在独立 Window Station 桌面（`exebox-*`），**无法截取用户可见桌面**，截图取证不可行。
4. 场景自身上限约 **55 s**（SDK 报文 `TimeLimit=60`，实际更早结束会话）。
5. 车辆加速极强（油门死区 0.012，`a≈(thr-0.012)*186`），**起步瞬间必有 8–18 m/s² 冲击**；02 在 a_max=14.6 下官方 110，但**不可推广**为全场景规则。

## 下次优先动作
1. 06/07/08/10/12 时间预算：`route_m / 可用55s` 求最低平均速度；08 路线 452 m 与车辆 5 m/s 能力矛盾 → 先核对 `SceneStatus.EndPoint` 与 `route` 首尾/圈数。
2. 转向响应标定（straight 场景低速短激励）→ `κ(steer,v)` 逆映射 A/B。
3. 13/14/15/16/17/18/19/20/21–25/26/27 逐场景 1 轮真实基线（当前仅注册了兜底任务类型）。
