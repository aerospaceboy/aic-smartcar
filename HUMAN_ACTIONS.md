# 需要人工完成的事项（回来统一处理）

## A. 官方评分确认（必须 UI 目视，我无法自动取证）
挂监听后依次启动，回填界面「总分」：
| 顺序 | 场景 | 命令 |
|---|---|---|
| 1 | 03 车辆跟随 | `python run_scene.py --scene follow --no-launch --rounds 1` |
| 2 | 04 车辆紧急停止 | `--scene emergencystop` |
| 3 | 05 直角转弯 | `--scene rightangleturn --v-cruise 2.5 --a-lat 1.5 --smooth 1.5` |
| 4 | 09 限速行驶 | `--scene xiansuxingshi` |
| 5 | 06 U型弯 / 11 车辆变道 | `--scene uxingwan` / `--scene cheliangbiandao --v-cruise 4.5` |

## B. 核心算法审查（未经审查不得作为正式成果）
1. 转向逆映射公式、标定数据、残差与适用范围（待标定完成后提交）。
2. 统一速度规划公式（曲率限速 + 制动距离 + 时间预算）。
3. 变道/超车/汇入行为状态机设计（含 TTC 阈值依据）。
4. 泊车几何轨迹方案选择（几何曲线 vs Hybrid A*）。

## C. 规则与权限确认
1. 连续道路（lianxu1–5）、多模态 VLA（3 个任务）、多车协同场景的**数据白名单与提交接口**。
2. 生成式 AI 使用披露格式要求。

## D. 资源
1. 若需 OCR/视觉推理：是否允许联网、可安装的离线模型（当前环境未装 OCR 依赖）。
