# AIC 智能驾驶仿真通信联调与测试说明

本文档说明如何在 `aic2026` 虚拟环境中与 **元动力仿真客户端（MetaCar / SmartCar）** 进行真实场景通信联调，并可重复运行 [test_connection.py](file:///f:/aic智能驾驶/test_connection.py) 验证数据读取与基础控车闭环。

---

## 一、通信协议与端口机制（基于 `metacar==0.4.0` 实测）

| 项目 | 实际机制说明 |
| :--- | :--- |
| **角色关系** | Python 算法侧（`SceneAPI`）作为 **TCP 服务端（Server）** 监听端口；元动力仿真场景（`SmartCar.exe`）作为 **TCP 客户端（Client）** 主动发起连接 |
| **状态与控制通道** | `127.0.0.1:5061`（`ModelSocket`：4 字节大端无符号长度前缀 `!I` + UTF-8 JSON 报文，`Code1` 静态地图握手 → `Code2` 就绪确认 → `Code3` 实时状态 / `Code4` 控制指令 / `Code5` 场景结束） |
| **摄像头图像通道** | `127.0.0.1:5063`（`StreamingSocket`：4 字节大端无符号长度前缀 `!I` + JPEG 压缩字节流，`cv2.imdecode` 解码为 BGR `ndarray`） |
| **物理单位与航向约定** | 位置 `m`、速度 `m/s`、时间 `s`、欧拉角 `deg`；平面航向弧度遵循官方示例约定 `yaw_rad = -math.radians(pose_gnss.ori_z)` |
| **主循环与视频帧频率** | 状态与控制闭环严格同步于仿真锁帧频率 **~30 Hz**（`dt ≈ 33.3 ms`）；相机全分辨率帧（`640×480×3`）约 **6 Hz**（每 5~6 个物理步推送 1 帧全尺寸画面，其余同步步发送 `2×2×3` 占位帧以保持双通道严格对齐） |

---

## 二、标准启动顺序（关键注意事项）

> **重要提示（实测排障结论）**：
> 元动力仿真场景进程（`SmartCar.exe`）启动后，后台仅会尝试连接 `127.0.0.1:5061/5063` **共 10 轮（约 90 秒）**。若超过约 90 秒仍未连上 Python 服务端，其后台日志（`Player.log`）会输出 `retry end` 并停止重连，但**窗口界面仍会停留在“等待算法连接（Python）…”提示**。
>
> 因此推荐始终采用 **“先启动 Python 脚本监听，再在元动力客户端点击进入场景”**（或在场景启动后 60 秒内立即运行 Python 脚本）的标准顺序！

### 标准复测步骤

1. **打开终端并激活 `aic2026` 环境，启动联调脚本进入监听等待状态**：
   ```powershell
   conda activate aic2026
   cd "F:\aic智能驾驶"
   python test_connection.py --connect-timeout 60
   ```
   终端将提示：
   `等待元动力仿真客户端发起连接 (超时=60.0s)...`

2. **在元动力桌面客户端（`metapower_desktop.exe`）启动「车辆直行」或任意单车训练场景**：
   场景加载完成后会自动接入 `127.0.0.1:5061` 与 `127.0.0.1:5063`，无需人工干预。

3. **观察实车四阶段自动测试流程**：
   - **阶段 1 (`STAGE1_HOLD`, 默认 2.0 s)**：下发驻车制动指令（`gear=PARKING, throttle=0.0, brake=1.0`），验证车辆保持静止、刹车状态反馈正常及传感器数据连续接收。
   - **阶段 2 (`STAGE2_CRUISE`, 默认 4.0 s)**：切换 `DRIVE` 档，以目标车速 `3.0 m/s`（约 `10.8 km/h`）平稳直行巡航，同时通过轻量航向保持控制维持在车道中心线。
   - **阶段 3 (`STAGE3_DECEL`)**：平缓递增刹车力度（`0.35 -> 0.75`），使车辆平稳减速至静止（加速度远低于 `5 m/s²` 扣分/加分阈值）。
   - **阶段 4 (`STAGE4_STOP_HOLD`, 默认 2.0 s)**：完全停车并驻车保持 `2.0 s`，确认车速稳定为 `0.0000 m/s` 后安全断开退出。

---

## 三、命令行可选参数

`test_connection.py` 支持自定义各阶段时长与目标车速，便于在不同长度的训练场景中重复测试：

```powershell
python test_connection.py `
  --connect-timeout 60 `
  --hold-sec 2.0 `
  --cruise-sec 4.0 `
  --target-speed 3.0 `
  --stop-hold-sec 2.0 `
  --min-end-margin 18.0
```

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `--connect-timeout` | `20.0` | 等待仿真客户端接入的超时时间（秒） |
| `--hold-sec` | `2.0` | 阶段 1 保持车辆静止的持续时间（秒） |
| `--cruise-sec` | `4.0` | 阶段 2 低速直行巡航的持续时间（秒） |
| `--target-speed` | `3.0` | 阶段 2 目标速度（`m/s`，默认约 `10.8 km/h`） |
| `--decel-max-sec` | `3.0` | 阶段 3 最大减速时间上限（秒） |
| `--stop-hold-sec` | `2.0` | 阶段 4 完全停车后的保持验证时间（秒） |
| `--min-end-margin` | `18.0` | 距场景终点的安全提前减速余量（米） |
| `--log-dir` | `logs` | 运行日志、逐帧 CSV、统计 JSON 及相机快照保存目录 |

---

## 四、生成日志与数据文件说明

每次运行完成后，`F:\aic智能驾驶\logs\` 目录下会自动更新以下真实测试记录：

- `logs/test_connection.log`：带毫秒级时间戳的完整联调运行日志（含 `metacar` 内部 Socket 握手记录）。
- `logs/telemetry_frames.csv`：逐帧真实遥测表（帧号、墙钟耗时、帧间隔 `dt`、仿真已用时间 `sim_used_time_s`、阶段、三维坐标、航向角、车速、下发控制量、反馈控制量、相机帧尺寸）。
- `logs/connection_summary.json`：通信频率、仿真时间更新率、帧间隔分位数（均值 / 中位数 / P95）、位移与峰值车速结构化汇总。
- `logs/camera_initial_full_0_0.jpg`：连接后捕获的首张全分辨率（`640×480`）车载前视相机实拍图。
- `logs/camera_stopped_full_0_0.jpg`：完成直行并停车后的全分辨率车载前视相机实拍图。

---

## 五、后续开发 27 道场景的工程提示

1. **相机占位帧过滤（必做）**：
   由于 `StreamingSocket` 在非渲染物理步会返回 `shape == (2, 2, 3)` 的占位同步图像，后续编写视觉感知模块时，请务必先判断 `frame.shape[0] >= 64` 再执行图像推理，并在中间帧复用最近一帧有效感知结果，从而保证主循环稳定维持 `30 Hz` 控制频率。
2. **中文路径保存图像**：
   项目路径含中文字符（`F:\aic智能驾驶`）时，请勿直接调用 `cv2.imwrite()`，应使用 `cv2.imencode(".jpg", img)` 配合 `Path.write_bytes()` 保存调试图片（参考 `test_connection.py` 中的 `save_image_unicode`）。
3. **连接超时自检**：
   若遇到 `TimeoutError`，`test_connection.py` 会自动检查 `%USERPROFILE%\AppData\LocalLow\SmartCar\SmartCar\Player.log` 是否已触发 `retry end`，并给出明确重启提示。
