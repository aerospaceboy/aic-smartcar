# AIC 智能驾驶感知与决策仿真专项赛 — 开发环境说明

本文档记录 **AIC 智能驾驶感知与决策仿真专项赛** 本地 Python 开发环境（`aic2026`）的实际配置信息、激活方式、离线自检方法、跨设备复现步骤及常见问题排查方案。

---

## 一、当前环境概览

| 项目 | 实际配置 |
| :--- | :--- |
| 操作系统 | Windows 10 (10.0.19045, x86_64) |
| 硬件平台 | Intel Core i7-14700HX / NVIDIA GeForce RTX 4060 |
| Anaconda 安装位置 | `D:\anaconda\anaconda3` (Anaconda3 2025.06-0, Conda `25.5.1`) |
| 虚拟环境名称 | `aic2026` |
| 虚拟环境目录 | `D:\anaconda\anaco\envs\aic2026` |
| Python 版本 | `3.11.18`（满足竞赛规则 `>=3.9` 及 `metacar 0.4.0` 的 `>=3.10` 要求） |
| Python 解释器路径 | `D:\anaconda\anaco\envs\aic2026\python.exe` |
| 官方仿真 SDK | `metacar==0.4.0`（含城市道路单车控制与 VLA 多模态场景扩展接口） |

> **环境隔离说明**：
> - 已配置 `auto_activate: false`，新开终端默认**不会自动进入 `base` 环境**，不影响系统原有的独立 Python 3.12 及其他 14 个既有 Conda 虚拟环境（如 `smartcar`、`yolov8`、`pytorch` 等）。
> - 已将 `D:\anaconda\anaconda3\condabin` 加入当前用户 `PATH`，并完成 PowerShell (`RemoteSigned`) 与 CMD 的 `conda init` 初始化。

---

## 二、已安装核心依赖版本

| 软件包 | 实际版本 | SDK 兼容性约束 | 用途说明 |
| :--- | :--- | :--- | :--- |
| `metacar` | `0.4.0` | `Python >= 3.10` | 官方仿真通信、场景静态/动态数据及车辆控制 SDK |
| `pydantic` | `2.14.4` | `>= 2.0.0` | MetaCar 协议模型解析与 VLA 任务结果序列化 |
| `numpy` | `2.4.6` | `>= 2.0.0` | 矩阵计算、轨迹处理与图像数组底层支持 |
| `opencv-python` | `5.1.0.95` | `>= 4.5.0` | 摄像头视频帧解码（`cv2`）与视觉感知处理 |
| `scipy` | `1.17.1` | 兼容 NumPy 2.x | 曲线插值、空间距离计算与控制优化 |
| `matplotlib` | `3.11.2` | 兼容 NumPy 2.x | 轨迹、速度曲线与调试可视化 |
| `pandas` | `3.1.2` | 兼容 NumPy 2.x | 仿真日志分析与评分统计处理 |
| `pytest` | `9.2.0` | 无冲突 | 单元测试与环境回归验证 |

*注：按当前阶段要求，暂未安装 PyTorch、YOLO、PaddleOCR、CUDA Toolkit 等重型深度学习组件。*

---

## 三、环境激活与 IDE 配置

### 1. PowerShell / CMD 命令行激活

打开新的 PowerShell 或命令提示符窗口，执行：

```powershell
conda activate aic2026
cd "F:\aic智能驾驶"
```

退出当前虚拟环境：

```powershell
conda deactivate
```

### 2. VS Code / PyCharm 解释器设置

在 IDE 中打开项目目录 `F:\aic智能驾驶` 后，手动选择以下 Python 解释器路径：

```text
D:\anaconda\anaco\envs\aic2026\python.exe
```

---

## 四、环境快速检测

在激活 `aic2026` 环境后，可随时运行检测脚本确认 SDK 与各依赖工作正常：

```powershell
conda activate aic2026
python check_environment.py
```

也可以通过 `pytest` 执行检测：

```powershell
pytest check_environment.py -v
```

手动检查依赖一致性：

```powershell
python -m pip check
```

---

## 五、在其他电脑上复现环境

### 方式一：使用 Conda 完整复现（推荐）

```powershell
conda env create -f environment.yml
conda activate aic2026
python check_environment.py
```

### 方式二：在已有 Python 3.11 环境中通过 pip 复现

```powershell
conda create -n aic2026 python=3.11 -y
conda activate aic2026
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python check_environment.py
```

---

## 六、官方仿真平台真实联调说明（已验收通过）

1. **真实仿真客户端位置**：
   - 元动力桌面端启动器：`D:\AIC智能网联\元动力客户端\metapower_desktop.exe`
   - 场景运行程序目录：`%APPDATA%\com.i-mylab.metapower-desktop\car\scenes\`
2. **通信机制与端口**：
   根据 `metacar 0.4.0` 源码与实测验证，`SceneAPI()` 初始化时作为 TCP 服务端在本机监听两个端口，仿真场景 `SmartCar.exe` 作为客户端主动接入：
   - `127.0.0.1:5061`：JSON 控制与状态数据通道（`ModelSocket`，实测闭环频率 `~30 Hz`）
   - `127.0.0.1:5063`：摄像头视频流接收通道（`StreamingSocket`，实测 `640×480` 全分辨率图像约 `6 Hz`，中间步发送 `2×2` 占位同步帧）
3. **标准实车通信测试命令**：
   请遵循**先运行脚本进入监听、再在元动力客户端点击启动场景**的顺序（详见 [SIMULATION_TEST.md](file:///f:/aic智能驾驶/SIMULATION_TEST.md)）：
   ```powershell
   conda activate aic2026
   cd "F:\aic智能驾驶"
   python test_connection.py --connect-timeout 60
   ```

---

## 七、常见问题排查（FAQ）

### Q1：新开 PowerShell 提示无法加载 `profile.ps1`（禁止运行脚本）
以当前用户权限设置脚本执行策略即可：
```powershell
Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned -Force
```

### Q2：实例化 `SceneAPI()` 报错 `OSError: [WinError 10048] 通常每个套接字地址只允许使用一次`
说明本机 `5061` 或 `5063` 端口已被未退出的旧 Python 算法进程占用。排查并结束对应进程：
```powershell
netstat -ano | findstr "5061 5063"
taskkill /PID <占用进程PID> /F
```

### Q3：调用 `api.connect()` 后程序一直停住无输出
属于正常阻塞行为：`SceneAPI.connect()` 作为 TCP 服务端在等待仿真平台客户端发起连接。请确认官方仿真平台已启动并开始运行对应赛题场景。

### Q4：下载依赖缓慢或超时
可临时使用国内镜像源安装（不修改全局配置）：
```powershell
python -m pip install -r requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple
```

### Q5：后续安装 PyTorch / YOLO / PaddleOCR 时的注意事项
`metacar 0.4.0` 明确要求 `numpy>=2.0.0` 及 `pydantic>=2.0.0`。后续扩展安装深度学习或 OCR 框架时：
1. 请务必先执行 `conda activate aic2026`，使用 `python -m pip install ...` 安装。
2. 安装后务必重新执行 `python -m pip check` 和 `python check_environment.py`，确认 `numpy` 未被旧版包降级至 `1.x`（若被降级会导致 `metacar` 依赖校验报错）。
