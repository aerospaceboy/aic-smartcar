#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AIC 智能驾驶感知与决策仿真专项赛 - Python 开发环境与 MetaCar SDK 离线检测脚本

用法:
    conda activate aic2026
    python check_environment.py
"""

from __future__ import annotations

import importlib
import math
import os
import platform
import socket
import subprocess
import sys
from pathlib import Path
from typing import Callable


EXPECTED_ENV_NAME = "aic2026"
MIN_PYTHON = (3, 10)
RECOMMENDED_PYTHON = (3, 11)


def _configure_Encoding() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8")
        except Exception:
            pass


class CheckRunner:
    def __init__(self) -> None:
        self.results: list[tuple[str, bool, str]] = []

    def record(self, name: str, passed: bool, detail: str) -> None:
        status = "PASS" if passed else "FAIL"
        self.results.append((name, passed, detail))
        print(f"[{status}] {name}: {detail}")

    def run_step(self, name: str, fn: Callable[[], str]) -> None:
        try:
            detail = fn()
            self.record(name, True, detail)
        except Exception as exc:
            self.record(name, False, f"{type(exc).__name__}: {exc}")


def check_python_and_conda(runner: CheckRunner) -> None:
    py_ver = sys.version_info[:3]
    py_ver_str = ".".join(map(str, py_ver))
    exe_path = Path(sys.executable).resolve()

    py_ok = py_ver >= MIN_PYTHON
    rec_note = (
        "（符合推荐版本 3.11.x）"
        if py_ver[:2] == RECOMMENDED_PYTHON
        else f"（满足 >=3.10，推荐 {RECOMMENDED_PYTHON[0]}.{RECOMMENDED_PYTHON[1]}.x）"
    )
    runner.record(
        "Python 版本与解释器",
        py_ok,
        f"Python {py_ver_str} {rec_note} | 路径: {exe_path}",
    )

    conda_env = os.environ.get("CONDA_DEFAULT_ENV", "")
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    in_expected_path = EXPECTED_ENV_NAME.lower() in str(exe_path).lower()

    if conda_env == EXPECTED_ENV_NAME and in_expected_path:
        runner.record(
            "Conda 虚拟环境",
            True,
            f"已激活 {conda_env} | CONDA_PREFIX={conda_prefix}",
        )
    elif in_expected_path:
        runner.record(
            "Conda 虚拟环境",
            True,
            f"解释器位于 {EXPECTED_ENV_NAME} 环境目录（未通过 conda activate 设置环境变量，但解释器隔离正常）: {exe_path.parent}",
        )
    else:
        runner.record(
            "Conda 虚拟环境",
            False,
            f"当前解释器不在 {EXPECTED_ENV_NAME} 环境中（CONDA_DEFAULT_ENV={conda_env!r}, executable={exe_path}）",
        )


def check_third_party_packages(runner: CheckRunner) -> None:
    def _test_numpy() -> str:
        import numpy as np

        arr = np.array([[1.0, 2.0], [3.0, 4.0]], dtype=np.float64)
        norm_val = float(np.linalg.norm(arr @ np.eye(2)))
        if not math.isclose(norm_val, math.sqrt(30.0), rel_tol=1e-6):
            raise RuntimeError(f"矩阵运算结果异常: {norm_val}")
        major = int(np.__version__.split(".")[0])
        if major < 2:
            raise RuntimeError(f"MetaCar 0.4.0 要求 numpy>=2.0.0，当前为 {np.__version__}")
        return f"version={np.__version__}（矩阵与线性代数运算正常）"

    def _test_scipy() -> str:
        import numpy as np
        import scipy
        from scipy.interpolate import interp1d
        from scipy.spatial.distance import cdist

        pts = np.array([[0.0, 0.0], [3.0, 4.0]])
        dist = float(cdist(pts[:1], pts[1:])[0, 0])
        f_interp = interp1d([0.0, 1.0], [0.0, 10.0])
        if not (math.isclose(dist, 5.0) and math.isclose(float(f_interp(0.5)), 5.0)):
            raise RuntimeError("SciPy 距离/插值计算结果异常")
        return f"version={scipy.__version__}（空间距离与插值计算正常）"

    def _test_opencv() -> str:
        import cv2
        import numpy as np

        img = np.zeros((120, 160, 3), dtype=np.uint8)
        cv2.circle(img, (80, 60), 25, (0, 255, 0), -1)
        ok, encoded = cv2.imencode(".jpg", img)
        if not ok:
            raise RuntimeError("cv2.imencode 失败")
        # 验证与 metacar.sockets.StreamingSocket.recv 相同的解码链路
        decoded = cv2.imdecode(np.frombuffer(encoded.tobytes(), np.uint8), cv2.IMREAD_COLOR)
        if decoded is None or decoded.shape != (120, 160, 3):
            raise RuntimeError("cv2.imdecode 解码结果异常")
        return f"version={cv2.__version__}（图像绘制与 JPEG 编解码链路正常）"

    def _test_matplotlib() -> str:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(3, 2))
        ax.plot([0, 1, 2], [0, 1, 4])
        fig.canvas.draw()
        plt.close(fig)
        return f"version={matplotlib.__version__}（Agg 无头渲染正常）"

    def _test_pandas() -> str:
        import pandas as pd

        df = pd.DataFrame({"speed": [10.0, 20.0, 30.0], "lane": ["L1", "L1", "L2"]})
        mean_speed = float(df["speed"].mean())
        if not math.isclose(mean_speed, 20.0):
            raise RuntimeError(f"DataFrame 统计结果异常: {mean_speed}")
        return f"version={pd.__version__}（DataFrame 创建与聚合正常）"

    def _test_pydantic() -> str:
        import pydantic

        major = int(pydantic.__version__.split(".")[0])
        if major < 2:
            raise RuntimeError(f"MetaCar 0.4.0 要求 pydantic>=2.0.0，当前为 {pydantic.__version__}")
        return f"version={pydantic.__version__}（满足 MetaCar 数据模型校验要求）"

    def _test_pytest() -> str:
        import pytest

        proc = subprocess.run(
            [sys.executable, "-m", "pytest", "--version"],
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        first_line = proc.stdout.strip().splitlines()[0] if proc.stdout.strip() else pytest.__version__
        return f"version={pytest.__version__}（CLI: {first_line}）"

    runner.run_step("NumPy 依赖检测", _test_numpy)
    runner.run_step("SciPy 依赖检测", _test_scipy)
    runner.run_step("OpenCV (cv2) 依赖检测", _test_opencv)
    runner.run_step("Matplotlib 依赖检测", _test_matplotlib)
    runner.run_step("Pandas 依赖检测", _test_pandas)
    runner.run_step("Pydantic 依赖检测", _test_pydantic)
    runner.run_step("Pytest 依赖检测", _test_pytest)


def check_metacar_sdk(runner: CheckRunner) -> None:
    def _test_sdk_imports_and_models() -> str:
        import metacar

        required_symbols = [
            "SceneAPI",
            "VehicleControl",
            "GearMode",
            "Vector2",
            "Vector3",
            "SceneStaticData",
            "SimCarMsg",
            "PoseGnss",
            "MainVehicleInfo",
            "CameraInfo",
            "CameraFrame",
            "SensorInfo",
            "ObstacleType",
            "ObstacleInfo",
            "TrafficLightState",
            "TrafficLightInfo",
            "TrafficLightGroupInfo",
            "RoadInfo",
            "LaneInfo",
            "BorderInfo",
            "LineType",
            "DrivingType",
            "TrafficSignType",
            "SubSceneInfo",
            "SceneStatus",
            "VLAExtension",
            "VLAExtensionOutput",
            "VLATextOutput",
            "ParkingResult",
            "FunctionZoneResult",
            "FunctionZoneViolation",
        ]
        missing = [sym for sym in required_symbols if not hasattr(metacar, sym)]
        if missing:
            raise AttributeError(f"缺失官方 API 符号: {missing}")

        # 验证几何向量工具
        v2 = metacar.Vector2(1.0, 0.0).rotate_rad(math.pi / 2)
        v3 = metacar.Vector3(3.0, 4.0, 5.0)
        if not (math.isclose(v2.y, 1.0, abs_tol=1e-6) and v3.to_vector2() == metacar.Vector2(3.0, 4.0)):
            raise RuntimeError("Vector2/Vector3 几何运算异常")

        # 验证车辆控制与 VLA 扩展输出模型序列化
        vc = metacar.VehicleControl(
            throttle=0.5,
            brake=0.0,
            steering=-0.1,
            gear=metacar.GearMode.DRIVE,
            left_blinker_on=True,
        )
        vla_out = metacar.VLAExtensionOutput(
            text_info=metacar.VLATextOutput(
                ocr_text="在100秒内到达B栋一单元门口",
                time_phrase="在100秒内",
                location_phrase="B栋一单元门口",
                action_phrase="到达",
            ),
            parking_result=metacar.ParkingResult(violating_sticker_ids=["B-01"]),
            function_zone_result=metacar.FunctionZoneResult(
                violations=[metacar.FunctionZoneViolation(rule_code="R01", sticker_ids=["C-01"])]
            ),
        )
        vc_dump = vc.model_dump()
        vla_json = vla_out.model_dump_json(by_alias=True)
        if vc_dump["throttle"] != 0.5 or "OcrText" not in vla_json:
            raise RuntimeError("VehicleControl / VLAExtensionOutput 模型序列化异常")

        ver = getattr(metacar, "__version__", "unknown")
        return f"metacar=={ver}（{len(required_symbols)} 个核心类/枚举、几何工具及 VLA 数据模型校验通过）"

    def _test_scene_api_offline() -> str:
        from metacar import SceneAPI

        expected_methods = [
            "connect",
            "get_scene_static_data",
            "main_loop",
            "set_vehicle_control",
            "retry_level",
            "skip_level",
        ]
        for method_name in expected_methods:
            if not callable(getattr(SceneAPI, method_name, None)):
                raise AttributeError(f"SceneAPI 缺少方法: {method_name}")

        # 检查默认通信端口 127.0.0.1:5061 / 5063 是否被其他进程占用
        occupied_ports: list[int] = []
        for port in (5061, 5063):
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    occupied_ports.append(port)

        if occupied_ports:
            return (
                f"SceneAPI 方法签名校验通过（端口 {occupied_ports} 当前已有服务监听，"
                "跳过本地端口绑定测试以避免干扰正在运行的程序）"
            )

        api = SceneAPI()
        try:
            api.retry_level()
            api.skip_level()
            if api._move_to_start != 1 or api._move_to_end != 1:
                raise RuntimeError("retry_level / skip_level 状态计数异常")
        finally:
            api._model_socket.close()
            api._streaming_socket.close()

        return "SceneAPI 离线实例化、TCP 监听端口(5061/5063)绑定与释放、重开/跳关接口均正常"

    runner.run_step("MetaCar SDK 符号与模型检测", _test_sdk_imports_and_models)
    runner.run_step("MetaCar SceneAPI 离线接口检测", _test_scene_api_offline)


def check_pip_consistency(runner: CheckRunner) -> None:
    def _run_pip_check() -> str:
        proc = subprocess.run(
            [sys.executable, "-m", "pip", "check"],
            capture_output=True,
            text=True,
            timeout=30,
        )
        output = (proc.stdout + proc.stderr).strip()
        if proc.returncode != 0:
            raise RuntimeError(output or f"pip check 返回非零状态码 {proc.returncode}")
        return output or "No broken requirements found."

    runner.run_step("pip check 依赖冲突检查", _run_pip_check)


def main() -> int:
    _configure_Encoding()
    print("=" * 72)
    print("AIC 智能驾驶感知与决策仿真专项赛 - Python 开发环境离线验收检测")
    print(f"操作系统: {platform.platform()} | 架构: {platform.machine()}")
    print("=" * 72)

    runner = CheckRunner()
    check_python_and_conda(runner)
    check_metacar_sdk(runner)
    check_third_party_packages(runner)
    check_pip_consistency(runner)

    passed_count = sum(1 for _, ok, _ in runner.results if ok)
    total_count = len(runner.results)

    print("-" * 72)
    print(f"检测汇总: {passed_count}/{total_count} 项通过")
    print(
        "说明: 本脚本仅执行本地 Python 环境与 MetaCar SDK 离线接口检查；\n"
        "      仿真通信联调测试需先启动官方仿真客户端并调用 SceneAPI().connect() 完成验证。"
    )
    print("=" * 72)

    return 0 if passed_count == total_count else 1


def test_environment() -> None:
    """支持通过 `pytest check_environment.py` 直接运行验收检查。"""
    assert main() == 0


if __name__ == "__main__":
    sys.exit(main())
