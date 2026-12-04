"""AIC 智能驾驶仿真控制框架（模块化，供 27 道场景复用）。

模块划分：
  params        实车标定参数与场景参数
  geometry      路径投影与几何
  pid           PID
  lateral       Pure Pursuit 横向控制
  longitudinal  纵向控制（PID 速度环 + 执行器逆模型 + 起步脉冲 + 安全限幅）
  launch_stop   起步/停车（脉冲蠕行、精准停车状态机）
  controller    车辆状态解析 + 纵向/横向组合
  tasks         场景任务状态机（按场景只写决策）
  scene         SDK 通信、场景管理、遥测与得分解析
  report        自动化验收与计分板
"""

from .controller import VehicleController, VehicleState, build_path, parse_state
from .geometry import RoutePath
from .lateral import PurePursuit
from .longitudinal import LongitudinalController
from .params import SceneParams
from .pid import PID
from .tasks import REGISTRY, TaskBase, TaskOutput, build_task

__all__ = [
    "VehicleController", "VehicleState", "build_path", "parse_state", "RoutePath", "PurePursuit",
    "LongitudinalController", "SceneParams", "PID", "REGISTRY", "TaskBase", "TaskOutput", "build_task",
]
