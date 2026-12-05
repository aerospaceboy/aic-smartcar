"""超车决策状态机（14 左侧车道超车 / 15 复杂路况超车）。

纯决策层：只输出「目标车道横向偏移 / 目标车速 / 左转向灯 / 中止原因」，
油门、刹车、转向仍由 `aic.controller.VehicleController` 产生，本模块不 import 仿真器、
不碰 socket，可脱离场景单测（tests/test_overtake.py）。

仿真接入见 `aic.overtake_task`，该模块提供车道线型、目标跟踪和换道冲突判据。

坐标/符号约定：
  * gap     = leader.s − ego.s，前车在自车前方为正（沿车道弧长差，单位 m）。
  * rel_speed = ego.v − leader.v，自车更快为正（m/s）。
  * offset  横向偏移，左正右负（与 RoutePath.project 的横向偏差同号）。
  * want_blinker_left 只在向左变道/超车段置位；中止与回程应打右灯，本决策量不表达。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum, auto

from .geometry import RoutePath
from .params import LANE_W

# ---- 判据常量（取值理由见括号）----
GAP_MIN = 8.0            # 触发超车最小中心距 m（判罚线 5 m + 约一个车身余量）
GAP_MAX = 25.0           # 触发超车最大中心距 m（约 5 个车身，再远先跟车观察）
REL_SPEED_MIN = 0.8      # 自车相对前车的最小速度差 m/s（低于此值超车无收益，白耗变道时间）
FOLLOW_RANGE = 40.0      # 进入跟车的距离 m（约 8 个车身，覆盖障碍物发布范围 ~60 m）
FOLLOW_GAP = 10.0        # 跟车目标中心距 m（判罚线 5 m 的两倍）
FOLLOW_KP = 0.5          # 间距误差 -> 允许车速 1/s（时间常数 2 s，抑制相对速度噪声）
TTC_EMERGENCY = 1.5      # 硬性 TTC 下限 s：低于此值目标车速归零，交给纵向控制器急减速
REAR_TTC_GO = 5.0        # 允许向左变道：左后方来车 TTC > 5 s（≈ 12 m @ 2.4 m/s 相对速度）
REAR_TTC_ABORT = 3.0     # 中止超车：左后方 TTC < 3 s（已无安全窗口，必须让出车道）
REL_SPEED_ABORT = -1.5   # 相对速度反转 1.5 m/s 以上（前车加速/自车失速）-> 本次超车已无意义
GAP_CONFIRM_SEC = 0.3    # CHECK_GAP 判据持续确认时间 s（障碍物速度有噪声，防抖）
MIN_CHANGE_SEC = 2.0     # 变道最短时长 s（再短横向加速度超 1 m/s²）
CHANGE_LEN_MIN = 20.0    # 变道最短纵向距离 m（≈ 4 个车身，横向角 < 10°）
CHANGE_LEN_PER_MPS = 3.0 # 变道纵向距离随车速放大系数 s
ABORT_RETURN_SEC = 2.0   # 中止后收回原车道的时长 s（比正常变道更快让出车道）
PASS_CLEAR = 15.0        # 超车完成：领先前车 15 m（后视镜可见 + 一个车身）
LANE_TOL = 0.3           # 回正判据 m（压线容差 0.785 m 的一半以内）
RETURN_STABLE_SEC = 1.0  # 回正稳定保持时间 s
LANE_WIDTH_DEFAULT = LANE_W   # 实测车道宽 3.75 m（复用 aic.params，不另设常量）


class OvertakeState(Enum):
    """超车状态。"""

    CRUISE = auto()        # 定速巡航，无前方目标
    FOLLOW = auto()        # 跟车（ACC），目标在 FOLLOW_RANGE 内
    CHECK_GAP = auto()     # 超车判据确认（不加速、等 GAP_CONFIRM_SEC）
    CHANGE_LANE = auto()   # 向左变道中
    PASS = auto()          # 已进入左车道，加速超越
    CHECK_RETURN = auto()  # 超越完成，确认可回原车道
    RETURN = auto()        # 回原车道 + 回正稳定
    ABORT = auto()         # 中止，让出车道


def lane_change_offset(progress: float, total_offset: float) -> float:
    """五次多项式横向偏移：e(τ) = total·(10τ³ − 15τ⁴ + 6τ⁵)，τ∈[0,1] 自动裁剪。

    端点一阶/二阶导均为 0（三次起步、三次收敛），所以起终点横向速度与横向加速度连续，
    不会出现曲率阶跃（阶跃是实测横向发散的主因）。
    """
    t = min(1.0, max(0.0, float(progress)))
    return total_offset * t * t * t * (10.0 + t * (-15.0 + 6.0 * t))


def lane_change_duration(speed_mps: float) -> float:
    """Return the existing lane-change duration for a measured entry speed."""
    speed = max(speed_mps, 0.5)
    return max(MIN_CHANGE_SEC, max(CHANGE_LEN_MIN, CHANGE_LEN_PER_MPS * speed) / speed)


@dataclass
class LaneGraph:
    """车道拓扑：lane_id -> {center_points, left_id, right_id, road_id, width}。"""

    lanes: dict[str, dict] = field(default_factory=dict)
    _paths: dict[str, RoutePath] = field(default_factory=dict, init=False, repr=False)

    def __post_init__(self) -> None:
        self._paths = {
            lid: RoutePath(info["center_points"])
            for lid, info in self.lanes.items()
            if len(info["center_points"]) >= 2
        }

    @classmethod
    def from_static(cls, static) -> "LaneGraph":
        """由 SceneStaticData.roads[].lanes[] 构建（字段名见 metacar/models.py）。"""
        lanes: dict[str, dict] = {}
        for road in static.roads:
            for ln in road.lanes:
                lanes[ln.id] = {
                    "center_points": [(float(p.x), float(p.y)) for p in ln.path_points],
                    "left_id": ln.left_lane_id or None,
                    "right_id": ln.right_lane_id or None,
                    "road_id": road.id,
                    "width": float(ln.width),
                    "left_border": getattr(getattr(ln, "left_border", None), "type", None),
                    "right_border": getattr(getattr(ln, "right_border", None), "type", None),
                    "driving_type": getattr(road, "driving_type", None),
                }
        return cls(lanes)

    def lane_of_point(self, x: float, y: float) -> str | None:
        """最近车道：中心线横向偏差 |e| 最小者；无车道返回 None。"""
        best: tuple[float, str] | None = None
        for lid, path in self._paths.items():
            _s, e, _psi = path.project(x, y)
            if best is None or abs(e) < best[0]:
                best = (abs(e), lid)
        return None if best is None else best[1]

    def left_lane(self, lane_id: str | None) -> str | None:
        """左邻车道 ID；无则 None。"""
        return (self.lanes.get(lane_id) or {}).get("left_id")

    def right_lane(self, lane_id: str | None) -> str | None:
        """右邻车道 ID；无则 None。"""
        return (self.lanes.get(lane_id) or {}).get("right_id")

    def lane_at_s(self, lane_id: str | None, s: float) -> tuple[float, float] | None:
        """车道中心线上弧长 s 处的点 (x, y)；车道不存在返回 None。"""
        path = self._paths.get(lane_id) if lane_id else None
        return None if path is None else path.point_at(s)

    def lane_path(self, lane_id: str | None) -> RoutePath | None:
        return self._paths.get(lane_id) if lane_id else None


@dataclass
class LeaderObservation:
    """前方目标的一帧观测（由主代理从 SimCarMsg.obstacles 汇总）。"""

    lane_id: str | None = None
    gap: float = 0.0        # 沿车道弧长差 leader.s − ego.s，前车在前为正
    rel_speed: float = 0.0  # ego.v − leader.v，自车更快为正
    ttc: float = math.inf   # 碰撞时间 s；间距不收敛时取 inf
    length: float = 4.814   # 车长 m（通过后需留出的车尾余量）


@dataclass
class Decision:
    """决策量（不含油门/刹车/转向）。"""

    state: OvertakeState
    target_offset_m: float = 0.0    # 相对当前车道中心的横向偏移，左正
    v_target_mps: float = 0.0       # 目标车速，交给 VehicleController.compute
    want_blinker_left: bool = False
    abort_reason: str | None = None  # 最近一次中止原因（粘滞，新变道开始时清空）


class OvertakeMachine:
    """左侧超车状态机。每帧 step 一次，从 CRUISE 进入、超车/中止后回到 CRUISE。"""

    def __init__(self, v_cruise: float = 4.0, lane_width: float = LANE_WIDTH_DEFAULT):
        self.v_cruise = float(v_cruise)      # 同 aic.params.SceneParams.v_cruise
        self.lane_width = float(lane_width)
        self.state = OvertakeState.CRUISE
        self.abort_reason: str | None = None
        self.offset = 0.0            # 当前指令横向偏移 m
        self.lane_id: str | None = None   # 自车所在车道（上一帧记忆）
        self.leader_s: float | None = None  # 前车弧长，None=无目标
        self._from = 0.0             # 本段位移起点偏移
        self._to = 0.0               # 本段位移终点偏移
        self._dur = MIN_CHANGE_SEC   # 本段位移时长 s
        self._t_change = 0.0
        self._t_conf = 0.0           # CHECK_GAP 判据连续满足时长
        self._t_stable = 0.0         # RETURN 回正稳定时长

    # ------------------------------------------------------------------ 主入口
    def step(
        self,
        ego: dict,
        leader: LeaderObservation | None = None,
        lane_graph: LaneGraph | None = None,
        left_lane_clear: bool = True,
        left_lane_rear_ttc: float = math.inf,
        dt: float = 0.05,
        *,
        return_lane_clear: bool = True,
        left_offset_m: float | None = None,
    ) -> Decision:
        """推进一帧。ego 至少含 "s"（弧长）与 "v"（车速），可选 "lane_id"、"e"（实测横向偏差）。"""
        v = float(ego["v"])
        s = float(ego["s"])
        self.lane_id = ego.get("lane_id") or self.lane_id
        self.leader_s = None if leader is None else s + float(leader.gap)
        # 前方目标：gap>0 才参与跟车/触发判据（超车中前车已落到身后，gap<0）
        lead = leader if (leader is not None and leader.gap > 0.0) else None

        # ---------- 中止通道（优先级最高，只在已有横向偏移时打断）----------
        if self.state in (OvertakeState.CHANGE_LANE, OvertakeState.PASS, OvertakeState.CHECK_RETURN):
            if leader is None:
                self._abort("leader_lost", v)
            elif left_lane_rear_ttc < REAR_TTC_ABORT:
                self._abort("rear_ttc", v)
            elif leader.rel_speed < REL_SPEED_ABORT:
                self._abort("rel_speed_reversed", v)
            elif not left_lane_clear:
                self._abort("left_lane_conflict", v)

        st = self.state
        v_cmd = self.v_cruise
        blinker = False

        # ---------- 状态迁移 ----------
        if st is OvertakeState.ABORT:
            if return_lane_clear:
                self._tick(dt)
            v_cmd = min(self.v_cruise, v)          # 让行期间不加速
            if not return_lane_clear:
                v_cmd = 0.0
            if (return_lane_clear and self._t_change >= self._dur
                    and left_lane_rear_ttc >= REAR_TTC_GO
                    and abs(float(ego.get("e", self.offset))) < LANE_TOL):
                self.state = OvertakeState.CRUISE  # 已回正且侧后方恢复安全
                self.offset = 0.0

        elif st is OvertakeState.RETURN:
            if return_lane_clear:
                self._tick(dt)
            v_cmd = self.v_cruise if leader is not None else min(self.v_cruise, v)
            if not return_lane_clear:
                v_cmd = 0.0
            # 回正判据优先用实测横向偏差 st.e（命令值会领先于车，单独用会提前判完成）
            e_now = abs(float(ego.get("e", self.offset)))
            stable = (return_lane_clear and self._t_change >= self._dur and e_now < LANE_TOL
                      and bool(ego.get("return_aligned", True)))
            self._t_stable = self._t_stable + dt if stable else 0.0
            if self._t_stable >= RETURN_STABLE_SEC:   # 回正稳定 1 s -> 巡航
                self.state = OvertakeState.CRUISE
                self.offset = 0.0

        elif st is OvertakeState.PASS:
            self._tick(dt)                          # 保持左车道偏移
            v_cmd = self.v_cruise
            if self.leader_s is not None and s - self.leader_s > PASS_CLEAR:
                self.state = OvertakeState.CHECK_RETURN

        elif st is OvertakeState.CHECK_RETURN:
            self.offset = self._to
            v_cmd = self.v_cruise
            if return_lane_clear and self.leader_s is not None and s - self.leader_s > PASS_CLEAR:
                self.state = OvertakeState.RETURN
                self._t_stable = 0.0
                self._start_change(0.0, v)

        elif st is OvertakeState.CHANGE_LANE:
            self._tick(dt)
            # 变道期间仍按间距律限速：目标车可能已很近（实测 14/15 是车道内静止车），
            # 不能一边变道一边全速撞上去；间距足够时该律等于巡航车速，不拖慢超车。
            v_cmd = self._follow_speed(lead, v)
            blinker = True
            e_now = float(ego.get("e", self.offset))
            if (self._t_change >= self._dur and abs(e_now - self._to) < LANE_TOL
                    and bool(ego.get("left_aligned", True))):
                self.state = OvertakeState.PASS

        elif st is OvertakeState.CHECK_GAP:
            self.offset = 0.0
            # 判据确认期不加速（≤ 当前车速），但间距律仍生效：前车可能已很近，不能顶着走
            v_cmd = min(v, self._follow_speed(lead, v))
            if lead is None:                        # 目标丢失：回跟车，不加速
                self.abort_reason = "leader_lost"
                self.state = OvertakeState.FOLLOW
            elif not GAP_MIN <= lead.gap <= GAP_MAX:  # 离开超车窗口
                self.state = OvertakeState.FOLLOW
            else:
                ok = (
                    lead.rel_speed > REL_SPEED_MIN
                    and left_lane_clear
                    and left_lane_rear_ttc > REAR_TTC_GO
                    and self._left_lane_exists(lane_graph)
                )
                self._t_conf = self._t_conf + dt if ok else 0.0
                if self._t_conf >= GAP_CONFIRM_SEC:  # 判据稳定满足 -> 打灯变道
                    self.abort_reason = None
                    offset = self._target_offset(lane_graph) if left_offset_m is None else left_offset_m
                    self._start_change(offset, v)
                    self.state = OvertakeState.CHANGE_LANE
                    blinker = True

        elif st is OvertakeState.FOLLOW:
            self.offset = 0.0
            if lead is None:
                self.state = OvertakeState.CRUISE
                v_cmd = min(self.v_cruise, v)
                if leader is None:
                    self.abort_reason = "leader_lost"
            else:
                v_cmd = self._follow_speed(lead, v)
                if GAP_MIN <= lead.gap <= GAP_MAX:  # 进入超车判定窗口
                    self.state = OvertakeState.CHECK_GAP
                    self._t_conf = 0.0

        else:  # CRUISE
            self.offset = 0.0
            v_cmd = self.v_cruise
            if lead is not None and lead.gap <= FOLLOW_RANGE:
                self.state = OvertakeState.FOLLOW

        # ---------- 全状态共享的硬性 TTC 保护 ----------
        if lead is not None and lead.ttc < TTC_EMERGENCY:
            v_cmd = 0.0
            self.abort_reason = self.abort_reason or "ttc_low"

        return Decision(
            state=self.state,
            target_offset_m=self.offset,
            v_target_mps=max(0.0, v_cmd),
            want_blinker_left=blinker,
            abort_reason=self.abort_reason,
        )

    def offset_ahead(self, seconds: float, *, return_lane_clear: bool = True) -> float:
        """换道轨迹的未来横向位置，供前视控制使用。未确认回道时保持当前偏移。"""
        if self.state is OvertakeState.CHANGE_LANE or (
            self.state in (OvertakeState.RETURN, OvertakeState.ABORT) and return_lane_clear
        ):
            elapsed = self._t_change + max(seconds, 0.0)
            return self._from + lane_change_offset(elapsed / self._dur, self._to - self._from)
        return self.offset

    # ------------------------------------------------------------------ 内部
    def _follow_speed(self, lead: LeaderObservation | None, v: float) -> float:
        """ACC 间距律：允许车速 = 前车车速 + FOLLOW_KP·(间距 − 目标间距)，上限巡航车速。"""
        if lead is None:
            return self.v_cruise
        v_lead = v - lead.rel_speed
        return min(self.v_cruise, max(0.0, v_lead + FOLLOW_KP * (lead.gap - FOLLOW_GAP)))

    def _abort(self, reason: str, v: float) -> None:
        """中止：记录原因，用 ABORT_RETURN_SEC 从当前位置收回原车道。"""
        self.abort_reason = reason
        self.state = OvertakeState.ABORT
        self._start_change(0.0, v, ABORT_RETURN_SEC)

    def _start_change(self, target: float, v: float, dur: float | None = None) -> None:
        """开始一段横向位移；默认 T = max(2.0, L_change/v)，L_change = max(20, 3v)。"""
        self._from = self.offset
        self._to = float(target)
        if dur is None:
            dur = lane_change_duration(v)
        self._dur = max(float(dur), 1e-3)
        self._t_change = 0.0

    def _tick(self, dt: float) -> None:
        """推进本段位移并按五次多项式采样横向偏移。"""
        t = self._t_change + max(0.0, dt)
        self._t_change = self._dur if t >= self._dur - 1e-9 else t   # 吸收 30Hz 累加误差
        self.offset = self._from + lane_change_offset(self._t_change / self._dur, self._to - self._from)

    def _left_lane_exists(self, graph: LaneGraph | None) -> bool:
        """拓扑确认存在左邻车道；无图或不识别当前车道时不阻断（由 left_lane_clear 兜底）。"""
        if graph is None or self.lane_id is None:
            return True
        return graph.left_lane(self.lane_id) is not None

    def _target_offset(self, graph: LaneGraph | None) -> float:
        """左邻车道中心相对本车道中心的横距 ≈ 本车道宽度（等宽车道对）。"""
        info = (graph.lanes.get(self.lane_id) or {}) if (graph is not None and self.lane_id) else {}
        return float(info.get("width") or self.lane_width)
