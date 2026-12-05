"""超车状态机单测（纯逻辑，不需要仿真器）。"""

from __future__ import annotations

import math
from types import SimpleNamespace

from aic.overtake import (
    ABORT_RETURN_SEC,
    GAP_CONFIRM_SEC,
    LaneGraph,
    LeaderObservation,
    OvertakeMachine,
    RETURN_STABLE_SEC,
    lane_change_offset,
)
from aic.overtake import OvertakeState as S

DT = 0.1          # 10 Hz 推进，便于用帧数表达秒数
LANE_W = 3.75


def _pt(x: float, y: float) -> SimpleNamespace:
    return SimpleNamespace(x=x, y=y)


def _lane(lid: str, y: float, left: str = "", right: str = "") -> SimpleNamespace:
    # 2 m 点距的直道中心线 *y*，与真实报文 path_points 同构
    return SimpleNamespace(
        id=lid,
        path_points=[_pt(float(x), y) for x in range(0, 121, 2)],
        left_lane_id=left,
        right_lane_id=right,
        width=LANE_W,
    )


def _graph() -> LaneGraph:
    road = SimpleNamespace(
        id="r1",
        lanes=[_lane("L0", 0.0, left="L1"), _lane("L1", LANE_W, right="L0")],
    )
    return LaneGraph.from_static(SimpleNamespace(roads=[road]))


def _compress(states: list[S]) -> list[S]:
    out: list[S] = []
    for s in states:
        if not out or out[-1] is not s:
            out.append(s)
    return out


class _Sim:
    """简化运动学台架：自车匀速推进，前车按 place() 指定的位置/速度推进。"""

    def __init__(self, v_cruise: float = 4.0, v: float = 4.0):
        self.m = OvertakeMachine(v_cruise=v_cruise)
        self.graph = _graph()
        self.ego = {"s": 0.0, "v": v, "lane_id": "L0"}
        self.dt = DT
        self.leader_s: float | None = None
        self.leader_v = 0.0
        self.states: list[S] = []

    def place(self, gap: float, leader_v: float = 1.0) -> "_Sim":
        self.leader_s = self.ego["s"] + gap
        self.leader_v = leader_v
        return self

    def clear(self) -> "_Sim":
        self.leader_s = None
        return self

    def step(self, n: int = 1, **kw):
        dec = None
        for _ in range(n):
            obs = None
            if self.leader_s is not None:
                obs = LeaderObservation(
                    lane_id="L0",
                    gap=self.leader_s - self.ego["s"],
                    rel_speed=self.ego["v"] - self.leader_v,
                    ttc=math.inf,
                )
            dec = self.m.step(self.ego, obs, self.graph, dt=self.dt, **kw)
            self.states.append(dec.state)
            self.ego["s"] += self.ego["v"] * self.dt
            if self.leader_s is not None:
                self.leader_s += self.leader_v * self.dt
        return dec

    def until(self, target: S, limit: int = 400, **kw) -> bool:
        for _ in range(limit):
            self.step(1, **kw)
            if self.m.state is target:
                return True
        return False


# --------------------------------------------------------------- 几何 / 拓扑
def test_lane_graph_topology() -> None:
    g = _graph()
    assert set(g.lanes) == {"L0", "L1"}
    assert g.left_lane("L0") == "L1" and g.right_lane("L0") is None
    assert g.right_lane("L1") == "L0" and g.left_lane("L1") is None
    assert g.lane_of_point(30.0, 0.6) == "L0"      # 离 L0 中心线更近
    assert g.lane_of_point(30.0, 3.1) == "L1"
    x, y = g.lane_at_s("L0", 40.0)
    assert abs(x - 40.0) < 1e-9 and abs(y) < 1e-9  # 落在中心线上
    assert g.lane_at_s("nope", 1.0) is None
    assert g.lanes["L0"]["road_id"] == "r1" and g.lanes["L0"]["width"] == LANE_W


def test_lane_change_offset_polynomial() -> None:
    total = LANE_W
    assert lane_change_offset(0.0, total) == 0.0
    assert abs(lane_change_offset(1.0, total) - total) < 1e-12
    assert abs(lane_change_offset(0.5, total) - 0.5 * total) < 1e-12
    assert lane_change_offset(-0.3, total) == 0.0          # 越界裁剪
    assert abs(lane_change_offset(1.7, total) - total) < 1e-12

    vals = [lane_change_offset(i / 100, total) for i in range(101)]
    assert all(b >= a - 1e-12 for a, b in zip(vals, vals[1:])), "横向偏移应单调"

    # 一阶导在端点≈0：端点斜率不到平均斜率（=total/1）的 0.01%
    h = 1e-4
    slope0 = (lane_change_offset(h, total) - lane_change_offset(0.0, total)) / h
    slope1 = (lane_change_offset(1.0, total) - lane_change_offset(1.0 - h, total)) / h
    assert abs(slope0) < 1e-4 * total and abs(slope1) < 1e-4 * total

    # 二阶导在端点≈0：与中段峰值相比小两个数量级
    def curv(t: float) -> float:
        return (lane_change_offset(t + h, total) - 2 * lane_change_offset(t, total)
                + lane_change_offset(t - h, total)) / h ** 2

    peak = max(abs(curv(t)) for t in (0.15, 0.2, 0.25, 0.3))
    assert peak > 1.0, peak                                  # 中段确有横向加速度
    assert abs(curv(0.0)) < 0.02 * peak
    assert abs(curv(1.0)) < 0.02 * peak


def _drive_to_return(sim: _Sim) -> None:
    """把状态机推进到 RETURN（超车完成、正在回原车道）。"""
    sim.step(5)                                   # 无目标 -> 巡航
    assert sim.m.state is S.CRUISE
    sim.place(35.0, 0.0).step(5)                  # 前方 35 m 慢车 -> 跟车
    assert sim.m.state is S.FOLLOW
    sim.place(20.0, 1.0).step(4)                  # 进窗口 + 自车更快 -> 确认后变道
    assert sim.m.state is S.CHANGE_LANE
    dec = sim.step(50)                            # 变道 T=max(2, max(20,3v)/v)=5 s
    assert sim.m.state is S.PASS, sim.m.state
    assert abs(dec.target_offset_m - LANE_W) < 1e-9
    assert dec.want_blinker_left is True
    assert sim.until(S.CHECK_RETURN, limit=200)   # 领先前车 -> 15 m
    assert sim.until(S.RETURN, limit=5)


# ------------------------------------------------------------------ 状态机
def test_state_machine_full_overtake_sequence() -> None:
    sim = _Sim()
    _drive_to_return(sim)
    assert sim.until(S.CRUISE, limit=200)         # 回正稳定 1 s 后巡航

    assert _compress(sim.states) == [
        S.CRUISE, S.FOLLOW, S.CHECK_GAP, S.CHANGE_LANE,
        S.PASS, S.CHECK_RETURN, S.RETURN, S.CRUISE,
    ]


def test_stopped_leader_passed_without_contact() -> None:
    """闭环运动学：车道内静止前车 20 m（14/15 实测情形），全程不得贴上去。"""
    graph = _graph()
    m = OvertakeMachine(v_cruise=4.0)
    dt = 1 / 30
    s, v, leader_s, t, min_gap, dec = 0.0, 4.0, 20.0, 0.0, math.inf, None
    while t < 30.0:
        gap = leader_s - s
        dec = m.step(
            {"s": s, "v": v, "lane_id": "L0", "e": dec.target_offset_m if dec else 0.0},
            LeaderObservation(gap=gap, rel_speed=v, ttc=math.inf), graph, dt=dt,
        )
        v = max(0.0, v + max(-5.0 * dt, min(1.5 * dt, dec.v_target_mps - v)))  # 刹车 5 m/s²
        s += v * dt
        if gap > 0 and abs(dec.target_offset_m) < 2.2:   # 侧向未让清时记最小中心距
            min_gap = min(min_gap, gap)
        t += dt
        if dec.state is S.CRUISE and t > 1.0:
            break
    assert m.state is S.CRUISE, m.state
    assert min_gap > 4.81 + 3.0, min_gap                  # 至少 3 m 车尾余量


def test_return_waits_for_measured_lateral_error() -> None:
    """命令偏移已回 0 但实测仍在左车道（st.e 大）时，不得提前判完成。"""
    sim = _Sim()
    _drive_to_return(sim)
    sim.ego["e"] = 1.0                            # 车还在左车道
    sim.step(100)
    assert sim.m.state is S.RETURN
    sim.ego["e"] = 0.0
    sim.step(int(RETURN_STABLE_SEC / DT) + 2)
    assert sim.m.state is S.CRUISE


def test_trigger_blocked_when_left_lane_not_clear() -> None:
    sim = _Sim()
    sim.place(20.0, 1.0).step(20, left_lane_clear=False)   # 左道有车
    assert sim.m.state is S.CHECK_GAP and sim.m.offset == 0.0
    sim.step(20)                                            # 左道清空
    assert sim.m.state is S.CHANGE_LANE


def test_leader_lost_does_not_accelerate() -> None:
    # 自车 3 m/s 低于巡航 4 m/s：若丢失目标后仍加速，v_target 会超过当前车速
    sim = _Sim(v=3.0)
    sim.place(20.0, 1.5).step(2)
    assert sim.m.state is S.CHECK_GAP

    sim.clear()
    dec = sim.step(1)
    assert dec.state in (S.CRUISE, S.FOLLOW)
    assert dec.v_target_mps <= sim.ego["v"]
    assert dec.abort_reason == "leader_lost"

    dec = sim.step(1)
    assert dec.state is S.CRUISE and dec.v_target_mps <= sim.ego["v"]


def test_leader_lost_mid_change_aborts_not_accelerates() -> None:
    sim = _Sim()
    assert sim.place(20.0, 1.0) and sim.until(S.CHANGE_LANE, limit=20)
    sim.step(25)                                   # 变道过半
    assert sim.m.offset > 1.5

    sim.clear()
    dec = sim.step(1)
    assert dec.state is S.ABORT and dec.abort_reason == "leader_lost"
    assert dec.v_target_mps <= sim.ego["v"]

    sim.step(int(ABORT_RETURN_SEC / DT) + 5)       # 收回原车道
    assert abs(sim.m.offset) < 1e-9


def test_rear_ttc_abort_returns_to_original_lane() -> None:
    sim = _Sim()
    sim.place(20.0, 1.0)
    assert sim.until(S.CHANGE_LANE, limit=20)
    sim.step(25)
    assert sim.m.offset > 1.5

    dec = sim.step(1, left_lane_rear_ttc=2.0)       # 左后方 TTC < 3 s
    assert dec.state is S.ABORT and dec.abort_reason == "rear_ttc"

    sim.step(int(ABORT_RETURN_SEC / DT) + 5, left_lane_rear_ttc=2.0)
    assert abs(sim.m.offset) < 1e-9                 # 已收回原车道
    assert sim.m.state is S.ABORT                   # 侧后方仍危险，保持让行

    sim.step(1, left_lane_rear_ttc=math.inf)
    assert sim.m.state is S.CRUISE


def test_rel_speed_reversal_aborts() -> None:
    sim = _Sim()
    sim.place(20.0, 1.0)
    assert sim.until(S.CHANGE_LANE, limit=20)
    sim.step(5)

    sim.leader_v = 6.0                              # 前车加速：相对速度 -2 m/s
    dec = sim.step(1)
    assert dec.state is S.ABORT and dec.abort_reason == "rel_speed_reversed"


def test_check_gap_dwell_blocks_flicker() -> None:
    """单帧满足判据不应立刻变道（障碍物速度有噪声）。"""
    sim = _Sim()
    sim.place(20.0, 1.0).step(1)                    # CRUISE -> FOLLOW
    sim.step(1)                                     # FOLLOW -> CHECK_GAP
    assert sim.m.state is S.CHECK_GAP
    sim.step(1)                                     # 只累计 1 帧
    assert sim.m.state is S.CHECK_GAP
    assert GAP_CONFIRM_SEC > DT
