"""离线多车协同模块测试（纯算法，不需要仿真器 / metacar）。

运行：``python -m pytest tests/test_fleet.py -q``（conda 环境 aic2026）。
"""

from __future__ import annotations

import math

import pytest

from aic.fleet import (
    DONE,
    LOADING,
    REPLAN,
    TO_DROPOFF,
    TO_PICKUP,
    UNLOADING,
    FleetCoordinator,
    Graph,
    Task,
    ZoneLock,
    assign,
    astar,
    delivery_step,
    dijkstra,
)

# 6 节点示例路网（坐标仅用于测试/启发式，非官方地图）：
#   3 -- 4 -- 5
#   |    |    |
#   0 -- 1 -- 2
NODES = {0: (0.0, 0.0), 1: (10.0, 0.0), 2: (20.0, 0.0),
         3: (0.0, 10.0), 4: (10.0, 10.0), 5: (20.0, 10.0)}
PAIRS = [(0, 1), (1, 2), (0, 3), (3, 4), (4, 5), (1, 4), (2, 5)]


def _graph() -> Graph:
    """无向 6 节点路网（每条无向边展开为两条有向边，边长=欧氏距离）。"""
    edges: dict[int, list[tuple[int, float, bool]]] = {n: [] for n in NODES}
    for u, v in PAIRS:
        w = math.dist(NODES[u], NODES[v])
        edges[u].append((v, w, False))
        edges[v].append((u, w, False))
    return Graph.from_dict({"nodes": NODES, "edges": edges})


def test_dijkstra_astar_consistent_with_closed_edge() -> None:
    """同一图上 dijkstra 与 A* 结果一致（含一条被关闭的边）。"""
    g = _graph()
    g.set_closed((1, 2), True)  # 1 -> 2 封闭，2 -> 1 仍通
    h = lambda n: math.dist(NODES[n], NODES[2])  # noqa: E731

    d = dijkstra(g, 0, 2)
    a = astar(g, 0, 2, h)
    assert d is not None and a is not None
    assert d[0] == a[0]
    assert d[1] == pytest.approx(a[1])
    assert d[1] == pytest.approx(40.0)  # 0-1-4-5-2
    assert (1, 2) not in list(zip(d[0], d[0][1:]))
    assert 2 not in g.neighbors(1)


def test_replan_after_closure_longer_and_avoids_closed_edges() -> None:
    """封路后重规划：路径变长、replanned=True、不经过任何封闭边。"""
    coord = FleetCoordinator()
    g = _graph()

    before = coord.plan("V1", 0, 2, g)
    assert before.path == [0, 1, 2]
    assert before.cost == pytest.approx(20.0)
    assert before.replanned is False

    g.set_closed((1, 2), True)
    g.set_closed((2, 1), True)
    after = coord.plan("V1", 0, 2, g)
    assert after.replanned is True
    assert after.path is not None
    assert after.cost > before.cost
    closed = {(u, v) for u, out in g.edges.items() for v, _w, c in out if c}
    assert closed == {(1, 2), (2, 1)}
    assert not any((u, v) in closed for u, v in zip(after.path, after.path[1:]))


def test_greedy_assignment_deterministic_and_complete() -> None:
    """相同输入两次分配结果相同，且每个任务恰好被分配一次。"""
    vehicles = {"v1": (0.0, 0.0), "v2": (20.0, 10.0)}
    tasks = [
        Task("t1", pickup=(10.0, 0.0), dropoff=(10.0, 10.0), priority=5),
        Task("t2", pickup=(0.0, 10.0), dropoff=(0.0, 0.0), priority=1),
        Task("t3", pickup=(20.0, 10.0), dropoff=(20.0, 20.0), priority=3),
    ]

    first = assign(tasks, vehicles)
    second = assign(tasks, vehicles)
    assert first == second
    assert set(first) == {"v1", "v2"}
    assigned = [task for bucket in first.values() for task in bucket]
    assert sorted(task.id for task in assigned) == ["t1", "t2", "t3"]
    # 高优先级先派；t1 派给最近的 v1，t3 派给原地待命的 v2，t2 再回 v1
    assert [task.id for task in first["v1"]] == ["t1", "t2"]
    assert [task.id for task in first["v2"]] == ["t3"]


def test_zone_lock_mutual_exclusion_and_release() -> None:
    """两车争同一区域只有一车成功；持有者释放后另一车可获取。"""
    locks = ZoneLock(zones={"junction": {1, 2}})
    coord = FleetCoordinator()

    assert locks.request("V1", "junction") is True
    assert locks.request("V1", "junction") is True  # 同车可重入
    assert locks.request("V2", "junction") is False
    assert locks.holder("junction") == "V1"

    blocked, reason = coord.should_wait("V2", "junction", locks)
    assert blocked is True and "V1" in reason
    assert coord.should_wait("V1", "junction", locks) == (False, "")
    # 也可以传区域内的节点 id
    assert coord.should_wait("V2", 2, locks)[0] is True

    assert locks.release("V2", "junction") is False  # 非持有者不能释放
    assert locks.release("V1", "junction") is True
    assert locks.holder("junction") is None
    assert locks.request("V2", "junction") is True
    assert coord.should_wait("V1", "junction", locks)[0] is True


def test_deadlock_detection_and_resolution() -> None:
    """两车互等 -> 检出该环；低优先级让行后环被打断。"""
    coord = FleetCoordinator()
    wait_graph = {"V1": ["V2"], "V2": ["V1"]}

    cycles = coord.detect_deadlock(wait_graph)
    assert cycles == [["V1", "V2"]]

    decision = coord.resolve_deadlock(cycles, {"V1": 5, "V2": 1})
    assert decision == {"V1": "hold", "V2": "yield"}
    yielders = {v for v, action in decision.items() if action == "yield"}
    assert yielders == {"V2"}
    assert all(action == "hold" for v, action in decision.items() if v not in yielders)

    # 让行方 V2 不再等待后，等待图无环
    assert coord.detect_deadlock({"V1": ["V2"], "V2": []}) == []


def test_delivery_state_machine_normal_and_replan() -> None:
    """正常交付序列 + 两处异常重规划（取货前 / 送货前）。"""
    steps = [
        ({"state": TO_PICKUP}, TO_PICKUP),
        ({"state": TO_PICKUP, "arrived": True}, LOADING),
        ({"state": LOADING, "load_done": True}, TO_DROPOFF),
        ({"state": TO_DROPOFF, "arrived": True}, UNLOADING),
        ({"state": UNLOADING, "unload_done": True}, DONE),
        ({"state": DONE}, DONE),
    ]
    for state_input, expected in steps:
        assert delivery_step(state_input) == expected

    # 送货途中受阻 -> REPLAN -> 回到送货阶段
    state = delivery_step({"state": TO_DROPOFF, "blocked": True})
    assert state == REPLAN
    assert delivery_step({"state": state, "resume": TO_DROPOFF}) == TO_DROPOFF

    # 取货前受阻 -> REPLAN -> 回到取货阶段
    assert delivery_step({"state": TO_PICKUP, "blocked": True}) == REPLAN
    assert delivery_step({"state": REPLAN, "resume": TO_PICKUP}) == TO_PICKUP

    with pytest.raises(ValueError):
        delivery_step({"state": "BOGUS"})


def test_graph_set_closed_and_neighbors() -> None:
    """set_closed 支持单条有向边和整节点出边；neighbors 只返回未封闭邻居。"""
    g = _graph()
    assert set(g.neighbors(1)) == {0, 2, 4}

    g.set_closed((1, 2), True)
    assert 2 not in g.neighbors(1)
    g.set_closed((1, 2), False)
    assert 2 in g.neighbors(1)

    g.set_closed(1, True)  # 封闭节点 1 的全部出边
    assert g.neighbors(1) == []
    g.set_closed(1, False)
    assert set(g.neighbors(1)) == {0, 2, 4}
