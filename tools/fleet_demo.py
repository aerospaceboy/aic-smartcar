"""离线多车协同演示：6 节点自造路网。

覆盖：A* 规划、封路自动重规划、双车区域互斥、等待图死锁检测与让行。

⚠️ **离线模拟，非官方场景**：路网/坐标/车辆均为演示自造，
不连接仿真器（不启动 SmartCar.exe / 不占用端口）、不读取官方地图、
不调用任何官方通信接口。仅供人工审查算法逻辑。

用法: python tools/fleet_demo.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aic.fleet import (  # noqa: E402
    FleetCoordinator,
    Graph,
    ZoneLock,
    astar,
    dijkstra,
)

# 3 -- 4 -- 5
# |    |    |
# 0 -- 1 -- 2
NODES = {
    0: (0.0, 0.0), 1: (10.0, 0.0), 2: (20.0, 0.0),
    3: (0.0, 10.0), 4: (10.0, 10.0), 5: (20.0, 10.0),
}
PAIRS = [(0, 1), (1, 2), (0, 3), (3, 4), (4, 5), (1, 4), (2, 5)]


def build_graph() -> Graph:
    edges: dict[int, list[tuple[int, float, bool]]] = {n: [] for n in NODES}
    for u, v in PAIRS:
        w = math.dist(NODES[u], NODES[v])
        edges[u].append((v, w, False))
        edges[v].append((u, w, False))
    return Graph.from_dict({"nodes": NODES, "edges": edges})


def fmt(path: list[int] | None) -> str:
    return " -> ".join(str(n) for n in path) if path else "无可行路径"


def main() -> int:
    print("=== 离线多车协同演示 ===")
    print("注意：离线模拟，非官方场景（自造 6 节点路网，不连接仿真器）")

    graph = build_graph()
    coord = FleetCoordinator()
    n_edges = sum(len(out) for out in graph.edges.values())
    print(f"路网: {len(graph.nodes)} 节点 / {n_edges} 条有向边\n")

    # [1] A* 与 Dijkstra 对照
    h = lambda n: math.dist(NODES[n], NODES[2])  # noqa: E731
    d = dijkstra(graph, 0, 2)
    a = astar(graph, 0, 2, h)
    assert d is not None and a is not None
    print(f"[1] A* 规划 0->2: {fmt(a[0])}  cost={a[1]:.1f}")
    print(f"    Dijkstra 对照: {fmt(d[0])}  cost={d[1]:.1f}  一致={d == a}\n")

    # [2] 封路 -> 自动重规划
    before = coord.plan("V1", 0, 2, graph)
    graph.set_closed((1, 2), True)
    graph.set_closed((2, 1), True)
    after = coord.plan("V1", 0, 2, graph)
    print(f"[2] 封路 1<->2 前: {fmt(before.path)}  cost={before.cost:.1f}  replanned={before.replanned}")
    print(f"    封路后重规划: {fmt(after.path)}  cost={after.cost:.1f}  replanned={after.replanned}")
    assert after.replanned and after.cost > before.cost
    print()

    # [3] 区域互斥（bridge 只允许一车）
    locks = ZoneLock(zones={"bridge": {1}})
    print("[3] 区域互斥 bridge={1}")
    first = locks.request("V1", "bridge")
    wait, reason = coord.should_wait("V2", "bridge", locks)
    print(f"    V1 申请: {'成功' if first else '失败'}")
    print(f"    V2 申请: 需等待={wait}（{reason}）")
    locks.release("V1", "bridge")
    second = locks.request("V2", "bridge")
    print(f"    V1 释放后 V2 申请: {'成功' if second else '失败'}，当前持有者={locks.holder('bridge')}")
    assert first and wait and second
    print()

    # [4] 等待图死锁检测 + 低优先级让行
    wait_graph = {"V1": ["V2"], "V2": ["V1"]}
    cycles = coord.detect_deadlock(wait_graph)
    decision = coord.resolve_deadlock(cycles, {"V1": 5, "V2": 1})
    print("[4] 死锁检测与让行")
    print(f"    等待图: V1->V2, V2->V1；检测到环={cycles}")
    print(f"    优先级 V1=5 / V2=1 -> {decision}（V2 让行，V1 保持）")
    assert cycles == [["V1", "V2"]]
    assert decision["V2"] == "yield" and decision["V1"] == "hold"

    print("\n=== 演示结束：全部断言通过（离线模拟，非官方场景） ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
