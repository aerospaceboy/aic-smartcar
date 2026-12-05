"""离线多车协同：路网规划、任务分配、区域互斥、死锁检测与交付状态机。

本模块是**纯离线实现**（标准库 + math），不连接仿真器、不调用 metacar、
不读取官方地图，也不假设任何官方多车通信接口。真实多车场景恢复后，
只需把本模块的数据来源（路网 / 任务 / 车辆状态 / 区域占用）替换为
场景接口，算法层可原样复用。

算法取舍：
  - Dijkstra：无启发，作为最短路基准；跳过 ``closed=True`` 的边。
  - A*：同一套搜索 + 启发函数，默认用「按最短路比例缩放的欧氏距离」，
    保证可采纳/一致，因此结果与 Dijkstra 相同但扩展更少；调用方可传自定义 ``h``。
  - 任务分配：按优先级降序 + 最近取货点贪心，位置随交付推进；全部依赖
    显式排序与 id 平局规则，输出可复现。
  - 区域互斥：ZoneLock 只做「同区域同一时刻一车」的授权，不涉及车道级预约。
  - 死锁：在「车辆 -> 被等待车辆」等待图上 DFS 找环，再按优先级让
    环内最低优先级车辆 yield。
  - 交付状态机：TO_PICKUP -> LOADING -> TO_DROPOFF -> UNLOADING -> DONE，
    任一阶段被阻断进入 REPLAN，重规划完成后按 ``resume`` 回到原阶段。
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from heapq import heappop, heappush
from typing import Any, Callable, Hashable, Iterable, Mapping, Sequence

Node = Hashable
Edge = tuple[Node, float, bool]  # (邻居节点, 边长, 是否封闭)


# ---------------------------------------------------------------- 路网 / 最短路


@dataclass
class Graph:
    """有向带权路网。

    由 ``{"nodes": {id: (x, y)}, "edges": {id: [(nbr_id, weight, closed)]}}``
    构建（见 :meth:`from_dict`）。``closed=True`` 的边不参与最短路。
    """

    nodes: dict[Node, tuple[float, float]]
    edges: dict[Node, list[Edge]] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Graph":
        nodes: dict[Node, tuple[float, float]] = {}
        for node_id, xy in data["nodes"].items():
            nodes[node_id] = (float(xy[0]), float(xy[1]))
        edges: dict[Node, list[Edge]] = {}
        for src, items in data.get("edges", {}).items():
            if src not in nodes:
                raise ValueError(f"边起点 {src!r} 不在 nodes 中")
            out: list[Edge] = []
            for nbr, weight, closed in items:
                if nbr not in nodes:
                    raise ValueError(f"边终点 {nbr!r} 不在 nodes 中")
                if weight < 0:
                    raise ValueError(f"边 {src!r}->{nbr!r} 权重为负: {weight}")
                out.append((nbr, float(weight), bool(closed)))
            edges[src] = out
        return cls(nodes=nodes, edges=edges)

    def neighbors(self, node: Node) -> list[Node]:
        """当前可通行（未封闭）的邻居节点。"""
        return [nbr for nbr, _w, closed in self.edges.get(node, ()) if not closed]

    def set_closed(self, edge: Node | tuple[Node, Node], closed: bool = True) -> None:
        """封闭/开放边。

        ``edge`` 可以是：
          - ``(u, v)``：只改有向边 ``u -> v``；
          - 节点 ``u``：改 ``u`` 的全部出边。
        """
        try:
            is_node_key = edge in self.edges
        except TypeError:  # list 等不可哈希的 pair
            is_node_key = False
        if is_node_key:  # 节点 key：改该节点全部出边
            self.edges[edge] = [(nbr, w, closed) for nbr, w, _ in self.edges[edge]]
            return
        if isinstance(edge, (tuple, list)) and len(edge) == 2:
            u, v = edge
            found = False
            new_edges: list[Edge] = []
            for nbr, w, _c in self.edges.get(u, ()):
                if nbr == v:
                    new_edges.append((nbr, w, closed))
                    found = True
                else:
                    new_edges.append((nbr, w, _c))
            if found:
                self.edges[u] = new_edges
                return
        raise KeyError(f"未知边: {edge!r}")


def _safe_euclid_heuristic(graph: Graph, goal: Node) -> Callable[[Node], float]:
    """按最短路比例缩放的欧氏距离，保证可采纳且一致。

    若所有边长都恰为欧氏距离，比例因子为 1；若某些边比欧氏距离短，
    统一缩小启发值，宁可退化也不高估。坐标仅来自本地路网，非官方地图。
    """
    scale = 1.0
    for u, out in graph.edges.items():
        ux, uy = graph.nodes[u]
        for v, w, _closed in out:
            vx, vy = graph.nodes[v]
            d = math.hypot(vx - ux, vy - uy)
            if d > 0.0:
                scale = min(scale, w / d)
    gx, gy = graph.nodes[goal]

    def h(node: Node) -> float:
        x, y = graph.nodes[node]
        return scale * math.hypot(x - gx, y - gy)

    return h


def _search(
    graph: Graph,
    start: Node,
    goal: Node,
    h: Callable[[Node], float] | None = None,
    respect_closed: bool = True,
) -> tuple[list[Node], float] | None:
    """A*/Dijkstra 共用搜索。``h=None`` 用安全欧氏启发，``h=lambda _: 0`` 即 Dijkstra。"""
    if start not in graph.nodes or goal not in graph.nodes:
        return None
    if start == goal:
        return [start], 0.0
    heuristic = h if h is not None else _safe_euclid_heuristic(graph, goal)
    counter = itertools.count()
    heap: list[tuple[float, float, int, Node]] = [
        (heuristic(start), 0.0, next(counter), start)
    ]
    best: dict[Node, float] = {start: 0.0}
    parent: dict[Node, Node] = {}
    settled: set[Node] = set()
    while heap:
        _f, g, _tie, u = heappop(heap)
        if u in settled:
            continue
        if u == goal:
            path = [u]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return path, g
        settled.add(u)
        for v, weight, closed in graph.edges.get(u, ()):
            if respect_closed and closed:
                continue
            ng = g + weight
            if ng < best.get(v, math.inf):
                best[v] = ng
                parent[v] = u
                heappush(heap, (ng + heuristic(v), ng, next(counter), v))
    return None


def dijkstra(graph: Graph, start: Node, goal: Node) -> tuple[list[Node], float] | None:
    """最短路（跳过封闭边），返回 ``(path, cost)`` 或 ``None``。"""
    return _search(graph, start, goal, h=lambda _node: 0.0, respect_closed=True)


def astar(
    graph: Graph,
    start: Node,
    goal: Node,
    h: Callable[[Node], float] | None = None,
) -> tuple[list[Node], float] | None:
    """A*（跳过封闭边）。``h`` 可采纳时结果与 :func:`dijkstra` 一致。"""
    return _search(graph, start, goal, h=h, respect_closed=True)


def _uses_closed_edge(graph: Graph, path: Sequence[Node]) -> bool:
    for u, v in zip(path, path[1:]):
        if any(nbr == v and closed for nbr, _w, closed in graph.edges.get(u, ())):
            return True
    return False


# ---------------------------------------------------------------- 任务分配


@dataclass(frozen=True)
class Task:
    id: str
    pickup: tuple[float, float]
    dropoff: tuple[float, float]
    priority: int = 0


def assign(
    tasks: Sequence[Task], vehicles: Mapping[Any, tuple[float, float]]
) -> dict[Any, list[Task]]:
    """按优先级降序 + 最近取货点贪心分配，返回 ``{vehicle_id: [Task, ...]}``。

    - 车辆位置随任务推进更新为上一个任务的 dropoff（简化：忽略途中耗时）；
    - 平局规则：任务按 ``(-priority, str(id))``，车辆按 ``(距离, str(id))``，
      因此相同输入必得相同输出；
    - 每个任务恰好分配一次；无车但仍有任务时抛 ``ValueError``。
    """
    if tasks and not vehicles:
        raise ValueError("有任务但没有可用车辆")
    positions = {vid: (float(xy[0]), float(xy[1])) for vid, xy in vehicles.items()}
    result: dict[Any, list[Task]] = {vid: [] for vid in positions}
    for task in sorted(tasks, key=lambda t: (-t.priority, str(t.id))):
        vid = min(
            positions,
            key=lambda v: (math.dist(positions[v], task.pickup), str(v)),
        )
        result[vid].append(task)
        positions[vid] = (float(task.dropoff[0]), float(task.dropoff[1]))
    return result


# ---------------------------------------------------------------- 区域互斥


@dataclass
class ZoneLock:
    """互斥区域授权：同一区域同一时刻只允许一辆车持有。

    ``zones`` 声明区域名 -> 节点集合，仅用于 ``zone_for`` 的节点归属查询；
    ``request`` 不要求区域预先声明（未声明的名字按独立区域处理）。
    """

    zones: dict[str, set[Node]] = field(default_factory=dict)
    _holders: dict[str, Any] = field(default_factory=dict, init=False)

    def request(self, vehicle: Any, zone: str) -> bool:
        """申请区域。空闲或本车已持有则成功；被其他车持有则失败。"""
        holder = self._holders.get(zone)
        if holder is None or holder == vehicle:
            self._holders[zone] = vehicle
            return True
        return False

    def release(self, vehicle: Any, zone: str) -> bool:
        """释放区域；只有当前持有者能释放，成功返回 ``True``。"""
        if self._holders.get(zone) != vehicle:
            return False
        del self._holders[zone]
        return True

    def holder(self, zone: str) -> Any | None:
        return self._holders.get(zone)

    def zone_for(self, node: Node) -> str | None:
        for name, members in self.zones.items():
            if node in members:
                return name
        return None


# ---------------------------------------------------------------- 死锁检测 / 化解


def _canonical_cycle(cycle: list[Any]) -> list[Any]:
    """把环旋转到以最小 id 开头，保证输出可复现。"""
    i = min(range(len(cycle)), key=lambda k: str(cycle[k]))
    return cycle[i:] + cycle[:i]


def detect_deadlock(wait_graph: Mapping[Any, Iterable[Any]]) -> list[list[Any]]:
    """在「车辆 -> 其等待的车辆」图上用 DFS 找所有环。

    返回环列表；每个环是节点列表（不重复首节点），已旋转到最小 id 开头。
    """
    color: dict[Any, int] = {}  # 0=未访问(缺省), 1=在栈中, 2=已完成
    cycles: list[list[Any]] = []
    seen: set[tuple[Any, ...]] = set()
    stack: list[Any] = []

    def visit(u: Any) -> None:
        color[u] = 1
        stack.append(u)
        for v in sorted(wait_graph.get(u, ()), key=str):
            state = color.get(v, 0)
            if state == 0:
                visit(v)
            elif state == 1:
                cycle = _canonical_cycle(stack[stack.index(v) :])
                key = tuple(cycle)
                if key not in seen:
                    seen.add(key)
                    cycles.append(cycle)
        stack.pop()
        color[u] = 2

    for root in sorted(wait_graph, key=str):
        if color.get(root, 0) == 0:
            visit(root)
    return cycles


def resolve_deadlock(
    cycles: Iterable[Iterable[Any]],
    priority: Mapping[Any, int] | Callable[[Any], int],
) -> dict[Any, str]:
    """按优先级化解环：每个环内最低优先级车辆 ``yield``，其余 ``hold``。

    优先级数值越大越优先；平局时 id 字符串较小者让行（确定性）。
    """
    rank: Callable[[Any], int]
    if callable(priority):
        rank = priority
    else:
        rank = lambda vehicle: priority.get(vehicle, 0)  # noqa: E731
    decision: dict[Any, str] = {}
    for cycle in cycles:
        members = list(cycle)
        if not members:
            continue
        yielder = min(members, key=lambda v: (rank(v), str(v)))
        for vehicle in members:
            decision.setdefault(vehicle, "hold")
        decision[yielder] = "yield"
    return decision


# ---------------------------------------------------------------- 交付状态机

TO_PICKUP = "TO_PICKUP"
LOADING = "LOADING"
TO_DROPOFF = "TO_DROPOFF"
UNLOADING = "UNLOADING"
DONE = "DONE"
REPLAN = "REPLAN"

DELIVERY_STATES = (TO_PICKUP, LOADING, TO_DROPOFF, UNLOADING, DONE, REPLAN)


def delivery_step(state_machine_input: Mapping[str, Any]) -> str:
    """单步交付状态迁移。

    输入字段：
      - ``state``：当前状态（必填）；
      - ``blocked``：True 时进入 ``REPLAN``（任一未完成阶段）；
      - ``resume``：``REPLAN`` 完成后的目标阶段（``TO_PICKUP``/``TO_DROPOFF``，
        默认 ``TO_PICKUP``）；
      - ``arrived``：到达取货点/卸货点；
      - ``load_done`` / ``unload_done``：装卸完成。
    """
    state = state_machine_input.get("state")
    if state not in DELIVERY_STATES:
        raise ValueError(f"未知交付状态: {state!r}")
    if state == DONE:
        return DONE
    if state_machine_input.get("blocked"):
        return REPLAN
    if state == REPLAN:
        resume = state_machine_input.get("resume", TO_PICKUP)
        if resume not in (TO_PICKUP, TO_DROPOFF):
            raise ValueError(f"REPLAN 只能回到取货/送货阶段: {resume!r}")
        return resume
    if state == TO_PICKUP:
        return LOADING if state_machine_input.get("arrived") else TO_PICKUP
    if state == LOADING:
        return TO_DROPOFF if state_machine_input.get("load_done") else LOADING
    if state == TO_DROPOFF:
        return UNLOADING if state_machine_input.get("arrived") else TO_DROPOFF
    return DONE if state_machine_input.get("unload_done") else UNLOADING


# ---------------------------------------------------------------- 协调器


@dataclass
class RoutePlan:
    """一次规划结果。``path=None`` 表示不可达，``cost=inf``。"""

    path: list[Node] | None
    cost: float
    replanned: bool


class FleetCoordinator:
    """多车协调：规划、区域等待、死锁检测/化解、交付状态机。"""

    def plan(self, vehicle: Any, start: Node, goal: Node, graph: Graph) -> RoutePlan:
        """A* 规划；若「不考虑封路的最短路」穿越了封闭边，则标记 ``replanned``。

        实际返回的路径始终跳过封闭边（:func:`_search` 的默认行为），
        因此封路后会自动走可行绕行路线。
        """
        ideal = _search(graph, start, goal, h=lambda _node: 0.0, respect_closed=False)
        actual = _search(graph, start, goal, respect_closed=True)
        replanned = ideal is not None and _uses_closed_edge(graph, ideal[0])
        if actual is None:
            return RoutePlan(path=None, cost=math.inf, replanned=replanned)
        return RoutePlan(path=actual[0], cost=actual[1], replanned=replanned)

    def should_wait(
        self, vehicle: Any, next_zone: str | Node, locks: ZoneLock
    ) -> tuple[bool, str]:
        """下一区域被其他车占用时返回 ``(True, 原因)``，否则 ``(False, "")``。

        ``next_zone`` 可以是区域名，也可以是区域内的节点 id。
        """
        zone = next_zone
        if zone not in locks.zones and locks.holder(zone) is None:
            zone = locks.zone_for(next_zone)
        if zone is None:
            return False, ""
        holder = locks.holder(zone)
        if holder is None or holder == vehicle:
            return False, ""
        return True, f"区域 {zone} 被 {holder} 占用"

    def detect_deadlock(self, wait_graph: Mapping[Any, Iterable[Any]]) -> list[list[Any]]:
        return detect_deadlock(wait_graph)

    def resolve_deadlock(
        self,
        cycles: Iterable[Iterable[Any]],
        priority: Mapping[Any, int] | Callable[[Any], int],
    ) -> dict[Any, str]:
        return resolve_deadlock(cycles, priority)

    def delivery_step(self, state_machine_input: Mapping[str, Any]) -> str:
        return delivery_step(state_machine_input)
