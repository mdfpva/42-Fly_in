"""Typed residual network algorithms for max-flow and min-cost flow."""

from __future__ import annotations

import heapq
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class EdgeHandle:
    """Reference to a forward edge stored in a flow network."""

    source: int
    index: int


class _Edge:
    """Mutable residual edge with original capacity and integer cost."""

    __slots__ = ("to", "reverse", "capacity", "original", "cost")

    def __init__(
        self, to: int, reverse: int, capacity: int, cost: int
    ) -> None:
        self.to = to
        self.reverse = reverse
        self.capacity = capacity
        self.original = capacity
        self.cost = cost


class FlowNetwork:
    """Residual graph supporting Dinic max-flow and min-cost max-flow."""

    def __init__(self) -> None:
        """Create an empty graph."""
        self._graph: list[list[_Edge]] = []

    @property
    def node_count(self) -> int:
        """Return the number of allocated vertices."""
        return len(self._graph)

    def add_node(self) -> int:
        """Allocate and return a new vertex identifier."""
        self._graph.append([])
        return len(self._graph) - 1

    def add_edge(
        self, source: int, target: int, capacity: int, cost: int = 0
    ) -> EdgeHandle:
        """Add a directed edge and return its forward-edge handle."""
        if capacity < 0:
            raise ValueError("flow capacity cannot be negative")
        forward_index = len(self._graph[source])
        reverse_index = len(self._graph[target])
        self._graph[source].append(
            _Edge(target, reverse_index, capacity, cost)
        )
        self._graph[target].append(
            _Edge(source, forward_index, 0, -cost)
        )
        return EdgeHandle(source, forward_index)

    def flow_on(self, handle: EdgeHandle) -> int:
        """Return current net flow through a previously added edge."""
        edge = self._graph[handle.source][handle.index]
        return edge.original - edge.capacity

    def target_of(self, handle: EdgeHandle) -> int:
        """Return the destination vertex of an edge handle."""
        return self._graph[handle.source][handle.index].to

    def outgoing_with_flow(
        self, node: int
    ) -> tuple[tuple[EdgeHandle, int], ...]:
        """Return original forward edges at a node carrying positive flow."""
        result: list[tuple[EdgeHandle, int]] = []
        for index, edge in enumerate(self._graph[node]):
            if edge.original <= 0:
                continue
            flow = edge.original - edge.capacity
            if flow > 0:
                result.append((EdgeHandle(node, index), flow))
        return tuple(result)

    def max_flow(self, source: int, target: int, limit: int) -> int:
        """Compute an integral max-flow capped at ``limit`` using Dinic."""
        total = 0
        while total < limit:
            level = self._bfs_levels(source, target)
            if level is None:
                break
            cursor = [0] * self.node_count
            while total < limit:
                pushed = self._dfs(
                    source, target, limit - total, level, cursor
                )
                if pushed == 0:
                    break
                total += pushed
        return total

    def _bfs_levels(self, source: int, target: int) -> list[int] | None:
        """Build Dinic level graph and return None if sink is unreachable."""
        level = [-1] * self.node_count
        level[source] = 0
        queue: deque[int] = deque([source])
        while queue:
            node = queue.popleft()
            for edge in self._graph[node]:
                if edge.capacity <= 0 or level[edge.to] != -1:
                    continue
                level[edge.to] = level[node] + 1
                queue.append(edge.to)
        if level[target] == -1:
            return None
        return level

    def _dfs(
        self,
        node: int,
        target: int,
        pushed: int,
        level: list[int],
        cursor: list[int],
    ) -> int:
        """Send one blocking-flow augmentation along the level graph."""
        if node == target:
            return pushed
        while cursor[node] < len(self._graph[node]):
            edge = self._graph[node][cursor[node]]
            if edge.capacity > 0 and level[edge.to] == level[node] + 1:
                amount = self._dfs(
                    edge.to,
                    target,
                    min(pushed, edge.capacity),
                    level,
                    cursor,
                )
                if amount:
                    edge.capacity -= amount
                    self._graph[edge.to][edge.reverse].capacity += amount
                    return amount
            cursor[node] += 1
        return 0

    def min_cost_max_flow(
        self, source: int, target: int, limit: int
    ) -> tuple[int, int]:
        """Send up to ``limit`` units at minimum total integer cost."""
        node_count = self.node_count
        potential = [0] * node_count
        total_flow = 0
        total_cost = 0
        infinity = 10**18
        while total_flow < limit:
            distance = [infinity] * node_count
            previous_node = [-1] * node_count
            previous_edge = [-1] * node_count
            distance[source] = 0
            heap: list[tuple[int, int]] = [(0, source)]
            while heap:
                current_distance, node = heapq.heappop(heap)
                if current_distance != distance[node]:
                    continue
                for index, edge in enumerate(self._graph[node]):
                    if edge.capacity <= 0:
                        continue
                    reduced = (
                        edge.cost + potential[node] - potential[edge.to]
                    )
                    if reduced < 0:
                        raise RuntimeError("negative reduced cost detected")
                    candidate = current_distance + reduced
                    if candidate >= distance[edge.to]:
                        continue
                    distance[edge.to] = candidate
                    previous_node[edge.to] = node
                    previous_edge[edge.to] = index
                    heapq.heappush(heap, (candidate, edge.to))
            if distance[target] == infinity:
                break
            for node in range(node_count):
                if distance[node] < infinity:
                    potential[node] += distance[node]
            augment = limit - total_flow
            node = target
            while node != source:
                parent = previous_node[node]
                if parent == -1:
                    raise RuntimeError("broken min-cost predecessor chain")
                edge = self._graph[parent][previous_edge[node]]
                augment = min(augment, edge.capacity)
                node = parent
            node = target
            while node != source:
                parent = previous_node[node]
                edge = self._graph[parent][previous_edge[node]]
                edge.capacity -= augment
                self._graph[node][edge.reverse].capacity += augment
                total_cost += augment * edge.cost
                node = parent
            total_flow += augment
        return total_flow, total_cost
