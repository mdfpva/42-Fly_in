"""Weighted pathfinding built directly on the domain graph."""

from __future__ import annotations

import heapq
from dataclasses import dataclass

from fly_in.models import Connection, Network, ZoneKind


@dataclass(frozen=True)
class Route:
    """A simple route from a source zone to a destination zone."""

    zones: tuple[str, ...]
    connections: tuple[Connection, ...]
    turns: int
    preference_cost: int


class RouteFinder:
    """Find capacity-agnostic routes using Dijkstra's algorithm."""

    def __init__(self, network: Network) -> None:
        """Bind the finder to a validated network."""
        self._network = network

    def shortest_route(
        self, start: str | None = None, end: str | None = None
    ) -> Route | None:
        """Return the route minimizing turns, then path preference."""
        source = start if start is not None else self._network.start_zone.name
        target = end if end is not None else self._network.end_zone.name
        best: dict[str, tuple[int, int]] = {source: (0, 0)}
        previous: dict[str, tuple[str, Connection]] = {}
        heap: list[tuple[int, int, tuple[str, ...], str]] = [
            (0, 0, (source,), source)
        ]
        while heap:
            turns, preference, path, current = heapq.heappop(heap)
            if best.get(current) != (turns, preference):
                continue
            if current == target:
                return self._build_route(path, previous, turns, preference)
            for neighbor, connection in self._network.adjacency(current):
                zone = self._network.get_zone(neighbor)
                if zone.kind is ZoneKind.BLOCKED:
                    continue
                next_turns = turns + zone.entry_time
                next_preference = preference + self._preference_cost(
                    zone.kind
                )
                candidate = (next_turns, next_preference)
                known = best.get(neighbor)
                if known is not None and candidate >= known:
                    continue
                best[neighbor] = candidate
                previous[neighbor] = (current, connection)
                heapq.heappush(
                    heap,
                    (
                        next_turns,
                        next_preference,
                        path + (neighbor,),
                        neighbor,
                    ),
                )
        return None

    def minimum_turns(self, start: str, end: str) -> int | None:
        """Return the minimum theoretical turns from start to end."""
        route = self.shortest_route(start, end)
        return None if route is None else route.turns

    @staticmethod
    def _preference_cost(kind: ZoneKind) -> int:
        """Encourage priority zones and discourage restricted detours."""
        if kind is ZoneKind.PRIORITY:
            return 1
        if kind is ZoneKind.NORMAL:
            return 4
        if kind is ZoneKind.RESTRICTED:
            return 20
        return 10_000

    def _build_route(
        self,
        path: tuple[str, ...],
        previous: dict[str, tuple[str, Connection]],
        turns: int,
        preference_cost: int,
    ) -> Route:
        """Reconstruct the immutable route from Dijkstra predecessors."""
        connections: list[Connection] = []
        for index in range(1, len(path)):
            node = path[index]
            parent, connection = previous[node]
            if parent != path[index - 1]:
                raise ValueError("inconsistent route reconstruction")
            connections.append(connection)
        return Route(
            zones=path,
            connections=tuple(connections),
            turns=turns,
            preference_cost=preference_cost,
        )
