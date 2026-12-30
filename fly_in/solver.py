"""Optimal time-expanded flow planner for the Fly-In simulation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from fly_in.errors import SimulationError, UnsolvableMapError
from fly_in.flow import EdgeHandle, FlowNetwork
from fly_in.models import Connection, Network, ZoneKind
from fly_in.routing import Route, RouteFinder
from fly_in.simulation import (
    Movement,
    SimulationEngine,
    SimulationResult,
)


@dataclass(frozen=True)
class SolveOutcome:
    """Completed schedule together with its validated simulation."""

    schedule: tuple[tuple[Movement, ...], ...]
    simulation: SimulationResult
    optimal: bool


@dataclass
class _GateData:
    """Metadata for one connection-capacity gate at one turn."""

    connection: Connection
    turn: int
    input_node: int
    output_node: int
    entries: dict[str, EdgeHandle]
    exits: dict[str, EdgeHandle]


class _ExtractionError(Exception):
    """Internal failure while reconstructing a schedule from flow."""


class _TimeExpandedNetwork:
    """Time-expanded max-flow model of simultaneous drone movement."""

    def __init__(self, network: Network, horizon: int, weighted: bool) -> None:
        """Build the complete network for the requested turn horizon."""
        self.network = network
        self.horizon = horizon
        self._weighted = weighted
        self.flow = FlowNetwork()
        self.source = self.flow.add_node()
        self.sink = self.flow.add_node()
        self._zone_in: dict[tuple[str, int], int] = {}
        self._zone_out: dict[tuple[str, int], int] = {}
        self._gates: list[_GateData] = []
        self._entry_info: dict[EdgeHandle, tuple[_GateData, str]] = {}
        self._exit_info: dict[EdgeHandle, tuple[_GateData, str]] = {}
        self._allocate_zone_nodes()
        self._build_zone_edges()
        self._build_gate_edges()

    @property
    def gates(self) -> tuple[_GateData, ...]:
        """Return all connection gate metadata objects."""
        return tuple(self._gates)

    @property
    def entry_info(
        self,
    ) -> dict[EdgeHandle, tuple[_GateData, str]]:
        """Return entry-edge origin metadata for extraction."""
        return self._entry_info

    @property
    def exit_info(
        self,
    ) -> dict[EdgeHandle, tuple[_GateData, str]]:
        """Return exit-edge destination metadata for extraction."""
        return self._exit_info

    def _allocate_zone_nodes(self) -> None:
        """Create split input/output vertices for every zone and layer."""
        for layer in range(self.horizon + 1):
            for name in self.network.zone_names:
                self._zone_in[(name, layer)] = self.flow.add_node()
                self._zone_out[(name, layer)] = self.flow.add_node()

    def _build_zone_edges(self) -> None:
        """Add source, sink, occupancy capacity, and waiting arcs."""
        start_name = self.network.start_zone.name
        end_name = self.network.end_zone.name
        self.flow.add_edge(
            self.source,
            self._zone_in[(start_name, 0)],
            self.network.nb_drones,
        )
        for layer in range(self.horizon + 1):
            for name in self.network.zone_names:
                zone = self.network.get_zone(name)
                capacity = (
                    zone.capacity
                    if zone.capacity is not None
                    else self.network.nb_drones
                )
                self.flow.add_edge(
                    self._zone_in[(name, layer)],
                    self._zone_out[(name, layer)],
                    max(capacity, 0),
                )
        for layer in range(self.horizon):
            for name in self.network.zone_names:
                zone = self.network.get_zone(name)
                if zone.is_end:
                    continue
                self.flow.add_edge(
                    self._zone_out[(name, layer)],
                    self._zone_in[(name, layer + 1)],
                    self.network.nb_drones,
                )
        for layer in range(1, self.horizon + 1):
            self.flow.add_edge(
                self._zone_out[(end_name, layer)],
                self.sink,
                self.network.nb_drones,
            )

    def _build_gate_edges(self) -> None:
        """Create shared connection gates and directional movement arcs."""
        for turn in range(1, self.horizon + 1):
            for connection in self.network.connections:
                self._build_one_gate(connection, turn)

    def _build_one_gate(
        self, connection: Connection, turn: int
    ) -> None:
        """Create one gate and both possible movement directions."""
        gate_in = self.flow.add_node()
        gate_out = self.flow.add_node()
        self.flow.add_edge(gate_in, gate_out, connection.capacity)
        gate = _GateData(
            connection=connection,
            turn=turn,
            input_node=gate_in,
            output_node=gate_out,
            entries={},
            exits={},
        )
        self._gates.append(gate)
        directions = (
            (connection.first, connection.second),
            (connection.second, connection.first),
        )
        for origin_name, destination_name in directions:
            origin = self.network.get_zone(origin_name)
            destination = self.network.get_zone(destination_name)
            if origin.is_end or destination.kind is ZoneKind.BLOCKED:
                continue
            arrival_layer = (
                turn + 1
                if destination.kind is ZoneKind.RESTRICTED
                else turn
            )
            if arrival_layer > self.horizon:
                continue
            entry = self.flow.add_edge(
                self._zone_out[(origin_name, turn - 1)],
                gate_in,
                self.network.nb_drones,
            )
            exit_edge = self.flow.add_edge(
                gate_out,
                self._zone_in[(destination_name, arrival_layer)],
                self.network.nb_drones,
                self._movement_cost(destination.kind),
            )
            gate.entries[origin_name] = entry
            gate.exits[destination_name] = exit_edge
            self._entry_info[entry] = (gate, origin_name)
            self._exit_info[exit_edge] = (gate, destination_name)

    def _movement_cost(self, kind: ZoneKind) -> int:
        """Return the secondary cost used to prefer priority routes."""
        if not self._weighted:
            return 0
        if kind is ZoneKind.PRIORITY:
            return 1
        if kind is ZoneKind.NORMAL:
            return 4
        if kind is ZoneKind.RESTRICTED:
            return 20
        return 1_000

    def max_flow_units(self) -> int:
        """Return max flow up to the fleet size."""
        return self.flow.max_flow(
            self.source, self.sink, self.network.nb_drones
        )

    def min_cost_units(self) -> int:
        """Route the fleet with minimum secondary path cost."""
        sent, _ = self.flow.min_cost_max_flow(
            self.source, self.sink, self.network.nb_drones
        )
        return sent

    def extract_schedule(self) -> tuple[tuple[Movement, ...], ...]:
        """Decompose the final flow into one valid track per drone."""
        outgoing: dict[int, list[EdgeHandle]] = {}
        remaining: dict[EdgeHandle, int] = {}
        for node in range(self.flow.node_count):
            for handle, amount in self.flow.outgoing_with_flow(node):
                remaining[handle] = amount
                outgoing.setdefault(node, []).append(handle)
        gates_by_output = {
            gate.output_node: gate for gate in self._gates
        }
        actions: dict[int, dict[int, Movement]] = {
            drone_id: {}
            for drone_id in range(1, self.network.nb_drones + 1)
        }
        for drone_id in range(1, self.network.nb_drones + 1):
            self._trace_one_path(
                drone_id,
                outgoing,
                remaining,
                gates_by_output,
                actions[drone_id],
            )
        if any(amount != 0 for amount in remaining.values()):
            raise _ExtractionError("unused flow remains after decomposition")
        return self._actions_to_schedule(actions)

    def _trace_one_path(
        self,
        drone_id: int,
        outgoing: dict[int, list[EdgeHandle]],
        remaining: dict[EdgeHandle, int],
        gates_by_output: dict[int, _GateData],
        actions: dict[int, Movement],
    ) -> None:
        """Trace one source-to-sink unit, pairing gate entries and exits."""
        node = self.source
        pending: tuple[_GateData, str] | None = None
        steps = 0
        step_limit = 8 * (
            (self.horizon + 1) * (len(self.network.zones) + 1)
        )
        while node != self.sink:
            steps += 1
            if steps > step_limit:
                raise _ExtractionError("flow path exceeded safety limit")
            gate = gates_by_output.get(node)
            if gate is not None:
                if pending is None or pending[0] is not gate:
                    raise _ExtractionError("gate exit without entry")
                origin = pending[1]
                handle, destination, rank = self._select_exit(
                    gate,
                    origin,
                    outgoing.get(node, []),
                    remaining,
                )
                self._record_gate_action(
                    drone_id,
                    gate,
                    origin,
                    destination,
                    rank,
                    actions,
                )
                pending = None
            else:
                handle = self._select_any(
                    outgoing.get(node, []), remaining
                )
                if handle in self._exit_info:
                    _, destination = self._exit_info[handle]
                    raise _ExtractionError(
                        f"unexpected direct gate exit to {destination}"
                    )
                entry = self._entry_info.get(handle)
                if entry is not None:
                    if pending is not None:
                        raise _ExtractionError("nested gate entry")
                    pending = entry
            target = self.flow.target_of(handle)
            remaining[handle] -= 1
            node = target

    @staticmethod
    def _select_any(
        handles: Sequence[EdgeHandle],
        remaining: dict[EdgeHandle, int],
    ) -> EdgeHandle:
        """Pick any edge that still carries positive flow."""
        for handle in handles:
            if remaining.get(handle, 0) > 0:
                return handle
        raise _ExtractionError("no outgoing flow at a vertex")

    def _select_exit(
        self,
        gate: _GateData,
        origin: str,
        handles: Sequence[EdgeHandle],
        remaining: dict[EdgeHandle, int],
    ) -> tuple[EdgeHandle, str, int]:
        """Prefer a real crossing, then harmless same-layer self flow."""
        ranked: list[tuple[int, str, EdgeHandle]] = []
        for handle in handles:
            if remaining.get(handle, 0) <= 0:
                continue
            _, destination = self._exit_info[handle]
            destination_zone = self.network.get_zone(destination)
            arrival = gate.turn + (
                1 if destination_zone.kind is ZoneKind.RESTRICTED else 0
            )
            expected = gate.turn + destination_zone.entry_time - 1
            if destination != origin and arrival == expected:
                rank = 0
            elif destination == origin and arrival == gate.turn:
                rank = 1
            else:
                rank = 2
            ranked.append((rank, destination, handle))
        if not ranked:
            raise _ExtractionError("gate lacks an available exit")
        ranked.sort(key=lambda item: (item[0], item[1]))
        rank, destination, handle = ranked[0]
        return handle, destination, rank

    def _record_gate_action(
        self,
        drone_id: int,
        gate: _GateData,
        origin: str,
        destination: str,
        rank: int,
        actions: dict[int, Movement],
    ) -> None:
        """Store a movement or a repaired self-wait for one drone."""
        if rank != 0:
            return
        destination_zone = self.network.get_zone(destination)
        starts_transit = destination_zone.kind is ZoneKind.RESTRICTED
        movement = Movement(
            drone_id=drone_id,
            origin=origin,
            destination=destination,
            connection=gate.connection,
            starts_transit=starts_transit,
        )
        if gate.turn in actions:
            raise _ExtractionError("duplicate move for one drone and turn")
        actions[gate.turn] = movement
        if starts_transit:
            arrival_turn = gate.turn + 1
            if arrival_turn in actions:
                raise _ExtractionError(
                    "transit arrival conflicts with another action"
                )
            actions[arrival_turn] = Movement(
                drone_id=drone_id,
                origin=None,
                destination=destination,
                connection=gate.connection,
                starts_transit=False,
            )

    def _actions_to_schedule(
        self, actions: dict[int, dict[int, Movement]]
    ) -> tuple[tuple[Movement, ...], ...]:
        """Convert per-drone actions to sorted per-turn movement lists."""
        last_turn = 0
        for drone_actions in actions.values():
            if drone_actions:
                last_turn = max(last_turn, max(drone_actions))
        schedule: list[tuple[Movement, ...]] = []
        for turn in range(1, last_turn + 1):
            movements: list[Movement] = []
            for drone_id in sorted(actions):
                movement = actions[drone_id].get(turn)
                if movement is not None:
                    movements.append(movement)
            schedule.append(tuple(movements))
        return tuple(schedule)


class FlowSolver:
    """Find a minimum-turn valid schedule for a parsed map."""

    def __init__(self, network: Network) -> None:
        """Bind the solver to a validated network."""
        self._network = network
        self._finder = RouteFinder(network)
        self._engine = SimulationEngine(network)

    def solve(self) -> SolveOutcome:
        """Compute and validate an optimal schedule, with safe fallback."""
        route = self._finder.shortest_route()
        if route is None:
            start = self._network.start_zone.name
            end = self._network.end_zone.name
            raise UnsolvableMapError(
                f"no route from '{start}' to '{end}' avoiding blocked zones"
            )
        horizon = self._find_optimal_horizon(route.turns)
        schedule = self._solve_for_horizon(horizon)
        if schedule is not None:
            try:
                result = self._engine.run(schedule)
                return SolveOutcome(schedule, result, optimal=True)
            except SimulationError:
                pass
        fallback = self._build_fallback_schedule(route)
        result = self._engine.run(fallback)
        return SolveOutcome(fallback, result, optimal=False)

    def _find_optimal_horizon(self, lower_bound: int) -> int:
        """Binary-search the smallest feasible number of turns."""
        upper_limit = max(lower_bound, 1) * self._network.nb_drones
        if self._is_feasible(lower_bound):
            return lower_bound
        low = lower_bound
        high = lower_bound * 2
        while high <= upper_limit and not self._is_feasible(high):
            low = high
            high *= 2
        if high > upper_limit:
            high = upper_limit
            if not self._is_feasible(high):
                raise UnsolvableMapError(
                    "no valid schedule exists for the requested fleet"
                )
        while high - low > 1:
            middle = (low + high) // 2
            if self._is_feasible(middle):
                high = middle
            else:
                low = middle
        return high

    def _is_feasible(self, horizon: int) -> bool:
        """Return whether all drones can arrive within the horizon."""
        expanded = _TimeExpandedNetwork(
            self._network, horizon, weighted=False
        )
        return expanded.max_flow_units() == self._network.nb_drones

    def _solve_for_horizon(
        self, horizon: int
    ) -> tuple[tuple[Movement, ...], ...] | None:
        """Build a weighted min-cost flow and extract its schedule."""
        try:
            expanded = _TimeExpandedNetwork(
                self._network, horizon, weighted=True
            )
            sent = expanded.min_cost_units()
            if sent != self._network.nb_drones:
                return None
            return expanded.extract_schedule()
        except (_ExtractionError, RuntimeError, ValueError):
            return None

    def _build_fallback_schedule(
        self, route: Route
    ) -> tuple[tuple[Movement, ...], ...]:
        """Serialize drones one-by-one for a guaranteed valid schedule."""
        turns: list[list[Movement]] = []
        offset = 0
        for drone_id in range(1, self._network.nb_drones + 1):
            origin = route.zones[0]
            current_turn = offset
            for index, connection in enumerate(route.connections):
                destination = route.zones[index + 1]
                zone = self._network.get_zone(destination)
                start_turn = current_turn + 1
                while len(turns) < start_turn:
                    turns.append([])
                if zone.kind is ZoneKind.RESTRICTED:
                    turns[start_turn - 1].append(
                        Movement(
                            drone_id,
                            origin,
                            destination,
                            connection,
                            True,
                        )
                    )
                    arrival_turn = start_turn + 1
                    while len(turns) < arrival_turn:
                        turns.append([])
                    turns[arrival_turn - 1].append(
                        Movement(
                            drone_id,
                            None,
                            destination,
                            connection,
                            False,
                        )
                    )
                    current_turn = arrival_turn
                else:
                    turns[start_turn - 1].append(
                        Movement(
                            drone_id,
                            origin,
                            destination,
                            connection,
                            False,
                        )
                    )
                    current_turn = start_turn
                origin = destination
            offset = current_turn
        schedule: list[tuple[Movement, ...]] = []
        for movements in turns:
            ordered = tuple(
                sorted(movements, key=lambda item: item.drone_id)
            )
            schedule.append(ordered)
        return tuple(schedule)
