"""Deterministic turn engine and strict simulation validator."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from fly_in.errors import SimulationError
from fly_in.models import Connection, Network, ZoneKind


@dataclass(frozen=True)
class Movement:
    """One explicit drone movement during a simulation turn."""

    drone_id: int
    origin: str | None
    destination: str
    connection: Connection
    starts_transit: bool

    @property
    def target(self) -> str:
        """Return the token target shown in simulation output."""
        if self.starts_transit:
            return self.connection.name
        return self.destination

    @property
    def token(self) -> str:
        """Return the formatted movement token for this turn."""
        return f"D{self.drone_id}-{self.target}"


@dataclass(frozen=True)
class TurnSnapshot:
    """State captured after one turn, including visual-friendly indices."""

    turn: int
    tokens: tuple[str, ...]
    zones: dict[str, tuple[int, ...]]
    transit: dict[str, tuple[int, ...]]


@dataclass(frozen=True)
class SimulationResult:
    """Validated sequence of turns produced by the simulation engine."""

    turns: tuple[TurnSnapshot, ...]
    delivered_at: dict[int, int]

    @property
    def turn_count(self) -> int:
        """Return the total number of simulated turns."""
        return len(self.turns)

    @property
    def lines(self) -> tuple[str, ...]:
        """Return the canonical movement output lines."""
        return tuple(" ".join(turn.tokens) for turn in self.turns)


@dataclass
class _DroneState:
    """Mutable position of one drone during validation."""

    zone: str | None
    transit_destination: str | None = None
    transit_connection: Connection | None = None
    delivered: bool = False


class SimulationEngine:
    """Validate and replay complete schedules turn by turn."""

    def __init__(self, network: Network) -> None:
        """Prepare the engine for a network."""
        self._network = network

    def run(
        self, schedule: Sequence[Sequence[Movement]]
    ) -> SimulationResult:
        """Execute a schedule while enforcing all capacity and timing rules."""
        start = self._network.start_zone.name
        states: dict[int, _DroneState] = {
            drone_id: _DroneState(zone=start)
            for drone_id in range(1, self._network.nb_drones + 1)
        }
        snapshots: list[TurnSnapshot] = []
        delivered_at: dict[int, int] = {}

        for turn_number, movements in enumerate(schedule, start=1):
            active = [
                drone_id
                for drone_id, state in states.items()
                if not state.delivered
            ]
            if not active:
                if movements:
                    raise SimulationError(
                        f"turn {turn_number}: drones already delivered"
                    )
                raise SimulationError(
                    f"turn {turn_number}: schedule continues after delivery"
                )
            by_drone = self._index_movements(movements, states, turn_number)
            self._validate_mandatory_arrivals(
                by_drone, states, turn_number
            )
            self._validate_zone_moves(by_drone, states, turn_number)
            self._apply_capacity_and_timing(
                by_drone, states, turn_number
            )
            self._advance_states(
                by_drone, states, delivered_at, turn_number
            )
            snapshots.append(
                self._snapshot(turn_number, movements, states)
            )

        remaining = [
            drone_id
            for drone_id, state in states.items()
            if not state.delivered
        ]
        if remaining:
            raise SimulationError(
                "schedule ended before all drones reached the goal; "
                f"missing: {self._format_ids(remaining)}"
            )
        return SimulationResult(tuple(snapshots), delivered_at)

    def _index_movements(
        self,
        movements: Sequence[Movement],
        states: dict[int, _DroneState],
        turn_number: int,
    ) -> dict[int, Movement]:
        """Index movements by drone and reject malformed duplicates."""
        by_drone: dict[int, Movement] = {}
        for movement in movements:
            drone_id = movement.drone_id
            if drone_id not in states:
                raise SimulationError(
                    f"turn {turn_number}: unknown drone D{drone_id}"
                )
            state = states[drone_id]
            if state.delivered:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} was already delivered"
                )
            if drone_id in by_drone:
                raise SimulationError(
                    f"turn {turn_number}: multiple moves for D{drone_id}"
                )
            by_drone[drone_id] = movement
        return by_drone

    def _validate_mandatory_arrivals(
        self,
        by_drone: dict[int, Movement],
        states: dict[int, _DroneState],
        turn_number: int,
    ) -> None:
        """Force every in-transit drone to land on the current turn."""
        for drone_id, state in states.items():
            if state.delivered or state.zone is not None:
                continue
            movement = by_drone.get(drone_id)
            if movement is None:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} must arrive from "
                    "restricted transit"
                )
            if movement.starts_transit:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} cannot start another "
                    "transit while in flight"
                )
            if movement.origin is not None:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} transit arrival must "
                    "not declare a zone origin"
                )
            if movement.destination != state.transit_destination:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} must arrive at "
                    f"'{state.transit_destination}'"
                )
            if state.transit_connection is None:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} has no transit link"
                )
            if movement.connection != state.transit_connection:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} used the wrong "
                    "connection to arrive"
                )

    def _validate_zone_moves(
        self,
        by_drone: dict[int, Movement],
        states: dict[int, _DroneState],
        turn_number: int,
    ) -> None:
        """Validate moves initiated by drones currently inside a zone."""
        for drone_id, movement in by_drone.items():
            state = states[drone_id]
            if state.zone is None:
                continue
            if movement.origin != state.zone:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} is at '{state.zone}', "
                    f"not '{movement.origin}'"
                )
            if movement.destination not in self._network.zones:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} targets unknown zone "
                    f"'{movement.destination}'"
                )
            expected = self._network.connection_between(
                state.zone, movement.destination
            )
            if expected is None or expected != movement.connection:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} did not use the "
                    f"connection between '{state.zone}' and "
                    f"'{movement.destination}'"
                )
            destination = self._network.get_zone(movement.destination)
            if destination.kind is ZoneKind.BLOCKED:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} entered blocked zone "
                    f"'{destination.name}'"
                )
            if destination.kind is ZoneKind.RESTRICTED:
                if not movement.starts_transit:
                    raise SimulationError(
                        f"turn {turn_number}: D{drone_id} needs two turns to "
                        f"enter restricted zone '{destination.name}'"
                    )
            elif movement.starts_transit:
                raise SimulationError(
                    f"turn {turn_number}: D{drone_id} cannot start transit "
                    f"toward non-restricted zone '{destination.name}'"
                )

    def _apply_capacity_and_timing(
        self,
        by_drone: dict[int, Movement],
        states: dict[int, _DroneState],
        turn_number: int,
    ) -> None:
        """Check simultaneous occupancy, link loads, and zone capacity."""
        zone_counts: dict[str, int] = {
            name: 0 for name in self._network.zones
        }
        transit_counts: dict[str, int] = {}
        for state in states.values():
            if state.delivered:
                continue
            if state.zone is not None:
                zone_counts[state.zone] += 1
            elif state.transit_connection is not None:
                name = state.transit_connection.name
                transit_counts[name] = transit_counts.get(name, 0) + 1
        for name, count in transit_counts.items():
            connection = self._network.get_connection(name)
            if count > connection.capacity:
                raise SimulationError(
                    f"turn {turn_number}: connection '{name}' exceeded "
                    f"capacity {connection.capacity}"
                )

        outgoing = {name: 0 for name in self._network.zones}
        incoming = {name: 0 for name in self._network.zones}
        link_loads: dict[str, int] = {}
        for drone_id, movement in by_drone.items():
            state = states[drone_id]
            if state.zone is None:
                incoming[movement.destination] += 1
                continue
            outgoing[state.zone] += 1
            connection_name = movement.connection.name
            link_loads[connection_name] = (
                link_loads.get(connection_name, 0) + 1
            )
            if not movement.starts_transit:
                incoming[movement.destination] += 1

        for name, load in link_loads.items():
            connection = self._network.get_connection(name)
            if load > connection.capacity:
                raise SimulationError(
                    f"turn {turn_number}: connection '{name}' carried "
                    f"{load} drones (capacity {connection.capacity})"
                )

        for name, zone in self._network.zones.items():
            after = zone_counts[name] - outgoing[name] + incoming[name]
            if after < 0:
                raise SimulationError(
                    f"turn {turn_number}: negative occupancy at '{name}'"
                )
            if zone.capacity is not None and after > zone.capacity:
                raise SimulationError(
                    f"turn {turn_number}: zone '{name}' holds {after} drones "
                    f"(capacity {zone.capacity})"
                )

    def _advance_states(
        self,
        by_drone: dict[int, Movement],
        states: dict[int, _DroneState],
        delivered_at: dict[int, int],
        turn_number: int,
    ) -> None:
        """Apply all simultaneous movements to produce the next state."""
        for drone_id, state in states.items():
            if state.delivered:
                continue
            movement = by_drone.get(drone_id)
            if movement is None:
                continue
            destination = self._network.get_zone(movement.destination)
            if state.zone is None:
                state.transit_destination = None
                state.transit_connection = None
            elif movement.starts_transit:
                state.zone = None
                state.transit_destination = movement.destination
                state.transit_connection = movement.connection
                continue
            if destination.is_end:
                state.zone = None
                state.delivered = True
                delivered_at[drone_id] = turn_number
            else:
                state.zone = movement.destination

    def _snapshot(
        self,
        turn_number: int,
        movements: Sequence[Movement],
        states: dict[int, _DroneState],
    ) -> TurnSnapshot:
        """Capture ordered output tokens and occupied-zone indices."""
        ordered = sorted(movements, key=lambda item: item.drone_id)
        tokens = tuple(movement.token for movement in ordered)
        zones: dict[str, list[int]] = {}
        transit: dict[str, list[int]] = {}
        for drone_id in sorted(states):
            state = states[drone_id]
            if state.delivered:
                continue
            if state.zone is not None:
                zones.setdefault(state.zone, []).append(drone_id)
            elif state.transit_connection is not None:
                transit.setdefault(
                    state.transit_connection.name, []
                ).append(drone_id)
        return TurnSnapshot(
            turn=turn_number,
            tokens=tokens,
            zones={
                name: tuple(ids) for name, ids in zones.items()
            },
            transit={
                name: tuple(ids) for name, ids in transit.items()
            },
        )

    @staticmethod
    def _format_ids(drone_ids: list[int]) -> str:
        """Format drone identifiers for error messages."""
        return ", ".join(f"D{drone_id}" for drone_id in drone_ids)
