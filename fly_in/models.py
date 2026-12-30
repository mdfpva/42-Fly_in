"""Typed domain models for the Fly-In network."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Iterable


class ZoneRole(str, Enum):
    """Structural role of a zone in a map."""

    START = "start_hub"
    END = "end_hub"
    HUB = "hub"


class ZoneKind(str, Enum):
    """Movement behavior attached to a zone."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"


@dataclass(frozen=True)
class Zone:
    """A graph vertex with coordinates, rules, and a visual color."""

    name: str
    x: int
    y: int
    kind: ZoneKind
    color: str | None
    capacity: int | None
    role: ZoneRole

    @property
    def is_start(self) -> bool:
        """Return whether this is the unique starting hub."""
        return self.role is ZoneRole.START

    @property
    def is_end(self) -> bool:
        """Return whether this is the unique destination hub."""
        return self.role is ZoneRole.END

    @property
    def is_unbounded(self) -> bool:
        """Return whether occupancy is unlimited for this zone."""
        return self.role in (ZoneRole.START, ZoneRole.END)

    @property
    def entry_time(self) -> int:
        """Return the number of turns needed to enter this zone."""
        if self.kind is ZoneKind.RESTRICTED:
            return 2
        return 1


@dataclass(frozen=True)
class Connection:
    """An undirected, capacity-limited link between two zones."""

    name: str
    first: str
    second: str
    capacity: int

    def other(self, zone_name: str) -> str:
        """Return the endpoint opposite to ``zone_name``."""
        if zone_name == self.first:
            return self.second
        if zone_name == self.second:
            return self.first
        raise ValueError(
            f"zone '{zone_name}' is not part of connection '{self.name}'"
        )

    def connects(self, first: str, second: str) -> bool:
        """Return whether this connection links the two given zones."""
        return {self.first, self.second} == {first, second}


class Network:
    """Indexed graph containing all zones, links, and drone count."""

    def __init__(
        self,
        nb_drones: int,
        zones: Iterable[Zone],
        connections: Iterable[Connection],
    ) -> None:
        """Index zones and build undirected adjacency lists."""
        self.nb_drones = nb_drones
        zone_list = list(zones)
        connection_list = list(connections)
        self.zones: dict[str, Zone] = {
            zone.name: zone for zone in zone_list
        }
        self.connections: tuple[Connection, ...] = tuple(connection_list)
        self._connections_by_name: dict[str, Connection] = {
            connection.name: connection for connection in connection_list
        }
        self._connections_by_key: dict[tuple[str, str], Connection] = {}
        self._adjacency: dict[str, list[tuple[str, Connection]]] = {
            zone.name: [] for zone in zone_list
        }
        for connection in connection_list:
            key = self._connection_key(connection.first, connection.second)
            self._connections_by_key[key] = connection
            self._adjacency[connection.first].append(
                (connection.second, connection)
            )
            self._adjacency[connection.second].append(
                (connection.first, connection)
            )

    @staticmethod
    def _connection_key(first: str, second: str) -> tuple[str, str]:
        """Return an orientation-independent lookup key for two zones."""
        return (first, second) if first < second else (second, first)

    @property
    def zone_names(self) -> tuple[str, ...]:
        """Return zone names in declaration order."""
        return tuple(self.zones)

    @property
    def start_zone(self) -> Zone:
        """Return the unique starting zone."""
        for zone in self.zones.values():
            if zone.is_start:
                return zone
        raise ValueError("network has no start zone")

    @property
    def end_zone(self) -> Zone:
        """Return the unique destination zone."""
        for zone in self.zones.values():
            if zone.is_end:
                return zone
        raise ValueError("network has no end zone")

    def get_zone(self, name: str) -> Zone:
        """Return a zone by name."""
        return self.zones[name]

    def connection_between(
        self, first: str, second: str
    ) -> Connection | None:
        """Return the connection between two zones, if it exists."""
        key = self._connection_key(first, second)
        return self._connections_by_key.get(key)

    def get_connection(self, name: str) -> Connection:
        """Return a connection using its declared name."""
        return self._connections_by_name[name]

    def adjacency(
        self, zone_name: str
    ) -> tuple[tuple[str, Connection], ...]:
        """Return neighboring zones and their shared connections."""
        return tuple(self._adjacency[zone_name])
