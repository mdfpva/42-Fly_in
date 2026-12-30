"""Strict parser for the Fly-In map file format."""

from __future__ import annotations

import re
from pathlib import Path

from fly_in.errors import MapParseError
from fly_in.models import (
    Connection,
    Network,
    Zone,
    ZoneKind,
    ZoneRole,
)

_ZONE_LINE = re.compile(
    r"^(?P<name>[^\s\-\[\]]+)\s+"
    r"(?P<x>[+-]?\d+)\s+"
    r"(?P<y>[+-]?\d+)"
    r"(?:\s+(?P<meta>\[[^\]]*\]))?$"
)
_CONNECTION_LINE = re.compile(
    r"^(?P<names>[^\s\[\]]+)"
    r"(?:\s+(?P<meta>\[[^\]]*\]))?$"
)
_COLOR_VALUE = re.compile(r"^[^\s\[\]=,]+$")
_POSITIVE_INTEGER = re.compile(r"^\d+$")

_ZONE_DIRECTIVES: dict[str, ZoneRole] = {
    "start_hub": ZoneRole.START,
    "end_hub": ZoneRole.END,
    "hub": ZoneRole.HUB,
}
_ZONE_METADATA = frozenset({"zone", "color", "max_drones"})
_CONNECTION_METADATA = frozenset({"max_link_capacity"})


class MapParser:
    """Parse map text or files into validated :class:`Network` objects."""

    def parse_file(self, path: Path) -> Network:
        """Read and parse a map file with context-managed I/O."""
        try:
            with path.open("r", encoding="utf-8") as handle:
                content = handle.read()
        except (OSError, UnicodeError) as exc:
            raise MapParseError(f"cannot read '{path}': {exc}") from exc
        return self.parse_text(content)

    def parse_text(self, content: str) -> Network:
        """Parse map content, rejecting the first structural error found."""
        nb_drones: int | None = None
        zones: list[Zone] = []
        zone_names: set[str] = set()
        connections: list[Connection] = []
        connection_keys: set[tuple[str, str]] = set()
        start_count = 0
        end_count = 0
        last_line = 0

        for line_no, raw_line in enumerate(content.splitlines(), start=1):
            last_line = line_no
            line = raw_line.split("#", 1)[0].strip()
            if not line:
                continue
            directive, separator, payload = line.partition(":")
            if not separator:
                raise MapParseError(
                    "expected '<directive>: <value>'", line_no
                )
            directive = directive.strip()
            payload = payload.strip()

            if directive == "nb_drones":
                if nb_drones is not None:
                    raise MapParseError(
                        "nb_drones may only be defined once", line_no
                    )
                nb_drones = self._parse_positive_integer(
                    payload, "nb_drones", line_no
                )
                continue

            if nb_drones is None:
                raise MapParseError(
                    "nb_drones must be defined before zones and connections",
                    line_no,
                )

            if directive in _ZONE_DIRECTIVES:
                role = _ZONE_DIRECTIVES[directive]
                zone = self._parse_zone(payload, role, line_no)
                if zone.name in zone_names:
                    raise MapParseError(
                        f"duplicate zone name '{zone.name}'", line_no
                    )
                if role is ZoneRole.START:
                    start_count += 1
                    if start_count > 1:
                        raise MapParseError(
                            "only one start_hub is allowed", line_no
                        )
                elif role is ZoneRole.END:
                    end_count += 1
                    if end_count > 1:
                        raise MapParseError(
                            "only one end_hub is allowed", line_no
                        )
                zone_names.add(zone.name)
                zones.append(zone)
                continue

            if directive == "connection":
                connection = self._parse_connection(
                    payload, zone_names, connection_keys, line_no
                )
                connections.append(connection)
                connection_keys.add(
                    Network._connection_key(
                        connection.first, connection.second
                    )
                )
                continue

            raise MapParseError(
                f"unknown directive '{directive}'", line_no
            )

        if nb_drones is None:
            raise MapParseError(
                "missing required nb_drones declaration", max(last_line, 1)
            )
        if start_count != 1:
            raise MapParseError(
                f"expected exactly one start_hub, found {start_count}",
                max(last_line, 1),
            )
        if end_count != 1:
            raise MapParseError(
                f"expected exactly one end_hub, found {end_count}",
                max(last_line, 1),
            )
        return Network(nb_drones, zones, connections)

    def _parse_zone(
        self, payload: str, role: ZoneRole, line_no: int
    ) -> Zone:
        """Parse one zone declaration and its optional metadata."""
        match = _ZONE_LINE.fullmatch(payload)
        if match is None:
            raise MapParseError(
                "expected '<name> <x> <y> [metadata]' for zone", line_no
            )
        metadata = self._parse_metadata(
            match.group("meta"), _ZONE_METADATA, line_no
        )
        kind = ZoneKind.NORMAL
        if "zone" in metadata:
            raw_kind = metadata["zone"]
            try:
                kind = ZoneKind(raw_kind)
            except ValueError as exc:
                raise MapParseError(
                    f"invalid zone type '{raw_kind}'", line_no
                ) from exc
        color = metadata.get("color")
        if color is not None and _COLOR_VALUE.fullmatch(color) is None:
            raise MapParseError(f"invalid color value '{color}'", line_no)
        capacity: int | None = 1
        if "max_drones" in metadata:
            parsed_capacity = self._parse_positive_integer(
                metadata["max_drones"], "max_drones", line_no
            )
            capacity = (
                None if role in (ZoneRole.START, ZoneRole.END)
                else parsed_capacity
            )
        elif role in (ZoneRole.START, ZoneRole.END):
            capacity = None
        return Zone(
            name=match.group("name"),
            x=int(match.group("x")),
            y=int(match.group("y")),
            kind=kind,
            color=color,
            capacity=capacity,
            role=role,
        )

    def _parse_connection(
        self,
        payload: str,
        known_zones: set[str],
        known_keys: set[tuple[str, str]],
        line_no: int,
    ) -> Connection:
        """Parse a connection declaration and validate both endpoints."""
        match = _CONNECTION_LINE.fullmatch(payload)
        if match is None:
            raise MapParseError(
                "expected '<zone1>-<zone2> [metadata]' for connection",
                line_no,
            )
        names = match.group("names")
        parts = names.split("-")
        if len(parts) != 2 or not parts[0] or not parts[1]:
            raise MapParseError(
                "connection must contain exactly two zone names separated "
                "by '-'",
                line_no,
            )
        first, second = parts
        if first == second:
            raise MapParseError(
                "a connection cannot link a zone to itself", line_no
            )
        for endpoint in (first, second):
            if endpoint not in known_zones:
                raise MapParseError(
                    f"unknown zone '{endpoint}' in connection", line_no
                )
        key = Network._connection_key(first, second)
        if key in known_keys:
            raise MapParseError(
                f"duplicate connection '{first}-{second}'", line_no
            )
        metadata = self._parse_metadata(
            match.group("meta"), _CONNECTION_METADATA, line_no
        )
        capacity = 1
        if "max_link_capacity" in metadata:
            capacity = self._parse_positive_integer(
                metadata["max_link_capacity"],
                "max_link_capacity",
                line_no,
            )
        return Connection(
            name=names,
            first=first,
            second=second,
            capacity=capacity,
        )

    def _parse_metadata(
        self,
        raw_metadata: str | None,
        allowed_keys: frozenset[str],
        line_no: int,
    ) -> dict[str, str]:
        """Parse bracketed key=value metadata tokens."""
        if raw_metadata is None:
            return {}
        inner = raw_metadata[1:-1].strip()
        if not inner:
            return {}
        if "[" in inner or "]" in inner:
            raise MapParseError("malformed metadata block", line_no)
        result: dict[str, str] = {}
        for token in inner.split():
            if token.count("=") != 1:
                raise MapParseError(
                    f"expected key=value metadata, got '{token}'", line_no
                )
            key, value = token.split("=", 1)
            if not key or not value:
                raise MapParseError(
                    f"incomplete metadata entry '{token}'", line_no
                )
            if key not in allowed_keys:
                raise MapParseError(
                    f"unknown metadata key '{key}'", line_no
                )
            if key in result:
                raise MapParseError(
                    f"duplicate metadata key '{key}'", line_no
                )
            result[key] = value
        return result

    def _parse_positive_integer(
        self, raw_value: str, field_name: str, line_no: int
    ) -> int:
        """Parse a strictly positive base-10 integer."""
        if _POSITIVE_INTEGER.fullmatch(raw_value) is None:
            raise MapParseError(
                f"{field_name} must be a positive integer", line_no
            )
        value = int(raw_value)
        if value <= 0:
            raise MapParseError(
                f"{field_name} must be a positive integer", line_no
            )
        return value
