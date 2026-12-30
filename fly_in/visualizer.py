"""Colored terminal rendering of simulation turns and zone states."""

from __future__ import annotations

import sys
from typing import TextIO

from fly_in.models import Network
from fly_in.simulation import SimulationResult

_RESET = "\033[0m"
_BOLD = "\033[1m"
_COLOR_CODES: dict[str, str] = {
    "black": "\033[30m",
    "red": "\033[31m",
    "green": "\033[32m",
    "yellow": "\033[33m",
    "blue": "\033[34m",
    "magenta": "\033[35m",
    "cyan": "\033[36m",
    "white": "\033[37m",
    "gray": "\033[90m",
    "grey": "\033[90m",
    "orange": "\033[38;5;208m",
    "brown": "\033[38;5;130m",
    "purple": "\033[38;5;93m",
    "gold": "\033[38;5;220m",
    "maroon": "\033[38;5;88m",
    "darkred": "\033[38;5;88m",
    "violet": "\033[38;5;141m",
    "crimson": "\033[38;5;161m",
    "lime": "\033[38;5;118m",
    "rainbow": "\033[38;5;39m",
}


class TerminalVisualizer:
    """Render turns using ANSI colors while keeping output readable."""

    def __init__(self, network: Network, use_color: bool = True) -> None:
        """Store the network and color preference."""
        self._network = network
        self._use_color = use_color

    def render(self, result: SimulationResult) -> tuple[str, ...]:
        """Return one rendered line per simulation turn."""
        lines: list[str] = []
        for snapshot in result.turns:
            lines.append(self._color(f"Turn {snapshot.turn}", _BOLD))
            movements = self._render_movements(snapshot.tokens)
            lines.append(f"  Movements: {movements}")
            state = self._render_state(snapshot.zones, snapshot.transit)
            lines.append(f"  Zones:     {state}")
        return tuple(lines)

    def print_result(
        self, result: SimulationResult, stream: TextIO | None = None
    ) -> None:
        """Write rendered turns to standard output or a given stream."""
        target = sys.stdout if stream is None else stream
        for line in self.render(result):
            print(line, file=target)

    def _render_movements(self, tokens: tuple[str, ...]) -> str:
        """Color movement tokens according to their target."""
        if not tokens:
            return "(all drones wait)"
        rendered: list[str] = []
        for token in tokens:
            target = token.split("-", 1)[1]
            zone = self._network.zones.get(target)
            if zone is not None:
                rendered.append(self._color_token(token, zone.color))
            else:
                rendered.append(self._color_token(token, "yellow"))
        return " ".join(rendered)

    def _render_state(
        self,
        zones: dict[str, tuple[int, ...]],
        transit: dict[str, tuple[int, ...]],
    ) -> str:
        """Render occupied zones and in-flight restricted crossings."""
        parts: list[str] = []
        for zone_name in self._network.zone_names:
            drones = zones.get(zone_name)
            if not drones:
                continue
            zone = self._network.get_zone(zone_name)
            ids = ",".join(f"D{item}" for item in drones)
            parts.append(self._color(f"{zone_name}[{ids}]", zone.color))
        for connection_name, drones in transit.items():
            ids = ",".join(f"D{item}" for item in drones)
            parts.append(f"{connection_name}({ids} in flight)")
        return " ".join(parts) if parts else "all delivered"

    def _color_token(self, token: str, color: str | None) -> str:
        """Apply a zone color to one movement token."""
        if color is None:
            return token
        return self._color(token, color)

    def _color(self, text: str, color: str | None) -> str:
        """Wrap text in an ANSI color code when coloring is enabled."""
        if not self._use_color or color is None:
            return text
        code = _COLOR_CODES.get(color.lower())
        if code is None:
            code = _COLOR_CODES["white"]
        return f"{code}{text}{_RESET}"
