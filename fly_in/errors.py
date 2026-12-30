"""Domain-specific exceptions used across the application."""


class FlyInError(Exception):
    """Base class for all expected Fly-In failures."""


class MapParseError(FlyInError):
    """Raised when a map file is malformed."""

    def __init__(self, message: str, line: int | None = None) -> None:
        """Store an optional source line alongside the error message."""
        self.line = line
        prefix = f"line {line}: " if line is not None else ""
        super().__init__(f"{prefix}{message}")


class UnsolvableMapError(FlyInError):
    """Raised when a valid map has no feasible route to the goal."""


class SimulationError(FlyInError):
    """Raised when a planned simulation violates a movement rule."""
