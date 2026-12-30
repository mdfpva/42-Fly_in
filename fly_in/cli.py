"""Command-line interface for the Fly-In simulator."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Sequence

from fly_in.errors import FlyInError
from fly_in.parser import MapParser
from fly_in.solver import FlowSolver
from fly_in.visualizer import TerminalVisualizer


class FlyInCLI:
    """Parse arguments, execute a map, and present clean diagnostics."""

    def build_parser(self) -> argparse.ArgumentParser:
        """Create the argument parser for the application."""
        parser = argparse.ArgumentParser(
            prog="fly_in",
            description=(
                "Route and simulate a fleet of drones through a Fly-In map."
            ),
        )
        parser.add_argument(
            "map_file",
            type=Path,
            help="path to the map file to simulate",
        )
        parser.add_argument(
            "--visual",
            action="store_true",
            help="render colored turns, movements, and zone states",
        )
        parser.add_argument(
            "--no-color",
            action="store_true",
            help="disable ANSI colors in visual mode",
        )
        parser.add_argument(
            "--version",
            action="version",
            version="fly_in 1.0.0",
        )
        return parser

    def run(self, argv: Sequence[str] | None = None) -> int:
        """Run the CLI, converting expected failures into clear errors."""
        parser = self.build_parser()
        args = parser.parse_args(argv)
        try:
            network = MapParser().parse_file(args.map_file)
            outcome = FlowSolver(network).solve()
            if args.visual:
                visualizer = TerminalVisualizer(
                    network, use_color=not args.no_color
                )
                visualizer.print_result(outcome.simulation)
            else:
                for line in outcome.simulation.lines:
                    print(line)
            return 0
        except FlyInError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 1
        except BrokenPipeError:
            return 0
        except Exception as exc:  # pragma: no cover - defensive CLI boundary
            print(f"Error: unexpected failure: {exc}", file=sys.stderr)
            return 1


def main(argv: Sequence[str] | None = None) -> int:
    """Delegate the command entrypoint to the application object."""
    return FlyInCLI().run(argv)


if __name__ == "__main__":
    raise SystemExit(main())
