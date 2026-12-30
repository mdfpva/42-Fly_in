"""Command-line integration tests."""

from __future__ import annotations

import io
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

from fly_in.cli import main

ROOT = Path(__file__).resolve().parents[1]
LINEAR_MAP = ROOT / "maps/easy/01_linear_path.txt"


class CliTests(unittest.TestCase):
    """Check exit codes, canonical output, visual mode, and error text."""

    def test_default_output_is_only_movement_lines(self) -> None:
        """Standard output follows the required movement format."""
        output = io.StringIO()
        with redirect_stdout(output):
            code = main([str(LINEAR_MAP)])
        self.assertEqual(code, 0)
        self.assertEqual(
            output.getvalue().splitlines(),
            [
                "D2-waypoint1",
                "D1-waypoint1 D2-waypoint2",
                "D1-waypoint2 D2-goal",
                "D1-goal",
            ],
        )

    def test_visual_mode_renders_colors_and_state(self) -> None:
        """Visual mode prints turns, colored moves, and zone occupancy."""
        output = io.StringIO()
        with redirect_stdout(output):
            code = main(["--visual", str(LINEAR_MAP)])
        self.assertEqual(code, 0)
        rendered = output.getvalue()
        self.assertIn("Turn 1", rendered)
        self.assertIn("Movements:", rendered)
        self.assertIn("Zones:", rendered)
        self.assertIn("\033[", rendered)

    def test_no_color_visual_mode_strips_ansi(self) -> None:
        """The no-color flag keeps visual state readable without escapes."""
        output = io.StringIO()
        with redirect_stdout(output):
            code = main(["--visual", "--no-color", str(LINEAR_MAP)])
        self.assertEqual(code, 0)
        rendered = output.getvalue()
        self.assertIn("Turn 4", rendered)
        self.assertNotIn("\033[", rendered)

    def test_missing_and_invalid_maps_report_errors(self) -> None:
        """CLI failures are clear, non-zero, and written to stderr."""
        error = io.StringIO()
        with redirect_stderr(error):
            code = main([str(ROOT / "missing.txt")])
        self.assertEqual(code, 1)
        self.assertIn("Error: cannot read", error.getvalue())
        with tempfile.TemporaryDirectory() as directory:
            bad_path = Path(directory) / "bad.txt"
            bad_path.write_text("nb_drones: 0\n", encoding="utf-8")
            error = io.StringIO()
            with redirect_stderr(error):
                code = main([str(bad_path)])
            self.assertEqual(code, 1)
            self.assertIn("line 1", error.getvalue())
            self.assertIn("positive integer", error.getvalue())

    def test_unsolvable_map_reports_clean_error(self) -> None:
        """A disconnected map exits cleanly instead of crashing."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "disconnected.txt"
            path.write_text(
                "nb_drones: 1\n"
                "start_hub: s 0 0\n"
                "end_hub: e 2 0\n",
                encoding="utf-8",
            )
            error = io.StringIO()
            with redirect_stderr(error):
                code = main([str(path)])
        self.assertEqual(code, 1)
        self.assertIn("no route", error.getvalue())


if __name__ == "__main__":
    unittest.main()
