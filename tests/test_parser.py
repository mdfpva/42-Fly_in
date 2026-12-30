"""Parser validation and metadata tests."""

from __future__ import annotations

import unittest
from pathlib import Path

from fly_in.errors import MapParseError
from fly_in.models import ZoneKind
from fly_in.parser import MapParser

ROOT = Path(__file__).resolve().parents[1]


class ParserTests(unittest.TestCase):
    """Exercise valid syntax, defaults, and strict error reporting."""

    def setUp(self) -> None:
        """Create a fresh parser for each test."""
        self.parser = MapParser()

    def test_all_shipped_maps_parse(self) -> None:
        """Every provided challenge map must be accepted."""
        paths = sorted((ROOT / "maps").rglob("*.txt"))
        self.assertEqual(len(paths), 10)
        for path in paths:
            with self.subTest(path=path):
                network = self.parser.parse_file(path)
                self.assertGreater(network.nb_drones, 0)
                self.assertTrue(network.start_zone.is_start)
                self.assertTrue(network.end_zone.is_end)

    def test_defaults_metadata_order_and_unbounded_ends(self) -> None:
        """Defaults, arbitrary tag order, and ignored end capacities work."""
        network = self.parser.parse_text(
            "nb_drones: 3\n"
            "start_hub: s 0 0 [max_drones=1 color=green]\n"
            "hub: p 1 0 [zone=priority max_drones=2 color=red]\n"
            "hub: n 1 1\n"
            "end_hub: e 2 0 [max_drones=1]\n"
            "connection: s-p [max_link_capacity=3]\n"
            "connection: p-n\n"
            "connection: n-e\n"
        )
        self.assertEqual(network.get_zone("s").capacity, None)
        self.assertEqual(network.get_zone("e").capacity, None)
        priority = network.get_zone("p")
        self.assertEqual(priority.kind, ZoneKind.PRIORITY)
        self.assertEqual(priority.capacity, 2)
        self.assertEqual(priority.color, "red")
        normal = network.get_zone("n")
        self.assertEqual(normal.kind, ZoneKind.NORMAL)
        self.assertEqual(normal.capacity, 1)
        self.assertIsNone(normal.color)
        link = network.connection_between("s", "p")
        self.assertIsNotNone(link)
        assert link is not None
        self.assertEqual(link.capacity, 3)
        self.assertEqual(network.get_connection("p-n").capacity, 1)

    def test_comments_blank_lines_and_inline_comments(self) -> None:
        """Comments may precede directives and follow map values."""
        self.parser.parse_text(
            "# header comment\n\n"
            "nb_drones: 1 # fleet\n"
            "start_hub: s 0 0 # base\n"
            "end_hub: e 1 0 [color=blue] # goal\n"
            "connection: s-e # direct\n"
        )

    def test_missing_or_unreadable_file_has_clear_error(self) -> None:
        """File errors are wrapped as domain parse errors."""
        with self.assertRaises(MapParseError) as context:
            self.parser.parse_file(ROOT / "does_not_exist.txt")
        self.assertIn("cannot read", str(context.exception))

    def test_invalid_maps_report_line_and_cause(self) -> None:
        """Malformed syntax and metadata fail with helpful messages."""
        start = (
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "end_hub: e 1 0\n"
        )
        cases: list[tuple[str, str]] = [
            ("", "missing required nb_drones"),
            ("nb_drones: 0\n" + start[len("nb_drones: 1\n"):],
             "nb_drones must be a positive integer"),
            ("nb_drones: abc\n", "nb_drones must be a positive integer"),
            ("nb_drones: 1\nnb_drones: 1\n", "only be defined once"),
            ("hub: a 0 0\n", "nb_drones must be defined before"),
            ("nb_drones: 1\nwat: x\n", "unknown directive"),
            ("nb_drones 1\n", "expected '<directive>: <value>'"),
            ("nb_drones: 1\nstart_hub: s 0 0\n", "end_hub"),
            ("nb_drones: 1\nend_hub: e 1 0\n", "start_hub"),
            (start + "start_hub: s2 2 2\n", "only one start_hub"),
            (start + "end_hub: e2 2 2\n", "only one end_hub"),
            (start + "hub: s 2 2\n", "duplicate zone name"),
            (start + "hub: bad-name 2 2\n", "expected '<name> <x> <y>"),
            (start + "hub: a 1.5 0\n", "expected '<name> <x> <y>"),
            (start + "hub: a 1 0 [zone=fast]\n", "invalid zone type"),
            (start + "hub: a 1 0 [max_drones=0]\n", "positive integer"),
            (start + "hub: a 1 0 [max_drones=-1]\n", "positive integer"),
            (start + "hub: a 1 0 [speed=2]\n", "unknown metadata key"),
            (start + "hub: a 1 0 [color=red color=blue]\n",
             "duplicate metadata key"),
            (start + "hub: a 1 0 [color]\n", "key=value"),
            (start + "hub: a 1 0 [color=red,blue]\n", "invalid color"),
            (start + "hub: a 1 0 [color=red] junk\n",
             "expected '<name> <x> <y>"),
            ("nb_drones: 1\nstart_hub: s 0 0 [max_drones=0]\n"
             "end_hub: e 1 0\n", "positive integer"),
            (start + "connection: s-unknown\n", "unknown zone"),
            (start + "connection: s-e\nconnection: e-s\n",
             "duplicate connection"),
            (start + "connection: s-s\n", "cannot link a zone to itself"),
            (start + "connection: s-e-extra\n", "exactly two zone names"),
            (start + "connection: s-e [max_link_capacity=0]\n",
             "positive integer"),
            (start + "connection: s-e [color=red]\n",
             "unknown metadata key"),
            ("nb_drones: 1\nstart_hub: s 0 0\n"
             "connection: s-e\nend_hub: e 1 0\n", "unknown zone 'e'"),
        ]
        for content, expected in cases:
            with self.subTest(expected=expected, content=content):
                with self.assertRaises(MapParseError) as context:
                    self.parser.parse_text(content)
                self.assertIn(expected, str(context.exception))
                self.assertIn("line ", str(context.exception))
                self.assertIsNotNone(context.exception.line)

    def test_disconnected_and_blocked_maps_are_parseable(self) -> None:
        """Connectivity problems belong to routing, not syntax errors."""
        disconnected = self.parser.parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: island 1 0\n"
            "end_hub: e 2 0\n"
            "connection: s-island\n"
        )
        self.assertIsNone(disconnected.connection_between("island", "e"))
        blocked = self.parser.parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=blocked]\n"
            "end_hub: e 2 0\n"
            "connection: s-x\n"
            "connection: x-e\n"
        )
        self.assertEqual(blocked.get_zone("x").kind, ZoneKind.BLOCKED)


if __name__ == "__main__":
    unittest.main()
