"""Dijkstra route-finder tests."""

from __future__ import annotations

import unittest

from fly_in.parser import MapParser
from fly_in.routing import RouteFinder


class RoutingTests(unittest.TestCase):
    """Check weighted preference, turn costs, and blocked vertices."""

    def test_priority_path_wins_tie_break(self) -> None:
        """A priority route is preferred when turn costs are equal."""
        network = MapParser().parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: normal 1 0\n"
            "hub: fast 1 1 [zone=priority]\n"
            "end_hub: e 2 0\n"
            "connection: s-normal\n"
            "connection: normal-e\n"
            "connection: s-fast\n"
            "connection: fast-e\n"
        )
        route = RouteFinder(network).shortest_route()
        self.assertIsNotNone(route)
        assert route is not None
        self.assertEqual(route.turns, 2)
        self.assertEqual(route.zones, ("s", "fast", "e"))

    def test_restricted_route_costs_two_turns(self) -> None:
        """Entry time includes the extra restricted turn."""
        network = MapParser().parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: tunnel 1 0 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-tunnel\n"
            "connection: tunnel-e\n"
        )
        route = RouteFinder(network).shortest_route()
        self.assertIsNotNone(route)
        assert route is not None
        self.assertEqual(route.turns, 3)

    def test_blocked_and_unreachable_routes_return_none(self) -> None:
        """Blocked vertices are skipped and disconnected graphs fail."""
        network = MapParser().parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: wall 1 0 [zone=blocked]\n"
            "hub: island 1 1\n"
            "end_hub: e 2 0\n"
            "connection: s-wall\n"
            "connection: wall-e\n"
            "connection: wall-island\n"
        )
        finder = RouteFinder(network)
        self.assertIsNone(finder.shortest_route())
        self.assertIsNone(finder.minimum_turns("s", "e"))


if __name__ == "__main__":
    unittest.main()
