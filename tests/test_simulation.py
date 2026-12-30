"""Simulation engine capacity, timing, and rejection tests."""

from __future__ import annotations

import unittest

from fly_in.errors import SimulationError
from fly_in.models import Connection, Network
from fly_in.parser import MapParser
from fly_in.simulation import Movement, SimulationEngine


def _parse(content: str) -> Network:
    """Parse an inline test map."""
    return MapParser().parse_text(content)


def _link(network: Network, first: str, second: str) -> Connection:
    """Return a required connection for a test movement."""
    connection = network.connection_between(first, second)
    if connection is None:
        raise AssertionError(f"missing link {first}-{second}")
    return connection


class SimulationTests(unittest.TestCase):
    """Verify the simultaneous turn rules independently of the solver."""

    def test_simultaneous_column_moves(self) -> None:
        """A single-file column shifts forward in one turn."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: a 1 0\n"
            "end_hub: e 2 0\n"
            "connection: s-a\n"
            "connection: a-e\n"
        )
        first = _link(network, "s", "a")
        second = _link(network, "a", "e")
        result = SimulationEngine(network).run(
            [
                [Movement(2, "s", "a", first, False)],
                [
                    Movement(1, "s", "a", first, False),
                    Movement(2, "a", "e", second, False),
                ],
                [Movement(1, "a", "e", second, False)],
            ]
        )
        self.assertEqual(result.turn_count, 3)
        self.assertEqual(result.lines[0], "D2-a")
        self.assertEqual(result.delivered_at, {1: 3, 2: 2})

    def test_restricted_transit_and_arrival(self) -> None:
        """Restricted destinations take two turns with forced arrival."""
        network = _parse(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-x\n"
            "connection: x-e\n"
        )
        transit = _link(network, "s", "x")
        exit_link = _link(network, "x", "e")
        result = SimulationEngine(network).run(
            [
                [Movement(1, "s", "x", transit, True)],
                [Movement(1, None, "x", transit, False)],
                [Movement(1, "x", "e", exit_link, False)],
            ]
        )
        self.assertEqual(
            result.lines, ("D1-s-x", "D1-x", "D1-e")
        )
        self.assertEqual(result.turns[0].transit, {"s-x": (1,)})

    def test_restricted_link_reusable_on_arrival_turn(self) -> None:
        """An arrival frees the link for a new departure that same turn."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-x [max_link_capacity=1]\n"
            "connection: x-e\n"
        )
        transit = _link(network, "s", "x")
        exit_link = _link(network, "x", "e")
        result = SimulationEngine(network).run(
            [
                [Movement(1, "s", "x", transit, True)],
                [
                    Movement(1, None, "x", transit, False),
                    Movement(2, "s", "x", transit, True),
                ],
                [
                    Movement(1, "x", "e", exit_link, False),
                    Movement(2, None, "x", transit, False),
                ],
                [Movement(2, "x", "e", exit_link, False)],
            ]
        )
        self.assertEqual(result.turn_count, 4)

    def test_missing_restricted_arrival_is_rejected(self) -> None:
        """A drone in transit cannot silently wait on the connection."""
        network = _parse(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-x\n"
            "connection: x-e\n"
        )
        transit = _link(network, "s", "x")
        with self.assertRaises(SimulationError) as context:
            SimulationEngine(network).run(
                [[Movement(1, "s", "x", transit, True)], []]
            )
        self.assertIn("must arrive", str(context.exception))

    def test_zone_capacity_overflow_is_rejected(self) -> None:
        """Two drones cannot enter a capacity-one zone together."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: a 1 0 [max_drones=1]\n"
            "end_hub: e 2 0\n"
            "connection: s-a [max_link_capacity=2]\n"
            "connection: a-e\n"
        )
        link = _link(network, "s", "a")
        with self.assertRaises(SimulationError) as context:
            SimulationEngine(network).run(
                [[
                    Movement(1, "s", "a", link, False),
                    Movement(2, "s", "a", link, False),
                ]]
            )
        self.assertIn("zone 'a' holds 2", str(context.exception))

    def test_link_capacity_overflow_is_rejected(self) -> None:
        """Connection capacity limits simultaneous traversals."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: a 1 0 [max_drones=2]\n"
            "end_hub: e 2 0\n"
            "connection: s-a [max_link_capacity=1]\n"
            "connection: a-e\n"
        )
        link = _link(network, "s", "a")
        with self.assertRaises(SimulationError) as context:
            SimulationEngine(network).run(
                [[
                    Movement(1, "s", "a", link, False),
                    Movement(2, "s", "a", link, False),
                ]]
            )
        self.assertIn("connection 's-a' carried 2", str(context.exception))

    def test_start_and_end_capacities_are_unbounded(self) -> None:
        """Ignored metadata on endpoints must not limit fleets."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0 [max_drones=1]\n"
            "end_hub: e 1 0 [max_drones=1]\n"
            "connection: s-e [max_link_capacity=2]\n"
        )
        link = _link(network, "s", "e")
        result = SimulationEngine(network).run(
            [[
                Movement(1, "s", "e", link, False),
                Movement(2, "s", "e", link, False),
            ]]
        )
        self.assertEqual(result.delivered_at, {1: 1, 2: 1})

    def test_invalid_zone_and_timing_moves_are_rejected(self) -> None:
        """Blocked zones, wrong duration, and wrong links fail validation."""
        network = _parse(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: blocked 1 0 [zone=blocked]\n"
            "hub: restricted 1 1 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-blocked\n"
            "connection: s-restricted\n"
            "connection: s-e\n"
        )
        engine = SimulationEngine(network)
        blocked = _link(network, "s", "blocked")
        restricted = _link(network, "s", "restricted")
        direct = _link(network, "s", "e")
        with self.assertRaises(SimulationError) as blocked_error:
            engine.run([[Movement(1, "s", "blocked", blocked, False)]])
        self.assertIn("blocked zone", str(blocked_error.exception))
        with self.assertRaises(SimulationError) as restricted_error:
            engine.run([[Movement(1, "s", "restricted",
                                  restricted, False)]])
        self.assertIn("needs two turns", str(restricted_error.exception))
        with self.assertRaises(SimulationError) as transit_error:
            engine.run([[Movement(1, "s", "e", direct, True)]])
        self.assertIn("non-restricted zone", str(transit_error.exception))
        with self.assertRaises(SimulationError) as origin_error:
            engine.run([[Movement(1, "x", "e", direct, False)]])
        self.assertIn("not 'x'", str(origin_error.exception))

    def test_transit_arrival_origin_and_link_checks(self) -> None:
        """Transit arrivals must declare no origin and use the same link."""
        network = _parse(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=restricted]\n"
            "hub: y 1 1\n"
            "end_hub: e 2 0\n"
            "connection: s-x\n"
            "connection: s-y\n"
            "connection: x-e\n"
            "connection: y-e\n"
        )
        transit = _link(network, "s", "x")
        other = _link(network, "s", "y")
        engine = SimulationEngine(network)
        with self.assertRaises(SimulationError) as origin_error:
            engine.run(
                [
                    [Movement(1, "s", "x", transit, True)],
                    [Movement(1, "s", "x", transit, False)],
                ]
            )
        self.assertIn("declare a zone origin", str(origin_error.exception))
        with self.assertRaises(SimulationError) as link_error:
            engine.run(
                [
                    [Movement(1, "s", "x", transit, True)],
                    [Movement(1, None, "x", other, False)],
                ]
            )
        self.assertIn("wrong connection", str(link_error.exception))

    def test_empty_waiting_turn_is_allowed(self) -> None:
        """An explicit empty turn means every active drone waits."""
        network = _parse(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "end_hub: e 1 0\n"
            "connection: s-e\n"
        )
        link = _link(network, "s", "e")
        result = SimulationEngine(network).run(
            [[], [Movement(1, "s", "e", link, False)]]
        )
        self.assertEqual(result.lines, ("", "D1-e"))

    def test_moves_after_delivery_and_duplicates_rejected(self) -> None:
        """Delivered drones cannot act and each drone moves at most once."""
        network = _parse(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "end_hub: e 1 0\n"
            "connection: s-e [max_link_capacity=2]\n"
        )
        link = _link(network, "s", "e")
        engine = SimulationEngine(network)
        with self.assertRaises(SimulationError) as duplicate:
            engine.run(
                [[
                    Movement(1, "s", "e", link, False),
                    Movement(1, "s", "e", link, False),
                ]]
            )
        self.assertIn("multiple moves", str(duplicate.exception))
        with self.assertRaises(SimulationError) as delivered:
            engine.run(
                [
                    [Movement(1, "s", "e", link, False)],
                    [Movement(1, "s", "e", link, False)],
                ]
            )
        self.assertIn("already delivered", str(delivered.exception))
        with self.assertRaises(SimulationError) as trailing:
            engine.run(
                [
                    [
                        Movement(1, "s", "e", link, False),
                        Movement(2, "s", "e", link, False),
                    ],
                    [],
                ]
            )
        self.assertIn("after delivery", str(trailing.exception))


if __name__ == "__main__":
    unittest.main()
