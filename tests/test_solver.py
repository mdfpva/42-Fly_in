"""End-to-end solver and benchmark tests."""

from __future__ import annotations

import unittest
from pathlib import Path

from fly_in.errors import UnsolvableMapError
from fly_in.parser import MapParser
from fly_in.solver import FlowSolver

ROOT = Path(__file__).resolve().parents[1]

EXPECTED_OPTIMA: dict[str, int] = {
    "maps/easy/01_linear_path.txt": 4,
    "maps/easy/02_simple_fork.txt": 4,
    "maps/easy/03_basic_capacity.txt": 4,
    "maps/medium/01_dead_end_trap.txt": 8,
    "maps/medium/02_circular_loop.txt": 10,
    "maps/medium/03_priority_puzzle.txt": 6,
    "maps/hard/01_maze_nightmare.txt": 13,
    "maps/hard/02_capacity_hell.txt": 16,
    "maps/hard/03_ultimate_challenge.txt": 26,
}


class SolverTests(unittest.TestCase):
    """Validate exact optima, priority choices, and unsolvable handling."""

    def test_all_mandatory_maps_reach_exact_optimum(self) -> None:
        """Every easy, medium, and hard map matches the subject optimum."""
        for relative, optimum in EXPECTED_OPTIMA.items():
            with self.subTest(map=relative):
                network = MapParser().parse_file(ROOT / relative)
                outcome = FlowSolver(network).solve()
                self.assertTrue(outcome.optimal)
                self.assertEqual(outcome.simulation.turn_count, optimum)

    def test_challenger_impossible_dream_reaches_optimum(self) -> None:
        """The optional challenger map achieves the 43-turn benchmark."""
        path = ROOT / "maps/challenger/01_the_impossible_dream.txt"
        network = MapParser().parse_file(path)
        outcome = FlowSolver(network).solve()
        self.assertTrue(outcome.optimal)
        self.assertEqual(outcome.simulation.turn_count, 43)

    def test_disconnected_map_raises_clear_error(self) -> None:
        """A valid but disconnected map is reported as unsolvable."""
        network = MapParser().parse_text(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: island 1 0\n"
            "end_hub: e 2 0\n"
            "connection: s-island\n"
        )
        with self.assertRaises(UnsolvableMapError) as context:
            FlowSolver(network).solve()
        self.assertIn("no route", str(context.exception))

    def test_blocked_only_route_is_unsolvable(self) -> None:
        """Blocked zones cannot form a path to the destination."""
        network = MapParser().parse_text(
            "nb_drones: 1\n"
            "start_hub: s 0 0\n"
            "hub: wall 1 0 [zone=blocked]\n"
            "end_hub: e 2 0\n"
            "connection: s-wall\n"
            "connection: wall-e\n"
        )
        with self.assertRaises(UnsolvableMapError):
            FlowSolver(network).solve()

    def test_priority_route_is_selected_on_tie(self) -> None:
        """The optimizer uses priority zones when turns are equal."""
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
        outcome = FlowSolver(network).solve()
        self.assertEqual(outcome.simulation.turn_count, 2)
        joined = "\n".join(outcome.simulation.lines)
        self.assertIn("fast", joined)
        self.assertNotIn("normal", joined)

    def test_restricted_queue_has_four_turn_optimum(self) -> None:
        """Back-to-back restricted crossings reuse a freed link."""
        network = MapParser().parse_text(
            "nb_drones: 2\n"
            "start_hub: s 0 0\n"
            "hub: x 1 0 [zone=restricted]\n"
            "end_hub: e 2 0\n"
            "connection: s-x [max_link_capacity=1]\n"
            "connection: x-e\n"
        )
        outcome = FlowSolver(network).solve()
        self.assertTrue(outcome.optimal)
        self.assertEqual(outcome.simulation.turn_count, 4)
        tokens = "\n".join(outcome.simulation.lines)
        self.assertIn("-s-x", tokens)

    def test_optimal_solver_covers_long_pipeline(self) -> None:
        """Large fleet throughput stays within the optimal horizon."""
        count = 12
        lines = [f"nb_drones: {count}"]
        lines.extend(
            [
                "start_hub: s 0 0",
                "hub: a 1 0 [max_drones=2]",
                "hub: b 2 0 [max_drones=2]",
                "end_hub: e 3 0",
                "connection: s-a [max_link_capacity=2]",
                "connection: a-b [max_link_capacity=2]",
                "connection: b-e [max_link_capacity=2]",
            ]
        )
        network = MapParser().parse_text("\n".join(lines) + "\n")
        outcome = FlowSolver(network).solve()
        self.assertTrue(outcome.optimal)
        self.assertEqual(outcome.simulation.turn_count, 8)


if __name__ == "__main__":
    unittest.main()
