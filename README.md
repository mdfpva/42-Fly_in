*This project has been created as part of the 42 curriculum by mide-fre.*

# Fly-In

## Description

Fly-In is a drone fleet routing and simulation system written in Python 3.10+
with no runtime dependencies. It reads a graph of zones and capacity-limited
bidirectional connections, routes every drone from the unique start hub to the
unique end hub in the minimum possible number of turns, and outputs the
turn-by-turn movements in the format required by the subject.

The project implements its own graph model, adjacency lists, priority-aware
Dijkstra search, time-expanded flow planner, residual flow algorithms, strict
parser, simulation validator, and terminal visualizer. It deliberately does
not import any graph-logic library such as `networkx` or `graphlib`.

Key features:

- Strict map parser with line-numbered errors for every syntax or rule error.
- Exact minimum-turn scheduling using a time-expanded max-flow model.
- Support for zone capacities, connection capacities, blocked zones, `normal`,
  `priority`, and two-turn `restricted` destinations.
- A secondary min-cost objective that prefers `priority` zones when several
  optimal-turn schedules exist.
- Independent turn-by-turn simulation engine that validates all constraints
  before output is accepted.
- Optional colored terminal rendering of turns, movements, zone occupancy, and
  in-flight restricted crossings.
- Graceful handling of disconnected or otherwise unsolvable maps.

## Instructions

### Requirements

- Python 3.10 or newer.
- `make` for the required convenience targets.
- Development tools installed by `make install` (`flake8` and `mypy`).

### Installation and execution

```sh
make install
make run
```

`make run` uses `maps/easy/01_linear_path.txt` by default. Select another map
with the `MAP` variable:

```sh
make run MAP=maps/medium/03_priority_puzzle.txt
```

The same program can be invoked directly:

```sh
python3 main.py maps/hard/03_ultimate_challenge.txt
python3 main.py --visual maps/medium/02_circular_loop.txt
python3 main.py --visual --no-color maps/easy/02_simple_fork.txt
```

Available command-line options:

- `--visual`: print colored turn headers, movements, and zone/transit states.
- `--no-color`: keep visual mode readable without ANSI escape codes.
- `--version`: print the program version.

Default output contains only simulation lines. Each line represents one turn
and contains space-separated movements formatted as `D<ID>-<zone>`. A drone
entering a restricted destination is printed on its first turn as
`D<ID>-<connection>` and on the following turn as `D<ID>-<restricted_zone>`.
Waiting drones are omitted. Delivered drones disappear from later turns.

Other Makefile targets:

```sh
make debug          # run the entrypoint under Python's pdb debugger
make lint           # flake8 . and the mandatory mypy command
make lint-strict    # flake8 . and mypy --strict
make test           # run the complete unittest suite
make clean          # remove caches and temporary build artifacts
```

Invalid maps return exit code `1` and print a clear message to standard error,
including the source line and cause where applicable. Valid but disconnected
maps report an unsolvable route cleanly instead of crashing or looping.

## Algorithm and Implementation

### Map model and parser

`fly_in/parser.py` validates directives while reading the map in order. It
requires one positive `nb_drones`, exactly one `start_hub` and one `end_hub`,
unique zone names, valid integer coordinates, previously declared connection
endpoints, unique undirected connections, valid metadata keys and values, and
positive capacities. Metadata order is arbitrary. Capacities on start and end
hubs are validated when present and then ignored as required. Syntax errors
raise `MapParseError` with the line number and cause.

`fly_in/models.py` stores the parsed graph as typed `Zone`, `Connection`, and
`Network` objects. Adjacency is maintained manually with bidirectional links;
connection lookup is orientation-independent so duplicate `a-b`/`b-a` links
are rejected. Blocked zones remain in the model for parsing and visualization
but are never used as movement destinations.

### Route finding and lower bound

`fly_in/routing.py` implements Dijkstra over the custom adjacency structure.
Edge weights use the destination zone's entry time (`1` for normal/priority and
`2` for restricted; blocked zones are skipped). Ties prefer priority zones over
normal zones and avoid restricted detours. This search supplies an admissible
turns lower bound, detects unsolvable graphs, and provides a guaranteed-valid
fallback path if a defensive fallback is ever needed.

### Optimal time-expanded flow planner

`fly_in/solver.py` builds a time-expanded network for a candidate horizon `T`:

- Each zone has split input/output vertices for every layer `0..T`; the edge
  through the split vertex enforces `max_drones` simultaneously. Start and end
  hubs receive unlimited fleet capacity.
- Waiting edges connect consecutive layers. A waiting drone occupies its zone in
  the next layer, while departures free capacity in the same layer.
- Every physical connection has a capacity gate per turn, shared by both
  directions. This enforces `max_link_capacity` across simultaneous traversals.
- A move into a normal or priority zone reaches layer `t`; a move into a
  restricted zone skips to layer `t+1`, modeling the mandatory two-turn arrival
  through the connection. The gate is charged on the departure turn, so it is
  freed on the arrival turn exactly as specified.
- Moves leaving an end hub are omitted; arrivals at the end hub connect to the
  sink immediately, since delivered drones are no longer tracked.

Feasibility for a horizon `T` is tested with Dinic maximum flow in
`fly_in/flow.py`. A doubling search finds a feasible upper bound and binary
search then finds the smallest feasible `T`, giving an exact minimum-turn
schedule. Because the network is integral, the maximum flow decomposes into
individual drone trajectories.

After the optimal horizon is known, a second run uses min-cost max-flow with
small secondary costs: entering a priority zone costs `1`, normal zone `4`, and
restricted zone `20` (waiting is free). This does not change the optimal number
of turns but makes the planner prefer priority routes and avoid unnecessary
restricted detours whenever multiple schedules fit the same optimal horizon.

The flow is decomposed at connection gates into valid trajectories and sorted
into turn lines. `fly_in/simulation.py` then replays and validates the entire
schedule with an independent turn engine before it is returned. If an
extraction ever produced an invalid schedule, the solver falls back to a
sequential valid route schedule, so output correctness is never sacrificed.

### Simulation rules enforced

The engine checks simultaneous movement using the state at the start of each
turn: all movements are applied together, departures free zone and connection
capacity for the same turn, arrivals and waiting drones occupy the destination
zone after movement, zone capacities are never exceeded, and connection loads
never exceed their limits. Restricted transit drones must appear on the
connection token in the first turn and must arrive at the destination on the
next turn; they cannot wait in transit. In-flight arrivals free the connection
before another drone may start crossing it in the same turn.

### Complexity

For a map with `V` zones, `E` connections, fleet size `N`, and horizon `T`, each
feasibility network has `O(VT + ET)` vertices and edges. The solver performs
`O(log T)` feasibility checks via doubling and binary search, plus one min-cost
max-flow pass. Flow augmentation is bounded by `N` for the integer fleet flow.
The implementation keeps all structures explicit and typed, and caches no
mutable global state between runs.

## Visual Representation

Passing `--visual` activates `TerminalVisualizer`. For every turn it prints:

- A bold turn header.
- A movement line with each movement token colored using the destination
  zone's declared `color` metadata (restricted transit tokens use the
  connection's destination color, and unknown connection tokens use yellow).
- A zone-state line showing occupied zones with their drone IDs, plus any
  in-flight drones on restricted connections.

Color names are mapped to ANSI codes for common colors, with a readable
fallback for arbitrary valid single-word color values. `--no-color` disables
escape codes while keeping the state view. This makes bottlenecks, queues,
priority choices, and in-flight restricted movements immediately visible during
peer review or debugging, without contaminating the canonical movement-only
output used by automated checks.

## Example Input and Expected Output

`example.txt`:

```text
nb_drones: 1
start_hub: start 0 0 [color=green]
hub: tunnel 1 0 [zone=restricted color=orange]
end_hub: goal 2 0 [color=red]
connection: start-tunnel
connection: tunnel-goal
```

Run:

```sh
python3 main.py example.txt
```

Expected output:

```text
D1-start-tunnel
D1-tunnel
D1-goal
```

The first line records the drone starting its restricted transit toward
`tunnel`; the second line is its mandatory arrival; the third line delivers it
to `goal`.

## Verification and Benchmarks

`make test` runs the parser, simulation, routing, CLI, and solver tests. The
solver reaches the exact subject optimum on all mandatory maps and on the
optional Challenger map:

| Map | Drones | Optimum | Achieved |
| --- | ---: | ---: | ---: |
| `easy/01_linear_path` | 2 | 4 | 4 |
| `easy/02_simple_fork` | 4 | 4 | 4 |
| `easy/03_basic_capacity` | 4 | 4 | 4 |
| `medium/01_dead_end_trap` | 5 | 8 | 8 |
| `medium/02_circular_loop` | 6 | 10 | 10 |
| `medium/03_priority_puzzle` | 5 | 6 | 6 |
| `hard/01_maze_nightmare` | 8 | 13 | 13 |
| `hard/02_capacity_hell` | 12 | 16 | 16 |
| `hard/03_ultimate_challenge` | 15 | 26 | 26 |
| `challenger/01_the_impossible_dream` | 25 | 43 | 43 |

Required checks:

```sh
flake8 .
mypy . --warn-return-any --warn-unused-ignores --ignore-missing-imports \
  --disallow-untyped-defs --check-untyped-defs
```

## Project Structure

```text
main.py                 CLI entrypoint
fly_in/
  cli.py                argument parsing and graceful error boundary
  errors.py             domain exceptions
  flow.py               Dinic max-flow and min-cost max-flow
  models.py             typed zone, connection, and network model
  parser.py             strict map parser
  routing.py            priority-aware Dijkstra
  simulation.py         simultaneous-turn validator and snapshots
  solver.py             time-expanded optimal planner and extraction
  visualizer.py         ANSI terminal renderer
tests/                  unittest suite
maps/                   provided challenge maps
Makefile                required install/run/debug/clean/lint targets
```

## Resources

Classical references and documentation used for the design:

- 42 Fly-In subject, version 3.1, for the input format, rules, and benchmarks.
- Python documentation: `typing`, `dataclasses`, `contextlib`, and `pathlib`.
- PEP 8 (Style Guide for Python Code) and PEP 257 (Docstring Conventions).
- E. W. Dijkstra, "A note on two problems in connexion with graphs" (1959).
- L. R. Ford and D. R. Fulkerson, "Maximal flow through a network" (1956) and
  *Flows in Networks* (1962), including dynamic/time-expanded flow models.
- Y. Dinitz, "Algorithm for solution of a problem of maximum flow in networks
  with power estimation" (1970), the basis for Dinic's algorithm.
- Documentation for `flake8`, `mypy`, and Python's `unittest` framework.

### AI usage

An AI assistant (OpenCode, DeepSeek model) was used during development as a
pair-programming and review aid: to analyze the subject, discuss architecture
and data structures, draft and refine the parser, graph model, flow planner,
simulation validator, visualizer, CLI, tests, and this documentation, and to
help diagnose failing checks. The generated implementation was reviewed,
tested against the analyzer commands and the provided maps, and validated for
the required movement and capacity rules before submission.
