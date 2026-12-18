# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Joppy26/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Joppy26/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A single-file Python 3.13 program that reads a file of grid mazes (separated
by one empty line) and writes, for each maze, the number of moves in a
shortest 4-directional path from `S` to `E`, or `-1` when no path exists.
Entries are ranked by least total CPU time, so the solver picks its search
per maze instead of running one algorithm on everything.

## Algorithm

- Trivial cases first: adjacent `S`/`E`, one-row and one-column mazes,
  a clear straight line between `S` and `E`, and wall-free mazes (the
  answer is the Manhattan distance).
- Dense, corridor-like and perfect mazes (sampled open-cell share under
  58%) run bidirectional BFS, always expanding the smaller frontier. The
  grid is stored as a translated `bytearray` whose separator column and
  border rows are walls, so neighbours are at fixed offsets with no edge
  checks and no wrap-around. Expanding into the other side's current
  frontier gives the exact shortest length.
- Open mazes run bucket A* with the Manhattan heuristic. Every step
  changes the heuristic by exactly one, so a neighbour's `f = g + h` is
  either the current bucket's `f` or `f + 2`; two stacks replace a heap,
  and the one possible improvement of a generated cell (reached again
  with `f` two smaller) is handled explicitly. This usually walks a
  narrow band straight to the goal on open, random-wall, room and lattice
  grids.
- If A* pops too many cells (barriers, no path, very twisty routes) it is
  abandoned. The `f` value it reached is a lower bound on the answer, so
  the restart is bitset BFS (the frontier as a Python `int`, one big-int
  dilation per level) only when that bound proves the path is short, and
  bidirectional BFS otherwise, which keeps long serpentine corridors off
  the bitset path.

Standard library only, no network, deterministic output.

## How to run

Grading: the program is `main.py` at the repository root, run as
`python3 -P -s main.py`. It reads the only file in `/input`
(`<id>.in`) and writes the answers to `/output/<id>.out`, one per maze
in file order.

Locally, when `/input` is missing or empty, it falls back to stdin/stdout:

```sh
printf '#####\n#S.E#\n#####\n\n#####\n#S#E#\n#####\n' | python3 -P -s main.py
# 2
# -1
```

Built for the make.fun competition: https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447
