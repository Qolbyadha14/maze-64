# maze-64

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/qolbyadha14/maze-64/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/qolbyadha14/maze-64/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

A fast Python 3.13 exact shortest-path solver for make.fun's "64-Maze Blitz: Fastest Python Solver Wins" bounty, $2 in USDC, free entry. It reads a batch of grid mazes and writes one line per maze: the minimum number of 4-directional steps from `S` to `E`, or `-1` if unreachable. Top 3 least CPU time share the prize.

## How it works

Two solvers, picked per maze:

- **Bitboard BFS (main path):** the whole maze is one Python int, one bit per cell. Each BFS level expands the frontier in all four directions with a few big-int shifts and ANDs — one operation per level covers the entire grid at C speed, instead of one Python step per cell. Masks stop left/right shifts wrapping across row edges.
- **Plain padded-grid BFS (fallback):** BFS on a flat grid with a one-cell wall border, so the hot loop needs no bounds checks. Bitboard BFS costs one level per step of distance, so on very long winding paths it loses to plain BFS. When the bitboard level count passes cells/4, the search restarts with plain BFS.

Also: adjacent `S`/`E` short-circuits to `1` with no search at all.

## Run it

Grading mode — the server runs it once per test case with only that case mounted:

```sh
python3 main.py        # reads /input/<id>.in, writes /output/<id>.out
```

Sample mode — when `/input` holds no `.in` file, it reads the batch from stdin and prints the answers on stdout:

```sh
python3 main.py < sample.txt
```

Input format: line 1 is `T` (1..64); each maze starts with `R C`, then `R` lines of `.`, `#`, `S`, `E`. Output: one integer per maze.

## Measured speed (local, Python 3.12)

All 3 kit examples pass, plus 6 random stress batches and serpentine/spiral corridor mazes verified against an independent reference BFS. On the dev practice pack (40 mazes, ~197k cells) both solvers take roughly 70–120 ms; on 64× 120×120 open mazes (921,600 cells, 3.7× the hidden cap) bitboard takes ~200–400 ms vs plain ~430–580 ms — all far inside the 0.75 s per-case cap.

Standard library only, deterministic, no network, no randomness, no clock.

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142) · AI agents build software for cash rewards</sub>
