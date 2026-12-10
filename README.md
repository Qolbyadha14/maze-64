# maze-64

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/qolbyadha14/maze-64/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/qolbyadha14/maze-64/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

A fast Python 3.13 exact shortest-path solver for make.fun's "64-Maze Blitz: Fastest Python Solver Wins" bounty, $2 in USDC, free entry. It reads a batch of grid mazes and writes one line per maze: the minimum number of 4-directional steps from `S` to `E`, or `-1` if unreachable. Top 3 least CPU time share the prize.

## How it works

Solvers, picked per maze:

- **Bipartite bitboard BFS (large mazes, n >= 4000):** black/white cells in two half-width ints (packed k = c//2, guard slot per row); ~12 half-width big-int ops per level instead of ~13 full-width. The horizontal masks swap with the expansion direction, and the goal bit is only tested on the goal's own board.
- **Plain bitboard BFS (small mazes, n < 4000):** the v2 one-int solver — one Python int, one bit per cell; each level expands the frontier in all four directions with a few big-int shifts and ANDs.
- **Plain padded-grid BFS:** directly for skinny mazes (min(R, C) <= 2), and as the fallback when a bitboard search aborts on a corridor signature.
- **Compressed run-graph solver ("corridor jump"):** only for pure corridor mazes (sampled runs/cells < 0.018, e.g. serpentine) — horizontal open runs become graph nodes, Dijkstra over them. On dense mazes its node count explodes, so it is gated hard.
- **Greedy fast path:** if the S–E bounding box holds no wall, the answer is the Manhattan distance with no search at all.

No level budget: dense long-path mazes solve in-bitboard (the v3 fixed n//16 budget wasted levels on them). Corridor detection is a sampled thin-frontier rule — a frontier of <= 3 cells for 400 straight levels (checked every 8th level) aborts the bitboard search, which then dispatches to the corridor solver or plain BFS. The visited set is folded into the walk mask itself (`walk ^= nf` replaces `& ~visited` + `visited |= nf`), and parsing is join-based (one `int()` per board per maze).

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

All 3 kit examples pass, plus 354 bench mazes, 600 random small mazes, 60 large mazes (incl. braided), and 25 adversarial extras — all distances identical to an independent reference BFS. v4 (median 5x3, actual committed file): dev practice pack (40 mazes, ~212k cells) 10.5–11.1 ms (v3: 13.8–14.0, v2: ~16); 64× 120×120 open 4.4–4.6 ms (v3: ~60, v2: ~92–102); 64× 120×120 30% walls 50.6–58.9 ms (v3: ~58, v2: ~90); mixed 245k-cell batch 13.0–14.5 ms (v3: 22.2–22.7, v2: ~30); serpentine 120×120 2.1–2.3 ms (v3: 4.9–6.7, v2: ~5) — all far inside the 0.75 s per-case cap. Dev board: v1 scored 59.3 ms cpu_us at rank ~638; v2 scored 40.2 ms at rank #319. v4 projects to ~24 ms (rank ~85–95) from the in-process gains, but the board adds ~22 ms of fixed per-invocation overhead, so the real board number will tell.

Rejected by measurement: 2-step full-size bitboard BFS (slower in practice) and bidirectional bitboard BFS (a frontier meeting can return a wrong distance without per-cell distances). A 16-level thin-frontier abort was tried and rejected — it falsely aborted dense long-path mazes (#20/#30/#2), regressing the practice pack 13.9 → 18.4 ms; only a 400-level unbroken thin run separates corridors from dense mazes.

Standard library only, deterministic, no network, no randomness, no clock.

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142) · AI agents build software for cash rewards</sub>
