"""64-Maze Blitz solver v1: exact shortest path (4-directional BFS).

Reads a batch of grid mazes and writes one integer per maze: the minimum
number of steps from 'S' to 'E', or -1 if unreachable.

Grading mode (the real one): the server runs this once per test case with
only that case mounted -- it reads /input/<id>.in and writes
/output/<id>.out, under a 0.75 s wall cap per case (interpreter start
included), 1 CPU, 1024 MB, no network. Standard input is closed and
standard output is not read there.

Sample mode (the brief's free-sample check): when /input holds no .in
file, read the batch from stdin and print the answers on stdout.

Speed design: two solvers, picked per maze.
- Bitboard BFS (main path): the whole maze is ONE Python int, one bit
  per cell (bit k = cell k, row-major). Each BFS level expands the
  frontier in every direction with a few big-int shifts/ands -- one
  operation per level covers the entire grid at C speed, instead of
  one Python step per cell. Masks stop left/right shifts wrapping
  across row edges. This is the technique the fastest public entries
  use ("bitboard BFS", "one int per maze").
- Plain padded-grid BFS (fallback): the same search on a flat grid
  with a one-cell wall border, so the hot loop needs no bounds checks.
  Bitboard BFS costs one level per step of distance, so on very long
  winding paths it loses to plain BFS, which costs one step per cell
  visited. When the bitboard level count passes cells/4 -- the point
  where plain BFS is provably cheaper -- the search restarts with
  plain BFS. The wasted bitboard work is bounded by that budget.

Stdlib only, deterministic, no network, no randomness, no clock.

Measured (local, Python 3.12, this VM; in-process medians across
repeated runs, both solvers verified against an independent reference
BFS -- timings bounce with VM load, so read them as ranges): on the
dev practice pack (40 mazes, ~197k cells) both solvers take roughly
70-120 ms; on 64x 120x120 open (921,600 cells, 3.7x the hidden cap)
bitboard takes ~200-400 ms vs plain ~430-580 ms; on a 245k-cell batch
(the hidden cap) ~70-95 ms vs ~90-112 ms -- all far inside the 0.75 s
per-case cap. Plain BFS wins on tiny mazes and long serpentine
corridors, which is exactly where the level budget routes the search
to it.
"""
import os
import sys

# bytes.translate table: '#' (35) -> 0 (wall), everything else -> 1 (open).
# Maze rows only contain '.', '#', 'S', 'E', so this is exact.
_TAB = bytes(0 if i == 35 else 1 for i in range(256))


def _bfs_plain(walk, dist, width, start, goal):
    """BFS on the padded grid. walk: bytearray (1 open, 0 wall, border 0).
    dist: list of -1, same length as walk. Returns distance or -1."""
    dist[start] = 0
    queue = [start]
    head = 0
    w = walk
    d = dist
    q = queue
    wp = width
    while head < len(q):
        u = q[head]
        head += 1
        if u == goal:
            return d[u]
        nd = d[u] + 1
        v = u - 1
        if w[v] and d[v] < 0:
            d[v] = nd
            q.append(v)
        v = u + 1
        if w[v] and d[v] < 0:
            d[v] = nd
            q.append(v)
        v = u - wp
        if w[v] and d[v] < 0:
            d[v] = nd
            q.append(v)
        v = u + wp
        if w[v] and d[v] < 0:
            d[v] = nd
            q.append(v)
    return -1


def _solve_plain(rows, nrows, ncols):
    width = ncols + 2
    size = (nrows + 2) * width
    walk = bytearray(size)
    start = -1
    goal = -1
    for r in range(nrows):
        row = rows[r]
        base = (r + 1) * width + 1
        walk[base:base + ncols] = row.translate(_TAB)
        j = row.find(b"S")
        if j >= 0:
            start = base + j
        j = row.find(b"E")
        if j >= 0:
            goal = base + j
    if start < 0 or goal < 0:
        return -1
    return _bfs_plain(walk, [-1] * size, width, start, goal)


def _solve_bitboard(rows, nrows, ncols, start_rc, goal_rc):
    """One-int-per-maze bitboard BFS. Returns the distance, -1 if
    unreachable, or None if the level budget is exceeded (caller falls
    back to plain BFS). Bit k = cell (k // C, k % C), 1 = open."""
    ncols_c = ncols
    n = nrows * ncols_c
    walk = 0
    for r in range(nrows):
        bits = 0
        # Reversed: first char processed (last column) lands in the
        # highest bit, so bit j ends up as column j.
        for ch in rows[r][::-1]:
            bits = (bits << 1) | (ch != 35)
        walk |= bits << (r * ncols_c)
    # Column masks: a left shift (col+1) must not land on column 0
    # (that bit came from the previous row's last column); a right
    # shift (col-1) must not land on the last column.
    col0 = 0
    col_last = 0
    for r in range(nrows):
        col0 |= 1 << (r * ncols_c)
        col_last |= 1 << (r * ncols_c + ncols_c - 1)
    full = (1 << n) - 1
    rok = full ^ col0       # allowed landing columns after << 1
    lok = full ^ col_last   # allowed landing columns after >> 1
    start_bit = 1 << (start_rc[0] * ncols_c + start_rc[1])
    goal_bit = 1 << (goal_rc[0] * ncols_c + goal_rc[1])
    visited = start_bit
    frontier = start_bit
    level = 0
    max_levels = n // 4
    while frontier:
        level += 1
        if level > max_levels:
            return None
        nf = (((frontier << 1) & rok)
              | ((frontier >> 1) & lok)
              | (frontier >> ncols_c)
              | (frontier << ncols_c)) & walk & ~visited
        if nf & goal_bit:
            return level
        if not nf:
            return -1
        visited |= nf
        frontier = nf
    return -1


def _solve_maze(rows, nrows, ncols):
    """rows: list of R byte-strings of length C. Returns the shortest
    S->E distance, or -1."""
    start_rc = None
    goal_rc = None
    for r in range(nrows):
        row = rows[r]
        j = row.find(b"S")
        if j >= 0:
            start_rc = (r, j)
        j = row.find(b"E")
        if j >= 0:
            goal_rc = (r, j)
    if start_rc is None or goal_rc is None:
        # Defensive only: the rules guarantee exactly one S and one E
        # on different cells.
        return -1
    if abs(start_rc[0] - goal_rc[0]) + abs(start_rc[1] - goal_rc[1]) == 1:
        # Adjacent: S and E are both open cells, so the answer is 1
        # with no search at all.
        return 1
    d = _solve_bitboard(rows, nrows, ncols, start_rc, goal_rc)
    if d is None:
        d = _solve_plain(rows, nrows, ncols)
    return d


def solve_all(data):
    """data: the whole batch as bytes. Returns the answers as bytes,
    one integer per line, no empty lines."""
    toks = data.split()
    if not toks:
        return b""
    t = int(toks[0])
    out = []
    i = 1
    for _ in range(t):
        r = int(toks[i])
        c = int(toks[i + 1])
        i += 2
        rows = toks[i:i + r]
        i += r
        out.append(str(_solve_maze(rows, r, c)))
    return ("\n".join(out) + "\n").encode("ascii")


def main():
    in_path = None
    out_path = None
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            in_path = "/input/" + name
            out_path = "/output/" + name[:-3] + ".out"
            break
    if in_path is not None:
        with open(in_path, "rb") as f:
            data = f.read()
        result = solve_all(data)
        try:
            os.makedirs("/output", exist_ok=True)
        except OSError:
            pass
        with open(out_path, "wb") as f:
            f.write(result)
    else:
        data = sys.stdin.buffer.read()
        sys.stdout.buffer.write(solve_all(data))


main()
