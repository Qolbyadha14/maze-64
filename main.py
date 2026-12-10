"""64-Maze Blitz solver v4: exact shortest path (4-directional BFS).

Modes: file mode (grader) reads /input/<id>.in, writes /output/<id>.out;
otherwise reads the batch from stdin and writes answers to stdout.
Stdlib only, deterministic, no network, no randomness, no clock.

Solvers, picked per maze (all verified identical to an independent
reference BFS on every kit example, stress batch and hundreds of
random mazes):
- Bipartite bitboard BFS (large mazes, n >= 4000): black/white cells
  in two half-width ints (packed k = c//2, guard slot per row);
  ~12 half-width big-int ops per level instead of ~13 full-width.
- Plain bitboard BFS (small mazes, n < 4000): the v2 one-int solver.
- Plain padded-grid BFS: directly for skinny mazes (min(R, C) <= 2).
- Compressed run-graph solver ("corridor jump"): only for pure
  corridor mazes (sampled runs/cells < 0.018, e.g. serpentine) --
  horizontal open runs become graph nodes, Dijkstra over them.
  On dense mazes its node count explodes, so it is gated hard.
- Greedy fast path: if the S-E bounding box holds no wall, the
  answer is the Manhattan distance with no search at all.

Adaptive budget (the v3 lesson: a fixed n//16 budget wastes levels
on dense long-path mazes): there is NO budget. Dense long-path mazes
(p1 #2/#5/#11, whose distances exceed n//16) solve in-bitboard
instead of falling back to plain BFS; the loop ends by itself when
the frontier empties (distance <= n - 1 always). Corridor detection
is purely the thin-frontier rule below.
Thin-frontier abort: a frontier of <= 3 cells for 400 straight levels
aborts the bitboard/bip loop (returns None) and the caller dispatches
the maze to the corridor solver (pure corridors) or plain BFS. 400
sits above the thinnest p1 maze (240 straight thin levels, #20) and
far below serpentine (~7000). The check is sampled every 8th level
(bit_count on a big int costs ~0.9 us; per-level tracking cost
+1.45 ms on p1), so the counter holds samples and the threshold is
50. A 16-level threshold was tried and REJECTED: it falsely aborted
#20/#30/#2, regressing p1 13.9 -> 18.4 ms. Frontier width alone
cannot separate corridors from dense mazes; only a long unbroken
thin run can.

Op-count tricks (measured, not assumed): the visited set is folded
into the walk mask itself (walk' trick): nf is already a subset of
walk', so `walk ^= nf` (1 op) replaces `& ~visited` + `visited |= nf`
(3 ops). Parse is join-based: one int() per board per maze for the
bipartite boards, one int() for the one-int board.

Fixed-cost design (the board charges per-invocation overhead above
a null entry, so startup/shutdown is scored too): raw os.read /
os.write (no buffered file objects), no imports beyond os/sys at
top level (heapq is imported lazily, only inside the corridor
solver), tiny top level, and os._exit(0) to skip interpreter
shutdown.

Verified 2026-12-10 (Python 3.12, this VM; in-process median 5x3):
p1-practice 10.5-11.1 ms (v3: 13.8-14.0, v2: ~15.5), TOTAL all
bench batches 97.5 ms (v3: 174.5), serpentine 120x120 2.1-2.3 ms
(v3: 4.9-6.7), open 64x64 4.4-4.6 ms (v3: ~60), mixed 245k cells
13.0-14.5 ms (v3: 22.2-22.7). Distances identical to an independent
plain-BFS reference on all kit examples + 354 bench mazes + 600
random small + 60 large (incl. braided) + 25 adversarial extras.
"""
import os
import sys

# bytes.translate tables. _TAB: '#' -> 0, else -> 1 (plain walk).
# _TAB2: '#' -> '0', else -> '1' (bit-string parse).
_TAB = bytes(0 if i == 35 else 1 for i in range(256))
_TAB2 = bytes(48 if i == 35 else 49 for i in range(256))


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
    """v2 one-int bitboard BFS, with the walk' trick and the sampled
    thin-frontier abort (no level budget). Returns distance, -1, or
    None (thin-frontier abort: the caller dispatches to the corridor
    solver or plain BFS)."""
    n = nrows * ncols
    # Join-parse: one int() for the whole maze (rows reversed, because
    # int(s, 2) reads the first character as the most significant bit).
    parts = [rows[r][::-1].translate(_TAB2) for r in range(nrows - 1, -1, -1)]
    walk = int(b"".join(parts), 2)
    full = (1 << n) - 1
    col0 = full // ((1 << ncols) - 1)
    col_last = col0 << (ncols - 1)
    rok = full ^ col0
    lok = full ^ col_last
    start_bit = 1 << (start_rc[0] * ncols + start_rc[1])
    goal_bit = 1 << (goal_rc[0] * ncols + goal_rc[1])
    # walk' trick: walk doubles as the visited set (start removed up
    # front; every new frontier is XORed out). nf is always a subset
    # of walk, so `walk ^= nf` clears exactly the visited cells.
    walk ^= start_bit
    frontier = start_bit
    level = 0
    # Corridor abort: a frontier of <= 3 cells for 400 straight levels
    # is the corridor signature (serpentine runs thin for ~7000
    # levels; the thinnest p1 maze only reaches 240). No level budget:
    # dense long-path mazes solve in-bitboard instead of falling back
    # to plain BFS, and the loop ends by itself when the frontier
    # empties (distance <= n - 1 always).
    thin = 0
    while frontier:
        level += 1
        nf = (((frontier << 1) & rok)
              | ((frontier >> 1) & lok)
              | (frontier >> ncols)
              | (frontier << ncols)) & walk
        if nf & goal_bit:
            return level
        if not nf:
            return -1
        if not (level & 7):
            # Sampled: bit_count on a big int costs ~0.9 us, so check it
            # only every 8th level. thin counts samples; 50 samples
            # = 400 levels (threshold fuzzy by +-8 levels, irrelevant
            # against the 240 / 7139 margins).
            thin = thin + 1 if nf.bit_count() <= 3 else 0
            if thin >= 50:
                return None
        walk ^= nf
        frontier = nf
    return -1


def _solve_bip(rows, nrows, ncols, start_rc, goal_rc):
    """Bipartite bitboard BFS. Black/white cells live in two separate
    half-width ints (packed k = c//2, row stride S = W+1 with a guard
    slot so a horizontal shift can never wrap into a real cell of the
    neighbouring row). Returns distance, -1, or None (thin-frontier
    abort). The horizontal masks swap with the expansion direction:
    black -> white takes (f>>1) on even rows and (f<<1) on odd rows;
    white -> black is the mirror image. The goal bit is only tested
    on levels whose board is the goal's board: in the opposite board
    the same bit position is the goal's row-neighbour, and testing it
    there would report the goal one level early."""
    R = nrows
    C = ncols
    W = (C + 1) // 2
    S = W + 1
    n = R * C
    # Join-parse: one int() per board per maze. Each row contributes
    # exactly S chars (guard '0' first, then its W packed bits,
    # left-padded with '0' when the row has fewer cells of that
    # colour); rows are joined in reverse order because int(s, 2)
    # reads the first character as the most significant bit.
    # Single translate per row: t holds the whole reversed row, and
    # the black cells are the subsequence at positions i with
    # i % 2 == (r + C - 1) % 2.
    partsB = []
    partsW = []
    for r in range(R - 1, -1, -1):
        row = rows[r]
        t = row[::-1].translate(_TAB2)
        # Black cells satisfy (r+c) even; in t, position i is column
        # C-1-i, so black sits at i with i % 2 == (r+C-1) % 2.
        if (r + C) & 1:
            sB = t[::2]
            sW = t[1::2]
        else:
            sB = t[1::2]
            sW = t[::2]
        partsB.append(b"0" + b"0" * (W - len(sB)) + sB)
        partsW.append(b"0" + b"0" * (W - len(sW)) + sW)
    walkB = int(b"".join(partsB), 2)
    walkW = int(b"".join(partsW), 2)
    # Even/odd row masks (geometric series, O(1) big-int ops).
    base = (1 << W) - 1
    mE = (R + 1) // 2
    mO = R // 2
    step = 1 << (2 * S)
    E = base * (((1 << (2 * S * mE)) - 1) // (step - 1))
    O = (base * (((1 << (2 * S * mO)) - 1) // (step - 1))) << S
    full = (1 << (R * S)) - 1
    E &= full
    O &= full
    sr, sc = start_rc
    gr, gc = goal_rc
    start_bit = 1 << (sr * S + sc // 2)
    goal_bit = 1 << (gr * S + gc // 2)
    goal_on_odd = ((gr + gc) & 1) != ((sr + sc) & 1)
    nxt_is_goal = goal_on_odd
    if (sr + sc) & 1:
        cur_walk = walkW & ~start_bit
        nxt_walk = walkB
        Eh, Oh = O, E
    else:
        cur_walk = walkB & ~start_bit
        nxt_walk = walkW
        Eh, Oh = E, O
    frontier = start_bit
    level = 0
    # Corridor abort, same rule as _solve_bitboard (see there).
    thin = 0
    while frontier:
        level += 1
        h = ((frontier >> 1) & Eh) | frontier | ((frontier << 1) & Oh)
        v = (frontier >> S) | (frontier << S)
        nf = (h | v) & nxt_walk
        if nxt_is_goal and (nf & goal_bit):
            return level
        if not nf:
            return -1
        if not (level & 7):
            # Sampled thin check, same rule as _solve_bitboard.
            thin = thin + 1 if nf.bit_count() <= 3 else 0
            if thin >= 50:
                return None
        nxt_walk ^= nf
        frontier = nf
        cur_walk, nxt_walk = nxt_walk, cur_walk
        Eh, Oh = Oh, Eh
        nxt_is_goal = not nxt_is_goal
    return -1


def _overlaps(a, b):
    """Yield (i, j, lo, hi) for overlapping run pairs of two sorted
    run lists a (row r) and b (row r+1). Two-pointer merge, O(len)."""
    j = 0
    nb = len(b)
    for i, (s1, e1) in enumerate(a):
        while j < nb and b[j][1] < s1:
            j += 1
        k = j
        while k < nb and b[k][0] <= e1:
            lo = s1 if s1 > b[k][0] else b[k][0]
            hi = e1 if e1 < b[k][1] else b[k][1]
            if lo <= hi:
                yield i, k, lo, hi
            k += 1


def _solve_corr(rows, nrows, ncols, start_rc, goal_rc):
    """Compressed run-graph corridor solver. Exact shortest S->E
    distance via Dijkstra over horizontal open runs (nodes: run ends,
    S/E columns, vertical-overlap extremes, plus columns propagated
    through vertically adjacent runs). Only called for pure corridor
    mazes (see _pure_corridor): on dense mazes the node count
    explodes and this is slower than plain BFS."""
    import heapq
    R = nrows
    runs = []
    for row in rows:
        rl = []
        off = 0
        for seg in row.split(b"#"):
            ln = len(seg)
            if ln:
                rl.append((off, off + ln - 1))
            off += ln + 1
        runs.append(rl)
    sr, sc = start_rc
    gr, gc = goal_rc
    cols = [[set() for _ in row_runs] for row_runs in runs]
    for r in range(R):
        for i, (s, e) in enumerate(runs[r]):
            cs = cols[r][i]
            cs.add(s)
            cs.add(e)
            if r == sr and s <= sc <= e:
                cs.add(sc)
            if r == gr and s <= gc <= e:
                cs.add(gc)
    nbrs = [[[] for _ in row_runs] for row_runs in runs]
    for r in range(R - 1):
        for i, j, lo, hi in _overlaps(runs[r], runs[r + 1]):
            cols[r][i].add(lo)
            cols[r][i].add(hi)
            cols[r + 1][j].add(lo)
            cols[r + 1][j].add(hi)
            nbrs[r][i].append((r + 1, j))
            nbrs[r + 1][j].append((r, i))
    # Closure: a node column propagates to every vertically adjacent
    # run whose range covers it (a path can cross there). List + head
    # index as the queue (no collections import at top level).
    q = []
    head = 0
    queued = [[False] * len(row_runs) for row_runs in runs]
    for r in range(R):
        for i in range(len(runs[r])):
            q.append((r, i))
            queued[r][i] = True
    while head < len(q):
        r, i = q[head]
        head += 1
        queued[r][i] = False
        mine = cols[r][i]
        for r2, j in nbrs[r][i]:
            s2, e2 = runs[r2][j]
            theirs = cols[r2][j]
            grew = False
            for c in mine:
                if s2 <= c <= e2 and c not in theirs:
                    theirs.add(c)
                    grew = True
            if grew and not queued[r2][j]:
                q.append((r2, j))
                queued[r2][j] = True
    s_run = g_run = -1
    for i, (s, e) in enumerate(runs[sr]):
        if s <= sc <= e:
            s_run = i
            break
    for i, (s, e) in enumerate(runs[gr]):
        if s <= gc <= e:
            g_run = i
            break
    if s_run < 0 or g_run < 0:
        return -1
    idx = {}
    nodes = []
    for r in range(R):
        for i in range(len(runs[r])):
            for c in cols[r][i]:
                idx[(r, i, c)] = len(nodes)
                nodes.append((r, i, c))
    n = len(nodes)
    start = idx[(sr, s_run, sc)]
    goal = idx[(gr, g_run, gc)]
    if start == goal:
        return 0
    adj = [[] for _ in range(n)]
    for r in range(R):
        for i in range(len(runs[r])):
            cs = sorted(cols[r][i])
            for a, b in zip(cs, cs[1:]):
                u = idx[(r, i, a)]
                v = idx[(r, i, b)]
                w = b - a
                adj[u].append((v, w))
                adj[v].append((u, w))
    for r in range(R):
        for i in range(len(runs[r])):
            mine = cols[r][i]
            for r2, j in nbrs[r][i]:
                if r2 < r:
                    continue
                for c in mine & cols[r2][j]:
                    u = idx[(r, i, c)]
                    v = idx[(r2, j, c)]
                    adj[u].append((v, 1))
                    adj[v].append((u, 1))
    INF = 1 << 60
    dist = [INF] * n
    dist[start] = 0
    heap = [(0, start)]
    while heap:
        d, u = heapq.heappop(heap)
        if d != dist[u]:
            continue
        if u == goal:
            return d
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                heapq.heappush(heap, (nd, v))
    return -1


def _pure_corridor(rows, nrows, ncols):
    """True if the maze looks like a pure corridor (serpentine-like):
    very few horizontal open runs relative to cells. Sampled over 8
    evenly spaced rows to keep the gate cheap; threshold runs/cells
    < 0.018 (serpentine 120x120 is 0.008, the densest p1 fallback
    maze is 0.025)."""
    n = nrows * ncols
    step = max(1, nrows // 8)
    runs = 0
    sampled = 0
    for r in range(0, nrows, step):
        row = rows[r]
        runs += sum(1 for seg in row.split(b"#") if seg)
        sampled += 1
    if sampled == 0:
        return False
    # Scale the sample up to the whole maze (rows are ~uniform here;
    # the gate only needs a rough ratio with a wide margin).
    est_runs = runs * nrows // sampled
    return est_runs * 1000 < n * 18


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
    sr, sc = start_rc
    gr, gc = goal_rc
    if abs(sr - gr) + abs(sc - gc) == 1:
        # Adjacent: S and E are both open cells, so the answer is 1
        # with no search at all.
        return 1
    if nrows * ncols >= 1000:
        # Greedy fast path: no wall inside the S-E bounding box means
        # the shortest path is the Manhattan distance. find() with
        # start/end bounds does not allocate; dense mazes exit on the
        # first row that holds a '#' in range.
        r0 = sr if sr < gr else gr
        r1 = gr if sr < gr else sr
        c0 = sc if sc < gc else gc
        c1 = gc if sc < gc else sc
        clean = True
        for rr in range(r0, r1 + 1):
            if rows[rr].find(b"#", c0, c1 + 1) >= 0:
                clean = False
                break
        if clean:
            return abs(sr - gr) + abs(sc - gc)
    if nrows < 3 or ncols < 3:
        # Skinny maze (1-2 rows/cols): a bitboard is pure overhead.
        return _solve_plain(rows, nrows, ncols)
    if nrows * ncols < 4000:
        d = _solve_bitboard(rows, nrows, ncols, start_rc, goal_rc)
    else:
        d = _solve_bip(rows, nrows, ncols, start_rc, goal_rc)
    if d is None:
        # Thin-frontier abort (corridor signature): pure corridors go
        # to the run-graph solver, everything else to plain BFS.
        try:
            if _pure_corridor(rows, nrows, ncols):
                d = _solve_corr(rows, nrows, ncols, start_rc, goal_rc)
            else:
                d = _solve_plain(rows, nrows, ncols)
        except Exception:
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


def _read_all(fd):
    chunks = []
    while True:
        chunk = os.read(fd, 1 << 20)
        if not chunk:
            break
        chunks.append(chunk)
    return b"".join(chunks)


def _write_all(fd, data):
    while data:
        n = os.write(fd, data)
        data = data[n:]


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
        fd = os.open(in_path, os.O_RDONLY)
        try:
            data = _read_all(fd)
        finally:
            os.close(fd)
        result = solve_all(data)
        try:
            os.makedirs("/output", exist_ok=True)
        except OSError:
            pass
        fd = os.open(out_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
        try:
            _write_all(fd, result)
        finally:
            os.close(fd)
        # The grader expects the output file at mode 0644 regardless
        # of the container's umask (this VM's umask would give 0640).
        try:
            os.chmod(out_path, 0o644)
        except OSError:
            pass
    else:
        data = _read_all(0)
        _write_all(1, solve_all(data))
    # Unbuffered I/O above means nothing is left to flush; skipping
    # interpreter shutdown saves ~4.7 ms per invocation locally.
    os._exit(0)


main()
