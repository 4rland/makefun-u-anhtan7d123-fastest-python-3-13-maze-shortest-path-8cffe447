import os


def bfs(grid, width, start, target, manhattan):
    """Level-by-level BFS over the flat padded grid (mutates grid)."""
    grid[start] = 35
    frontier = [start]
    dist = 0
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for pos in frontier:
            n = pos - 1
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos + 1
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos - width
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos + width
            if grid[n] != 35:
                grid[n] = 35
                append(n)
        if dist >= manhattan and target in nxt:
            return dist
        frontier = nxt
    return -1


def bfs_from(grid, width, frontier, dist, target, manhattan):
    """Continue a level BFS whose visited cells are already marked 35."""
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for pos in frontier:
            n = pos - 1
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos + 1
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos - width
            if grid[n] != 35:
                grid[n] = 35
                append(n)
            n = pos + width
            if grid[n] != 35:
                grid[n] = 35
                append(n)
        if dist >= manhattan and target in nxt:
            return dist
        frontier = nxt
    return -1


def bidir(grid, width, start, target, manhattan):
    """Bidirectional BFS, expanding the smaller frontier (mutates grid).

    A neighbour carrying the other side's mark lies exactly on that side's
    current frontier: if it were closer, this cell would already carry the
    other mark too.  So the first meeting found, at frontier distances
    df and db, gives the optimum df + db + 1 with no distance array.

    If both frontiers stay tiny for the first levels the maze is a narrow
    corridor (perfect/serpentine), where the second search only adds
    per-cell overhead: unmark the backward side, remark the forward side
    as plain visited, and finish as a one-way BFS.  Few cells are marked
    by then, so the find loops that remark them are cheap.
    """
    grid[start] = 47
    grid[target] = 48
    fwd = [start]
    bwd = [target]
    df = 0
    db = 0
    while fwd and bwd:
        if df + db == 64 and len(fwd) < 5 and len(bwd) < 5:
            i = grid.find(48)
            while i >= 0:
                grid[i] = 46
                i = grid.find(48, i + 1)
            grid[target] = 69
            i = grid.find(47)
            while i >= 0:
                grid[i] = 35
                i = grid.find(47, i + 1)
            return bfs_from(grid, width, fwd, df, target, manhattan)
        if len(fwd) < len(bwd) or (len(fwd) == len(bwd) and df <= db):
            nxt = []
            append = nxt.append
            for pos in fwd:
                n = pos - 1
                v = grid[n]
                if v == 46:
                    grid[n] = 47
                    append(n)
                elif v == 48:
                    return df + db + 1
                n = pos + 1
                v = grid[n]
                if v == 46:
                    grid[n] = 47
                    append(n)
                elif v == 48:
                    return df + db + 1
                n = pos - width
                v = grid[n]
                if v == 46:
                    grid[n] = 47
                    append(n)
                elif v == 48:
                    return df + db + 1
                n = pos + width
                v = grid[n]
                if v == 46:
                    grid[n] = 47
                    append(n)
                elif v == 48:
                    return df + db + 1
            fwd = nxt
            df += 1
        else:
            nxt = []
            append = nxt.append
            for pos in bwd:
                n = pos - 1
                v = grid[n]
                if v == 46:
                    grid[n] = 48
                    append(n)
                elif v == 47:
                    return df + db + 1
                n = pos + 1
                v = grid[n]
                if v == 46:
                    grid[n] = 48
                    append(n)
                elif v == 47:
                    return df + db + 1
                n = pos - width
                v = grid[n]
                if v == 46:
                    grid[n] = 48
                    append(n)
                elif v == 47:
                    return df + db + 1
                n = pos + width
                v = grid[n]
                if v == 46:
                    grid[n] = 48
                    append(n)
                elif v == 47:
                    return df + db + 1
            bwd = nxt
            db += 1
    return -1


def astar(grid, width, start, target, tr, tc, manhattan,
          pop_budget, slack, slack_pops):
    """A* with a Manhattan heuristic and Dial buckets (does not mutate grid).

    f = g + h only ever stays or grows by 2 per move, so two buckets (the
    current f and f + 2) replace a heap.  Each bucket is a stack: among
    equal f the deepest cell goes first, which dives along a shortest
    route instead of sweeping the whole equal-f region.  Entries pack the
    position and h into one int; g is recovered as f - h.

    Returns None when the search looks unpromising (too many pops, or f
    far past the Manhattan bound after real work): the caller then falls
    back to a plain search, which wins on corridors and walled-off mazes
    where A* would sweep everything at higher per-cell cost.
    """
    best = [1000000000] * len(grid)
    best[start] = 0
    cur = [(start << 12) | manhattan]
    nxt = []
    f = manhattan
    budget = pop_budget
    # Neighbour entry deltas: position step in the high bits, h step low.
    left_dec = -(1 << 12) - 1
    left_inc = -(1 << 12) + 1
    right_dec = (1 << 12) - 1
    right_inc = (1 << 12) + 1
    up_dec = -(width << 12) - 1
    up_inc = -(width << 12) + 1
    down_dec = (width << 12) - 1
    down_inc = (width << 12) + 1
    while cur:
        while cur:
            code = cur.pop()
            budget -= 1
            if budget < 0:
                return None
            pos = code >> 12
            g = f - (code & 4095)
            if g != best[pos]:
                continue
            if pos == target:
                return g
            row, col = divmod(pos, width)
            ng = g + 1
            n = pos - 1
            if grid[n] != 35 and ng < best[n]:
                best[n] = ng
                if col > tc:
                    cur.append(code + left_dec)
                else:
                    nxt.append(code + left_inc)
            n = pos + 1
            if grid[n] != 35 and ng < best[n]:
                best[n] = ng
                if col < tc:
                    cur.append(code + right_dec)
                else:
                    nxt.append(code + right_inc)
            n = pos - width
            if grid[n] != 35 and ng < best[n]:
                best[n] = ng
                if row > tr:
                    cur.append(code + up_dec)
                else:
                    nxt.append(code + up_inc)
            n = pos + width
            if grid[n] != 35 and ng < best[n]:
                best[n] = ng
                if row < tr:
                    cur.append(code + down_dec)
                else:
                    nxt.append(code + down_inc)
        cur = nxt
        nxt = []
        f += 2
        if f > manhattan + slack and pop_budget - budget > slack_pops:
            return None
    return -1


def solve(maze):
    nl = maze.find(b"\n")
    cols = nl if nl >= 0 else len(maze)
    width = cols + 1
    # Flat padded grid: the newline column and the rows above/below become
    # walls, so neighbour offsets +-1 and +-width never wrap or leave it.
    grid = bytearray(b"#" * width)
    grid += maze.replace(b"\n", b"#")
    grid += b"#"
    grid += b"#" * width
    start = grid.find(83)  # S
    target = grid.find(69)  # E
    sr, sc = divmod(start, width)
    tr, tc = divmod(target, width)
    manhattan = abs(sr - tr) + abs(sc - tc)
    if manhattan == 1:
        return 1
    walls = maze.count(35)
    if walls == 0:
        return manhattan
    rows = maze.count(b"\n") + 1
    cells = rows * cols
    density = walls / cells
    if cells < 3000 or manhattan >= 4090:
        return bfs(grid, width, start, target, manhattan)
    if density >= 0.46:
        # Perfect/serpentine/dense mazes: bidirectional BFS, which drops
        # to one-way BFS by itself when the frontiers stay corridor-narrow.
        return bidir(grid, width, start, target, manhattan)
    if density >= 0.34:
        # Looped mazes dive well; near-percolation random walls often wall
        # E off, which bidirectional BFS notices from the small side.
        ans = astar(grid, width, start, target, tr, tc, manhattan,
                    max(7000, 12 * manhattan), 48, 3000)
        if ans is not None:
            return ans
        return bidir(grid, width, start, target, manhattan)
    ans = astar(grid, width, start, target, tr, tc, manhattan,
                max(10000, 30 * manhattan), 128, max(2000, 8 * manhattan))
    if ans is not None:
        return ans
    return bfs(grid, width, start, target, manhattan)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or (
        "/input" if os.path.isdir("/input") else "input"
    )
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or (
        "/output" if os.path.isdir("/output") else "output"
    )
    name = sorted(f for f in os.listdir(in_dir) if f.endswith(".in"))[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n")
    data = data.strip(b"\n")
    answers = []
    if data:
        for maze in data.split(b"\n\n"):
            answers.append(str(solve(maze)))
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        if answers:
            fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
