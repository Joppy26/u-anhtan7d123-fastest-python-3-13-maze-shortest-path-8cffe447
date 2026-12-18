import os
import sys

# Cell grid codes after translation: 0 = wall / newline / visited,
# 4 = open and unseen, 2 and 3 = frontier markers (meaning depends on search).
_CELL_TABLE = bytes.maketrans(b"#.SE\n", b"\x00\x04\x04\x04\x00")
# Bitset view: '1' for open cells, '0' for walls and row separators.
_BIT_TABLE = bytes.maketrans(b"#.SE\n", b"01110")


def _bidir(block, width, start, goal):
    """Bidirectional BFS, always expanding the smaller frontier.

    The grid is the maze rows joined by a separator column (the newline,
    translated to a wall), plus a wall row above and below, so neighbours
    are always at +-1 and +-width with no edge checks and no wrap-around.
    Frontier cells of the two sides carry markers 2 and 3; expanding into
    the other side's current frontier gives the exact shortest length,
    because the two frontier depths sum to the answer the first time the
    frontiers can meet.
    """
    grid = bytearray(b"\x00" * width)
    grid += block.translate(_CELL_TABLE)
    grid += b"\x00" * width
    start += width
    goal += width
    grid[start] = 2
    grid[goal] = 3
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            for pos in front_a:
                grid[pos] = 0
                q = pos + 1
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 2
                        append(q)
                    elif v == 3:
                        return depth_a + depth_b
                q = pos - 1
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 2
                        append(q)
                    elif v == 3:
                        return depth_a + depth_b
                q = pos + width
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 2
                        append(q)
                    elif v == 3:
                        return depth_a + depth_b
                q = pos - width
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 2
                        append(q)
                    elif v == 3:
                        return depth_a + depth_b
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            for pos in front_b:
                grid[pos] = 0
                q = pos + 1
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 3
                        append(q)
                    elif v == 2:
                        return depth_a + depth_b
                q = pos - 1
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 3
                        append(q)
                    elif v == 2:
                        return depth_a + depth_b
                q = pos + width
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 3
                        append(q)
                    elif v == 2:
                        return depth_a + depth_b
                q = pos - width
                v = grid[q]
                if v > 1:
                    if v == 4:
                        grid[q] = 3
                        append(q)
                    elif v == 2:
                        return depth_a + depth_b
            front_b = nxt
    return -1


def _astar(block, width, start, goal, er, ec, manhattan, abort_pops):
    """Bucket A* with the Manhattan heuristic.

    Every step changes the heuristic by exactly one, so a neighbour's
    f = g + h is either the current bucket's f (a step towards the goal)
    or f + 2 (a step away). Two stacks therefore replace a heap. Cells
    are marked when generated; the one possible improvement (a cell first
    generated into the next bucket, then reached with f two smaller in
    the current bucket) is handled by re-adding it to the current stack.
    Returns (answer, f) or (None, f) when the pop budget runs out, where
    f is then a lower bound on the answer.
    """
    grid = bytearray(b"\x00" * width)
    grid += block.translate(_CELL_TABLE)
    grid += b"\x00" * width
    start += width
    goal += width
    er += 1
    grid[start] = 2
    cur_code = 2
    nxt_code = 3
    cur = [start]
    nxt = []
    f = manhattan
    pops = 0
    while cur:
        cur_append = cur.append
        nxt_append = nxt.append
        while cur:
            pos = cur.pop()
            if grid[pos] == 0:
                continue
            grid[pos] = 0
            if pos == goal:
                return f, f
            pops += 1
            if pops >= abort_pops:
                return None, f
            r, c = divmod(pos, width)
            q = pos + 1
            v = grid[q]
            if v > 1:
                if v == 4:
                    if c < ec:
                        grid[q] = cur_code
                        cur_append(q)
                    else:
                        grid[q] = nxt_code
                        nxt_append(q)
                elif v == nxt_code and c < ec:
                    grid[q] = cur_code
                    cur_append(q)
            q = pos - 1
            v = grid[q]
            if v > 1:
                if v == 4:
                    if c > ec:
                        grid[q] = cur_code
                        cur_append(q)
                    else:
                        grid[q] = nxt_code
                        nxt_append(q)
                elif v == nxt_code and c > ec:
                    grid[q] = cur_code
                    cur_append(q)
            q = pos + width
            v = grid[q]
            if v > 1:
                if v == 4:
                    if r < er:
                        grid[q] = cur_code
                        cur_append(q)
                    else:
                        grid[q] = nxt_code
                        nxt_append(q)
                elif v == nxt_code and r < er:
                    grid[q] = cur_code
                    cur_append(q)
            q = pos - width
            v = grid[q]
            if v > 1:
                if v == 4:
                    if r > er:
                        grid[q] = cur_code
                        cur_append(q)
                    else:
                        grid[q] = nxt_code
                        nxt_append(q)
                elif v == nxt_code and r > er:
                    grid[q] = cur_code
                    cur_append(q)
        cur, nxt = nxt, []
        cur_code, nxt_code = nxt_code, cur_code
        f += 2
    return -1, f


def _bitset(block, width, start, goal):
    """Breadth-first search with the frontier as a Python int bitset.

    Bit i is the cell at offset i in the block (separator column bits are
    zero in the open mask, which stops left/right wrap). Each level is a
    handful of big-int shifts and masks over the whole grid at once, which
    wins when the frontier is wide and the path is not too long.
    """
    remaining = int(block.translate(_BIT_TABLE)[::-1], 2)
    frontier = 1 << start
    remaining ^= frontier
    target = 1 << goal
    depth = 0
    while frontier:
        depth += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << width)
            | (frontier >> width)
        ) & remaining
        if frontier & target:
            return depth
        remaining ^= frontier
    return -1


def solve_block(block):
    newline = block.find(b"\n")
    cols = len(block) if newline < 0 else newline
    width = cols + 1
    rows = (len(block) + 1) // width
    start = block.find(b"S")
    goal = block.find(b"E")
    sr, sc = divmod(start, width)
    er, ec = divmod(goal, width)
    manhattan = abs(sr - er) + abs(sc - ec)
    if manhattan == 1:
        return 1
    if rows == 1 or cols == 1:
        lo, hi = (start, goal) if start < goal else (goal, start)
        return manhattan if block.find(b"#", lo, hi) < 0 else -1
    if sr == er:
        lo, hi = (start, goal) if start < goal else (goal, start)
        if block.find(b"#", lo, hi) < 0:
            return manhattan
    elif sc == ec:
        lo, hi = (start, goal) if start < goal else (goal, start)
        if b"#" not in block[lo:hi:width]:
            return manhattan
    if block.find(b"#") < 0:
        return manhattan
    cells = rows * cols
    if cells <= 2500:
        return _bidir(block, width, start, goal)
    # Open-cell share decides the first search. Counting every wall is a
    # slow scan, so large mazes are sampled at an odd stride (odd, so the
    # sample cycles through the parities of periodic wall patterns).
    if len(block) > 16384:
        sample = block[:: (len(block) // 4096) | 1]
        sample_cells = len(sample) - sample.count(b"\n")
        open_share = (sample_cells - sample.count(b"#")) * 100
        dense = open_share < 58 * sample_cells
    else:
        dense = (cells - block.count(b"#")) * 100 < 58 * cells
    # Dense, corridor-like and perfect mazes have narrow frontiers:
    # bidirectional cell BFS visits the fewest cells there. Open mazes go
    # to bucket A*, which usually walks a narrow band to the goal; if it
    # pops too many cells (barriers, no path, very twisty routes) it is
    # abandoned. The f value it reached is a lower bound on the answer:
    # bitset BFS is only restarted when that bound proves the path (or
    # the reachable region) is short, never on a long corridor.
    if dense:
        return _bidir(block, width, start, goal)
    abort_pops = min(cells // 8, 22 * manhattan)
    if abort_pops < 1200:
        abort_pops = 1200
    answer, lower = _astar(
        block, width, start, goal, er, ec, manhattan, abort_pops
    )
    if answer is not None:
        return answer
    if lower <= manhattan + 600 and lower <= 2200:
        return _bitset(block, width, start, goal)
    return _bidir(block, width, start, goal)


def solve(data):
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n")
    data = data.strip(b"\n")
    if not data:
        return ""
    return "\n".join(str(solve_block(block)) for block in data.split(b"\n\n")) + "\n"


def main():
    try:
        names = [name for name in os.listdir("/input") if name.endswith(".in")]
    except OSError:
        names = []
    if names:
        name = sorted(names)[0]
        with open("/input/" + name, "rb") as handle:
            data = handle.read()
        with open("/output/" + name[:-3] + ".out", "wb") as handle:
            handle.write(solve(data).encode())
    else:
        sys.stdout.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
