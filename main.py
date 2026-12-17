"""Fastest maze shortest-path solver.

Hybrid strategy, chosen per maze:
  * trivial cases (1 row / 1 column, adjacent S/E, no walls) answered
    directly with C-speed byte scans;
  * dense mazes (sampled wall density > 45%, e.g. perfect mazes and
    serpentines whose shortest path can be tens of thousands of moves)
    use a level-by-level cell BFS over a padded bytearray;
  * everything else uses a bitset BFS: the whole frontier is one Python
    big int, expanded a level at a time with shifts.  This is far faster
    when the path is not much longer than the Manhattan distance, but its
    cost grows with path length x grid size, so the frontier size is
    checked at doubling depths and the search switches to the cell BFS
    (converting the visited bitset to a bytearray) if the frontier stays
    tiny / stops growing, which signals a corridor-like maze.

The newline at the end of each row doubles as a padding wall column, so
neither search needs bounds or wrap-around checks: horizontal moves land
on the newline (a wall) instead of wrapping to the next row, and the cell
BFS adds one padding row above and below.
"""
import os

# '#' and '\n' -> wall; '.', 'S', 'E' -> open.  (No other bytes occur.)
_BIT_TAB = bytes.maketrans(b"#\n.SE", b"00111")          # for int(..., 2)
_WALL_TAB = bytes.maketrans(b"#\n.SE", b"\x01\x01\x00\x00\x00")
_BIN_TAB = bytes.maketrans(b"01", b"\x00\x01")


def _cell_bfs(vis, frontier, depth, exit_cell, width):
    """Level BFS continuing from `frontier` (cells at `depth`).

    `vis` is a bytearray with 1 for walls and visited cells; it is padded
    so every neighbour index of a frontier cell is in range.
    """
    while frontier:
        depth += 1
        nxt = []
        append = nxt.append
        for u in frontier:
            v = u - 1
            if not vis[v]:
                vis[v] = 1
                append(v)
            v = u + 1
            if not vis[v]:
                vis[v] = 1
                append(v)
            v = u - width
            if not vis[v]:
                vis[v] = 1
                append(v)
            v = u + width
            if not vis[v]:
                vis[v] = 1
                append(v)
        if exit_cell in nxt:
            return depth
        frontier = nxt
    return -1


def _cell_solve(maze, width, start, exit_cell):
    vis = bytearray(b"\x01" * width)
    vis += maze.translate(_WALL_TAB)
    vis += b"\x01" * (width + 1)
    vis[start + width] = 1
    return _cell_bfs(vis, [start + width], 0, exit_cell + width, width)


def solve(maze):
    """Shortest S->E path length in one maze (bytes, rows joined by LF)."""
    nl = maze.find(10)
    n = len(maze)
    cols = nl if nl >= 0 else n
    width = cols + 1 if nl >= 0 else cols  # +1: the newline column
    start = maze.find(83)   # 'S'
    exit_cell = maze.find(69)  # 'E'

    if nl < 0 or cols == 1:
        lo, hi = (start, exit_cell) if start < exit_cell else (exit_cell, start)
        if 35 in maze[lo:hi]:  # a wall between them on the only line
            return -1
        return (hi - lo) // width if cols == 1 and nl >= 0 else hi - lo

    sr, sc = divmod(start, width)
    er, ec = divmod(exit_cell, width)
    manh = abs(sr - er) + abs(sc - ec)
    if manh == 1:
        return 1

    # Wall density decides the search.  An exact count is slow when there
    # are many walls, so large mazes are sampled at four spread offsets;
    # a zero sample is confirmed with an exact count (cheap when the maze
    # really has no walls, and then the answer is the Manhattan distance).
    if n <= 8192:
        walls = maze.count(35)
        if walls == 0:
            return manh
        density = walls / n
    else:
        sample = (maze[:2048] + maze[n // 3:n // 3 + 2048]
                  + maze[2 * n // 3:2 * n // 3 + 2048] + maze[-2048:])
        sampled_walls = sample.count(35)
        if sampled_walls == 0 and maze.count(35) == 0:
            return manh
        density = sampled_walls / len(sample)

    # Strategy switch: above ~45% walls (or a very long Manhattan span)
    # the path is likely corridor-like, so per-cell BFS beats paying
    # O(grid) big-int shifts for each of potentially many levels.
    if density > 0.45 or manh > 3000:
        return _cell_solve(maze, width, start, exit_cell)

    # Bitset BFS.  Bit n-1-i represents byte i of the maze, so neighbours
    # of a frontier are its shifts by 1 (left/right) and by width
    # (up/down); the newline bits are 0, which blocks row wrap-around.
    unvisited = int(maze.translate(_BIT_TAB), 2)
    frontier = 1 << (n - 1 - start)
    target = 1 << (n - 1 - exit_cell)
    unvisited ^= frontier
    depth = 0
    next_check = 32
    prev_frontier = 0
    # A bitset level costs ~n/1600 cell-BFS frontier cells; below that
    # frontier size the cell BFS is cheaper per level.
    thresh = max(2, n // 1600)
    while frontier:
        depth += 1
        frontier = ((frontier << 1) | (frontier >> 1)
                    | (frontier << width) | (frontier >> width)) & unvisited
        if frontier & target:
            return depth
        unvisited ^= frontier
        if depth == next_check:
            size = frontier.bit_count()
            if ((size <= 6 and n > 20000
                    and (not prev_frontier or size * 4 <= prev_frontier * 5))
                    or (depth >= 128 and prev_frontier
                        and size < thresh // 2
                        and size * 4 <= prev_frontier * 5)
                    or (depth >= 2048 and size < thresh * 2)
                    or (depth > 4 * manh + 256 and size < thresh)):
                # Corridor-like: convert visited set + frontier and
                # continue with the cell BFS at the current depth.
                blocked = ((1 << n) - 1) ^ unvisited
                vis = bytearray(b"\x01" * width)
                vis += bin(blocked)[2:].zfill(n).encode().translate(_BIN_TAB)
                vis += b"\x01" * (width + 1)
                cells = []
                bits = frontier
                while bits:
                    lsb = bits & -bits
                    cells.append(n - lsb.bit_length() + width)
                    bits ^= lsb
                return _cell_bfs(vis, cells, depth, exit_cell + width, width)
            prev_frontier = size
            next_check *= 2
    return -1


def main():
    name = next(f for f in os.listdir("/input") if f.endswith(".in"))
    with open(os.path.join("/input", name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(solve(maze)) for maze in data.split(b"\n\n")]
    os.makedirs("/output", exist_ok=True)
    with open(os.path.join("/output", name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
