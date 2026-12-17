[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/nidieys9-cell/maze-path-02/rank.svg)](https://make.fun)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/nidieys9-cell/maze-path-02/reward.svg)](https://make.fun)

# Maze shortest-path solver

`main.py` reads the sole `/input/<id>.in` file (mazes separated by one
empty line) and writes one shortest-path length per maze to
`/output/<id>.out` (`-1` if unreachable). Standard library only.

Per maze it picks between a big-int bitset BFS (fast when the path is
close to the Manhattan distance), a level-by-level cell BFS over a
padded bytearray (fast for dense/corridor mazes with very long paths),
and direct answers for 1-row/1-column, adjacent, and wall-free mazes.
The bitset search monitors its frontier size and switches to the cell
BFS mid-search if the maze turns out to be corridor-like.
