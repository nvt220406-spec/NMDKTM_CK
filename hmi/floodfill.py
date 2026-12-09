"""Flood fill and path helpers on the firmware's 33x33 maze grid.

Cells are logical (cx, cy) = (row, column), both 1..16, exactly like the robot:
NORTH -> cx - 1, EAST -> cy + 1, SOUTH -> cx + 1, WEST -> cy - 1.
Array index of a cell: (2*cx - 1, 2*cy - 1).

Same rule as canMove() in maze.h: only known walls (2, 3) block; unknown
walls (4, 5) count as open, so the distances match what the robot plans with.
"""
from __future__ import annotations

from collections import deque

from protocol import CELLS, M_HUNKNOWN, M_HWALL, M_VUNKNOWN, M_VWALL

# (d_row, d_col) for NORTH, EAST, SOUTH, WEST
DIRS = ((-1, 0), (0, 1), (1, 0), (0, -1))


def wall_value(grid, cx: int, cy: int, heading: int) -> int:
    """maze[][] value of the wall on side `heading` of cell (cx, cy)."""
    mx, my = 2 * cx - 1, 2 * cy - 1
    dr, dc = DIRS[heading]
    return grid[mx + dr][my + dc]


def blocked(grid, cx: int, cy: int, heading: int) -> bool:
    dr, dc = DIRS[heading]
    nx, ny = cx + dr, cy + dc
    if not (1 <= nx <= CELLS and 1 <= ny <= CELLS):
        return True
    return wall_value(grid, cx, cy, heading) in (M_VWALL, M_HWALL)


def flood_fill(grid, goal: tuple[int, int]) -> list[list[int]]:
    """dist[cx][cy] (index 1..16, -1 = unreachable) from the goal cell."""
    dist = [[-1] * (CELLS + 1) for _ in range(CELLS + 1)]
    gx, gy = goal
    if not (1 <= gx <= CELLS and 1 <= gy <= CELLS):
        return dist
    dist[gx][gy] = 0
    q = deque([(gx, gy)])
    while q:
        x, y = q.popleft()
        for h, (dr, dc) in enumerate(DIRS):
            if blocked(grid, x, y, h):
                continue
            nx, ny = x + dr, y + dc
            if dist[nx][ny] < 0:
                dist[nx][ny] = dist[x][y] + 1
                q.append((nx, ny))
    return dist


def path_to_cells(path: str, start: tuple[int, int], start_heading: int) -> list[tuple[int, int]]:
    """'F'/'L'/'R' commands (plannedPath) -> list of cells visited, start included."""
    x, y = start
    h = start_heading
    cells = [(x, y)]
    for ch in path:
        if ch == "L":
            h = (h + 3) % 4
        elif ch == "R":
            h = (h + 1) % 4
        elif ch == "F":
            dr, dc = DIRS[h]
            x, y = x + dr, y + dc
            cells.append((x, y))
    return cells


def compress_path(path: str) -> str:
    """'FFFRFF' -> '3F R 2F' (same as printPlannedPathCompact())."""
    out = []
    i = 0
    while i < len(path):
        if path[i] == "F":
            n = 0
            while i < len(path) and path[i] == "F":
                n += 1
                i += 1
            out.append(f"{n}F")
        else:
            out.append(path[i])
            i += 1
    return " ".join(out)


def best_direction(grid, dist, cx: int, cy: int, heading: int) -> int:
    """chooseBestDirection() from maze.h: lowest dist, straight ahead wins ties."""
    best, best_dir = 9999, heading
    for h, (dr, dc) in enumerate(DIRS):
        if blocked(grid, cx, cy, h):
            continue
        d = dist[cx + dr][cy + dc]
        if d < 0:
            continue
        if d < best or (d == best and h == heading):
            best, best_dir = d, h
    return best_dir


def route_to_goal(grid, dist, start: tuple[int, int], heading: int,
                  goal: tuple[int, int]) -> list[tuple[int, int]]:
    """Cells the robot would drive from `start` to `goal` on the current map.

    Same choice as chooseBestDirection() at every cell (lowest dist, straight
    wins ties), so it is the route the robot is planning right now. Unknown
    walls count as open, like the firmware. [] when the goal is unreachable.
    """
    x, y = start
    if not (1 <= x <= CELLS and 1 <= y <= CELLS) or dist[x][y] < 0:
        return []
    cells = [(x, y)]
    h = heading
    for _ in range(CELLS * CELLS):
        if (x, y) == tuple(goal):
            return cells
        nh = best_direction(grid, dist, x, y, h)
        dr, dc = DIRS[nh]
        nx, ny = x + dr, y + dc
        if blocked(grid, x, y, nh) or dist[nx][ny] < 0 or dist[nx][ny] >= dist[x][y]:
            return []          # no downhill step: map changed under us
        x, y, h = nx, ny, nh
        cells.append((x, y))
    return []


def build_path(grid, start: tuple[int, int], start_heading: int, goal: tuple[int, int]) -> str:
    """buildPlannedPath() from profile.h (used by the demo robot). '' if no route."""
    dist = flood_fill(grid, goal)
    x, y = start
    if dist[x][y] < 0:
        return ""
    h = start_heading
    out = []
    for _ in range(256):
        if (x, y) == goal:
            return "".join(out)
        nh = best_direction(grid, dist, x, y, h)
        diff = (nh - h) % 4
        out += {0: [], 1: ["R"], 2: ["R", "R"], 3: ["L"]}[diff]
        out.append("F")
        dr, dc = DIRS[nh]
        x, y, h = x + dr, y + dc, nh
    return ""


# --------------------------------------------------------------------------- goto
def restore_unseen(grid, visited):
    """Copy of grid with walls next to no visited cell turned back into unknown.

    Same as restoreUnseenWalls() in goto_target.h: finalizeUnknownWalls() made
    every unknown wall a wall at the goal, but only walls of cells the robot
    stood in were really seen. visited None (old firmware) = all seen.
    """
    g = [row[:] for row in grid]
    if visited is None:
        return g
    for r in range(1, CELLS):                  # horizontal wall below cell row r
        for c in range(1, CELLS + 1):
            i, j = 2 * r, 2 * c - 1
            if g[i][j] == M_HWALL and (r, c) not in visited and (r + 1, c) not in visited:
                g[i][j] = M_HUNKNOWN
    for r in range(1, CELLS + 1):              # vertical wall right of cell column c
        for c in range(1, CELLS):
            i, j = 2 * r - 1, 2 * c
            if g[i][j] == M_VWALL and (r, c) not in visited and (r, c + 1) not in visited:
                g[i][j] = M_VUNKNOWN
    return g


def goto_plan(grid, visited, start: tuple[int, int], heading: int, target: tuple[int, int]):
    """Route a goto would take now: (cells, n_known).

    cells: start .. target as the robot plans it (unknown walls open), [] when
    walls block every route. cells[:n_known] are seen cells, driven through at
    fast-run speed; from there on the robot explores cell by cell (that part
    can change on the way, when it finds new walls).
    """
    g = restore_unseen(grid, visited)
    dist = flood_fill(g, target)
    cells = route_to_goal(g, dist, start, heading, target)
    if not cells:
        return [], 0
    seen = visited if visited is not None else None
    n = 1
    while n < len(cells) and (seen is None or cells[n] in seen):
        n += 1
    return cells, n
