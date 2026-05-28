"""A* path planner on an occupancy grid (deliverable #1, book §15.3.1).

8-connectivity, Euclidean (admissible) heuristic. Two book-specified details:
  * if the start cell is occupied (inside an inflation margin), snap to the
    nearest free cell;
  * a monotonic counter tie-breaker in the heap so equal f-scores resolve
    deterministically (stable paths across runs).

Returns a list of world-coordinate waypoints ``[(x, y), ...]`` or ``None``.
"""
from __future__ import annotations

import heapq
import math
from typing import Optional

_SQRT2 = math.sqrt(2.0)
# (dx, dy, cost_factor); diagonals cost ~1.414 cells.
_NEIGHBOURS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2),
]


def _heuristic(x: int, y: int, gx: int, gy: int) -> float:
    return math.hypot(gx - x, gy - y)  # Euclidean, admissible


def _nearest_free_cell(grid, sx: int, sy: int) -> Optional[tuple[int, int]]:
    """Snap an occupied start to the nearest free cell via an outward ring search."""
    if not grid.cell_occupied(sx, sy):
        return (sx, sy)
    max_r = max(grid.n_rows, grid.n_cols)
    for r in range(1, max_r + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:  # ring perimeter only
                    continue
                nx, ny = sx + dx, sy + dy
                if not grid.cell_occupied(nx, ny):
                    return (nx, ny)
    return None


def _reconstruct(came_from, start, goal, grid) -> list[tuple[float, float]]:
    cell = goal
    cells = [cell]
    while cell != start:
        cell = came_from[cell]
        cells.append(cell)
    cells.reverse()
    return [grid.cell_to_world(cx, cy) for cx, cy in cells]


def plan(grid, start_xy, goal_xy) -> Optional[list[tuple[float, float]]]:
    sx, sy = grid.world_to_cell(*start_xy)
    gx, gy = grid.world_to_cell(*goal_xy)

    snapped = _nearest_free_cell(grid, sx, sy)
    if snapped is None:
        return None
    sx, sy = snapped

    open_heap = [(0.0, 0, sx, sy)]          # (f, tie, x, y)
    came_from: dict = {}
    g_score = {(sx, sy): 0.0}
    counter = 0

    while open_heap:
        _, _, x, y = heapq.heappop(open_heap)
        if (x, y) == (gx, gy):
            return _reconstruct(came_from, (sx, sy), (gx, gy), grid)
        for dx, dy, cost_factor in _NEIGHBOURS:
            nx, ny = x + dx, y + dy
            if grid.cell_occupied(nx, ny):
                continue
            tentative_g = g_score[(x, y)] + cost_factor * grid.resolution
            if tentative_g < g_score.get((nx, ny), math.inf):
                g_score[(nx, ny)] = tentative_g
                f = tentative_g + _heuristic(nx, ny, gx, gy) * grid.resolution
                counter += 1
                heapq.heappush(open_heap, (f, counter, nx, ny))
                came_from[(nx, ny)] = (x, y)
    return None
