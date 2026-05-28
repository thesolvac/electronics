import math

from autoproject.algorithms import astar
from autoproject.algorithms.occupancy_grid import OccupancyGrid


def empty_grid():
    return OccupancyGrid(resolution=0.1, x_min=0.0, y_min=0.0, x_max=1.0, y_max=1.0)


def test_path_endpoints_on_empty_grid():
    g = empty_grid()
    path = astar.plan(g, (0.05, 0.05), (0.95, 0.95))
    assert path is not None
    # endpoints land in the start/goal cells
    assert g.world_to_cell(*path[0]) == g.world_to_cell(0.05, 0.05)
    assert g.world_to_cell(*path[-1]) == g.world_to_cell(0.95, 0.95)


def test_diagonal_is_shortest_on_empty_grid():
    g = empty_grid()
    path = astar.plan(g, (0.05, 0.05), (0.95, 0.95))
    # 9x9 diagonal move => 10 cells incl. both ends
    assert len(path) == 10


def test_deterministic_across_runs():
    g = empty_grid()
    p1 = astar.plan(g, (0.05, 0.05), (0.95, 0.05))
    p2 = astar.plan(g, (0.05, 0.05), (0.95, 0.05))
    assert p1 == p2


def test_path_avoids_obstacle():
    g = empty_grid()
    # wall across the middle, leaving a gap at the top row
    for cy in range(0, 9):
        g._mark_point(*g.cell_to_world(5, cy))
    g.inflate()
    path = astar.plan(g, (0.05, 0.05), (0.95, 0.05))
    assert path is not None
    for x, y in path:
        cx, cy = g.world_to_cell(x, y)
        assert not g.cell_occupied(cx, cy)


def test_no_path_when_walled_off():
    g = empty_grid()
    for cy in range(0, 10):       # full vertical wall, no gap
        g._mark_point(*g.cell_to_world(5, cy))
    g.inflate()
    assert astar.plan(g, (0.05, 0.05), (0.95, 0.05)) is None


def test_start_snaps_out_of_obstacle():
    g = empty_grid()
    g._mark_point(0.05, 0.05)     # start cell occupied
    g.inflate()
    path = astar.plan(g, (0.05, 0.05), (0.95, 0.95))
    assert path is not None       # snapped to a nearby free cell
