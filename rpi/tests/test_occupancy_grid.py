import math

from autoproject.algorithms.occupancy_grid import OccupancyGrid


def make_grid(inflation=0.0):
    return OccupancyGrid(resolution=0.1, x_min=0.0, y_min=0.0,
                         x_max=1.0, y_max=1.0, inflation_radius=inflation)


def test_dimensions():
    g = make_grid()
    assert g.n_cols == 10 and g.n_rows == 10


def test_world_cell_roundtrip():
    g = make_grid()
    cx, cy = g.world_to_cell(0.25, 0.85)
    assert (cx, cy) == (2, 8)
    x, y = g.cell_to_world(cx, cy)
    # cell centre is within half a cell of the original point
    assert abs(x - 0.25) <= g.resolution and abs(y - 0.85) <= g.resolution


def test_out_of_bounds_is_occupied():
    g = make_grid()
    assert g.cell_occupied(-1, 0)
    assert g.cell_occupied(0, 100)
    assert not g.cell_occupied(0, 0)


def test_point_obstacle_and_inflation():
    g = make_grid(inflation=0.0)
    g._mark_point(0.55, 0.55)
    g.inflate()
    assert g.cell_occupied(5, 5)
    assert not g.cell_occupied(4, 5)

    g2 = make_grid(inflation=0.2)   # 2-cell radius
    g2._mark_point(0.55, 0.55)
    g2.inflate()
    assert g2.cell_occupied(5, 5)
    assert g2.cell_occupied(4, 5)   # within 2 cells
    assert g2.cell_occupied(5, 7)


def test_add_obstacle_reinflates():
    g = make_grid(inflation=0.1)
    assert not g.cell_occupied(5, 5)
    g.add_obstacle((0.55, 0.55))
    assert g.cell_occupied(5, 5)
    assert g.cell_occupied(4, 5)    # neighbour inflated


def test_raycast_hits_obstacle():
    g = make_grid()
    g._mark_point(0.85, 0.05)       # obstacle to the right of origin row
    g.inflate()
    d = g.raycast(0.05, 0.05, 0.0, 1.0)   # ray along +x
    assert math.isclose(d, 0.8, abs_tol=0.1)
    # ray along +y, no obstacle within range -> returns max_range
    d_clear = g.raycast(0.05, 0.05, math.pi / 2, 0.5)
    assert math.isclose(d_clear, 0.5, abs_tol=1e-6)
