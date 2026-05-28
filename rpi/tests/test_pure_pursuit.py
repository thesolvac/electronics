import math

from autoproject.algorithms import pure_pursuit


def test_empty_path_stops():
    v, w = pure_pursuit.step((0.0, 0.0, 0.0), [], 0.25, 0.15)
    assert (v, w) == (0.0, 0.0)


def test_straight_ahead_zero_curvature():
    path = [(x * 0.1, 0.0) for x in range(11)]   # along +x
    v, w = pure_pursuit.step((0.0, 0.0, 0.0), path, 0.25, 0.15)
    assert math.isclose(v, 0.15)
    assert math.isclose(w, 0.0, abs_tol=1e-9)


def test_target_to_left_turns_left():
    # path turns up (+y); robot facing +x should command positive omega (CCW).
    path = [(0.0, y * 0.1) for y in range(11)]
    v, w = pure_pursuit.step((0.0, 0.0, 0.0), path, 0.25, 0.15)
    assert v > 0.0
    assert w > 0.0


def test_lookahead_point_selection():
    path = [(x * 0.1, 0.0) for x in range(11)]    # 0.0 .. 1.0
    target = pure_pursuit._find_lookahead_point((0.0, 0.0, 0.0), path, 0.25)
    assert math.isclose(target[0], 0.3, abs_tol=1e-9)   # first point >= 0.25 ahead


def test_lookahead_falls_back_to_goal_near_end():
    path = [(x * 0.1, 0.0) for x in range(11)]
    target = pure_pursuit._find_lookahead_point((0.95, 0.0, 0.0), path, 0.25)
    assert target == path[-1]
