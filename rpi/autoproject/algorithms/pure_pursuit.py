"""Pure-pursuit path follower (book §15.3.3).

Given the current pose and a world-coordinate path, return ``(v, omega)``:
forward speed and angular rate that steer toward a lookahead point.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence

Pose = Sequence[float]                 # (x, y, theta)
Point = Sequence[float]                # (x, y)
Path = Sequence[Point]


def _find_lookahead_point(pose: Pose, path: Path, lookahead_m: float) -> Optional[Point]:
    """First path point at least ``lookahead_m`` ahead of the nearest path point.

    Falls back to the final point (the goal) when the robot is within a
    lookahead of the path end.
    """
    if not path:
        return None
    x, y = pose[0], pose[1]
    dists = [math.hypot(px - x, py - y) for px, py in path]
    i0 = min(range(len(path)), key=lambda i: dists[i])  # nearest point index
    for i in range(i0, len(path)):
        if dists[i] >= lookahead_m:
            return path[i]
    return path[-1]


def step(pose: Pose, path: Path, lookahead_m: float, speed_mps: float):
    x, y, theta = pose
    target = _find_lookahead_point(pose, path, lookahead_m)
    if target is None:
        return 0.0, 0.0
    dx, dy = target[0] - x, target[1] - y
    # Transform target into the robot frame.
    local_x = math.cos(theta) * dx + math.sin(theta) * dy
    local_y = -math.sin(theta) * dx + math.cos(theta) * dy
    L = math.hypot(local_x, local_y)
    if abs(local_y) < 1e-6:
        return speed_mps, 0.0                  # straight ahead
    curvature = 2.0 * local_y / (L * L)        # arc through target
    return speed_mps, curvature * speed_mps    # (v, omega)
