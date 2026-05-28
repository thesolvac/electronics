"""Synthetic AprilTag detector for simulation.

Given the robot's ground-truth pose (the sim "frame"), emit range/bearing to
every known tag within range and field of view. Bearing is clockwise-positive
from the robot heading, matching the real detector's ``atan2(x, z)``.
"""
from __future__ import annotations

import math


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class SimAprilTagDetector:
    def __init__(self, tags, max_range_m: float, fov_rad: float) -> None:
        # tags: iterable with .id, .x, .y attributes (config TagPose).
        self._tags = list(tags)
        self._max_range = float(max_range_m)
        self._fov = float(fov_rad)

    def detect(self, pose) -> list[dict]:
        if pose is None:
            return []
        x, y, theta = pose
        out = []
        for t in self._tags:
            dx, dy = t.x - x, t.y - y
            rng = math.hypot(dx, dy)
            if rng > self._max_range:
                continue
            bearing = _wrap(theta - math.atan2(dy, dx))  # clockwise-positive
            if abs(bearing) > self._fov / 2.0:
                continue
            out.append(
                {"id": t.id, "range": rng, "bearing": bearing, "center_px": None}
            )
        return out
