"""2D occupancy grid with obstacle inflation (deliverable #4).

Pure data structure: no file or hardware I/O. World coordinates are metres;
cells are addressed ``(cx, cy)`` = (column, row). Out-of-bounds cells count as
occupied so the planner never leaves the map.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional

import numpy as np
from scipy import ndimage


class OccupancyGrid:
    def __init__(
        self,
        resolution: float,
        x_min: float,
        y_min: float,
        x_max: float,
        y_max: float,
        inflation_radius: float = 0.0,
    ) -> None:
        self.resolution = float(resolution)
        self.x_min, self.y_min = float(x_min), float(y_min)
        self.x_max, self.y_max = float(x_max), float(y_max)
        self.inflation_radius = float(inflation_radius)
        self.n_cols = int(math.ceil((x_max - x_min) / resolution))
        self.n_rows = int(math.ceil((y_max - y_min) / resolution))
        # _base: raw obstacles; _occ: obstacles after inflation (what planning uses).
        self._base = np.zeros((self.n_rows, self.n_cols), dtype=bool)
        self._occ = self._base.copy()

    # -- coordinate transforms ------------------------------------------------
    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        cx = int(math.floor((x - self.x_min) / self.resolution))
        cy = int(math.floor((y - self.y_min) / self.resolution))
        return cx, cy

    def cell_to_world(self, cx: int, cy: int) -> tuple[float, float]:
        x = self.x_min + (cx + 0.5) * self.resolution
        y = self.y_min + (cy + 0.5) * self.resolution
        return x, y

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.n_cols and 0 <= cy < self.n_rows

    # -- occupancy queries ----------------------------------------------------
    def cell_occupied(self, cx: int, cy: int) -> bool:
        """Inflated occupancy. Out-of-bounds is treated as occupied."""
        if not self.in_bounds(cx, cy):
            return True
        return bool(self._occ[cy, cx])

    def base_occupied(self, cx: int, cy: int) -> bool:
        """Raw (un-inflated) occupancy, e.g. for sensor ray-casting."""
        if not self.in_bounds(cx, cy):
            return True
        return bool(self._base[cy, cx])

    # -- obstacle insertion ---------------------------------------------------
    def _mark_rect(self, x0: float, y0: float, x1: float, y1: float) -> None:
        cx0, cy0 = self.world_to_cell(x0, y0)
        cx1, cy1 = self.world_to_cell(x1, y1)
        (cx0, cx1), (cy0, cy1) = sorted((cx0, cx1)), sorted((cy0, cy1))
        for cy in range(max(0, cy0), min(self.n_rows, cy1 + 1)):
            for cx in range(max(0, cx0), min(self.n_cols, cx1 + 1)):
                self._base[cy, cx] = True

    def _mark_point(self, x: float, y: float) -> None:
        cx, cy = self.world_to_cell(x, y)
        if self.in_bounds(cx, cy):
            self._base[cy, cx] = True

    def add_obstacle(self, world_xy: tuple[float, float]) -> None:
        """Mark a point obstacle at runtime and re-inflate (for replanning)."""
        self._mark_point(*world_xy)
        self.inflate()

    def inflate(self) -> None:
        """Grow obstacles by ``inflation_radius`` (a robot-radius margin)."""
        r = int(math.ceil(self.inflation_radius / self.resolution))
        if r <= 0:
            self._occ = self._base.copy()
            return
        yy, xx = np.ogrid[-r : r + 1, -r : r + 1]
        disk = (xx * xx + yy * yy) <= r * r
        self._occ = ndimage.binary_dilation(self._base, structure=disk)

    # -- construction from config ---------------------------------------------
    @classmethod
    def from_config(cls, map_params) -> "OccupancyGrid":
        b = map_params.bounds
        grid = cls(
            resolution=map_params.resolution,
            x_min=b.x_min,
            y_min=b.y_min,
            x_max=b.x_max,
            y_max=b.y_max,
            inflation_radius=map_params.inflation_radius_m,
        )
        for obs in map_params.obstacles:
            if obs.type == "rect":
                grid._mark_rect(obs.x_min, obs.y_min, obs.x_max, obs.y_max)
            else:  # point
                grid._mark_point(obs.x, obs.y)
        return grid

    # -- helpers --------------------------------------------------------------
    def raycast(self, x: float, y: float, theta: float, max_range: float) -> float:
        """Distance (m) to the first raw obstacle along ``theta``, or ``max_range``."""
        step = self.resolution * 0.5
        n = int(max_range / step)
        cs, sn = math.cos(theta), math.sin(theta)
        for i in range(1, n + 1):
            d = i * step
            cx, cy = self.world_to_cell(x + d * cs, y + d * sn)
            if self.base_occupied(cx, cy):
                return d
        return max_range
