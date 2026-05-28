"""Wheel odometry: encoder deltas -> pose delta via midpoint arc integration."""
from __future__ import annotations

import math

import numpy as np


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class WheelOdometry:
    def __init__(self, wheel_radius: float, wheelbase: float, counts_per_rev: int) -> None:
        self.r = float(wheel_radius)
        self.b = float(wheelbase)
        self.cpr = int(counts_per_rev)
        self._last: tuple[float, float] | None = None

    def deltas(self, enc_l: float, enc_r: float) -> tuple[float, float]:
        """Per-wheel travelled distance (m) since the previous call."""
        if self._last is None:
            self._last = (enc_l, enc_r)
            return 0.0, 0.0
        dl_counts = enc_l - self._last[0]
        dr_counts = enc_r - self._last[1]
        self._last = (enc_l, enc_r)
        m_per_count = 2.0 * math.pi * self.r / self.cpr
        return dl_counts * m_per_count, dr_counts * m_per_count

    def integrate(self, pose, dl: float, dr: float) -> np.ndarray:
        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / self.b
        x, y, th = pose
        th_mid = th + 0.5 * dth
        return np.array([x + ds * math.cos(th_mid), y + ds * math.sin(th_mid), _wrap(th + dth)])

    def update(self, pose, enc_l: float, enc_r: float) -> np.ndarray:
        return self.integrate(pose, *self.deltas(enc_l, enc_r))
