"""Simulated camera: its "frame" is the world's ground-truth pose, which the
sim detector turns into synthetic tag observations."""
from __future__ import annotations

from typing import Optional, Tuple


class SimCamera:
    def __init__(self, world) -> None:
        self._world = world

    def read(self) -> Optional[Tuple[float, float, float]]:
        return self._world.pose_tuple()

    def release(self) -> None:
        pass
