"""Robot comms interface — the sim/real seam for talking to the ESP32.

``poll()`` returns a list of event dicts since the last call and updates the
cached telemetry (encoders, ultrasonic distances). Event shapes:
  ``{"type": "OBSTACLE", "side": "front"|"rear", "distance": float (m)}``
  ``{"type": "SLIP"}``
  ``{"type": "DONE"}``
Distances are metres; encoder values are cumulative counts.
"""
from __future__ import annotations

from typing import Protocol


class IRobotComms(Protocol):
    def open(self) -> None: ...
    def close(self) -> None: ...

    def move(self, v_left: float, v_right: float) -> None:
        """Command per-wheel linear speeds (m/s)."""

    def stop(self) -> None: ...

    def poll(self) -> list[dict]:
        """Drain telemetry/events; return event dicts."""

    def encoders(self) -> tuple[float, float]:
        """Latest cumulative (left, right) encoder counts."""

    def front_distance(self) -> float: ...
    def rear_distance(self) -> float: ...
