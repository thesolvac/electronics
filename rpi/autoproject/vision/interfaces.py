"""Vision interfaces — the sim/real seam for the camera and tag detector.

A detection is a dict: ``{"id": int, "range": float (m), "bearing": float (rad),
"center_px": (u, v) | None}``. ``bearing`` is the angle to the tag in the robot
frame (left positive).

The "frame" object flowing camera -> detector is implementation-defined: a BGR
``numpy`` image in real mode, a ground-truth pose tuple in sim. Both honour the
same ``detect(frame) -> list[detection]`` contract.
"""
from __future__ import annotations

from typing import Any, Optional, Protocol


class ICamera(Protocol):
    def read(self) -> Optional[Any]:
        """Return the next frame, or ``None`` if unavailable."""

    def release(self) -> None:
        ...


class IAprilTagDetector(Protocol):
    def detect(self, frame: Any) -> list[dict]:
        ...
