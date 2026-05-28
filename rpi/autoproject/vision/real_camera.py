"""Real camera capture via OpenCV. Guards against a missing device and dropped
frames (the book's noted ``VideoCapture`` gotcha)."""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np


class RealCamera:
    def __init__(self, device_index: int = 0) -> None:
        self._cap = cv2.VideoCapture(device_index)
        if self._cap is None or not self._cap.isOpened():
            raise RuntimeError(f"Could not open camera at index {device_index}")

    def read(self) -> Optional[np.ndarray]:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        return frame

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
