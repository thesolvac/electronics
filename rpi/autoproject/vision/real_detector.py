"""AprilTag detection with range/bearing via OpenCV + pupil-apriltags
(deliverable #3, book §15.3.3).

``pose_t`` is the tag translation (x, y, z) in the camera frame: x right,
y down, z forward. Range and bearing are computed in the ground plane (x, z).
"""
from __future__ import annotations

import math

import cv2
from pupil_apriltags import Detector


class RealAprilTagDetector:
    def __init__(self, cam_intrinsics, tag_size_m: float) -> None:
        self._det = Detector(families="tag36h11")
        self._cam = tuple(cam_intrinsics)      # (fx, fy, cx, cy)
        self._tag_size = float(tag_size_m)

    def detect(self, frame_bgr) -> list[dict]:
        if frame_bgr is None:                  # guard dropped frames
            return []
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        results = self._det.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=self._cam,
            tag_size=self._tag_size,
        )
        out = []
        for r in results:
            x, _, z = r.pose_t.flatten()       # camera-frame translation
            range_m = float((x * x + z * z) ** 0.5)
            bearing = float(math.atan2(x, z))  # angle to tag
            out.append(
                {
                    "id": int(r.tag_id),
                    "range": range_m,
                    "bearing": bearing,
                    "center_px": tuple(r.center),
                }
            )
        return out
