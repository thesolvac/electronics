"""EKF pose fusion (book §15.3.2): wheel odometry prediction corrected by
AprilTag range/bearing observations of known landmarks.

State ``x = [x, y, theta]``. Measurement ``z = [range, bearing]`` where bearing
is clockwise-positive from heading (matches the detector). Jacobians F and H are
derived by hand below.
"""
from __future__ import annotations

import math

import numpy as np
from filterpy.kalman import ExtendedKalmanFilter

_EPS = 1e-9


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _residual(a, b):
    y = a - b
    y[1] = _wrap(y[1])          # wrap the bearing residual
    return y


class PoseFusion:
    def __init__(self, start_pose, wheelbase, q_diag, r_diag, p0_diag) -> None:
        self.b = float(wheelbase)
        self.ekf = ExtendedKalmanFilter(dim_x=3, dim_z=2)
        self.ekf.x = np.array([start_pose[0], start_pose[1], start_pose[2]], dtype=float)
        self.ekf.P = np.diag(np.asarray(p0_diag, dtype=float))
        self.ekf.Q = np.diag(np.asarray(q_diag, dtype=float))
        self.ekf.R = np.diag(np.asarray(r_diag, dtype=float))

    @property
    def x(self) -> np.ndarray:
        return self.ekf.x.copy()

    def predict(self, dl: float, dr: float) -> None:
        """Propagate state with per-wheel distances (m) and update covariance."""
        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / self.b
        x, y, th = self.ekf.x
        th_mid = th + 0.5 * dth
        self.ekf.x = np.array(
            [x + ds * math.cos(th_mid), y + ds * math.sin(th_mid), _wrap(th + dth)]
        )
        # Jacobian of the motion model w.r.t. the state.
        F = np.array(
            [
                [1.0, 0.0, -ds * math.sin(th_mid)],
                [0.0, 1.0, ds * math.cos(th_mid)],
                [0.0, 0.0, 1.0],
            ]
        )
        self.ekf.F = F
        self.ekf.P = F @ self.ekf.P @ F.T + self.ekf.Q

    def update(self, z, landmark_xy) -> None:
        lx, ly = landmark_xy

        def Hx(state):
            dx, dy = lx - state[0], ly - state[1]
            r = math.hypot(dx, dy)
            return np.array([r, _wrap(state[2] - math.atan2(dy, dx))])

        def HJacobian(state):
            dx, dy = lx - state[0], ly - state[1]
            q = max(dx * dx + dy * dy, _EPS)
            r = math.sqrt(q)
            return np.array(
                [
                    [-dx / r, -dy / r, 0.0],
                    [-dy / q, dx / q, 1.0],
                ]
            )

        self.ekf.update(
            np.asarray(z, dtype=float),
            HJacobian=HJacobian,
            Hx=Hx,
            residual=_residual,
        )
        self.ekf.x[2] = _wrap(self.ekf.x[2])
