"""Minimal differential-drive world for simulation.

Shared by ``SimComms`` (motion + encoders + ultrasonics) and ``SimCamera``
(ground-truth pose). Integrates the last commanded wheel speeds and exposes
cumulative encoder counts consistent with those speeds.
"""
from __future__ import annotations

import math

# HC-SR04 effective max range (physical sensor limit), used to clamp ray-casts.
_ULTRASONIC_MAX_M = 4.0


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class SimWorld:
    def __init__(self, grid, start_pose, wheel_radius, wheelbase, counts_per_rev):
        self.grid = grid
        self.x, self.y, self.theta = (float(v) for v in start_pose)
        self.r = float(wheel_radius)
        self.b = float(wheelbase)
        self.cpr = int(counts_per_rev)
        self.v_l = 0.0
        self.v_r = 0.0
        self.enc_l = 0.0          # cumulative counts (matches AS5600 unwrap)
        self.enc_r = 0.0

    def set_wheel_speeds(self, v_l: float, v_r: float) -> None:
        self.v_l, self.v_r = float(v_l), float(v_r)

    def step(self, dt: float) -> None:
        ds = 0.5 * (self.v_l + self.v_r) * dt
        dth = (self.v_r - self.v_l) / self.b * dt
        th_mid = self.theta + 0.5 * dth
        self.x += ds * math.cos(th_mid)
        self.y += ds * math.sin(th_mid)
        self.theta = _wrap(self.theta + dth)
        counts_per_m = self.cpr / (2.0 * math.pi * self.r)
        self.enc_l += self.v_l * dt * counts_per_m
        self.enc_r += self.v_r * dt * counts_per_m

    def pose_tuple(self):
        return (self.x, self.y, self.theta)

    def front_distance(self) -> float:
        return self.grid.raycast(self.x, self.y, self.theta, _ULTRASONIC_MAX_M)

    def rear_distance(self) -> float:
        return self.grid.raycast(self.x, self.y, self.theta + math.pi, _ULTRASONIC_MAX_M)
