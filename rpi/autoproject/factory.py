"""Dependency-injection seam: build Sim* or Real* implementations from config.

A single ``mode: sim|real`` field in runtime.yaml decides which concrete
comms / detector / camera are wired up. The rest of the code depends only on
the interfaces, so identical logic runs in simulation and on hardware.
"""
from __future__ import annotations

import math

from .config import Config


def build(cfg: Config, grid):
    """Return ``(comms, detector, camera)`` for the configured mode.

    ``grid`` is required in sim mode (ultrasonic ray-casting); ignored in real.
    """
    if cfg.runtime.mode == "sim":
        from .comms.sim_comms import SimComms
        from .sim_world import SimWorld
        from .vision.sim_camera import SimCamera
        from .vision.sim_detector import SimAprilTagDetector

        dt = 1.0 / cfg.control.loop_hz
        start = (cfg.runtime.start.x, cfg.runtime.start.y, cfg.runtime.start.theta)
        world = SimWorld(
            grid,
            start,
            cfg.robot.wheel_radius_m,
            cfg.robot.wheelbase_m,
            cfg.localization.counts_per_rev,
        )
        comms = SimComms(world, dt, cfg.sensing.obstacle_stop_m)
        camera = SimCamera(world)
        detector = SimAprilTagDetector(
            cfg.map.apriltags,
            cfg.runtime.camera.max_range_m,
            math.radians(cfg.runtime.camera.fov_deg),
        )
        return comms, detector, camera

    # real mode
    from .comms.real_comms import RealComms
    from .vision.real_camera import RealCamera
    from .vision.real_detector import RealAprilTagDetector

    comms = RealComms(
        cfg.runtime.serial.port, cfg.runtime.serial.baud, cfg.sensing.obstacle_stop_m
    )
    camera = RealCamera(cfg.runtime.camera.device_index)
    detector = RealAprilTagDetector(
        cfg.runtime.camera.intrinsics.as_tuple(), cfg.runtime.camera.tag_size_m
    )
    return comms, detector, camera
