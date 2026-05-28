"""Typed configuration loaded from config/*.yaml and validated with pydantic.

All tunables live in YAML; nothing in the code carries a magic number. Always
parse with ``yaml.safe_load`` (never ``yaml.load``).
"""
from __future__ import annotations

import pathlib
from typing import Annotated, Literal, Union

import yaml
from pydantic import BaseModel, Field


# ---- robot_params.yaml ------------------------------------------------------
class RobotParams(BaseModel):
    wheel_radius_m: float
    wheelbase_m: float
    steps_per_rev: int
    microstep: int
    max_speed_mps: float
    max_omega_radps: float


class ControlParams(BaseModel):
    lookahead_m: float
    cruise_speed_mps: float
    goal_tol_m: float
    goal_tol_rad: float
    turn_kp: float
    loop_hz: float
    slip_relocalize_timeout_s: float = 3.0


class SensingParams(BaseModel):
    obstacle_stop_m: float


class EKFParams(BaseModel):
    q_diag: list[float]
    r_diag: list[float]
    p0_diag: list[float]


class LocalizationParams(BaseModel):
    counts_per_rev: int
    use_ekf: bool
    ekf: EKFParams


class _RobotFile(BaseModel):
    robot: RobotParams
    control: ControlParams
    sensing: SensingParams
    localization: LocalizationParams


# ---- map.yaml ---------------------------------------------------------------
class Bounds(BaseModel):
    x_min: float
    y_min: float
    x_max: float
    y_max: float


class RectObstacle(BaseModel):
    type: Literal["rect"]
    x_min: float
    y_min: float
    x_max: float
    y_max: float


class PointObstacle(BaseModel):
    type: Literal["point"]
    x: float
    y: float


Obstacle = Annotated[Union[RectObstacle, PointObstacle], Field(discriminator="type")]


class TagPose(BaseModel):
    id: int
    x: float
    y: float
    theta: float


class MapParams(BaseModel):
    resolution: float
    bounds: Bounds
    inflation_radius_m: float
    obstacles: list[Obstacle] = []
    apriltags: list[TagPose] = []


class _MapFile(BaseModel):
    map: MapParams


# ---- runtime.yaml -----------------------------------------------------------
class Pose2D(BaseModel):
    x: float
    y: float
    theta: float = 0.0


class Intrinsics(BaseModel):
    fx: float
    fy: float
    cx: float
    cy: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (self.fx, self.fy, self.cx, self.cy)


class CameraParams(BaseModel):
    intrinsics: Intrinsics
    tag_size_m: float
    device_index: int = 0
    fov_deg: float = 70.0
    max_range_m: float = 4.0


class SerialParams(BaseModel):
    port: str
    baud: int = 115200


class RuntimeParams(BaseModel):
    mode: Literal["sim", "real"]
    start: Pose2D
    goal: Pose2D
    camera: CameraParams
    serial: SerialParams


# ---- aggregate --------------------------------------------------------------
class Config(BaseModel):
    robot: RobotParams
    control: ControlParams
    sensing: SensingParams
    localization: LocalizationParams
    map: MapParams
    runtime: RuntimeParams


def _read_yaml(path: pathlib.Path) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def load_config(config_dir: str | pathlib.Path) -> Config:
    """Load and validate robot_params.yaml, map.yaml and runtime.yaml."""
    d = pathlib.Path(config_dir)
    robot = _RobotFile(**_read_yaml(d / "robot_params.yaml"))
    mp = _MapFile(**_read_yaml(d / "map.yaml"))
    rt = RuntimeParams(**_read_yaml(d / "runtime.yaml"))
    return Config(
        robot=robot.robot,
        control=robot.control,
        sensing=robot.sensing,
        localization=robot.localization,
        map=mp.map,
        runtime=rt,
    )


def default_config_dir() -> pathlib.Path:
    """Repository ``config/`` directory, resolved relative to this file."""
    return pathlib.Path(__file__).resolve().parents[2] / "config"
