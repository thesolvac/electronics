#!/usr/bin/env python3
"""Main driving loop (deliverable #6).

Load config + map, plan with A*, follow the path with pure pursuit while fusing
odometry and AprilTag observations, replan on newly seen obstacles, relocalise
on slip, and stop within the goal threshold.

    python rpi/run.py [--goal X Y] [--config-dir config] [--max-steps N]
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from autoproject import factory                                   # noqa: E402
from autoproject.algorithms import astar, pure_pursuit            # noqa: E402
from autoproject.algorithms.occupancy_grid import OccupancyGrid   # noqa: E402
from autoproject.config import default_config_dir, load_config    # noqa: E402
from autoproject.localization.pose_fusion import PoseFusion       # noqa: E402
from autoproject.localization.wheel_odometry import WheelOdometry  # noqa: E402


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _inverse_kinematics(v: float, omega: float, wheelbase: float):
    """Differential-drive body twist -> per-wheel linear speeds (m/s)."""
    half = 0.5 * wheelbase
    return v - omega * half, v + omega * half


def _position_reached(pose, goal, tol_m: float) -> bool:
    return math.hypot(goal.x - pose[0], goal.y - pose[1]) <= tol_m


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _obstacle_world(pose, side: str, dist: float):
    x, y, th = pose
    heading = th if side == "front" else th + math.pi
    return (x + dist * math.cos(heading), y + dist * math.sin(heading))


def _relocalize(camera, detector, fusion, tag_world, timeout_s: float) -> None:
    """Wait (bounded) for a tag fix after a slip; fall back to odometry."""
    if fusion is None:
        return
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        for det in detector.detect(camera.read()):
            lm = tag_world.get(det["id"])
            if lm is not None:
                fusion.update([det["range"], det["bearing"]], lm)
                return
        time.sleep(0.02)
    print("relocalize: timeout, continuing on odometry", file=sys.stderr)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Autonomous indoor navigation run loop")
    ap.add_argument("--config-dir", default=str(default_config_dir()))
    ap.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"))
    ap.add_argument("--max-steps", type=int, default=10000)
    args = ap.parse_args(argv)

    cfg = load_config(args.config_dir)

    # --- map + initial plan --------------------------------------------------
    grid = OccupancyGrid.from_config(cfg.map)
    grid.inflate()
    goal = cfg.runtime.goal
    if args.goal:
        goal = goal.model_copy(update={"x": args.goal[0], "y": args.goal[1]})
    start = cfg.runtime.start

    path = astar.plan(grid, (start.x, start.y), (goal.x, goal.y))
    if path is None:
        print("No path to goal.", file=sys.stderr)
        return 1
    print(f"Planned path: {len(path)} waypoints "
          f"({start.x:.2f},{start.y:.2f}) -> ({goal.x:.2f},{goal.y:.2f})")

    # --- dependency-injection seam ------------------------------------------
    comms, detector, camera = factory.build(cfg, grid)
    comms.open()

    # --- localization --------------------------------------------------------
    odom = WheelOdometry(cfg.robot.wheel_radius_m, cfg.robot.wheelbase_m,
                         cfg.localization.counts_per_rev)
    pose = np.array([start.x, start.y, start.theta], dtype=float)
    tag_world = {t.id: (t.x, t.y) for t in cfg.map.apriltags}
    use_ekf = cfg.localization.use_ekf
    fusion = None
    if use_ekf:
        e = cfg.localization.ekf
        fusion = PoseFusion((start.x, start.y, start.theta), cfg.robot.wheelbase_m,
                            e.q_diag, e.r_diag, e.p0_diag)

    dt = 1.0 / cfg.control.loop_hz
    realtime = cfg.runtime.mode == "real"   # sim advances by fixed dt, no waiting
    aligning = False                        # latched once position is reached
    try:
        for step_i in range(args.max_steps):
            events = comms.poll()
            enc_l, enc_r = comms.encoders()

            # pose update
            dl, dr = odom.deltas(enc_l, enc_r)
            if use_ekf:
                fusion.predict(dl, dr)
                for det in detector.detect(camera.read()):
                    lm = tag_world.get(det["id"])
                    if lm is not None:
                        fusion.update([det["range"], det["bearing"]], lm)
                pose = fusion.x
            else:
                pose = odom.integrate(pose, dl, dr)

            # react to events
            replan = False
            for ev in events:
                if ev["type"] == "OBSTACLE" and ev["distance"] <= cfg.sensing.obstacle_stop_m:
                    ox, oy = _obstacle_world(pose, ev["side"], ev["distance"])
                    cx, cy = grid.world_to_cell(ox, oy)
                    if not grid.base_occupied(cx, cy):   # only react to unmapped obstacles
                        grid.add_obstacle((ox, oy))
                        replan = True
                        print(f"New obstacle ({ox:.2f},{oy:.2f}) -> replanning")
                elif ev["type"] == "SLIP":
                    print("EVT SLIP -> relocalizing")
                    comms.stop()
                    _relocalize(camera, detector, fusion, tag_world,
                                cfg.control.slip_relocalize_timeout_s)
                    pose = fusion.x if use_ekf else pose
            if replan:
                comms.stop()
                path = astar.plan(grid, (pose[0], pose[1]), (goal.x, goal.y))
                if path is None:
                    print("No path after replan.", file=sys.stderr)
                    return 1

            # goal: drive to position, then rotate in place to the goal heading
            if aligning or _position_reached(pose, goal, cfg.control.goal_tol_m):
                aligning = True
                head_err = _wrap(goal.theta - pose[2])
                if abs(head_err) <= cfg.control.goal_tol_rad:
                    comms.stop()
                    print(f"Goal reached at ({pose[0]:.3f},{pose[1]:.3f},"
                          f"{math.degrees(pose[2]):.1f} deg) after {step_i} steps.")
                    return 0
                omega = _clamp(cfg.control.turn_kp * head_err,
                               -cfg.robot.max_omega_radps, cfg.robot.max_omega_radps)
                v_l, v_r = _inverse_kinematics(0.0, omega, cfg.robot.wheelbase_m)
            else:
                v, omega = pure_pursuit.step(pose, path, cfg.control.lookahead_m,
                                             cfg.control.cruise_speed_mps)
                v_l, v_r = _inverse_kinematics(v, omega, cfg.robot.wheelbase_m)
            comms.move(v_l, v_r)

            if realtime:
                time.sleep(dt)

        print(f"Reached max steps without arriving. Last pose "
              f"({pose[0]:.3f},{pose[1]:.3f},{math.degrees(pose[2]):.1f} deg).",
              file=sys.stderr)
        return 2
    finally:
        for fn in (comms.stop, comms.close, camera.release):
            try:
                fn()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
