"""Comms backed by ``SimWorld`` instead of a UART link.

Each ``poll()`` advances the world by a fixed ``dt`` (the control period), then
reports ultrasonic obstacle events, mirroring the ESP32's EVT OBSTACLE.
"""
from __future__ import annotations


class SimComms:
    def __init__(self, world, dt: float, obstacle_stop_m: float) -> None:
        self._w = world
        self._dt = float(dt)
        self._obstacle_stop = float(obstacle_stop_m)

    def open(self) -> None:
        pass

    def close(self) -> None:
        pass

    def move(self, v_left: float, v_right: float) -> None:
        self._w.set_wheel_speeds(v_left, v_right)

    def stop(self) -> None:
        self._w.set_wheel_speeds(0.0, 0.0)

    def encoders(self):
        return (self._w.enc_l, self._w.enc_r)

    def front_distance(self) -> float:
        return self._w.front_distance()

    def rear_distance(self) -> float:
        return self._w.rear_distance()

    def poll(self) -> list[dict]:
        self._w.step(self._dt)
        events = []
        df = self._w.front_distance()
        dr = self._w.rear_distance()
        if df <= self._obstacle_stop:
            events.append({"type": "OBSTACLE", "side": "front", "distance": df})
        if dr <= self._obstacle_stop:
            events.append({"type": "OBSTACLE", "side": "rear", "distance": dr})
        return events
