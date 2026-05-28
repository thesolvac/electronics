"""UART comms to the ESP32 over pyserial (real mode).

Implements the ASCII line protocol (book §"פרוטוקולי תקשורת"): sends
``MOVE``/``STOP``/``CFG``; parses ``TEL`` and ``EVT`` lines. The front/rear
ultrasonic distance accessors (deliverable #2, Pi side) expose the latest
``TEL`` fields. Distances are metres.
"""
from __future__ import annotations

import math

import serial  # pyserial


class RealComms:
    def __init__(self, port: str, baud: int, obstacle_stop_m: float) -> None:
        self._port = port
        self._baud = int(baud)
        self._obstacle_stop = float(obstacle_stop_m)
        self._ser: serial.Serial | None = None
        self._buf = b""
        self._enc_l = 0.0
        self._enc_r = 0.0
        self._front = math.inf
        self._rear = math.inf

    def open(self) -> None:
        self._ser = serial.Serial(self._port, self._baud, timeout=0)  # non-blocking

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    # -- commands -------------------------------------------------------------
    def move(self, v_left: float, v_right: float) -> None:
        self._write(f"MOVE {v_left:.4f} {v_right:.4f}\n")

    def stop(self) -> None:
        self._write("STOP\n")

    def config(self, key: str, value) -> None:
        self._write(f"CFG {key} {value}\n")

    def _write(self, s: str) -> None:
        if self._ser is not None:
            self._ser.write(s.encode("ascii"))

    # -- telemetry ------------------------------------------------------------
    def encoders(self):
        return (self._enc_l, self._enc_r)

    def front_distance(self) -> float:
        return self._front

    def rear_distance(self) -> float:
        return self._rear

    def poll(self) -> list[dict]:
        events: list[dict] = []
        if self._ser is None:
            return events
        data = self._ser.read(4096)
        if data:
            self._buf += data
        while b"\n" in self._buf:
            raw, self._buf = self._buf.split(b"\n", 1)
            ev = self._parse(raw.decode("ascii", "ignore").strip())
            if ev is not None:
                events.append(ev)
        return events

    def _parse(self, line: str):
        if not line:
            return None
        tok = line.split()
        if tok[0] == "TEL" and len(tok) >= 5:
            self._enc_l = float(tok[1])
            self._enc_r = float(tok[2])
            self._front = float(tok[3])
            self._rear = float(tok[4])
            return None
        if tok[0] == "EVT" and len(tok) >= 2:
            if tok[1] == "SLIP":
                return {"type": "SLIP"}
            if tok[1] == "DONE":
                return {"type": "DONE"}
            if tok[1] == "OBSTACLE" and len(tok) >= 4:
                return {"type": "OBSTACLE", "side": tok[2], "distance": float(tok[3])}
        return None
