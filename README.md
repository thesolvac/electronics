# Autonomous Indoor Navigation Robot

Differential-drive rover with two brains that talk over UART:

- **Raspberry Pi 5** (Python ≥ 3.11) — planning, vision, sensor fusion.
- **ESP32** (C++, Arduino-ESP32 2.0.x) — hard-real-time motor & sensor loops.

Development is **simulation-first**: a dependency-injection seam
(`factory.py`) builds `Sim*` or `Real*` implementations from one config field
(`mode: sim|real`), so the same planning/control code runs on a laptop and on
the robot.

## Deliverables

| # | What | Where |
|---|------|-------|
| 1 | A* planner (8-conn, deterministic tie-break, start snapping) | [astar.py](rpi/autoproject/algorithms/astar.py) |
| 2 | HC-SR04 distance (time-of-flight) | [hc_sr04.cpp](firmware/lib/Ultrasonic/hc_sr04.cpp) + [real_comms.py](rpi/autoproject/comms/real_comms.py) |
| 3 | AprilTag range/bearing (OpenCV + pupil-apriltags) | [real_detector.py](rpi/autoproject/vision/real_detector.py) |
| 4 | Occupancy grid (world↔cell, obstacles, inflation) | [occupancy_grid.py](rpi/autoproject/algorithms/occupancy_grid.py) |
| 5 | ESP32 firmware (TMC2209 via RMT, AS5600/TCA9548A, HC-SR04, PID@200Hz) | [firmware/](firmware/) |
| 6 | Main driving loop (plan → pure-pursuit → MOVE → replan → goal) | [run.py](rpi/run.py) |

## Layout

```
config/        single source of truth for all tunables (pins, params, map, runtime)
rpi/autoproject/
  algorithms/  occupancy_grid, astar, pure_pursuit   (pure, no I/O)
  vision/      AprilTag detector + camera   (sim/real)
  comms/       UART protocol + ultrasonic accessors   (sim/real)
  localization/wheel_odometry + EKF pose fusion
  factory.py   DI seam (sim vs real)
rpi/run.py     deliverable #6
firmware/      deliverable #5 (PlatformIO)
```

## Run the simulation (no hardware)

```bash
python -m venv .venv && . .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python rpi/run.py                 # drives to the goal in config/runtime.yaml
python rpi/run.py --goal 2.0 0.5  # override the goal (world metres)
```

`config/runtime.yaml` ships with `mode: sim`. The sim advances on a fixed
timestep (no wall-clock wait); expect a `Goal reached ...` line.

## Tests

```bash
cd rpi && pytest                  # A*, occupancy grid, pure pursuit
```

Firmware UART parser (host build, no ESP32 needed):

```bash
cd firmware && pio test -e native
```

## Flash the firmware

```bash
cd firmware
pio run -t upload                 # build + flash env:esp32dev
pio device monitor                # 115200 8N1
```

The platform is pinned to `espressif32@6.9.0` (Arduino-ESP32 **2.0.x**) on
purpose — the RMT API used for STEP pulses changed in core 3.x.

## Switch to real hardware

1. Edit `config/runtime.yaml`: `mode: real`, set `serial.port`
   (e.g. `/dev/ttyAMA0` on the Pi, `COM3` on Windows).
2. Fill in the `TODO_CALIBRATE` values (below).
3. `pip install -r requirements.txt` on the Pi (adds OpenCV, pupil-apriltags,
   pyserial), flash the ESP32, then `python rpi/run.py`.

## UART protocol (115200 8N1, ASCII, `\n`-terminated)

```
RPi -> ESP32:  MOVE <vL> <vR>        # m/s per wheel
               STOP
               CFG  <key> <value>    # runtime tuning (kp|accel|slipgap)
ESP32 -> RPi:  TEL <encL> <encR> <distFront> <distRear>   # 20 Hz; counts, metres
               EVT SLIP
               EVT OBSTACLE <front|rear> <dist_m>
               EVT DONE
```

## Wiring — single source of truth

Verbatim from the book p.48 connection table (authoritative over the p.45
schematic). Lives in [config/hardware_pins.yaml](config/hardware_pins.yaml),
mirrored in [firmware/src/pins.h](firmware/src/pins.h).

| Function | ESP32 pin | Notes |
|----------|-----------|-------|
| Motor shared EN | 25 | active-low, both TMC2209 |
| Microstep MS1 / MS2 | 32 / 33 | 16× (MS1=MS2=HIGH) |
| Left STEP / DIR | 26 / 27 | |
| Right STEP / DIR | 14 / 12 | |
| I2C SDA / SCL | 21 / 22 | TCA9548A @ 0x70 |
| AS5600 | — | fixed 0x36, **needs mux**; left=ch0, right=ch1 |
| Ultrasonic front TRIG / ECHO | 5 / 34 | ECHO input-only, **voltage divider 5V→3.3V** |
| Ultrasonic rear TRIG / ECHO | 4 / 35 | ECHO input-only, **voltage divider 5V→3.3V** |
| UART2 RX2 / TX2 | 16 / 17 | ← Pi GPIO14 (TXD) / → Pi GPIO15 (RXD) |

## TODO_CALIBRATE (measure on the real robot)

- `config/robot_params.yaml`: `wheel_radius_m`, `wheelbase_m`, `max_speed_mps`,
  `max_omega_radps`, `lookahead_m`, `turn_kp`; PID gains in
  `firmware/src/main.cpp` (`kKp/kKi/kKd`, or tune live via `CFG`).
- `config/map.yaml`: `inflation_radius_m` (robot radius), real obstacle and
  AprilTag poses.
- `config/runtime.yaml`: camera `intrinsics` (calibrate once, offline),
  `tag_size_m`, `serial.port`.
- `firmware/src/main.cpp`: confirm `kWheelRadius` matches the YAML; verify the
  MS1/MS2 combination yields 1/16 on your TMC2209.
