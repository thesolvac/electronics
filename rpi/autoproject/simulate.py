#!/usr/bin/env python3
"""Browser-based A* navigation simulation — single file (server + UI + scenarios).

Reuses the project's pure algorithms (occupancy_grid, astar, pure_pursuit) and
the Sim* comms/world; the navigation state machine, the Flask + Socket.IO
server, all HTML/CSS/JS, and the scenario coordinates are inlined here.

Run:
    python -m autoproject.simulate        # from rpi/
    python rpi/autoproject/simulate.py
Then open http://127.0.0.1:5000 , pick a scenario + mode, and press Run.
"""
from __future__ import annotations

import json
import math
import pathlib
import sys
import threading
import time

import matplotlib

matplotlib.use("Agg")  # headless: render plots without a display
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

import numpy as np
from flask import Flask, abort, render_template_string, request, send_file
from flask_socketio import SocketIO

# Make `autoproject` importable when launched as a plain script.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from autoproject.algorithms import astar, pure_pursuit          # noqa: E402
from autoproject.algorithms.occupancy_grid import OccupancyGrid  # noqa: E402
from autoproject.comms.sim_comms import SimComms                # noqa: E402
from autoproject.config import (Bounds, MapParams, RectObstacle,  # noqa: E402
                                TagPose, default_config_dir, load_config)
from autoproject.localization.pose_fusion import PoseFusion     # noqa: E402
from autoproject.localization.wheel_odometry import WheelOdometry  # noqa: E402
from autoproject.sim_world import SimWorld                      # noqa: E402
from autoproject.vision.sim_camera import SimCamera            # noqa: E402
from autoproject.vision.sim_detector import SimAprilTagDetector  # noqa: E402

# --------------------------------------------------------------------------- #
# Scenarios — pure geometry in metres (x: 0..width, y: 0..height).            #
# Add a scenario = one more entry; the index dropdown lists the keys.         #
# --------------------------------------------------------------------------- #
SCENARIOS = {
    "demo_room": {
        "room": {"width": 3.0, "height": 2.0},
        "resolution": 0.05,
        "robot_radius": 0.12,
        "start": {"x": 0.36, "y": 0.33, "theta": 0.0},
        "goal": {"x": 2.70, "y": 1.70},
        "obstacles": [
            {"x": 0.55, "y": 0.20, "w": 0.12, "h": 1.00},   # tall left bar
            {"x": 1.05, "y": 0.55, "w": 0.35, "h": 0.35},   # center square
            {"x": 1.55, "y": 0.80, "w": 0.12, "h": 1.10},   # tall mid bar
        ],
        "apriltags": [{"id": 0, "x": 2.95, "y": 1.00}],
    },
    "open_room": {
        "room": {"width": 3.0, "height": 2.0},
        "resolution": 0.05,
        "robot_radius": 0.12,
        "start": {"x": 0.30, "y": 1.70, "theta": 0.0},
        "goal": {"x": 2.70, "y": 0.30},
        "obstacles": [
            {"x": 1.30, "y": 0.00, "w": 0.20, "h": 1.40},   # wall from the bottom
        ],
        "apriltags": [{"id": 0, "x": 0.05, "y": 1.00}],
    },
}

# Physical robot + control params come from the project config (no magic
# numbers); only the geometry above is scenario-specific.
CFG = load_config(default_config_dir())
ROBOT, CTRL, SENS, LOC, CAM = (
    CFG.robot, CFG.control, CFG.sensing, CFG.localization, CFG.runtime.camera
)

ROOT = pathlib.Path(__file__).resolve().parents[2]
RUNS_DIR = ROOT / "runs"
MAX_STEPS = int(180.0 * CTRL.loop_hz)   # ~180 s real-time playback cap


# --------------------------------------------------------------------------- #
# Small math helpers                                                          #
# --------------------------------------------------------------------------- #
def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _ik(v: float, omega: float, wheelbase: float):
    half = 0.5 * wheelbase
    return v - omega * half, v + omega * half


# --------------------------------------------------------------------------- #
# Navigator — the self-contained state machine driving one run.               #
# States: idle/planning/executing/avoiding/relocalizing/reached/emergency.    #
# --------------------------------------------------------------------------- #
class Navigator:
    def __init__(self, scenario_name: str, mode: str) -> None:
        sc = SCENARIOS[scenario_name]
        self.scenario_name = scenario_name
        self.mode = "manual" if mode == "manual" else "auto"
        self.room = sc["room"]
        self.obstacles_raw = sc["obstacles"]
        self.start = (sc["start"]["x"], sc["start"]["y"], sc["start"].get("theta", 0.0))
        self.goal = (sc["goal"]["x"], sc["goal"]["y"])
        self.goal_theta = sc["goal"].get("theta", 0.0)

        # Build the occupancy grid through the project's public loader.
        mp = MapParams(
            resolution=sc["resolution"],
            bounds=Bounds(x_min=0.0, y_min=0.0,
                          x_max=self.room["width"], y_max=self.room["height"]),
            inflation_radius_m=sc["robot_radius"],
            obstacles=[
                RectObstacle(type="rect", x_min=o["x"], y_min=o["y"],
                             x_max=o["x"] + o["w"], y_max=o["y"] + o["h"])
                for o in self.obstacles_raw
            ],
            apriltags=[TagPose(id=t["id"], x=t["x"], y=t["y"], theta=0.0)
                       for t in sc.get("apriltags", [])],
        )
        self.grid = OccupancyGrid.from_config(mp)
        self.grid.inflate()

        self.dt = 1.0 / CTRL.loop_hz
        self.world = SimWorld(self.grid, self.start, ROBOT.wheel_radius_m,
                              ROBOT.wheelbase_m, LOC.counts_per_rev)
        self.comms = SimComms(self.world, self.dt, SENS.obstacle_stop_m)
        self.camera = SimCamera(self.world)
        self.detector = SimAprilTagDetector(mp.apriltags, CAM.max_range_m,
                                            math.radians(CAM.fov_deg))
        self.odom = WheelOdometry(ROBOT.wheel_radius_m, ROBOT.wheelbase_m,
                                  LOC.counts_per_rev)
        self.fusion = PoseFusion(self.start, ROBOT.wheelbase_m,
                                 LOC.ekf.q_diag, LOC.ekf.r_diag, LOC.ekf.p0_diag)
        self.tag_world = {t.id: (t.x, t.y) for t in mp.apriltags}
        self.obstacle_stop = SENS.obstacle_stop_m

        self.pose = np.array([*self.start], dtype=float)
        self.path = astar.plan(self.grid, (self.start[0], self.start[1]), self.goal)
        self.initial_path = list(self.path) if self.path else []
        self.track = [(self.pose[0], self.pose[1])]

        self.state = "planning"
        self.emergency_engaged = False
        self._aligning = False
        self._manual_v = 0.0
        self._manual_omega = 0.0
        self._no_tag = 0
        self._reloc_ticks = max(1, int(1.0 / self.dt))   # >1 s without a tag fix
        self.t0: float | None = None

    # -- external control (from socket handlers) ------------------------------
    def emergency(self) -> None:
        self.emergency_engaged = True
        self.comms.stop()
        self.state = "emergency"

    def resume(self) -> None:
        self.emergency_engaged = False
        self._aligning = False
        self.path = astar.plan(self.grid, (self.pose[0], self.pose[1]), self.goal)
        self.state = "planning"

    def set_mode(self, mode: str) -> None:
        self.mode = "manual" if mode == "manual" else "auto"

    def set_manual(self, v: float, omega: float) -> None:
        self._manual_v = float(v)
        self._manual_omega = float(omega)

    # -- per-tick advance -----------------------------------------------------
    def _position_reached(self) -> bool:
        return math.hypot(self.goal[0] - self.pose[0],
                          self.goal[1] - self.pose[1]) <= CTRL.goal_tol_m

    def _obstacle_world(self, side: str, dist: float):
        x, y, th = self.pose
        heading = th if side == "front" else th + math.pi
        return (x + dist * math.cos(heading), y + dist * math.sin(heading))

    def tick(self) -> dict:
        if self.t0 is None:
            self.t0 = time.time()

        if self.emergency_engaged:
            self.comms.poll()          # keep telemetry fresh; wheels are stopped
            self.state = "emergency"
            return {}

        events = self.comms.poll()
        enc_l, enc_r = self.comms.encoders()

        # EKF pose: odometry predict + AprilTag corrections.
        dl, dr = self.odom.deltas(enc_l, enc_r)
        self.fusion.predict(dl, dr)
        tag_seen = False
        for det in self.detector.detect(self.camera.read()):
            lm = self.tag_world.get(det["id"])
            if lm is not None:
                self.fusion.update([det["range"], det["bearing"]], lm)
                tag_seen = True
        self.pose = self.fusion.x
        self.track.append((float(self.pose[0]), float(self.pose[1])))
        self._no_tag = 0 if tag_seen else self._no_tag + 1

        # React to (unmapped) obstacles -> add + replan.
        replanned = False
        for ev in events:
            if ev["type"] == "OBSTACLE" and ev["distance"] <= self.obstacle_stop:
                ox, oy = self._obstacle_world(ev["side"], ev["distance"])
                cx, cy = self.grid.world_to_cell(ox, oy)
                if not self.grid.base_occupied(cx, cy):
                    self.grid.add_obstacle((ox, oy))
                    replanned = True
        if replanned:
            self.comms.stop()
            self.path = astar.plan(self.grid, (self.pose[0], self.pose[1]), self.goal)

        # Goal: drive to position, then rotate in place to the goal heading.
        if self._aligning or self._position_reached():
            self._aligning = True
            head_err = _wrap(self.goal_theta - self.pose[2])
            if abs(head_err) <= CTRL.goal_tol_rad:
                self.comms.stop()
                self.state = "reached"
                return {"replanned": replanned, "done": "reached"}
            omega = _clamp(CTRL.turn_kp * head_err,
                           -ROBOT.max_omega_radps, ROBOT.max_omega_radps)
            self.comms.move(*_ik(0.0, omega, ROBOT.wheelbase_m))
            self.state = "executing"
            return {"replanned": replanned, "done": None}

        # Control.
        if self.mode == "manual":
            v, omega = self._manual_v, self._manual_omega
            if v > 0 and self.comms.front_distance() <= self.obstacle_stop:
                v = 0.0                                   # ultrasonic auto-stop
            if v < 0 and self.comms.rear_distance() <= self.obstacle_stop:
                v = 0.0
            self.comms.move(*_ik(v, omega, ROBOT.wheelbase_m))
            moving = abs(v) > 1e-6 or abs(omega) > 1e-6
            self.state = "executing" if moving else "idle"
        else:
            if self.path:
                v, omega = pure_pursuit.step(self.pose, self.path,
                                             CTRL.lookahead_m, CTRL.cruise_speed_mps)
            else:
                v, omega = 0.0, 0.0
            self.comms.move(*_ik(v, omega, ROBOT.wheelbase_m))
            if replanned:
                self.state = "avoiding"
            elif self.tag_world and self._no_tag > self._reloc_ticks:
                self.state = "relocalizing"
            else:
                self.state = "executing"
        return {"replanned": replanned, "done": None}

    # -- serialization for the browser ----------------------------------------
    def path_world(self):
        return [[float(x), float(y)] for x, y in (self.path or [])]

    def static(self) -> dict:
        return {
            "room": self.room,
            "obstacles": self.obstacles_raw,
            "start": {"x": self.start[0], "y": self.start[1], "theta": self.start[2]},
            "goal": {"x": self.goal[0], "y": self.goal[1]},
            "path": self.path_world(),
        }

    def telemetry(self) -> dict:
        return {
            "t": round(time.time() - self.t0, 2) if self.t0 else 0.0,
            "state": self.state,
            "mode": self.mode,
            "x": round(float(self.pose[0]), 4),
            "y": round(float(self.pose[1]), 4),
            "theta": round(float(self.pose[2]), 4),
            "front": round(float(self.comms.front_distance()), 3),
            "rear": round(float(self.comms.rear_distance()), 3),
        }


# --------------------------------------------------------------------------- #
# Past-run artifacts (matplotlib PNG + meta.json)                             #
# --------------------------------------------------------------------------- #
def save_run(nav: Navigator, outcome: str) -> str:
    RUNS_DIR.mkdir(parents=True, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    run_id = f"{ts}_{nav.scenario_name}"
    d = RUNS_DIR / run_id
    d.mkdir(parents=True, exist_ok=True)

    fig = Figure(figsize=(6.0, 4.0))
    ax = fig.subplots()
    for o in nav.obstacles_raw:
        ax.add_patch(Rectangle((o["x"], o["y"]), o["w"], o["h"], color="0.6"))
    if nav.initial_path:
        xs, ys = zip(*nav.initial_path)
        ax.plot(xs, ys, "g--", linewidth=1.5, label="planned")
    if len(nav.track) > 1:
        xs, ys = zip(*nav.track)
        ax.plot(xs, ys, "b-", linewidth=1.5, label="actual")
    ax.plot([nav.start[0]], [nav.start[1]], "go", markersize=8, label="start")
    ax.plot([nav.goal[0]], [nav.goal[1]], "rs", markersize=8, label="goal")
    ax.set_xlim(0, nav.room["width"])
    ax.set_ylim(0, nav.room["height"])
    ax.set_aspect("equal")
    ax.set_title(f"{nav.scenario_name} — {outcome}")
    ax.legend(loc="upper left", fontsize=8)
    FigureCanvasAgg(fig).print_png(str(d / "plot.png"))

    err = math.hypot(nav.goal[0] - nav.pose[0], nav.goal[1] - nav.pose[1])
    meta = {
        "id": run_id,
        "timestamp": ts,
        "scenario": nav.scenario_name,
        "mode": nav.mode,
        "outcome": outcome,
        "duration": round(time.time() - nav.t0, 2) if nav.t0 else 0.0,
        "final_error_m": round(err, 4),
    }
    (d / "meta.json").write_text(json.dumps(meta, indent=2))
    return run_id


def list_runs():
    runs = []
    if RUNS_DIR.exists():
        for d in sorted(RUNS_DIR.iterdir(), reverse=True):
            mj = d / "meta.json"
            if d.is_dir() and mj.exists():
                try:
                    runs.append(json.loads(mj.read_text()))
                except Exception:
                    continue
    return runs


# --------------------------------------------------------------------------- #
# Flask + Socket.IO                                                           #
# --------------------------------------------------------------------------- #
app = Flask(__name__)
app.config["SECRET_KEY"] = "autoproject-sim"
socketio = SocketIO(app, async_mode="threading", cors_allowed_origins="*")

_lock = threading.Lock()
_session = {"nav": None, "gen": 0, "saved": True}   # one active run at a time


def _stop_current() -> None:
    """End the active run; if it was emergency-stopped, log it as such."""
    with _lock:
        _session["gen"] += 1                    # signal the loop to exit
        nav = _session["nav"]
        if nav is not None and not _session["saved"]:
            if nav.emergency_engaged:
                save_run(nav, "emergency")
            _session["saved"] = True


def _run_loop(gen: int) -> None:
    nav = _session["nav"]
    dt = nav.dt
    step = 0
    while _session["gen"] == gen:
        info = nav.tick()
        step += 1
        socketio.emit("pose_update", nav.telemetry())
        if info.get("replanned"):
            socketio.emit("replan", {"path": nav.path_world()})
        outcome = info.get("done")
        if outcome is None and step >= MAX_STEPS:
            outcome = "timeout"
        if outcome:
            with _lock:
                if _session["gen"] == gen and not _session["saved"]:
                    save_run(nav, outcome)
                    _session["saved"] = True
                    socketio.emit("done", {"outcome": outcome})
            return
        socketio.sleep(dt)


@app.route("/")
def index():
    return render_template_string(INDEX_HTML, scenarios=list(SCENARIOS.keys()))


@app.route("/live")
def live():
    default = next(iter(SCENARIOS))
    scenario = request.args.get("scenario", default)
    if scenario not in SCENARIOS:
        scenario = default
    mode = "manual" if request.args.get("mode") == "manual" else "auto"
    return render_template_string(LIVE_HTML, scenario=scenario, mode=mode)


@app.route("/runs")
def runs():
    return render_template_string(RUNS_HTML, runs=list_runs())


@app.route("/runs/<rid>.png")
def run_png(rid):
    p = RUNS_DIR / rid / "plot.png"
    if not p.exists():
        abort(404)
    return send_file(str(p), mimetype="image/png")


@socketio.on("start_run")
def on_start(data):
    _stop_current()
    scenario = data.get("scenario")
    if scenario not in SCENARIOS:
        return
    nav = Navigator(scenario, data.get("mode", "auto"))
    with _lock:
        _session["nav"] = nav
        _session["saved"] = False
        gen = _session["gen"]
    socketio.emit("scenario", nav.static())
    socketio.start_background_task(_run_loop, gen)


@socketio.on("emergency_stop")
def on_emergency():
    nav = _session["nav"]
    if nav is not None:
        nav.emergency()
        socketio.emit("pose_update", nav.telemetry())


@socketio.on("resume_auto")
def on_resume():
    nav = _session["nav"]
    if nav is not None:
        nav.resume()
        socketio.emit("replan", {"path": nav.path_world()})


@socketio.on("set_mode")
def on_set_mode(data):
    nav = _session["nav"]
    if nav is not None:
        nav.set_mode(data.get("mode", "auto"))


@socketio.on("manual_cmd")
def on_manual(data):
    nav = _session["nav"]
    if nav is not None:
        nav.set_manual(data.get("v", 0.0), data.get("omega", 0.0))


@socketio.on("disconnect")
def on_disconnect():
    _stop_current()


# --------------------------------------------------------------------------- #
# Inlined frontend (Jinja templates: only {{ }} / {% %} are special).         #
# --------------------------------------------------------------------------- #
_BASE_CSS = """
  :root { --fg:#1c2733; --muted:#64748b; --line:#d7dde5; --accent:#2563eb; }
  * { box-sizing:border-box; }
  body { font-family:-apple-system,Segoe UI,Roboto,sans-serif; color:var(--fg);
         margin:0; background:#f4f6f9; }
  header { background:#fff; border-bottom:1px solid var(--line); padding:14px 22px; }
  header h1 { font-size:18px; margin:0 0 4px; }
  header nav a { color:var(--accent); text-decoration:none; margin-right:14px; font-size:14px; }
  main { padding:22px; max-width:900px; margin:0 auto; }
  label { display:block; font-size:13px; color:var(--muted); margin:14px 0 4px; }
  select, button { font-size:14px; padding:8px 12px; border-radius:8px;
                   border:1px solid var(--line); background:#fff; }
  button { cursor:pointer; }
  .primary { background:var(--accent); color:#fff; border-color:var(--accent); }
  .danger  { background:#dc2626; color:#fff; border:none; font-weight:600; }
  table { border-collapse:collapse; width:100%; background:#fff; }
  th,td { text-align:left; padding:8px 10px; border-bottom:1px solid var(--line); font-size:14px; }
"""

INDEX_HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Autonomous Navigation Robot — Simulation</title><style>""" + _BASE_CSS + """</style></head>
<body>
<header><h1>Autonomous Navigation Robot — Simulation</h1>
<nav><a href="/live">Live</a><a href="/runs">Past runs</a></nav></header>
<main>
  <label for="scenario">Scenario</label>
  <select id="scenario">
    {% for s in scenarios %}<option value="{{ s }}">{{ s }}</option>{% endfor %}
  </select>
  <label for="mode">Mode</label>
  <select id="mode">
    <option value="auto">Autonomous</option>
    <option value="manual">Manual</option>
  </select>
  <div style="margin-top:20px">
    <button class="primary" onclick="run()">Run &rarr;</button>
  </div>
</main>
<script>
function run() {
  const s = document.getElementById('scenario').value;
  const m = document.getElementById('mode').value;
  window.location.href = '/live?scenario=' + encodeURIComponent(s) + '&mode=' + encodeURIComponent(m);
}
</script>
</body></html>"""

LIVE_HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Live simulation</title><style>""" + _BASE_CSS + """
  canvas { background:#fff; border:1px solid var(--line); border-radius:8px; margin-top:14px; display:block; }
  #tel { font-family:ui-monospace,Consolas,monospace; font-size:13px; margin-top:10px; color:var(--fg); }
  .bar button { margin-right:10px; }
  .hint { color:var(--muted); font-size:13px; margin-top:10px; }
</style>
<script src="https://cdn.socket.io/4.7.5/socket.io.min.js"></script></head>
<body>
<header><h1>Live simulation</h1>
<nav><a href="/">Home</a><a href="/live">Live</a><a href="/runs">Past runs</a></nav></header>
<main>
  <div class="bar">
    <button class="danger" onclick="socket.emit('emergency_stop')">EMERGENCY STOP</button>
    <button onclick="socket.emit('resume_auto')">Resume auto</button>
  </div>
  <div class="hint">Arrow keys drive in manual mode.</div>
  <canvas id="c" width="760" height="507"></canvas>
  <div id="tel">waiting for run&hellip;</div>
</main>
<script>
const SCENARIO = "{{ scenario }}";
const MODE = "{{ mode }}";
const socket = io();
const canvas = document.getElementById('c');
const ctx = canvas.getContext('2d');
const tel = document.getElementById('tel');
const MARGIN = 18;
let STATIC = null, scale = 1, offX = 0, offY = 0;

socket.on('connect', () => socket.emit('start_run', {scenario: SCENARIO, mode: MODE}));
socket.on('scenario', s => { STATIC = s; computeTransform(); drawStatic(); });
socket.on('replan', d => { if (STATIC) { STATIC.path = d.path; drawStatic(); } });
socket.on('pose_update', m => { drawScene(m); updateTel(m); });
socket.on('done', d => { tel.textContent += '   [done: ' + d.outcome + ']'; });

function computeTransform() {
  const w = STATIC.room.width, h = STATIC.room.height;
  scale = Math.min((canvas.width - 2*MARGIN)/w, (canvas.height - 2*MARGIN)/h);
  offX = (canvas.width - w*scale)/2;
  offY = (canvas.height - h*scale)/2;
}
function worldToPx(x, y) {
  return [offX + x*scale, canvas.height - offY - y*scale];   // flip Y
}
function drawStatic() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  // room background + border
  const [rx, ry] = worldToPx(0, STATIC.room.height);
  ctx.fillStyle = '#fff';
  ctx.fillRect(rx, ry, STATIC.room.width*scale, STATIC.room.height*scale);
  ctx.strokeStyle = '#94a3b8';
  ctx.strokeRect(rx, ry, STATIC.room.width*scale, STATIC.room.height*scale);
  // obstacles
  ctx.fillStyle = '#9aa6b2';
  STATIC.obstacles.forEach(o => {
    const [ox, oy] = worldToPx(o.x, o.y + o.h);
    ctx.fillRect(ox, oy, o.w*scale, o.h*scale);
  });
  // planned path (dashed green)
  if (STATIC.path && STATIC.path.length) {
    ctx.strokeStyle = '#16a34a'; ctx.lineWidth = 2; ctx.setLineDash([6, 5]);
    ctx.beginPath();
    STATIC.path.forEach((p, i) => {
      const [px, py] = worldToPx(p[0], p[1]);
      i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py);
    });
    ctx.stroke(); ctx.setLineDash([]);
  }
  // goal (yellow dot)
  const [gx, gy] = worldToPx(STATIC.goal.x, STATIC.goal.y);
  ctx.fillStyle = '#eab308';
  ctx.beginPath(); ctx.arc(gx, gy, 7, 0, 2*Math.PI); ctx.fill();
}
function drawScene(m) {
  if (!STATIC) return;
  drawStatic();
  const [bx, by] = worldToPx(m.x, m.y);
  ctx.strokeStyle = '#1d4ed8'; ctx.lineWidth = 2;     // heading tick
  ctx.beginPath(); ctx.moveTo(bx, by);
  ctx.lineTo(bx + 16*Math.cos(m.theta), by - 16*Math.sin(m.theta)); ctx.stroke();
  ctx.fillStyle = '#2563eb';                          // robot dot
  ctx.beginPath(); ctx.arc(bx, by, 7, 0, 2*Math.PI); ctx.fill();
}
function strip(v, n) { return parseFloat(v.toFixed(n)).toString(); }
function updateTel(m) {
  tel.textContent = 't=' + m.t.toFixed(2) + 's state=' + m.state + ' mode=' + m.mode +
    ' pose=(' + strip(m.x,4) + ', ' + strip(m.y,4) + ', ' + strip(m.theta,4) + ')' +
    ' front=' + strip(m.front,3) + ' rear=' + strip(m.rear,3);
}

// Manual arrow-key driving (only in manual mode).
let kv = 0, kw = 0;
const V = 0.15, W = 1.0;
function sendManual() { socket.emit('manual_cmd', {v: kv, omega: kw}); }
document.addEventListener('keydown', e => {
  if (MODE !== 'manual') return;
  if (e.key === 'ArrowUp') { kv = V; }
  else if (e.key === 'ArrowDown') { kv = -V; }
  else if (e.key === 'ArrowLeft') { kw = W; }
  else if (e.key === 'ArrowRight') { kw = -W; }
  else return;
  e.preventDefault(); sendManual();
});
document.addEventListener('keyup', e => {
  if (MODE !== 'manual') return;
  if (e.key === 'ArrowUp' || e.key === 'ArrowDown') { kv = 0; }
  else if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') { kw = 0; }
  else return;
  e.preventDefault(); sendManual();
});
</script>
</body></html>"""

RUNS_HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Past runs</title><style>""" + _BASE_CSS + """</style></head>
<body>
<header><h1>Past runs</h1>
<nav><a href="/">Home</a><a href="/live">Live</a><a href="/runs">Past runs</a></nav></header>
<main>
  {% if runs %}
  <table>
    <tr><th>Timestamp</th><th>Scenario</th><th>Mode</th><th>Outcome</th><th>Plot</th></tr>
    {% for r in runs %}
    <tr><td>{{ r.timestamp }}</td><td>{{ r.scenario }}</td><td>{{ r.mode }}</td>
        <td>{{ r.outcome }}</td>
        <td><a href="/runs/{{ r.id }}.png" target="_blank">plot.png</a></td></tr>
    {% endfor %}
  </table>
  {% else %}<p>No runs yet. Start one from the <a href="/live">Live</a> page.</p>{% endif %}
</main>
</body></html>"""


def main() -> None:
    socketio.run(app, host="127.0.0.1", port=5000, allow_unsafe_werkzeug=True)


if __name__ == "__main__":
    main()
