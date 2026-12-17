"""Ground-truth kinematics (the only place that moves things).

World(scenario, rng):
  .step(dt, cmds)  -> Truth     advance time; cmds = {vehicle_id: "GO"|"SLOW"|"STOP"}
                                or {vehicle_id: ("STOP", decel_limit)} to brake softer than a_brake
  .truth()         -> Truth     current truth snapshot (positions, headings, speeds, facing, swing)
  .odometry()      -> dict[vehicle_id, Odom]   noisy wheel speed + drifting heading (for the map)

Workers: follow (t, x, y) waypoints (linear interp). Optional sprint (t0, t1, vx, vy) overrides the
velocity inside [t0, t1]; the displacement it adds is kept afterwards (path resumes, shifted).
With sprint_trigger (vehicle_id, d) the sprint of duration t1 - t0 starts when that vehicle's centre
comes closer than d (a panic reaction to the machine).
Optional fall at `fall_at`: the body centre slides up to ~height/2 in a random direction over
`fall_duration`, then the worker lies still. Facing = direction of motion (held when still).
The tag sits on the upper arm (`tag_side`), offset sideways from the body centre.

Vehicles: drive along their (x, y) polyline. Commands act after the actuator delay of the vehicle
class in params.py (tractor / cooling_robot / backhoe_loader / wrecking_crane; fallback
`world.actuator_delay`); speed changes are limited by `a_accel` (up) and min(a_brake, mu g) (down;
or a softer per-command decel). Vehicles start at v_cruise with GO, and ease to a stop at the end
of the path.
Scheduled stops (VehicleSpec.stops = [(s, dwell, task, extra)], forward motion only): the vehicle
eases to a stop at arc length s (same rule as the path end), stays `dwell` s, then drives on. A
stop at s <= 0.01 starts the run there with v = 0. The dwell clock runs only while the acting
command is not STOP (a safety STOP freezes the work in place; SLOW does not). During a dwell the
tool pose (tool_a / tool_b / tool_c, 0..1) follows params.TASK_TOOL[task]; driving uses
TASK_TOOL["drive"]. Vehicles without stops behave exactly as before.
Pendulum load (pendulum_L > 0): damped pendulum driven by the longitudinal acceleration a_x:
    theta'' = -(g/L) sin(theta) - (a_x/L) cos(theta) - c theta'
theta > 0 = load swung forward (braking swings it forward). Lateral swing in turns is ignored.

Estimators never read this module's truth. Design study only, not safety-certified.
"""
from __future__ import annotations

import bisect
import math
from collections import deque
from dataclasses import asdict, dataclass, field
from typing import Mapping, NamedTuple, Optional, Union

import numpy as np

from . import params_radio as PR
from .types import Cmd, Scenario, VehicleSpec, WorkerSpec

CmdIn = Union[str, tuple]


# ---------------------------------------------------------------- truth snapshot types
@dataclass
class WorkerTruth:
    id: str
    x: float
    y: float
    vx: float
    vy: float
    speed: float
    facing: float            # rad, world frame (x east, y north), direction of motion
    tag_side: str            # "left" | "right"
    tag_x: float
    tag_y: float
    fallen: bool             # lying (fall finished or in progress)
    falling: bool            # fall in progress
    tag_down: bool           # fallen with the tag arm under the body -> all links NLOS
    body_radius: float
    height: float


@dataclass
class VehicleTruth:
    id: str
    x: float                 # reference point (vehicle frame origin = footprint centre)
    y: float
    heading: float           # rad
    v: float                 # m/s along heading (>= 0)
    a_long: float            # m/s^2 longitudinal accel over the last tick
    cmd_issued: str          # last command received
    cmd_active: str          # command acting now (after actuator delay)
    decel_active: float      # decel limit acting now
    length: float
    width: float
    receivers: list          # [(rx_id, x, y)] world frame
    swing: float             # rad, pendulum angle (+ forward)
    swing_rate: float        # rad/s
    pendulum_L: float
    pivot_x: Optional[float]
    pivot_y: Optional[float]
    load_x: Optional[float]
    load_y: Optional[float]
    mass: float
    s: float                 # arc length driven along the path
    path_done: bool
    task: str = "drive"      # "drive" or the task of the scheduled stop being worked (e.g. "dig")
    tool_a: float = 0.0      # tool pose 0..1 (params.TASK_TOOL): hoe boom lowered
    tool_b: float = 0.0      # dipper + bucket curl
    tool_c: float = 0.0      # stabilisers down


@dataclass
class AnchorTruth:
    id: str
    x: float
    y: float


@dataclass
class Truth:
    t: float
    workers: dict
    vehicles: dict
    anchors: dict

    def receivers(self) -> dict:
        """{rx_id: (x, y, vehicle_id or None)} for every vehicle receiver and anchor."""
        out = {}
        for veh in self.vehicles.values():
            for rx_id, x, y in veh.receivers:
                out[rx_id] = (x, y, veh.id)
        for a in self.anchors.values():
            out[a.id] = (a.x, a.y, None)
        return out

    def to_dict(self) -> dict:
        return {
            "t": self.t,
            "workers": {k: asdict(w) for k, w in self.workers.items()},
            "vehicles": {k: asdict(vh) for k, vh in self.vehicles.items()},
            "anchors": {k: asdict(a) for k, a in self.anchors.items()},
        }


class Odom(NamedTuple):
    t: float
    v: float                 # measured speed, m/s
    heading: float           # measured heading, rad (world frame, drifting bias)
    sigma_v: float           # 1-sigma the estimator should assume
    sigma_h: float           # rad


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ---------------------------------------------------------------- internal states
class _Worker:
    def __init__(self, spec: WorkerSpec, rng: np.random.Generator, P: dict):
        self.spec = spec
        self.P = P
        if not spec.path:
            raise ValueError(f"worker {spec.id}: empty path")
        self.times = [float(p[0]) for p in spec.path]
        self.ox = 0.0            # sprint offset
        self.oy = 0.0
        x, y = self._path_pos(0.0)
        self.x, self.y = x, y
        self.vx, self.vy = self._path_vel(0.0)
        self.facing = self._initial_facing()
        self.fall_started = False
        self.fall_x0 = self.fall_y0 = 0.0
        # scripted sprint window; with sprint_trigger it is set when the trigger fires
        self.sprint = None if spec.sprint_trigger else spec.sprint
        self.sprint_t0: Optional[float] = None if spec.sprint_trigger else (
            spec.sprint[0] if spec.sprint else None)
        # random draws at construction (deterministic per seed)
        ang = float(rng.uniform(-math.pi, math.pi))
        frac = float(rng.uniform(P["fall_shift_min_frac"], 1.0))
        down = bool(rng.random() < P["fall_tag_down_prob"])
        if spec.fall_dir is not None:        # scripted direction (the draw above keeps the stream)
            ang = float(spec.fall_dir)
        self.fall_dir = (math.cos(ang), math.sin(ang))
        self.fall_dist = spec.height * P["fall_shift_frac"] * frac
        self.fall_tag_down = down

    def _seg(self, t: float) -> int:
        return bisect.bisect_right(self.times, t) - 1

    def _path_pos(self, t: float) -> tuple[float, float]:
        path = self.spec.path
        if t <= path[0][0] or len(path) == 1:
            return float(path[0][1]), float(path[0][2])
        if t >= path[-1][0]:
            return float(path[-1][1]), float(path[-1][2])
        i = self._seg(t)
        t0, x0, y0 = path[i]
        t1, x1, y1 = path[i + 1]
        f = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0)

    def _path_vel(self, t: float) -> tuple[float, float]:
        path = self.spec.path
        if len(path) == 1 or t < path[0][0] or t >= path[-1][0]:
            return 0.0, 0.0
        i = self._seg(t)
        t0, x0, y0 = path[i]
        t1, x1, y1 = path[i + 1]
        if t1 <= t0:
            return 0.0, 0.0
        return (x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0)

    def _initial_facing(self) -> float:
        path = self.spec.path
        for i in range(len(path) - 1):
            dx, dy = path[i + 1][1] - path[i][1], path[i + 1][2] - path[i][2]
            if math.hypot(dx, dy) > 1e-9:
                return math.atan2(dy, dx)
        if self.spec.sprint:
            return math.atan2(self.spec.sprint[3], self.spec.sprint[2])
        return 0.0

    def step(self, t0: float, t1: float) -> None:
        sp = self.spec
        dt = t1 - t0
        px, py = self.x, self.y
        if sp.fall_at is not None and t1 >= sp.fall_at:
            if not self.fall_started:
                self.fall_started = True
                self.fall_x0, self.fall_y0 = px, py
            prog = min(1.0, (t1 - sp.fall_at) / max(self.P["fall_duration"], 1e-6))
            s = prog * prog * (3.0 - 2.0 * prog)          # smoothstep
            self.x = self.fall_x0 + self.fall_dir[0] * self.fall_dist * s
            self.y = self.fall_y0 + self.fall_dir[1] * self.fall_dist * s
        else:
            if self.sprint is not None:
                s0, s1, svx, svy = self.sprint
                a, b = max(t0, s0), min(t1, s1)
                if b > a:
                    pvx, pvy = self._path_vel(0.5 * (a + b))
                    self.ox += (svx - pvx) * (b - a)
                    self.oy += (svy - pvy) * (b - a)
            bx, by = self._path_pos(t1)
            self.x, self.y = bx + self.ox, by + self.oy
        if dt > 0:
            self.vx, self.vy = (self.x - px) / dt, (self.y - py) / dt
        spd = math.hypot(self.vx, self.vy)
        if spd > self.P["facing_min_speed"] and not self.fallen(t1):
            self.facing = math.atan2(self.vy, self.vx)

    def fallen(self, t: float) -> bool:
        return self.spec.fall_at is not None and t >= self.spec.fall_at

    def truth(self, t: float) -> WorkerTruth:
        sp = self.spec
        side = 1.0 if sp.tag_side == "left" else -1.0
        off = self.P["tag_lateral_offset"]
        lx, ly = -math.sin(self.facing), math.cos(self.facing)   # left unit vector
        fallen = self.fallen(t)
        falling = fallen and (t - sp.fall_at) < self.P["fall_duration"]
        return WorkerTruth(
            id=sp.id, x=self.x, y=self.y, vx=self.vx, vy=self.vy,
            speed=math.hypot(self.vx, self.vy), facing=self.facing, tag_side=sp.tag_side,
            tag_x=self.x + side * off * lx, tag_y=self.y + side * off * ly,
            fallen=fallen, falling=falling, tag_down=fallen and self.fall_tag_down,
            body_radius=sp.body_radius, height=sp.height,
        )


def _interp_knots(knots, u: float) -> float:
    """Piecewise-linear value of knots ((u0, v0), (u1, v1), ...) at u (clamped)."""
    if u <= knots[0][0]:
        return float(knots[0][1])
    for (u0, v0), (u1, v1) in zip(knots, knots[1:]):
        if u <= u1:
            f = 0.0 if u1 <= u0 else (u - u0) / (u1 - u0)
            return float(v0 + f * (v1 - v0))
    return float(knots[-1][1])


def task_tool_pose(task: Optional[str], tau: float = 0.0, dwell: float = 0.0) -> tuple:
    """(tool_a, tool_b, tool_c) of a machine working `task` at dwell time tau of a dwell of length
    `dwell` (params.TASK_TOOL; unknown task or "drive" -> the drive pose)."""
    from . import params as _params
    table = _params.TASK_TOOL
    spec = table.get(task) if task else None
    if spec is None or "cycle_s" not in spec:
        d = table["drive"]
        return float(d["a"]), float(d["b"]), float(d["c"])
    cyc = float(spec["cycle_s"])
    tau = min(max(float(tau), 0.0), float(dwell))
    u = (tau % cyc) / cyc if cyc > 0 else 0.0
    ramp = float(spec["ramp_c_s"])
    c = 1.0 if ramp <= 0 else min(1.0, tau / ramp, max(0.0, float(dwell) - tau) / ramp)
    return _interp_knots(spec["a"], u), _interp_knots(spec["b"], u), max(0.0, c)


def _clean_stops(spec: VehicleSpec, total: float) -> list:
    """Validated scheduled stops [(s, dwell, task)] sorted by s (ValueError when bad)."""
    from . import params as _params
    out = []
    for st in spec.stops or ():
        st = tuple(st)
        if len(st) < 2:
            raise ValueError(f"vehicle {spec.id}: stop {st!r} needs (s, dwell[, task, extra])")
        s_, dwell = float(st[0]), float(st[1])
        task = st[2] if len(st) > 2 else None
        if not (-1e-6 <= s_ <= total + 1e-6):
            raise ValueError(f"vehicle {spec.id}: stop at s={s_:g} m outside the path (0..{total:g})")
        if dwell <= 0:
            raise ValueError(f"vehicle {spec.id}: stop dwell must be > 0 (got {dwell:g})")
        if task is not None and task not in _params.TASK_TOOL:
            raise ValueError(f"vehicle {spec.id}: unknown task {task!r}")
        out.append((min(max(s_, 0.0), total), dwell, task))
    if any(b[0] < a[0] for a, b in zip(out, out[1:])):
        raise ValueError(f"vehicle {spec.id}: stops must be sorted by s")
    return out


def _class_value(spec: VehicleSpec, key: str) -> Optional[float]:
    """Value from the vehicle class preset in params.py (tractor / cooling_robot), if available.
    Keeps the truth actuator delay and friction cap equal to what safety.py assumes."""
    try:
        from . import params as _params
        kind = _params.vehicle_class_of(spec)
        return float(_params.VEHICLE_CLASSES[kind][key])
    except Exception:          # params.py missing or no such key: caller falls back
        return None


class _Vehicle:
    def __init__(self, spec: VehicleSpec, P: dict, g: float, overrides: Optional[Mapping] = None):
        self.spec = spec
        self.P = P
        self.g = g
        if overrides and "world.actuator_delay" in overrides:
            self.delay = float(overrides["world.actuator_delay"])
        else:
            d = _class_value(spec, "actuator_delay")
            self.delay = P["actuator_delay"] if d is None else d
        mu = _class_value(spec, "mu")
        # braking decel is momentum / friction limited: a <= min(a_brake, mu g)
        self.a_max = spec.a_brake if mu is None else min(spec.a_brake, mu * g)
        pts = [(float(x), float(y)) for x, y in spec.path]
        if not pts:
            raise ValueError(f"vehicle {spec.id}: empty path")
        # drop zero-length segments
        clean = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-9:
                clean.append(p)
        self.pts = clean
        self.cum = [0.0]
        for i in range(len(clean) - 1):
            self.cum.append(self.cum[-1] + math.hypot(clean[i + 1][0] - clean[i][0],
                                                      clean[i + 1][1] - clean[i][1]))
        self.total = self.cum[-1]
        self.s = 0.0
        self.v = float(spec.v_cruise) if self.total > 0 else 0.0
        self.a_long = 0.0
        self.queue: deque = deque()        # (t_issue, cmd, decel)
        self.issued = ("GO", None)
        self.active = ("GO", None)
        self.theta = 0.0
        self.omega = 0.0
        # scheduled stops (empty for every farm scenario: the code path below is then unchanged)
        self.stops = _clean_stops(spec, self.total)
        self.stop_i = 0                    # index of the next / current stop
        self.dwell_tau: Optional[float] = None   # elapsed dwell time (None = driving)
        self.task = "drive"
        if self.stops and self.stops[0][0] <= 0.01:
            self.v = 0.0                   # starts at the stop, working
            self.dwell_tau = 0.0
            self.task = self.stops[0][2] or "drive"
        self.x, self.y, self.heading = self._pose(0.0)

    def _pose(self, s: float) -> tuple[float, float, float]:
        if self.total <= 0:
            return self.pts[0][0], self.pts[0][1], 0.0
        s = min(max(s, 0.0), self.total)
        i = min(bisect.bisect_right(self.cum, s) - 1, len(self.pts) - 2)
        x0, y0 = self.pts[i]
        x1, y1 = self.pts[i + 1]
        L = self.cum[i + 1] - self.cum[i]
        f = (s - self.cum[i]) / L
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), math.atan2(y1 - y0, x1 - x0)

    def command(self, t: float, c: CmdIn) -> None:
        if isinstance(c, (tuple, list)):
            cmd, dec = c[0], (None if len(c) < 2 or c[1] is None else float(c[1]))
        else:
            cmd, dec = c, None
        if cmd not in ("GO", "SLOW", "STOP"):
            raise ValueError(f"bad command {cmd!r}")
        if (cmd, dec) != self.issued:
            self.issued = (cmd, dec)
            self.queue.append((t, cmd, dec))

    def step(self, t0: float, dt: float) -> None:
        sp = self.spec
        delay = self.delay
        while self.queue and self.queue[0][0] + delay <= t0 + 1e-9:
            _, cmd, dec = self.queue.popleft()
            self.active = (cmd, dec)
        cmd, dec = self.active
        if self.stops:
            self._step_with_stops(cmd, dec, dt)
            self.x, self.y, self.heading = self._pose(self.s)
        else:
            target = {"GO": sp.v_cruise, "SLOW": sp.v_slow, "STOP": 0.0}[cmd]
            a_dec = self.a_max if dec is None else min(self.a_max, max(dec, 1e-3))
            remaining = self.total - self.s
            a_end = self.P["end_decel_frac"] * self.a_max
            target = min(target, math.sqrt(max(0.0, 2.0 * a_end * remaining)))
            v_old = self.v
            if v_old < target:
                v_new = min(target, v_old + self.P["a_accel"] * dt)
            else:
                v_new = max(target, v_old - a_dec * dt)
            self.a_long = (v_new - v_old) / dt if dt > 0 else 0.0
            self.s = min(self.total, self.s + 0.5 * (v_old + v_new) * dt)
            if self.s >= self.total - 1e-9:
                v_new = 0.0
            self.v = v_new
            self.x, self.y, self.heading = self._pose(self.s)
        # pendulum
        L = sp.pendulum_L
        if L > 0:
            n = max(1, int(self.P["pendulum_substeps"]))
            h = dt / n
            c = self.P["pendulum_damping"]
            for _ in range(n):
                alpha = (-(self.g / L) * math.sin(self.theta)
                         - (self.a_long / L) * math.cos(self.theta) - c * self.omega)
                self.omega += alpha * h
                self.theta += self.omega * h

    def _step_with_stops(self, cmd: str, dec: Optional[float], dt: float) -> None:
        """One tick of a vehicle with scheduled stops (forward only)."""
        sp = self.spec
        v_old = self.v
        if self.dwell_tau is not None:                       # working at a stop
            _s_stop, dwell, _task = self.stops[self.stop_i]
            if cmd != "STOP":                                # a safety STOP freezes the work
                self.dwell_tau += dt
            if self.dwell_tau >= dwell - 1e-9:               # done: drive on from the next tick
                self.dwell_tau = None
                self.stop_i += 1
                self.task = "drive"
            self.v = 0.0
            self.a_long = (0.0 - v_old) / dt if dt > 0 else 0.0
            return
        target = {"GO": sp.v_cruise, "SLOW": sp.v_slow, "STOP": 0.0}[cmd]
        a_dec = self.a_max if dec is None else min(self.a_max, max(dec, 1e-3))
        a_end = self.P["end_decel_frac"] * self.a_max
        target = min(target, math.sqrt(max(0.0, 2.0 * a_end * (self.total - self.s))))
        s_stop = self.stops[self.stop_i][0] if self.stop_i < len(self.stops) else None
        if s_stop is not None:                               # ease into the next stop
            target = min(target, math.sqrt(max(0.0, 2.0 * a_end * (s_stop - self.s))))
        if v_old < target:
            v_new = min(target, v_old + self.P["a_accel"] * dt)
        else:
            v_new = max(target, v_old - a_dec * dt)
        self.a_long = (v_new - v_old) / dt if dt > 0 else 0.0
        s_new = min(self.total, self.s + 0.5 * (v_old + v_new) * dt)
        if s_stop is not None and s_new >= s_stop - 1e-3:   # arrived: start the dwell
            s_new, v_new = s_stop, 0.0
            self.dwell_tau = 0.0
            self.task = self.stops[self.stop_i][2] or "drive"
        if s_new >= self.total - 1e-9:
            v_new = 0.0
        self.s = s_new
        self.v = v_new

    def tool_pose(self) -> tuple:
        """(tool_a, tool_b, tool_c) now (see task_tool_pose)."""
        if self.dwell_tau is not None:
            _s, dwell, task = self.stops[self.stop_i]
            return task_tool_pose(task, self.dwell_tau, dwell)
        return task_tool_pose("drive")

    def truth(self) -> VehicleTruth:
        sp = self.spec
        ch, sh = math.cos(self.heading), math.sin(self.heading)
        rxs = []
        for k, (mx, my) in enumerate(sp.receivers):
            rxs.append((f"{sp.id}/{k}", self.x + ch * mx - sh * my, self.y + sh * mx + ch * my))
        if sp.pendulum_L > 0:
            px, py = self.x + ch * sp.pendulum_x, self.y + sh * sp.pendulum_x
            reach = sp.pendulum_L * math.sin(self.theta)
            lx, ly = px + ch * reach, py + sh * reach
        else:
            px = py = lx = ly = None
        cmd, dec = self.active
        ta, tb, tc = self.tool_pose()
        return VehicleTruth(
            id=sp.id, x=self.x, y=self.y, heading=self.heading, v=self.v, a_long=self.a_long,
            cmd_issued=self.issued[0], cmd_active=cmd,
            decel_active=self.a_max if dec is None else min(self.a_max, dec),
            length=sp.length, width=sp.width, receivers=rxs, swing=self.theta,
            swing_rate=self.omega, pendulum_L=sp.pendulum_L, pivot_x=px, pivot_y=py,
            load_x=lx, load_y=ly, mass=sp.mass, s=self.s, path_done=self.s >= self.total - 1e-9,
            task=self.task, tool_a=ta, tool_b=tb, tool_c=tc,
        )


# ---------------------------------------------------------------- world
class World:
    """Truth simulator. All randomness from `rng` (numpy Generator)."""

    def __init__(self, scenario: Scenario, rng: np.random.Generator,
                 overrides: Optional[Mapping] = None):
        self.scenario = scenario
        self.P = PR.group("world", overrides)
        self.g = self.P["g"]
        self.t = 0.0
        self.workers = {w.id: _Worker(w, rng, self.P) for w in scenario.workers}
        self.vehicles = {vh.id: _Vehicle(vh, self.P, self.g, overrides) for vh in scenario.vehicles}
        self.anchors = {a.id: AnchorTruth(a.id, float(a.x), float(a.y)) for a in scenario.anchors}
        # odometry noise on its own stream so calling odometry() never changes the truth
        self._odom_rng = np.random.default_rng(int(rng.integers(0, 2**63 - 1)))
        self._odom_scale = {vid: float(self._odom_rng.normal(0.0, self.P["odom_scale_sigma"]))
                            for vid in self.vehicles}
        self._odom_bias = {vid: 0.0 for vid in self.vehicles}
        self._odom_last_t = 0.0

    def step(self, dt: float, cmds: Optional[Mapping[str, CmdIn]] = None) -> Truth:
        """Advance by dt. `cmds` are issued at the current time and act after the actuator delay.
        A vehicle missing from `cmds` keeps its last command."""
        if dt <= 0:
            raise ValueError("dt must be > 0")
        t0 = self.t
        for vid, c in (cmds or {}).items():
            if vid in self.vehicles:
                self.vehicles[vid].command(t0, c)
        for w in self.workers.values():               # distance-triggered sprint (panic run)
            trig = w.spec.sprint_trigger
            if trig and w.sprint is None and w.spec.sprint and trig[0] in self.vehicles:
                vh = self.vehicles[trig[0]]
                if math.hypot(w.x - vh.x, w.y - vh.y) < float(trig[1]):
                    s0, s1, svx, svy = w.spec.sprint
                    w.sprint = (t0, t0 + (s1 - s0), svx, svy)
                    w.sprint_t0 = t0
        t1 = t0 + dt
        for w in self.workers.values():
            w.step(t0, t1)
        for vh in self.vehicles.values():
            vh.step(t0, dt)
        self.t = t1
        return self.truth()

    def truth(self) -> Truth:
        return Truth(
            t=self.t,
            workers={k: w.truth(self.t) for k, w in self.workers.items()},
            vehicles={k: vh.truth() for k, vh in self.vehicles.items()},
            anchors=dict(self.anchors),
        )

    def odometry(self) -> dict:
        """Noisy speed + heading per vehicle at the current time (heading bias drifts)."""
        P = self.P
        dt = max(0.0, self.t - self._odom_last_t)
        self._odom_last_t = self.t
        sh = math.radians(P["odom_sigma_heading"])
        drift = math.radians(P["odom_heading_drift"])
        out = {}
        for vid, vh in self.vehicles.items():
            r = self._odom_rng
            self._odom_bias[vid] += float(r.normal(0.0, drift * math.sqrt(dt))) if dt > 0 else 0.0
            v_m = vh.v * (1.0 + self._odom_scale[vid]) + float(r.normal(0.0, P["odom_sigma_v"]))
            h_m = wrap_angle(vh.heading + self._odom_bias[vid] + float(r.normal(0.0, sh)))
            sig_h = math.hypot(sh, drift * math.sqrt(max(self.t, 1.0)))
            sig_v = math.hypot(P["odom_sigma_v"], P["odom_scale_sigma"] * vh.v)
            out[vid] = Odom(self.t, max(0.0, v_m), h_m, sig_v, sig_h)
        return out
