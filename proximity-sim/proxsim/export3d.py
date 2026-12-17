"""Export proxsim runs for the 3D presentation app (proximity-3d/data/*.js).

    python -m proxsim.export3d --all --out ../proximity-3d/data        # every key + index.js
    python -m proxsim.export3d --only crossing,fall_in_path --out ../proximity-3d/data
    python -m proxsim.export3d --list                                  # keys, no run

Each key becomes one classic script (no module, no fetch: works from file://):

    window.PX_DATA=window.PX_DATA||{};
    window.PX_DATA["crossing"]={meta:..., frames:[...], health:..., events:..., metrics:...};

plus data/index.js with window.PX_INDEX (the key list) and window.PX_SUMMARY (the rows of
out/summary.md as objects). The format is documented in proximity-3d/DATA-SCHEMA.md.

How the per-tick data is captured without changing the simulator: while one sim.run() runs,
a capture context (Capture) temporarily wraps
    params.VIZ_HZ          -> 1 / SIM_DT, so sim._viz_frame (est / reach / sweep / map) runs every tick
    world.World.step       -> records the truth snapshot of every tick (facing, speed, fall, tag)
    radio.Radio._emit      -> records every range measured (the ranging pulses), and
    radio.Radio._range_meas   the true body-block / NLOS state of that link
    sim.resolve            -> wraps the scenario's HealthSource to record every HealthState used
and restores all of them afterwards. The wrappers only observe: they draw no random numbers and
return what the originals return, so the run is identical to a plain sim.run() (the export
checks this against out/summary.md, and tests/test_export3d.py against a lean run).

Same seeds and settings as run_scenarios.py (seed 0, scenario tech = uwb_twr), so the numbers
equal out/summary.md. Simulation only. Not safety-certified.
"""
from __future__ import annotations

import argparse
import contextlib
import dataclasses
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

from . import params as _params_mod
from . import radio as _radio_mod
from . import scenarios as SC
from . import sim as _sim_mod
from . import world as _world_mod
from .health import envelope
from .jos3_bridge import RISKS, Jos3JsonlHealth, ScriptedHealth, StaticHealth, shift_series
from .metrics import CMD_CODE, CMD_NAMES
from .params import P
from .safety import SafetyController
from .sim import Log, run

ROOT = Path(__file__).resolve().parents[1]                 # proximity-sim/
DEFAULT_OUT = ROOT.parent / "proximity-3d" / "data"
SUMMARY_MD = ROOT / "out" / "summary.md"
SCHEMA_VERSION = 1
DISCLAIMER = "Simulation only. Not safety-certified."
SEED = 0
MAX_TOTAL_BYTES = 10 * 1024 * 1024

# ---------------------------------------------------------------- the keys
# key -> how to run it. page = run_scenarios.py page whose summary row this run reproduces.
# fn / kw = scenario function and kwargs (as in scenarios.VARIANTS); safety False = baseline.
RUN_KEYS: list = [
    dict(key="crossing", page="crossing", fn="crossing", kw={}, group="crossing",
         title="Crossing: worker steps out from behind the shed (healthy)"),
    dict(key="crossing_heat", page="crossing_heat", fn="crossing_heat", kw={}, group="crossing",
         title="Same crossing, worker in heat strain ('danger')"),
    dict(key="crossing_nosafety", page="crossing", fn="crossing", kw={}, safety=False,
         group="baseline", title="Without the proximity shield (no-safety baseline)"),
    dict(key="fall_in_path", page="fall_in_path", fn="fall_in_path", kw={}, group="worker",
         title="Worker falls next to the tractor lane"),
    dict(key="panic_run", page="panic_run", fn="panic_run", kw={"health": "impaired"},
         group="worker", title="Panic run: impaired worker sprints toward the tractor"),
    dict(key="body_block_nlos_los", page="body_block_nlos", fn="body_block_nlos",
         kw={"tag_side": "left"}, group="radio",
         title="Body blocking: armband on the arm facing the tractor (LOS)"),
    dict(key="body_block_nlos_nlos", page="body_block_nlos", fn="body_block_nlos",
         kw={"tag_side": "right"}, group="radio",
         title="Body blocking: armband on the far arm (torso in between, NLOS)"),
    dict(key="three_tractors_map_anchored", page="three_tractors_map", fn="three_tractors_map",
         kw={"mode": "anchored"}, group="map",
         title="Three tractors, four workers: live map with 3 anchor poles (no GPS)"),
    dict(key="three_tractors_map_relative", page="three_tractors_map", fn="three_tractors_map",
         kw={"mode": "relative"}, group="map",
         title="Three tractors, four workers: relative map, no anchors, no GPS"),
    dict(key="cooling_robot_approach", page="cooling_robot_approach",
         fn="cooling_robot_approach", kw={}, group="robot",
         title="SafeDor cooling robot drives to a hot worker"),
    dict(key="radio_dropout", page="radio_dropout", fn="radio_dropout", kw={}, group="radio",
         title="Radio dropout: lost ranges and a lost GO link -> fail-safe STOP"),
    dict(key="pendulum_load", page="pendulum_load", fn="pendulum_load",
         kw={"brake_policy": "best"}, group="machine",
         title="Front loader with a hanging load: swing inside the stopping distance"),
    # construction site (site_construction.py): 16 armbands, backhoe + wrecking-ball crane, crowd-
    # located anchors and the site map. options = build_run size levers (DATA-SCHEMA.md); not in
    # out/summary.md (summary_optional: the export check skips the missing row). index=False: not
    # listed in data/index.js (the farm index keeps its bytes); the 3D app lists it from its own
    # meta (title, group, duration, note), as it does for runs exported outside the index.
    dict(key="construction_site", page="construction_site", fn="construction_site",
         kw={"mode": "anchored", "crew": 16}, group="construction",
         title="Construction site: 16 armbands map the site as they walk (UWB, no GPS)",
         options=dict(frame_stride=2, skip_known_anchor_rows=True, thin_far=1.0, round_reasons=1,
                      thin_links=33.0, drop_private=True,
                      stable_node_order=True,
                      max_reasons=3, crew_sweep=(4, 8)), summary_optional=True,
         index=False),
]
JOS3_GROUP = "jos3"
CURVE_KEY = "jos3_curve"

# column names (also written into every file as meta.cols)
COLS = dict(
    w=["x", "y", "facing", "speed", "fallen", "falling", "tag_x", "tag_y", "risk_idx", "k_total",
       "can_self_evade", "sprinting"],
    v=["x", "y", "heading", "v", "cmd", "cmd_active", "S_p", "ttc", "reason_idx", "swing",
       "failsafe", "r_used", "worst_worker_idx"],
    links=["worker_idx", "rx_idx", "r_meas", "nlos", "ok"],
    rr=["rx_idx_a", "rx_idx_b", "r_meas", "ok"],
    est=["worker_idx", "vehicle_idx", "x", "y", "a", "b", "angle"],
    reach=["worker_idx", "x", "y", "radius"],
    rings=["worker_idx", "vehicle_idx", "rx_x", "rx_y", "r"],
    sweep=["vehicle_idx", "xy_flat"],
    map=["node_idx", "x", "y", "a", "b", "angle"],
    health=["t", "risk", "psi", "core", "hr", "state", "alertness", "fall"],
    events=["t", "vehicle_id", "cmd", "reason", "reason_idx"],
    actuator_events=["t", "vehicle_id", "cmd_applied"],
)
# appended to cols.v (per run) only when a vehicle has a construction `kind` or work `stops`
V_EXT_COLS = ["task_idx", "tool_a", "tool_b", "tool_c", "s"]
PAINT_BY_KIND = {"backhoe_loader": "yellow", "wrecking_crane": "white_orange"}


# ---------------------------------------------------------------- small helpers
def _r(x: Any, nd: int = 2):
    """Round for JSON: None for None / NaN / inf, int when integral (shorter text)."""
    if x is None:
        return None
    x = float(x)
    if not math.isfinite(x):
        return None
    v = round(x, nd)
    if v == int(v) and abs(v) < 1e15:
        return int(v)
    return v


def _rs():
    """run_scenarios.py (project root, not in the package): its helpers keep us in step with it."""
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    import run_scenarios  # noqa: E402
    return run_scenarios


def _jsonable(o: Any, nd: int = 4) -> Any:
    """Recursively make numpy / tuple / NaN values JSON-safe (NaN, inf -> None; floats rounded
    to nd decimals)."""
    if isinstance(o, dict):
        return {str(k): _jsonable(v, nd) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v, nd) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (int, np.integer)):
        return int(o)
    if isinstance(o, (float, np.floating)):
        return _r(o, nd)
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist(), nd)
    return o


# ---------------------------------------------------------------- capture
class _RecHealth:
    """HealthSource wrapper: returns the wrapped source's state and records it."""

    def __init__(self, src):
        self.src = src
        self.rows: dict = {}

    def get(self, t: float, worker_id: str = ""):
        h = self.src.get(t, worker_id)
        self.rows.setdefault(worker_id, []).append((float(t), h))
        return h


class Capture:
    """Observe one sim.run(): truth per tick, every range measured, every HealthState used.

    Use as a context manager around exactly one run() call. All patches are restored on exit."""

    def __init__(self):
        self.world = None
        self.truths: list = []          # per tick: (t, workers {id: tuple}, vehicles {id: tuple})
        self.tools: list = []           # per tick: {vehicle id: (task, tool_a, tool_b, tool_c, s)}
        self.meas: list = []            # (t, tag_id, rx_id, r, ok, nlos_true, nlos_flag)
        self.health: Optional[_RecHealth] = None
        self._saved: list = []

    # -- hooks
    def _on_truth(self, world, truth) -> None:
        if self.world is None:
            self.world = world
        ws = {wid: (w.x, w.y, w.facing, w.speed, w.fallen, w.falling, w.tag_x, w.tag_y, w.tag_down)
              for wid, w in truth.workers.items()}
        vs = {vid: (v.x, v.y, v.heading, v.v, v.cmd_active, v.swing)
              for vid, v in truth.vehicles.items()}
        self.truths.append((truth.t, ws, vs))
        self.tools.append({vid: (getattr(v, "task", "drive"), getattr(v, "tool_a", 0.0),
                                 getattr(v, "tool_b", 0.0), getattr(v, "tool_c", 0.0), v.s)
                           for vid, v in truth.vehicles.items()})

    def __enter__(self):
        cap = self
        W, R, S, PM = _world_mod.World, _radio_mod.Radio, _sim_mod, _params_mod
        orig_step, orig_emit, orig_rm = W.step, R._emit, R._range_meas
        orig_resolve, orig_viz = S.resolve, PM.VIZ_HZ

        def step(self_w, dt, cmds=None):
            truth = orig_step(self_w, dt, cmds)
            cap._on_truth(self_w, truth)
            return truth

        def range_meas(self_r, key, d, nlos, t):
            res = orig_rm(self_r, key, d, nlos, t)
            self_r._px3d_nlos = bool(nlos)
            return res

        def emit(self_r, m):
            nl = bool(getattr(self_r, "_px3d_nlos", False)) if m.ok else False
            self_r._px3d_nlos = False
            cap.meas.append((float(m.t), m.tag_id, m.rx_id, float(m.r), bool(m.ok), nl,
                             bool(m.nlos_flag)))
            return orig_emit(self_r, m)

        def resolve(name_or_scenario, **kw):
            scen, health, label = orig_resolve(name_or_scenario, **kw)
            if health is not None:
                health = _RecHealth(health)
                cap.health = health
            return scen, health, label

        self._saved = [(W, "step", orig_step), (R, "_emit", orig_emit),
                       (R, "_range_meas", orig_rm), (S, "resolve", orig_resolve),
                       (PM, "VIZ_HZ", orig_viz)]
        W.step, R._emit, R._range_meas, S.resolve = step, emit, range_meas, resolve
        PM.VIZ_HZ = 1.0 / float(P.SIM_DT)          # one viz frame per sim tick (20 Hz)
        return self

    def __exit__(self, *exc):
        for obj, name, val in self._saved:
            setattr(obj, name, val)
        self._saved = []
        return False


def capture_run(fn: str, seed: int = SEED, **run_kw) -> tuple:
    """sim.run(fn, ...) under a Capture -> (Log, Capture)."""
    with Capture() as cap:
        log = run(fn, seed=seed, **run_kw)
    if len(cap.truths) != len(log.t) or len(log.frames) != len(log.t):
        raise RuntimeError(f"{fn}: capture out of step ({len(cap.truths)} truths, "
                           f"{len(log.frames)} frames, {len(log.t)} ticks)")
    log.extra["px3d_capture"] = cap
    return log, cap


# ---------------------------------------------------------------- health helpers
def _preset_name(h) -> Optional[str]:
    for name, mk in SC.HEALTH_PRESETS.items():
        ref = mk()
        if dataclasses.replace(ref, t=h.t) == h:
            return name
    return None


def health_source_label(src) -> str:
    inner = getattr(src, "src", src)
    if isinstance(inner, SC._ShiftedSource):
        base = inner.src
        return (f"JOS-3 thermoregulation model (armband JSONL {', '.join(base.devs) or '?'}, "
                f"shift minute {inner.t0_min:g})")
    if isinstance(inner, Jos3JsonlHealth):
        return (f"JOS-3 thermoregulation model (armband JSONL {', '.join(inner.devs) or '?'}, "
                f"shift minute {inner.t0_min:g})")
    if isinstance(inner, ScriptedHealth):
        return "scripted armband health (scenario timeline)"
    if isinstance(inner, StaticHealth):
        name = _preset_name(inner.h)
        return f"static preset '{name}'" if name else "static health state"
    return type(inner).__name__


def _health_row(t: float, h) -> list:
    return [_r(t, 2), h.risk, _r(h.psi, 2), _r(h.core, 2), _r(h.hr, 0), h.state,
            _r(h.alertness, 2), int(bool(h.fall))]


def compact_health(rec: Optional[_RecHealth], wids: list, t: np.ndarray) -> list:
    """Per worker: rows [t, risk, psi, core, hr, state, alertness, fall] at t0 and at changes."""
    out = []
    for wid in wids:
        rows = rec.rows.get(wid, []) if rec is not None else []
        if not rows:                                     # sim's default: healthy StaticHealth
            rows = [(float(t[0]) if len(t) else 0.0, SC.healthy_state())]
        series, prev = [], None
        for tt, h in rows:
            row = _health_row(tt, h)
            if prev is None or row[1:] != prev[1:]:
                series.append(row)
                prev = row
        out.append(series)
    return out


# ---------------------------------------------------------------- S_p at cruise
def sp_cruise(vspec, tech: str, h, var_r: Optional[float] = None) -> dict:
    """Protective distance at cruise for this machine: with health h and healthy (+ parts)."""
    c = SafetyController(vspec, P, tech=tech)
    env = envelope(h)
    sp, parts = c.protective_distance(vspec.v_cruise, env, var_r)
    sp_h = c.protective_distance(vspec.v_cruise, envelope(SC.healthy_state()), var_r)[0]
    return dict(_exact=dict(S_p=sp, S_p_healthy=sp_h, k=sp / sp_h, k_total_badge=env.k_total),
                S_p=_r(sp, 3), S_p_healthy=_r(sp_h, 3), k=_r(sp / sp_h, 3),
                S_m=_r(parts["S_m"], 3), S_h=_r(parts["S_h"], 3), C=_r(parts["C"], 3),
                Z=_r(parts["Z"], 3), T_r=_r(parts["T_r"], 3), a=_r(parts["a"], 3),
                v_h=_r(parts["v_h"], 3), v=_r(vspec.v_cruise, 3), var_r=_r(var_r, 5),
                k_total_badge=_r(env.k_total, 3))


# ---------------------------------------------------------------- one run -> dict
def _vehicle_kind(spec, ctrl_kind: str) -> str:
    if getattr(spec, "kind", None):
        return spec.kind
    if ctrl_kind == "cooling_robot":
        return "robot"
    return "tractor_loader" if spec.pendulum_L > 0 else "tractor"


def _bbox(log: Log, cap: Capture) -> list:
    xs, ys = [], []
    for v in log.vspecs:
        for x, y in v.path:
            xs.append(x)
            ys.append(y)
    for _, ws, vs in cap.truths:
        for w in ws.values():
            xs.append(w[0])
            ys.append(w[1])
        for v in vs.values():
            xs.append(v[0])
            ys.append(v[1])
    for a in log.scenario.anchors:
        xs.append(a.x)
        ys.append(a.y)
    for ob in log.scenario.meta.get("obstacles", []):
        xs += [ob[0], ob[2]]
        ys += [ob[1], ob[3]]
    return [_r(min(xs)), _r(min(ys)), _r(max(xs)), _r(max(ys))] if xs else [0, 0, 100, 60]


def _scenario_meta(meta: dict) -> dict:
    skip = {"label", "obstacles", "roster", "sitemap"}
    return _jsonable({k: v for k, v in meta.items() if k not in skip})


_NUM_RE = re.compile(r"\d+\.\d{2,}")


# "<left> [unit] < [k*name=]<right>": a comparison inside a reason string
_CMP_RE = re.compile(r"(-?\d+(?:\.\d+)?)\s*(?:m/s|m|s)?\s*<\s*(?:[^\s;<>()]*=)?(-?\d+(?:\.\d+)?)")


def _round_text(s: str, nd: int) -> str:
    """Numbers with more than nd decimals inside a display string, rounded to nd decimals; more
    decimals (up to nd + 3) when rounding would turn a true "a < b" into a false-looking one
    (r=17.71 < 1.5*S_p=17.74 must not read r=17.7 < 1.5*S_p=17.7)."""
    def rnd(n: int) -> str:
        return _NUM_RE.sub(lambda m_: f"{float(m_.group(0)):.{n}f}", s)
    true_cmp = [float(a) < float(b) for a, b in _CMP_RE.findall(s)]
    for n in range(nd, nd + 4):
        out = rnd(n)
        got = [float(a) < float(b) for a, b in _CMP_RE.findall(out)]
        if len(got) != len(true_cmp) or all(g or not t_ for g, t_ in zip(got, true_cmp)):
            return out
    return s


def build_run(key: str, log: Log, cap: Capture, title: str = "", group: str = "",
              var_r: Optional[float] = None, options: Optional[dict] = None) -> dict:
    """Everything the 3D app needs for one run (see DATA-SCHEMA.md).

    options (all off by default; the farm keys use none, so their files do not change):
      frame_stride=n          keep every n-th tick as a frame (frame_dt = n * dt); links / rr of
                              the dropped ticks are merged into the kept frame before them
      skip_known_anchor_rows  no map rows for anchors with known positions (they never move)
      thin_far=f              drop est / reach rows of workers farther than f * WATCH_RADIUS from
                              the vehicle whose track is shown; rows inside that vehicle's SLOW
                              radius (SLOW_FACTOR * S_p + body reach) and the worst worker of any
                              vehicle are always kept
      thin_links=d            drop armband -> MACHINE receiver link rows of a worker farther than
                              d m from that machine (true positions of the kept frame) unless the
                              worker is the machine's worst worker within the next 0.5 s; the 3D
                              app never draws those (fx.js: a machine link of an unreported worker
                              more than 32 m from the nearest machine is skipped). Anchor links and
                              the decisions are unchanged (display data only)
      round_reasons=nd        numbers inside reason strings rounded to nd decimals (display text;
                              identical strings merged); a string gets more decimals when nd
                              would make a true "a < b" read as false
      drop_private            no worker rows in frames.map / est whose ESTIMATE lies inside
                              scenario.meta["sitemap"]["privacy"] (the camp is never mapped)
      stable_node_order       map_nodes sorted by (first frame estimated, id) and map rows by node
                              index: same file for every PYTHONHASHSEED
      max_reasons=n           keep the first n strings of a reason entry (most severe first) and
                              add "(+k more)"; with frame_stride, only entries used by kept frames
                              and by events are written"""
    opt = dict(options or {})
    stride = max(1, int(opt.get("frame_stride", 1)))
    skip_known = bool(opt.get("skip_known_anchor_rows", False))
    thin_far = opt.get("thin_far")
    far2 = (float(thin_far) * float(P.WATCH_RADIUS)) ** 2 if thin_far else None
    thin_links = opt.get("thin_links")
    rnd = opt.get("round_reasons")
    max_rs = opt.get("max_reasons")
    scen = log.scenario
    priv = ([tuple(float(v) for v in r_) for r_ in (scen.meta.get("sitemap") or {}).get("privacy", ())]
            if opt.get("drop_private") else [])

    def _private(x: float, y: float) -> bool:
        return any(r_[0] <= x <= r_[2] and r_[1] <= y <= r_[3] for r_ in priv)
    wids, vids = log.worker_ids, log.vehicle_ids
    W, V, N = len(wids), len(vids), len(log.t)
    dt = float(scen.dt)
    world = cap.world
    ext_v = any(getattr(v, "kind", None) or getattr(v, "stops", None) for v in log.vspecs)
    cols = dict(COLS, v=COLS["v"] + V_EXT_COLS) if ext_v else COLS
    known_anchor_ids = {a.id for a in scen.anchors if getattr(a, "known", True)}
    unknown_anchor_ids = [a.id for a in scen.anchors if not getattr(a, "known", True)]

    # receivers: vehicle mounts (vehicle frame) then anchors (world frame)
    rx_table, rx_index = [], {}
    for i, v in enumerate(log.vspecs):
        for k_, (mx, my) in enumerate(v.receivers):
            rid = f"{v.id}/{k_}"
            rx_index[rid] = len(rx_table)
            rx_table.append(dict(id=rid, vehicle=i, x=_r(mx, 3), y=_r(my, 3)))
    for a in scen.anchors:
        rx_index[a.id] = len(rx_table)
        rx_table.append(dict(id=a.id, vehicle=-1, x=_r(a.x, 3), y=_r(a.y, 3)))

    # vehicles
    h0 = {wid: (cap.health.rows[wid][0][1] if cap.health and cap.health.rows.get(wid)
                else SC.healthy_state()) for wid in wids}
    h_first = h0[wids[0]] if wids else SC.healthy_state()
    vehicles, body_reach = [], []
    for i, v in enumerate(log.vspecs):
        c = log.ctrl[v.id]
        kind = _vehicle_kind(v, c["kind"])
        body_reach.append(float(c["body_reach"]))
        ext_fields = {}
        if getattr(v, "kind", None):
            ext_fields = dict(model=v.kind, paint=PAINT_BY_KIND.get(v.kind, "yellow"),
                              stops=[[_r(st[0], 3), _r(st[1], 3), st[2]]
                                     for st in (v.stops or [])])
        vehicles.append(dict(
            id=v.id, kind=kind, paint=("green", "orange")[i % 2] if kind != "robot" else "white",
            length=_r(v.length, 3), width=_r(v.width, 3),
            path=[[_r(x, 3), _r(y, 3)] for x, y in v.path],
            path_length=_r(log.vpath_len[i], 3),
            receivers=[dict(id=f"{v.id}/{k_}", idx=rx_index[f"{v.id}/{k_}"], x=_r(mx, 3),
                            y=_r(my, 3)) for k_, (mx, my) in enumerate(v.receivers)],
            pendulum=(dict(L=_r(v.pendulum_L, 3), pivot_x=_r(v.pendulum_x, 3))
                      if v.pendulum_L > 0 else None),
            a_brake=_r(v.a_brake, 3), a=_r(c["a"], 3), a_eff=_r(c["a_eff"], 3),
            T_r=_r(c["T_r"], 3), v_cruise=_r(v.v_cruise, 3), v_slow=_r(v.v_slow, 3),
            mass=_r(v.mass, 1), swing_bound=_r(c["swing"], 3), body_reach=_r(c["body_reach"], 3),
            C_static=_r(c["C_static"], 3), footprint=_jsonable(c["footprint"]),
            sp_cruise=sp_cruise(v, log.tech, h_first, var_r),
        ))
        vehicles[-1].update(ext_fields)

    # workers
    workers = []
    wspec = {w.id: w for w in scen.workers}
    for j, wid in enumerate(wids):
        s = wspec[wid]
        wk = world.workers[wid] if world is not None else None
        fall = None
        if s.fall_at is not None and wk is not None:
            fall = dict(t=_r(s.fall_at, 3), duration=_r(world.P["fall_duration"], 3),
                        dir=_r(math.atan2(wk.fall_dir[1], wk.fall_dir[0]), 4),
                        dist=_r(wk.fall_dist, 3), tag_down=bool(wk.fall_tag_down))
        sprint = None
        if wk is not None and wk.sprint is not None:
            s0, s1, svx, svy = wk.sprint
            sprint = dict(t0=_r(s0, 3), t1=_r(s1, 3), vx=_r(svx, 3), vy=_r(svy, 3),
                          speed=_r(math.hypot(svx, svy), 3),
                          trigger=_jsonable(s.sprint_trigger) if s.sprint_trigger else None)
        workers.append(dict(
            id=wid, height=_r(s.height, 3), body_radius=_r(s.body_radius, 3),
            tag_side=s.tag_side, variant=("worker_a", "worker_b")[j % 2],
            path=[[_r(t, 3), _r(x, 3), _r(y, 3)] for t, x, y in s.path], fall=fall,
            sprint=sprint,
            health_source=health_source_label(cap.health) if cap.health else
            "static preset 'healthy' (sim default)",
        ))
        if getattr(s, "role", None) is not None:
            workers[-1]["role"] = s.role
        if getattr(s, "look", None) is not None:
            workers[-1]["look"] = s.look

    # reason table: only the entries used, remapped (like viz._panel)
    if stride > 1 or max_rs:                    # only entries the file can show
        ticks = set(range(0, N, stride))
        for i_ in range(V):
            ch = np.nonzero(np.diff(log.cmd[:, i_].astype(int), prepend=-1))[0]
            ticks.update(int(k_) for k_ in ch)
        ticks_a = np.array(sorted(ticks), dtype=int)
        used = sorted({int(x) for x in np.unique(log.reason_idx[ticks_a])}) if N else []
    else:
        used = sorted({int(x) for x in np.unique(log.reason_idx)})

    def _trim(ent):
        ent = list(ent)
        if max_rs and len(ent) > int(max_rs):
            ent = ent[:int(max_rs)] + [f"(+{len(ent) - int(max_rs)} more)"]
        return ent
    if rnd is None and not max_rs:
        remap = {u: n for n, u in enumerate(used)}
        reasons = [list(log.reason_table[u]) for u in used]
    else:                                        # rounded display text, equal entries merged
        remap, reasons, seen_r = {}, [], {}
        for u in used:
            ent = tuple(_trim(_round_text(x, int(rnd)) if rnd is not None else x
                              for x in log.reason_table[u]))
            if ent not in seen_r:
                seen_r[ent] = len(reasons)
                reasons.append(list(ent))
            remap[u] = seen_r[ent]

    # map node table
    node_ids: list = []
    first_seen: dict = {}
    for q_, fr in enumerate(log.frames[::stride]):
        for row in fr["map"]:
            if skip_known and row[0] in known_anchor_ids:
                continue
            if priv and row[0] in wids and _private(row[1], row[2]):
                continue
            if row[0] not in node_ids:
                node_ids.append(row[0])
                first_seen[row[0]] = q_
    stable_nodes = bool(opt.get("stable_node_order"))
    if stable_nodes:
        # nodes first estimated in the same frame come in Python set order from MapBuilder
        # (hash seed dependent); sort them by name so the file is the same in every process
        node_ids.sort(key=lambda n: (first_seen[n], n))
    node_idx = {n: q for q, n in enumerate(node_ids)}

    # measurements grouped by tick
    tick_of = {round(float(t), 6): k for k, t in enumerate(log.t)}
    links_at: dict = {}
    rr_at: dict = {}
    widx = {w: j for j, w in enumerate(wids)}
    for (tm, tag, rx, r, ok, nl_true, nl_flag) in cap.meas:
        k = tick_of.get(round(tm, 6))
        if k is None:
            continue
        k -= k % stride                          # merged into the kept frame (stride 1: same)
        if tag in widx:
            if rx not in rx_index:
                continue
            links_at.setdefault(k, []).append(
                [widx[tag], rx_index[rx], _r(r) if ok else None,
                 (1 if nl_true else 0) | (2 if nl_flag else 0), int(ok)])
        elif tag in rx_index and rx in rx_index:
            rr_at.setdefault(k, []).append([rx_index[tag], rx_index[rx], _r(r) if ok else None,
                                            int(ok)])

    # sprint windows per worker (for the 'sprinting' flag)
    sprint_win = []
    for wid in wids:
        wk = world.workers[wid] if world is not None else None
        sprint_win.append((wk.sprint[0], wk.sprint[1]) if wk is not None and wk.sprint else None)

    stop = CMD_CODE["STOP"]
    task_names = list(P.TASK_NAMES)
    frames = []
    for k in range(0, N, stride):
        t, ws, vs = cap.truths[k]
        vf = log.frames[k]
        fr: dict = {"t": _r(log.t[k], 2)}
        wrows = []
        for j, wid in enumerate(wids):
            x, y, fac, spd, fallen, falling, tx, ty, _down = ws[wid]
            sw = sprint_win[j]
            sprinting = sw is not None and sw[0] < t <= sw[1] + 1e-9 and not fallen
            wrows.append([_r(x), _r(y), _r(fac, 3), _r(spd), int(fallen), int(falling), _r(tx),
                          _r(ty), int(log.risk[k, j]), _r(log.k_total[k, j], 3),
                          int(bool(log.evade[k, j])), int(sprinting)])
        fr["w"] = wrows
        vrows = []
        for i, vid in enumerate(vids):
            x, y, hd, vel, cmd_active, swing = vs[vid]
            failsafe = (0 if log.hb_ok[k, i] else 1) | \
                (2 if (int(log.act[k, i]) == stop and int(log.cmd[k, i]) != stop) else 0)
            vrows.append([_r(x), _r(y), _r(hd, 3), _r(vel), int(log.cmd[k, i]),
                          CMD_CODE[cmd_active], _r(vf["v"][i][5]), _r(log.ttc[k, i]),
                          remap[int(log.reason_idx[k, i])], _r(swing, 3), failsafe,
                          _r(log.r_dec[k, i]), int(log.worst[k, i])])
            if ext_v:
                task, ta, tb, tc, s_ = cap.tools[k][vid]
                vrows[-1] += [task_names.index(task) if task in task_names else 0, _r(ta, 3),
                              _r(tb, 3), _r(tc, 3), _r(s_, 2)]
        fr["v"] = vrows
        if k in links_at:
            lk = links_at[k]
            if thin_links:
                d2 = float(thin_links) ** 2
                k1 = min(N, k + max(1, int(round(0.5 / dt))) + 1)
                worst_soon = [set(int(q) for q in log.worst[k:k1, i]) for i in range(V)]
                wxy = [ws[wid][:2] for wid in wids]
                vxy = [vs[vid][:2] for vid in vids]

                def _shown(row):
                    vi = rx_table[row[1]]["vehicle"]
                    if vi < 0 or row[0] in worst_soon[vi]:
                        return True
                    (xw, yw), (xv, yv) = wxy[row[0]], vxy[vi]
                    return (xw - xv) ** 2 + (yw - yv) ** 2 <= d2
                lk = [row for row in lk if _shown(row)]
            if lk:
                fr["links"] = lk
        if k in rr_at:
            fr["rr"] = rr_at[k]
        est_rows, reach_rows = vf["est"], vf["reach"]
        if priv and est_rows:
            est_rows = [e for e in est_rows if not _private(e[2], e[3])]
        if far2 is not None and est_rows:
            worst_k = {int(log.worst[k, i]) for i in range(V)}
            keep2 = []
            for i in range(V):
                sp = float(log.S_p[k, i])
                rk = float(P.SLOW_FACTOR) * sp + body_reach[i] if math.isfinite(sp) else 0.0
                keep2.append(max(far2, rk * rk))
            far_w = {e[0] for e in est_rows if e[0] not in worst_k
                     and (e[2] - vs[vids[e[1]]][0]) ** 2 + (e[3] - vs[vids[e[1]]][1]) ** 2
                     > keep2[e[1]]}
            est_rows = [e for e in est_rows if e[0] not in far_w]
            reach_rows = [e for e in reach_rows if e[0] not in far_w]
        if est_rows:
            fr["est"] = [[e[0], e[1]] + [_r(z) for z in e[2:6]] + [_r(e[6], 3)] for e in est_rows]
        if reach_rows:
            fr["reach"] = [[e[0]] + [_r(z) for z in e[1:]] for e in reach_rows]
        if vf["rings"]:
            fr["rings"] = [[e[0], e[1]] + [_r(z) for z in e[2:]] for e in vf["rings"]]
        if vf["sweep"]:
            fr["sweep"] = [[i_, [_r(c) for p in pts for c in p]] for i_, pts in vf["sweep"]]
        map_rows = [e for e in vf["map"] if e[0] in node_idx] if skip_known else vf["map"]
        if priv:
            map_rows = [e for e in map_rows if not (e[0] in wids and _private(e[1], e[2]))]
        if stable_nodes:
            map_rows = sorted(map_rows, key=lambda e: node_idx[e[0]])
        if map_rows:
            fr["map"] = [[node_idx[e[0]]] + [_r(z) for z in e[1:5]] + [_r(e[5], 3)]
                         for e in map_rows]
        frames.append(fr)

    events = []                                  # same changes as Log.events(), with the index
    for i, vid in enumerate(vids):
        prev = None
        for k in range(N):
            c = int(log.cmd[k, i])
            if c != prev:
                rs = log.reasons_at(k, i)
                txt = "; ".join(rs[:2])
                events.append([_r(log.t[k], 2), vid, CMD_NAMES[c],
                               txt if rnd is None else _round_text(txt, int(rnd)),
                               remap[int(log.reason_idx[k, i])]])
                prev = c
    events.sort(key=lambda e: e[0])
    act_events = []
    for i, vid in enumerate(vids):
        prev = None
        for k in range(N):
            c = int(log.act[k, i])
            if c != prev:
                act_events.append([_r(log.t[k], 2), vid, CMD_NAMES[c]])
                prev = c
    act_events.sort(key=lambda e: e[0])

    meta = dict(
        schema=SCHEMA_VERSION, key=key, title=title or log.label, group=group,
        scenario=scen.name, label=log.label, tech=log.tech, seed=log.seed, safety=log.safety,
        brake_policy=log.brake_policy, duration=_r(scen.duration, 3),
        frame_dt=_r(dt * stride, 3), n_frames=len(frames), t0=_r(log.t[0], 3) if N else 0,
        field_size=_jsonable(scen.field_size),
        bbox=_bbox(log, cap), obstacles=_jsonable(scen.meta.get("obstacles", [])),
        anchors=[[a.id, _r(a.x, 3), _r(a.y, 3)] for a in scen.anchors],
        receivers=rx_table, vehicles=vehicles, workers=workers, map_mode=scen.map_mode,
        map_nodes=node_ids,
        roster=[[w, _r(a, 3), _r(b, 3)] for w, (a, b) in (scen.meta.get("roster") or {}).items()],
        dropouts=_jsonable(scen.dropouts), go_drops=_jsonable(scen.go_drops),
        scenario_meta=_scenario_meta(scen.meta), scenario_note=scen.note,
        risks=list(RISKS), cmds=list(CMD_NAMES),
        params=dict(SLOW_FACTOR=P.SLOW_FACTOR, WATCH_RADIUS=P.WATCH_RADIUS,
                    GO_TIMEOUT=P.GO_TIMEOUT, LOAD_RADIUS=P.LOAD_RADIUS,
                    tag_lateral_offset=world.P["tag_lateral_offset"] if world else None,
                    fall_duration=world.P["fall_duration"] if world else None,
                    range_rate_hz=_radio_mod.PR.tech_params(log.tech)["rate_hz"]),
        cols=cols, disclaimer=DISCLAIMER,
    )
    if ext_v:
        meta["task_names"] = task_names
    if unknown_anchor_ids:
        meta["anchors_unknown"] = unknown_anchor_ids
    if log.extra.get("sitemap") is not None:
        meta["sitemap"] = _jsonable(log.extra["sitemap"])
    return dict(meta=meta, frames=frames,
                health=dict(cols=COLS["health"], workers=compact_health(cap.health, wids, log.t)),
                events=events, actuator_events=act_events, reasons=reasons)


# ---------------------------------------------------------------- metrics + summary rows
def metrics_dict(log: Log) -> dict:
    m = log.metrics()
    contact = np.nonzero((log.clear <= 0.0).any(axis=(1, 2)))[0] if log.clear.size else []
    return dict(
        collision=bool(m.collision), moving_contact=bool(m.moving_contact),
        min_clearance=_r(m.min_clearance, 3), t_min_clearance=_r(m.t_min_clearance, 2),
        min_pair=list(m.min_pair), t_contact=_r(log.t[contact[0]], 2) if len(contact) else None,
        first_stop=_r(m.first_stop_t, 2), stops=m.stop_count, nuisance_stops=m.nuisance_stops,
        pct_stopped=_r(m.pct_stopped, 2), unneeded_stop_pct=_r(m.unneeded_stop_pct, 2),
        failsafe_frames=m.failsafe_frames,
        stop_list=[dict(t=_r(s.t, 2), vehicle=s.vehicle, cmd_before=s.cmd_before,
                        cf_clearance=_r(s.cf_clearance, 3), nuisance=bool(s.nuisance),
                        reasons=list(s.reasons)) for s in m.stops],
    )


def summary_label(page: str, log: Log) -> str:
    """The `scenario` cell run_scenarios.py writes for this run's row."""
    if page == "jos3_shift":
        return f"jos3_shift [min {log.scenario.meta.get('t0_min', 0.0):.4g}]"
    return page if len(SC.VARIANTS[page]) == 1 else f"{page} [{log.label}]"


def parse_summary(path: Path = SUMMARY_MD) -> dict:
    """out/summary.md -> {rows: [{scenario, tech, ..., notes, num: {...}}], run, runtime, ...}."""
    RS = _rs()
    rows, timings = RS.read_summary_rows(path)
    txt = path.read_text(encoding="utf-8")
    run_line = next((ln for ln in txt.splitlines() if ln.startswith("Run: ")), "")
    out_rows = []
    for r in rows:
        d = dict(r)
        d["num"] = _row_numbers(d)
        out_rows.append(d)
    return dict(source="proximity-sim/out/summary.md", disclaimer=DISCLAIMER, run=run_line,
                columns=[h for h, _ in RS.COLS], keys=[k for _, k in RS.COLS],
                rows=out_rows, runtime_s=_jsonable(timings))


def _first_num(s: str) -> Optional[float]:
    m = re.search(r"-?\d+(?:\.\d+)?", s or "")
    return float(m.group(0)) if m else None


def _row_numbers(r: dict) -> dict:
    """Numbers parsed out of the summary cells (the strings stay the source of truth)."""
    col = r.get("collisions", "")
    if "/" in col:
        a, b = col.split("/", 1)
        coll = [int(a), int(b)]
    else:
        coll = [1 if col == "YES" else 0, 1]
    mean = re.search(r"mean ([\d.]+)", r.get("min_clearance", ""))
    base = r.get("baseline", "")
    return dict(
        collisions=coll[0], runs=coll[1], min_clearance=_first_num(r.get("min_clearance", "")),
        mean_min_clearance=float(mean.group(1)) if mean else None,
        first_stop=_first_num(r.get("first_stop", "")), stops=_first_num(r.get("stops", "")),
        nuisance=_first_num(r.get("nuisance", "")), pct_stopped=_first_num(r.get("pct_stopped", "")),
        unneeded=_first_num(r.get("unneeded", "")),
        baseline_collision=base.startswith("COLLISION") if base and base != "-" else None,
        baseline_min_clearance=_first_num(base.split("min", 1)[1]) if "min" in base else None,
        mc=coll[1] > 1,
    )


def expected_row(page: str, log: Log, bl: Log, ms: list) -> dict:
    """The row run_scenarios.make_row would write for these runs (notes left empty)."""
    return dict(_rs().make_row(summary_label(page, log), log, ms, bl, ""))


# ---------------------------------------------------------------- JOS-3 plan
def jos3_plan(seed: int = SEED, tech: Optional[str] = None, jos3: Optional[str] = None) -> dict:
    """Same shift sweep and sample minutes as run_scenarios.Runner.jos3_shift."""
    RS = _rs()
    src = RS.load_jos3(jos3)
    tech = tech or "uwb_twr"
    minutes = np.arange(0, int(src.duration_s() // 60) + 1, dtype=float)
    dev = src.devs[0] if src.devs else ""
    series = shift_series(src, minutes, dev)
    scen, _ = SC.crossing(tech=tech)
    v = scen.vehicles[0]
    ctrl = SafetyController(v, P, tech=tech)
    var_r = RS.tech_var_r(tech, seed)
    sp_ref = ctrl.protective_distance(v.v_cruise, envelope(SC.healthy_state()), var_r)[0]
    S_p, risks, states = [], [], []
    for _m, h in series:
        S_p.append(ctrl.protective_distance(v.v_cruise, envelope(h), var_r)[0])
        risks.append("unknown" if (h.state in ("removed", "worn") or h.risk not in
                                   ("ok", "caution", "warning", "danger")) else h.risk)
        states.append(h.state)
    S_p = np.array(S_p)
    k = S_p / sp_ref
    falls = [i for i, (_m, h) in enumerate(series) if h.fall]
    fall_events = [t for t, _ in src.events(dev, "fall")]
    removed = [i for i, st in enumerate(states) if st == "removed"]
    picks, skipped = RS.Runner.jos3_samples(minutes, S_p, states, risks, falls)
    r_app = P.JOS3_APPEAR_FACTOR * float(S_p.max())
    samples = []
    for i, lab in picks:
        m = float(minutes[i])
        t0 = m
        if lab == "fall":
            tf = min((t for t in fall_events if t >= (m - 1) * 60.0), default=m * 60.0)
            t0 = (tf - P.JOS3_FALL_LEAD_S) / 60.0
        samples.append(dict(key=f"jos3_min{t0:.4g}".replace(".", "_"), minute=m, t0=t0,
                            label=lab, idx=int(m)))
    return dict(src=src, tech=tech, minutes=minutes, dev=dev, series=series, vspec=v,
                var_r=var_r, sp_ref=sp_ref, S_p=S_p, k=k, risks=risks, states=states,
                falls=falls, fall_events=fall_events, removed=removed, samples=samples,
                skipped=skipped, r_app=r_app)


def build_jos3_curve(plan: dict) -> dict:
    mins = plan["minutes"]
    ser = plan["series"]
    S_p, k = plan["S_p"], plan["k"]
    curve = dict(
        cols=["minute", "S_p", "k", "risk", "core", "psi", "hr", "state", "fall", "removed"],
        minute=[_r(m, 2) for m in mins], S_p=[_r(x, 3) for x in S_p], k=[_r(x, 3) for x in k],
        risk=list(plan["risks"]), core=[_r(h.core, 2) for _m, h in ser],
        psi=[_r(h.psi, 2) for _m, h in ser], hr=[_r(h.hr, 0) for _m, h in ser],
        state=[h.state for _m, h in ser], fall=[int(bool(h.fall)) for _m, h in ser],
        removed=[int(i in set(plan["removed"])) for i in range(len(mins))],
    )
    meta = dict(
        schema=SCHEMA_VERSION, key=CURVE_KEY, kind="curve",
        title="Protective distance S_p over a JOS-3 work shift", group=JOS3_GROUP,
        tech=plan["tech"], seed=SEED, dev=plan["dev"], n_minutes=len(mins),
        duration=_r(float(mins[-1]) * 60.0 if len(mins) else 0.0, 1),
        vehicle=dict(id=plan["vspec"].id, v_cruise=_r(plan["vspec"].v_cruise, 3)),
        var_r=_r(plan["var_r"], 5), S_p_healthy=_r(plan["sp_ref"], 3),
        S_p_min=_r(float(S_p.min()), 3), S_p_max=_r(float(S_p.max()), 3),
        r_appear=_r(plan["r_app"], 3),
        samples=[[s["minute"], s["label"], s["key"]] for s in plan["samples"]],
        fall_events_min=[_r(t / 60.0, 3) for t in plan["fall_events"]],
        skipped=list(plan["skipped"]),
        health_source=f"JOS-3 thermoregulation model (armband JSONL {plan['dev']})",
        note=("S_p at the lane tractor's cruise speed for the armband health of every shift "
              "minute; k = S_p / S_p(healthy) for this tractor and tech"),
        disclaimer=DISCLAIMER,
    )
    return dict(meta=meta, curve=curve)


# ---------------------------------------------------------------- captions (numbers from data)
def _first_action(d: dict) -> Optional[list]:
    return next((e for e in d["events"] if e[2] != "GO"), None)


def caption(key: str, d: dict) -> str:
    m, meta = d["metrics"], d["meta"]
    sm = meta.get("scenario_meta", {})
    v0 = meta["vehicles"][0] if meta.get("vehicles") else {}
    sp = v0.get("sp_cruise", {})
    fs = m.get("first_stop")
    fs_txt = f"STOP at {fs:.2f} s" if fs is not None else "no STOP"
    fa = _first_action(d)
    if key == "crossing":
        return (f"Worker steps out of the shed at {sm.get('r_appear', 0):.1f} m. Ring S_p "
                f"{sp.get('S_p', 0):.1f} m at cruise: first {fa[2] if fa else 'GO'} at "
                f"{fa[0] if fa else 0:.2f} s, {fs_txt}, min clearance {m['min_clearance']:.2f} m.")
    if key == "crossing_heat":
        h = d["health"]["workers"][0][0]
        return (f"Same crossing in heat strain (core {h[3]:.1f} C, PSI {h[2]:g}): ring "
                f"{sp.get('S_p_healthy', 0):.1f} -> {sp.get('S_p', 0):.1f} m, {fs_txt}, min "
                f"clearance {m['min_clearance']:.2f} m.")
    if key == "crossing_nosafety":
        tc = m.get("t_contact")
        return ("No proximity shield: the tractor keeps going"
                + (f"; contact at t={tc:.2f} s." if tc is not None else "."))
    if key == "fall_in_path":
        return (f"Worker falls at {sm.get('fall_at', 0):.1f} s, armband fall event at "
                f"{sm.get('fall_event_t', 0):.1f} s: {fs_txt}, the tractor holds "
                f"(min clearance {m['min_clearance']:.2f} m).")
    if key == "panic_run":
        sw = meta["workers"][0].get("sprint") or {}
        return (f"Impaired worker sprints {sw.get('speed', 0):g} m/s toward the lane at "
                f"{sw.get('t0', 0):.2f} s; TTC rule: {fs_txt}, min clearance "
                f"{m['min_clearance']:.2f} m.")
    if key.startswith("body_block_nlos"):
        side = "facing the tractor (LOS)" if key.endswith("_los") else "on the far arm (NLOS)"
        n_ok = sum(1 for fr in d["frames"] for ln in fr.get("links", []) if ln[4])
        n_nl = sum(1 for fr in d["frames"] for ln in fr.get("links", []) if ln[4] and ln[3] & 1)
        return (f"Armband {side}: {100.0 * n_nl / max(n_ok, 1):.0f} % of ranges body-blocked; "
                f"{fs_txt}, min clearance {m['min_clearance']:.2f} m.")
    if key.startswith("three_tractors_map"):
        mode = meta.get("map_mode")
        rm = m.get("map_rmse_workers_mean")
        return (f"3 tractors, 4 workers, live map without GPS ({mode}"
                + (", anchor poles" if mode == "anchored" else ", no anchors") + ")"
                + (f": worker map error {rm:.2f} m RMSE." if rm is not None else "."))
    if key == "cooling_robot_approach":
        return (f"SafeDor cooling robot drives to a hot worker and stops: {fs_txt}, min "
                f"clearance {m['min_clearance']:.2f} m.")
    if key == "radio_dropout":
        d0, d1 = sm.get("dropout", [0, 0])
        g0, g1 = sm.get("go_drop", [0, 0])
        return (f"Ranges lost {d0:g}-{d1:g} s -> fail-safe {fs_txt}; GO link lost {g0:g}-{g1:g} s "
                f"-> the actuator stops by itself.")
    if key == "pendulum_load":
        pen = v0.get("pendulum") or {}
        mx = max((abs(fr["v"][0][9]) for fr in d["frames"]), default=0.0)
        return (f"Hanging {pen.get('L', 0):g} m load: swing bound {v0.get('swing_bound', 0):.2f} m "
                f"inside S_p {sp.get('S_p', 0):.1f} m; max swing {math.degrees(mx):.0f} deg; "
                f"{fs_txt}.")
    if key == "construction_site":
        smap = meta.get("sitemap") or {}
        lms = [r for r in smap.get("landmarks", []) if not r[1]]
        n_known = sum(1 for r in smap.get("landmarks", []) if r[1])
        loc = sum(1 for r in lms if r[3] is not None)
        rm = m.get("map_rmse_workers_mean")
        e2 = ((m.get("construction") or {}).get("encounters") or {}).get("E2") or {}
        anc = (f"{n_known} surveyed anchors on the hoarding corners and posts fix the site border; "
               f"{loc}/{len(lms)} anchors at the work-area centres located from the armbands and "
               f"machine tags" if lms else
               f"{n_known} surveyed anchors (fallback: the work-area centres surveyed too)")
        txt = (f"{len(meta.get('workers', []))} armbands, a backhoe and a wrecking-ball crane, no "
               f"GPS: {anc}" + (f", worker map error {rm:.2f} m RMSE" if rm is not None else ""))
        if e2.get("t") is not None:
            txt += f"; backhoe {e2.get('cmd')} for a worker at {e2['t']:.2f} s"
        return txt + f"; min clearance {m['min_clearance']:.2f} m."
    if key.startswith("jos3_min"):
        js = meta.get("jos3", {})
        return (f"Shift minute {js.get('minute', 0):g} ({js.get('label', '')}): risk "
                f"{js.get('risk')}, core {js.get('core') or 0:.2f} C, PSI {js.get('psi') or 0:.1f}: "
                f"S_p {sp.get('S_p', 0):.1f} m (k {sp.get('k', 0):.2f}), {fs_txt}.")
    return meta.get("scenario_note", "")


# ---------------------------------------------------------------- building keys
def _mc_seeds(page: str) -> int:
    return P.MC_DEFAULT if page in _rs().MC_ALWAYS else 1


def export_run_key(spec: dict, seed: int = SEED) -> tuple:
    """Run one RUN_KEYS entry -> (data dict, expected summary row)."""
    fn, kw, page = spec["fn"], dict(spec["kw"]), spec["page"]
    safety = spec.get("safety", True)
    opts = dict(spec.get("options") or {})
    log, cap = capture_run(fn, seed=seed, safety=safety, **kw)
    d = build_run(spec["key"], log, cap, title=spec["title"], group=spec["group"], options=opts)
    m = metrics_dict(log)
    if "sitemap" in d["meta"] and opts.get("crew_sweep"):
        d["meta"]["sitemap"]["by_crew"] = crew_sweep(fn, kw, opts["crew_sweep"], seed, log)
    if fn == "construction_site":
        from .site_construction import analyse
        m["construction"] = _jsonable(analyse(log))
    fn0, kw0 = SC.VARIANTS[page][0]                  # run_scenarios: the page's baseline run
    if safety:
        bl = run(fn0, seed=seed, safety=False, lean=True, **kw0)
        n = _mc_seeds(page)
        ms = [log.metrics()] + [run(fn, seed=s, lean=True, **kw).metrics()
                                for s in range(seed + 1, seed + n)]
        row = expected_row(page, log, bl, ms)
        m["baseline"] = dict(collision=bool(bl.metrics().collision),
                             min_clearance=_r(bl.metrics().min_clearance, 3),
                             t_contact=metrics_dict(bl)["t_contact"])
        if n > 1:
            from .metrics import summarize_mc
            m["mc"] = _jsonable(summarize_mc(ms))
    else:                                            # this IS the baseline of the page
        safe = run(fn, seed=seed, lean=True, **kw)
        row = dict(scenario=summary_label(page, safe), baseline=_rs().baseline_cell(log))
        m["baseline"] = None
        m["with_safety"] = dict(collision=bool(safe.metrics().collision),
                                min_clearance=_r(safe.metrics().min_clearance, 3),
                                first_stop=_r(safe.metrics().first_stop_t, 2))
    if log.scenario.map_mode:
        sel = log.t > 5.0
        w_, v_ = log.map_rmse_w[sel], log.map_rmse_v[sel]
        m["map_rmse_workers_mean"] = _r(np.nanmean(w_), 3) if np.isfinite(w_).any() else None
        m["map_rmse_vehicles_mean"] = _r(np.nanmean(v_), 3) if np.isfinite(v_).any() else None
        m["map_rmse_workers"] = [_r(x, 3) for x in log.map_rmse_w]
    m["summary_label"] = summary_label(page, log)
    m["expected_row"] = row
    d["metrics"] = m
    return d, row


def crew_sweep(fn: str, kw: dict, crews, seed: int, main_log: Log) -> dict:
    """Same scenario with fewer armbands (lean runs, same seed): sitemap series
    [t, walk_m2, located, on_map] per crew size, plus the main run's."""
    def short(series):
        return [[r[0], r[1], r[4], r[5]] for r in series]
    out = {}
    for n in crews:
        lg = run(fn, seed=seed, lean=True, **dict(kw, crew=int(n)))
        out[str(int(n))] = short((lg.extra.get("sitemap") or {}).get("series", []))
    out[str(int(kw.get("crew", len(main_log.worker_ids))))] = short(
        (main_log.extra.get("sitemap") or {}).get("series", []))
    return out


def export_jos3_keys(plan: dict, seed: int = SEED) -> list:
    out = []
    src, tech, r_app = plan["src"], plan["tech"], plan["r_app"]
    for s in plan["samples"]:
        t0, lab = s["t0"], s["label"]
        log, cap = capture_run("jos3_shift", seed=seed, tech=tech, source=src, t0_min=t0,
                               label=f"{lab}: minute {t0:.1f}", r_appear=r_app)
        d = build_run(s["key"], log, cap, title=f"JOS-3 shift minute {t0:g}: {lab}",
                      group=JOS3_GROUP, var_r=plan["var_r"])
        i = s["idx"]
        h = plan["series"][i][1]
        d["meta"]["vehicles"][0]["sp_cruise"].update(
            S_p=_r(plan["S_p"][i], 3), S_p_healthy=_r(plan["sp_ref"], 3), k=_r(plan["k"][i], 3))
        d["meta"]["vehicles"][0]["sp_cruise"]["_exact"].update(
            S_p=float(plan["S_p"][i]), S_p_healthy=float(plan["sp_ref"]), k=float(plan["k"][i]))
        d["meta"]["jos3"] = dict(minute=s["minute"], t0_min=_r(t0, 4), label=lab,
                                 risk=h.risk, psi=_r(h.psi, 2), core=_r(h.core, 2),
                                 hr=_r(h.hr, 0), state=h.state, dev=plan["dev"],
                                 r_appear=_r(r_app, 3), S_p=_r(plan["S_p"][i], 3),
                                 k=_r(plan["k"][i], 3))
        bl = run("jos3_shift", seed=seed, tech=tech, safety=False, lean=True, source=src,
                 t0_min=plan["samples"][0]["t0"], r_appear=r_app)
        m = metrics_dict(log)
        row = expected_row("jos3_shift", log, bl, [log.metrics()])
        m["baseline"] = dict(collision=bool(bl.metrics().collision),
                             min_clearance=_r(bl.metrics().min_clearance, 3),
                             t_contact=metrics_dict(bl)["t_contact"])
        m["summary_label"] = summary_label("jos3_shift", log)
        m["expected_row"] = row
        d["metrics"] = m
        out.append((s["key"], d, row))
    return out


# ---------------------------------------------------------------- live use (tools/server.py)
def export_log(log: Log, cap: Optional[Capture] = None, key: Optional[str] = None,
               title: str = "", group: str = "sandbox", baseline: Optional[Log] = None) -> dict:
    """One Log -> the same dict as data/<key>.js (without the summary-row check).

    The Log must come from capture_run() / run_export() (a plain sim.run() Log lacks the per-tick
    truth, ranges and health that the 3D app draws)."""
    cap = cap or log.extra.get("px3d_capture")
    if cap is None:
        raise ValueError("export_log needs a Log made by export3d.capture_run() or run_export()")
    key = key or log.name
    d = build_run(key, log, cap, title=title or log.label, group=group)
    m = metrics_dict(log)
    m["baseline"] = None if baseline is None else dict(
        collision=bool(baseline.metrics().collision),
        min_clearance=_r(baseline.metrics().min_clearance, 3),
        t_contact=metrics_dict(baseline)["t_contact"])
    if log.scenario.map_mode:
        sel = log.t > 5.0
        w_ = log.map_rmse_w[sel]
        m["map_rmse_workers_mean"] = _r(np.nanmean(w_), 3) if np.isfinite(w_).any() else None
    d["metrics"] = m
    d["meta"]["note"] = caption(key, d) if key in {s["key"] for s in RUN_KEYS} else \
        log.scenario.note
    return strip_private(d)


def run_export(name: Any, seed: int = SEED, key: Optional[str] = None, baseline: bool = True,
               **run_kw) -> dict:
    """sim.run(name, seed, **run_kw) under a Capture -> export dict (for POST /api/run).

    run_kw: anything sim.run takes (tech, health, safety, brake_policy, duration, overrides,
    scenario variant kwargs such as tag_side). baseline=True also runs the no-safety baseline
    (lean) for metrics.baseline."""
    log, cap = capture_run(name, seed=seed, **run_kw)
    bl = None
    if baseline and log.safety:
        kw = {k: v for k, v in run_kw.items() if k != "safety"}
        bl = run(name, seed=seed, safety=False, lean=True, **kw)
    return export_log(log, cap, key=key or (name if isinstance(name, str) else log.name),
                      baseline=bl)


# ---------------------------------------------------------------- constants for the JS preview
def _safe_value(v: Any) -> Any:
    v = _jsonable(v, 9)
    try:
        json.dumps(v, allow_nan=False)
        return v
    except (TypeError, ValueError):
        return str(v)


def _envelope_vector(name: str, h) -> dict:
    from .health import severities
    env = envelope(h)
    sev = severities(h)
    return dict(name=name, state=_safe_value(dataclasses.asdict(h)),
                severities=_safe_value(sev),
                envelope=dict(v_h=_r(env.v_h, 6), a_h=_r(env.a_h, 6),
                              t_react_h=_r(env.t_react_h, 6), q_scale=_r(env.q_scale, 6),
                              extra_margin=_r(env.extra_margin, 6),
                              can_self_evade=bool(env.can_self_evade), k_total=_r(env.k_total, 6),
                              tag_on_body=bool(env.tag_on_body), reasons=list(env.reasons)))


def build_params() -> dict:
    """window.PX_PARAMS: every tagged proxsim constant + test vectors for a JS port of
    health.envelope() and SafetyController.protective_distance() (src/sandbox/preview.js)."""
    from . import params_radio as PR
    from .params_health import H as HT
    from .types import HealthState
    constants, info = {}, {}
    for c in P.table():
        constants[c.name] = _safe_value(c.value)
        info[c.name] = [c.unit, c.tag, c.note]
    states = [(n, mk()) for n, mk in SC.HEALTH_PRESETS.items()]
    states += [
        ("caution (example)", HealthState(t=0.0, risk="caution", psi=3.0, core=37.8, core_var=0.04,
                                          hr=120.0, hr_ok=True, act_lvl="light", state="working")),
        ("warning (example)", HealthState(t=0.0, risk="warning", psi=5.5, core=38.6, core_var=0.04,
                                          hr=150.0, hr_ok=True, act_lvl="moderate",
                                          state="working")),
        ("fallen (example)", HealthState(t=0.0, risk="warning", psi=4.0, core=38.2, core_var=0.04,
                                         hr=120.0, hr_ok=True, state="working", fall=True)),
        ("band removed (example)", HealthState(t=0.0, risk="unknown", state="removed")),
        ("no data (example)", HealthState(t=0.0, risk="unknown", stale_s=1.0e9)),
    ]
    env_vectors = [_envelope_vector(n, h) for n, h in states]
    sp_vectors = []
    machines = [("lane tractor", SC.lane_tractor()), ("loader tractor (pendulum)",
                                                      SC.pendulum_tractor()),
                ("cooling robot", SC.cooling_robot_approach()[0].vehicles[0])]
    for mname, vs in machines:
        for tech in ("uwb_twr", "wifi_ftm", "ble_rssi"):
            c = SafetyController(vs, P, tech=tech)
            for hname, h in states[:3]:
                env = envelope(h)
                for v in sorted({0.0, float(vs.v_slow), float(vs.v_cruise)}):
                    sp, parts = c.protective_distance(v, env)
                    sp_vectors.append(dict(
                        machine=mname, vehicle_id=vs.id, tech=tech, health=hname, v=_r(v, 4),
                        S_p=_r(sp, 6), parts={k: _safe_value(_r(x, 6) if isinstance(x, float)
                                                              else x) for k, x in parts.items()},
                        machine_facts=dict(a=_r(c.a, 6), a_eff=_r(c.a_eff, 6), T_r=_r(c.T_r, 6),
                                           C_static=_r(c.C_static, 6),
                                           body_reach=_r(c.body_reach, 6),
                                           swing=_r(c.swing, 6))))
    return dict(
        schema=SCHEMA_VERSION, disclaimer=DISCLAIMER,
        note=("Every tagged proxsim constant (proxsim/params*.py) and test vectors computed by "
              "proxsim itself. A JS port must reproduce the vectors; it must not retype numbers."),
        constants=constants, info=info, health=_safe_value(dict(HT)),
        radio={t: _safe_value(PR.tech_params(t)) for t in ("uwb_twr", "wifi_ftm", "ble_rssi")},
        world=_safe_value(PR.group("world")), vehicle_classes=_safe_value(P.VEHICLE_CLASSES),
        envelope_vectors=env_vectors, sp_vectors=sp_vectors,
    )


def write_params(out: Path) -> Path:
    body = json.dumps(build_params(), separators=(",", ":"), allow_nan=False,
                      ensure_ascii=True).replace("</", "<\\/")
    p = out / "params.js"
    p.write_text("// proxsim constants + test vectors (generated by proxsim.export3d). "
                 "Simulation only. Not safety-certified.\n"
                 f"window.PX_PARAMS={body};\n", encoding="utf-8", newline="\n")
    return p


# ---------------------------------------------------------------- writing
def strip_private(o: Any) -> Any:
    """Drop dict keys that start with '_' (exact values kept only for the summary check)."""
    if isinstance(o, dict):
        return {k: strip_private(v) for k, v in o.items() if not str(k).startswith("_")}
    if isinstance(o, list):
        return [strip_private(v) for v in o]
    return o


def to_js(key: str, obj: dict) -> str:
    body = json.dumps(strip_private(obj), separators=(",", ":"), allow_nan=False,
                      ensure_ascii=True)
    body = body.replace("</", "<\\/")
    return ("window.PX_DATA=window.PX_DATA||{};\n"
            f"window.PX_DATA[{json.dumps(key)}]={body};\n")


def write_key(out: Path, key: str, obj: dict) -> Path:
    p = out / f"{key}.js"
    p.write_text(to_js(key, obj), encoding="utf-8", newline="\n")
    return p


def read_index(out: Path) -> list:
    p = out / "index.js"
    if not p.exists():
        return []
    for line in p.read_text(encoding="utf-8").splitlines():
        if line.startswith("window.PX_INDEX="):
            return json.loads(line[len("window.PX_INDEX="):].rstrip(";"))
    return []


def write_index(out: Path, entries: list, summary: dict) -> Path:
    idx = json.dumps(entries, separators=(",", ":"), allow_nan=False, ensure_ascii=True)
    summ = json.dumps(_jsonable(summary), separators=(",", ":"), allow_nan=False,
                      ensure_ascii=True).replace("</", "<\\/")
    p = out / "index.js"
    p.write_text("// proxsim export for proximity-3d (generated by proxsim.export3d). "
                 "Simulation only. Not safety-certified.\n"
                 f"window.PX_INDEX={idx};\nwindow.PX_SUMMARY={summ};\n",
                 encoding="utf-8", newline="\n")
    return p


def node_check(paths: list) -> Optional[str]:
    """Load every file in node (vm context with a `window`): None if OK, else the error text."""
    node = shutil.which("node")
    if node is None:
        return "node not found"
    script = ("const fs=require('fs'),vm=require('vm');const ctx={window:{}};vm.createContext(ctx);"
              "for(const f of process.argv.slice(1)){vm.runInContext(fs.readFileSync(f,'utf8'),ctx,"
              "{filename:f});}const d=ctx.window.PX_DATA||{};"
              "console.log(JSON.stringify({keys:Object.keys(d).length,"
              "index:(ctx.window.PX_INDEX||[]).length,"
              "rows:((ctx.window.PX_SUMMARY||{}).rows||[]).length}));")
    res = subprocess.run([node, "-e", script, *[str(p) for p in paths]], capture_output=True,
                         text=True, timeout=300)
    if res.returncode != 0:
        return res.stderr.strip()[-800:]
    return None if res.stdout.strip() else "no output"


# ---------------------------------------------------------------- verification vs summary.md
CHECK_COLS = ["collisions", "min_clearance", "first_stop", "stops", "nuisance", "pct_stopped",
              "unneeded", "baseline"]


def check_against_summary(key: str, d: dict, summary: dict) -> list:
    """[(what, ours, summary, ok)]: every number column of the matching summary row, plus the
    S_p at cruise and the first action written in its notes."""
    m = d["metrics"]
    label = m["summary_label"]
    row = next((r for r in summary["rows"] if r["scenario"] == label), None)
    if row is None:
        return [("row", label, "missing", False)]
    exp = m["expected_row"]
    out = []
    cols = ["baseline"] if not d["meta"]["safety"] else CHECK_COLS
    for c in cols:
        out.append((c, exp[c], row[c], exp[c] == row[c]))
    notes = row.get("notes", "")
    sp = d["meta"]["vehicles"][0]["sp_cruise"].get("_exact", {}) if d["meta"]["vehicles"] else {}
    pats = [(r"healthy S_p at cruise ([\d.]+) m", "S_p", 1),
            (r"S_p at cruise ([\d.]+) m vs healthy", "S_p", 1),
            (r"vs healthy ([\d.]+) m", "S_p_healthy", 1),
            (r"S_p ([\d.]+) m \(healthy", "S_p", 1),
            (r"\(healthy ([\d.]+) m, k = ([\d.]+)", "S_p_healthy", 1),
            (r"\(healthy [\d.]+ m, k = ([\d.]+)", "k", 2),
            (r"\(k = ([\d.]+) for this tractor", "k", 2),
            (r"S_p ratio k = ([\d.]+)", "k", 2),
            (r"badge k_total ([\d.]+)", "k_total_badge", 2),
            (r"\(badge ([\d.]+)\)", "k_total_badge", 2)]
    if d["meta"]["safety"]:
        for pat, field_, nd in pats:
            mm = re.search(pat, notes)
            if mm and sp.get(field_) is not None:
                ours = f"{sp[field_]:.{nd}f}"
                out.append((f"{field_} at cruise", ours, mm.group(1), ours == mm.group(1)))
        sm = d["meta"].get("scenario_meta", {})
        mm = re.search(r"(?:at r=|steps out at )([\d.]+) m", notes)
        if mm and sm.get("r_appear") is not None:
            ours = f"{sm['r_appear']:.1f}"
            out.append(("r_appear", ours, mm.group(1), ours == mm.group(1)))
        fa = _first_action(d)
        mm = re.search(r"first (?:action )?(SLOW|STOP) (?:at )?t=([\d.]+) s", notes)
        if mm:
            ours = f"{fa[2]} {fa[0]:.2f}" if fa else "none"
            theirs = f"{mm.group(1)} {mm.group(2)}"
            out.append(("first action", ours, theirs, ours == theirs))
    return out


# ---------------------------------------------------------------- main
def all_keys(plan: Optional[dict] = None) -> list:
    keys = [s["key"] for s in RUN_KEYS]
    if plan is not None:
        keys += [s["key"] for s in plan["samples"]]
    else:
        keys += ["jos3_min1", "jos3_min139", "jos3_min166"]
    return keys + [CURVE_KEY]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--all", action="store_true", help="export every key")
    ap.add_argument("--only", default="", help="key(s), comma separated")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--seed", type=int, default=SEED)
    ap.add_argument("--list", action="store_true", help="print the keys and exit")
    ap.add_argument("--no-check", action="store_true", help="skip the summary.md / node checks")
    ap.add_argument("--params", action="store_true",
                    help="also rewrite params.js (always done with --all)")
    args = ap.parse_args(argv)
    if args.list:
        print("\n".join(all_keys()))
        return 0
    want = set(n.strip() for n in args.only.split(",") if n.strip())
    if not args.all and not want:
        ap.error("give --all or --only KEY[,KEY]")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    if not SUMMARY_MD.exists():                       # numbers on screen come from it
        print("[export3d] out/summary.md missing: running run_scenarios.py first", file=sys.stderr)
        _rs().main([])
    summary = parse_summary(SUMMARY_MD)

    plan = None
    need_jos3 = args.all or any(k.startswith("jos3") for k in want)
    if need_jos3:
        plan = jos3_plan(args.seed)
    keys = all_keys(plan)
    if not args.all:
        bad = sorted(want - set(keys))
        if bad:
            ap.error(f"unknown key(s) {bad}; known: {keys}")

    results: dict = {}
    written: list = []
    for spec in RUN_KEYS:
        if not (args.all or spec["key"] in want):
            continue
        d, _row = export_run_key(spec, args.seed)
        d["meta"]["note"] = caption(spec["key"], d)
        written.append(write_key(out, spec["key"], d))
        results[spec["key"]] = d
        print(f"[export3d] {spec['key']}: {written[-1].stat().st_size / 1024:.0f} KB",
              file=sys.stderr, flush=True)
    if plan is not None:
        for key, d, _row in export_jos3_keys(plan, args.seed):
            if not (args.all or key in want):
                continue
            d["meta"]["note"] = caption(key, d)
            written.append(write_key(out, key, d))
            results[key] = d
            print(f"[export3d] {key}: {written[-1].stat().st_size / 1024:.0f} KB",
                  file=sys.stderr, flush=True)
        if args.all or CURVE_KEY in want:
            c = build_jos3_curve(plan)
            c["meta"]["note"] = (f"S_p over the {c['meta']['n_minutes']} min JOS-3 shift: "
                                 f"{c['meta']['S_p_min']:.1f}-{c['meta']['S_p_max']:.1f} m "
                                 f"(healthy {c['meta']['S_p_healthy']:.1f} m)")
            written.append(write_key(out, CURVE_KEY, c))
            results[CURVE_KEY] = c

    # index: keep entries of keys not re-exported now (a partial run merges)
    order = {k: n for n, k in enumerate(keys)}
    no_index = {s["key"] for s in RUN_KEYS if s.get("index") is False}
    entries = {e["key"]: e for e in read_index(out)
               if (out / f"{e['key']}.js").exists() and e["key"] not in no_index}
    for key, d in results.items():
        if key in no_index:
            continue
        mt = d["meta"]
        entries[key] = dict(key=key, title=mt["title"], group=mt["group"],
                            duration=mt["duration"], note=mt.get("note", ""),
                            kind=mt.get("kind", "run"))
    idx = sorted(entries.values(), key=lambda e: order.get(e["key"], len(order)))
    written.append(write_index(out, idx, summary))
    if args.all or args.params or not (out / "params.js").exists():
        written.append(write_params(out))

    total = sum(p.stat().st_size for p in out.glob("*.js"))
    print(f"[export3d] wrote {len(written)} files to {out}, data total {total / 1e6:.2f} MB",
          file=sys.stderr)
    status = 0
    if total > MAX_TOTAL_BYTES:
        print(f"[export3d] WARNING: total {total} bytes > {MAX_TOTAL_BYTES}", file=sys.stderr)
        status = 1
    if not args.no_check:
        bad = 0
        print("| key | duration s | first STOP s | S_p at cruise m | min clearance m | "
              "summary check |")
        print("|---|---|---|---|---|---|")
        for key, d in results.items():
            if d["meta"].get("kind") == "curve":
                print(f"| {key} | {d['meta']['duration']} | - | {d['meta']['S_p_min']}-"
                      f"{d['meta']['S_p_max']} | - | curve |")
                continue
            chk = check_against_summary(key, d, summary)
            spec_ = next((s for s in RUN_KEYS if s["key"] == key), {})
            if spec_.get("summary_optional") and chk == [("row", d["metrics"]["summary_label"],
                                                          "missing", False)]:
                chk = [("row", "not in summary.md (optional)", "-", True)]
            fails = [c for c in chk if not c[3]]
            bad += len(fails)
            m = d["metrics"]
            sp = d["meta"]["vehicles"][0]["sp_cruise"]["S_p"]
            verdict = f"{len(chk) - len(fails)}/{len(chk)} equal" + (
                "" if not fails else " FAIL " + "; ".join(f"{c[0]}: {c[1]} vs {c[2]}"
                                                         for c in fails))
            print(f"| {key} | {d['meta']['duration']} | {m['first_stop']} | {sp} | "
                  f"{m['min_clearance']} | {verdict} |")
        err = node_check(sorted(out.glob("*.js")))
        print(f"[export3d] node parse: {'OK' if err is None else err}", file=sys.stderr)
        if bad or err is not None:
            status = 1
    return status


if __name__ == "__main__":
    raise SystemExit(main())
