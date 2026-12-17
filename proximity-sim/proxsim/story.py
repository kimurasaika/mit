"""SafeFlow story film runs (proximity-3d ?present=story): one labourer's shift on the construction site.

    python -B -m proxsim.story --check  [--only r2,r3n,r3,r4,map16,shifts]   # lean runs + acceptance
    python -B -m proxsim.story --export [--only ...] [--out ../proximity-3d/data/story]

Runs (BUILD-SPEC sections 2-3; everything below is proxsim, nothing is drawn by hand):
    r2      construction_site_noshield  R1 (construction_site, seed 0, 16 armbands) with safety=False:
                                        the crane reaches arm-09 on the zebra (metrics.contact)
    r3n     story_noband                story crew, safety=False: the hero walks his loop in the heat
                                        and collapses (scripted at fall_at); nobody is told
    r3      story_rest                  same shift, safety=True: at DANGER + 1 s he walks to the shade
                                        under the rebar-shed roof (walkgrid path) and rests; no fall
    r4      story_fall                  same shift, safety=True: OK presses on WARNING / DANGER, the
                                        fall, the band's fall flow (15 s check + 30 s countdown, firmware
                                        field timers), the backhoe STOP + latch (proxsim safety), HELP to
                                        the 2 nearest co-workers by walking distance, who hurry over
    map16   story_map16                 16 armbands wander (seeded routes) for 300 s: the UWB site map
                                        grows (meta.sitemap.by_crew for 4 / 8 / 16 armbands)
    shifts  story_shifts                zone x hour totals of 5 simulated shifts (story_shifts.py), k = 5

The hero's name lives in HERO only (exported as meta.story.hero; the 3D app reads it from there).
Heat: the JOS-3 armband fixture (tests/fixtures/jos3_full_shift_1min.jsonl, arm-02) replayed as a
time-lapse, shift minute = 2 x sim second (one step per 0.5 s); minutes 101-110 (band off in the
fixture) are held at minute 100 and minutes past the fixture's last (239) at 239. The fall itself is
scripted (fall_at); its direction is the walking heading. HELP routing to co-workers is simulated
here (nearest by walking distance on the 0.5 m site grid, proxsim/walkgrid.py, from true positions):
it is not built in the hub. Simulation only. Not safety-certified. No medical claim.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime as _dt
import functools
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

from . import export3d as X
from . import site_construction as SCN
from .jos3_bridge import Jos3JsonlHealth, ScriptedHealth
from .metrics import CMD_CODE
from .params import P
from .scenarios import DEFAULT_JOS3
from .sim import run
from .types import AnchorSpec, HealthState, Scenario, WorkerSpec
from .walkgrid import default_grid, path_length
from .world import World

# ---------------------------------------------------------------- the hero (ONE place)
HERO = dict(id="arm-10", name="Min", role="Labourer", origin="Myanmar migrant worker")

# ---------------------------------------------------------------- paths, files, budgets
ROOT = X.ROOT                                         # proximity-sim/
P3D_DATA = X.DEFAULT_OUT                              # proximity-3d/data (protected, never written)
DEFAULT_STORY_OUT = P3D_DATA / "story"
FILES = dict(r2="construction_site_noshield", r3n="story_noband", r3="story_rest",
             r4="story_fall", map16="story_map16", shifts="story_shifts")
MANIFEST = "story_manifest"
MB = 1024 * 1024
BUDGET = {"construction_site_noshield": 2.0 * MB, "story_noband": 1.5 * MB,
          "story_rest": 1.5 * MB, "story_fall": 1.5 * MB, "story_map16": 3.0 * MB,
          "story_shifts": 60 * 1024, MANIFEST: 5 * 1024}
TOTAL_BUDGET = 9.0 * MB

# ---------------------------------------------------------------- story constants (script choices)
SEED = 0
STORY_CREW = ["arm-10", "arm-11", "arm-16", "arm-01", "arm-02", "arm-05", "arm-06", "arm-12"]
FALL_AT = 69.5                # s: scripted collapse = t_peak (first scripted minute at PSI 10)
FALL_FRAC = (52.7 - 44.0) / (61.0 - 44.0)   # collapse point: this fraction of the outbound leg
                              # (x 52.7 by the pit's south fence at drop_x 61; a shorter loop moves
                              # it west, away from the backhoe: the drop_x knob)
PICK = (44.0, 3.0)            # hero's loop: pick point (laydown) ...
DROP_Y = 1.5                  # ... drop point (drop_x, DROP_Y) by the pit
LOOP_DWELL = 4.0              # s at each end of the hero's loop
DROP_X_KNOB = (61.0, 59.0, 57.0, 55.0)   # far end of the loop: first that passes A4
REST_XY = (42.0, 32.0)        # shade point under the rebar-shed roof
REST_ZONE = "rebar_yard"
GO_AFTER_DANGER = 1.0         # s: R3 rest starts at t_danger + 1 (he feels the 3 long buzzes)
OK_AFTER = 1.0                # s: R4 OK press 1 s after the WARNING / DANGER alert
FALL_CHECK_S = 15.0           # firmware field timers (fall_flow.h FALL_FLOW_CHECK_MS)
FALL_COUNTDOWN_S = 30.0       # (FALL_FLOW_COUNTDOWN_MS)
FW_TIMER_SRC = "ARM/firmware/lib/core/fall_flow.h:84-89"
DETECT_SRC = "PXS/proxsim/params.py:308 [est]"
SHIFT_START_MIN = 480         # 08:00
MIN_PER_S = 2.0               # time-lapse: 1 sim s = 2 shift minutes (heat only)
JOS3_LAST_MIN = 239           # last minute of the fixture
JOS3_OFF = (101, 110)         # band removed in the fixture -> held at minute 100
D_MIN = 140.0                 # s, shortest story run
D_TAIL = 8.0                  # s after the last helper arrives
HELPER_N = 2
HURRY_SPEED = SCN.HURRY_SPEED  # 1.6 m/s (site_construction.py:57)
HELPER_SIDE = 0.9             # m beside the body midpoint, perpendicular to the fall direction
HELPER_Y = (0.5, 3.5)         # stop points stay between the hoarding and the pit fence
LOOP_END_DWELL = 8.0          # s, dwell at a route end that R1 holds "to the end"
HORIZON = 400.0               # s, loops are scripted this far, then cut at the run's duration
SCRIPT_EPS = 1e-6             # s, health steps act at the tick of their nominal time
# export3d.build_run options of the story runs; thin_far / thin_links are R1's display levers (rows
# the 3D app never draws), needed for the 1.5 MB budget of story_fall
STORY_OPTIONS = dict(frame_stride=2, round_reasons=1, max_reasons=3, drop_private=True,
                     stable_node_order=True, thin_far=1.0, thin_links=33.0)
R1_SPEC = next(s for s in X.RUN_KEYS if s["key"] == "construction_site")
R1_OPTIONS = {k: v for k, v in R1_SPEC["options"].items() if k != "crew_sweep"}
BAND_EVENT_COLS = ["t", "j", "kind", "a", "b"]
BAND_KINDS = ("heat_warning", "heat_danger", "ok_press", "rest_go", "rest_start", "fall_detect",
              "ok_prompt", "help_sent", "help_buzz", "helper_arrive")


def _r(x, nd: int = 2):
    return X._r(x, nd)


# ---------------------------------------------------------------- JOS-3 time-lapse
@functools.lru_cache(maxsize=None)
def jos3_rows() -> tuple:
    """HealthState per fixture minute 0..239 (index = minute): the fixture's own fall flags are
    dropped (the story's fall is scripted) and minutes 101-110 (band off) hold minute 100."""
    src = Jos3JsonlHealth(DEFAULT_JOS3)
    dev = src.devs[0]
    out = []
    for m in range(JOS3_LAST_MIN + 1):
        mm = JOS3_OFF[0] - 1 if JOS3_OFF[0] <= m <= JOS3_OFF[1] else m
        h = src.get(mm * 60.0, dev)
        out.append(dataclasses.replace(h, t=0.0, fall=False))
    return tuple(out)


def minute_of(t: float) -> int:
    """Shift minute of sim time t (minute = 2 t, one step per 0.5 s), clamped to the fixture."""
    return max(0, min(JOS3_LAST_MIN, int(math.floor(MIN_PER_S * float(t) + 1e-9))))


def row_at(t: float) -> HealthState:
    return jos3_rows()[minute_of(t)]


@functools.lru_cache(maxsize=None)
def heat_times() -> dict:
    """t_warning / t_danger: first scripted step with that risk; t_peak: first step at the PSI max."""
    rows = jos3_rows()
    sev = {"warning": 1, "danger": 2}
    tw = next(m for m, h in enumerate(rows) if sev.get(h.risk, 0) >= 1) / MIN_PER_S
    td = next(m for m, h in enumerate(rows) if sev.get(h.risk, 0) >= 2) / MIN_PER_S
    pmax = max(h.psi for h in rows if h.psi is not None)
    tp = next(m for m, h in enumerate(rows) if h.psi is not None and h.psi >= pmax) / MIN_PER_S
    return dict(t_warning=tw, t_danger=td, t_peak=tp)


# ---------------------------------------------------------------- path helpers
def pos_at(path: Sequence, t: float) -> tuple:
    """(x, y) of a (t, x, y) waypoint path at time t (held before the first / after the last)."""
    if t <= path[0][0]:
        return float(path[0][1]), float(path[0][2])
    for (ta, xa, ya), (tb, xb, yb) in zip(path, path[1:]):
        if ta <= t <= tb:
            f = 0.0 if tb <= ta else (t - ta) / (tb - ta)
            return xa + f * (xb - xa), ya + f * (yb - ya)
    return float(path[-1][1]), float(path[-1][2])


def cut_path(path: Sequence, t_end: float) -> list:
    """Waypoints up to t_end, ending exactly at t_end (interpolated)."""
    out = [tuple(map(float, p)) for p in path if p[0] < t_end - 1e-9]
    if not out:
        x, y = pos_at(path, t_end)
        return [(0.0, x, y)] if t_end <= 0 else [(0.0, *pos_at(path, 0.0)), (float(t_end), x, y)]
    x, y = pos_at(path, t_end)
    out.append((float(t_end), x, y))
    return out


def timed(pts: Sequence, t0: float, speed: float) -> list:
    """(x, y) polyline walked from t0 at `speed` -> (t, x, y) waypoints (first point at t0)."""
    out = [(float(t0), float(pts[0][0]), float(pts[0][1]))]
    t = float(t0)
    for a, b in zip(pts, pts[1:]):
        t += math.hypot(b[0] - a[0], b[1] - a[1]) / speed
        out.append((t, float(b[0]), float(b[1])))
    return out


def loop_route(stops: Sequence, speed: float, horizon: float = HORIZON,
               end_dwell: float = LOOP_END_DWELL) -> list:
    """R1 stops [(x, y, dwell)] walked ping-pong (s0 .. sn .. s0 ..) at `speed` until horizon.
    The first dwell is at t = 0 (as site_construction._walk); a dwell None (R1: 'to the end')
    becomes end_dwell."""
    n = len(stops)
    order = list(range(n)) + list(range(n - 2, 0, -1)) if n > 1 else [0]
    pts = []
    t = 0.0
    k = 0
    prev = None
    while True:
        i = order[k % len(order)]
        x, y, d = stops[i]
        d = end_dwell if d is None else float(d)
        if prev is not None:
            t += math.hypot(x - prev[0], y - prev[1]) / speed
        pts.append((t, float(x), float(y)))
        if d > 0:
            t += d
            pts.append((t, float(x), float(y)))
        prev = (x, y)
        k += 1
        if t > horizon:
            break
    return cut_path(pts, horizon)


def hero_loop(drop_x: float, horizon: float = HORIZON) -> tuple:
    """The hero's loop pick (44, 3) <-> drop (drop_x, 1.5), dwell LOOP_DWELL at each end, at
    WALK_SPEED, phased so the OUTBOUND leg is FALL_FRAC of the way along at FALL_AT.
    -> (waypoints from t = 0, t_depart of the fatal leg, fall heading)."""
    v = float(P.WALK_SPEED)
    px, py = PICK
    leg = math.hypot(drop_x - px, DROP_Y - py)
    s_fall = FALL_FRAC * leg
    t_dep = FALL_AT - s_fall / v
    period = 2.0 * leg / v + 2.0 * LOOP_DWELL
    t = t_dep - math.ceil((t_dep + 1e-9) / period) * period    # a departure at or before 0
    pts = []
    while t <= horizon + period:
        pts.append((t, px, py))
        pts.append((t + leg / v, drop_x, DROP_Y))
        pts.append((t + leg / v + LOOP_DWELL, drop_x, DROP_Y))
        pts.append((t + 2 * leg / v + LOOP_DWELL, px, py))
        pts.append((t + 2 * leg / v + 2 * LOOP_DWELL, px, py))
        t += period
    full = [(0.0, *pos_at(pts, 0.0))] + [p for p in pts if 0.0 < p[0]]
    return cut_path(full, horizon), t_dep, math.atan2(DROP_Y - py, drop_x - px)


def _tag_side(wid: str) -> str:
    return ("left", "right")[list(SCN.CREW).index(wid) % 2]


def crew_loops(horizon: float = HORIZON) -> dict:
    """{id: waypoints}: every story worker except the hero loops their R1 route ping-pong."""
    out = {}
    for wid in STORY_CREW:
        if wid == HERO["id"]:
            continue
        _role, _look, _crew, speed, stops = SCN.CREW[wid]
        out[wid] = loop_route(stops, speed or P.WALK_SPEED, horizon)
    return out


def worker_spec(wid: str, path: list, **kw) -> WorkerSpec:
    role, look = SCN.CREW[wid][0], SCN.CREW[wid][1]
    return WorkerSpec(wid, [tuple(map(float, p)) for p in path], tag_side=_tag_side(wid),
                      role=role, look=look, **kw)


def story_backhoe():
    """R1 backhoe that digs at the pit's east edge for the whole run (no crane in the story)."""
    v = SCN.backhoe()
    return dataclasses.replace(v, stops=[(0.0, 1.0e4, "dig", None)])


def story_meta_base(run_id: str) -> dict:
    return dict(
        label=f"story {run_id}", theme="construction", site=SCN.SITE, obstacles=[],
        crews={w: SCN.CREW[w][2] for w in STORY_CREW},
        overrides={"uwb_twr.anchor_rate_hz": 2.0, "map.wk_check_hz": 1.0},
        crowd_anchors=True, crew=len(STORY_CREW), story_run=run_id)


def story_anchors() -> list:
    return [AnchorSpec(a, x, y, known=k) for a, x, y, k in SCN.ANCHORS]


# ---------------------------------------------------------------- the plan (all scripted, no sim)
def dry_fall(workers: list, seed: int = SEED) -> dict:
    """Construct World with the run's seed stream and step it (workers only move by script):
    the hero's position when the fall starts, the drawn fall distance and the lying point."""
    scen = Scenario("story_dry", FALL_AT + 2.0, workers, [story_backhoe()], story_anchors(),
                    map_mode=None, field_size=(120.0, 72.0), meta=story_meta_base("dry"))
    ss = np.random.SeedSequence(int(seed))
    rng_world, _rng_radio = (np.random.default_rng(s) for s in ss.spawn(2))
    world = World(scen, rng_world, dict(scen.meta["overrides"]))
    wk = world.workers[HERO["id"]]
    t_end = FALL_AT + float(world.P["fall_duration"]) + 0.5
    while world.t < t_end:
        world.step(scen.dt, {})
    return dict(fall_xy=(float(wk.fall_x0), float(wk.fall_y0)), lying_xy=(float(wk.x), float(wk.y)),
                fall_dist=float(wk.fall_dist), tag_down=bool(wk.fall_tag_down))


def rank_by_walk(g, positions: dict, target: Sequence[float]) -> list:
    """[(walk_m, id, xy)] sorted by walking distance on the walk grid g (ties by id), not by the
    straight line: a co-worker across the pit or a fence is farther than he looks."""
    cand = [(g.dist(p, target), w, p) for w, p in positions.items()]
    cand.sort(key=lambda c: (c[0], c[1]))
    return cand


def make_plan(drop_x: float, seed: int = SEED) -> dict:
    """Everything the three story runs share, computed before any run: loops, fall geometry,
    helpers (choice, stop points, paths, ETAs), the rest walk and the shared duration D."""
    g = default_grid()
    ht = heat_times()
    tw, td = ht["t_warning"], ht["t_danger"]
    hid = HERO["id"]
    hloop, t_dep, fall_dir = hero_loop(drop_x)
    loops = crew_loops()
    fall_event_t = FALL_AT + float(P.FALL_DETECT_DELAY)
    ok_prompt_t = fall_event_t + FALL_CHECK_S
    help_t = fall_event_t + FALL_CHECK_S + FALL_COUNTDOWN_S
    # fall geometry from the seed stream (same worker list / order as the runs)
    wks = [worker_spec(hid, cut_path(hloop, FALL_AT), fall_at=FALL_AT, fall_dir=fall_dir)]
    wks += [worker_spec(w, loops[w]) for w in STORY_CREW if w != hid]
    fg = dry_fall(wks, seed)
    fx, fy = fg["fall_xy"]
    lx, ly = fg["lying_xy"]
    height = wks[0].height
    u = (math.cos(fall_dir), math.sin(fall_dir))
    nrm = (-u[1], u[0])
    # the 3D body keeps the feet where he stood and lies along fall_dir: midpoint = feet + h/2
    mid = (fx + u[0] * height / 2.0, fy + u[1] * height / 2.0)
    clampy = lambda y: min(max(y, HELPER_Y[0]), HELPER_Y[1])  # noqa: E731
    sides = [(mid[0] + s * HELPER_SIDE * nrm[0], clampy(mid[1] + s * HELPER_SIDE * nrm[1]))
             for s in (1.0, -1.0)]
    sides = [g.nearest_free(p) for p in sides]
    # helpers: the 2 smallest walking distances from their scripted positions at help_t
    cand = rank_by_walk(g, {w: pos_at(loops[w], help_t) for w in STORY_CREW if w != hid}, (lx, ly))
    chosen = cand[:HELPER_N]
    dside = {w: [g.dist(p, s) for s in sides] for _d, w, p in chosen}
    first = min(chosen, key=lambda c: (min(dside[c[1]]), c[1]))
    k_first = int(np.argmin(dside[first[1]]))
    side_of = {first[1]: k_first}
    for _d, w, _p in chosen:
        if w != first[1]:
            side_of[w] = 1 - k_first
    helpers = []
    for d_lie, w, p in chosen:
        stop = sides[side_of[w]]
        gp = g.path(p, stop)
        walk = path_length(gp)
        helpers.append(dict(id=w, p_start=p, stop_xy=stop, gpath=gp, walk_m=walk,
                            straight_m=math.hypot(stop[0] - p[0], stop[1] - p[1]),
                            d_lying=d_lie, t_start=help_t, t_arrive=help_t + walk / HURRY_SPEED))
    helpers.sort(key=lambda h: h["t_arrive"])
    D = max(D_MIN, max(h["t_arrive"] for h in helpers) + D_TAIL)
    # rest walk (R3)
    t_go = td + GO_AFTER_DANGER
    p_go = pos_at(hloop, t_go)
    rp = g.path(p_go, REST_XY)
    rest = dict(t_go=t_go, p_go=p_go, gpath=rp, walk_m=path_length(rp),
                t_arrive=t_go + path_length(rp) / float(P.WALK_SPEED), xy=REST_XY, zone=REST_ZONE)
    return dict(drop_x=float(drop_x), seed=int(seed), D=D, hero_loop=hloop, t_dep=t_dep,
                fall_dir=fall_dir, loops=loops, fall=fg, body_mid=mid, sides=sides,
                fall_event_t=fall_event_t, ok_prompt_t=ok_prompt_t, help_t=help_t,
                helpers=helpers, candidates=[(c[1], c[0]) for c in cand], rest=rest,
                t_warning=tw, t_danger=td, t_peak=ht["t_peak"], ok_press=[tw + OK_AFTER, td + OK_AFTER])


def hero_script(plan: dict, run_id: str) -> list:
    """[(t, HealthState)] of the hero: the JOS-3 time-lapse; R4 adds fall=True from fall_event_t;
    R3 holds the DANGER row with state 'resting' from the rest arrival."""
    D = plan["D"]
    out = []
    n = int(math.floor(MIN_PER_S * D + 1e-9))
    for m in range(n + 1):
        t = m / MIN_PER_S
        h = row_at(t)
        if run_id == "r3" and t >= plan["rest"]["t_arrive"]:
            break
        if run_id == "r4" and t >= plan["fall_event_t"] - 1e-9:
            h = dataclasses.replace(h, fall=True)
        out.append((t, h))
    if run_id == "r3":
        held = dataclasses.replace(row_at(plan["t_danger"]), state="resting")
        out.append((plan["rest"]["t_arrive"], held))
    if run_id == "r4" and not any(abs(t - plan["fall_event_t"]) < 1e-9 for t, _ in out):
        out.append((plan["fall_event_t"], dataclasses.replace(row_at(plan["fall_event_t"]),
                                                              fall=True)))
        out.sort(key=lambda r: r[0])
    # a step scripted at t acts from the tick at t even when the accumulated tick time is a hair
    # below t (0.05 s ticks summed in floating point)
    return [(t if t <= 0.0 else t - SCRIPT_EPS, h) for t, h in out]


def story_health(plan: dict, run_id: str) -> ScriptedHealth:
    script = {HERO["id"]: hero_script(plan, run_id)}
    for w in STORY_CREW:
        if w != HERO["id"]:
            script[w] = [(0.0, SCN.healthy())]
    return ScriptedHealth(script)


def story_workers(plan: dict, run_id: str) -> list:
    D, hid = plan["D"], HERO["id"]
    if run_id == "r3":
        rest = plan["rest"]
        hp = cut_path(plan["hero_loop"], rest["t_go"])[:-1] + timed(rest["gpath"], rest["t_go"],
                                                                     float(P.WALK_SPEED))
        if hp[-1][0] < D:
            hp.append((D, hp[-1][1], hp[-1][2]))
        out = [worker_spec(hid, hp)]
    else:
        out = [worker_spec(hid, cut_path(plan["hero_loop"], FALL_AT), fall_at=FALL_AT,
                           fall_dir=plan["fall_dir"])]
    hmap = {h["id"]: h for h in plan["helpers"]} if run_id == "r4" else {}
    for w in STORY_CREW:
        if w == hid:
            continue
        lp = plan["loops"][w]
        if w in hmap:
            h = hmap[w]
            wp = cut_path(lp, h["t_start"])[:-1] + timed(h["gpath"], h["t_start"], HURRY_SPEED)
            if wp[-1][0] < D:
                wp.append((D, wp[-1][1], wp[-1][2]))
        else:
            wp = cut_path(lp, D)
        out.append(worker_spec(w, wp))
    return out


RUN_TITLES = {
    "r3n": "Story: {name} without an armband: collapse, nobody is told",
    "r3": "Story: {name} with SafeFlow: DANGER, he rests in the shade",
    "r4": "Story: {name} with SafeFlow: fall, machine stop and hold, HELP to the 2 nearest",
}
RUN_NAME = dict(r3n="noband", r3="rest", r4="fall")


def story_scenario(plan: dict, run_id: str) -> tuple:
    """-> (Scenario, HealthSource, safety) of r3n / r3 / r4."""
    safety = run_id != "r3n"
    meta = story_meta_base(run_id)
    meta["label"] = RUN_TITLES[run_id].format(name=HERO["name"])
    scen = Scenario(FILES[run_id], float(plan["D"]), story_workers(plan, run_id), [story_backhoe()],
                    story_anchors(), tech="uwb_twr", map_mode=None, field_size=(120.0, 72.0),
                    note=meta["label"] + " (simulation; the fall is scripted at fall_at)",
                    meta=meta)
    return scen, story_health(plan, run_id), safety


def run_story(plan: dict, run_id: str, capture: bool = False) -> tuple:
    """Run r3n / r3 / r4 -> (Log, Capture or None, recorded health)."""
    scen, src, safety = story_scenario(plan, run_id)
    rec = X._RecHealth(src)
    if capture:
        log, cap = X.capture_run(scen, seed=plan["seed"], safety=safety, health=rec,
                                 label=scen.meta["label"])
        cap.health = rec
        return log, cap, rec
    log = run(scen, seed=plan["seed"], safety=safety, health=rec, lean=True,
              label=scen.meta["label"])
    return log, None, rec


# ---------------------------------------------------------------- analysis / acceptance
def _k_at(log, t: float) -> int:
    return int(np.argmin(np.abs(log.t - t)))


def first_contact(log) -> Optional[dict]:
    """First tick with a true clearance <= 0: {t, vehicle, worker, x, y} (worker position)."""
    if not log.clear.size:
        return None
    hit = np.nonzero((log.clear <= 0.0).any(axis=(1, 2)))[0]
    if not len(hit):
        return None
    k = int(hit[0])
    c = np.where(np.isfinite(log.clear[k]), log.clear[k], np.inf)
    i, j = np.unravel_index(int(np.argmin(c)), c.shape)
    return dict(t=_r(log.t[k], 2), vehicle=log.vehicle_ids[i], worker=log.worker_ids[j],
                x=_r(log.wxy[k, j, 0], 2), y=_r(log.wxy[k, j, 1], 2))


def machine_stop(log, plan: dict) -> dict:
    """R4: the backhoe's first STOP at or after fall_event_t and whether it holds to the end."""
    i = log.vehicle_ids.index("backhoe-1")
    STOP = CMD_CODE["STOP"]
    cmd = log.cmd[:, i]
    fe = plan["fall_event_t"]
    onset = [k for k in range(len(log.t)) if cmd[k] == STOP and (k == 0 or cmd[k - 1] != STOP)
             and log.t[k] >= fe - 1e-6]
    if not onset:
        return dict(id="backhoe-1", i=i, t_stop=None, latched=False)
    k = onset[0]
    held = bool(np.all(cmd[k:] == STOP))
    j = int(log.worst[k, i])
    return dict(id="backhoe-1", i=i, t_stop=_r(log.t[k], 2), r_at_stop=_r(log.r_dec[k, i], 2),
                S_p_at_stop=_r(log.S_p[k, i], 2), latched=held,
                worst=log.worker_ids[j] if j >= 0 else None, k=k)


def stops_in(log, t0: float, t1: float, vid: str = "backhoe-1") -> list:
    i = log.vehicle_ids.index(vid)
    sel = (log.t >= t0 - 1e-9) & (log.t < t1 - 1e-9) & (log.cmd[:, i] == CMD_CODE["STOP"])
    return [round(float(t), 2) for t in log.t[sel]]


def stop_onsets(log, vid: str = "backhoe-1") -> list:
    i = log.vehicle_ids.index(vid)
    c = log.cmd[:, i]
    S = CMD_CODE["STOP"]
    return [round(float(log.t[k]), 2) for k in range(len(c)) if c[k] == S and (k == 0 or c[k - 1] != S)]


def walk_problems_all(workers: list) -> list:
    return [p for w in workers for p in SCN.walk_problems(w)]


def check_story(plan: dict, logs: dict) -> dict:
    """Acceptance A1-A7 of the story runs present in logs {r3n, r3, r4}."""
    res = dict(ok=True, rows=[], numbers={})

    def add(aid, ok, txt):
        res["rows"].append((aid, bool(ok), txt))
        if not ok:
            res["ok"] = False
    hid = HERO["id"]
    fg = plan["fall"]
    for rid, log in logs.items():
        m = log.metrics()
        want = rid != "r3n"
        add("A1", (not m.collision) and log.safety == want,
            f"{FILES[rid]}: contact {bool(m.collision)}, min clearance {m.min_clearance:.2f} m, "
            f"safety {log.safety}")
        probs = walk_problems_all(log.scenario.workers)
        add("A7", not probs, f"{FILES[rid]}: walk_problems {len(probs)}" +
            (f" ({probs[:3]})" if probs else ""))
    for rid in ("r3n", "r4"):
        if rid not in logs:
            continue
        log = logs[rid]
        j = log.worker_ids.index(hid)
        k = _k_at(log, FALL_AT)
        d_fall = math.hypot(log.wxy[k, j, 0] - fg["fall_xy"][0], log.wxy[k, j, 1] - fg["fall_xy"][1])
        d_lie = math.hypot(log.wxy[-1, j, 0] - fg["lying_xy"][0], log.wxy[-1, j, 1] - fg["lying_xy"][1])
        add("A2", d_fall <= 0.05 and d_lie <= 0.01,
            f"{FILES[rid]}: at fall_at {d_fall:.3f} m from fall_xy, end {d_lie:.4f} m from lying_xy")
    if "r3n" in logs and "r4" in logs:
        a, b = logs["r3n"], logs["r4"]
        ja, jb = a.worker_ids.index(hid), b.worker_ids.index(hid)
        dd = math.hypot(*(a.wxy[-1, ja] - b.wxy[-1, jb]))
        add("A2", dd <= 0.01, f"lying point R3n vs R4: {dd:.4f} m")
    if "r4" in logs:
        log = logs["r4"]
        ms = machine_stop(log, plan)
        res["numbers"]["machine"] = ms
        fe = plan["fall_event_t"]
        j = log.worker_ids.index(hid)
        ok3 = (ms.get("t_stop") is not None and fe - 1e-6 <= ms["t_stop"] <= fe + 0.5 + 1e-6
               and ms.get("worst") == hid and ms.get("latched"))
        kf = _k_at(log, FALL_AT)
        i = ms["i"]
        r_fall = float(log.r_true[kf, i, j])
        sp = float(ms.get("S_p_at_stop") or 0.0)
        watch = max(float(P.WATCH_RADIUS), float(P.WATCH_SP_FACTOR) * sp)
        ok3 = ok3 and r_fall < watch
        add("A3", ok3, f"backhoe STOP at {ms.get('t_stop')} s (fall event {fe:.2f} s), worst "
            f"{ms.get('worst')}, r {ms.get('r_at_stop')} m, S_p {ms.get('S_p_at_stop')} m, latched "
            f"{ms.get('latched')}; hero {r_fall:.2f} m from a receiver at the fall, watch {watch:.1f} m")
        bad = stops_in(log, FALL_AT - 3.0, fe)
        add("A4", not bad, f"no STOP in [{FALL_AT - 3:.1f}, {fe:.1f}): "
            f"{'ok' if not bad else 'STOP at ' + str(bad[:5])}; all STOP onsets {stop_onsets(log)}")
        D = plan["D"]
        arr = []
        for h in plan["helpers"]:
            jh = log.worker_ids.index(h["id"])
            ka = _k_at(log, h["t_arrive"] + 0.05)
            d = math.hypot(log.wxy[ka, jh, 0] - h["stop_xy"][0], log.wxy[ka, jh, 1] - h["stop_xy"][1])
            arr.append((h["id"], round(h["t_arrive"], 2), round(d, 3)))
        ok5 = all(h["t_arrive"] < D - 4.0 for h in plan["helpers"]) and all(a_[2] < 0.1 for a_ in arr)
        first = plan["helpers"][0]
        res["numbers"]["first_helper_s"] = first["t_arrive"] - plan["help_t"]
        add("A5", ok5, f"helpers (id, t_arrive, m from stop point) {arr}, D {D:.2f}; first one "
            f"there {first['t_arrive'] - plan['help_t']:.2f} s after HELP")
    if "r3" in logs:
        rest = plan["rest"]
        z = SCN.SITE["zones"]
        zr = next(q["rect"] for q in z if q["id"] == REST_ZONE)
        inside = zr[0] <= REST_XY[0] <= zr[2] and zr[1] <= REST_XY[1] <= zr[3]
        log = logs["r3"]
        j = log.worker_ids.index(hid)
        ka = _k_at(log, rest["t_arrive"] + 0.05)
        d = math.hypot(log.wxy[ka, j, 0] - REST_XY[0], log.wxy[ka, j, 1] - REST_XY[1])
        add("A6", rest["t_arrive"] < 100.0 and inside and d < 0.1,
            f"rest: go {rest['t_go']:.2f} s, arrive {rest['t_arrive']:.2f} s, walk "
            f"{rest['walk_m']:.2f} m, point {REST_XY} under the roof {zr}: {inside}")
    return res


def check_r2(log) -> dict:
    c = first_contact(log)
    r1 = read_data_js(P3D_DATA / "construction_site.js")
    t1 = ((r1.get("metrics") or {}).get("baseline") or {}).get("t_contact") if r1 else None
    ok = (c is not None and c["vehicle"] == "crane-1" and c["worker"] == "arm-09"
          and abs(c["t"] - 14.45) < 1e-6 and (t1 is None or abs(t1 - c["t"]) < 1e-6))
    return dict(ok=ok, contact=c, r1_t_contact=t1, safety=log.safety)


# ---------------------------------------------------------------- export dicts
def band_events(plan: dict, run_id: str, log, rec) -> list:
    """[t, j, kind, a, b] onsets only (BUILD-SPEC 2.2)."""
    if run_id == "r3n":
        return []
    hid = HERO["id"]
    jh = log.worker_ids.index(hid)
    rows = []
    hw, hd = row_at(plan["t_warning"]), row_at(plan["t_danger"])
    rows.append([_r(plan["t_warning"]), jh, "heat_warning", _r(hw.core, 2), _r(hw.psi, 1)])
    rows.append([_r(plan["t_danger"]), jh, "heat_danger", _r(hd.core, 2), _r(hd.psi, 1)])
    if run_id == "r3":
        rest = plan["rest"]
        rows.append([_r(rest["t_go"]), jh, "rest_go", _r(rest["p_go"][0]), _r(rest["p_go"][1])])
        rows.append([_r(rest["t_arrive"]), jh, "rest_start", _r(REST_XY[0]), _r(REST_XY[1])])
    if run_id == "r4":
        rows.append([_r(plan["ok_press"][0]), jh, "ok_press", None, "warning"])
        rows.append([_r(plan["ok_press"][1]), jh, "ok_press", None, "danger"])
        rows.append([_r(plan["fall_event_t"]), jh, "fall_detect", _r(FALL_CHECK_S), None])
        rows.append([_r(plan["ok_prompt_t"]), jh, "ok_prompt", _r(FALL_COUNTDOWN_S), None])
        rows.append([_r(plan["help_t"]), jh, "help_sent", None, None])
        for h in plan["helpers"]:
            rows.append([_r(plan["help_t"]), log.worker_ids.index(h["id"]), "help_buzz", jh,
                         _r(h["walk_m"], 1)])
        for h in plan["helpers"]:
            rows.append([_r(h["t_arrive"]), log.worker_ids.index(h["id"]), "helper_arrive", jh,
                         _r(h["walk_m"], 1)])
    rows.sort(key=lambda r: r[0])
    assert all(r[2] in BAND_KINDS for r in rows)
    return rows


def story_meta(plan: dict, run_id: str, log) -> dict:
    hid = HERO["id"]
    jh = log.worker_ids.index(hid)
    fg = plan["fall"]
    falls = run_id in ("r3n", "r4")
    helpers = []
    if run_id == "r4":
        for h in plan["helpers"]:
            helpers.append(dict(id=h["id"], j=log.worker_ids.index(h["id"]), t_start=_r(h["t_start"]),
                                t_arrive=_r(h["t_arrive"]), walk_m=_r(h["walk_m"], 1),
                                straight_m=_r(h["straight_m"], 1),
                                stop_xy=[_r(h["stop_xy"][0]), _r(h["stop_xy"][1])]))
    machine = None
    if run_id == "r4":
        ms = machine_stop(log, plan)
        machine = dict(id=ms["id"], i=ms["i"], t_stop=ms.get("t_stop"), r_at_stop=ms.get("r_at_stop"),
                       S_p_at_stop=ms.get("S_p_at_stop"), latched=bool(ms.get("latched")))
    rest = None
    if run_id == "r3":
        r = plan["rest"]
        rest = dict(t_go=_r(r["t_go"]), t_arrive=_r(r["t_arrive"]), walk_m=_r(r["walk_m"], 1),
                    xy=[_r(REST_XY[0]), _r(REST_XY[1])], zone=REST_ZONE)
    notes = ["fall scripted at fall_at",
             "helpers: 2 nearest by walking distance on the 0.5 m site grid, from true positions; "
             "not built in the hub",
             "heat: JOS-3 fixture replayed as a time-lapse (1 sim s = 2 shift min); fall flow timers "
             "run in real seconds"]
    if run_id == "r3n":
        notes.append("noband: no armband; fall_event_t / ok_prompt_t / help_t are the planned "
                     "times of the WITH run (story_fall): nothing is detected or sent here")
    if run_id == "r3":
        notes.append("rest: from rest.t_arrive the band state is 'resting' and the risk is held at "
                     "the DANGER row (no JOS-3 run with this rest exists)")
    return dict(
        v=1, run=RUN_NAME[run_id], seed=plan["seed"], standin=False,
        hero=dict(id=hid, j=jh, name=HERO["name"], role=HERO["role"], origin=HERO["origin"]),
        clock=dict(shift_start_min=SHIFT_START_MIN, min_per_s=MIN_PER_S,
                   label="time-lapse · model"),
        health_src=("JOS-3 fixture tests/fixtures/jos3_full_shift_1min.jsonl (arm-02), minute = 2 t; "
                    "minutes 101-110 (band off) held at minute 100; minutes past 239 held at 239"),
        t_warning=_r(plan["t_warning"]), t_danger=_r(plan["t_danger"]), t_peak=_r(plan["t_peak"]),
        fall_at=_r(FALL_AT) if falls else None,
        fall_event_t=_r(plan["fall_event_t"]) if falls else None,
        fall_xy=[_r(fg["fall_xy"][0], 3), _r(fg["fall_xy"][1], 3)] if falls else None,
        lying_xy=[_r(fg["lying_xy"][0], 3), _r(fg["lying_xy"][1], 3)] if falls else None,
        fall_dir=_r(plan["fall_dir"], 4) if falls else None,
        ok_press=[_r(t) for t in plan["ok_press"]] if run_id == "r4" else [],
        ok_prompt_t=_r(plan["ok_prompt_t"]) if falls else None,
        help_t=_r(plan["help_t"]) if falls else None,
        rest=rest, helpers=helpers, machine=machine, drop_x=_r(plan["drop_x"], 2),
        duration=_r(plan["D"], 2),
        timers=dict(fall_check_s=FALL_CHECK_S, fall_countdown_s=FALL_COUNTDOWN_S, src=FW_TIMER_SRC,
                    detect_delay_s=float(P.FALL_DETECT_DELAY), detect_src=DETECT_SRC),
        notes=notes)


def build_story_export(plan: dict, run_id: str, log, cap) -> dict:
    key = FILES[run_id]
    d = X.build_run(key, log, cap, title=log.label, group="story", options=STORY_OPTIONS)
    d["metrics"] = X.metrics_dict(log)
    # the vehicle's S_p at cruise for a healthy worker (as R1), not the hero's first health row
    vspec = log.vspecs[0]
    d["meta"]["vehicles"][0]["sp_cruise"] = X.sp_cruise(vspec, log.tech, SCN.healthy())
    d["meta"]["story"] = story_meta(plan, run_id, log)
    d["meta"]["band_event_cols"] = list(BAND_EVENT_COLS)
    d["band_events"] = band_events(plan, run_id, log, cap.health)
    st = d["meta"]["story"]
    if run_id == "r3n":
        d["meta"]["note"] = (f"No armband: {HERO['name']} collapses at {st['fall_at']:g} s (scripted); "
                             f"no alert, nobody is told.")
    elif run_id == "r3":
        d["meta"]["note"] = (f"DANGER at {st['t_danger']:g} s: {HERO['name']} walks "
                             f"{st['rest']['walk_m']:g} m to the shade and rests from "
                             f"{st['rest']['t_arrive']:g} s.")
    else:
        h0 = st["helpers"][0]
        d["meta"]["note"] = (f"Fall at {st['fall_at']:g} s, fall event {st['fall_event_t']:g} s, "
                             f"backhoe STOP {st['machine']['t_stop']} s and hold; HELP at "
                             f"{st['help_t']:g} s, {h0['id']} there at {h0['t_arrive']:g} s.")
    return d


def export_r2(seed: int = SEED) -> tuple:
    """R2 = R1 with safety=False (export3d.export_run_key) + metrics.contact. -> (dict, contact)."""
    spec = dict(key=FILES["r2"], page="construction_site", fn="construction_site",
                kw={"mode": "anchored", "crew": 16}, safety=False, group="construction",
                title="Construction site without the proximity shield (baseline)",
                options=dict(R1_OPTIONS), summary_optional=True, index=False)
    d, _row = X.export_run_key(spec, seed)
    c = d["metrics"].get("t_contact")
    log_c = None
    if c is not None:
        # recompute the pair / position from a lean run (the export dict keeps only t_contact)
        log_c = run("construction_site", seed=seed, safety=False, lean=True, mode="anchored", crew=16)
    contact = first_contact(log_c) if log_c is not None else None
    d["metrics"]["contact"] = contact
    d["meta"]["note"] = ("No proximity shield: machines keep going" +
                         (f"; {contact['vehicle']} reaches {contact['worker']} at t={contact['t']:.2f} s."
                          if contact else "."))
    return d, contact, log_c


# ---------------------------------------------------------------- files
def read_data_js(path: Path) -> Optional[dict]:
    """window.PX_DATA[key]={...}; -> the dict (None when the file is missing)."""
    if not Path(path).exists():
        return None
    txt = Path(path).read_text(encoding="utf-8")
    i = txt.index("]=", txt.index("window.PX_DATA[")) + 2
    body = txt[i:].rstrip().rstrip(";")
    return json.loads(body)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def protected_hashes() -> dict:
    """sha256 of every top-level proximity-3d/data/*.js (never written by this module)."""
    return {p.name: sha256_file(p) for p in sorted(P3D_DATA.glob("*.js"))}


def _git_rev() -> str:
    try:
        r = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                           capture_output=True, text=True, timeout=20)
        return r.stdout.strip() or "?"
    except Exception:                                     # git missing: not fatal
        return "?"


def write_manifest(out: Path, protected: dict) -> Path:
    files = {}
    for name in list(FILES.values()):
        p = out / f"{name}.js"
        if p.exists():
            files[name] = dict(bytes=p.stat().st_size, sha256=sha256_file(p))
    seeds = dict(r2=SEED, story=SEED, map16=None, shifts=None)
    m16 = out / f"{FILES['map16']}.js"
    if m16.exists():
        try:
            seeds["map16"] = (read_data_js(m16)["meta"].get("story_map") or {}).get("seed")
        except Exception:                                 # unreadable: leave None
            pass
    sh = out / f"{FILES['shifts']}.js"
    if sh.exists():
        try:
            d = read_data_js(sh)
            seeds["shifts"] = [d["seed0"] + k for k in range(d["n_shifts"])]
        except Exception:
            pass
    man = dict(v=1, generated=_dt.datetime.now().astimezone().isoformat(timespec="seconds"),
               git=_git_rev(), seeds=seeds, files=files, hero=dict(HERO),
               protected_sha256=protected,
               note="SafeFlow story bundle (proxsim.story). Simulation only. Not safety-certified.")
    body = json.dumps(man, separators=(",", ":"), ensure_ascii=True)
    p = out / f"{MANIFEST}.js"
    p.write_text("// SafeFlow story bundle manifest (generated by proxsim.story)\n"
                 f"window.PX_STORY_MANIFEST={body};\n", encoding="utf-8", newline="\n")
    return p


def size_report(out: Path) -> tuple:
    rows, ok, total = [], True, 0
    for name in list(FILES.values()) + [MANIFEST]:
        p = out / f"{name}.js"
        if not p.exists():
            rows.append((name, None, BUDGET[name], None))
            continue
        b = p.stat().st_size
        total += b
        good = b <= BUDGET[name]
        ok &= good
        rows.append((name, b, BUDGET[name], good))
    ok &= total <= TOTAL_BUDGET
    return rows, total, ok


# ---------------------------------------------------------------- choose drop_x, run tier A
def choose_drop_x(capture: bool = False, verbose: bool = True) -> tuple:
    """First drop_x of DROP_X_KNOB whose R4 run passes A4 -> (plan, r4 log, cap, rec, tried)."""
    tried = []
    last = None
    for dx in DROP_X_KNOB:
        plan = make_plan(dx)
        t0 = time.perf_counter()
        log, cap, rec = run_story(plan, "r4", capture=capture)
        bad = stops_in(log, FALL_AT - 3.0, plan["fall_event_t"])
        tried.append((dx, bad[:3]))
        if verbose:
            print(f"[story] drop_x {dx:g}: R4 {time.perf_counter() - t0:.1f} s wall, STOP in "
                  f"[{FALL_AT - 3:g}, {plan['fall_event_t']:g}): {bad[:3] or 'none'}", flush=True)
        last = (plan, log, cap, rec)
        if not bad:
            return (*last, tried)
    return (*last, tried)


def print_plan(plan: dict) -> None:
    fg = plan["fall"]
    print(f"[story] drop_x {plan['drop_x']:g}, D {plan['D']:.2f} s; hero leaves {PICK} at "
          f"{plan['t_dep']:.2f} s, fall_xy ({fg['fall_xy'][0]:.3f}, {fg['fall_xy'][1]:.3f}), lying "
          f"({fg['lying_xy'][0]:.3f}, {fg['lying_xy'][1]:.3f}), fall_dir {plan['fall_dir']:.4f} rad, "
          f"dist {fg['fall_dist']:.3f} m")
    print(f"[story] heat: WARNING {plan['t_warning']:g} s, DANGER {plan['t_danger']:g} s, peak "
          f"{plan['t_peak']:g} s; fall event {plan['fall_event_t']:g}, OK? {plan['ok_prompt_t']:g}, "
          f"HELP {plan['help_t']:g} s")
    print("[story] walking distance to the lying hero at HELP: " +
          ", ".join(f"{w} {d:.1f} m" for w, d in plan["candidates"]))
    for h in plan["helpers"]:
        print(f"[story] helper {h['id']}: from ({h['p_start'][0]:.2f}, {h['p_start'][1]:.2f}) walk "
              f"{h['walk_m']:.2f} m (straight {h['straight_m']:.2f}) to ({h['stop_xy'][0]:.2f}, "
              f"{h['stop_xy'][1]:.2f}), arrives {h['t_arrive']:.2f} s (+{h['t_arrive'] - plan['help_t']:.2f})")
    r = plan["rest"]
    print(f"[story] rest (R3): go {r['t_go']:g} s from ({r['p_go'][0]:.2f}, {r['p_go'][1]:.2f}), "
          f"walk {r['walk_m']:.2f} m, arrive {r['t_arrive']:.2f} s at {REST_XY}")


def print_rows(rows: list) -> None:
    for aid, ok, txt in rows:
        print(f"  {aid} {'PASS' if ok else 'FAIL'}  {txt}")


# ---------------------------------------------------------------- CLI
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="SafeFlow story runs (check / export)")
    ap.add_argument("--check", action="store_true", help="lean runs + acceptance")
    ap.add_argument("--export", action="store_true", help="write proximity-3d/data/story/*.js")
    ap.add_argument("--only", default="", help="r2,r3n,r3,r4,map16,shifts (default all)")
    ap.add_argument("--out", default=str(DEFAULT_STORY_OUT))
    args = ap.parse_args(argv)
    if not (args.check or args.export):
        ap.error("give --check or --export")
    allk = ["r2", "r3n", "r3", "r4", "map16", "shifts"]
    want = [k.strip() for k in args.only.split(",") if k.strip()] or allk
    bad = sorted(set(want) - set(allk))
    if bad:
        ap.error(f"unknown run(s) {bad}; known {allk}")
    out = Path(args.out).resolve()
    if out.resolve() == P3D_DATA.resolve():
        ap.error("--out must not be proximity-3d/data itself (protected): use data/story")
    t_wall = time.perf_counter()
    prot0 = protected_hashes()
    ok_all = True
    rows_all: list = []
    exporting = bool(args.export)
    if exporting:
        out.mkdir(parents=True, exist_ok=True)

    # ---- R2
    if "r2" in want:
        t0 = time.perf_counter()
        if exporting:
            d, contact, log_c = export_r2()
            X.write_key(out, FILES["r2"], d)
            chk = check_r2(log_c) if log_c is not None else dict(ok=False, contact=None,
                                                                 r1_t_contact=None, safety=False)
        else:
            log_c = run("construction_site", seed=SEED, safety=False, lean=True, mode="anchored",
                        crew=16)
            chk = check_r2(log_c)
        rows_all.append(("A8", chk["ok"], f"{FILES['r2']}: contact {chk['contact']} (R1 baseline "
                         f"t_contact {chk['r1_t_contact']}), safety {chk['safety']} "
                         f"[{time.perf_counter() - t0:.1f} s wall]"))

    # ---- story runs
    story_ids = [k for k in ("r3n", "r3", "r4") if k in want]
    if story_ids:
        plan, log4, cap4, _rec4, tried = choose_drop_x(capture=exporting)
        print_plan(plan)
        logs, caps = {"r4": log4}, {"r4": cap4}
        for rid in ("r3n", "r3"):
            if rid in story_ids:
                t0 = time.perf_counter()
                lg, cp, _rc = run_story(plan, rid, capture=exporting)
                logs[rid], caps[rid] = lg, cp
                print(f"[story] {FILES[rid]}: {time.perf_counter() - t0:.1f} s wall", flush=True)
        chk = check_story(plan, {k: v for k, v in logs.items() if k in story_ids or k == "r4"})
        rows_all += chk["rows"]
        if exporting:
            for rid in story_ids:
                d = build_story_export(plan, rid, logs[rid], caps[rid])
                X.write_key(out, FILES[rid], d)
        ms = chk["numbers"].get("machine") or {}
        print(f"[story] numbers: drop_x {plan['drop_x']:g} (tried {tried}); fall {FALL_AT:g} s, fall "
              f"event {plan['fall_event_t']:g} s, backhoe STOP {ms.get('t_stop')} s "
              f"(+{(ms.get('t_stop') or 0) - FALL_AT:.2f} s after the fall), HELP {plan['help_t']:g} s, "
              f"helpers " + ", ".join(f"{h['id']} +{h['t_arrive'] - plan['help_t']:.2f} s "
                                      f"({h['walk_m']:.1f} m)" for h in plan["helpers"]) +
              f", D {plan['D']:.2f} s")

    # ---- tier B / C
    if "map16" in want:
        rows_all += run_map16(out if exporting else None)
    if "shifts" in want:
        from . import story_shifts
        rows_all += story_shifts.run_shifts(out if exporting else None)

    # ---- bundle
    prot1 = protected_hashes()
    same = prot0 == prot1
    if exporting:
        write_manifest(out, prot1)
        node_err = X.node_check(sorted(out.glob("*.js")))
        rows_all.append(("node", node_err is None, f"node parse of data/story: {node_err or 'OK'}"))
    if out.exists():
        srows, total, size_ok = size_report(out)
        man = read_manifest(out)
        man_ok = man is None or man.get("protected_sha256") == prot1
        rows_all.append(("A9", size_ok and same and man_ok,
                         "sizes " + ", ".join(f"{n} {b / 1024:.0f} KB" + ("" if g else " OVER")
                                              for n, b, _bud, g in srows if b is not None) +
                         f"; total {total / MB:.2f} MB (budget {TOTAL_BUDGET / MB:g}); protected "
                         f"data/*.js unchanged {same}, manifest matches {man_ok}"))
    else:
        rows_all.append(("A9", same, f"protected data/*.js unchanged {same} (no data/story yet)"))
    print("ACCEPTANCE:")
    print_rows(rows_all)
    ok_all = all(r[1] for r in rows_all)
    print(f"[story] {'PASS' if ok_all else 'FAIL'} in {time.perf_counter() - t_wall:.1f} s wall")
    return 0 if ok_all else 1


# ---------------------------------------------------------------- wanderers (tier B / C)
D_MAP = 300.0                 # s, story_map16 run
MAP_STRIDE = 10               # frames at 2 Hz
MAP_SEEDS = tuple(range(10))  # first seed without contact is used
MAP_CREWS = (4, 8)            # meta.sitemap.by_crew lean runs (+ 16 = the main run)
S14_DUR = 14.0                # s, presentation length of the map-growth shot (speedup hint only)
P_ROLE = 0.6                  # next wander target in the worker's role zone, else anywhere walkable
WANDER_DWELL = (2.0, 8.0)     # s, uniform dwell at each target
# machine work box kept clear by the wanderers (site rule): the backhoe's dig spot between the pit and
# the spoil heap and its off-road leg north to the haul road (BACKHOE_ROUTE x = 70)
MACHINE_KEEP_OUT = ((62.0, 2.0, 74.0, 18.0),)
GATE_YARD = (18.0, 1.0, 34.0, 10.0)      # security guard's beat by the gate (not a SITE zone)
ROLE_ZONE = {                            # worker -> zone id (SITE zones) or 'gate'
    "arm-01": "rebar_yard", "arm-02": "building", "arm-03": "building", "arm-04": "building",
    "arm-05": "building", "arm-06": "building", "arm-07": "building", "arm-08": "building",
    "arm-09": "laydown", "arm-10": "laydown", "arm-11": "laydown", "arm-12": "building",
    "arm-13": "earthworks", "arm-14": "office", "arm-15": "office", "arm-16": "gate",
}


# story_map16 display options over R1's (3.0 MB budget): 10-tick frames; machine-receiver links of
# armbands farther than 20 m dropped (R1: 33 m); the first reason string only
MAP_OPTIONS = dict(frame_stride=MAP_STRIDE, thin_links=20.0, max_reasons=1)


def dedup_links(d: dict) -> dict:
    """Keep the latest link row per (armband, receiver) in each frame: frame_stride merges the
    dropped ticks' rows into the kept frame, and the 3D app draws every row of a frame as a pulse
    starting at the frame time, so repeats of a pair draw the same beam."""
    for fr in d["frames"]:
        lk = fr.get("links")
        if lk:
            seen = {}
            for row in lk:
                seen[(row[0], row[1])] = row
            fr["links"] = list(seen.values())
    return d


def zone_rect(zid: str) -> tuple:
    if zid == "gate":
        return GATE_YARD
    return tuple(float(v) for v in next(z["rect"] for z in SCN.SITE["zones"] if z["id"] == zid))


@functools.lru_cache(maxsize=None)
def wander_grid():
    from .walkgrid import WalkGrid
    return WalkGrid(keep_out=MACHINE_KEEP_OUT)


def wander_paths(ids: Sequence, rng: np.random.Generator, duration: float) -> dict:
    """{id: (t, x, y) waypoints}: each worker starts in its role zone, then walks (walkgrid path,
    WALK_SPEED) to a new target (P_ROLE: role zone, else any reachable non-camp cell) after a
    uniform WANDER_DWELL at each one. Workers are drawn in order from one rng, so the first n
    workers of a seed walk the same routes whatever the crew size."""
    g = wander_grid()
    v = float(P.WALK_SPEED)
    out = {}
    for wid in ids:
        rect = zone_rect(ROLE_ZONE[wid])
        cur = g.random_target(rng, rect)
        pts = [(0.0, cur[0], cur[1])]
        t = 0.0
        while t <= duration:
            t += float(rng.uniform(*WANDER_DWELL))
            pts.append((t, cur[0], cur[1]))
            nxt = g.random_target(rng, rect if rng.random() < P_ROLE else None)
            gp = g.path(cur, nxt)
            seg = timed(gp, t, v)
            pts += seg[1:]
            t = seg[-1][0]
            cur = nxt
        out[wid] = cut_path(pts, duration)
    return out


def map_meta(n: int, label: str, sitemap: bool = True) -> dict:
    ids = list(SCN.CREW)[:n]
    meta = dict(label=label, theme="construction", site=SCN.SITE, obstacles=[],
                crews={w: SCN.CREW[w][2] for w in ids},
                overrides={"uwb_twr.anchor_rate_hz": 2.0, "map.wk_check_hz": 1.0},
                crowd_anchors=True, crew=int(n), story_run="map16")
    if sitemap:
        meta["sitemap"] = dict(bounds=[-2.0, -2.0, 122.0, 74.0], privacy=SCN.SITE["privacy"])
    return meta


def map16_scenario(seed: int, n: int = 16, paths: Optional[dict] = None) -> Scenario:
    ids = list(SCN.CREW)[:n]
    paths = paths or wander_paths(list(SCN.CREW), np.random.default_rng(seed), D_MAP)
    wks = [worker_spec(w, paths[w]) for w in ids]
    label = f"Story: {n} armbands wander, the UWB site map grows (routes random, seed {seed})"
    return Scenario(FILES["map16"], D_MAP, wks, [SCN.backhoe(), SCN.crane()], story_anchors(),
                    tech="uwb_twr", map_mode="anchored", field_size=(120.0, 72.0),
                    note=label, meta=map_meta(n, label))


def run_map16(out: Optional[Path]) -> list:
    """Tier B: pick the first seed of MAP_SEEDS without contact, export story_map16 with
    meta.sitemap.by_crew (4 / 8 / 16 armbands, same routes) and meta.story_map."""
    rows = []
    t0 = time.perf_counter()
    seed, paths, tried = None, None, []
    for s in MAP_SEEDS:
        pth = wander_paths(list(SCN.CREW), np.random.default_rng(s), D_MAP)
        scen = map16_scenario(s, 16, pth)
        probs = walk_problems_all(scen.workers)
        lg = run(scen, seed=s, lean=True, health=healthy_source())
        c = first_contact(lg)
        tried.append((s, None if c is None else (c["vehicle"], c["worker"], c["t"]), len(probs)))
        print(f"[story] map16 seed {s}: contact {c}, walk problems {len(probs)} "
              f"[{time.perf_counter() - t0:.0f} s]", flush=True)
        if c is None and not probs:
            seed, paths, lean16 = s, pth, lg
            break
    if seed is None:
        return [("B", False, f"story_map16: every seed has a contact or a walk problem {tried}")]
    rows.append(("A7", True, f"story_map16 seed {seed}: walk_problems 0 (16 wander paths)"))
    by = {}
    for n in MAP_CREWS:
        lg = run(map16_scenario(seed, n, paths), seed=seed, lean=True, health=healthy_source())
        by[str(n)] = [[r[0], r[1], r[4], r[5]] for r in (lg.extra.get("sitemap") or {}).get("series", [])]
    if out is None:
        main_log = lean16
    else:
        rec = X._RecHealth(healthy_source())
        main_log, cap = X.capture_run(map16_scenario(seed, 16, paths), seed=seed, safety=True,
                                      health=rec, label=map16_scenario(seed, 16, paths).meta["label"])
        cap.health = rec
    by["16"] = [[r[0], r[1], r[4], r[5]] for r in (main_log.extra.get("sitemap") or {}).get("series", [])]
    m = main_log.metrics()
    c = first_contact(main_log)
    end = {k: (v[-1] if v else None) for k, v in by.items()}
    txt = (f"story_map16: seed {seed} (tried {tried}), contact {c}, min clearance "
           f"{m.min_clearance:.2f} m; map at {D_MAP:g} s [t, walk_m2, located, on_map]: " +
           ", ".join(f"{k} bands {end[k]}" for k in ("4", "8", "16")))
    if out is not None:
        opts = dict(R1_OPTIONS, **MAP_OPTIONS)
        d = X.build_run(FILES["map16"], main_log, cap, title=main_log.label, group="story",
                        options=opts)
        dedup_links(d)
        mm = X.metrics_dict(main_log)
        sel = main_log.t > 5.0
        w_ = main_log.map_rmse_w[sel]
        mm["map_rmse_workers_mean"] = _r(np.nanmean(w_), 3) if np.isfinite(w_).any() else None
        mm["map_rmse_workers"] = [_r(x_, 3) for x_ in main_log.map_rmse_w[::MAP_STRIDE]]
        d["metrics"] = mm
        d["meta"]["sitemap"]["by_crew"] = by
        d["meta"]["story_map"] = dict(seed=seed, note="routes random (seeded)",
                                      speedup_hint=round(D_MAP / S14_DUR, 1), crews=[4, 8, 16],
                                      role_zone=dict(ROLE_ZONE), p_role=P_ROLE,
                                      dwell_s=list(WANDER_DWELL),
                                      keep_out=[list(r) for r in MACHINE_KEEP_OUT],
                                      display=("frames every 10 ticks; links: the latest row per "
                                               "(armband, receiver) of the merged ticks; machine "
                                               "links of armbands > 20 m away dropped; first "
                                               "reason string only"))
        d["meta"]["note"] = (f"16 armbands walk random (seeded) routes for {D_MAP:g} s: the UWB "
                             f"site map grows to {end['16'][1] if end['16'] else '?'} m2 walked "
                             f"(4 bands {end['4'][1] if end['4'] else '?'}, 8 bands "
                             f"{end['8'][1] if end['8'] else '?'}).")
        X.write_key(out, FILES["map16"], d)
        txt += f"; written {(out / (FILES['map16'] + '.js')).stat().st_size / 1024:.0f} KB"
    rows.append(("B", c is None and all(by.get(k) for k in ("4", "8", "16")),
                 txt + f" [{time.perf_counter() - t0:.0f} s wall]"))
    return rows


def healthy_source():
    """Healthy static source for wanderers (same state as the sim's default)."""
    from .jos3_bridge import StaticHealth
    return StaticHealth(SCN.healthy())


def read_manifest(out: Path) -> Optional[dict]:
    p = out / f"{MANIFEST}.js"
    if not p.exists():
        return None
    txt = p.read_text(encoding="utf-8")
    i = txt.index("window.PX_STORY_MANIFEST=") + len("window.PX_STORY_MANIFEST=")
    return json.loads(txt[i:].strip().rstrip(";"))


if __name__ == "__main__":
    sys.exit(main())
