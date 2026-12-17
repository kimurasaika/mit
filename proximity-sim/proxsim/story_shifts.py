"""Supervisor view of the story film (G11 / G12): zone x hour totals of simulated shifts.

    python -B -m proxsim.story --export --only shifts      # writes proximity-3d/data/story/story_shifts.js
    from proxsim.story_shifts import simulate_shifts, aggregate
    agg = aggregate(simulate_shifts(seeds=[100], hours=[8, 9], slice_s=6.0))   # small, for tests

5 shifts (seeds 100-104) x 8 hourly slices (08:00-15:00). Each slice is one lean proxsim run of
SLICE_S = 90 s: 16 role-weighted wanderers (story.wander_paths: ids, looks and roles of the R1 crew;
60 % of targets in the role zone) on the construction site with the R1 machines (backhoe-1, crane-1)
and anchors, safety on. One slice stands for one shift hour: its 90 s are sampled at 60 instants,
read as the 60 minutes of that hour ("worker-minutes"). Close calls are the machine SLOW / STOP
decisions of the 90 s run itself (not scaled to an hour).

Heat exposure (design assumption, no JOS-3 run per worker): a worker-minute in a zone adds
    heat_load += zone_factor x hour_factor
with zone_factor 1.0 in the sun and 0.6 under an open-shed roof (rebar shed, canteen) and the hour
factors HOUR_FACTOR (08..15 = 0.6, 0.8, 1.0, 1.2, 1.3, 1.3, 1.2, 1.0). heat_load is the "heat
exposure" of a place: worker-minutes spent there, weighted by how hot that place and hour are assumed
to be. It is what the dashboard and the heat layer show, and what picks the top zone (where shade
would cover the most exposure) and its 2 hottest consecutive hours (plan breaks).
For reference the export also keeps the JOS-3 view: a personal dose (the same weights, accumulated
over the shift) indexes the JOS-3 fixture curve (story.jos3_rows, minute min(239, dose)); heat_warn
counts risk onsets and heat_min worker-minutes at warning or above. Without planned breaks this
dose passes WARNING for everyone in the sun by about 09:20, so heat_min tracks where the crew is;
the film does not show it as heat per place.

Privacy (owner Q1, k = 5), per shift and place, never per person:
    a zone x hour cell of ONE shift is published only when >= K_MIN = 5 distinct armbands were in
    it; the 5-shift view adds the published shift cells only. A cell with no published shift is
    null ("fewer than 5"). `hidden` counts what the rule kept back. No positions, ids or tracks of
    workers are written (close calls are counted per zone only).

Cell columns (COLS): n_workers (distinct armbands over the published shift cells), heat_warn,
heat_min, close_calls, worker_min, heat_load (rounded to 0.1), shifts (published shift cells).
Simulation only. Not safety-certified. No medical claim.
"""
from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

from . import export3d as X
from . import site_construction as SCN
from . import story as ST
from .metrics import CMD_CODE
from .sim import run
from .types import Scenario

K_MIN = 5
SEED0 = 100
N_SHIFTS = 5
HOURS = [8, 9, 10, 11, 12, 13, 14, 15]
HOUR_FACTOR = {8: 0.6, 9: 0.8, 10: 1.0, 11: 1.2, 12: 1.3, 13: 1.3, 14: 1.2, 15: 1.0}
SUN, ROOF = 1.0, 0.6
SLICE_S = 90.0
SLICE_MIN = 60
CREW_N = 16
_OFFICE = tuple(float(v) for v in next(z["rect"] for z in SCN.SITE["zones"] if z["id"] == "office"))
# aggregation zones (rows of the dashboard, in this order); classification order below. Laydown and
# Pit are the SITE zones run down to the south hoarding (y 0: the walkway along it); Crossing and South
# road take the road verges; Rebar shed and Building are the SITE zones; Gate is the guard's beat by the
# gate (story.GATE_YARD) and Office the SITE office yard (both low traffic: cells there can fall below k).
ZONES = [
    dict(id="laydown", name="Laydown", rect=[30, 0, 47, 16], roofed=False),
    dict(id="earthworks", name="Pit", rect=[47, 0, 86, 16], roofed=False),
    dict(id="crossing", name="Crossing", rect=[38, 16, 48, 26], roofed=False),
    dict(id="rebar_yard", name="Rebar shed", rect=[34, 30, 44, 38], roofed=True),
    dict(id="south_road", name="South road", rect=[20, 16, 118, 28], roofed=False),
    dict(id="building", name="Building", rect=[72, 26, 112, 56], roofed=False),
    dict(id="gate", name="Gate", rect=[float(v) for v in ST.GATE_YARD], roofed=False),
    dict(id="office", name="Office yard", rect=list(_OFFICE), roofed=False),
]
CLASSIFY = ["crossing", "rebar_yard", "laydown", "earthworks", "building", "south_road", "gate", "office"]
ROOF_FEATURES = [(str(f.get("id")), tuple(float(v) for v in f["rect"])) for f in SCN.SITE["features"]
                 if f.get("kind") == "open_shed"]         # rebar shed + canteen
ROOFS = [r for _i, r in ROOF_FEATURES]
CAMP = tuple(float(v) for v in next(z["rect"] for z in SCN.SITE["zones"] if z["id"] == "camp"))
COLS = ["n_workers", "heat_warn", "heat_min", "close_calls", "worker_min", "heat_load", "shifts"]
_N, _WARN, _HMIN, _CC, _WMIN, _LOAD = range(6)
LEVEL = {"warning": 1, "danger": 2}
ASSUMPTIONS = [
    "heat exposure = worker-minutes x zone factor (sun 1.0, roofed 0.6) x hour factor 0.6..1.3 (design assumption)",
    "each shift hour = one 90 s proxsim run sampled at 60 instants (worker-minutes); close calls are counted in that 90 s",
    "roles wander toward role zones",
    "close call = machine SLOW/STOP decision, counted in the zone of the worst worker (no positions kept)",
    "k = 5 distinct workers per zone x hour of one shift; the 5-shift view adds published shift cells only",
    "heat_min / heat_warn (reference only): personal dose on the JOS-3 curve (minute = dose, clamped to 239)",
]
NOTE = "Simulated shifts. Places, not people. Zone x hour totals only."


def _in(p, r) -> bool:
    return r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3]


_ZR = {z["id"]: z["rect"] for z in ZONES}


def zone_of(p: Sequence[float]) -> Optional[str]:
    """Aggregation zone of a point (CLASSIFY order), None outside every zone or in the camp."""
    if _in(p, CAMP):
        return None
    for zid in CLASSIFY:
        if _in(p, _ZR[zid]):
            return zid
    return None


def zone_factor(p: Sequence[float]) -> float:
    return ROOF if any(_in(p, r) for r in ROOFS) else SUN


def risk_level(dose: float) -> int:
    """0 (ok / caution), 1 (warning), 2 (danger) of the JOS-3 row at minute min(239, dose)."""
    rows = ST.jos3_rows()
    h = rows[max(0, min(ST.JOS3_LAST_MIN, int(math.floor(dose + 1e-9))))]
    return LEVEL.get(h.risk, 0)


def k_suppress(cell: Optional[list], k: int = K_MIN) -> Optional[list]:
    """The cell [n_workers, ...], or None when n_workers < k."""
    if cell is None or int(cell[0]) < int(k):
        return None
    return list(cell)


def slice_scenario(seed: int, hi: int, slice_s: float = SLICE_S) -> Scenario:
    ids = list(SCN.CREW)[:CREW_N]
    paths = ST.wander_paths(ids, np.random.default_rng([int(seed), int(hi)]), slice_s)
    wks = [ST.worker_spec(w, paths[w]) for w in ids]
    meta = ST.map_meta(CREW_N, f"shift {seed} slice {hi}", sitemap=False)
    meta["story_run"] = "shifts"
    return Scenario("story_shift_slice", float(slice_s), wks, [SCN.backhoe(), SCN.crane()],
                    ST.story_anchors(), tech="uwb_twr", map_mode=None, field_size=(120.0, 72.0),
                    note="story_shifts slice", meta=meta)


def simulate_shifts(seeds: Sequence[int] = tuple(range(SEED0, SEED0 + N_SHIFTS)),
                    hours: Sequence[int] = tuple(HOURS), slice_s: float = SLICE_S,
                    verbose: bool = False) -> dict:
    """Run every slice (lean) and count per shift. -> raw dict: shifts[s][zone][hour] =
    [n_distinct, heat_warn, heat_min, close_calls, worker_min, heat_load] and ids[s][zone][hour] =
    sorted armband ids (unsuppressed, never exported), plus checks."""
    Z = [z["id"] for z in ZONES]
    H = len(hours)
    shifts: list = []
    ids_all: list = []
    probs: list = []
    contacts: list = []
    S, SL = CMD_CODE["STOP"], CMD_CODE["SLOW"]
    t0 = time.perf_counter()
    for s in seeds:
        present = {z: [set() for _ in range(H)] for z in Z}
        cnt = {z: [[0, 0, 0, 0, 0.0] for _ in range(H)] for z in Z}   # warn, hmin, cc, wmin, load
        dose: dict = {}
        level: dict = {}
        for hi, h in enumerate(hours):
            scen = slice_scenario(s, hi, slice_s)
            probs += ST.walk_problems_all(scen.workers)
            log = run(scen, seed=1000 * int(s) + hi, lean=True, health=ST.healthy_source())
            c = ST.first_contact(log)
            if c is not None:
                contacts.append((s, h, c))
            wids = log.worker_ids
            hf = HOUR_FACTOR.get(int(h), 1.0)
            for q in range(SLICE_MIN):
                k = int(np.argmin(np.abs(log.t - (q + 0.5) * slice_s / SLICE_MIN)))
                for j, w in enumerate(wids):
                    p = (float(log.wxy[k, j, 0]), float(log.wxy[k, j, 1]))
                    z = zone_of(p)
                    f = zone_factor(p) * hf
                    dose[w] = dose.get(w, 0.0) + f
                    lv = risk_level(dose[w])
                    if z is not None:
                        present[z][hi].add(w)
                        cz = cnt[z][hi]
                        if lv > level.get(w, 0):
                            cz[0] += 1
                        if lv >= 1:
                            cz[1] += 1
                        cz[3] += 1
                        cz[4] += f
                    level[w] = lv
            for i, _vid in enumerate(log.vehicle_ids):
                prev = None
                for k in range(len(log.t)):
                    cm = int(log.cmd[k, i])
                    if cm != prev and cm in (S, SL):
                        j = int(log.worst[k, i])
                        if j >= 0:
                            z = zone_of((float(log.wxy[k, j, 0]), float(log.wxy[k, j, 1])))
                            if z is not None:
                                cnt[z][hi][2] += 1
                    prev = cm
            if verbose:
                print(f"[shifts] seed {s} {h:02d}:00 done [{time.perf_counter() - t0:.0f} s]",
                      flush=True)
        shifts.append({z: [[len(present[z][hi])] + cnt[z][hi][:4] + [round(cnt[z][hi][4], 1)]
                           for hi in range(H)] for z in Z})
        ids_all.append({z: [sorted(present[z][hi]) for hi in range(H)] for z in Z})
    return dict(shifts=shifts, ids=ids_all, walk_problems=probs, contacts=contacts,
                seeds=list(seeds), hours=list(hours), slice_s=float(slice_s))


def combine(sim: dict, k: int = K_MIN) -> tuple:
    """Per-shift k rule: (cells {zone: [cell | None] x hours}, hidden {...}). A cell adds the shift
    cells with >= k distinct workers; n_workers = distinct ids over those; None when none passed."""
    Z = [z["id"] for z in ZONES]
    H = len(sim["hours"])
    cells: dict = {}
    hidden = dict(shift_cells=0, worker_min=0, close_calls=0, heat_load=0.0)
    for z in Z:
        row = []
        for hi in range(H):
            acc = [0, 0, 0, 0, 0.0]
            who: set = set()
            n_ok = 0
            for sc, si in zip(sim["shifts"], sim["ids"]):
                c = sc[z][hi]
                if c[_N] >= k:
                    n_ok += 1
                    who.update(si[z][hi])
                    for q in range(5):
                        acc[q] += c[1 + q]
                elif c[_N] > 0:
                    hidden["shift_cells"] += 1
                    hidden["worker_min"] += c[_WMIN]
                    hidden["close_calls"] += c[_CC]
                    hidden["heat_load"] += c[_LOAD]
            row.append(None if n_ok == 0 else [len(who), acc[0], acc[1], acc[2], acc[3], round(acc[4], 1), n_ok])
        cells[z] = row
    hidden["heat_load"] = round(hidden["heat_load"], 1)
    return cells, hidden


def shade_point(zid: str) -> tuple:
    """(from_xy, walk_m, roof_id, roof_rect): walkgrid distance from the walkable point nearest the
    centre of zone `zid` to the nearest walkable cell under an open-shed roof (rebar shed, canteen)."""
    g = ST.wander_grid()
    r = _ZR[zid]
    src = g.nearest_free(((r[0] + r[2]) / 2.0, (r[1] + r[3]) / 2.0))
    best = None
    for rid, rr in ROOF_FEATURES:
        cand = []
        for i in range(g.nx):
            for j in range(g.ny):
                if g.free[i, j]:
                    x, y = g.centre((i, j))
                    if _in((x, y), rr):
                        cand.append((math.hypot(x - src[0], y - src[1]), (x, y)))
        cand.sort()
        for _d, c in cand[:12]:
            d = g.dist(src, c)
            if best is None or d < best[1]:
                best = (src, d, rid, rr)
    return best


def aggregate(sim: dict, k: int = K_MIN) -> dict:
    """story_shifts dict (BUILD-SPEC 2.4, per-shift k rule) from simulate_shifts() output."""
    hours = sim["hours"]
    cells, hidden = combine(sim, k)
    tot = dict(heat_warn=0, heat_min=0, close_calls=0, worker_min=0, heat_load=0.0)
    for rows in cells.values():
        for c in rows:
            if c is not None:
                tot["heat_warn"] += c[1]
                tot["heat_min"] += c[2]
                tot["close_calls"] += c[3]
                tot["worker_min"] += c[4]
                tot["heat_load"] += c[5]
    tot["heat_load"] = round(tot["heat_load"], 1)
    zsum = {z: sum(c[5] for c in rows if c is not None) for z, rows in cells.items()}
    top = max(ZONES, key=lambda z_: (zsum[z_["id"]], z_["id"]))["id"]
    hm = [c[5] if c is not None else 0 for c in cells[top]]
    best = max(range(max(1, len(hm) - 1)), key=lambda i: (hm[i] + (hm[i + 1] if i + 1 < len(hm) else 0), -i))
    h0 = hours[best]
    h1 = hours[best + 1] if best + 1 < len(hours) else hours[best]
    src, walk, rid, rrect = shade_point(top)
    return dict(
        kind="story_shifts", v=2, k_min=int(k), k_rule="per shift and zone x hour", seed0=int(sim["seeds"][0]),
        n_shifts=len(sim["seeds"]), hours=list(hours), slice_s=sim["slice_s"], slice_min=SLICE_MIN,
        hour_factor=[HOUR_FACTOR.get(int(h), 1.0) for h in hours],
        zone_factor=dict(sun=SUN, roof=ROOF),
        zones=[dict(id=z["id"], name=z["name"], rect=list(z["rect"]), roofed=z["roofed"]) for z in ZONES],
        cols=list(COLS), cells=cells, totals=tot, hidden=hidden,
        top_zone=dict(id=top, name=next(z["name"] for z in ZONES if z["id"] == top), hours=[h0, h1],
                      by="heat_load", shade_walk_m=X._r(walk, 1), shade_target=rid,
                      shade_rect=[float(v) for v in rrect], from_xy=[float(src[0]), float(src[1])]),
        assumptions=list(ASSUMPTIONS), note=NOTE, disclaimer=X.DISCLAIMER)


def run_shifts(out: Optional[Path]) -> list:
    """Tier C for proxsim.story: simulate, aggregate, check, write story_shifts.js when out is set."""
    t0 = time.perf_counter()
    sim = simulate_shifts(verbose=True)
    agg = aggregate(sim)
    rows = []
    rows.append(("A7", not sim["walk_problems"], f"story_shifts: walk_problems "
                 f"{len(sim['walk_problems'])} over {len(sim['seeds']) * len(sim['hours'])} slices"))
    n_null = sum(1 for r in agg["cells"].values() for c in r if c is None)
    n_all = sum(len(r) for r in agg["cells"].values())
    txt = (f"story_shifts: {n_all - n_null}/{n_all} cells shown (k={K_MIN} per shift), totals {agg['totals']}, "
           f"hidden {agg['hidden']}, top zone {agg['top_zone']}, contacts in slices {len(sim['contacts'])}")
    if out is not None:
        X.write_key(out, ST.FILES["shifts"], agg)
        txt += f"; written {(out / (ST.FILES['shifts'] + '.js')).stat().st_size / 1024:.1f} KB"
    rows.append(("C", True, txt + f" [{time.perf_counter() - t0:.0f} s wall]"))
    for z in agg["cells"]:
        print(f"[shifts] {z:11s} " + " ".join("  null " if c is None else f"{c}" for c in agg["cells"][z]))
    return rows
