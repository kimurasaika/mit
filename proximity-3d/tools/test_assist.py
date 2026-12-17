"""Tests for tools/site_assist.py (the construction drive's help walk). stdlib unittest only.

    cd proximity-3d
    python -B -m unittest tools.test_assist -v        (or: python -B tools/test_assist.py)

Plan, flood, selection, walk, return and the frame block on small stub worlds (no server, no
hub), then one real proxsim run of construction_site with server.DriveStepper (imported, no HTTP).
"""
from __future__ import annotations

import math
import random
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import site_assist as SA  # noqa: E402

DT = 0.05


def _inside(p, r, eps=1e-9) -> bool:
    return r[0] + eps < p[0] < r[2] - eps and r[1] + eps < p[1] < r[3] - eps


def _sample(a, b, step):
    n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


class StubWorker:
    """What AssistStepper reads of a world._Worker: x, y, vx, vy, fallen(t), fall_dir, fall_dist."""

    def __init__(self, spec, fallen=False):
        self.spec = spec
        self.x, self.y = SA.path_pos(spec.path, 0.0)
        self.vx = self.vy = 0.0
        self._fallen = fallen
        self.fall_dir, self.fall_dist = (1.0, 0.0), 0.0

    def fallen(self, t):
        return self._fallen


class StubWorld:
    """Moves every worker to spec.path at t + dt (a one-point path = that point), like
    world._Worker.step without falls or sprints."""

    def __init__(self, specs, fallen=()):
        self.workers = {s.id: StubWorker(s, s.id in fallen) for s in specs}

    def step(self, t):
        for w in self.workers.values():
            x, y = SA.path_pos(w.spec.path, t + DT)
            w.vx, w.vy = (x - w.x) / DT, (y - w.y) / DT
            w.x, w.y = x, y


def _spec(wid, x, y):
    """A standing worker (a WorkerSpec stand-in)."""
    return SimpleNamespace(id=wid, path=[(0.0, float(x), float(y))])


def _walker(wid, *pts):
    """A worker on a timed script [(t, x, y)]."""
    return SimpleNamespace(id=wid, path=[(float(t), float(x), float(y)) for t, x, y in pts])


# a 40 x 40 m test field: a wall x 5..35 at y 22..23 (already padded); target T = (20.25, 20.25)
FIELD = (0.0, 0.0, 40.0, 60.0)
WALL = (5.0, 22.0, 35.0, 23.0)
T0 = (20.25, 20.25)


class PlanTest(unittest.TestCase):
    """1-4: the walkable plan of the real site, seg_free, floods, smoothed paths."""

    @classmethod
    def setUpClass(cls):
        cls.g = SA.site_grid()

    def test_1_blocked_and_free_cells(self):
        g = self.g
        self.assertEqual((g.nx, g.ny), (264, 168))
        blocked = {"column C(72, 28)": (72.0, 28.0), "column C(104, 49)": (104.1, 49.1),
                   "store": (12.0, 21.2), "pipes": (36.0, 13.25), "core": (107.0, 51.0),
                   "pit": (55.0, 9.0), "hoarding south": (60.0, 0.0),
                   "hoarding west": (0.0, 36.0), "hoarding east": (120.0, 36.0),
                   "hoarding north": (60.0, 72.0), "west infill wall": (72.0, 31.0),
                   "barracks": (10.0, 55.0)}
        free = {"gate gap": (28.0, 0.0), "zebra": (43.0, 21.0), "footpath": (60.0, 58.0),
                "scaffold": (90.2, 27.2), "building bay": (92.0, 38.5),
                "west face above the infill": (72.0, 45.0), "south road": (60.0, 21.0),
                "outside the hoarding": (60.0, -3.0)}
        for name, p in blocked.items():
            self.assertFalse(g.is_free(*p), name)
        for name, p in free.items():
            self.assertTrue(g.is_free(*p), name)
        self.assertGreater(g.n_free, 0.85 * g.nx * g.ny)

    def test_2_seg_free_matches_sampling(self):
        g, rnd = self.g, random.Random(7)
        n_hit = 0
        for _ in range(200):
            a = (rnd.uniform(-5, 125), rnd.uniform(-5, 77))
            ang, L = rnd.uniform(-math.pi, math.pi), rnd.uniform(0.5, 25.0)
            b = (a[0] + L * math.cos(ang), a[1] + L * math.sin(ang))
            exact = g.seg_free(a, b)
            brute = not any(_inside(p, r, 0.0) for p in _sample(a, b, 0.05) for r in g.rects)
            if exact != brute:                       # a graze thinner than 5 cm: look closer
                brute = not any(_inside(p, r, 0.0) for p in _sample(a, b, 0.001) for r in g.rects)
            self.assertEqual(exact, brute, (a, b))
            n_hit += not exact
        self.assertGreater(n_hit, 20)                # the sample does cross obstacles

    @unittest.skipUnless(SA.HAVE_SCIPY, "scipy not installed")
    def test_3_scipy_flood_equals_python(self):
        g = self.g
        for p in ((43.0, 21.0), (92.0, 45.5), (5.0, 60.0)):
            k = g.snap(*p)
            a, b = g.flood(k), g.flood_py(k)
            fin = [i for i in range(len(b)) if math.isfinite(b[i])]
            self.assertEqual(sum(1 for v in a if math.isfinite(v)), len(fin))
            self.assertLess(max(abs(a[i] - b[i]) for i in fin), 1e-6)
            lim_a, lim_b = g.flood(k, limit=20.0), g.flood_py(k, limit=20.0)
            fa = {i for i in range(len(lim_a)) if math.isfinite(lim_a[i])}
            self.assertEqual(fa, {i for i in range(len(lim_b)) if math.isfinite(lim_b[i])})
            self.assertTrue(all(lim_a[i] <= 20.0 + 1e-9 for i in fa))

    def test_4_smoothed_paths_stay_out(self):
        g, rnd = self.g, random.Random(11)
        free = [k for k in range(g.nx * g.ny) if g.free[k]]
        done = 0
        while done < 50:
            ka, kb = rnd.choice(free), rnd.choice(free)
            dist = g.flood(kb)
            if not math.isfinite(dist[ka]) or ka == kb:
                continue
            a, b = g.centre(ka), g.centre(kb)
            pts = g.route(dist, a, ka, b)
            self.assertEqual((pts[0], pts[-1]), (a, b))
            for p, q in zip(pts, pts[1:]):
                for s in _sample(p, q, 0.1):
                    for r in g.rects:
                        self.assertFalse(_inside(s, r), (a, b, s, r))
            self.assertLessEqual(SA.plen(pts), float(dist[ka]) + 0.1)
            done += 1


class StubCase(unittest.TestCase):
    """5-10 on a 40 x 60 m field with one wall (a stub world, no proxsim run)."""

    def make(self, specs, driven="drv", fallen=(), cfg=None, target=T0, rects=(WALL,)):
        self.g = SA.SiteGrid(rects=list(rects), bounds=FIELD)
        scen = SimpleNamespace(workers=specs)
        world = StubWorld(specs, fallen)
        dw = world.workers[driven]
        dw.x, dw.y = target
        ast = SA.AssistStepper(scen, driven, DT, grid=self.g, cfg=cfg)
        return ast, world

    def run_ticks(self, ast, world, t0, t1, fallen, rec=None):
        t = t0
        while t < t1 - 1e-9:
            st = {w: dict(h) for w, h in ast.h.items()}
            b = ast.tick(t, world, fallen(t) if callable(fallen) else fallen)
            if rec is not None:
                rec.append((t, b, st, {w: dict(h) for w, h in ast.h.items()},
                            {w: (k.x, k.y) for w, k in world.workers.items()}))
            world.step(t)
            t = round(t + DT, 6)
        return t

    def field_specs(self):
        return [_spec("drv", *T0), _spec("w-a", 20.25, 25.25),      # 5 m straight, ~30 m walk
                _spec("w-b", 8.25, 20.25),                          # 12 m in the open
                _spec("w-c", 20.25, 6.25),                          # 14 m in the open
                _spec("w-f", 21.25, 20.25),                         # 1 m, fallen
                _spec("w-g", 20.25, 59.0)]                          # 39 m straight, > 40 walk

    def test_5_selection_by_walking_distance(self):
        ast, world = self.make(self.field_specs(), fallen=("w-f",))
        b = ast.tick(0.0, world, True)
        ids = [ast.ids[r[0]] for r in b["h"]]
        self.assertEqual(sorted(ids), ["w-b", "w-c"])       # not w-a (5 m straight, 30 walk)
        self.assertNotIn("why", b)
        k_a = self.g.snap(20.25, 25.25)
        self.assertGreater(float(ast.flood[k_a]), 25.0)
        # w-a alone is picked (30 m walk <= 40); w-g alone is not (> 40 m walk)
        ast, world = self.make([_spec("drv", *T0), _spec("w-a", 20.25, 25.25),
                                _spec("w-g", 20.25, 59.0)])
        b = ast.tick(0.0, world, True)
        self.assertEqual([ast.ids[r[0]] for r in b["h"]], ["w-a"])
        rec = ast.episodes()[0]["helpers"][0]
        self.assertGreater(rec["walk_m"], 25.0)
        self.assertAlmostEqual(rec["straight_m"], 5.0, places=1)
        ast, world = self.make([_spec("drv", *T0), _spec("w-g", 20.25, 59.0)])
        b = ast.tick(0.0, world, True)
        self.assertEqual((b["h"], b["why"], b["down"]), ([], "radius", 1))
        # ties by id (n = 1): two helpers at the same walking distance
        ast, world = self.make([_spec("drv", *T0), _spec("w-z", 8.25, 20.25),
                                _spec("w-y", 32.25, 20.25)], cfg=dict(n=1))
        b = ast.tick(0.0, world, True)
        self.assertEqual([ast.ids[r[0]] for r in b["h"]], ["w-y"])
        # the target inside an obstacle (no free cell within 2 m): no route
        ast, world = self.make([_spec("drv", 20.0, 22.5), _spec("w-b", 8.25, 20.25)],
                               target=(20.0, 22.5), rects=[(5.0, 19.0, 35.0, 26.0)])
        b = ast.tick(0.0, world, True)
        self.assertEqual((b["h"], b["why"]), ([], "route"))
        # the driven worker is never a helper, even next to the target
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 8.25, 20.25)])
        b = ast.tick(0.0, world, True)
        self.assertEqual([ast.ids[r[0]] for r in b["h"]], ["w-b"])

    def test_6_7_stop_points_and_speed(self):
        specs = [_spec("drv", *T0), _spec("w-b", 8.25, 20.25), _spec("w-b2", 8.25, 21.25)]
        ast, world = self.make(specs)
        rec = []
        self.run_ticks(ast, world, 0.0, 15.0, True, rec)
        for wid in ("w-b", "w-b2"):
            ss = [(0.0, "going")] + [(r[3][wid]["s"], r[3][wid]["st"]) for r in rec
                                     if wid in r[3]]
            v = [(b[0] - a[0]) / DT for a, b in zip(ss, ss[1:])]       # arc speed per tick
            acc = [(b - a) / DT for a, b in zip([0.0] + v, v)]
            self.assertLessEqual(max(v), 1.6 + 1e-6)
            self.assertLessEqual(max(acc), 1.2 + 1e-6)
            k_arr = next(i for i, (_s, st) in enumerate(ss) if st == "arrived")
            self.assertTrue(all(x == 0.0 for x in v[k_arr:]))         # 0 once there
            self.assertTrue(all(st == "arrived" for _s, st in ss[k_arr:]))
        p1, p2 = (world.workers[w] for w in ("w-b", "w-b2"))
        for p in (p1, p2):
            self.assertAlmostEqual(math.hypot(p.x - T0[0], p.y - T0[1]), 1.2, delta=0.05)
        self.assertGreaterEqual(math.hypot(p1.x - p2.x, p1.y - p2.y), 0.8)
        b = rec[-1][1]
        self.assertEqual([r[1] for r in b["h"]], [1, 1])                 # both arrived
        self.assertEqual([(r[2], r[4]) for r in b["h"]], [(0, 0), (0, 0)])
        s = ast.summary()
        self.assertEqual([h["state"] for h in s["helpers"]], ["arrived", "arrived"])
        self.assertEqual(s["target"], dict(worker="drv", x=20.25, y=20.25))

    def test_8_return_rejoins_the_script(self):
        # w-b walks south (8.25, 20.25) -> (8.25, 10) over 40 s; w-c's script ends at t = 5 s
        specs = [_spec("drv", *T0), _walker("w-b", (0, 8.25, 20.25), (40, 8.25, 10.0)),
                 _walker("w-c", (0, 20.25, 4.25), (5, 20.25, 6.25))]
        orig = {s.id: s.path for s in specs}
        ast, world = self.make(specs)
        rec = []
        self.run_ticks(ast, world, 0.0, 30.0, lambda t: 1.0 <= t < 12.0, rec)
        for wid in ("w-b", "w-c"):
            self.assertIs(specs[[s.id for s in specs].index(wid)].path, orig[wid])
            k_back = next(i for i, r in enumerate(rec) if wid in r[2] and wid not in r[3])
            t_b = rec[k_back][0]
            goal = rec[k_back][2][wid]["pts"][-1]           # where the return walk ended
            sx, sy = SA.path_pos(orig[wid], t_b + DT)
            self.assertLess(math.hypot(sx - goal[0], sy - goal[1]), 0.05, wid)
            steps = [math.hypot(b[4][wid][0] - a[4][wid][0], b[4][wid][1] - a[4][wid][1]) / DT
                     for a, b in zip(rec, rec[1:])]
            self.assertLessEqual(max(steps), 1.6 + 1e-6)    # no teleport anywhere
        ep = ast.episodes()[0]
        self.assertEqual(ep["t_clear"], 12)
        self.assertTrue(all(h["t_back"] is not None and h["t_arrive"] is not None
                            for h in ep["helpers"]))
        wc = world.workers["w-c"]
        self.assertAlmostEqual(wc.x, 20.25, places=6)        # the final spot of an ended script
        self.assertAlmostEqual(wc.y, 6.25, places=6)
        self.assertIsNone(rec[-1][1])                        # everybody back: no block

    def test_9_refall_picks_a_returning_helper(self):
        specs = [_spec("drv", *T0), _spec("w-b", 8.25, 20.25)]
        ast, world = self.make(specs)
        fall = lambda t: t < 10.0 or 11.0 <= t                # noqa: E731
        rec = []
        self.run_ticks(ast, world, 0.0, 12.0, fall, rec)
        states = [(r[0], r[1]["ep"], r[1]["h"][0][1]) for r in rec if r[1] and r[1]["h"]]
        self.assertIn(2, [s[2] for s in states if s[1] == 1])        # returning in episode 1
        self.assertIn((2, 0), [s[1:] for s in states])               # going again, episode 2
        self.assertEqual(states[-1][1], 2)
        eps = ast.episodes()
        self.assertEqual([e["ep"] for e in eps], [1, 2])
        self.assertIsNone(eps[0]["helpers"][0]["t_back"])
        self.assertEqual(eps[1]["helpers"][0]["worker"], "w-b")

    def test_10_frame_block(self):
        specs = [_spec("drv", *T0), _spec("w-c", 20.25, 6.25), _spec("w-b", 8.25, 20.25)]
        ast, world = self.make(specs)
        self.assertIsNone(ast.tick(0.0, world, False))              # no episode: no block
        self.assertIsNone(ast.summary())
        world.step(0.0)
        b = ast.tick(0.05, world, True)
        self.assertEqual(list(b), ["ep", "to", "x", "y", "down", "h"])
        self.assertEqual((b["ep"], b["to"], b["x"], b["y"], b["down"]), (1, 0, 20.25, 20.25, 1))
        self.assertEqual([r[0] for r in b["h"]], [1, 2])             # sorted by worker index
        for r in b["h"]:
            self.assertEqual(len(r), len(SA.COLS))
            self.assertEqual(r[1], SA.STATES.index("going"))
            for v in r[2:]:
                self.assertEqual(v, round(v, 1))
            self.assertAlmostEqual(r[4], r[2] / 1.6, delta=0.06)
        self.assertAlmostEqual(b["h"][0][3], 14.0, delta=0.05)
        m = SA.meta_block()
        self.assertEqual(m["cols"], ["worker", "state", "rem_m", "dist_m", "eta_s"])
        self.assertEqual(m["states"], ["going", "arrived", "returning"])
        self.assertEqual((m["radius_m"], m["n"], m["hurry_mps"], m["stop_m"]), (40.0, 2, 1.6, 1.2))
        self.assertIn("UWB", m["note"])
        s = ast.summary()
        self.assertEqual(set(s), {"ep", "down", "radius_m", "why", "target", "helpers"})
        self.assertEqual(set(s["helpers"][0]), {"worker", "index", "state", "rem_m", "dist_m",
                                                "eta_s"})


class StubVehicle:
    """What machine_shapes reads of a world._Vehicle: truth() with the body pose, no load."""

    def __init__(self, x, y, heading=0.0, length=5.6, width=2.4):
        self.x, self.y, self.heading, self.length, self.width = x, y, heading, length, width

    def truth(self):
        return SimpleNamespace(x=self.x, y=self.y, heading=self.heading, length=self.length,
                               width=self.width, load_x=None, load_y=None)


# a 4 m corridor y 18..22 from x 5 to 35 (the wall above, a block below); T0 lies in it
CORRIDOR = (WALL, (5.0, 0.0, 35.0, 18.0))


class MachineCase(unittest.TestCase):
    """12-14: a machine in the plan and in the way of a walk (stub machines on the test field)."""

    KEEP = 0.3 + SA.ASSIST["guard_m"]                      # body radius + guard
    make = StubCase.make

    def walk(self, ast, world, t1, on_tick=None):
        """Fallen from 0 to t1; per tick (t, block, helper states, positions at t, machines at
        t). on_tick(t) may move a machine before the tick."""
        rec, t = [], 0.0
        while t < t1 - 1e-9:
            if on_tick:
                on_tick(t)
            b = ast.tick(t, world, True)
            rec.append((t, b, {w: dict(h) for w, h in ast.h.items()},
                        {w: (k.x, k.y) for w, k in world.workers.items()},
                        SA.machine_shapes(world)))
            world.step(t)
            t = round(t + DT, 6)
        return rec

    def steps_ok(self, rec, wid):
        """No step faster than 1.6 m/s (no teleport)."""
        for a, b in zip(rec, rec[1:]):
            v = math.hypot(b[3][wid][0] - a[3][wid][0], b[3][wid][1] - a[3][wid][1]) / DT
            self.assertLessEqual(v, 1.6 + 1e-6, (wid, b[0]))

    def test_12_plan_round_a_stopped_machine(self):
        mach = StubVehicle(14.0, 20.25)                     # body x 11.2..16.8, y 19.05..21.45
        sh = SA.machine_shapes(SimpleNamespace(vehicles={"m": mach}))
        for a, b in zip(SA.machine_rects(sh, 1.0)[0], (10.2, 18.05, 17.8, 22.45)):
            self.assertAlmostEqual(a, b)
        # without the machine in the plan the walk is the straight line through its body
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 8.25, 20.25)])
        rec = self.walk(ast, world, 12.0)
        self.assertEqual(min(SA.machine_dist(sh, *r[3]["w-b"]) for r in rec), 0.0)
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 8.25, 20.25)])
        world.vehicles = {"m": mach}
        rec = self.walk(ast, world, 20.0)
        d = [SA.machine_dist(r[4], *r[3]["w-b"]) for r in rec]
        self.assertGreaterEqual(min(d), SA.ASSIST["mach_pad_m"] - 0.05)  # round it, 1 m clear
        self.assertEqual(rec[-1][2]["w-b"]["st"], "arrived")
        p = world.workers["w-b"]
        self.assertAlmostEqual(math.hypot(p.x - T0[0], p.y - T0[1]), 1.2, delta=0.05)
        self.steps_ok(rec, "w-b")
        # walk_m = the walk planned at the pick to the stop point (= what the helper walked)
        h = ast.episodes()[0]["helpers"][0]
        walked = sum(math.hypot(b[3]["w-b"][0] - a[3]["w-b"][0], b[3]["w-b"][1] - a[3]["w-b"][1])
                     for a, b in zip(rec, rec[1:]))
        self.assertAlmostEqual(h["walk_m"], round(SA.plen(rec[0][2]["w-b"]["pts"]), 1))
        self.assertAlmostEqual(h["walk_m"], walked, delta=0.1)
        self.assertGreater(h["walk_m"], 12.0)               # a detour: straight it is 10.8 m
        avg = h["walk_m"] / (h["t_arrive"] - h["t_start"])
        self.assertLessEqual(avg, 1.6)

    def test_13_machine_drives_into_the_way(self):
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 2.25, 20.25)])
        mach = StubVehicle(30.0, 50.0)                      # far away, north of the wall
        world.vehicles = {"m": mach}

        def move(t):
            if abs(t - 3.0) < 1e-9:                         # parks across the helper's line
                mach.x, mach.y, mach.heading = 11.0, 20.25, math.pi / 2
        rec = self.walk(ast, world, 25.0, move)
        self.assertGreaterEqual(len([x for x in ast.timing_ms if x[1] == "reroute"]), 1)
        self.assertGreaterEqual(min(SA.machine_dist(r[4], *r[3]["w-b"]) for r in rec), self.KEEP)
        self.assertEqual(rec[-1][2]["w-b"]["st"], "arrived")
        p = world.workers["w-b"]
        self.assertAlmostEqual(math.hypot(p.x - T0[0], p.y - T0[1]), 1.2, delta=0.05)
        self.steps_ok(rec, "w-b")

    def test_14_no_way_round_waits_or_stops_short(self):
        # the machine blocks the corridor ahead: the helper waits, then goes when it drives off
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 2.25, 20.25)], rects=CORRIDOR)
        mach = StubVehicle(30.0, 50.0, length=2.0, width=2.0)
        world.vehicles = {"m": mach}

        def move(t):
            if abs(t - 2.0) < 1e-9:
                mach.x, mach.y = 12.0, 20.0                 # body x 11..13 across the corridor
            if abs(t - 8.0) < 1e-9:
                mach.x, mach.y = 30.0, 50.0
        rec = self.walk(ast, world, 25.0, move)
        self.assertGreaterEqual(min(SA.machine_dist(r[4], *r[3]["w-b"]) for r in rec), self.KEEP)
        held = [r[3]["w-b"] for r in rec if 5.0 <= r[0] < 8.0]
        self.assertEqual(len(set(held)), 1)                 # waited in place, still going
        self.assertTrue(all(r[2]["w-b"]["st"] == "going" for r in rec if r[0] < 8.0))
        n_re = len([x for x in ast.timing_ms if x[1] == "reroute"])
        self.assertTrue(1 <= n_re <= 10, n_re)               # at most every 0.5 s
        self.assertEqual(rec[-1][2]["w-b"]["st"], "arrived")
        p = world.workers["w-b"]
        self.assertAlmostEqual(math.hypot(p.x - T0[0], p.y - T0[1]), 1.2, delta=0.05)
        self.steps_ok(rec, "w-b")
        # the machine parks in the last metres: the helper stops there ("with you")
        ast, world = self.make([_spec("drv", *T0), _spec("w-b", 2.25, 20.25)], rects=CORRIDOR)
        mach = StubVehicle(30.0, 50.0, length=2.0, width=2.0)
        world.vehicles = {"m": mach}

        def park(t):
            h, w = ast.h.get("w-b"), world.workers["w-b"]
            if h and h["st"] == "going" and h["L"] - h["s"] <= 2.6 and mach.y > 40.0:
                mach.x, mach.y = w.x + 1.6, 20.25           # body from 0.6 m ahead of it
        rec = self.walk(ast, world, 20.0, park)
        k = next(i for i, r in enumerate(rec) if r[2]["w-b"]["st"] == "arrived")
        at = rec[k][3]["w-b"]
        self.assertTrue(all(r[3]["w-b"] == at for r in rec[k + 1:]))
        self.assertGreater(math.hypot(at[0] - T0[0], at[1] - T0[1]), 2.0)   # short of 1.2 m
        self.assertGreaterEqual(min(SA.machine_dist(r[4], *r[3]["w-b"]) for r in rec), self.KEEP)
        self.assertEqual(rec[-1][1]["h"][0][1:3], [SA.STATES.index("arrived"), 0])
        self.assertIsNotNone(ast.episodes()[0]["helpers"][0]["t_arrive"])
        self.assertEqual(ast.summary()["helpers"][0]["state"], "arrived")


class IntegrationTest(unittest.TestCase):
    """11: a real proxsim run of construction_site with server.DriveStepper on arm-09 (manual
    1.3 m/s, Fall (test) 6-20 s, 40 s) under export3d.Capture, against the same drive without
    the help walk."""

    @classmethod
    def setUpClass(cls):
        import server as S
        if S.PROXSIM_ERR:
            raise unittest.SkipTest("proxsim not importable: " + S.PROXSIM_ERR)
        cls.S = S
        cls.with_assist = cls.drive(True)
        cls.plain = cls.drive(False)

    @classmethod
    def drive(cls, assist: bool):
        S = cls.S
        s = S.validate_settings({"base": "construction_site", "duration": 40,
                                 "worker": {"index": 8}}, bases={**S.BASES, **S.DRIVE_BASES})
        scen, health, run_kw, warnings, info = S.build_scenario(s)
        wi = info["worker_index"]
        pts = S.prepare_drive_worker(scen, wi, "path", warnings)
        w = scen.workers[wi]
        ctl = S.DriveControl("path")
        ast = SA.AssistStepper(scen, w.id, scen.dt) if assist else None
        box, blocks = {}, {}

        def on_tick(t, decs, hs):
            cap = box["cap"]
            if "st" not in box:
                box["st"] = S.DriveStepper(w, pts, "path", lambda n: None, ctl, scen.dt,
                                           cap.world.P["fall_duration"])
            ctl.set(dict(dir=None, mode=None, speed=1.3, fall_test=6.0 <= t < 20.0))
            box["st"].tick(t, cap.world.workers[w.id], time.monotonic())
            if ast is not None:
                b = ast.tick(t, cap.world, box["st"].fallen)
                if b is not None:
                    blocks[round(float(t), 2)] = b
        with S.E.Capture() as cap:
            box["cap"] = cap
            log = S.SIMMOD.run(scen, seed=0, health=health, on_tick=on_tick, **run_kw)
        orig = dict(ast.orig) if ast else None
        if ast is not None:
            ast.finish()
        return dict(log=log, cap=cap, blocks=blocks, ast=ast, scen=scen, orig=orig, wid=w.id)

    def test_11_states_speeds_obstacles_no_side_effects(self):
        r, p = self.with_assist, self.plain
        ast, blocks = r["ast"], r["blocks"]
        wids = r["log"].worker_ids
        seq: dict = {}
        for t in sorted(blocks):
            for row in blocks[t]["h"]:
                st = SA.STATES[row[1]]
                lst = seq.setdefault(wids[row[0]], [])
                if not lst or lst[-1] != st:
                    lst.append(st)
        self.assertEqual(len(seq), 2, seq)
        for wid, lst in seq.items():
            self.assertEqual(lst, ["going", "arrived", "returning"], wid)
        eps = ast.episodes()
        self.assertEqual(len(eps), 1)
        self.assertTrue(all(h["t_back"] is not None for h in eps[0]["helpers"]))   # gone
        self.assertLess(max(blocks), 39.0)                   # no block once all are back
        helpers = set(seq)
        truths = r["cap"].truths
        rects3 = SA.site_obstacles(0.3)
        in_help = {wid: {t for t in blocks if any(wids[row[0]] == wid for row in blocks[t]["h"])}
                   for wid in helpers}
        for k in range(1, len(truths)):
            t = round(float(truths[k][0]), 2)
            for wid in wids:
                if wid == r["wid"]:
                    continue
                a, b = truths[k - 1][1][wid], truths[k][1][wid]
                v = math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05
                self.assertLessEqual(v, 1.6 + 0.05, (wid, t))
                if wid in helpers and t in in_help[wid]:
                    for rr in rects3:
                        self.assertFalse(_inside(b[:2], rr), (wid, t, rr))
        # workers never picked move exactly as in the run without the help walk
        for wid in wids:
            if wid in helpers or wid == r["wid"]:
                continue
            for k in range(len(truths)):
                self.assertEqual(truths[k][1][wid][:2], p["cap"].truths[k][1][wid][:2], wid)
        for wid in helpers:                                  # the script is back for the export
            spec = next(w for w in r["scen"].workers if w.id == wid)
            self.assertIs(spec.path, r["orig"][wid])
        # the driven worker's own walk is the same in both runs
        self.assertEqual([tr[1][r["wid"]][:2] for tr in truths],
                         [tr[1][r["wid"]][:2] for tr in p["cap"].truths])
        self.assertLess(max(ms for _t, _w, ms in ast.timing_ms), 200.0)


class MachineIntegrationTest(unittest.TestCase):
    """15: a real proxsim run (the review's case): arm-09 in keys mode walks east along y = 16
    and falls by the pit (Fall (test) 14-40 s) while the backhoe digs at the pit's east edge
    (STOP). The nearest helper's shortest walk passes the digging backhoe: it must walk round it
    (no collision, metrics.collision false), and still arrive."""

    WPS = [(47.0, 16.0), (69.5, 16.0), (69.5, 13.5)]

    def test_15_helpers_walk_round_the_digging_backhoe(self):
        import server as S
        if S.PROXSIM_ERR:
            self.skipTest("proxsim not importable: " + S.PROXSIM_ERR)
        s = S.validate_settings({"base": "construction_site", "duration": 36,
                                 "worker": {"index": 8}}, bases={**S.BASES, **S.DRIVE_BASES})
        scen, health, run_kw, warnings, info = S.build_scenario(s)
        pts = S.prepare_drive_worker(scen, 8, "keys", warnings)
        w = scen.workers[8]
        ctl = S.DriveControl("keys")
        ast = SA.AssistStepper(scen, w.id, scen.dt)
        box, blocks = {"i": 0}, {}

        def on_tick(t, decs, hs):
            cap = box["cap"]
            if "st" not in box:
                box["st"] = S.DriveStepper(w, pts, "keys", lambda n: None, ctl, scen.dt,
                                           cap.world.P["fall_duration"])
            st, wps = box["st"], self.WPS
            while box["i"] < len(wps) and math.hypot(wps[box["i"]][0] - st.x,
                                                     wps[box["i"]][1] - st.y) < 0.15:
                box["i"] += 1
            ft = 14.0 <= t < 40.0
            if box["i"] < len(wps):
                dx, dy = wps[box["i"]][0] - st.x, wps[box["i"]][1] - st.y
                d = math.hypot(dx, dy)
                ctl.set(dict(dir=[dx / d, dy / d], mode=None, speed=min(2.5, max(0.3, d * 2)),
                             fall_test=ft))
            else:
                ctl.set(dict(dir=None, mode=None, speed=None, fall_test=ft))
            st.tick(t, cap.world.workers[w.id], time.monotonic())
            b = ast.tick(t, cap.world, st.fallen)
            if b is not None:
                blocks[round(float(t), 2)] = b
        with S.E.Capture() as cap:
            box["cap"] = cap
            log = S.SIMMOD.run(scen, seed=0, health=health, on_tick=on_tick, **run_kw)
        ast.finish()
        m = S.E.metrics_dict(log)
        self.assertFalse(m["collision"])
        wids, i = log.worker_ids, log.vehicle_ids.index("backhoe-1")
        ep = ast.episodes()[0]
        helpers = [h["worker"] for h in ep["helpers"]]
        self.assertIn("arm-10", helpers)                     # the one whose way passes the backhoe
        j = wids.index("arm-10")
        self.assertGreater(float(np.nanmin(log.clear[:, i, j])), 0.3)
        self.assertTrue(all(h["t_arrive"] is not None for h in ep["helpers"]))


if __name__ == "__main__":
    unittest.main(verbosity=2)
