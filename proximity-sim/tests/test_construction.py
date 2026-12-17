"""Construction site (site_construction.py): layout, machines with work stops, crowd-located anchors,
the site map and the 3D export. One lean construction run is shared by the run-based tests."""
import dataclasses
import functools
import json
import math
import os
import time
import unittest
from pathlib import Path

import numpy as np

from proxsim import site_construction as SC
from proxsim.params import P, TASK_TOOL, vehicle_class_of
from proxsim.params_radio import PARAMS as RP
from proxsim.radio import Radio
from proxsim.scenarios import SCENARIOS, VARIANTS
from proxsim.sim import run
from proxsim.sitemap import SiteMapper, two_sigma_major
from proxsim.export3d import _round_text
from proxsim.tracking import MapBuilder, MapEstimate, NodeEstimate
from proxsim.types import AnchorSpec, RangeMeas, WorkerSpec
from proxsim.world import World, task_tool_pose

DATA = Path(__file__).resolve().parents[2] / "proximity-3d" / "data"


@functools.lru_cache(maxsize=None)
def site_run(seed: int = 0):
    """The construction run every run-based test reads (lean: no viz frames)."""
    return run("construction_site", seed=seed, lean=True)


class TestLayout(unittest.TestCase):
    def test_registered_and_fast(self):
        self.assertIn("construction_site", SCENARIOS)
        self.assertEqual(VARIANTS["construction_site"][0][0], "construction_site")
        t0 = time.perf_counter()
        scen, health = SCENARIOS["construction_site"]()
        self.assertLess(time.perf_counter() - t0, 1.0)
        self.assertEqual(len(scen.workers), 16)
        self.assertEqual([v.kind for v in scen.vehicles], ["backhoe_loader", "wrecking_crane"])
        self.assertEqual(sum(a.known for a in scen.anchors), 14)
        self.assertEqual(sum(not a.known for a in scen.anchors), 5)
        self.assertEqual(scen.meta["overrides"]["map.wk_check_hz"], 1.0)
        self.assertEqual(scen.meta["theme"], "construction")
        self.assertTrue(hasattr(health, "get"))

    def test_fallback_all_anchors_surveyed(self):
        scen, _ = SC.construction_site(crowd_anchors=False)
        self.assertTrue(all(a.known for a in scen.anchors))
        self.assertFalse(scen.meta["crowd_anchors"])

    def test_crew_subsets_same_routes(self):
        full = {w.id: w.path for w in SC.construction_site()[0].workers}
        for n in (4, 8):
            wks = SC.construction_site(crew=n)[0].workers
            self.assertEqual(len(wks), n)
            for w in wks:
                self.assertEqual(w.path, full[w.id])
        with self.assertRaises(ValueError):
            SC.construction_site(crew=5)

    def test_walks_respect_the_site(self):
        scen, _ = SC.construction_site()
        probs = [p for w in scen.workers for p in SC.walk_problems(w)]
        self.assertEqual(probs, [])
        for w in scen.workers:
            self.assertLessEqual(w.path[-1][0], scen.duration + 1e-9)
            self.assertIsNotNone(w.role)
            self.assertIn("/", w.look)

    def test_walk_check_catches_a_bad_route(self):
        bad = WorkerSpec("x", [(0.0, 50.0, 9.0), (10.0, 62.0, 9.0)])        # through the pit
        self.assertTrue(any("pit" in p for p in SC.walk_problems(bad)))
        road = WorkerSpec("y", [(0.0, 60.0, 21.0), (5.0, 66.0, 21.0)])      # along the south road
        self.assertTrue(any("south road" in p for p in SC.walk_problems(road)))

    def test_site_contract(self):
        site = SC.SITE
        self.assertEqual(site["v"], 1)
        kinds = {f["kind"] for f in site["features"]}
        need = {"guard_booth", "gate", "barracks", "container20", "container40",
                "container_office", "open_shed", "sand_pile", "rebar_bundles", "pipe_stack", "pit",
                "spoil_heap", "rc_frame", "stair_core", "scaffold"}
        self.assertTrue(need <= kinds, need - kinds)
        self.assertEqual(site["privacy"], [[2, 50, 34, 70]])
        self.assertEqual(set(site["anchor_hosts"]), {a[0] for a in SC.ANCHORS})
        hosts = {"container", "booth", "mast", "pole", "post", "scaffold", "column", "core",
                 "hoarding", "shed"}
        self.assertTrue({h["host"] for h in site["anchor_hosts"].values()} <= hosts)
        json.dumps(site, allow_nan=False)                       # plain JSON

    def test_border_anchors_at_the_corners(self):
        known = {a[0]: (a[1], a[2]) for a in SC.ANCHORS if a[3]}
        x0, y0, x1, y1 = SC.SITE["hoarding"]["rect"]
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]         # counter-clockwise
        self.assertEqual(SC.SITE["border_anchors"], SC.BORDER_ANCHORS)
        self.assertEqual(len(SC.BORDER_ANCHORS), 4)
        for aid, (cx, cy) in zip(SC.BORDER_ANCHORS, corners):
            self.assertIn(aid, known)                            # surveyed
            self.assertLess(math.hypot(known[aid][0] - cx, known[aid][1] - cy), 1.0, aid)
            self.assertEqual(SC.SITE["anchor_hosts"][aid]["host"], "mast")
        for aid, (x, y) in known.items():                        # every surveyed anchor on the border
            edge = min(x - x0, x1 - x, y - y0, y1 - y)
            self.assertTrue(0.0 <= edge <= 0.6, (aid, x, y))
            self.assertGreaterEqual(SC.SITE["anchor_hosts"][aid]["h"], 2.5)
        gx0, _, gx1, _ = SC.SITE["hoarding"]["gaps"][0]
        self.assertFalse(any(gx0 <= x <= gx1 and y < 1.0 for x, y in known.values()))   # not in the gate

    def test_crowd_anchors_at_the_work_area_centres(self):
        crowd = {a[0]: (a[1], a[2]) for a in SC.ANCHORS if not a[3]}
        zones = {z["id"]: z["rect"] for z in SC.SITE["zones"]}
        self.assertEqual(set(SC.WORK_AREA_ANCHORS.values()), set(crowd))
        for zid, aid in SC.WORK_AREA_ANCHORS.items():
            x, y = crowd[aid]
            zx0, zy0, zx1, zy1 = zones[zid]
            self.assertTrue(zx0 <= x <= zx1 and zy0 <= y <= zy1, (zid, aid))
        rects = SC.blocking_rects()
        for aid, (x, y) in crowd.items():
            for fid, (rx0, ry0, rx1, ry1) in rects:               # never inside a blocking feature
                self.assertFalse(rx0 < x < rx1 and ry0 < y < ry1, (aid, fid))
            for cx, cy in SC.column_centres():                    # a column face, not its core
                self.assertFalse(abs(x - cx) < 0.29 and abs(y - cy) < 0.29, (aid, cx, cy))
            for px0, py0, px1, py1 in SC.SITE["privacy"]:         # never in the camp
                self.assertFalse(px0 <= x <= px1 and py0 <= y <= py1, aid)

    def test_anchor_coverage(self):
        cov = SC.anchor_coverage()
        self.assertEqual(cov["max_range"], 40.0)                 # uwb_twr.max_range, not raised
        self.assertGreaterEqual(cov["min_all"], 3, cov)          # every walked cell: >= 3 in range
        self.assertGreater(cov["below3_surveyed"], 0)            # ... some only with crowd anchors
        # 4 corners alone cannot cover the site (centre to corner 70 m > 40 m)
        corners_only = [a for a in SC.ANCHORS if a[0] in SC.BORDER_ANCHORS]
        cx, cy = 60.0, 36.0
        self.assertFalse(any(math.hypot(a[1] - cx, a[2] - cy) <= 40.0 for a in corners_only))


class TestMachines(unittest.TestCase):
    def test_classes(self):
        scen, _ = SC.construction_site()
        for v in scen.vehicles:
            self.assertEqual(vehicle_class_of(v), v.kind)
            row = P.VEHICLE_CLASSES[v.kind]
            self.assertAlmostEqual(v.v_cruise, row["v_cruise"])
        crane = scen.vehicles[1]
        self.assertAlmostEqual(crane.pendulum_L, P.CRANE_PENDULUM_L)
        self.assertEqual(len(crane.receivers), 3)

    def test_task_tool_pose(self):
        a, b, c = task_tool_pose("drive", 0.0, 0.0)
        self.assertEqual((a, b, c), (TASK_TOOL["drive"]["a"], TASK_TOOL["drive"]["b"], 0.0))
        cyc = TASK_TOOL["dig"]["cycle_s"]
        self.assertAlmostEqual(task_tool_pose("dig", 0.30 * cyc, 16.0)[0], 1.0)
        self.assertAlmostEqual(task_tool_pose("dig", 0.55 * cyc, 16.0)[1], 1.0)
        self.assertAlmostEqual(task_tool_pose("dig", 0.0, 16.0)[2], 0.0)
        self.assertAlmostEqual(task_tool_pose("dig", 8.0, 16.0)[2], 1.0)      # stabilisers down

    def _world(self):
        scen, _ = SC.construction_site(crew=4)
        return World(scen, np.random.default_rng(0))

    def test_dig_dwell_then_drive(self):
        w = self._world()
        tr = w.step(0.05)
        bh = tr.vehicles["backhoe-1"]
        self.assertEqual(bh.task, "dig")
        self.assertEqual(bh.v, 0.0)
        t = 0.05
        while t < SC.DIG_DWELL + 3.0:
            tr = w.step(0.05)
            t += 0.05
        bh = tr.vehicles["backhoe-1"]
        self.assertEqual(bh.task, "drive")
        self.assertGreater(bh.v, 0.0)
        self.assertGreater(bh.s, 0.5)

    def test_stop_freezes_the_dig_slow_does_not(self):
        w = self._world()
        for _ in range(60):                                      # 3 s of digging
            w.step(0.05)
        frozen = []
        for _ in range(100):                                     # 5 s of STOP
            tr = w.step(0.05, {"backhoe-1": "STOP"})
            frozen.append((tr.vehicles["backhoe-1"].tool_a, tr.vehicles["backhoe-1"].tool_b))
        late = frozen[20:]                                       # after the actuator delay
        self.assertTrue(all(abs(a - late[0][0]) < 1e-12 and abs(b - late[0][1]) < 1e-12
                            for a, b in late))
        moved = []
        for _ in range(40):
            tr = w.step(0.05, {"backhoe-1": "SLOW"})
            moved.append(tr.vehicles["backhoe-1"].tool_a)
        self.assertGreater(max(moved) - min(moved), 1e-3)
        self.assertEqual(tr.vehicles["backhoe-1"].task, "dig")

    def test_farm_vehicle_unchanged(self):
        scen, _ = SCENARIOS["crossing"]()
        w = World(scen, np.random.default_rng(0))
        v = w.step(0.05).vehicles[scen.vehicles[0].id]
        self.assertEqual(v.task, "drive")
        self.assertGreater(v.v, 0.0)                             # farm machines start at cruise


class TestAnchorRate(unittest.TestCase):
    def test_anchor_ranges_thinned(self):
        scen, _ = SC.construction_site(crew=4)
        r_all = Radio.from_scenario(scen, np.random.default_rng(1))
        r_thin = Radio.from_scenario(scen, np.random.default_rng(1),
                                     {"uwb_twr.anchor_rate_hz": 2.0})
        w = World(scen, np.random.default_rng(0))
        n_all = n_thin = 0
        for k in range(20):
            tr = w.step(0.05)
            ids = {a.id for a in scen.anchors}
            n_all += sum(1 for m in r_all.measure(tr) if m.rx_id in ids)
            n_thin += sum(1 for m in r_thin.measure(tr) if m.rx_id in ids)
        self.assertGreater(n_all, 0)
        self.assertLess(n_thin, 0.4 * n_all)
        self.assertIsNone(RP["uwb_twr.anchor_rate_hz"].value)    # default: every farm scenario


class TestLandmarks(unittest.TestCase):
    def test_needs_three_known_anchors(self):
        scen, _ = SC.construction_site(crew=4)
        anchors = [dataclasses.replace(a, known=(a.id in ("D1", "D2"))) for a in scen.anchors]
        with self.assertRaises(ValueError):
            MapBuilder("anchored", scen.vehicles, anchors, [w.id for w in scen.workers])

    def test_estimates_never_read_unknown_positions(self):
        scen, _ = SC.construction_site(crew=8, duration=12.0)
        wids = [w.id for w in scen.workers]
        world = World(scen, np.random.default_rng(0))
        radio = Radio.from_scenario(scen, np.random.default_rng(1),
                                    scen.meta["overrides"])
        garbage = [dataclasses.replace(a, x=a.x + 999.0, y=-a.y) if not a.known else a
                   for a in scen.anchors]
        mb_true = MapBuilder("anchored", scen.vehicles, scen.anchors, wids, scen.meta["overrides"])
        mb_bad = MapBuilder("anchored", scen.vehicles, garbage, wids, scen.meta["overrides"])
        t = 0.0
        for _ in range(int(12.0 / 0.05)):
            t += 0.05
            tr = world.step(0.05)
            ms = [m for m in radio.measure(tr, t) if m.ok]
            odom = {v.id: (tr.vehicles[v.id].v, tr.vehicles[v.id].heading) for v in scen.vehicles}
            e1 = mb_true.update(ms, odom, t)
            e2 = mb_bad.update(ms, odom, t)
        self.assertEqual(set(e1.nodes), set(e2.nodes))
        for n in e1.nodes:
            self.assertEqual((e1.nodes[n].x, e1.nodes[n].y, e1.nodes[n].cov),
                             (e2.nodes[n].x, e2.nodes[n].y, e2.nodes[n].cov), n)
        self.assertTrue(any(lid in e1.nodes for lid in mb_true.lm))   # landmarks were estimated

    def test_integrity_check_restarts_a_wrong_track(self):
        anchors = [AnchorSpec("A", 0, 0), AnchorSpec("B", 30, 0), AnchorSpec("C", 0, 30),
                   AnchorSpec("D", 30, 30)]
        truth = np.array([10.0, 8.0])
        for hz, want in ((1.0, 1), (0.0, 0)):
            mb = MapBuilder("anchored", [], anchors, ["w"], {"map.wk_check_hz": hz})
            mb.t = 5.0
            mb.wk["w"] = {"x": np.array([22.0, 21.0, 0.0, 0.0]), "P": np.eye(4) * 0.01,
                          "t": 5.0, "rej": 0}                   # locked onto a wrong place
            mb.buf["w"] = {a.id: (float(np.hypot(*(truth - [a.x, a.y]))), 0.1, 4.8)
                           for a in anchors}
            if hz:
                mb._wk_check("w")
            self.assertEqual(mb.wk_resets.get("w", 0), want)
            err = float(np.hypot(*(mb.wk["w"]["x"][:2] - truth)))
            self.assertLess(err, 0.1) if want else self.assertGreater(err, 10.0)
        self.assertEqual(RP["map.wk_check_hz"].value, 0.0)        # default off: every farm scenario

    def test_teachers_on_a_line_never_fix(self):
        mb = MapBuilder("anchored", [], [AnchorSpec("A", 0, 0), AnchorSpec("B", 30, 0),
                                         AnchorSpec("C", 0, 30), AnchorSpec("U", 10, 10, False)],
                        [])
        L = mb.lm["U"]

        def ob(x, y, g):        # (teacher pos, cov, range, sigma, t, link, persistent var, kind)
            return (np.array([x, y]), np.eye(2) * 0.01, math.hypot(x - 10.0, y - 10.0), 0.1, 0.0,
                    g, 0.0, 0)
        for k in range(30):                                      # all teachers on y = 0
            L["obs"].append(ob(float(k), 0.0, f"w{k}"))
        mb.t = 1.0
        mb._lm_try_init(L)
        self.assertIsNone(L["x"])
        L["obs"] += [ob(5.0, 6.0, "a"), ob(15.0, 6.0, "b"), ob(8.0, 20.0, "c")]
        mb._lm_try_init(L)
        self.assertIsNotNone(L["x"])
        self.assertLess(float(np.hypot(*(L["x"] - [10.0, 10.0]))), 0.3)

    def test_two_links_never_fix(self):
        """A first fix needs >= 3 independent teachers (links): many ranges from 2 never fix."""
        mb = MapBuilder("anchored", [], [AnchorSpec("A", 0, 0), AnchorSpec("B", 30, 0),
                                         AnchorSpec("C", 0, 30), AnchorSpec("U", 10, 10, False)],
                        [])
        L = mb.lm["U"]
        for k in range(20):
            x, y = (3.0 + k, 2.0) if k % 2 else (2.0, 4.0 + k)
            L["obs"].append((np.array([x, y]), np.eye(2) * 0.01, math.hypot(x - 10, y - 10), 0.1,
                             0.0, "w1" if k % 2 else "w2", 0.0, 0))
        mb.t = 1.0
        mb._lm_try_init(L)
        self.assertIsNone(L["x"])

    def test_one_link_counts_once(self):
        """Ranges of one standing teacher repeat its position error: 100 of them must not make
        the landmark 10x more certain along that direction than one does."""
        anchors = [AnchorSpec("A", 0, 0), AnchorSpec("B", 30, 0), AnchorSpec("C", 0, 30),
                   AnchorSpec("U", 10, 10, False)]
        out = []
        for n in (1, 100):
            mb = MapBuilder("anchored", [], anchors, ["w"])
            L = mb.lm["U"]
            L.update(x=np.array([10.0, 10.0]), P=np.eye(2) * 0.25, t=0.0, t_located=0.0)
            C = np.eye(2) * 0.04                                 # teacher 2-sigma 0.4 m
            for k in range(n):
                mb.t = 0.05 * k
                m = RangeMeas(mb.t, "w", "U", 10.0, 0.1, "uwb_twr", False, True)
                mb._lm_learn(L, np.array([20.0, 10.0]), C, m, "w")
            out.append(float(L["P"][0, 0]))
        self.assertGreater(out[1], 0.5 * out[0])                 # about the same, not 1/100

    def test_site_run_locates_the_crowd_anchors(self):
        lg = site_run()
        rows = [r for r in lg.extra["sitemap"]["landmarks"] if not r[1]]
        located = [r for r in rows if r[3] is not None]
        self.assertEqual(len(rows), 5)
        self.assertEqual(len(located), len(rows), rows)          # all crowd anchors located
        self.assertLess(lg.extra["map_rmse_lm"][-1], 0.5)
        sel = lg.t > 5.0
        self.assertLess(float(np.nanmean(lg.map_rmse_w[sel])), 0.8)
        for r in located:
            self.assertLess(r[4], P_LOC)                         # 2 sigma when last seen
            self.assertLess(r[5], 1.0, r)                        # error vs simulated truth
            self.assertLessEqual(r[5], 3.0 * r[4], r)            # consistent with its 2 sigma
            self.assertEqual(len(r), 10)                         # t_heard + teacher kinds
            self.assertGreater(r[7] + r[8], 0, r)                # armbands taught it
        states = lg.extra["landmark_states"]
        self.assertEqual({k for k, v in states.items() if v[0] == "located"},
                         {r[0] for r in located})


P_LOC = 0.5 + 1e-9


class TestSiteRun(unittest.TestCase):
    def test_acceptance(self):
        a = SC.analyse(site_run())
        self.assertTrue(a["ok"], a["problems"])

    @unittest.skipUnless(os.environ.get("PROXSIM_SLOW") == "1", "slow: PROXSIM_SLOW=1")
    def test_acceptance_seeds_0_to_6(self):
        """The shipped seed is not a cherry-pick: --check passes for seeds 0-6 (about 90 s)."""
        for sd in range(7):
            lg = run("construction_site", seed=sd, lean=True)
            a = SC.analyse(lg)
            self.assertTrue(a["ok"], (sd, a["problems"]))
            for r in lg.extra["sitemap"]["landmarks"]:
                if not r[1]:
                    self.assertIsNotNone(r[3], (sd, r))
                    self.assertLessEqual(r[5], max(3.0 * r[4], 0.0), (sd, r))
        for eid in ("E1", "E2", "E3"):
            self.assertTrue(a["encounters"][eid]["ok"], (eid, a["encounters"][eid]))
        self.assertFalse(a["collision"])
        self.assertGreaterEqual(a["travel_m"]["backhoe-1"], 40.0)

    def test_tools_logged(self):
        lg = site_run()
        tool = lg.extra["vtool"]
        self.assertEqual(tool.shape, (len(lg.t), 2, 4))
        dig = P.TASK_NAMES.index("dig")
        self.assertTrue((tool[:20, 0, 0] == dig).all())          # the backhoe starts digging
        self.assertTrue((tool[:, 1, 0] == P.TASK_NAMES.index("drive")).all())

    def test_machines_keep_apart(self):
        lg = site_run()
        d = np.hypot(*(lg.vpose[:, 0, :2] - lg.vpose[:, 1, :2]).T)
        self.assertGreater(float(d.min()), 15.0)


class TestSiteMapper(unittest.TestCase):
    def _est(self, nodes):
        return MapEstimate(0.0, "anchored", {k: NodeEstimate(k, x, y, cov) for k, (x, y, cov) in
                                        nodes.items()})

    def _mapper(self, **kw):
        return SiteMapper(bounds=(0, 0, 20, 20), privacy=[(0, 15, 5, 20)],
                          worker_ids=["w1", "w2"], vehicle_ids=["v1"],
                          vehicle_halfwidth={"v1": 1.0}, landmark_ids=["U"], known_ids=["K"], **kw)

    def test_gate_privacy_levels(self):
        m = self._mapper()
        good, bad = (0.01, 0.0, 0.01), (1.0, 0.0, 1.0)            # 2 sigma 0.2 m / 2 m
        for k in range(45):
            m.update(self._est({"w1": (3.5, 4.5, good), "w2": (2.5, 17.5, good),
                                "v1": (12.0, 12.0, bad)}), 0.25 * (k + 1))
        rows = {(r[0], r[1], r[2]): r for r in m.cells()}
        self.assertEqual(rows[(3, 4, 0)][3:], [0.25, 2, 10])     # t1, t8, t40
        self.assertNotIn((2, 17, 0), rows)                       # privacy: never written
        self.assertFalse(any(r[2] == 1 for r in rows.values()))  # machine estimate too poor
        self.assertEqual(m.on_map, 1)
        self.assertAlmostEqual(two_sigma_major(good), 0.2)

    def test_shared_layer_and_events(self):
        m = self._mapper()
        e = self._est({"w1": (5.5, 5.5, (0.01, 0, 0.01)), "v1": (6.5, 5.5, (0.01, 0, 0.01))})
        m.update(e, 1.0)

        class D:
            def __init__(self, cmd, w):
                self.cmd, self.worst_worker = cmd, w
        m.note_decisions(1.0, e, {"v1": D("GO", None)})
        m.note_decisions(1.05, e, {"v1": D("STOP", "w1")})
        m.note_decisions(1.10, e, {"v1": D("STOP", "w1")})
        self.assertEqual(m.events, [[1.05, 0, 0, 2, 5.5, 5.5]])
        self.assertTrue(any(r[2] == 2 for r in m.cells()))

    def test_scoring_and_export(self):
        m = self._mapper()
        e = self._est({"w1": (3.5, 4.5, (0.01, 0, 0.01)), "U": (8.0, 8.0, (0.01, 0, 0.01))})
        m.note_decisions(1.0, e, {})
        m.update(e, 1.0)
        m.score_sample(1.0, {"w1": (3.6, 4.4), "w2": (10.5, 10.5)}, {"U": (8.3, 8.4)},
                       rmse_w=0.12, rmse_lm=0.5)
        row = m.series[-1]
        self.assertEqual(row[6], 1.0)                            # precision
        self.assertEqual(row[7], 0.5)                            # recall: w2 not on the map
        self.assertEqual(row[4], 1)                              # U located (2 sigma 0.2 m)
        out = m.export(radio_load=12.34)
        self.assertEqual(out["landmarks"][0], ["K", 1, 0, 0, 0, 0, 0, 0, 0, 0])
        self.assertEqual(out["landmarks"][1][0], "U")
        self.assertAlmostEqual(out["landmarks"][1][5], 0.5, places=3)
        self.assertEqual(out["layers"], ["walk", "drive", "shared"])
        json.dumps(out, allow_nan=False)


class TestConstructionExport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p = DATA / "construction_site.js"
        if not p.exists():
            raise unittest.SkipTest("proximity-3d/data/construction_site.js not exported")
        cls.size = p.stat().st_size
        line = p.read_text(encoding="utf-8").splitlines()[1]
        cls.d = json.loads(line[line.index("=") + 1:].rstrip(";"))

    def test_size(self):
        self.assertLessEqual(self.size, 2_000_000)
        total = sum(f.stat().st_size for f in DATA.glob("*.js"))
        self.assertLessEqual(total, 10 * 1024 * 1024)

    def test_meta_contract(self):
        mt = self.d["meta"]
        self.assertEqual(mt["key"], "construction_site")
        self.assertEqual(mt["group"], "construction")
        self.assertEqual(mt["scenario_meta"]["theme"], "construction")
        self.assertIn("site", mt["scenario_meta"])
        self.assertEqual(mt["frame_dt"], 0.1)
        self.assertEqual(mt["cols"]["v"][13:], ["task_idx", "tool_a", "tool_b", "tool_c", "s"])
        self.assertEqual(mt["task_names"], ["drive", "dig"])
        self.assertEqual(mt["anchors_unknown"], ["U1", "U2", "U3", "U4", "U5"])
        self.assertEqual(len(mt["anchors"]), 19)
        self.assertEqual(mt["scenario_meta"]["site"]["border_anchors"], ["D1", "D2", "D3", "D4"])
        kinds = [(v["kind"], v["model"], v["paint"]) for v in mt["vehicles"]]
        self.assertEqual(kinds, [("backhoe_loader", "backhoe_loader", "yellow"),
                                 ("wrecking_crane", "wrecking_crane", "white_orange")])
        self.assertEqual(mt["vehicles"][0]["stops"][0][2], "dig")
        self.assertEqual(mt["vehicles"][1]["pendulum"]["L"], 4)
        for w in mt["workers"]:
            self.assertIn(w["variant"], ("worker_a", "worker_b"))
            self.assertTrue(w["role"] and "/" in w["look"])
        sm = mt["sitemap"]
        self.assertEqual(sorted(sm["by_crew"]), ["16", "4", "8"])
        self.assertEqual(sm["privacy"], [[2, 50, 34, 70]])
        self.assertEqual((sm["nx"], sm["ny"], sm["x0"], sm["y0"]), (124, 76, -2, -2))
        self.assertIn("scoring", sm["note"])
        self.assertIn("Not safety-certified", mt["disclaimer"])

    def test_frames(self):
        fr = self.d["frames"]
        nv = len(self.d["meta"]["cols"]["v"])
        self.assertTrue(all(len(row) == nv for f in fr for row in f["v"]))
        known = {self.d["meta"]["map_nodes"].index(a[0]) for a in self.d["meta"]["anchors"]
                 if a[0] not in self.d["meta"]["anchors_unknown"]
                 and a[0] in self.d["meta"]["map_nodes"]}
        self.assertEqual(known, set())                           # known-anchor rows skipped
        nodes = self.d["meta"]["map_nodes"]
        first = {}
        for q, f in enumerate(fr):
            for row in f.get("map", []):
                first.setdefault(nodes[row[0]], q)
        self.assertEqual(nodes, sorted(nodes, key=lambda n: (first[n], n)))   # stable order
        dig = [f["v"][0][13] for f in fr[:20]]
        self.assertEqual(set(dig), {1})
        self.assertTrue(all(0 <= r[8] < len(self.d["reasons"]) for f in fr for r in f["v"]))

    def test_machine_links_thinned(self):
        # export option thin_links = 33 m: an armband -> machine receiver link row is kept only
        # within 33 m of that machine (true positions of the frame) or for the machine's worst
        # worker in the next 0.5 s; armband -> anchor rows are all kept
        fr, mt = self.d["frames"], self.d["meta"]
        rx_v = [r["vehicle"] for r in mt["receivers"]]
        wi = mt["cols"]["v"].index("worst_worker_idx")
        n_far = n_anchor = 0
        for q, f in enumerate(fr):
            for w, rx, *_ in f.get("links", []):
                vi = rx_v[rx]
                if vi < 0:
                    n_anchor += 1
                    continue
                d = math.hypot(f["w"][w][0] - f["v"][vi][0], f["w"][w][1] - f["v"][vi][1])
                if d > 33.05:
                    n_far += 1
                    worst = {g["v"][vi][wi] for g in fr[q:q + 6]}
                    self.assertIn(w, worst, (f["t"], w, vi, round(d, 2)))
        self.assertGreater(n_anchor, 0)
        # the far rows kept are the exception (the machine's worst worker), not the rule
        n_machine = sum(1 for f in fr for w, rx, *_ in f.get("links", []) if rx_v[rx] >= 0)
        self.assertGreater(n_machine, 0)
        self.assertLessEqual(n_far, 0.02 * n_machine, (n_far, n_machine))

    def _truth_anchor(self, lid):
        return next(a for a in self.d["meta"]["anchors"] if a[0] == lid)

    def test_landmarks_consistent_over_time(self):
        """Every located crowd anchor at 15 / 30 / 45 / 60 s: error vs simulated truth <= 3 x its
        2-sigma (ellipse semi-axis a of the map row) and < 1 m (frames.map rows)."""
        mt, fr = self.d["meta"], self.d["frames"]
        nodes = mt["map_nodes"]
        cols = mt["sitemap"]["landmarks_cols"]
        lms = {r[0]: dict(zip(cols, r)) for r in mt["sitemap"]["landmarks"] if not r[1]}
        checked = 0
        for tt in (15.0, 30.0, 45.0, 60.0):
            f = min(fr, key=lambda g: abs(g["t"] - tt))
            for row in f.get("map", []):
                lid = nodes[row[0]]
                if lid not in lms or lms[lid]["t_located"] is None or f["t"] < lms[lid]["t_located"]:
                    continue
                a = self._truth_anchor(lid)
                err = math.hypot(row[1] - a[1], row[2] - a[2])
                self.assertLess(err, 1.0, (tt, lid, err))
                self.assertLessEqual(err, 3.0 * row[3] + 0.02, (tt, lid, err, row[3]))
                checked += 1
        self.assertGreaterEqual(checked, 4 * 4)

    def test_no_worker_estimate_in_privacy(self):
        """The camp is never mapped: no worker map / est row lies inside the privacy zone."""
        mt, fr = self.d["meta"], self.d["frames"]
        priv = mt["sitemap"]["privacy"]
        nodes = mt["map_nodes"]
        wids = {w["id"] for w in mt["workers"]}

        def inside(x, y):
            return any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in priv)
        for f in fr:
            for row in f.get("map", []):
                self.assertFalse(nodes[row[0]] in wids and inside(row[1], row[2]), (f["t"], row))
            for row in f.get("est", []):
                self.assertFalse(inside(row[2], row[3]), (f["t"], row))

    def test_landmark_provenance_exported(self):
        cols = self.d["meta"]["sitemap"]["landmarks_cols"]
        self.assertEqual(cols[6:], ["t_heard", "n_walk", "n_stand", "n_machine"])
        for r in self.d["meta"]["sitemap"]["landmarks"]:
            if not r[1]:
                self.assertTrue(all(isinstance(v, int) for v in r[7:10]), r)
                self.assertLessEqual(r[6], r[2], r)                # heard before the first fix


class TestRoundText(unittest.TestCase):
    def test_true_comparison_stays_true(self):
        self.assertEqual(_round_text("arm-03: r=17.71 < 1.5*S_p=17.74 m", 1),
                         "arm-03: r=17.71 < 1.5*S_p=17.74 m")
        self.assertEqual(_round_text("arm-11: r=15.78 < S_p=16.03 m at v=1.02", 1),
                         "arm-11: r=15.8 < S_p=16.0 m at v=1.0")
        self.assertEqual(_round_text("TTC=1.23 s < 2.00 s", 1), "TTC=1.2 s < 2.0 s")


if __name__ == "__main__":
    unittest.main()
