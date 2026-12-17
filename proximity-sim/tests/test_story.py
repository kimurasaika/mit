"""Story film runs (proxsim/story.py, proxsim/story_shifts.py): the scripted plan without a sim (loop
phase, heat minute mapping, fall-flow offsets, helper choice, walk rules), the band events, k = 5
suppression, one small deterministic shifts aggregate, and the exported bundle when present."""
import dataclasses
import json
import math
import re
import unittest
from pathlib import Path

from proxsim import site_construction as SCN
from proxsim import story as ST
from proxsim import story_shifts as SS
from proxsim.params import P

STORY = Path(__file__).resolve().parents[2] / "proximity-3d" / "data" / "story"


class TestHeatScript(unittest.TestCase):
    def test_minute_mapping(self):
        self.assertEqual(ST.minute_of(25.5), 51)
        self.assertEqual(ST.minute_of(0.49), 0)
        self.assertEqual(ST.minute_of(500.0), ST.JOS3_LAST_MIN)
        self.assertEqual(ST.row_at(25.5).risk, "warning")
        self.assertNotIn(ST.row_at(25.0).risk, ("warning", "danger"))
        self.assertEqual(ST.row_at(61.0).risk, "danger")
        self.assertNotEqual(ST.row_at(60.5).risk, "danger")
        ht = ST.heat_times()
        self.assertEqual((ht["t_warning"], ht["t_danger"], ht["t_peak"]), (25.5, 61.0, 69.5))
        self.assertEqual(ST.FALL_AT, ht["t_peak"])

    def test_band_off_minutes_held(self):
        rows = ST.jos3_rows()
        for m in range(101, 111):
            self.assertEqual(rows[m], rows[100])
            self.assertEqual(rows[m].state, "working")
        self.assertFalse(any(h.fall for h in rows))


class TestPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = ST.make_plan(55.0)

    def test_loop_phase(self):
        loop, t_dep, fdir = ST.hero_loop(61.0)
        self.assertAlmostEqual(t_dep, 62.78, places=2)
        x, y = ST.pos_at(loop, ST.FALL_AT)
        self.assertAlmostEqual(x, 52.70, places=2)
        self.assertAlmostEqual(y, 2.23, places=2)
        self.assertAlmostEqual(fdir, math.atan2(-1.5, 17.0), places=9)
        loop55, _t, _f = ST.hero_loop(55.0)
        x, y = ST.pos_at(loop55, ST.FALL_AT)
        self.assertAlmostEqual(x, 44.0 + ST.FALL_FRAC * 11.0, places=6)
        self.assertEqual(loop55[0][0], 0.0)
        # the outbound leg at the fall: heading toward the drop point
        x0, _y0 = ST.pos_at(loop55, ST.FALL_AT - 0.5)
        self.assertLess(x0, x)

    def test_fall_flow_offsets(self):
        p = self.plan
        self.assertAlmostEqual(p["fall_event_t"], ST.FALL_AT + float(P.FALL_DETECT_DELAY))
        self.assertAlmostEqual(p["ok_prompt_t"], p["fall_event_t"] + 15.0)
        self.assertAlmostEqual(p["help_t"], p["fall_event_t"] + 45.0)
        self.assertEqual(p["ok_press"], [p["t_warning"] + 1.0, p["t_danger"] + 1.0])

    def test_helper_choice(self):
        p = self.plan
        # recompute the walking distances independently: positions at help_t -> lying point
        g = ST.default_grid()
        lie = p["fall"]["lying_xy"]
        dist = {w: g.dist(ST.pos_at(p["loops"][w], p["help_t"]), lie) for w in ST.STORY_CREW if w != ST.HERO["id"]}
        nearest = sorted(dist, key=lambda w: (dist[w], w))[:2]
        self.assertEqual(sorted(h["id"] for h in p["helpers"]), sorted(nearest))
        for w, d in p["candidates"]:
            self.assertAlmostEqual(d, dist[w], places=6)
        self.assertNotIn(ST.HERO["id"], [h["id"] for h in p["helpers"]])
        ts = [h["t_arrive"] for h in p["helpers"]]
        self.assertEqual(ts, sorted(ts))
        for h in p["helpers"]:
            self.assertAlmostEqual(h["t_arrive"], p["help_t"] + h["walk_m"] / ST.HURRY_SPEED)
            self.assertTrue(ST.HELPER_Y[0] <= h["stop_xy"][1] <= ST.HELPER_Y[1])
        self.assertNotEqual(p["helpers"][0]["stop_xy"], p["helpers"][1]["stop_xy"])
        self.assertAlmostEqual(p["D"], max(ST.D_MIN, max(ts) + ST.D_TAIL))

    def test_walk_rules(self):
        for rid in ("r3n", "r3", "r4"):
            scen, _h, safety = ST.story_scenario(self.plan, rid)
            self.assertEqual(ST.walk_problems_all(scen.workers), [], rid)
            self.assertEqual(safety, rid != "r3n")
            self.assertEqual([w.id for w in scen.workers], ST.STORY_CREW)
            self.assertEqual([v.id for v in scen.vehicles], ["backhoe-1"])
            self.assertIsNone(scen.map_mode)
            self.assertEqual(scen.meta["site"], SCN.SITE)
            self.assertAlmostEqual(scen.duration, self.plan["D"])

    def test_health_scripts(self):
        p = self.plan
        h4 = ST.story_health(p, "r4")
        self.assertFalse(h4.get(p["fall_event_t"] - 0.05, ST.HERO["id"]).fall)
        self.assertTrue(h4.get(p["fall_event_t"], ST.HERO["id"]).fall)
        self.assertTrue(h4.get(p["D"], ST.HERO["id"]).fall)
        self.assertEqual(h4.get(50.0, "arm-11").risk, "ok")
        h3 = ST.story_health(p, "r3")
        s = h3.get(p["rest"]["t_arrive"] + 1.0, ST.HERO["id"])
        self.assertEqual((s.state, s.risk), ("resting", "danger"))
        self.assertFalse(ST.story_health(p, "r3n").get(80.0, ST.HERO["id"]).fall)

    def test_band_events(self):
        @dataclasses.dataclass
        class _Log:
            worker_ids: list
        log = _Log(list(ST.STORY_CREW))
        ev = ST.band_events(self.plan, "r4", log, None)
        self.assertEqual([e[0] for e in ev], sorted(e[0] for e in ev))
        self.assertTrue(all(e[2] in ST.BAND_KINDS for e in ev))
        kinds = [e[2] for e in ev]
        for k in ("heat_warning", "heat_danger", "fall_detect", "ok_prompt", "help_sent"):
            self.assertEqual(kinds.count(k), 1)
        self.assertEqual(kinds.count("ok_press"), 2)
        self.assertEqual(kinds.count("help_buzz"), 2)
        self.assertEqual(kinds.count("helper_arrive"), 2)
        self.assertEqual(ST.band_events(self.plan, "r3n", log, None), [])
        r3 = [e[2] for e in ST.band_events(self.plan, "r3", log, None)]
        self.assertEqual(r3, ["heat_warning", "heat_danger", "rest_go", "rest_start"])


class TestHeroConstant(unittest.TestCase):
    def test_one_place(self):
        src = Path(ST.__file__).resolve().parent
        hits = []
        for p in src.glob("*.py"):
            for n, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
                if re.search(r"[\"']Min[\"']", line):
                    hits.append((p.name, n))
        self.assertEqual(len(hits), 1, hits)
        self.assertEqual(hits[0][0], "story.py")


class TestShifts(unittest.TestCase):
    def test_k_suppress(self):
        self.assertIsNone(SS.k_suppress([4, 9, 9, 9]))
        self.assertEqual(SS.k_suppress([5, 1, 2, 3]), [5, 1, 2, 3])
        self.assertIsNone(SS.k_suppress(None))
        self.assertIsNone(SS.k_suppress([2, 0, 0, 0], k=3))

    def test_zones(self):
        self.assertEqual(SS.zone_of((43.0, 20.0)), "crossing")
        self.assertEqual(SS.zone_of((40.0, 34.0)), "rebar_yard")
        self.assertEqual(SS.zone_of((60.0, 1.0)), "earthworks")
        self.assertIsNone(SS.zone_of((16.0, 60.0)))           # camp: never aggregated
        self.assertEqual(SS.zone_of((24.0, 5.0)), "gate")
        self.assertEqual(SS.zone_of((32.0, 5.0)), "laydown")   # laydown wins over the gate yard
        self.assertEqual(SS.zone_of((10.0, 40.0)), "office")
        self.assertEqual(SS.zone_of((30.0, 20.0)), "south_road")
        self.assertEqual(SS.zone_factor((40.0, 34.0)), SS.ROOF)
        self.assertEqual(SS.zone_factor((44.0, 3.0)), SS.SUN)
        self.assertEqual(SS.risk_level(0.0), 0)
        self.assertEqual(SS.risk_level(51.0), 1)
        self.assertEqual(SS.risk_level(500.0), 2)

    def test_small_aggregate_deterministic(self):
        a = SS.simulate_shifts(seeds=[SS.SEED0], hours=[8, 9], slice_s=6.0)
        b = SS.simulate_shifts(seeds=[SS.SEED0], hours=[8, 9], slice_s=6.0)
        self.assertEqual(a, b)
        agg = SS.aggregate(a)
        self.assertEqual(agg["cols"], ["n_workers", "heat_warn", "heat_min", "close_calls",
                                       "worker_min", "heat_load", "shifts"])
        self.assertEqual([z["id"] for z in agg["zones"]],
                         ["laydown", "earthworks", "crossing", "rebar_yard", "south_road", "building",
                          "gate", "office"])
        for z, rows in agg["cells"].items():
            self.assertEqual(len(rows), 2)
            for raw, c in zip(a["shifts"][0][z], rows):
                self.assertEqual(c is None, raw[0] < SS.K_MIN)
        self.assertEqual(a["walk_problems"], [])
        self.assertNotIn("close_call_pts", agg)            # no worker positions are exported

    def _fake_sim(self):
        """2 shifts x 2 hours, 2 zones used: hand-made counts to test the per-shift k rule."""
        z0 = {z["id"]: [[0, 0, 0, 0, 0, 0.0], [0, 0, 0, 0, 0, 0.0]] for z in SS.ZONES}
        i0 = {z["id"]: [[], []] for z in SS.ZONES}
        s1 = json.loads(json.dumps(z0)); s2 = json.loads(json.dumps(z0))
        d1 = json.loads(json.dumps(i0)); d2 = json.loads(json.dumps(i0))
        ids = [f"arm-{k:02d}" for k in range(1, 9)]
        # laydown 08: shift 1 has 6 workers (published), shift 2 has 3 (kept back)
        s1["laydown"][0] = [6, 1, 10, 4, 60, 36.0]; d1["laydown"][0] = ids[:6]
        s2["laydown"][0] = [3, 0, 5, 2, 30, 18.0]; d2["laydown"][0] = ids[5:8]
        # gate 09: 2 + 4 workers, never 5 in one shift -> null, although 6 distinct over both
        s1["gate"][1] = [2, 0, 0, 1, 20, 16.0]; d1["gate"][1] = ids[:2]
        s2["gate"][1] = [4, 0, 0, 3, 40, 32.0]; d2["gate"][1] = ids[2:6]
        # building 09: 5 + 7 -> both published
        s1["building"][1] = [5, 2, 50, 1, 300, 240.0]; d1["building"][1] = ids[:5]
        s2["building"][1] = [7, 0, 70, 0, 420, 336.0]; d2["building"][1] = ids[1:8]
        return dict(shifts=[s1, s2], ids=[d1, d2], walk_problems=[], contacts=[], seeds=[100, 101],
                    hours=[8, 9], slice_s=90.0)

    def test_per_shift_k_rule(self):
        sim = self._fake_sim()
        agg = SS.aggregate(sim)
        c = agg["cells"]
        self.assertEqual(c["laydown"][0], [6, 1, 10, 4, 60, 36.0, 1])      # shift 2 kept back
        self.assertIsNone(c["gate"][1])                                     # < 5 in every shift
        self.assertEqual(c["building"][1], [8, 2, 120, 1, 720, 576.0, 2])  # 8 distinct ids
        self.assertIsNone(c["office"][0])
        for rows in c.values():                                             # JS kSuppress agrees
            for cell in rows:
                self.assertTrue(cell is None or cell[0] >= SS.K_MIN)
        self.assertEqual(agg["totals"]["close_calls"], 4 + 1)               # shown cells only
        self.assertEqual(agg["totals"]["worker_min"], 60 + 720)
        self.assertEqual(agg["hidden"], dict(shift_cells=3, worker_min=30 + 20 + 40,
                                             close_calls=2 + 1 + 3, heat_load=66.0))
        self.assertEqual(agg["top_zone"]["id"], "building")                 # most heat exposure
        self.assertEqual(agg["top_zone"]["hours"], [8, 9])

    def test_shade_from_top_zone(self):
        for zid in ("building", "laydown"):
            src, walk, rid, rect = SS.shade_point(zid)
            r = SS._ZR[zid]
            self.assertTrue(r[0] - 1 <= src[0] <= r[2] + 1 and r[1] - 1 <= src[1] <= r[3] + 1, (zid, src))
            self.assertIn(rid, [i for i, _r in SS.ROOF_FEATURES])
            straight = min(math.hypot(src[0] - min(max(src[0], rr[0]), rr[2]), src[1] - min(max(src[1], rr[1]), rr[3]))
                           for _i, rr in SS.ROOF_FEATURES)
            self.assertGreaterEqual(walk + 1.0, straight)


class TestWalkRanking(unittest.TestCase):
    def test_walking_not_straight(self):
        """A co-worker across the pit is nearer in a straight line but farther on foot: the
        helper ranking (story.rank_by_walk) must follow the walking distance."""
        g = ST.default_grid()
        target = (52.7, 1.2)                     # walkway along the south hoarding, by the pit
        across = (56.0, 13.5)                    # north of the pit: straight ~12.7 m
        along = (39.0, 3.0)                      # west along the walkway: straight ~13.8 m
        a_s = math.hypot(across[0] - target[0], across[1] - target[1])
        b_s = math.hypot(along[0] - target[0], along[1] - target[1])
        self.assertLess(a_s, b_s)
        r = ST.rank_by_walk(g, {"across": across, "along": along}, target)
        self.assertEqual([c[1] for c in r], ["along", "across"], r)
        self.assertGreater(r[1][0], a_s + 2.0)


@unittest.skipUnless((STORY / "story_fall.js").exists(), "data/story not exported")
class TestBundle(unittest.TestCase):
    def test_story_fall(self):
        d = ST.read_data_js(STORY / "story_fall.js")
        st = d["meta"]["story"]
        self.assertEqual(st["hero"]["name"], ST.HERO["name"])
        self.assertEqual(st["hero"]["id"], d["meta"]["workers"][st["hero"]["j"]]["id"])
        self.assertEqual(d["meta"]["band_event_cols"], ST.BAND_EVENT_COLS)
        self.assertEqual(st["help_t"], st["fall_event_t"] + 45)
        self.assertTrue(st["machine"]["latched"])
        self.assertLessEqual(st["machine"]["t_stop"], st["fall_event_t"] + 0.5)
        self.assertEqual(len(st["helpers"]), 2)
        self.assertTrue(all(e[2] in ST.BAND_KINDS for e in d["band_events"]))
        self.assertFalse(d["meta"]["safety"] is False)

    def test_manifest_protected(self):
        man = ST.read_manifest(STORY)
        if man is None:
            self.skipTest("no manifest")
        self.assertEqual(man["protected_sha256"], ST.protected_hashes())
        self.assertEqual(man["hero"], ST.HERO)
        for name, info in man["files"].items():
            p = STORY / f"{name}.js"
            self.assertEqual(p.stat().st_size, info["bytes"], name)


if __name__ == "__main__":
    unittest.main()
