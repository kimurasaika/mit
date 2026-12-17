"""End-to-end scenario tests (sim.py + scenarios.py + metrics.py + viz.py)."""
import math
import os
import tempfile
import unittest

import numpy as np

from proxsim.metrics import CMD_CODE, rect_distance
from proxsim.params import P
from proxsim.scenarios import SCENARIOS, VARIANTS
from proxsim.scenarios import PATH_Y, lane_tractor
from proxsim.sim import run
from proxsim.types import Scenario, WorkerSpec
from proxsim.viz import write_html

N_SEEDS = 20
STOP = CMD_CODE["STOP"]


class TestCrossingMonteCarlo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.healthy = [run("crossing", seed=s, lean=True).metrics() for s in range(N_SEEDS)]
        cls.heat = [run("crossing_heat", seed=s, lean=True).metrics() for s in range(N_SEEDS)]

    def test_crossing_uwb_no_collision_20_seeds(self):
        self.assertEqual(sum(m.collision for m in self.healthy), 0,
                         [round(m.min_clearance, 2) for m in self.healthy])
        self.assertGreater(min(m.min_clearance for m in self.healthy), 0.0)

    def test_crossing_heat_uwb_no_collision_20_seeds(self):
        self.assertEqual(sum(m.collision for m in self.heat), 0)

    def test_heat_first_stop_earlier_than_healthy(self):
        h = np.array([m.first_stop_t for m in self.healthy])
        d = np.array([m.first_stop_t for m in self.heat])
        self.assertTrue(np.all(np.isfinite(d)))
        # every seed: the heat case stops first (healthy NaN = never stopped counts as later)
        self.assertTrue(np.all((d < h) | np.isnan(h)), (d, h))
        print(f"\n[test_scenarios] first STOP mean healthy {np.nanmean(h):.2f} s, heat "
              f"{np.nanmean(d):.2f} s over {N_SEEDS} seeds")

    def test_heat_stops_further_away(self):
        h = np.mean([m.min_clearance for m in self.healthy])
        d = np.mean([m.min_clearance for m in self.heat])
        self.assertGreater(d, h)


class TestScenarios(unittest.TestCase):
    def test_all_twelve_scenarios_exist(self):
        self.assertEqual(len(SCENARIOS), 12)
        for name, fn in SCENARIOS.items():
            scen, health = fn()
            self.assertTrue(scen.workers and scen.vehicles, name)
            self.assertTrue(hasattr(health, "get"), name)

    def test_no_safety_crossing_collides(self):
        m = run("crossing", seed=0, safety=False, lean=True).metrics()
        self.assertTrue(m.collision)
        self.assertTrue(m.moving_contact)
        self.assertTrue(math.isnan(m.first_stop_t))

    def test_heat_ring_larger(self):
        h = run("crossing", seed=0, lean=True)
        d = run("crossing_heat", seed=0, lean=True)
        self.assertGreater(np.nanmax(d.S_p), np.nanmax(h.S_p))
        self.assertGreater(float(np.nanmax(d.k_total)), 1.2)
        self.assertAlmostEqual(float(np.nanmax(h.k_total)), 1.0, places=6)

    def test_fall_in_path_stops_and_stays_stopped(self):
        lg = run("fall_in_path", seed=0, lean=True)
        m = lg.metrics()
        self.assertFalse(m.collision)
        self.assertTrue(np.isfinite(m.first_stop_t))
        ev_t = lg.scenario.meta["fall_event_t"]
        self.assertLess(m.first_stop_t, ev_t + 1.0)
        self.assertTrue(any("self-evade" in r for r in m.first_stop_reasons()), m.stops)
        after = lg.t > m.first_stop_t
        self.assertTrue(np.all(lg.cmd[after, 0] == STOP))          # latched, no creeping
        self.assertTrue(run("fall_in_path", seed=0, safety=False, lean=True).metrics().collision)

    def test_radio_dropout_failsafe_stop(self):
        lg = run("radio_dropout", seed=0, lean=True)
        t0, t1 = lg.scenario.meta["dropout"]
        win = (lg.t >= t0 + P.SOURCE_TIMEOUT_UWB + 0.1) & (lg.t < t1)
        self.assertTrue(np.all(lg.cmd[win, 0] == STOP))
        self.assertTrue(np.all(~lg.hb_ok[win, 0]))
        self.assertTrue(np.all(lg.hb_ok[lg.t < t0, 0]))
        # GO link lost -> the actuator stops even though the controller says GO/SLOW
        g0, g1 = lg.scenario.meta["go_drop"]
        gwin = (lg.t >= g0 + P.GO_TIMEOUT + 0.06) & (lg.t < g1)
        self.assertTrue(np.all(lg.act[gwin, 0] == STOP))
        self.assertTrue(np.any(lg.cmd[gwin, 0] != STOP))

    def test_cooling_robot_stays_stopped_while_worker_close(self):
        lg = run("cooling_robot_approach", seed=0, lean=True)
        t0, t1 = lg.scenario.meta["close_t"]
        win = (lg.t >= t0) & (lg.t <= t1)
        self.assertTrue(np.all(lg.vv[win, 0] < P.V_STOPPED))
        self.assertTrue(np.all(lg.cmd[win, 0] == STOP))
        close = np.nanmin(lg.clear[:, 0, :], axis=1) < 3.0
        self.assertTrue(np.all(lg.vv[close, 0] < P.V_STOPPED))
        self.assertGreater(lg.vs[-1, 0] - lg.vs[np.nonzero(win)[0][-1], 0], 1.0)  # resumes
        self.assertFalse(lg.metrics().collision)

    def test_panic_run_and_pendulum_safe(self):
        for fn, kw in VARIANTS["panic_run"] + VARIANTS["pendulum_load"]:
            m = run(fn, seed=0, lean=True, **kw).metrics()
            self.assertFalse(m.collision, (fn, kw, m.min_clearance))
        lg = run("pendulum_load", seed=0, lean=True, brake_policy="best")
        c = lg.ctrl["tractor-1"]
        self.assertEqual(c["a"], c["a_eff"])        # load at rest: hardest brake is best (F3)
        self.assertGreater(float(np.nanmax(lg.vswing)), 0.1)       # the load swung forward
        # simulated forward swing stays within the predicted reach (damped world)
        self.assertLessEqual(float(np.nanmax(np.sin(lg.vswing))) * c["pendulum_L"],
                             c["swing"] + 1e-6)

    def test_body_block_positive_bias(self):
        errs = {}
        for side in ("left", "right"):
            lg = run("body_block_nlos", seed=0, lean=True, tag_side=side)
            ok = np.isfinite(lg.r_est[:, 0, 0])
            errs[side] = float(np.mean(lg.r_est[ok, 0, 0] - lg.r_true[ok, 0, 0]))
        self.assertGreater(errs["right"], errs["left"] + 0.1)

    def test_ble_body_blocked_tag_no_collision(self):
        """phys-F1 regression: BLE RSSI, arm tag behind the body (19-30 dB loss) -> the range
        can read 'not heard' until contact; the roster rule (checked in, never heard) must
        stop the tractor. Before the fix seed 4 collided."""
        for seed in range(6):
            m = run("tech_compare", seed=seed, lean=True, tech="ble_rssi",
                    tag_side="right").metrics()
            self.assertFalse(m.collision, (seed, m.min_clearance))

    def test_lost_tag_beyond_watch_radius_stops(self):
        """phys-F2 regression: the worker's tag goes silent while still far away but walking
        into the lane; before the fix the tractor drove on (GO) until contact."""
        for t_lost in (6.0, 7.0):
            w = WorkerSpec("arm-02", [(0.0, 60.0, PATH_Y + 0.5)])
            sc = Scenario("lost_far", 25.0, [w], [lane_tractor()], tech="uwb_twr",
                          dropouts=[(t_lost, 999.0, "arm-02", None)])
            m = run(sc, seed=1, lean=True).metrics()
            self.assertFalse(m.collision, (t_lost, m.min_clearance))
            self.assertTrue(math.isfinite(m.first_stop_t))

    def test_tech_compare_has_nlos_variants(self):
        """e2e-F3: tech_compare runs every tech with the tag facing (LOS) and behind the body."""
        v = VARIANTS["tech_compare"]
        self.assertEqual(len(v), 6)
        self.assertEqual({kw["tag_side"] for _, kw in v}, {"left", "right"})
        self.assertEqual({kw["tech"] for _, kw in v}, {"uwb_twr", "wifi_ftm", "ble_rssi"})

    def test_tech_reaches_scenario_geometry(self):
        """e2e-F8: sim.run passes its tech into the scenario, so the shed appear range is the
        one of the tech that runs."""
        from proxsim.scenarios import appear_range
        lg = run("crossing", seed=0, lean=True, tech="wifi_ftm", duration=1.0)
        self.assertEqual(lg.tech, "wifi_ftm")
        self.assertAlmostEqual(lg.scenario.meta["r_appear"], appear_range("wifi_ftm"))
        self.assertNotAlmostEqual(appear_range("wifi_ftm"), appear_range("uwb_twr"))

    def test_jos3_shift_runs_with_fixture(self):
        lg = run("jos3_shift", seed=0, lean=True, t0_min=139)
        self.assertEqual(lg.extra["health"], "Jos3JsonlHealth")
        self.assertGreater(float(np.nanmax(lg.k_total)), 1.2)
        self.assertFalse(lg.metrics().collision)


class TestRunnerHelpers(unittest.TestCase):
    def test_jos3_sample_selection(self):
        """e2e-F1: samples only from minutes with the band on and a known risk; 'after cooling'
        only when S_p really dropped >= JOS3_COOL_GAP_MIN after the peak; a fall is added."""
        import run_scenarios as RS
        mins = np.arange(0, 60, dtype=float)
        sp = np.full(60, 12.0)
        sp[20:30] = 15.0
        sp[45:] = 12.5
        states = ["working"] * 60
        risks = ["ok"] * 60
        states[25] = "removed"                  # band off at the top: not a sample
        risks[25] = "unknown"
        sp[25] = 20.0                           # the conservative 'removed' S_p is the max
        picks, skipped = RS.Runner.jos3_samples(mins, sp, states, risks, [50])
        labs = dict((lab, i) for i, lab in picks)
        self.assertEqual(labs["start"], 0)
        self.assertEqual(labs["peak strain"], 20)
        self.assertGreaterEqual(labs["after cooling"], 20 + P.JOS3_COOL_GAP_MIN)
        self.assertEqual(labs["fall"], 50)
        self.assertNotIn(25, [i for i, _ in picks])
        # a fall minute with the largest S_p is the 'fall' row, not the 'peak strain' row
        sp_f = sp.copy()
        sp_f[50] = 30.0
        picks_f, _ = RS.Runner.jos3_samples(mins, sp_f, states, risks, [50])
        self.assertEqual(dict((lab, i) for i, lab in picks_f)["peak strain"], 20)
        self.assertEqual(dict((lab, i) for i, lab in picks_f)["fall"], 50)
        # flat shift: no fake 'after cooling'
        picks2, skipped2 = RS.Runner.jos3_samples(mins, np.full(60, 12.0), ["working"] * 60,
                                                  ["ok"] * 60, [])
        self.assertEqual([lab for _, lab in picks2], ["start"])
        self.assertTrue(any("after cooling skipped" in s for s in skipped2))

    def test_sweep_sigma_per_tech(self):
        """e2e-F4: the shift sweep uses the range variance of the tech that runs."""
        import run_scenarios as RS
        uwb, ble = RS.tech_var_r("uwb_twr"), RS.tech_var_r("ble_rssi")
        self.assertIsNotNone(uwb)
        self.assertIsNotNone(ble)
        self.assertGreater(ble, 10 * uwb)

    def test_partial_summary_merge(self):
        """e2e-F10: a partial run keeps the other scenarios' rows of the existing summary."""
        import run_scenarios as RS
        keys = [k for _, k in RS.COLS]
        mk = lambda name, n: RS.Row({k: (name if k == "scenario" else n) for k in keys})  # noqa
        old = [mk("crossing", "1"), mk("panic_run [a]", "1"), mk("tech_compare [x]", "1")]
        merged = RS.merge_rows(old, [mk("panic_run [b]", "2")], {"panic_run"})
        self.assertEqual([r["scenario"] for r in merged],
                         ["crossing", "panic_run [b]", "tech_compare [x]"])
        with tempfile.TemporaryDirectory() as d:
            from pathlib import Path
            path = Path(d) / "summary.md"

            class A:
                seed, tech, mc = 0, None, 1
            RS.write_summary(path, merged, A, 1.0, {"crossing": 1.0, "panic_run": 2.0})
            rows, tim = RS.read_summary_rows(path)
            self.assertEqual([r["scenario"] for r in rows], [r["scenario"] for r in merged])
            self.assertEqual(tim, {"crossing": 1.0, "panic_run": 2.0})


class TestMetricsAndViz(unittest.TestCase):
    def test_rect_distance(self):
        self.assertAlmostEqual(float(rect_distance(5.0, 0.0, 0.0, 0.0, 0.0, 4.0, 2.0)), 3.0)
        self.assertAlmostEqual(float(rect_distance(0.0, 0.0, 0.0, 0.0, 0.3, 4.0, 2.0)), 0.0)
        self.assertAlmostEqual(float(rect_distance(0.0, 3.0, 0.0, 0.0, math.pi / 2, 4.0, 2.0)),
                               1.0, places=9)

    def test_dropout_stop_is_a_nuisance_stop(self):
        m = run("radio_dropout", seed=0, lean=True).metrics()
        self.assertGreaterEqual(m.nuisance_stops, 1)       # worker 20 m away: fail-safe only

    def test_html_self_contained_and_small(self):
        lg = run("crossing", seed=0)
        path = os.path.join(tempfile.gettempdir(), "proxsim_test_crossing.html")
        try:
            write_html([lg], path)
            with open(path, encoding="utf-8") as f:
                html = f.read()
            self.assertLess(os.path.getsize(path), 3_000_000)
            self.assertNotIn("<script src", html)
            self.assertNotIn("<link", html)
            self.assertNotIn("http://", html)
            self.assertNotIn("https://", html)
            self.assertIn('id="slider"', html)
        finally:
            if os.path.exists(path):
                os.remove(path)


if __name__ == "__main__":
    unittest.main()
