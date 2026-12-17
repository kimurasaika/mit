"""Tests for proxsim.jos3_bridge (stdlib unittest). Reads the JOS-3 fixture; never writes into the project."""
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from proxsim.health import envelope  # noqa: E402
from proxsim.jos3_bridge import (DEFAULT_EXE, NO_DATA_STALE_S, Jos3JsonlHealth,  # noqa: E402
                                 ScriptedHealth, StaticHealth, parse_line, run_program,
                                 shift_series)
from proxsim.types import HealthState  # noqa: E402

FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "jos3_full_shift_1min.jsonl")
TS0 = 1797382800000


def tel(ts, dev="arm-02", **kw):
    d = {"v": 1, "type": "telemetry", "dev": dev, "role": "armband", "seq": 1, "ts": ts, "tsync": True,
         "hr": 90.0, "hr_ok": True, "core": 37.2, "core_var": 0.02, "psi": 1.0, "act_lvl": "light",
         "risk": "ok", "state": "working", "_truth": {"core": 37.25}}
    d.update(kw)
    return json.dumps(d)


def event(ts, ev, dev="arm-02"):
    return json.dumps({"v": 1, "type": "event", "dev": dev, "seq": 2, "ts": ts, "tsync": True, "ev": ev})


class TestFixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = Jos3JsonlHealth(FIXTURE)

    def test_parses(self):
        s = self.src
        self.assertEqual(s.devs, ["arm-02"])
        self.assertEqual(s.n_telemetry("arm-02"), 240)
        self.assertEqual(s.ts0_ms, TS0 + 2000)      # first telemetry, 2 s after boot
        self.assertGreater(s.n_skipped, 15)           # '#' logs + status lines skipped
        self.assertAlmostEqual(s.duration_s(), 239 * 60.0)

    def test_start_ok_or_caution(self):
        for m in (0, 1, 5, 10):
            h = self.src.get(m * 60.0, "arm-02")
            self.assertIn(h.risk, ("ok", "caution"), m)
            self.assertLess(h.stale_s, 60.0)
        self.assertEqual(self.src.get(0.0, "arm-02").risk, "ok")

    def test_danger_near_peak(self):
        series = shift_series(self.src, 239)
        peak_m, peak_h = max(((m, h) for m, h in series if h.psi is not None), key=lambda x: x[1].psi)
        self.assertGreater(peak_h.psi, 8.5)
        self.assertEqual(peak_h.risk, "danger")
        for dm in (-2, 0, 2):
            self.assertEqual(self.src.get((peak_m + dm) * 60.0, "arm-02").risk, "danger")
        # envelope at peak is clearly bigger than at the start
        self.assertGreater(envelope(peak_h).k_total, envelope(self.src.get(600.0, "arm-02")).k_total + 0.15)

    def test_fields_and_truth(self):
        h = self.src.get(150 * 60.0, "arm-02")
        self.assertIsInstance(h, HealthState)
        self.assertIsNotNone(h.core)
        self.assertIsNotNone(h.truth_core)
        self.assertAlmostEqual(h.t, 9000.0)
        self.assertFalse(h.fall)
        self.assertIsNone(h.alertness)

    def test_removed_band_conservative(self):
        h = self.src.get(110 * 60.0, "arm-02")
        self.assertEqual(h.state, "removed")
        self.assertTrue(any("removed" in r for r in envelope(h).reasons))

    def test_t0_offset_and_stale(self):
        a = Jos3JsonlHealth(FIXTURE, t0_min=140).get(30.0, "arm-02")
        b = self.src.get(140 * 60.0 + 30.0, "arm-02")
        self.assertEqual((a.risk, a.psi, a.core), (b.risk, b.psi, b.core))
        self.assertAlmostEqual(a.stale_s, 30.0)
        late = self.src.get(260 * 60.0, "arm-02")
        self.assertGreater(late.stale_s, 60.0)
        self.assertTrue(any("stale" in r for r in envelope(late).reasons))
        before = self.src.get(-10.0, "arm-02")
        self.assertEqual(before.risk, "unknown")
        self.assertEqual(before.stale_s, NO_DATA_STALE_S)

    def test_worker_id_mapping(self):
        # single device: any worker id maps to it
        self.assertEqual(self.src.get(600.0, "w1").risk, self.src.get(600.0, "arm-02").risk)

    def test_shift_series(self):
        series = shift_series(self.src, 240)
        self.assertEqual(len(series), 241)
        self.assertEqual(series[0][0], 0.0)
        self.assertEqual(series[-1][0], 240.0)
        self.assertTrue(all(isinstance(h, HealthState) for _, h in series))


class TestParsing(unittest.TestCase):
    def test_skips_logs_and_garbage(self):
        lines = ["# sim armband arm-02", "", "not json", '{"bad":', "[1, 2]", '"str"',
                 '{"v":1,"type":"status","dev":"arm-02","ts":%d}' % TS0,
                 tel(TS0), "# log in the middle", tel(TS0 + 2000, risk="caution"),
                 '{"type":"telemetry","dev":"arm-02","ts":"x"}']
        s = Jos3JsonlHealth(lines)
        self.assertEqual(s.n_telemetry("arm-02"), 2)
        self.assertEqual(s.n_lines, len(lines))
        self.assertEqual(s.get(0.0, "arm-02").risk, "ok")
        self.assertEqual(s.get(2.5, "arm-02").risk, "caution")
        self.assertAlmostEqual(s.get(2.5, "arm-02").stale_s, 0.5)
        self.assertIsNone(parse_line("# x"))
        self.assertIsNone(parse_line("[1]"))

    def test_raw_text_input_and_bad_values(self):
        text = "\n".join([tel(TS0, psi=None, hr=None, risk="weird", state=None)])
        h = Jos3JsonlHealth(text).get(0.0, "arm-02")
        self.assertEqual(h.risk, "unknown")
        self.assertIsNone(h.psi)
        self.assertEqual(h.state, "working")

    def test_fall_hold(self):
        lines = [tel(TS0 + k * 2000) for k in range(60)] + [event(TS0 + 10000, "fall")]
        s = Jos3JsonlHealth(lines, fall_hold_s=30)
        self.assertFalse(s.get(9.0, "arm-02").fall)       # before the fall
        self.assertTrue(s.get(10.0, "arm-02").fall)
        self.assertTrue(s.get(39.0, "arm-02").fall)
        self.assertFalse(s.get(41.0, "arm-02").fall)      # hold expired
        self.assertFalse(envelope(s.get(12.0, "arm-02")).can_self_evade)
        self.assertEqual(s.events("arm-02", "fall"), [(10.0, "fall")])

    def test_multi_device_and_robot_ignored(self):
        lines = [tel(TS0, dev="arm-02"), tel(TS0, dev="arm-03", risk="danger"),
                 json.dumps({"v": 1, "type": "telemetry", "dev": "robot-01", "role": "robot", "ts": TS0})]
        s = Jos3JsonlHealth(lines)
        self.assertEqual(s.devs, ["arm-02", "arm-03"])
        self.assertEqual(s.get(1.0, "arm-03").risk, "danger")
        self.assertEqual(s.get(1.0, "arm-02").risk, "ok")
        self.assertEqual(s.get(1.0, "nobody").risk, "unknown")     # ambiguous -> unknown
        self.assertEqual(Jos3JsonlHealth(lines, dev="arm-03").get(1.0, "w1").risk, "danger")
        self.assertEqual(Jos3JsonlHealth(lines, dev_map={"w9": "arm-03"}).get(1.0, "w9").risk, "danger")

    def test_live_feed_out_of_order(self):
        s = Jos3JsonlHealth()
        for line in (tel(TS0 + 4000, risk="warning"), tel(TS0, risk="ok"), tel(TS0 + 2000, risk="caution")):
            s.feed(line)
        self.assertEqual(s.ts0_ms, TS0)
        self.assertEqual([s.get(t, "arm-02").risk for t in (0.0, 2.0, 4.0)], ["ok", "caution", "warning"])


class TestGapsAndFalls(unittest.TestCase):
    def test_shift_series_keeps_short_fall(self):
        """e2e-F2: a fall whose hold ends before the next whole minute still marks that minute."""
        src = Jos3JsonlHealth(fall_hold_s=5.0)
        for m in range(4):
            src.feed(tel(TS0 + m * 60000))
        src.feed(event(TS0 + 70000, "fall"))                   # t = 70 s, held to 75 s
        series = dict(shift_series(src, 3))
        self.assertFalse(src.get(120.0).fall)                   # plain sample misses it
        self.assertTrue(series[2.0].fall)                       # minute 2 covers (60, 120]
        self.assertFalse(series[1.0].fall)
        self.assertFalse(series[3.0].fall)

    def test_missing_numbers_carried_forward(self):
        """phys-F9: a row with psi / core null does not look healthier than the last known."""
        src = Jos3JsonlHealth()
        src.feed(tel(TS0, psi=8.0, core=38.9, risk="danger"))
        src.feed(tel(TS0 + 60000, psi=None, core=None, core_var=None, hr_ok=False,
                     risk="danger"))
        h = src.get(60.0)
        self.assertEqual(h.psi, 8.0)
        self.assertEqual(h.core, 38.9)
        self.assertTrue(h.hr_ok)
        self.assertGreaterEqual(envelope(h).k_total, envelope(src.get(0.0)).k_total - 1e-9)
        src.feed(tel(TS0 + 2 * 60000, risk="unknown", psi=None, core=None, hr_ok=False))
        self.assertEqual(src.get(120.0).risk, "danger")         # unknown >= last known danger
        # too old (> STALE_MAX_S): not carried
        src.feed(tel(TS0 + 10 * 60000, psi=None, core=None, core_var=None, hr_ok=False))
        self.assertIsNone(src.get(600.0).psi)


class TestScriptedStatic(unittest.TestCase):
    def test_static(self):
        h = HealthState(t=0.0, risk="danger", psi=8.0)
        src = StaticHealth(h)
        g = src.get(42.0, "x")
        self.assertEqual((g.t, g.risk, g.psi), (42.0, "danger", 8.0))
        self.assertEqual(h.t, 0.0)   # original unchanged

    def test_scripted_piecewise(self):
        A = HealthState(t=0.0, risk="ok")
        B = HealthState(t=0.0, risk="warning")
        C = HealthState(t=0.0, risk="danger", fall=True)
        src = ScriptedHealth([(10.0, B), (0.0, A), (20.0, C)])   # unsorted on purpose
        self.assertEqual(src.get(-5.0).risk, "ok")
        self.assertEqual(src.get(5.0).risk, "ok")
        self.assertEqual(src.get(10.0).risk, "warning")
        self.assertEqual(src.get(19.99).risk, "warning")
        g = src.get(25.0, "anyone")
        self.assertEqual((g.risk, g.fall, g.t), ("danger", True, 25.0))

    def test_scripted_per_worker(self):
        src = ScriptedHealth({"w1": [(0.0, HealthState(t=0.0, risk="ok"))],
                              "w2": [(0.0, HealthState(t=0.0, risk="danger"))]})
        self.assertEqual(src.get(1.0, "w1").risk, "ok")
        self.assertEqual(src.get(1.0, "w2").risk, "danger")
        self.assertEqual(src.get(1.0, "w3").risk, "unknown")

    def test_shift_series_static(self):
        s = shift_series(StaticHealth(HealthState(t=0.0, risk="ok")), [0, 30, 60])
        self.assertEqual([m for m, _ in s], [0.0, 30.0, 60.0])
        self.assertEqual(s[1][1].t, 1800.0)


@unittest.skipUnless(DEFAULT_EXE.exists(), "JOS-3 exe not built")
class TestRunProgram(unittest.TestCase):
    def test_short_run_to_temp(self):
        out = os.path.join(tempfile.gettempdir(), "proxsim_test_run_program.jsonl")
        try:
            path = run_program(args="--role armband --scenario full_shift --speed 0 --duration-min 2 --truth",
                               out_path=out)
            self.assertTrue(os.path.samefile(os.path.dirname(path), tempfile.gettempdir()))
            src = Jos3JsonlHealth(path)
            self.assertGreater(src.n_telemetry("arm-02"), 30)     # 2 s period
            h = src.get(60.0, "arm-02")
            self.assertLess(h.stale_s, 2.5)
            self.assertIsNotNone(h.truth_core)
        finally:
            if os.path.exists(out):
                os.remove(out)


if __name__ == "__main__":
    unittest.main()
