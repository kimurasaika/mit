"""proxsim.export3d: the 3D-app export observes a run without changing it, and its files parse."""
import json
import math
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

from proxsim import export3d as E
from proxsim import params as params_mod
from proxsim import radio as radio_mod
from proxsim import sim as sim_mod
from proxsim import world as world_mod
from proxsim.params import P
from proxsim.sim import run


def _payload(js: str) -> dict:
    """The JSON object of one data/<key>.js file."""
    line = js.splitlines()[1]
    return json.loads(line[line.index("=") + 1:].rstrip(";"))


class TestCaptureIsPassive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.orig = (world_mod.World.step, radio_mod.Radio._emit, radio_mod.Radio._range_meas,
                    sim_mod.resolve, params_mod.VIZ_HZ)
        cls.ref = run("crossing", seed=0, lean=True)
        cls.log, cls.cap = E.capture_run("crossing", seed=0)
        cls.d = E.build_run("crossing", cls.log, cls.cap, title="t", group="g")

    def test_patches_restored(self):
        now = (world_mod.World.step, radio_mod.Radio._emit, radio_mod.Radio._range_meas,
               sim_mod.resolve, params_mod.VIZ_HZ)
        self.assertEqual(now, self.orig)
        self.assertEqual(P.VIZ_HZ, self.orig[4])

    def test_run_identical_to_plain_run(self):
        a, b = self.ref, self.log
        for name in ("cmd", "act", "wxy", "vpose", "vv", "worst", "reason_idx"):
            np.testing.assert_array_equal(getattr(a, name), getattr(b, name), err_msg=name)
        for name in ("S_p", "r_dec", "ttc", "clear", "k_total"):
            np.testing.assert_allclose(getattr(a, name), getattr(b, name), equal_nan=True,
                                       err_msg=name)
        ma, mb = a.metrics(), b.metrics()
        self.assertEqual(ma.min_clearance, mb.min_clearance)
        self.assertTrue(ma.first_stop_t == mb.first_stop_t)

    def test_one_frame_per_tick(self):
        fr = self.d["frames"]
        n = int(round(self.log.scenario.duration / self.log.scenario.dt))
        self.assertEqual(len(fr), n)
        self.assertEqual(self.d["meta"]["n_frames"], n)
        ts = np.array([f["t"] for f in fr])
        np.testing.assert_allclose(np.diff(ts), P.SIM_DT, atol=0.011)
        for f in fr:
            self.assertEqual(len(f["w"]), 1)
            self.assertEqual(len(f["v"]), 1)
            self.assertEqual(len(f["w"][0]), len(E.COLS["w"]))
            self.assertEqual(len(f["v"][0]), len(E.COLS["v"]))
            self.assertIn(f["v"][0][4], (0, 1, 2))
            self.assertIn(f["v"][0][5], (0, 1, 2))
            self.assertLess(f["v"][0][8], len(self.d["reasons"]))

    def test_links_reference_receivers(self):
        n_rx = len(self.d["meta"]["receivers"])
        seen = 0
        for f in self.d["frames"]:
            for w, rx, r, nlos, ok in f.get("links", []):
                seen += 1
                self.assertEqual(w, 0)
                self.assertTrue(0 <= rx < n_rx)
                self.assertIn(nlos, (0, 1, 2, 3))
                self.assertEqual(r is None, ok == 0)
        # UWB at 10 Hz x 3 receivers once the worker is out of the shed
        self.assertGreater(seen, 300)

    def test_first_stop_and_events_match_log(self):
        stops = [e for e in self.d["events"] if e[2] == "STOP"]
        self.assertEqual(stops[0][0], round(self.log.metrics().first_stop_t, 2))
        self.assertEqual(len(self.d["events"]), len(self.log.events()))

    def test_health_series_is_change_only(self):
        rows = self.d["health"]["workers"][0]
        self.assertEqual(rows[0][0], self.d["frames"][0]["t"])
        self.assertEqual(rows[0][1], "ok")
        for a, b in zip(rows, rows[1:]):
            self.assertNotEqual(a[1:], b[1:])

    def test_js_file_is_json_without_nan_or_private_keys(self):
        js = E.to_js("crossing", self.d)
        self.assertTrue(js.startswith("window.PX_DATA=window.PX_DATA||{};\n"))
        obj = _payload(js)
        self.assertNotIn("_exact", js)
        self.assertNotIn("NaN", js)
        self.assertEqual(obj["meta"]["key"], "crossing")
        self.assertEqual(obj["meta"]["disclaimer"], "Simulation only. Not safety-certified.")


class TestFallAndSprintFlags(unittest.TestCase):
    def test_fall_frames(self):
        log, cap = E.capture_run("fall_in_path", seed=0)
        d = E.build_run("fall_in_path", log, cap)
        falling = sum(f["w"][0][5] for f in d["frames"])
        fd = d["meta"]["params"]["fall_duration"]
        self.assertAlmostEqual(falling * P.SIM_DT, fd, delta=2 * P.SIM_DT)
        self.assertIsNotNone(d["meta"]["workers"][0]["fall"])
        self.assertEqual(d["frames"][-1]["w"][0][4], 1)            # still lying at the end

    def test_sprint_frames(self):
        log, cap = E.capture_run("panic_run", seed=0, health="impaired")
        d = E.build_run("panic_run", log, cap)
        sp = d["meta"]["workers"][0]["sprint"]
        n = sum(f["w"][0][11] for f in d["frames"])
        self.assertAlmostEqual(n * P.SIM_DT, sp["t1"] - sp["t0"], delta=2 * P.SIM_DT)
        self.assertAlmostEqual(sp["t0"], log.extra["sprint_t0"]["arm-02"], places=2)


class TestLiveExport(unittest.TestCase):
    def test_run_export_sandbox_settings(self):
        d = E.run_export("crossing", tech="wifi_ftm", tag_side="right")
        self.assertEqual(d["meta"]["tech"], "wifi_ftm")
        self.assertEqual(d["meta"]["workers"][0]["tag_side"], "right")
        self.assertTrue(d["metrics"]["baseline"]["collision"])
        txt = json.dumps(d, allow_nan=False)
        self.assertNotIn("_exact", txt)

    def test_export_log_needs_capture(self):
        with self.assertRaises(ValueError):
            E.export_log(run("radio_dropout", seed=0, lean=True))

    def test_params_vectors(self):
        p = E.build_params()
        healthy = next(v for v in p["envelope_vectors"] if v["name"] == "healthy")
        self.assertEqual(healthy["envelope"]["k_total"], 1)
        self.assertEqual(p["constants"]["SLOW_FACTOR"], P.SLOW_FACTOR)
        self.assertTrue(p["sp_vectors"])
        json.dumps(p, allow_nan=False)


@unittest.skipUnless(E.SUMMARY_MD.exists(), "out/summary.md missing")
class TestMatchesSummary(unittest.TestCase):
    def test_radio_dropout_row_equal(self):
        summary = E.parse_summary()
        if "tech per scenario" not in summary["run"] or "seed 0" not in summary["run"]:
            self.skipTest("summary.md is not the default run")
        spec = next(s for s in E.RUN_KEYS if s["key"] == "radio_dropout")
        d, _ = E.export_run_key(spec)
        chk = E.check_against_summary("radio_dropout", d, summary)
        self.assertTrue(chk)
        self.assertTrue(all(c[3] for c in chk), chk)
        fs = [f for f in d["frames"] if f["v"][0][10] & 1]
        self.assertEqual(len(fs), d["metrics"]["failsafe_frames"])

    def test_summary_rows_parsed(self):
        summary = E.parse_summary()
        names = [r["scenario"] for r in summary["rows"]]
        self.assertIn("crossing", names)
        row = summary["rows"][names.index("crossing")]
        self.assertTrue(row["num"]["baseline_collision"])
        self.assertIsInstance(row["num"]["min_clearance"], float)


@unittest.skipUnless(shutil.which("node"), "node not on PATH")
class TestNodeParses(unittest.TestCase):
    def test_written_files_load_in_node(self):
        log, cap = E.capture_run("radio_dropout", seed=0)
        d = E.build_run("radio_dropout", log, cap)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            p = E.write_key(out, "radio_dropout", d)
            q = E.write_index(out, [dict(key="radio_dropout", title="x", group="radio",
                                         duration=30, note="", kind="run")],
                              dict(rows=[], disclaimer=E.DISCLAIMER))
            self.assertIsNone(E.node_check([p, q]))
            self.assertEqual(E.read_index(out)[0]["key"], "radio_dropout")
        self.assertTrue(math.isclose(d["meta"]["frame_dt"], P.SIM_DT))


if __name__ == "__main__":
    unittest.main()
