#!/usr/bin/env python3
"""Tests for tools/imu_record.py (standard library only: a fake band on a fake serial port, a fake clock).

Run from armband-system/hub:  python -I -B tools/test_imu_record.py
"""
import csv
import io
import json
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imu_record as ir  # noqa: E402

WT_LINE = "# wt 5000 hammer hammer r 0.68 j 0.486 d 0.76 s 0.55 2.03 a 0.68 2.02 w 20.1 t 30"


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeSer:
    """The band's port: answers imu_rec like the firmware; while on, every read() is 40 ms of band time and one
    '# imu' line (and a '# wt' line every 25 samples). mode: ok / refuse / silent."""

    def __init__(self, clock, mode="ok", task="hammer"):
        self.clock, self.mode, self.task = clock, mode, task
        self.on, self.out, self.sent, self.ms, self.n = False, b"", [], 0, 0

    @property
    def in_waiting(self):
        return len(self.out)

    def write(self, b):
        msg = json.loads(b.decode())
        self.sent.append(msg)
        if msg.get("cmd") != "imu_rec":
            return
        if self.mode == "refuse":
            self.out += b"# unknown cmd imu_rec\n"
            return
        self.on = msg["on"]
        d = ("on %d s" % msg.get("ttl_s", 600)) if self.on else "off hub"
        self.out += (json.dumps({"v": 1, "type": "event", "dev": "arm-01", "ev": "imu_rec", "detail": d}) + "\n").encode()

    def reset_input_buffer(self):
        self.out = b""

    def read(self, n):
        self.clock.t += 0.04
        if self.on and self.mode == "ok":
            self.ms += 40
            self.n += 1
            self.out += ("# imu %d %d %d %d\n" % (self.ms, 1000, -20 + self.n % 7, 15)).encode()
            if self.n % 25 == 0:
                self.out += ("# wt %d %s %s r 0.70 j 0.400 d 0.70 s 0.60 2.00 a 0.70 2.00 w 18.0 t -\n"
                             % (self.ms, self.task, self.task)).encode()
            self.out += b"{\"v\":1,\"type\":\"telemetry\",\"dev\":\"arm-01\"}\n" if self.n % 50 == 0 else b""
        chunk, self.out = self.out[:n], self.out[n:]
        return chunk


class ParseTests(unittest.TestCase):
    def test_plan(self):
        self.assertEqual(ir.parse_plan("hammer:60, walk:30"), [("hammer", 60), ("walk", 30)])
        self.assertEqual(ir.parse_plan("Carry:5"), [("carry", 5)])
        for bad in ("", "hammer", "hammer:x", "hammer:4", "hammer:4000", "ham mer:10", "a" * 25 + ":10"):
            with self.assertRaises(ValueError, msg=bad):
                ir.parse_plan(bad)

    def test_imu_line(self):
        self.assertEqual(ir.parse_imu("# imu 1234 -584 136 812"), (1234, -584, 136, 812))
        for bad in ("# imu 1 2 3", "# imu a b c d", "imu 1 2 3 4", "# imu_rec: lines", "# wt 1 - -"):
            self.assertIsNone(ir.parse_imu(bad), bad)

    def test_wt_line(self):
        w = ir.parse_wt(WT_LINE)
        self.assertEqual(w["ms"], 5000)
        self.assertEqual(w["task"], "hammer")
        self.assertAlmostEqual(w["jerk"], 0.486)
        self.assertAlmostEqual(w["arm_hz"], 2.02)
        self.assertAlmostEqual(w["step_ac"], 0.55)
        self.assertEqual(w["tilt"], 30.0)
        w = ir.parse_wt("# wt 7 - - r 0.02 j 0.013 d 0.01 s 0.14 2.16 a 0.08 2.16 w 0.2 t -")
        self.assertIsNone(w["task"])
        self.assertIsNone(w["raw"])
        self.assertIsNone(w["tilt"])
        self.assertIsNone(w["gait"])  # older firmware: no gait / moving
        self.assertIsNone(w["moving"])
        w = ir.parse_wt(WT_LINE + " g -0.19 m 0")
        self.assertAlmostEqual(w["gait"], -0.19)
        self.assertIs(w["moving"], False)
        self.assertIs(ir.parse_wt(WT_LINE + " g 0.62 m 1")["moving"], True)
        self.assertIsNone(ir.parse_wt(WT_LINE + " g 0.62 m -1")["moving"])
        for bad in ("# wt", "# wt x - -", "# wt 7 - - r 0.02 j", "# wt 7 - - r 0.02 j 0.1 d 0.1 s 0.1 2 a 0.1 2 w 1",
                    "# wt 7 - - q 1 r 0.02 j 0.1 d 0.1 s 0.1 2 a 0.1 2 w 1 t 3", "# imu 1 2 3 4"):
            self.assertIsNone(ir.parse_wt(bad), bad)

    def test_event_and_cmd(self):
        self.assertEqual(ir.imu_rec_event('{"v":1,"type":"event","ev":"imu_rec","detail":"on 75 s"}'), "on 75 s")
        self.assertIsNone(ir.imu_rec_event('{"v":1,"type":"event","ev":"calib","detail":"x"}'))
        self.assertIsNone(ir.imu_rec_event("# imu 1 2 3 4"))
        self.assertIsNone(ir.imu_rec_event("{bad json"))
        self.assertEqual(ir.cmd(True, 75), {"v": 1, "type": "cmd", "cmd": "imu_rec", "on": True, "ttl_s": 75})
        self.assertEqual(ir.cmd(True, 99999)["ttl_s"], 3600)
        self.assertEqual(ir.cmd(False), {"v": 1, "type": "cmd", "cmd": "imu_rec", "on": False})

    def test_summarize(self):
        imu = [{"band_ms": 40 * i, "label": "hammer"} for i in range(26)]
        wt = [dict(ir.parse_wt(WT_LINE), label="hammer"), dict(ir.parse_wt(WT_LINE), label="hammer", task=None)]
        out = ir.summarize(imu, wt)
        self.assertIn("hammer      26 samples    1.0 s (25.0 Hz) | band: hammer 1, none 1", out[0])
        self.assertIn("arm 0.680 @ 2.0 Hz", out[1])
        self.assertIn("tilt 30.0 deg", out[1])
        self.assertEqual(ir.summarize([], []), [])


class RunTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def go(self, argv, mode="ok", answers=None):
        clock = Clock()
        ser = FakeSer(clock, mode)
        out = io.StringIO()
        answers = list(answers or [])
        ui = ir.UI(yes="--yes" in argv, out=out, inp=lambda _p: answers.pop(0) if answers else "",
                   sleep=lambda s: None)
        code = ir.main(["--serial", "COM99", "--out", self.tmp] + argv, band=ir.Band(ser, clock), ui=ui, clock=clock)
        return code, ser, out.getvalue()

    def test_plan_recorded_labelled_and_saved(self):
        code, ser, text = self.go(["--plan", "hammer:6,walk:5", "--yes"])
        self.assertEqual(code, 0, text)
        ons = [m for m in ser.sent if m.get("on")]
        self.assertEqual([m["ttl_s"] for m in ons], [6 + ir.TTL_SLACK_S, 5 + ir.TTL_SLACK_S])
        self.assertEqual(ser.sent[-1], ir.cmd(False))  # always off at the end
        files = sorted(os.listdir(self.tmp))
        self.assertEqual(len(files), 2)
        with open(os.path.join(self.tmp, [f for f in files if not f.endswith("-wt.csv")][0]), newline="") as f:
            rows = list(csv.DictReader(f))
        labels = [r["label"] for r in rows]
        self.assertTrue(140 <= labels.count("hammer") <= 152, labels.count("hammer"))  # 6 s at 25 Hz
        self.assertTrue(115 <= labels.count("walk") <= 127, labels.count("walk"))
        self.assertEqual(rows[0]["ax_mg"], "1000")
        with open(os.path.join(self.tmp, [f for f in files if f.endswith("-wt.csv")][0]), newline="") as f:
            wt = list(csv.DictReader(f))
        self.assertTrue(len(wt) >= 9)
        self.assertEqual(wt[0]["task"], "hammer")
        self.assertEqual(wt[0]["tilt"], "")
        self.assertIn("band: hammer", text)
        self.assertIn("starting in 3...", text)

    def test_skip_and_quit(self):
        code, ser, text = self.go(["--plan", "hammer:5,walk:5"], answers=["s", "q"])
        self.assertEqual(code, 1)
        self.assertIn("nothing recorded", text)
        self.assertEqual(os.listdir(self.tmp), [])
        self.assertEqual(ser.sent, [ir.cmd(False)])

    def test_refused_by_old_firmware(self):
        code, ser, text = self.go(["--label", "carry", "--secs", "20", "--yes"], mode="refuse")
        self.assertEqual(code, 2)
        self.assertIn("refused imu_rec", text)

    def test_silent_band_stops_early(self):
        clock_before = 100.0
        code, ser, text = self.go(["--secs", "60", "--yes"], mode="silent")
        self.assertEqual(code, 2)
        self.assertIn("no IMU lines", text)
        self.assertEqual(ser.sent[-1], ir.cmd(False))
        self.assertLess(ser.clock.t - clock_before, 10)  # gave up after NO_DATA_S, not 60 s

    def test_bad_args(self):
        with self.assertRaises(SystemExit):
            ir.parse_args(["--serial", "COM8", "--plan", "hammer"])
        with self.assertRaises(SystemExit):
            ir.parse_args(["--plan", "hammer:10"])  # no port
        a = ir.parse_args(["--serial", "COM8"])
        self.assertEqual((a.label, a.secs), ("hammer", 60))


if __name__ == "__main__":
    unittest.main()
