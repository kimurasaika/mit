#!/usr/bin/env python3
"""Tests for tools/ble_range.py (standard library only: a fake scanner and clock, no Bluetooth).

Run from armband-system/hub:  python -I -B tools/test_ble_range.py
"""
import asyncio
import io
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ble_range as br  # noqa: E402

MD = {0xFFFF: bytes([ord("S"), ord("F"), 1, 9])}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def make_scanner(feed, clock):
    """A scanner class whose start() schedules feed(clock, on_adv) on each sleep tick (via the shared clock)."""

    class FakeScanner:
        def __init__(self, on_adv, all_devices=False):
            self.on_adv, self.all_devices = on_adv, all_devices
            FakeScanner.inst = self

        async def start(self):
            pass

        async def stop(self):
            pass

    async def sleep(s):
        end = clock.t + s
        while clock.t < end - 1e-9:
            clock.t += 0.1  # 10 advertisements per second
            feed(clock.t, FakeScanner.inst.on_adv)

    return FakeScanner, sleep


def rssi_at(d, a=-60.0, n=2.0):
    return a - 10 * n * math.log10(d)


class MathTests(unittest.TestCase):
    def test_band_id_and_tx(self):
        self.assertEqual(br.band_id("SF-arm-fab0", {}), "arm-fab0")
        self.assertEqual(br.band_id(None, MD), "?")
        self.assertIsNone(br.band_id("LE_WH-1000XM4", {76: b"\x02\x15"}))
        self.assertIsNone(br.band_id("SF-", {}))
        self.assertEqual(br.tx_power(MD), 9)
        self.assertEqual(br.tx_power({0xFFFF: bytes([83, 70, 1, 0xF4])}), -12)
        self.assertIsNone(br.tx_power({0xFFFF: b"SF"}))
        self.assertIsNone(br.tx_power({}))

    def test_distance_and_zone(self):
        self.assertAlmostEqual(br.distance(-60, -60, 2), 1.0)
        self.assertAlmostEqual(br.distance(-80, -60, 2), 10.0)
        self.assertAlmostEqual(br.distance(-66.02, -60, 2), 2.0, places=2)
        self.assertEqual(br.zone(0.5), "NEAR")
        self.assertEqual(br.zone(2.0), "MID")
        self.assertEqual(br.zone(7.0), "FAR")

    def test_fit(self):
        a, n = br.fit([(1.0, -62.0)])
        self.assertAlmostEqual(a, -62.0)
        self.assertEqual(n, br.DEFAULT_N)
        a, n = br.fit([(2.0, rssi_at(2.0, -60, 2.0))], n_default=2.0)  # one point away from 1 m
        self.assertAlmostEqual(a, -60.0, places=3)
        a, n = br.fit([(1.0, rssi_at(1.0, -58, 2.6)), (3.0, rssi_at(3.0, -58, 2.6)), (5.0, rssi_at(5.0, -58, 2.6))])
        self.assertAlmostEqual(a, -58.0, places=3)
        self.assertAlmostEqual(n, 2.6, places=3)
        with self.assertRaises(ValueError):
            br.fit([(1.0, -60.0), (3.0, -58.0)])  # farther but stronger: n < 0
        with self.assertRaises(ValueError):
            br.fit([])

    def test_ranger_window_median_spread(self):
        r = br.Ranger(a=-60, n=2.0, window_s=2.0)
        self.assertIsNone(r.estimate(0))
        for i, v in enumerate([-66, -65, -67, -66, -90, -66, -64, -66, -67, -66]):  # one deep fade
            r.add(i * 0.1, v)
        r.add(0.95, 5)   # nonsense values ignored
        r.add(0.95, None)
        e = r.estimate(1.0)
        self.assertEqual(e["n"], 10)
        self.assertEqual(e["rssi"], -66)  # the fade does not move the median
        self.assertAlmostEqual(e["d"], 2.0, places=1)
        self.assertEqual(e["zone"], "MID")
        self.assertTrue(e["d_lo"] <= e["d"] <= e["d_hi"])
        self.assertIsNone(r.estimate(5.0))  # all older than the window


class RunTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.cal = os.path.join(self.tmp, "ble_cal.json")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def go(self, argv, d_true, others=True, band=True, a=-60.0, n=2.0):
        clock = Clock()

        def feed(t, on_adv):
            if band:
                on_adv("arm-fab0", round(rssi_at(d_true, a, n) + (1 if int(t * 10) % 2 else -1)), 9, "SF-arm-fab0")
            if others and "--scan" in argv:  # the real Scanner drops non-bands unless --scan (Scanner._cb)
                on_adv("LE_WH-1000XM4", -58, None, "LE_WH-1000XM4")

        sc, sleep = make_scanner(feed, clock)
        out = io.StringIO()
        args = br.parse_args(["--cal", self.cal] + argv)
        code = asyncio.run(br.run(args, scanner_cls=sc, clock=clock, out=out, sleep=sleep))
        return code, out.getvalue()

    def test_calibrate_two_points_then_measure(self):
        code, text = self.go(["--calibrate", "1.0", "--secs", "6", "--dev", "arm-fab0"], 1.0, a=-61.0, n=2.4)
        self.assertEqual(code, 0, text)
        self.assertIn("model A -61.0 dBm at 1 m", text)
        code, text = self.go(["--calibrate", "4.0", "--secs", "6", "--dev", "arm-fab0"], 4.0, a=-61.0, n=2.4)
        self.assertEqual(code, 0, text)
        with open(self.cal) as f:
            c = json.load(f)["arm-fab0"]
        self.assertAlmostEqual(c["n"], 2.4, delta=0.1)
        self.assertEqual(len(c["points"]), 2)
        code, text = self.go(["--truth", "2.5", "--secs", "4", "--dev", "arm-fab0"], 2.5, a=-61.0, n=2.4)
        self.assertEqual(code, 0, text)
        self.assertRegex(text, r"arm-fab0 at 2\.50 m: median estimate 2\.[3-7]\d m")
        self.assertIn("saved", text)
        self.assertTrue(os.listdir(os.path.join(self.tmp, "ble")))

    def test_scanner_filters_non_bands(self):
        got = []
        sc = br.Scanner(lambda *x: got.append(x))

        class Dev:
            name, address = None, "AA:BB"

        class Adv:
            def __init__(self, name, md, rssi):
                self.local_name, self.manufacturer_data, self.rssi = name, md, rssi

        sc._cb(Dev(), Adv("LE_WH-1000XM4", {}, -58))
        sc._cb(Dev(), Adv("SF-arm-fab0", MD, -63))
        self.assertEqual(got, [("arm-fab0", -63, 9, "SF-arm-fab0")])
        sc.all_devices = True
        sc._cb(Dev(), Adv(None, {}, -70))
        self.assertEqual(got[-1], ("AA:BB", -70, None, "AA:BB"))

    def test_live_lines_only_bands(self):
        code, text = self.go(["--secs", "2"], 0.5)
        self.assertEqual(code, 0)
        self.assertIn("arm-fab0", text)
        self.assertNotIn("WH-1000XM4", text)
        self.assertIn("NEAR", text)

    def test_no_band_heard(self):
        code, text = self.go(["--secs", "20"], 1.0, band=False)
        self.assertEqual(code, 1)
        self.assertIn("no SF-* band heard", text)

    def test_scan_lists_everything(self):
        code, text = self.go(["--scan", "--secs", "2", "--quiet"], 1.0)
        self.assertEqual(code, 0)
        self.assertIn("LE_WH-1000XM4", text)
        self.assertIn("SF-arm-fab0", text)

    def test_bad_calibration_refused(self):
        self.go(["--calibrate", "1.0", "--secs", "4"], 1.0)
        code, text = self.go(["--calibrate", "3.0", "--secs", "4"], 0.5)  # band was closer than it says
        self.assertEqual(code, 1)
        self.assertIn("outside", text)

    def test_web_page_and_api(self):
        import urllib.request
        live = br.Live()
        srv = br.start_web(live, "127.0.0.1", 0)
        try:
            port = srv.server_address[1]
            page = urllib.request.urlopen("http://127.0.0.1:%d/" % port, timeout=5).read().decode()
            self.assertIn("api/distance", page)
            self.assertIn("b.age_s < 6.0", page)
            j = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/distance" % port, timeout=5).read())
            self.assertEqual(j["bands"], {})
            e = br.Ranger(-60, 2.0)
            for i in range(5):
                e.add(i, -66)
            live.set("arm-fab0", e.estimate(4), True, wall=100.0)
            j = live.snapshot(wall=102.5)
            b = j["bands"]["arm-fab0"]
            self.assertAlmostEqual(b["d"], 2.0, places=1)
            self.assertEqual((b["zone"], b["calibrated"], b["age_s"]), ("MID", True, 2.5))
            with self.assertRaises(urllib.error.HTTPError):
                urllib.request.urlopen("http://127.0.0.1:%d/x" % port, timeout=5)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_web_run_keeps_going_without_band(self):
        code, text = self.go(["--web", "0", "--secs", "15"], 1.0, band=False)
        self.assertEqual(code, 0, text)  # the page stays up and says "no band"
        self.assertRegex(text, r"distance page: http://127\.0\.0\.1:\d+/")

    def test_running_page_picks_up_new_calibration(self):
        clock = Clock()
        cal = self.cal
        state = {"n": 0}

        def feed(t, on_adv):
            on_adv("arm-fab0", -66, 9, "SF-arm-fab0")
            state["n"] += 1
            if state["n"] == 30:  # another window calibrates: A -66 at 1 m
                with open(cal, "w") as f:
                    json.dump({"arm-fab0": {"A": -66.0, "n": 2.0, "points": [[1.0, -66.0]]}}, f)
                os.utime(cal, (clock.t + 5, clock.t + 5))

        sc, sleep = make_scanner(feed, clock)
        out = io.StringIO()
        args = br.parse_args(["--cal", cal, "--secs", "8", "--every", "1"])
        code = asyncio.run(br.run(args, scanner_cls=sc, clock=clock, out=out, sleep=sleep))
        text = out.getvalue()
        self.assertEqual(code, 0)
        self.assertIn("calibration reloaded", text)
        self.assertIn("~ 1.00 m", text.splitlines()[-1])

    def test_mqtt_sends_pos_per_band(self):
        sent = []

        class FakePub:
            def __init__(self, hostport, say):
                self.hostport, self.sent = hostport, 0
                say("fake mqtt %s" % hostport)

            def send(self, dev, d):
                sent.append((dev, d))
                self.sent += 1
                return True

            def stop(self):
                sent.append("stopped")

        clock = Clock()
        sc, sleep = make_scanner(lambda t, on_adv: on_adv("arm-fab0", -66, 9, "SF-arm-fab0"), clock)
        out = io.StringIO()
        args = br.parse_args(["--cal", self.cal, "--secs", "6", "--mqtt"])
        code = asyncio.run(br.run(args, scanner_cls=sc, clock=clock, out=out, sleep=sleep, publisher_cls=FakePub))
        self.assertEqual(code, 0)
        self.assertIn("fake mqtt 127.0.0.1:1883", out.getvalue())
        self.assertEqual(sent[-1], "stopped")
        self.assertTrue(len(sent) >= 4)
        self.assertTrue(all(dev == "arm-fab0" and 0 < d < 10 for dev, d in sent[:-1]))
        self.assertIn("cmd pos sent: %d" % (len(sent) - 1), out.getvalue())
        # the payload the firmware parses (json_io: cmd pos, d 0..200)
        self.assertEqual(json.loads(br.pos_cmd(2.345)), {"v": 1, "type": "cmd", "cmd": "pos", "d": 2.35})
        self.assertEqual(json.loads(br.pos_cmd(900))["d"], 200.0)
        self.assertEqual(br.parse_args(["--mqtt", "10.0.0.5:1884"]).mqtt, "10.0.0.5:1884")
        self.assertIsNone(br.parse_args([]).mqtt)
        # no position while calibrating
        sent.clear()
        args = br.parse_args(["--cal", self.cal, "--calibrate", "1.0", "--secs", "3", "--mqtt"])
        asyncio.run(br.run(args, scanner_cls=sc, clock=clock, out=io.StringIO(), sleep=sleep, publisher_cls=FakePub))
        self.assertEqual(sent, [])

    def test_args(self):
        with self.assertRaises(SystemExit):
            br.parse_args(["--truth", "0"])
        with self.assertRaises(SystemExit):
            br.parse_args(["--window", "0"])


class PoleTests(unittest.TestCase):
    def test_reporting(self):
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        rows = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                rows.append(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{"placed":false}')

            def log_message(self, *args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        clock = Clock()
        scanner, tick = make_scanner(lambda t, cb: cb("arm-fab0", -62, None, "SF-arm-fab0"), clock)

        async def sleep(dt):
            await tick(dt)
            await asyncio.sleep(.012)

        a = br.parse_args(["--pole", "pc-2", "--label", "Laptop", "--token", "test-value",
                           "--report", "http://127.0.0.1:%s" % server.server_port, "--secs", "3.1",
                           "--cal", "missing", "--every", ".2", "--quiet"])
        out = io.StringIO()
        try:
            self.assertEqual(asyncio.run(br.run(a, scanner, clock, out, sleep)), 0)
        finally:
            server.shutdown()
            server.server_close()
        self.assertEqual(len(rows), 3)
        self.assertEqual(out.getvalue().count("place this pole"), 1)
        self.assertEqual(rows[0], dict(v=1, token="test-value", kind="pc", pole="pc-2", label="Laptop",
                                      readings=[dict(dev="arm-fab0", rssi=-62, d=br.distance(-62), n=10,
                                                     A=br.DEFAULT_A, nexp=br.DEFAULT_N, calibrated=False)]))
        # No listener, no band. The scanner must continue beyond the old 12 second limit.
        a.secs = 15
        scanner, tick = make_scanner(lambda t, cb: None, clock)
        self.assertEqual(asyncio.run(br.run(a, scanner, clock, out, tick)), 0)

    def test_private_prompt(self):
        from unittest.mock import patch
        with patch("getpass.getpass", return_value="test-value") as prompt:
            args = br.parse_args(["--report", "http://localhost:8098", "--pole", "pc-2", "--token", "-"])
        self.assertEqual(args.token, "test-value")
        prompt.assert_called_once()

    def test_requires_id_and_token(self):
        for extra in (["--token", "abc"], ["--pole", "pc"]):
            with self.assertRaises(SystemExit):
                br.parse_args(["--report", "http://localhost"] + extra)


if __name__ == "__main__":
    unittest.main()
