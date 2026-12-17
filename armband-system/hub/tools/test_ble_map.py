"""Run python -I -B tools/test_ble_map.py. No radios, broker or hub required."""
import asyncio
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ble_map as bm
from test_ble_range import Clock, make_scanner


def report(key, d, dev="arm-fab0"):
    row = dict(dev=dev, d=d, rssi=-67, n=5, nexp=2.2, A=-59, calibrated=True)
    return dict(v=1, pole=key, label=key, kind="pc", readings=[row])


class Tests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "room.json"
        self.room = bm.decode((bm.TOOLS / "room.example.json").read_bytes())
        self.clock = Clock()
        self.state = bm.Map(self.room, self.path, clock=self.clock)

    def tick(self):
        self.clock.t += 1
        return self.state.tick({})["bands"][0]

    def test_position(self):
        target = (3, 3)
        for _ in range(12):
            for key, p in self.room["poles"].items():
                self.state.report(report(key, math.dist(target, (p["x"], p["y"]))))
            band = self.tick()
        self.assertEqual(band["mode"], "2d")
        self.assertLess(math.dist(target, (band["x"], band["y"])), .5)
        self.assertGreater(sum(band["dwell"]["counts"]), 0)
        self.assertEqual(len(band["trail"]), 12)
        self.assertFalse(band["moving"])
        self.assertLessEqual(band["speed_mps"], .02)  # grid convergence at centimetre resolution
        cmd = json.loads(bm.payload(band, self.room))
        self.assertEqual(cmd["x"], band["x"])
        self.assertAlmostEqual(cmd["d"], math.hypot(cmd["x"]-.3, cmd["y"]-.3), places=2)
        self.assertFalse(list(self.path.parent.iterdir()))

    def test_stale_unplaced_and_ring(self):
        self.assertFalse(self.state.report(report("extra", 1))["placed"])
        self.assertEqual(self.tick()["mode"], "none")
        self.state.report(report("main", 3))
        band = self.tick()
        self.assertEqual(band["mode"], "ring")
        self.assertTrue(all(band[k] is None for k in ("x", "y", "r", "moving")))
        self.assertEqual(bm.payload(band, self.room), bm.br.pos_cmd(3))
        self.clock.t += 4
        band = self.tick()
        self.assertEqual(band["mode"], "none")
        self.assertIsNone(bm.payload(band, self.room))

    def test_concave_and_cap(self):
        self.room.update(outline=[[0,0],[9,0],[9,1],[1,1],[1,6.5],[0,6.5]], poles={})
        g = bm.Grid(self.room)
        _, x, y, _ = g.estimate(g.uniform, [])
        self.assertTrue(bm.inside(x, y, g.outline))
        self.assertLessEqual(len(bm.Grid(dict(self.room, width=100, height=100)).points), 20000)

    def test_validation(self):
        for patch in [dict(height=101), dict(units="ft"), dict(walls=[[]]), dict(outline=[]),
                      dict(poles={"bad.id":{}}), dict(doors=[{"at":[0,0],"width":0}]),
                      dict(image=dict(src="../x.png")), dict(zones=[{}]), dict(token="bad"),
                      dict(poles=dict(main=dict(x=12, y=1, label="pc")))]:
            with self.assertRaises(ValueError):
                bm.validate(dict(self.room, **patch))
        for bad in [report("a", -1), report("p", 1, "bad#"), report("?", 1), report("p", 201)]:
            with self.assertRaises(ValueError):
                self.state.report(bad)

    def test_http(self):
        server = bm.start_web(self.state, "test-secret", port=0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def request(path, data=None, origin="https://example.org", method=None, status=200):
            if isinstance(data, dict):
                data = json.dumps(data).encode()
            req = Request(f"http://127.0.0.1:{server.server_port}"+path, data, {"Origin":origin}, method=method)
            try:
                response = urlopen(req, timeout=2)
            except HTTPError as exc:
                response = exc
            with response:
                self.assertEqual(response.code, status)
                self.assertEqual(response.headers["Cache-Control"], "no-store")
                self.assertEqual(response.headers.get("Access-Control-Allow-Origin"),
                                 origin if origin in bm.ORIGINS else None)
                content = response.read()
                self.assertNotIn(b"test-secret", content)
                return json.loads(content) if content else None

        for route in ["/api/report", "/api/room"]:
            request(route, {}, status=403)
            request(route, dict(token="wrong"), status=403)
        for data in [b"", b"{", b"[]", b'{"n":NaN}', b'{"n":1e999}', b"x"*16385]:
            request("/api/report", data, status=400)
        for origin in bm.ORIGINS:
            request("/api/room", origin=origin, method="OPTIONS", status=204)
            request("/api/map", origin=origin)
        request("/api/map")
        request("/other", status=404)
        posted = dict(report("main", 2), token="test-secret")
        self.assertTrue(request("/api/report", posted)["placed"])
        request("/api/room", dict(token="test-secret", poles={"extra":{}}), status=400)
        self.assertFalse(self.path.exists())
        request("/api/room", dict(token="test-secret", poles={"extra":dict(x=1,y=1,label="Here")}))
        self.assertEqual(request("/api/room"), json.loads(self.path.read_text()))
        self.assertNotIn("test-secret", self.path.read_text())

    def test_export(self):
        self.state.report(report("main", 2))
        self.tick()
        pub = bm.Publish(self.path.parent)
        pub.write(self.state)
        b = json.loads(pub.path.read_text())["bands"][0]
        self.assertNotIn("trail", b)
        self.assertNotIn("dwell", b)
        self.assertEqual(b["mode"], "ring")
        pub.close()
        pub.write(self.state)  # delayed worker cannot republish after shutdown
        self.assertFalse(list(self.path.parent.iterdir()))

    def test_fake_scanner(self):
        clock = Clock()
        sc, sleep = make_scanner(lambda t, cb: cb("arm-fab0", -60, 9, "SF-arm-fab0"), clock)
        r = bm.br.Ranger()
        scanner = sc(lambda dev, rssi, *_: r.add(clock(),rssi))
        asyncio.run(scanner.start())
        asyncio.run(sleep(1))
        rows = bm.br.report_rows({"arm-fab0":r}, {}, clock())
        self.state.report(dict(report("main", 2), readings=rows))
        self.assertEqual(self.tick()["mode"], "ring")

    def test_independent_tracks(self):
        for _ in range(5):
            for key in self.room["poles"]:
                self.state.report(report(key, 2))
            self.state.report(report("main", 4, "second"))
            self.tick()
        first, other = self.state.snapshot["bands"]
        self.assertEqual(first["mode"], "2d")
        self.assertEqual(other["mode"], "ring")
        self.assertFalse(other["trail"])
        self.assertEqual(sum(other["dwell"]["counts"]), 0)
        self.clock.t += 121
        self.assertEqual(self.tick()["trail"], [])

    def test_motion(self):
        track = bm.Track(self.state.grid)
        for t in range(6):
            moving, speed = track.motion(t, None, (3, t))
        self.assertTrue(moving)
        self.assertEqual(speed, 1)
        self.assertEqual(track.motion(6, "main", (3,)), (None, None))

    def test_portable_workshop(self):
        template = bm.decode((bm.TOOLS / "room.workshop.example.json").read_bytes())
        state = bm.Map(template, self.path, sim=True, clock=self.clock)
        self.assertEqual(len(state.room["poles"]), 3)
        self.assertEqual(state.tick(bm.simulate(state, 0))["bands"][0]["mode"], "2d")
        self.assertFalse(self.path.exists())

    def test_simulation(self):
        sim = bm.Map(self.room, self.path, sim=True, clock=self.clock)
        for t in (0, 10, 20, 30, 40):
            self.clock.t += 1
            snap = sim.tick(bm.simulate(sim,t))
            self.assertTrue(all(p["simulated"] for p in snap["poles"]))
            self.assertTrue(snap["bands"][0]["simulated"])
            self.assertEqual(snap["bands"][0]["mode"], "2d")


if __name__ == "__main__":
    unittest.main()
