"""Tests for tools/server.py (the sandbox server). stdlib unittest only.

    cd proximity-3d
    python -m unittest tools.test_server -v        (or: python tools/test_server.py)

Starts the server on a free port (bind port 0) in a thread, with the layout folder in a temp dir
(nothing is written inside proximity-3d), and stops it at the end. Runs real proxsim simulations.
"""
from __future__ import annotations

import http.client
import json
import math
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import server as S  # noqa: E402

ROOT = HERE.parent


def load_data_js(key: str) -> dict:
    """data/<key>.js -> dict (line 2 is window.PX_DATA["key"]={...};)."""
    text = (ROOT / "data" / f"{key}.js").read_text(encoding="utf-8").splitlines()[1]
    return json.loads(text[text.index("=") + 1:].rstrip().rstrip(";"))


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if S.PROXSIM_ERR:
            raise unittest.SkipTest("proxsim not importable: " + S.PROXSIM_ERR)
        cls.tmp = Path(tempfile.mkdtemp(prefix="px3d_srv_"))
        cls.httpd = S.make_server(0, layout_dir=cls.tmp / "layouts", quiet=True)
        cls.port = cls.httpd.server_address[1]
        cls.th = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.th.start()
        cls.timings = {}

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.th.join(5)
        shutil.rmtree(cls.tmp, ignore_errors=True)
        if cls.timings:
            print("\n[timings] " + ", ".join(f"{k}: {v:.2f} s" for k, v in cls.timings.items()))

    # -- helpers
    def req(self, method, path, body=None, headers=None, raw=False):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=120)
        h = {"Host": f"127.0.0.1:{self.port}"}
        if body is not None and not isinstance(body, (bytes, str)):
            body = json.dumps(body)
            h["Content-Type"] = "application/json"
        h.update(headers or {})
        c.request(method, path, body=body, headers=h)
        r = c.getresponse()
        data = r.read()
        ctype = r.getheader("Content-Type") or ""
        c.close()
        if raw:
            return r.status, ctype, data
        return r.status, (json.loads(data) if ctype.startswith("application/json") else data)

    def run_ok(self, settings, name=None):
        t = time.perf_counter()
        st, d = self.req("POST", "/api/run", settings)
        dt = time.perf_counter() - t
        self.assertEqual(st, 200, d)
        if name:
            self.timings[name] = dt
        for k in ("meta", "frames", "health", "events", "metrics", "sandbox"):
            self.assertIn(k, d)
        self.assertEqual(d["meta"]["schema"], 1)
        self.assertEqual(d["meta"]["disclaimer"], S.DISCLAIMER)
        self.assertEqual(len(d["frames"]), d["meta"]["n_frames"])
        return d

    def bad(self, settings, code=400, contains=None):
        st, d = self.req("POST", "/api/run", settings)
        self.assertEqual(st, code, d)
        self.assertFalse(d["ok"])
        self.assertNotIn("Traceback", d["error"])
        if contains:
            self.assertIn(contains, d["error"])
        return d

    # -- API basics
    def test_ping_scenarios_constants(self):
        st, d = self.req("GET", "/api/ping")
        self.assertEqual(st, 200)
        self.assertTrue(d["ok"] and d["proxsim"]["ok"])
        self.assertIn("crossing", d["scenarios"])
        st, d = self.req("GET", "/api/scenarios")
        self.assertEqual(st, 200)
        keys = [b["key"] for b in d["bases"] if "error" not in b]
        self.assertIn("crossing", keys)
        cr = next(b for b in d["bases"] if b["key"] == "crossing")
        self.assertAlmostEqual(cr["machines"][0]["speed_kmh"], 12.0, places=3)
        self.assertEqual(cr["workers"][0]["cross"], [45.0, 30.0])
        self.assertEqual(d["bounds"], list(S.BOUNDS))
        st, d = self.req("GET", "/api/constants")
        self.assertEqual(st, 200)
        self.assertIn("T_R_SENSE_BY_TECH", d["derived"])
        self.assertEqual(sorted(d["presets"]), ["caution", "danger", "healthy", "impaired", "warning"])
        self.assertTrue(len(d["sp_vectors"]) >= 12)

    def test_construction_drive_discovery(self):
        """The construction site is a drive-only base: listed for LIVE DATA (ping, scenarios
        drive_bases), never in /api/run, /api/facts or the panel's bases."""
        st, d = self.req("GET", "/api/ping")
        self.assertEqual(st, 200)
        self.assertEqual(d["hub"]["drive_bases"], ["construction_site"])
        self.assertEqual(d["scenarios"], list(S.BASES))
        st, d = self.req("GET", "/api/scenarios")
        self.assertEqual(st, 200)
        self.assertEqual([b["key"] for b in d["bases"]], list(S.BASES))
        self.assertEqual(len(d["drive_bases"]), 1)
        db = d["drive_bases"][0]
        self.assertEqual((db["key"], db["group"], db["default_worker"], db["default_worker_index"]),
                         ("construction_site", "construction", "arm-09", 8))
        self.assertEqual((db["duration"], db["max_duration"], db["realtime_max"]), (120, 180, 2))
        self.assertEqual(len(db["workers"]), 16)
        self.assertEqual(db["workers"][8], {"id": "arm-09", "role": "Labourer"})
        self.assertTrue(all(w["role"] for w in db["workers"]))
        self.assertEqual(db["assist"], {"radius_m": 40, "n": 2, "hurry_mps": 1.6, "stop_m": 1.2})
        self.assertNotIn("construction_site", S.settings_schema()["bases"])
        for path in ("/api/run", "/api/facts"):
            st, e = self.req("POST", path, {"base": "construction_site"})
            self.assertEqual(st, 400, e)
            self.assertIn("base: expected one of", e["error"])
        with self.assertRaises(S.BadRequest):
            S.validate_layout({"schema": 2, "kind": "layout", "props": [],
                               "sandbox": {"base": "construction_site"}})

    def test_unknown_endpoint_and_methods(self):
        self.assertEqual(self.req("GET", "/api/nope")[0], 404)
        self.assertEqual(self.req("GET", "/api/run")[0], 405)
        self.assertEqual(self.req("POST", "/index.html", {"a": 1})[0], 405)
        self.assertEqual(self.req("DELETE", "/api/layout")[0], 405)

    # -- static files + traversal
    def test_static_files(self):
        st, ct, body = self.req("GET", "/", raw=True)
        self.assertEqual(st, 200)
        self.assertTrue(ct.startswith("text/html"))
        self.assertIn(b"src/main.js", body)
        for path, ctype in [("/src/main.js", "text/javascript"), ("/src/style.css", "text/css"),
                            ("/vendor/three.module.min.js", "text/javascript"),
                            ("/data/crossing.js", "text/javascript"),
                            ("/src/sandbox/index.js", "text/javascript")]:
            st, ct, _ = self.req("GET", path, raw=True)
            self.assertEqual(st, 200, path)
            self.assertTrue(ct.startswith(ctype), (path, ct))
        st, ct, body = self.req("HEAD", "/src/main.js", raw=True)
        self.assertEqual((st, body), (200, b""))

    def test_traversal_and_listing_blocked(self):
        bad = ["/..%2fREADME.md", "/src/..%2f..%2fREADME.md", "/%2e%2e/%2e%2e/proximity-sim/README.md",
               "/src/%2e%2e/%2e%2e/proximity-sim/proxsim/sim.py", "/src/..%5c..%5cREADME.md",
               "/src\\..\\README.md", "/C:/Windows/win.ini", "/C%3A/Windows/win.ini",
               "//etc/passwd", "/%252e%252e/README.md", "/src/%00main.js", "/README.md",
               "/tools/server.py", "/SPEC-3D.md", "/src/", "/data", "/src/.hidden",
               "/../proximity-sim/README.md", "/src/../../proximity-sim/README.md",
               "/layouts/layout.json"]
        for p in bad:
            st, _ = self.req("GET", p)
            self.assertEqual(st, 404, p)
        self.assertIsNone(S.resolve_static(S.ROOT, "/src/../../proximity-sim/README.md"))
        self.assertIsNone(S.resolve_static(S.ROOT, str(S.ROOT / "README.md")))

    def test_host_and_origin_checks(self):
        st, _ = self.req("GET", "/api/ping", headers={"Host": "evil.example:80"})
        self.assertEqual(st, 403)
        st, _ = self.req("POST", "/api/run", {"base": "crossing"},
                         headers={"Origin": "http://evil.example"})
        self.assertEqual(st, 403)
        st, _ = self.req("GET", "/api/ping", headers={"Host": f"localhost:{self.port}"})
        self.assertEqual(st, 200)

    # -- runs
    def test_run_untouched_reproduces_export(self):
        d = self.run_ok({"base": "crossing"}, "crossing 32 s")
        ref = load_data_js("crossing")
        self.assertEqual(d["metrics"]["first_stop"], ref["metrics"]["first_stop"])
        self.assertEqual(d["metrics"]["min_clearance"], ref["metrics"]["min_clearance"])
        self.assertEqual(d["meta"]["obstacles"], ref["meta"]["obstacles"])
        self.assertEqual(d["events"], ref["events"])
        self.assertTrue(d["metrics"]["baseline"]["collision"])
        self.assertLess(d["sandbox"]["timing"]["total_s"], 5.0)

    def test_run_edits(self):
        d = self.run_ok({"base": "crossing", "tech": "wifi_ftm",
                         "machine": {"speed_kmh": 18, "brake_decel": 2.0, "receivers": 2},
                         "worker": {"health": "danger", "facing": "away", "walk_speed": 1.6}},
                        "crossing edited")
        self.assertEqual(d["meta"]["tech"], "wifi_ftm")
        v = d["meta"]["vehicles"][0]
        self.assertAlmostEqual(v["v_cruise"], 5.0, places=2)
        self.assertEqual(len(v["receivers"]), 2)
        self.assertEqual(v["a_brake"], 2.0)
        self.assertIn("danger", d["meta"]["workers"][0]["health_source"])
        self.assertEqual(d["meta"]["workers"][0]["tag_side"], "right")   # away from a west tractor
        self.assertEqual(d["health"]["workers"][0][0][1], "danger")
        self.assertFalse(d["metrics"]["collision"])

        d = self.run_ok({"base": "crossing",
                         "machine": {"lane_start": [0, 10], "lane_end": [90, 40]},
                         "worker": {"start": [40, 0], "cross": [45, 25], "timing": "collide"}})
        self.assertEqual(d["meta"]["vehicles"][0]["path"], [[0, 10], [90, 40]])
        self.assertTrue(d["meta"]["obstacles"])                      # shed recomputed
        self.assertTrue(d["metrics"]["baseline"]["collision"])       # collide timing kept

        d = self.run_ok({"base": "crossing",
                         "worker": {"health": {"preset": "custom", "core": 39.0, "psi": 7,
                                               "alertness": 0.4, "hr": 150, "risk": "warning"}}})
        self.assertIn("custom: core 39 C", d["meta"]["workers"][0]["health_source"])

        d = self.run_ok({"base": "fall_in_path", "worker": {"fall": {"t": 8, "dir": "toward_lane"}}})
        self.assertEqual(d["meta"]["workers"][0]["fall"]["t"], 8)
        self.assertEqual(d["metrics"]["collision"], False)

        d = self.run_ok({"base": "radio_dropout", "worker": {"start": [40, 36],
                                                             "sprint": {"t": 5, "duration": 2}}})
        self.assertEqual(d["meta"]["workers"][0]["sprint"]["t0"], 5)

        d = self.run_ok({"base": "pendulum_load", "machine": {"load_length": 1.5}})
        self.assertEqual(d["meta"]["vehicles"][0]["pendulum"]["L"], 1.5)
        self.assertEqual(d["meta"]["vehicles"][0]["kind"], "tractor_loader")

        d = self.run_ok({"base": "cooling_robot_approach", "machine": {"speed_kmh": 1.2,
                                                                         "receivers": 3},
                         "duration": 40})
        self.assertEqual(d["meta"]["vehicles"][0]["kind"], "robot")
        self.assertEqual(d["meta"]["duration"], 40)

        d = self.run_ok({"base": "crossing", "safety": False})
        self.assertTrue(d["metrics"]["collision"])
        self.assertIsNone(d["metrics"]["baseline"])

    def test_invalid_settings(self):
        self.bad({"base": "nope"}, contains="base")
        self.bad({}, contains="base: required")
        self.bad({"base": "crossing", "machine": {"speed_kmh": 99}}, contains="outside")
        self.bad({"base": "crossing", "machine": {"speed_kmh": "fast"}}, contains="number")
        self.bad({"base": "crossing", "machine": {"speed_kmh": True}}, contains="number")
        self.bad({"base": "crossing", "machine": {"receivers": 4}})
        self.bad({"base": "crossing", "machine": {"receivers": 2.5}}, contains="integer")
        self.bad({"base": "crossing", "duration": 500})
        self.bad({"base": "crossing", "tech": "lidar"})
        self.bad({"base": "crossing", "hack": 1}, contains="unknown field")
        self.bad({"base": "crossing", "worker": {"start": [500, 0]}})
        self.bad({"base": "crossing", "worker": {"start": [45, 29.5], "cross": [45, 30]}},
                 contains="1 m apart")
        self.bad({"base": "crossing", "machine": {"lane_start": [10, 30], "lane_end": [12, 30]}},
                 contains="5 m")
        self.bad({"base": "crossing", "machine": {"index": 3}}, contains="machine")
        self.bad({"base": "cooling_robot_approach", "machine": {"load_length": 1}},
                 contains="tractor")
        self.bad({"base": "crossing", "worker": {"health": "zombie"}})
        self.bad({"base": "crossing", "worker": {"health": {"preset": "custom"}}},
                 contains="core")
        self.bad({"base": "crossing", "worker": {"health": {"preset": "danger", "core": 39}}})
        self.bad({"base": "crossing", "variant": {"mode": "anchored"}}, contains="unknown")
        self.bad({"base": "three_tractors_map", "duration": 120}, contains="map runs")
        self.bad({"base": "crossing", "worker": {"health": {"source": "hub_recording",
                                                            "file": "x.jsonl"}}},
                 contains="unknown field")
        self.bad({"base": "crossing", "worker": {"health": {"source": "hub_recording",
                                                            "dev": "arm-02", "last_s": 1}}},
                 contains="outside")
        self.bad({"base": "crossing", "worker": {"health": {"source": "hub_snapshot",
                                                            "dev": "../x"}}}, contains="dev")
        self.bad({"base": "crossing", "worker": {"health": {"source": "hub_snapshot",
                                                            "dev": "arm-02", "last_s": 9}}},
                 contains="not used")
        self.bad({"base": "crossing", "worker": {"health": {"preset": "danger", "dev": "a"}}},
                 contains="hub source")
        # hub sources need a connected hub: 409
        st, d = self.req("POST", "/api/run", {"base": "crossing", "worker": {
            "health": {"source": "hub_snapshot", "dev": "arm-02"}}})
        self.assertEqual(st, 409, d)
        self.assertIn("not connected", d["error"])
        self.bad({"base": "crossing", "seed": -1})
        self.bad({"base": "crossing", "worker": {"sprint": {"duration": 2}}}, contains="sprint.t")
        # transport-level errors
        st, d = self.req("POST", "/api/run", '{"base": "crossing"}',
                         headers={"Content-Type": "text/plain"})
        self.assertEqual(st, 400)
        self.assertIn("Content-Type", d["error"])
        st, d = self.req("POST", "/api/run", "{not json", headers={"Content-Type": "application/json"})
        self.assertEqual(st, 400)
        self.assertIn("invalid JSON", d["error"])
        big = json.dumps({"base": "crossing", "pad": "x" * (S.MAX_BODY + 10)})
        st, d = self.req("POST", "/api/run", big, headers={"Content-Type": "application/json"})
        self.assertEqual(st, 413)
        st, d = self.req("POST", "/api/run", "[1, 2]", headers={"Content-Type": "application/json"})
        self.assertEqual(st, 400)

    def test_busy_429(self):
        self.assertTrue(self.httpd.run_lock.acquire(blocking=False))
        try:
            st, d = self.req("POST", "/api/run", {"base": "crossing"})
            self.assertEqual(st, 429)
            self.assertIn("already running", d["error"])
            st, d = self.req("GET", "/api/ping")
            self.assertTrue(d["busy"])
        finally:
            self.httpd.run_lock.release()
        # a real overlap: two runs at once, one gets 429
        res = []
        ths = [threading.Thread(target=lambda: res.append(self.req("POST", "/api/run",
                                                                   {"base": "crossing"})[0]))
               for _ in range(2)]
        for t in ths:
            t.start()
            time.sleep(0.05)
        for t in ths:
            t.join(60)
        self.assertEqual(sorted(res), [200, 429])

    def test_facts_matches_proxsim(self):
        st, d = self.req("POST", "/api/facts", {"base": "crossing", "worker": {"health": "danger"}})
        self.assertEqual(st, 200, d)
        ref = load_data_js("crossing_heat")["meta"]["vehicles"][0]["sp_cruise"]
        self.assertAlmostEqual(d["S_p"], ref["S_p"], places=3)
        self.assertAlmostEqual(d["S_p_healthy"], ref["S_p_healthy"], places=3)

    def test_layout_save_load(self):
        st, d = self.req("GET", "/api/layout")
        self.assertEqual(st, 404)
        lay = {"schema": 1, "kind": "px3d-layout", "scenario": "crossing",
               "props": [{"id": "pickup-0", "kind": "pickup", "x": 30.5, "y": 14, "heading": 1.2},
                         {"id": "straw-1", "kind": "straw", "x": -4, "y": 60}],
               "variants": {"tractor": "orange", "worker": "worker_b"},
               "sandbox": {"base": "crossing", "machine": {"speed_kmh": 10}}}
        st, d = self.req("POST", "/api/layout", lay)
        self.assertEqual(st, 200, d)
        self.assertTrue((self.tmp / "layouts" / "layout.json").is_file())
        self.assertFalse((S.ROOT / "layouts" / "layout.json").exists() and
                         (S.ROOT / "layouts" / "layout.json").stat().st_mtime > time.time() - 60)
        st, d = self.req("GET", "/api/layout")
        self.assertEqual(st, 200)
        self.assertEqual(d["schema"], 2)                      # v1 posted -> migrated to v2
        self.assertEqual(d["props"][0], dict(lay["props"][0], scenario="crossing"))
        self.assertEqual(d["props"][1]["heading"], 0.0)
        self.assertEqual(d["variants"], lay["variants"])
        self.assertEqual(d["sandbox"]["machine"]["speed_kmh"], 10)
        for badlay in [dict(lay, kind="other"), dict(lay, schema=3), dict(lay, path="../x.json"),
                       dict(lay, props=[{"id": "../evil", "kind": "pickup", "x": 0, "y": 0}]),
                       dict(lay, props=[{"id": "a", "kind": "rocket", "x": 0, "y": 0}]),
                       dict(lay, props=[{"id": "a", "kind": "pickup", "x": 999, "y": 0}]),
                       dict(lay, props=[{"id": "a", "kind": "pickup", "x": 0, "y": 0}] * 2),
                       dict(lay, variants={"tractor": "pink"}),
                       dict(lay, sandbox={"base": "crossing", "machine": {"speed_kmh": 99}})]:
            st, d = self.req("POST", "/api/layout", badlay)
            self.assertEqual(st, 400, badlay)
        st, d = self.req("GET", "/api/layout")
        self.assertEqual(d["variants"]["tractor"], "orange")        # bad posts changed nothing

    def test_timing_60s(self):
        d = self.run_ok({"base": "crossing", "duration": 60}, "crossing 60 s")
        self.assertEqual(d["meta"]["duration"], 60)
        self.assertLess(d["sandbox"]["timing"]["total_s"], 5.0)

    # -- review regressions
    def raw(self, data: bytes, timeout=10) -> bytes:
        """Send raw bytes, read until the server closes the connection."""
        s = socket.create_connection(("127.0.0.1", self.port), timeout=timeout)
        try:
            s.sendall(data)
            out = b""
            while True:
                try:
                    chunk = s.recv(65536)
                except (ConnectionError, socket.timeout):
                    break
                if not chunk:
                    break
                out += chunk
            return out
        finally:
            s.close()

    def post_raw_json(self, text: str):
        return self.req("POST", "/api/run", text, headers={"Content-Type": "application/json"})

    def test_F1_facts_during_run_keep_run_health(self):
        """/api/facts while a run is captured must not replace the run's health recorder."""
        solo = self.run_ok({"base": "cooling_robot_approach"})
        stop = threading.Event()
        n = [0]

        def hammer():
            fs = S.validate_settings({"base": "crossing"})
            while not stop.is_set():
                self.req("POST", "/api/facts", fs)
                S._SCEN_CACHE.pop("d", None)             # uncached /api/scenarios path too
                self.req("GET", "/api/scenarios")
                n[0] += 1

        ths = [threading.Thread(target=hammer) for _ in range(2)]
        for t in ths:
            t.start()
        try:
            busy = self.run_ok({"base": "cooling_robot_approach"})
        finally:
            stop.set()
            for t in ths:
                t.join(30)
        self.assertGreater(n[0], 5)
        self.assertEqual(busy["health"], solo["health"])
        self.assertEqual(busy["health"]["workers"][0][-1][5], "resting")   # the recovery row

    def test_F2_long_lane_bounded(self):
        far = {"base": "crossing", "duration": 5,
               "machine": {"speed_kmh": 0.2, "lane_start": [-50, -50], "lane_end": [150, 110]},
               "worker": {"cross": [149, 109], "start": [-49, 108]}}
        t = time.perf_counter()
        st, d = self.req("POST", "/api/facts", far)
        self.assertEqual(st, 400, d)
        self.assertIn("reaches the crossing", d["error"])
        st, d = self.req("POST", "/api/run", far)
        self.assertEqual(st, 400, d)
        keep = json.loads(json.dumps(far))
        keep["worker"].update(timing="keep", walk_speed=0.3)
        st, d = self.req("POST", "/api/facts", keep)
        self.assertEqual(st, 200, d)
        keep["duration"] = 180
        st, d = self.req("POST", "/api/facts", keep)
        self.assertEqual(st, 200, d)
        self.assertLess(time.perf_counter() - t, 4.0)
        # parallel facts are limited (non-blocking 429)
        for _ in range(S.MAX_FACTS_PARALLEL):
            self.assertTrue(self.httpd.facts_sem.acquire(blocking=False))
        try:
            st, d = self.req("POST", "/api/facts", {"base": "crossing"})
            self.assertEqual(st, 429, d)
        finally:
            for _ in range(S.MAX_FACTS_PARALLEL):
                self.httpd.facts_sem.release()
        self.assertEqual(self.req("POST", "/api/facts", {"base": "crossing"})[0], 200)

    def test_F3_health_edit_keeps_scripted_fall(self):
        ref = self.run_ok({"base": "fall_in_path"})
        for h in ("healthy", "danger"):
            d = self.run_ok({"base": "fall_in_path", "worker": {"health": h}})
            rows = d["health"]["workers"][0]
            self.assertTrue(any(r[7] for r in rows), h)                  # armband fall flag kept
            self.assertIn("armband fall event", d["meta"]["workers"][0]["health_source"])
            self.assertTrue(any("scripted health" in w for w in d["sandbox"]["warnings"]))
        d = self.run_ok({"base": "fall_in_path", "worker": {"health": "healthy"}})
        self.assertEqual(d["metrics"]["first_stop"], ref["metrics"]["first_stop"])
        self.assertEqual(d["metrics"]["min_clearance"], ref["metrics"]["min_clearance"])
        d = self.run_ok({"base": "fall_in_path", "worker": {"health": "healthy", "fall": None}})
        self.assertFalse(any(r[7] for r in d["health"]["workers"][0]))   # fall removed: no flag

    def test_F4_bad_numbers_are_400(self):
        for text in ['{"base": "crossing", "seed": 1' + "0" * 400 + "}",
                     '{"base": "crossing", "machine": {"speed_kmh": 1' + "0" * 400 + "}}",
                     '{"base": "crossing", "seed": ' + "9" * 5000 + "}",
                     "[" * 30000]:
            st, d = self.post_raw_json(text)
            self.assertEqual(st, 400, (text[:40], d))
            self.assertNotIn("internal", d["error"])
        with self.assertRaises(S.BadRequest):
            S._num(10 ** 400, "x", 0, 1)

    def test_F5_head_api_has_no_body(self):
        out = self.raw(f"HEAD /api/ping HTTP/1.1\r\nHost: 127.0.0.1:{self.port}\r\n"
                       "Connection: close\r\n\r\n".encode())
        head, _, body = out.partition(b"\r\n\r\n")
        self.assertTrue(head.startswith(b"HTTP/1.0 200") or head.startswith(b"HTTP/1.1 200"), head)
        self.assertIn(b"Content-Length:", head)
        self.assertEqual(body, b"")

    def test_F6_stalled_body_times_out(self):
        old = S.Handler.timeout
        S.Handler.timeout = 1.0
        try:
            t = time.perf_counter()
            out = self.raw(f"POST /api/run HTTP/1.1\r\nHost: 127.0.0.1:{self.port}\r\n"
                           "Content-Type: application/json\r\nContent-Length: 100\r\n\r\n{".encode(),
                           timeout=10)
            self.assertLess(time.perf_counter() - t, 5.0)                # closed, not stuck
            self.assertNotIn(b"Traceback", out)
        finally:
            S.Handler.timeout = old
        self.assertEqual(self.req("GET", "/api/ping")[0], 200)

    def test_F7_windows_name_aliases_404(self):
        for p in ["/src/main.js%20", "/src/main.js.", "/src%20/main.js", "/src./main.js",
                  "/index.html.", "/src/main.js%20%20"]:
            self.assertEqual(self.req("GET", p)[0], 404, p)
        self.assertEqual(self.req("GET", "/src/main.js")[0], 200)

    def test_collide_timing_uses_lane_crossing(self):
        """model F4: a crossing point off the lane: the worker still meets the machine ON the
        lane (where start -> cross crosses it), so the no-shield baseline collides."""
        d = self.run_ok({"base": "crossing",
                         "machine": {"lane_start": [100, 0], "lane_end": [100, 80]},
                         "worker": {"start": [80, 40], "cross": [120, 40]}})
        self.assertTrue(d["metrics"]["baseline"]["collision"])
        self.assertFalse(d["metrics"]["collision"])
        self.assertIsNotNone(d["metrics"]["first_stop"])
        self.bad({"base": "crossing", "worker": {"start": [10, 10], "cross": [20, 10]}},
                 contains="does not cross the machine's lane")
        d = self.run_ok({"base": "crossing", "worker": {"start": [10, 10], "cross": [20, 10],
                                                        "timing": "keep"}})
        self.assertFalse(d["metrics"]["baseline"]["collision"])
        # the default geometry still gives proxsim's own walk (cross on the lane)
        sc, *_ = S.build_scenario(S.validate_settings({"base": "crossing",
                                                       "machine": {"speed_kmh": 12}}))
        ref, *_ = S.build_scenario(S.validate_settings({"base": "crossing"}))
        for a, b in zip(sc.workers[0].path, ref.workers[0].path):
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y, places=9)

    def test_layout_props_per_scenario(self):
        lay = {"schema": 1, "kind": "px3d-layout",
               "props": [{"id": "pickup-0", "kind": "pickup", "x": 1, "y": 2, "scenario": "crossing"},
                         {"id": "pickup-0", "kind": "pickup", "x": 3, "y": 4,
                          "scenario": "three_tractors_map_anchored"}]}
        self.assertEqual(len(S.validate_layout(lay)["props"]), 2)
        lay["props"][1]["scenario"] = "crossing"
        with self.assertRaises(S.BadRequest):
            S.validate_layout(lay)
        lay["props"][1]["scenario"] = "../x"
        with self.assertRaises(S.BadRequest):
            S.validate_layout(lay)

    def test_anchors_and_layout_v2(self):
        # moved anchor poles reach the Scenario (radio + map) and the export
        d = self.run_ok({"base": "three_tractors_map", "duration": 4,
                         "anchors": [{"id": "A1", "x": 26.0, "y": 8.0}]})
        self.assertIn(["A1", 26.0, 8.0], d["meta"]["anchors"])
        self.assertTrue(any("anchor poles moved" in w for w in d["sandbox"]["warnings"]))
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "Z9", "x": 1, "y": 1}]},
                 contains="unknown anchor")
        self.bad({"base": "three_tractors_map", "variant": {"mode": "relative"},
                  "anchors": [{"id": "A1", "x": 1, "y": 1}]}, contains="relative map")
        self.bad({"base": "crossing", "anchors": [{"id": "A1", "x": 1, "y": 1}]},
                 contains="no anchor poles")
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "A1", "x": 70.5, "y": 10}]},
                 contains="closer than")
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "A3", "x": 50, "y": 10.5}]},
                 contains="one line")
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "A1", "x": 999, "y": 1}]},
                 contains="outside")
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "A1", "x": 1, "y": 1},
                                                            {"id": "A1", "x": 2, "y": 2}]},
                 contains="duplicate")
        self.bad({"base": "three_tractors_map", "anchors": [{"id": "A1", "x": 1, "y": 1, "z": 0}]},
                 contains="unknown field")
        # layout v2: trees and anchor poles, v1 migration
        v2 = {"schema": 2, "kind": "px3d-layout",
              "props": [{"id": "tree-12", "kind": "tree", "x": 10, "y": 60, "heading": 0.5,
                         "scenario": "crossing"},
                        {"id": "anchor-A1", "kind": "anchor", "x": 26, "y": 8,
                         "scenario": "three_tractors_map_anchored"}]}
        self.assertEqual(len(S.validate_layout(v2)["props"]), 2)
        for bad_id, kind in (("tree-x", "tree"), ("pickup-0", "tree"), ("A1", "anchor")):
            with self.assertRaises(S.BadRequest):
                S.validate_layout(dict(v2, props=[{"id": bad_id, "kind": kind, "x": 0, "y": 0}]))
        v1 = {"schema": 1, "kind": "px3d-layout", "scenario": "crossing",
              "props": [{"id": "pickup-0", "kind": "pickup", "x": 1, "y": 2},
                        {"id": "straw-0", "kind": "straw", "x": 3, "y": 4, "scenario": "panic_run"},
                        {"id": "whatever", "kind": "tree", "x": 3, "y": 4}]}
        m = S.validate_layout(v1)
        self.assertEqual(m["schema"], 2)
        self.assertEqual([(p["id"], p.get("scenario")) for p in m["props"]],
                         [("pickup-0", "crossing"), ("straw-0", "panic_run")])


# ---------------------------------------------------------------------- live hub (fake)
def _sse(obj) -> bytes:
    return ("data: %s\n\n" % json.dumps(obj, separators=(",", ":"))).encode()


class FakeHub:
    """In-process stand-in for armband-system/hub/hub.py: GET /api/state, GET /api/stream (SSE
    with telemetry of arm-02 / arm-03 every 0.1 s), POST /api/cmd (recorded, echoed as a 'cmd'
    relay plus the armband's 'vibrate' event). Every request is logged (method, path).
    devs / period: the armbands and the telemetry period. set_tel(dev, **kw) overrides telemetry
    keys on the fly (None deletes a key), clear_tel(dev, *keys) drops overrides; event(dev, ev,
    **kw) pushes a band event.

    Telemetry and status carry the fields of the 2026-12-16 firmware (armband-system/docs/
    DATA-CONTRACT.md lines 34-58 and 131-137; json_io.cpp buildArmTelemetry / buildStatus): act,
    task, check, acc, sensors, demo (null or {left_s, sim, scn}), fall_st (always), fall_left_s,
    and a status with io {vib, buzzer, button, oled} as on arm-fab0 (vib false, the rest true),
    fw "0.1.0", sent at connect (/api/state) and every 2 s on the stream.
    fall_test(dev, check_s, countdown_s) runs the firmware's fall flow (fall_flow.h: none ->
    check -> countdown -> help, events fall / help with detail "demo"; fall_left_s = whole seconds
    left, rounded up as FallFlow::leftS) and fall_cancel(dev) is the hub's {"cmd":"fall",
    "action":"cancel"} (fall_cancel / help_clear with detail "hub"). demo_on(dev, ttl_s, scn,
    sim) / demo_off(dev) model demo mode: the demo object, virtual-worker hr / skin / core, the
    demo / scn events and the "off timeout" end. sim_devs: the devices whose status says
    "sim": true (a simulated device, as fake_device.py); every other one is a real board (false).
    port: 0 = a free port (the default; tools/fakehub_cli.py may pass a given one)."""

    VIRTUAL = {"hr": 131.0, "skin": 35.80, "core": 38.41}     # DATA-CONTRACT.md line 54
    IO = {"vib": False, "buzzer": True, "button": True, "oled": True}

    def __init__(self, risk="ok", psi=1.5, core=37.3, devs=("arm-02", "arm-03"), period=0.1,
                 sim_devs=(), port=0):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        import queue
        self.risk, self.psi, self.core = risk, psi, core
        self.devs, self.period = tuple(devs), float(period)
        self.sim_devs = frozenset(sim_devs)
        self.over = {d: {} for d in self.devs}
        self.fall = {d: None for d in self.devs}    # dev -> {st, t, src, check_s, countdown_s}
        self.demo = {d: None for d in self.devs}    # dev -> {until, sim, scn}
        self.t_boot = time.monotonic()
        self.requests, self.cmds = [], []
        self.lock = threading.Lock()
        self.conns = []
        self.stopping = threading.Event()
        self.seq = 0
        self.t0 = int(time.time() * 1000)
        hub = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _json(self, code, obj):
                body = json.dumps(obj).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except OSError:
                    pass

            def do_GET(self):
                with hub.lock:
                    hub.requests.append(("GET", self.path))
                if self.path == "/api/state":
                    tel = {d: hub.tel(d) for d in hub.devs}
                    return self._json(200, {"now_ms": hub.now(), "speed": 1, "devices": {
                        d: {"role": "armband", "telemetry": t, "status": hub.status_msg(d),
                            "last_t": t["ts"], "age_ms": 0, "online": True, "pace": 1}
                        for d, t in tel.items()}})
                if self.path == "/api/stream":
                    q = queue.Queue()
                    with hub.lock:
                        hub.conns.append(q)
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.end_headers()
                    try:
                        self.wfile.write(b": hello\n\n")
                        self.wfile.flush()
                        while not hub.stopping.is_set():
                            try:
                                item = q.get(timeout=0.1)
                            except queue.Empty:
                                continue
                            if item is None:
                                break
                            self.wfile.write(item)
                            self.wfile.flush()
                    except OSError:
                        pass
                    finally:
                        with hub.lock:
                            if q in hub.conns:
                                hub.conns.remove(q)
                    return None
                return self._json(404, {"ok": False})

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(n)
                with hub.lock:
                    hub.requests.append(("POST", self.path))
                    hub.cmds.append(raw)
                body = json.loads(raw)
                self._json(200, {"ok": True, "sent": dict(body, v=1, type="cmd")})
                hub.push(_sse({"type": "cmd", "dev": body["dev"], "origin": "manual", "sent": True,
                               "cmd": {"v": 1, "type": "cmd", "cmd": "vibrate",
                                       "pattern": body["pattern"]}}))
                hub.push(_sse({"v": 1, "type": "event", "dev": body["dev"], "seq": hub.next_seq(),
                               "ts": hub.now(), "ev": "vibrate", "detail": body["pattern"]}))

        self.server = ThreadingHTTPServer(("127.0.0.1", int(port)), H)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self.url = "http://127.0.0.1:%d" % self.port
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05},
                         daemon=True).start()
        self.pusher = threading.Thread(target=self._push_loop, daemon=True)
        self.pusher.start()

    def now(self):
        return int(time.time() * 1000)

    def next_seq(self):
        with self.lock:
            self.seq += 1
            return self.seq

    @staticmethod
    def _left(stage_s, elapsed):
        """FallFlow::leftS: whole seconds left, rounded up; 0 once the stage is over."""
        ms = int(round(stage_s * 1000)) - int(elapsed * 1000)
        return 0 if ms <= 0 else (ms + 999) // 1000

    def tel(self, dev):
        mono = time.monotonic()
        with self.lock:
            over = dict(self.over.get(dev, {}))
            f = dict(self.fall[dev]) if self.fall.get(dev) else None
            dm = dict(self.demo[dev]) if self.demo.get(dev) else None
        fall_st, fall_left = "none", None
        if f is not None:
            fall_st = f["st"]
            if fall_st in ("check", "countdown"):
                stage = f["check_s"] if fall_st == "check" else f["countdown_s"]
                fall_left = self._left(stage, mono - f["t"])
        d = {"v": 1, "type": "telemetry", "dev": dev, "role": "armband", "seq": self.next_seq(),
             "ts": self.now(), "tsync": True, "hr": 120.0, "hr_q": 0.82, "hr_ok": True,
             "skin": 35.21, "core": self.core, "core_var": 0.03, "psi": self.psi, "act": 0.1,
             "act_lvl": "moderate", "task": "walking", "check": [], "acc": [-0.584, 0.136, 0.812],
             "amb": 31.2, "rh": 58.0, "hi": 37.0, "globe": None, "wbgt": None, "wbgt_src": "none",
             "wbgt_lim": 32.0, "risk": self.risk, "why": [], "state": "working",
             "cooling": False, "bat_v": None, "rssi": -61,
             "sensors": {"ppg": True, "skin": True, "imu": True, "amb": True, "globe": False},
             "demo": None, "fall_st": fall_st, "fall_left_s": fall_left}
        if dm is not None:
            d["demo"] = {"left_s": max(0, math.ceil(dm["until"] - mono)), "sim": list(dm["sim"]),
                         "scn": list(dm["scn"])}
            for k in dm["sim"]:
                if k in self.VIRTUAL:
                    d[k] = self.VIRTUAL[k]
            if "hr" in dm["sim"]:
                d["hr_q"], d["hr_ok"] = 1.0, True
        for k, v in over.items():
            if v is None:
                d.pop(k, None)
            else:
                d[k] = v
        return d

    def status_msg(self, dev):
        return {"v": 1, "type": "status", "dev": dev, "role": "armband", "seq": self.next_seq(),
                "ts": self.now(), "tsync": True, "fw": "0.1.0", "online": True,
                "uptime_s": int(time.monotonic() - self.t_boot),
                "sensors": {"ppg": True, "skin": True, "imu": True, "amb": True, "globe": False},
                "bat_v": None, "rssi": -61, "ip": "172.20.10.5", "sim": dev in self.sim_devs,
                "io": dict(self.IO)}

    def set_tel(self, dev, **kw):
        with self.lock:
            self.over.setdefault(dev, {}).update(kw)

    def clear_tel(self, dev, *keys):
        with self.lock:
            for k in keys:
                self.over.setdefault(dev, {}).pop(k, None)

    # -- the firmware's fall flow and demo mode (hub commands fall test / cancel, demo, scn)
    def fall_test(self, dev, check_s=5.0, countdown_s=10.0):
        """{"cmd":"fall","action":"test"}: ev fall (detail demo) and the still check starts.
        Ignored (False) while a flow runs, as FallFlow::trigger."""
        with self.lock:
            if self.fall.get(dev):
                return False
            self.fall[dev] = dict(st="check", t=time.monotonic(), src="demo",
                                  check_s=float(check_s), countdown_s=float(countdown_s))
        self.event(dev, "fall", detail="demo")
        return True

    def fall_cancel(self, dev, by="hub"):
        """{"cmd":"fall","action":"cancel"} (by "hub") or the band's button: check / countdown ->
        fall_cancel, help -> help_clear; back to none."""
        with self.lock:
            f, self.fall[dev] = self.fall.get(dev), None
        if not f:
            return False
        self.event(dev, "help_clear" if f["st"] == "help" else "fall_cancel", detail=by)
        return True

    def demo_on(self, dev, ttl_s=900, scn=(), sim=("hr", "skin", "core")):
        with self.lock:
            old = self.demo.get(dev)
            self.demo[dev] = dict(until=time.monotonic() + float(ttl_s), sim=list(sim),
                                  scn=list(old["scn"]) if old else [])
        self.event(dev, "demo", detail="on %d s" % ttl_s)
        for name in scn:
            with self.lock:
                cur = self.demo[dev]["scn"]
                new = name not in cur
                if new:
                    cur.append(name)
            if new:
                self.event(dev, "scn", detail=name)

    def demo_off(self, dev, why="off hub"):
        with self.lock:
            was, self.demo[dev] = self.demo.get(dev), None
        if was:
            self.event(dev, "demo", detail=why)

    def _step(self, dev):
        """Timers of the fall flow and of demo mode (the firmware's loop), before each row."""
        mono = time.monotonic()
        evs = []
        with self.lock:
            f = self.fall.get(dev)
            if f and f["st"] == "check" and mono - f["t"] >= f["check_s"]:
                f["st"], f["t"] = "countdown", f["t"] + f["check_s"]
            if f and f["st"] == "countdown" and mono - f["t"] >= f["countdown_s"]:
                f["st"], f["t"] = "help", f["t"] + f["countdown_s"]
                evs.append(("help", f["src"]))
            dm = self.demo.get(dev)
            if dm and mono >= dm["until"]:
                self.demo[dev] = None
                evs.append(("demo", "off timeout"))
        for ev, detail in evs:
            self.event(dev, ev, detail=detail)

    def event(self, dev, ev, **kw):
        self.push(_sse(dict({"v": 1, "type": "event", "dev": dev, "seq": self.next_seq(),
                             "ts": self.now(), "ev": ev}, **kw)))

    def push(self, data):
        with self.lock:
            for q in self.conns:
                q.put(data)

    def _push_loop(self):
        n = 0
        while not self.stopping.is_set():
            for d in self.devs:
                self._step(d)
                if n % max(1, int(round(2.0 / self.period))) == 0:
                    self.push(_sse(self.status_msg(d)))
                self.push(_sse(self.tel(d)))
            n += 1
            self.stopping.wait(self.period)

    def close(self):
        self.stopping.set()
        with self.lock:
            for q in self.conns:
                q.put(None)
        self.server.shutdown()
        self.server.server_close()


class HubTest(unittest.TestCase):
    """Live hub endpoints against the in-process FakeHub."""

    @classmethod
    def setUpClass(cls):
        if S.PROXSIM_ERR:
            raise unittest.SkipTest("proxsim not importable: " + S.PROXSIM_ERR)
        cls.tmp = Path(tempfile.mkdtemp(prefix="px3d_hub_"))
        cls.httpd = S.make_server(0, layout_dir=cls.tmp / "layouts", quiet=True,
                                  rec_dir=cls.tmp / "rec")
        cls.port = cls.httpd.server_address[1]
        cls.th = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.th.start()
        cls.hub = FakeHub(risk="warning", psi=5.5, core=38.6)

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()                     # stops the live run, feed, recording
        cls.th.join(5)
        cls.hub.close()
        leftovers = list((cls.tmp / "rec").glob("*")) if (cls.tmp / "rec").exists() else []
        shutil.rmtree(cls.tmp, ignore_errors=True)
        assert not leftovers, leftovers

    req = ServerTest.req

    def connect(self):
        st, d = self.req("POST", "/api/hub/connect", {"url": self.hub.url})
        self.assertEqual(st, 200, d)
        t_end = time.monotonic() + 5
        while time.monotonic() < t_end:
            st, d = self.req("GET", "/api/hub/status")
            if d["connected"] and "arm-02" in d["armbands"]:
                return d
            time.sleep(0.1)
        self.fail("hub never connected: %s" % d)

    def wait_live(self, timeout=60):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            st, d = self.req("GET", "/api/hub/live_status")
            if d.get("done"):
                return d
            time.sleep(0.2)
        self.fail("live run did not end: %s" % d)

    def test_1_url_validation(self):
        good = {"http://127.0.0.1:8080": "http://127.0.0.1:8080", "http://localhost:8091/":
                "http://localhost:8091", "HTTP://192.168.1.20:8080": "http://192.168.1.20:8080",
                "http://10.0.0.5": "http://10.0.0.5:80", "http://172.31.255.1:65535":
                "http://172.31.255.1:65535", "http://[::1]:8080": "http://[::1]:8080",
                " http://127.0.0.2:9000 ": "http://127.0.0.2:9000"}
        for raw, want in good.items():
            self.assertEqual(S.validate_hub_url(raw), want, raw)
        bad = ["https://127.0.0.1:8080", "file:///C:/Windows/win.ini", "ftp://127.0.0.1",
               "http://8.8.8.8:8080", "http://1.1.1.1", "http://172.32.0.1:8080",
               "http://169.254.1.1", "http://0.0.0.0:8080", "http://100.64.0.1",
               "http://user:pw@127.0.0.1:8080", "http://127.0.0.1@evil.com", "http://evil.com",
               "http://localhost.evil.com:8080", "http://127.1:8080", "http://2130706433",
               "http://127.000.000.001:8080", "http://127.0.0.1:0", "http://127.0.0.1:65536",
               "http://127.0.0.1:8080/api/cmd", "http://127.0.0.1:8080/../x",
               "http://127.0.0.1:8080?x=1", "http://127.0.0.1:8080#f", "http://127.0.0.1%3A8080",
               "http://127.0.0.1:8080\\x", "http://127.0.0.1:80 80", "http://[fe80::1]:8080",
               "http://[2001:db8::1]:80", "javascript:alert(1)", "", None, 8080, "http://",
               "http://127.0.0.1:" + str(self.port), "http://999.1.1.1", "x" * 300]
        for raw in bad:
            with self.assertRaises(S.BadRequest, msg=repr(raw)):
                S.validate_hub_url(raw, self.port)
        for raw in ["http://8.8.8.8:8080", "file:///etc/passwd", "http://u:p@127.0.0.1:1"]:
            st, d = self.req("POST", "/api/hub/connect", {"url": raw})
            self.assertEqual(st, 400, raw)
        st, d = self.req("POST", "/api/hub/connect", {"url": self.hub.url, "transport": "mqtt"})
        self.assertEqual(st, 400)
        st, d = self.req("POST", "/api/hub/connect", {"url": self.hub.url, "token": "x"})
        self.assertEqual(st, 400)
        st, d = self.req("GET", "/api/hub/status")
        self.assertEqual((st, d["session"]), (200, False))

    def test_2_status_snapshot_recording(self):
        d = self.connect()
        a = d["armbands"]["arm-02"]
        self.assertEqual(a["risk"], "warning")
        self.assertAlmostEqual(a["psi"], 5.5)
        self.assertFalse(a["stale"])
        self.assertGreater(a["k_total"], 1.0)                 # proxsim envelope of a warning state
        self.assertTrue(a["reasons"])
        # HubFeed reports connected before its /api/state seed is delivered, so the connect reply
        # can miss an armband for a moment: the status poll shows it
        t_end = time.monotonic() + 2.0
        while "arm-03" not in d["armbands"] and time.monotonic() < t_end:
            time.sleep(0.05)
            d = self.req("GET", "/api/hub/status")[1]
        self.assertIn("arm-03", d["armbands"])
        time.sleep(0.5)
        st, d = self.req("GET", "/api/hub/status")
        self.assertGreater(d["msgs"], 0)
        self.assertTrue(d["recording"]["files"])
        # facts + run with the frozen live snapshot
        st, f = self.req("POST", "/api/facts", {"base": "crossing", "worker": {
            "health": {"source": "hub_snapshot", "dev": "arm-02"}}})
        self.assertEqual(st, 200, f)
        self.assertGreater(f["k"], 1.0)
        st, r = self.req("POST", "/api/run", {"base": "crossing", "worker": {
            "health": {"source": "hub_snapshot", "dev": "arm-02"}}})
        self.assertEqual(st, 200, r)
        hs = r["meta"]["workers"][0]["health_source"]
        self.assertIn("hub snapshot of arm-02", hs)
        self.assertIn("frozen", hs)
        risks = {row[1] for row in r["health"]["workers"][0]}
        self.assertEqual(risks, {"warning"})
        st, r2 = self.req("POST", "/api/run", {"base": "crossing", "worker": {
            "health": {"source": "hub_snapshot", "dev": "arm-09"}}})
        self.assertEqual(st, 400)
        self.assertIn("arm-09", r2["error"])
        # the recording: last 5 s replayed on the run's time line
        time.sleep(1.0)
        st, r3 = self.req("POST", "/api/run", {"base": "crossing", "duration": 8, "worker": {
            "health": {"source": "hub_recording", "dev": "arm-03", "last_s": 5}}})
        self.assertEqual(st, 200, r3)
        self.assertIn("hub recording of arm-03", r3["meta"]["workers"][0]["health_source"])
        rows = r3["health"]["workers"][0]
        self.assertEqual(rows[0][1], "warning")
        self.assertGreater(r3["sandbox"]["result"]["S_p_max"],
                           0.0)
        # nothing but reads went to the hub
        with self.hub.lock:
            paths = {(m, p) for m, p in self.hub.requests}
        self.assertLessEqual(paths, {("GET", "/api/state"), ("GET", "/api/stream")})

    def test_3_live_run_warn_and_privacy(self):
        self.connect()
        with self.hub.lock:
            self.hub.cmds.clear()
        st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing"},
                                                       "dev": "arm-02", "warn": True,
                                                       "realtime": 4})
        self.assertEqual(st, 200, d)
        self.assertTrue(d["running"])
        # one at a time: /api/run, another live run, connect / disconnect wait
        self.assertEqual(self.req("POST", "/api/run", {"base": "crossing"})[0], 429)
        self.assertEqual(self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing"},
                                                                "dev": "arm-02"})[0], 429)
        self.assertEqual(self.req("POST", "/api/hub/connect", {"url": self.hub.url})[0], 409)
        self.assertEqual(self.req("POST", "/api/hub/disconnect", {})[0], 409)
        self.assertEqual(self.req("GET", "/api/hub/live_result")[0], 409)
        time.sleep(1.0)
        st, mid = self.req("GET", "/api/hub/live_status")
        self.assertGreater(mid["t"], 0.5)
        self.assertIn("tractor-1", mid["cmds"])
        d = self.wait_live()
        self.assertIsNone(d["error"])
        self.assertFalse(d["cancelled"])
        self.assertIsNotNone(d["first_stop"])
        self.assertGreaterEqual(d["warnings"]["sent"], 1)
        self.assertEqual(d["warnings"]["failed"], 0)
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200)
        self.assertEqual(res["meta"]["key"], "sandbox")
        self.assertEqual(len(res["frames"]), res["meta"]["n_frames"])
        self.assertIn("LIVE hub health of arm-02", res["meta"]["workers"][0]["health_source"])
        self.assertGreaterEqual(res["sandbox"]["live"]["warnings_sent"]["sent"], 1)
        # privacy: every command is exactly {dev, cmd, pattern}; only reads + /api/cmd
        with self.hub.lock:
            cmds = [json.loads(c) for c in self.hub.cmds]
            paths = {(m, p) for m, p in self.hub.requests}
        self.assertTrue(cmds)
        for c in cmds:
            self.assertEqual(set(c), {"dev", "cmd", "pattern"})
            self.assertEqual((c["dev"], c["cmd"]), ("arm-02", "vibrate"))
            self.assertIn(c["pattern"], ("warning", "danger"))
        self.assertLessEqual(paths, {("GET", "/api/state"), ("GET", "/api/stream"),
                                     ("POST", "/api/cmd")})

    def test_4_live_run_cancel_and_validation(self):
        self.connect()
        bad = [({"settings": {"base": "crossing"}, "dev": "arm-02", "realtime": 10}, 400),
               ({"settings": {"base": "crossing", "duration": 150}, "dev": "arm-02"}, 400),
               ({"settings": {"base": "crossing", "worker": {"health": "danger"}}, "dev": "arm-02"},
                400),
               ({"settings": {"base": "crossing"}, "dev": "nope-1"}, 400),
               ({"settings": {"base": "crossing"}}, 400),
               ({"settings": {"base": "crossing"}, "dev": "arm-02", "warn": "yes"}, 400),
               ({"settings": {"base": "crossing"}, "dev": "arm-02", "extra": 1}, 400)]
        for body, code in bad:
            st, d = self.req("POST", "/api/hub/live_run", body)
            self.assertEqual(st, code, (body, d))
        self.assertFalse(self.httpd.run_lock.locked())       # a rejected run frees the lock
        with self.hub.lock:
            n_cmd0 = len(self.hub.cmds)
        st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing"},
                                                       "dev": "arm-03", "warn": False,
                                                       "realtime": 1})
        self.assertEqual(st, 200, d)
        time.sleep(1.2)
        self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
        d = self.wait_live(10)
        self.assertTrue(d["cancelled"])
        self.assertLess(d["t"], 5.0)
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200)
        self.assertTrue(res["sandbox"]["live"]["cancelled"])
        self.assertLess(res["meta"]["n_frames"], 200)
        with self.hub.lock:
            self.assertEqual(len(self.hub.cmds), n_cmd0)      # warn false: no command at all
        self.assertFalse(self.httpd.run_lock.locked())

    def test_5_disconnect(self):
        self.connect()
        st, d = self.req("POST", "/api/hub/disconnect", {})
        self.assertEqual((st, d["connected"]), (200, False))
        st, d = self.req("GET", "/api/hub/status")
        self.assertFalse(d["session"])
        self.assertEqual(list((self.tmp / "rec").glob("*.jsonl")), [])   # recording deleted
        st, d = self.req("POST", "/api/run", {"base": "crossing", "worker": {
            "health": {"source": "hub_recording", "dev": "arm-02", "last_s": 30}}})
        self.assertEqual(st, 409)
        st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing"},
                                                       "dev": "arm-02"})
        self.assertEqual(st, 409)

    # -- review fixes (regression tests)
    def test_6_parallel_connects_leave_one_feed(self):
        """F1: parallel POST /api/hub/connect made one HubFeed each (5 of 8 leaked, alive after
        disconnect and server_close, the recording file left behind)."""
        feeds = lambda: [t for t in threading.enumerate() if t.name.startswith("hub-feed") and t.is_alive()]
        n0 = len(feeds())
        bar = threading.Barrier(8)
        codes = []

        def go():
            bar.wait()
            codes.append(self.req("POST", "/api/hub/connect", {"url": self.hub.url})[0])
        ts = [threading.Thread(target=go) for _ in range(8)]
        for t in ts:
            t.start()
        for t in ts:
            t.join(60)
        self.assertEqual(codes, [200] * 8)
        self.assertEqual(len(feeds()) - n0, 1)
        self.assertEqual(self.req("POST", "/api/hub/disconnect", {})[0], 200)
        t_end = time.monotonic() + 5
        while feeds() and time.monotonic() < t_end:
            time.sleep(0.1)
        self.assertEqual(feeds(), [])
        self.assertEqual(list((self.tmp / "rec").glob("*.jsonl")), [])

    def test_7_preview_reuses_recording_replay(self):
        """F3: /api/facts with a hub_recording source replayed the whole recording on every poll
        (~1 s each, holding the recording lock). Now: one replay per HUB_PREVIEW_CACHE_S, view
        file written outside the lock, nothing left in the recording folder."""
        self.connect()
        time.sleep(1.0)
        sess = self.httpd.hub
        calls = []
        orig = sess.rec.replay

        def counted(dev, last_s):
            calls.append((dev, last_s))
            self.assertFalse(sess.rec.lock.locked())
            return orig(dev, last_s)
        sess.rec.replay = counted
        body = {"base": "crossing", "worker": {
            "health": {"source": "hub_recording", "dev": "arm-02", "last_s": 30}}}
        for _ in range(4):
            st, f = self.req("POST", "/api/facts", body)
            self.assertEqual(st, 200, f)
        self.assertEqual(len(calls), 1)
        st, r = self.req("POST", "/api/run", dict(body, duration=4))   # a run always replays fresh
        self.assertEqual(st, 200, r)
        self.assertEqual(len(calls), 2)
        names = sorted(p.name for p in (self.tmp / "rec").glob("*"))
        self.assertTrue(all(n.endswith(("-a.jsonl", "-b.jsonl")) for n in names), names)

    def test_8_hub_redirect_not_followed(self):
        """F2 (server side): a 'hub' that answers POST /api/cmd with a 302 must not send the
        bridge to the Location, and the vibrate counts as failed."""
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        hits = []

        class Sink(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                hits.append(self.path)
                self.send_response(200)
                self.end_headers()

        sink = ThreadingHTTPServer(("127.0.0.1", 0), Sink)
        sport = sink.server_address[1]

        class Redir(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                self.rfile.read(int(self.headers.get("Content-Length") or 0))
                self.send_response(302)
                self.send_header("Location", f"http://127.0.0.1:{sport}/elsewhere?x=1")
                self.send_header("Content-Length", "0")
                self.end_headers()

        red = ThreadingHTTPServer(("127.0.0.1", 0), Redir)
        for srv in (sink, red):
            threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05},
                             daemon=True).start()
        try:
            w = S.HB.HubWarner("http://127.0.0.1:%d" % red.server_address[1])
            ok, code = w._post({"dev": "arm-02", "cmd": "vibrate", "pattern": "warning"})
            self.assertEqual((ok, code), (False, 302))
            time.sleep(0.3)
            self.assertEqual(hits, [])
        finally:
            for srv in (sink, red):
                srv.shutdown()
                srv.server_close()

    def test_9_stale_recordings_purged(self):
        """F5: a killed server left px3d-hub-<port>-a.jsonl in the temp dir. The next server (and
        every connect) deletes such leftovers; a recording that is open (live) stays."""
        d = self.tmp / "purge"
        d.mkdir()
        (d / "px3d-hub-1234-a.jsonl").write_text("{}\n")
        (d / "px3d-hub-1234-b.jsonl").write_text("{}\n")
        (d / "other.txt").write_text("keep")
        old_view = d / (S.VIEW_PREFIX + "x.jsonl")
        old_view.write_text("{}\n")
        os.utime(old_view, (time.time() - 3600, time.time() - 3600))
        live = open(d / "px3d-hub-9999-a.jsonl", "w")
        try:
            srv = S.make_server(0, layout_dir=self.tmp / "l2", quiet=True, rec_dir=d)
            srv.server_close()
            names = sorted(p.name for p in d.iterdir())
        finally:
            live.close()
        self.assertEqual(names, ["other.txt", "px3d-hub-9999-a.jsonl"] if os.name == "nt"
                         else ["other.txt", "px3d-hub-1234-a.jsonl", "px3d-hub-1234-b.jsonl",
                               "px3d-hub-9999-a.jsonl"])

    @unittest.skipUnless(sys.platform == "win32", "CTRL_BREAK_EVENT is Windows only")
    def test_10_ctrl_break_deletes_recording(self):
        """F5: Ctrl+Break (or closing the start-demo window) killed the server without cleanup,
        leaving the armband telemetry recording in %TEMP%\\px3d-hub."""
        import signal
        import subprocess
        tmp = self.tmp / "brk"
        tmp.mkdir()
        port = _free_port()
        env = dict(os.environ, TEMP=str(tmp), TMP=str(tmp), PYTHONDONTWRITEBYTECODE="1")
        proc = subprocess.Popen([sys.executable, str(HERE / "server.py"), "--port", str(port),
                                 "--quiet"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                stdin=subprocess.DEVNULL, env=env,
                                creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
        try:
            t_end = time.monotonic() + 30
            while time.monotonic() < t_end:
                try:
                    socket.create_connection(("127.0.0.1", port), 0.5).close()
                    break
                except OSError:
                    time.sleep(0.2)
            c = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
            c.request("POST", "/api/hub/connect", json.dumps({"url": self.hub.url}),
                      {"Content-Type": "application/json", "Host": f"127.0.0.1:{port}"})
            self.assertEqual(c.getresponse().status, 200)
            c.close()
            time.sleep(1.0)
            rec = tmp / "px3d-hub"
            self.assertTrue(list(rec.glob("*.jsonl")))
            proc.send_signal(signal.CTRL_BREAK_EVENT)
            proc.wait(15)
        finally:
            if proc.poll() is None:
                subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)], capture_output=True)
                proc.wait(5)
        self.assertEqual(list(rec.glob("*.jsonl")), [])


# ---------------------------------------------------------------------- drive with band (live)
def _snap(rows, seen_st=None, fall_ev=None, removed_rx=None):
    """A BandFeed.snapshot-like dict for the pure band rules."""
    base = dict(ts=None, rx=0.0, act=None, act_lvl=None, state="worn", fall_st=None,
                fall_left_s=None)
    rows = [dict(base, **r) for r in rows]
    if seen_st is None:
        seen_st = any(r["fall_st"] is not None for r in rows)
    return dict(rows=rows, seen_st=seen_st, fall_ev=fall_ev, removed_rx=removed_rx,
                n_rows=len(rows))


class BandRulesTest(unittest.TestCase):
    """The band -> speed / fall rules (contract sections 6 and 7) and BandFeed, no HTTP."""

    def test_act_table_and_hysteresis(self):
        self.assertAlmostEqual(S.act_to_speed(0.03), 0.8 + 0.5 * 0.005 / 0.045, places=12)
        self.assertAlmostEqual(S.act_to_speed(0.03), 0.856, places=3)
        self.assertAlmostEqual(S.act_to_speed(0.07), 1.3)
        self.assertAlmostEqual(S.act_to_speed(0.25), 1.9)
        self.assertAlmostEqual(S.act_to_speed(0.01), 0.8)
        now = 10.0

        def sp(act, moving=False):
            return S.band_speed(_snap([dict(rx=now - 0.5, act=act)]), now, moving)
        self.assertEqual(sp(0.005)[:3], (0.0, False, "band"))
        tgt, mov, src, est = sp(0.03)
        self.assertTrue(mov)
        self.assertAlmostEqual(tgt, 0.856, places=3)
        self.assertEqual(src, "band")
        self.assertAlmostEqual(est, 0.03)
        self.assertAlmostEqual(sp(0.07)[0], 1.3)
        self.assertAlmostEqual(sp(0.25)[0], 1.9)
        self.assertAlmostEqual(sp(0.6)[3], S.DRIVE_ACT_MAX)          # clamped estimate
        # hysteresis around 0.02 g: from rest it stays still, while walking it keeps walking
        self.assertEqual(sp(0.02, False)[:2], (0.0, False))
        self.assertEqual(sp(0.02, True)[:2], (0.8, True))
        self.assertEqual(sp(0.025, False)[:2], (0.8, True))
        self.assertEqual(sp(0.014, True)[:2], (0.0, False))

    def test_trend(self):
        now = 100.0
        # rows 2 s apart: rest -> the first row after a start
        rows = [dict(ts=1000.0, rx=97.0, act=0.002), dict(ts=3000.0, rx=99.0, act=0.0176)]
        tgt, mov, src, est = S.band_speed(_snap(rows), now, False)
        self.assertTrue(mov)
        self.assertAlmostEqual(est, 0.08, places=6)
        self.assertAlmostEqual(tgt, S.act_to_speed(0.08))
        # walking -> the first row after a stop predicts 0
        rows = [dict(ts=1000.0, rx=97.0, act=0.08), dict(ts=3000.0, rx=99.0, act=0.064)]
        tgt, mov, src, est = S.band_speed(_snap(rows), now, True)
        self.assertEqual((tgt, mov), (0.0, False))
        self.assertAlmostEqual(est, 0.0, places=9)
        # rows 0.1 s apart: no trend
        rows = [dict(ts=2900.0, rx=98.9, act=0.002), dict(ts=3000.0, rx=99.0, act=0.0176)]
        tgt, mov, src, est = S.band_speed(_snap(rows), now, False)
        self.assertAlmostEqual(est, 0.0176)
        self.assertFalse(mov)
        # no ts: the receive times give the gap
        rows = [dict(rx=97.0, act=0.002), dict(rx=99.0, act=0.0176)]
        self.assertAlmostEqual(S.band_speed(_snap(rows), now, False)[3], 0.08, places=6)
        # a change under 0.01 g: no trend
        rows = [dict(ts=1000.0, rx=97.0, act=0.03), dict(ts=3000.0, rx=99.0, act=0.035)]
        self.assertAlmostEqual(S.band_speed(_snap(rows), now, False)[3], 0.035)

    def test_fallbacks_stale_removed(self):
        now = 50.0
        bs = S.band_speed
        self.assertEqual(bs(_snap([dict(rx=49.0, act_lvl="moderate")]), now, False)[:3],
                         (1.3, True, "band_lvl"))
        self.assertEqual(bs(_snap([dict(rx=49.0, act_lvl="light")]), now, False)[0], 0.8)
        self.assertEqual(bs(_snap([dict(rx=49.0, act_lvl="heavy")]), now, False)[0], 1.9)
        self.assertEqual(bs(_snap([dict(rx=49.0, act_lvl="rest")]), now, True)[:3],
                         (0.0, False, "band_lvl"))
        self.assertEqual(bs(_snap([dict(rx=49.0, act=0.004, act_lvl="heavy")]), now, False)[:3],
                         (0.0, False, "band"))                     # act wins over act_lvl
        self.assertEqual(bs(_snap([dict(rx=49.0)]), now, False)[2], "no_band")
        self.assertEqual(bs(None, now, False)[2], "no_band")
        self.assertEqual(bs(_snap([]), now, False)[2], "no_band")
        self.assertEqual(bs(_snap([dict(rx=now - 6.1, act=0.1)]), now, True)[:3],
                         (0.0, False, "stale"))
        self.assertEqual(bs(_snap([dict(rx=49.0, act=0.1, state="removed")]), now, True)[:3],
                         (0.0, False, "removed"))
        self.assertEqual(bs(_snap([dict(rx=49.0, act=0.1)], removed_rx=49.5), now, True)[2],
                         "removed")
        self.assertEqual(bs(_snap([dict(rx=49.0, act=0.1)], removed_rx=48.0), now, True)[2], "band")

    def test_fall_rules(self):
        now = 100.0

        def f(rows, **kw):
            return S.band_fallen(_snap(rows, **kw), now)
        self.assertTrue(f([dict(rx=99.0, fall_st="countdown")]))
        self.assertTrue(f([dict(rx=99.0, fall_st="help")]))
        self.assertFalse(f([dict(rx=99.0, fall_st="none")]))
        self.assertFalse(f([dict(rx=99.0, fall_st="check")]))
        self.assertFalse(f([dict(rx=99.0)]))
        self.assertFalse(S.band_fallen(None, now))
        # ev fall without any fall_st (today's firmware): fallen for 30 s
        self.assertTrue(f([dict(rx=99.0)], fall_ev=("fall", 90.0)))
        self.assertFalse(f([dict(rx=99.0)], fall_ev=("fall", now - 30.5)))
        self.assertFalse(f([dict(rx=99.0)], fall_ev=("fall_cancel", 95.0)))
        self.assertTrue(f([dict(rx=99.0)], fall_ev=("help", 95.0)))
        self.assertFalse(f([dict(rx=99.0)], fall_ev=("help_clear", 95.0)))
        self.assertTrue(f([], fall_ev=("fall", 95.0)))
        # fall_st seen: an ev fall alone does not drop the body, a countdown row does
        self.assertFalse(f([dict(rx=95.0, fall_st="none")], fall_ev=("fall", 96.0)))
        self.assertTrue(f([dict(rx=97.0, fall_st="countdown")], fall_ev=("fall", 96.0)))
        self.assertFalse(f([dict(rx=97.0)], seen_st=True, fall_ev=("fall", 96.5)))
        # an event older than the newest row with fall_st: the row wins
        self.assertFalse(f([dict(rx=99.0, fall_st="none")], fall_ev=("help", 98.0)))
        self.assertTrue(f([dict(rx=99.0, fall_st="countdown")], fall_ev=("fall_cancel", 98.0)))
        # a newer help / cancel beats the row
        self.assertTrue(f([dict(rx=99.0, fall_st="none")], fall_ev=("help", 99.5)))
        self.assertFalse(f([dict(rx=99.0, fall_st="countdown")], fall_ev=("fall_cancel", 99.5)))

    def test_band_decisions_named_worker(self):
        """Construction drive: a machine whose worst worker flips between the fallen driven worker
        and a helper standing next to it keeps buzzing the band at one level (no flapping)."""
        from proxsim.types import Decision

        def dec(cmd, worst, reasons):
            return Decision(t=0.0, vehicle_id="crane-1", cmd=cmd, worst_worker=worst, r=3.0,
                            rdot=0.0, S_p=4.0, ttc=math.inf, reasons=list(reasons))
        both = ["arm-01: r=2.10 < S_p=4.00 m (S_m 1.00 + S_h 3.00)",
                "arm-09: cannot self-evade and r=3.00 < 1.5*S_p=6.00 m"]
        mine = dec("STOP", "arm-09", both)
        other = dec("STOP", "arm-01", both)
        self.assertIs(S.band_decisions({"crane-1": mine}, "arm-09")["crane-1"], mine)
        self.assertEqual(S.band_decisions({"crane-1": other}, "arm-09"), {})       # farm rule
        got = S.band_decisions({"crane-1": other}, "arm-09", named=True)["crane-1"]
        self.assertEqual((got.cmd, got.worst_worker, got.reasons), ("STOP", "arm-09", both))
        self.assertEqual(other.worst_worker, "arm-01")                            # not mutated
        slow = dec("STOP", "arm-01", ["arm-01: r=2.10 < S_p=4.00 m",
                                      "(at SLOW speed) arm-09: r=5.0 < S_p=5.5 m"])
        self.assertIn("crane-1", S.band_decisions({"crane-1": slow}, "arm-09", named=True))
        for reasons, cmd in ((["arm-01: r=2.10 < S_p=4.00 m"], "STOP"),        # not named
                             (["arm-099: r=2.10 < S_p=4.00 m"], "STOP"),       # another id
                             (["hold STOP (hysteresis): arm-09 r=4.1 <= 4.5"], "STOP"),
                             (both, "GO")):                                     # GO never buzzes
            self.assertEqual(S.band_decisions({"crane-1": dec(cmd, "arm-01", reasons)},
                                              "arm-09", named=True), {}, (reasons, cmd))
        if S.PROXSIM_ERR:
            return
        # through HubWarner: worst flips every 3 ticks (0.15 s) for 2 s -> one rise, not seven
        for named, rises in ((False, 7), (True, 1)):
            now = [0.0]
            hw = S.HB.HubWarner("http://127.0.0.1:9", dry_run=True, autostart=False,
                                clock=lambda: now[0])
            for k in range(40):
                d = mine if (k // 3) % 2 == 0 else other
                hw.update(S.band_decisions({"crane-1": d}, "arm-09", named=named), k * 0.05)
                now[0] += 0.05
            self.assertEqual(hw.n_requests, rises, named)

    def test_bandfeed(self):
        clock = [100.0]
        bf = S.BandFeed(clock=lambda: clock[0])
        dev = "arm-fab0"

        def tel(**kw):
            return dict({"v": 1, "type": "telemetry", "dev": dev, "role": "armband"}, **kw)

        def ev(name):
            return {"v": 1, "type": "event", "dev": dev, "ev": name}
        for junk in (None, [1, 2], "x", 5, {"dev": dev}, {"type": "telemetry"},
                     {"type": "telemetry", "dev": None}, {"type": "telemetry", "dev": ""},
                     {"type": "event", "dev": 5, "ev": "fall"}, {"type": "event", "dev": dev},
                     {"type": "status", "dev": dev, "io": {"vib": 1, "buzzer": 0, "button": 0,
                                                           "oled": 1}}):
            bf.on_message(junk, 1.0, "sse")              # never raises
        bf.on_message(tel(ts=1), "not-a-number", "sse")    # bad rx -> the clock
        self.assertGreaterEqual(bf.n_bad, 4)
        s = bf.snapshot(dev)
        self.assertEqual(s["rows"][-1]["rx"], 100.0)
        bf = S.BandFeed(clock=lambda: clock[0])
        self.assertIsNone(bf.snapshot(dev))
        bf.on_message(tel(ts=1000, act="x", act_lvl="fast", state="worn", fall_st="maybe",
                          fall_left_s="soon", demo={"left_s": 3, "sim": [], "scn": []},
                          io={"vib": 1}, scn=2, acc=[0.0, -1.0, 0.0], sensors={"a": 1}), 10.0)
        r = bf.snapshot(dev)["rows"][-1]
        self.assertEqual((r["act"], r["act_lvl"], r["fall_st"], r["fall_left_s"], r["state"]),
                         (None, None, None, None, "worn"))
        self.assertFalse(bf.snapshot(dev)["seen_st"])
        for i, bad in enumerate((float("nan"), -1, 99, True, float("inf"), None, [0.1])):
            bf.on_message(tel(ts=2000 + i, act=bad), 11.0)
            self.assertIsNone(bf.snapshot(dev)["rows"][-1]["act"], bad)
        bf.on_message(tel(ts=3000, act=0.05, act_lvl="light", fall_st="check", fall_left_s=None,
                          demo=None), 12.0)
        s = bf.snapshot(dev)
        self.assertEqual(len(s["rows"]), 2)
        self.assertEqual((s["rows"][-1]["act"], s["rows"][-1]["act_lvl"]), (0.05, "light"))
        self.assertTrue(s["seen_st"])
        bf.on_message(dict(tel(ts=4000, act=0.3), role="robot"), 13.0)   # robot: ignored
        bf.on_message(tel(ts=2500, act=0.2), 13.0)                       # older: dropped
        bf.on_message(tel(ts=3000, act=0.2), 13.0)                       # duplicate: dropped
        self.assertEqual(bf.snapshot(dev)["rows"][-1]["act"], 0.05)
        bf.on_message(tel(_t=100000, ts=10, act=0.06), 13.5)             # the hub's _t first
        self.assertEqual(bf.snapshot(dev)["rows"][-1]["act"], 0.06)
        bf.on_message(tel(ts=10, act=0.01), 14.0)                        # clock reset (> 60 s)
        s = bf.snapshot(dev)
        self.assertEqual([x["act"] for x in s["rows"]], [0.01])
        bf.on_message(tel(ts=11, act=0.02, fall_st="countdown", fall_left_s=17.9), 14.5)
        self.assertEqual(bf.snapshot(dev)["rows"][-1]["fall_left_s"], 17)
        # events: fall-related, removed / worn; demo / scn / anything else ignored
        for name in ("demo", "scn", "vibrate", "button"):
            bf.on_message(ev(name), 15.0)
        self.assertIsNone(bf.snapshot(dev)["fall_ev"])
        bf.on_message(ev("fall"), 15.0)
        self.assertEqual(bf.snapshot(dev)["fall_ev"], ("fall", 15.0))
        bf.on_message(ev("removed"), 16.0)
        self.assertEqual(bf.snapshot(dev)["removed_rx"], 16.0)
        bf.on_message(ev("worn"), 17.0)
        self.assertIsNone(bf.snapshot(dev)["removed_rx"])
        bf.on_message(ev("help"), None)
        self.assertEqual(bf.snapshot(dev)["fall_ev"], ("help", 100.0))
        # the snapshot is a copy
        s = bf.snapshot(dev)
        s["rows"][-1]["act"] = 9
        self.assertEqual(bf.snapshot(dev)["rows"][-1]["act"], 0.02)
        # at most BAND_MAX_DEVS devices
        for i in range(S.BAND_MAX_DEVS + 5):
            bf.on_message(dict(tel(ts=1), dev=f"d{i}"), 1.0)
        self.assertLessEqual(len(bf.devs), S.BAND_MAX_DEVS)

    def test_bandfeed_status_sim(self):
        """The device's status 'sim' flag (real board false, simulated device true; None until a
        status with a bool sim arrives): no row, never bad, kept across telemetry."""
        clock = [100.0]
        bf = S.BandFeed(clock=lambda: clock[0])
        dev = "arm-fab0"

        def status(**kw):
            return dict({"v": 1, "type": "status", "dev": dev, "role": "armband", "fw": "0.1.0",
                         "online": True}, **kw)

        def tel(d=dev, **kw):
            return dict({"v": 1, "type": "telemetry", "dev": d, "role": "armband"}, **kw)
        # no bool sim: no entry at all (as before this field)
        for junk in (status(sim="yes"), status(), status(sim=1), status(sim=None),
                     status(sim=[True]), dict(status(sim=False), dev=""),
                     dict(status(sim=False), dev=5), dict(status(sim=False), dev=None)):
            bf.on_message(junk, 1.0, "sse")
        self.assertIsNone(bf.snapshot(dev))
        self.assertEqual(bf.devs, {})
        # robot status and the hub's own status: ignored
        bf.on_message(dict(status(sim=False), role="robot"), 1.0, "sse")
        bf.on_message(dict(status(sim=False), dev="hub"), 1.0, "sse")
        self.assertEqual(bf.devs, {})
        bf.on_message(status(sim=False), 2.0, "sse")
        s = bf.snapshot(dev)
        self.assertIs(s["sim"], False)
        self.assertEqual((s["rows"], s["n_rows"], s["seen_st"], s["fall_ev"], s["removed_rx"]),
                         ([], 0, False, None, None))
        self.assertEqual(S.band_speed(s, clock[0], False)[2], "no_band")
        bf.on_message(status(sim=True), 3.0, "sse")
        self.assertIs(bf.snapshot(dev)["sim"], True)
        bf.on_message(status(sim="no"), 3.5, "sse")       # junk later: the last bool is kept
        self.assertIs(bf.snapshot(dev)["sim"], True)
        bf.on_message(status(sim=False), 4.0, "seed")
        self.assertIs(bf.snapshot(dev)["sim"], False)
        # a later telemetry row works as usual and the flag is kept
        bf.on_message(tel(ts=1000, act=0.05, act_lvl="light"), 5.0, "sse")
        s = bf.snapshot(dev)
        self.assertIs(s["sim"], False)
        self.assertEqual((len(s["rows"]), s["n_rows"], s["rows"][-1]["act"]), (1, 1, 0.05))
        # a status never touches the rows
        bf.on_message(status(sim=True, act=0.3, fall_st="help"), 6.0, "sse")
        s = bf.snapshot(dev)
        self.assertEqual((s["sim"], s["n_rows"], s["rows"][-1]["act"], s["seen_st"]),
                         (True, 1, 0.05, False))
        # a telemetry-only device: sim None
        bf.on_message(tel(d="arm-02", ts=1000, act=0.1), 7.0, "sse")
        self.assertIsNone(bf.snapshot("arm-02")["sim"])
        self.assertEqual(bf.n_bad, 0)
        # the BAND_MAX_DEVS cap applies to status-only devices too (never raises, never bad)
        for i in range(S.BAND_MAX_DEVS + 5):
            bf.on_message(dict(status(sim=True), dev=f"s{i}"), 8.0, "sse")
        self.assertLessEqual(len(bf.devs), S.BAND_MAX_DEVS)
        self.assertEqual(bf.n_bad, 0)
        # sim is display only: band_info (the drive card / status 'band' block) has no sim key
        self.assertNotIn("sim", S.band_info(bf.snapshot(dev)["rows"][-1]))


# The 2026-12-16 firmware messages (armband-system/docs/DATA-CONTRACT.md lines 34-58, 105-137;
# json_io.cpp buildArmTelemetry / buildStatus), as the hub relays them, plus one unknown key.
FINAL_TEL = {"v": 1, "type": "telemetry", "dev": "arm-fab0", "role": "armband", "seq": 812,
             "ts": 1797487200000, "tsync": True, "hr": 112.4, "hr_q": 0.82, "hr_ok": True,
             "skin": 35.21, "core": 37.62, "core_var": 0.031, "psi": 4.1, "act": 0.123,
             "act_lvl": "moderate", "task": "walking", "check": [], "acc": [-0.584, 0.136, 0.812],
             "amb": 34.1, "rh": 55.2, "hi": 41.0, "globe": 49.5, "wbgt": 32.1, "wbgt_src": "local",
             "wbgt_lim": 32.0, "risk": "warning", "why": ["psi", "wbgt"], "state": "working",
             "cooling": False, "bat_v": 3.92, "rssi": -61,
             "sensors": {"ppg": True, "skin": True, "imu": True, "amb": True, "globe": False},
             "demo": None, "fall_st": "none", "fall_left_s": None,
             "x_future": {"nested": [1, {"a": None}], "s": "text"}}
FINAL_STATUS = {"v": 1, "type": "status", "dev": "arm-fab0", "role": "armband", "seq": 1,
                "ts": 1797487199000, "tsync": True, "fw": "0.1.0", "online": True,
                "uptime_s": 3600, "sensors": {"ppg": True, "skin": True, "imu": True,
                                              "amb": True, "globe": False},
                "bat_v": None, "rssi": -61, "ip": "172.20.10.5", "sim": False,
                "io": {"vib": False, "buzzer": True, "button": True, "oled": True}}


def _final_tel(seq, ts, **kw):
    return dict(FINAL_TEL, seq=seq, ts=ts, **kw)


def _final_ev(seq, ts, ev, detail=None):
    d = {"v": 1, "type": "event", "dev": "arm-fab0", "seq": seq, "ts": ts, "tsync": True,
         "ev": ev}
    if detail is not None:
        d["detail"] = detail
    return d


class FinalFirmwareTest(unittest.TestCase):
    """The 2026-12-16 armband fields (demo, fall_st / fall_left_s, task, check, acc, status io)
    through every reader of this server (no HTTP): _band_row / BandFeed / band_fallen, and
    proxsim.hub_bridge's HubHealth, HubRecorder and replay_health (read only, never edited)."""

    def test_band_row_final_fields(self):
        r = S._band_row(dict(FINAL_TEL, demo={"left_s": 742, "sim": ["hr", "skin", "core"],
                                              "scn": ["fever", "heatstroke"], "extra": 1},
                             check=["hr_stuck", "imu_stuck"], fall_st="countdown",
                             fall_left_s=7), 5.0)
        self.assertEqual(r["demo"], {"left_s": 742, "sim": ["hr", "skin", "core"],
                                     "scn": ["fever", "heatstroke"]})
        self.assertEqual((r["task"], r["check"], r["fall_st"], r["fall_left_s"], r["act"]),
                         ("walking", ["hr_stuck", "imu_stuck"], "countdown", 7, 0.123))
        # wrong shapes count as missing; names are short identifiers only (display text)
        r = S._band_row(dict(FINAL_TEL, demo={"left_s": -1, "sim": "hr",
                                              "scn": [1, "fever", "fever", "BAD NAME", None]},
                             task="Walk!", check="hr_range"), 5.0)
        self.assertEqual(r["demo"], {"left_s": None, "sim": [], "scn": ["fever"]})
        self.assertEqual((r["task"], r["check"]), (None, None))
        for bad in ("on", 1, [], True):
            self.assertIsNone(S._band_row(dict(FINAL_TEL, demo=bad), 1.0)["demo"], bad)
        r = S._band_row(dict(FINAL_TEL, task=None, check=[1, "hr_spike", None, "air_range"]), 1)
        self.assertEqual((r["task"], r["check"]), (None, ["hr_spike", "air_range"]))
        self.assertEqual(S._band_row(dict(FINAL_TEL, task="bending"), 1)["task"], "bending")
        self.assertEqual(S._band_row(dict(FINAL_TEL, check=["c%d" % i for i in range(40)]),
                                     1)["check"], ["c%d" % i for i in range(S.BAND_LIST_MAX)])
        info = S.band_info(None)
        self.assertEqual(set(info), {"demo", "task", "check", "fall_st", "fall_left_s"})
        self.assertTrue(all(v is None for v in info.values()))
        self.assertEqual(S.demo_text(None), "")
        self.assertEqual(S.demo_text({"left_s": 742, "sim": ["hr", "skin", "core"],
                                      "scn": ["fever", "heatstroke"]}),
                         "band DEMO mode: fever, heatstroke (sim hr, skin, core from the band's "
                         "virtual worker, not measured), 742 s left")
        self.assertIn("no scenario (sim core", S.demo_text({"left_s": None, "sim": ["core"],
                                                            "scn": []}))

    def test_fall_sequence_seen_on_the_board(self):
        """fall test -> check -> countdown -> help -> hub cancel -> none (the real sequence on
        arm-fab0, 2026-12-16, demo mode off: check 15 s, countdown 30 s; demo timers 5 s + 10 s),
        then a check cancelled by moving and a countdown cancelled by the button: check never
        falls, countdown falls, help stays fallen, a cancel stands up."""
        clock = [1000.0]
        bf = S.BandFeed(clock=lambda: clock[0])
        dev, seq, ts = "arm-fab0", [0], [1797487200000]

        def send(msg_fn, *a, dt=0.0, **kw):
            clock[0] += dt
            ts[0] += int(dt * 1000)
            seq[0] += 1
            bf.on_message(msg_fn(seq[0], ts[0], *a, **kw), clock[0], "sse")

        def fallen():
            return S.band_fallen(bf.snapshot(dev), clock[0])
        send(_final_tel, dt=2.0)
        self.assertFalse(fallen())
        send(_final_ev, "fall", "demo", dt=0.3)                 # the check starts
        self.assertFalse(fallen(), "ev fall alone must not latch a fall")
        for left in (5, 3, 1):
            send(_final_tel, fall_st="check", fall_left_s=left, dt=1.7)
            self.assertFalse(fallen(), "check is not fallen (left %d s)" % left)
        for left in (10, 8, 6, 4, 2):
            send(_final_tel, fall_st="countdown", fall_left_s=left, dt=2.0)
            self.assertTrue(fallen(), "countdown is fallen (left %d s)" % left)
            self.assertEqual(bf.snapshot(dev)["rows"][-1]["fall_left_s"], left)
        send(_final_ev, "help", "demo", dt=1.5)
        self.assertTrue(fallen())
        for _ in range(20):                                      # help holds past 30 s
            send(_final_tel, fall_st="help", fall_left_s=None, dt=2.0)
            self.assertTrue(fallen())
        self.assertIsNone(bf.snapshot(dev)["rows"][-1]["fall_left_s"])
        send(_final_ev, "help_clear", "hub", dt=0.4)            # hub cancel: up at once
        self.assertFalse(fallen())
        send(_final_tel, fall_st="none", dt=1.6)
        self.assertFalse(fallen())
        # check -> the worker moves (fall_cancel moved): never fallen
        send(_final_ev, "fall", "tree", dt=1.0)
        send(_final_tel, fall_st="check", fall_left_s=14, dt=1.0)
        send(_final_ev, "fall_cancel", "moved", dt=0.5)
        self.assertFalse(fallen())
        send(_final_tel, fall_st="none", dt=1.5)
        self.assertFalse(fallen())
        # countdown -> the button (fall_cancel button): up before the next row arrives
        send(_final_ev, "fall", "rule", dt=1.0)
        send(_final_tel, fall_st="countdown", fall_left_s=29, dt=1.0)
        self.assertTrue(fallen())
        send(_final_ev, "fall_cancel", "button", dt=0.5)
        self.assertFalse(fallen())
        # a late ev fall (received after the check row): still not fallen
        send(_final_tel, fall_st="check", fall_left_s=15, dt=2.0)
        send(_final_ev, "fall", "tree+rule", dt=0.2)
        self.assertFalse(fallen())
        self.assertEqual(bf.n_bad, 0)

    def test_dev_health_band_fall_override(self):
        """A live run's target worker: once the band sent fall_st, its fall state replaces
        HubHealth's 30 s ev-fall hold (None keeps it); an edited fall still wins."""
        st = S.SIMMOD.healthy_state()
        src = S.StaticHealth(dataclasses_replace(st, fall=True))   # HubHealth after an ev fall
        box = {"bf": None}
        h = S._DevHealth(S.StaticHealth(st), "w0", src, "arm-fab0", band_fall=lambda: box["bf"])
        self.assertTrue(h.get(1.0, "w0").fall)                     # no fall_st yet: the hold
        box["bf"] = False
        self.assertFalse(h.get(1.0, "w0").fall)                    # check: not fallen
        box["bf"] = True
        self.assertTrue(h.get(1.0, "w0").fall)
        self.assertFalse(h.get(1.0, "w1").fall)                    # other workers untouched
        h2 = S._DevHealth(S.StaticHealth(st), "w0", src, "arm-fab0", fall_event_t=2.0,
                          band_fall=lambda: False)
        self.assertEqual((h2.get(1.0, "w0").fall, h2.get(2.0, "w0").fall), (False, True))

    def test_hub_bridge_tolerates_final_fields(self):
        """HubHealth, HubRecorder, replay_health and BandFeed read the final messages (status
        io, demo, check, acc, task, demo / scn / fall events, an unknown key) without error;
        demo values reach the HealthState like measured ones (same envelope / S_p input)."""
        HB = S.HB
        tmp = Path(tempfile.mkdtemp(prefix="px3d_final_"))
        try:
            clock = [100.0]
            hh = HB.HubHealth(clock=lambda: clock[0], link_check=False)
            rec = HB.HubRecorder(str(tmp / "rec.jsonl"), flush_every=1, clock=lambda: clock[0])
            bf = S.BandFeed(clock=lambda: clock[0])
            demo = {"left_s": 742, "sim": ["hr", "skin", "core"], "scn": ["fever"]}
            msgs = [FINAL_STATUS, _final_tel(2, 1797487200000),
                    _final_ev(3, 1797487200500, "demo", "on 900 s"),
                    _final_ev(4, 1797487200600, "scn", "fever"),
                    _final_tel(5, 1797487202000, hr=131.0, hr_q=1.0, skin=35.8, core=38.41,
                               core_var=0.01, demo=demo, check=["imu_stuck"], task=None,
                               sensors={"ppg": False, "skin": False, "imu": True, "amb": True,
                                        "globe": False}),
                    _final_ev(6, 1797487202500, "fall", "demo"),
                    _final_tel(7, 1797487204000, hr=131.0, hr_q=1.0, skin=35.8, core=38.41,
                               core_var=0.01, demo=demo, fall_st="check", fall_left_s=3),
                    {"v": 1, "type": "event", "dev": "arm-fab0", "seq": 8, "ts": 1797487204500,
                     "ev": "help_clear", "detail": "hub", "x_future": [1, 2]},
                    {"v": 1, "type": "cmd", "dev": "arm-fab0", "origin": "manual",
                     "cmd": {"v": 1, "type": "cmd", "cmd": "fall", "action": "test"}}]
            for m in msgs:
                clock[0] += 0.5
                for fn in (hh.on_message, rec.on_message, bf.on_message):
                    fn(json.loads(json.dumps(m)), clock[0], "sse")
            rec.close()
            self.assertEqual(bf.n_bad, 0)
            h = hh.get(0.0, "arm-fab0")
            self.assertEqual((h.hr, h.core, h.risk, h.state), (131.0, 38.41, "warning", "working"))
            self.assertTrue(h.hr_ok)
            self.assertTrue(h.fall)                     # HubHealth's own ev-fall hold (30 s) ...
            row = bf.snapshot("arm-fab0")["rows"][-1]
            self.assertFalse(S.band_fallen(bf.snapshot("arm-fab0"), clock[0]))   # ... the band: check
            self.assertEqual((row["demo"], row["check"], row["task"]), (demo, [], "walking"))
            # the same numbers without the demo object give the same health and envelope
            hh2 = HB.HubHealth(clock=lambda: clock[0], link_check=False)
            plain = _final_tel(5, 1797487202000, hr=131.0, hr_q=1.0, skin=35.8, core=38.41,
                               core_var=0.01)
            for k in ("demo", "check", "task", "acc", "x_future", "fall_st", "fall_left_s"):
                plain.pop(k)
            hh2.on_message(plain, clock[0], "sse")
            h2 = hh2.get(0.0, "arm-fab0")
            hh3 = HB.HubHealth(clock=lambda: clock[0], link_check=False)
            hh3.on_message(json.loads(json.dumps(msgs[4])), clock[0], "sse")
            h3 = hh3.get(0.0, "arm-fab0")
            for k in ("hr", "hr_ok", "core", "core_var", "psi", "risk", "state", "act_lvl"):
                self.assertEqual(getattr(h3, k), getattr(h2, k), k)
            self.assertEqual(S.envelope(h3).k_total, S.envelope(h2).k_total)
            # the recording replays (status / cmd skipped, the events and rows kept)
            lines = (tmp / "rec.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 8)
            self.assertIn('"io":{"vib":false', lines[0])
            rp = HB.replay_health(str(tmp / "rec.jsonl"))
            self.assertEqual(rp.n_telemetry("arm-fab0"), 3)
            self.assertEqual(rp.get(rp.duration_s(), "arm-fab0").core, 38.41)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


def dataclasses_replace(obj, **kw):
    import dataclasses
    return dataclasses.replace(obj, **kw)


class DriveStepperTest(unittest.TestCase):
    """DriveStepper on a real crossing World under export3d.Capture (no HTTP): a fake band and
    control, sim time as the clock."""

    @classmethod
    def setUpClass(cls):
        if S.PROXSIM_ERR:
            raise unittest.SkipTest("proxsim not importable: " + S.PROXSIM_ERR)

    def drive_run(self, mode, duration, plan, snap=None, settings=None):
        s = S.validate_settings(settings or {"base": "crossing", "duration": duration})
        scen, health, run_kw, warnings, info = S.build_scenario(s)
        wi = info["worker_index"]
        pts = S.prepare_drive_worker(scen, wi, mode, warnings)
        w = scen.workers[wi]
        now = [0.0]
        ctl = S.DriveControl(mode, clock=lambda: now[0])
        box: dict = {}
        dh = S._DriveHealth(health, w.id, S.StaticHealth(S.SIMMOD.healthy_state()), "arm-x",
                            lambda: box["stepper"].fallen)
        rec = []

        def on_tick(t, decs, hs):
            now[0] = t
            plan(t, ctl)
            cap = box["cap"]
            tr = cap.truths[-1][1][w.id]
            rec.append(dict(t=t, x=tr[0], y=tr[1], facing=tr[2], fallen=bool(tr[4]),
                            hfall=bool(hs[w.id].fall)))
            box["stepper"].tick(t, cap.world.workers[w.id], t)
        box["stepper"] = S.DriveStepper(w, pts, mode, lambda n: snap, ctl, scen.dt, 0.8)
        with S.E.Capture() as cap:
            box["cap"] = cap
            S.SIMMOD.run(scen, seed=0, health=dh, on_tick=on_tick, **run_kw)
        self.assertEqual(cap.world.P["fall_duration"], 0.8)
        for r in rec:                                     # safety sees the body's fall state
            self.assertEqual(r["hfall"], r["fallen"], r)
        return rec, box["stepper"], pts, warnings

    def test_keys_manual_speed(self):
        def plan(t, ctl):
            ctl.set(dict(dir=(0.0, 1.0), mode=None, speed=1.3, fall_test=False))
        rec, st, pts, warnings = self.drive_run("keys", 4.0, plan)
        self.assertIn("drive: shed occlusion off for the driven worker", warnings)
        dx, dy = rec[-1]["x"] - rec[0]["x"], rec[-1]["y"] - rec[0]["y"]
        ramp = 1.3 / S.DRIVE_ACC_UP
        self.assertAlmostEqual(dy, 1.3 * (3.95 - ramp) + 0.5 * S.DRIVE_ACC_UP * ramp ** 2,
                               delta=0.15)
        self.assertAlmostEqual(dx, 0.0, places=6)
        self.assertAlmostEqual(rec[-1]["facing"], math.pi / 2, places=3)
        self.assertEqual(st.read()["source"], "manual")
        tp = st.export_path()
        self.assertEqual(tp[0][0], 0.0)
        self.assertTrue(all(b[0] > a[0] for a, b in zip(tp, tp[1:])))
        self.assertAlmostEqual(tp[1][0] - tp[0][0], S.DRIVE_TRACK_DT, places=6)
        self.assertAlmostEqual(tp[-1][0], 4.05, places=6)

    def test_fall_clear_refall(self):
        def plan(t, ctl):
            ft = 1.5 <= t < 3.0 or t >= 3.5
            ctl.set(dict(dir=(0.0, 1.0), mode=None, speed=1.3, fall_test=ft))
        rec, st, pts, _ = self.drive_run("keys", 4.4, plan)
        fl = [r["fallen"] for r in rec]
        i1 = fl.index(True)
        t_req = next(r["t"] for r in rec if r["t"] >= 1.5)
        self.assertLessEqual(rec[i1]["t"] - t_req, 0.05 + 1e-6)          # within one tick
        i_up = fl.index(False, i1)
        self.assertLessEqual(rec[i_up]["t"] - 3.0, 0.1 + 1e-6)
        i2 = fl.index(True, i_up)
        falls = st.falls_out()
        self.assertEqual(len(falls), 2)
        self.assertIsNotNone(falls[0]["t_clear"])
        self.assertIsNone(falls[1]["t_clear"])
        self.assertTrue(all(f["t"] > 0 and f["duration"] == 0.8 for f in falls))
        self.assertAlmostEqual(falls[0]["dir"], math.pi / 2, places=2)    # forward fall
        dist = falls[0]["dist"]
        for i_fall, i_end in ((i1, i_up), (i2, len(rec))):
            x0, y0 = rec[i_fall - 1]["x"], rec[i_fall - 1]["y"]
            for r in rec[i_fall:i_end]:                    # slides from where it stood
                self.assertLessEqual(math.hypot(r["x"] - x0, r["y"] - y0), dist + 1e-3)
        lying = rec[i_up - 1]
        self.assertGreater(lying["y"] - rec[i1 - 1]["y"], 0.3)            # fell forward
        steps = [math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(rec, rec[1:])]
        self.assertLess(max(steps), 0.1)                   # no snap, no teleport
        self.assertEqual(st.read()["source"], "fallen")

    def test_path_mode_and_end(self):
        def plan(t, ctl):
            ctl.set(dict(dir=None, mode=None, speed=2.5, fall_test=False))
        rec, st, pts, _ = self.drive_run("path", 15.0, plan)
        self.assertEqual(len(pts), 3)
        for r in rec:
            s = S.project_on_path((r["x"], r["y"]), pts)
            px, py, _ = S.pose_on_path(s, pts)
            self.assertLess(math.hypot(r["x"] - px, r["y"] - py), 0.05, r)
        ro = st.read()
        self.assertEqual(ro["source"], "end_of_path")
        self.assertAlmostEqual(ro["path_s"], ro["path_len"], places=3)
        self.assertAlmostEqual(rec[-1]["x"], pts[-1][0], places=3)
        self.assertAlmostEqual(rec[-1]["y"], pts[-1][1], places=3)

    def test_band_speed_deadman_and_mode_switch(self):
        snap = _snap([dict(rx=1e9, act=0.08)])            # always fresh for a sim-time clock
        seq = []

        def plan(t, ctl):
            if t < 1.0:
                ctl.set(dict(dir=(1.0, 0.0), mode=None, speed=None, fall_test=False))
            elif 3.0 <= t < 3.1:
                ctl.set(dict(dir=None, mode="path", speed=None, fall_test=False))
            seq.append(t)
        rec, st, pts, _ = self.drive_run("keys", 5.0, plan, snap=snap)
        i_1 = next(i for i, r in enumerate(rec) if r["t"] >= 0.95)
        self.assertGreater(rec[i_1]["x"] - rec[0]["x"], 0.3)              # band speed, east
        i_dm = next(i for i, r in enumerate(rec) if r["t"] >= 2.95)
        self.assertGreater(rec[i_dm]["x"] - rec[i_1]["x"], 0.3)           # kept walking ...
        self.assertLess(abs(rec[i_dm]["x"] - rec[i_dm - 5]["x"]), 1e-9)  # ... dead-man: stopped
        ro = st.read()
        self.assertEqual(ro["mode"], "path")                             # switched to the path
        self.assertEqual(ro["source"], "band")
        self.assertAlmostEqual(ro["speed"], S.act_to_speed(0.08), places=3)
        self.assertGreater(rec[-1]["y"] - rec[i_dm]["y"], 0.3)           # walks north on it

    def test_bounds_clamp_and_controls(self):
        from types import SimpleNamespace
        spec = SimpleNamespace(path=[(0.0, -49.0, 0.0)], fall_at=None)
        wk = SimpleNamespace(facing=math.pi, x=-49.0, y=0.0, fall_started=False, fall_dir=(1, 0),
                             fall_dist=0.5, fall_tag_down=False)
        now = [0.0]
        ctl = S.DriveControl("keys", clock=lambda: now[0])
        st = S.DriveStepper(spec, None, "keys", lambda n: None, ctl, 0.05, 0.8)
        st.tick(0.0, wk, 0.0)
        self.assertEqual(st.read()["source"], "deadman")                 # never posted
        ctl.set(dict(dir=None, mode=None, speed=None, fall_test=False))
        st.tick(0.05, wk, 0.05)
        self.assertEqual(st.read()["source"], "no_dir")
        ctl.set(dict(dir=(0.5, 0.0), mode="path", speed=None, fall_test=False))
        st.tick(0.1, wk, 0.1)
        self.assertEqual(st.read()["mode"], "keys")                      # no walk path: keys
        self.assertEqual(st.read()["source"], "no_band")
        for k in range(100):
            now[0] = 0.15 + k * 0.05
            ctl.set(dict(dir=(-1.0, 0.0), mode=None, speed=2.5, fall_test=False))
            st.tick(now[0], wk, now[0])
        self.assertEqual(st.x, S.BOUNDS[0])
        self.assertEqual(spec.path, [(0.0, S.BOUNDS[0], st.y)])
        self.assertAlmostEqual(st.read()["target"], 2.5)
        ctl.set(dict(dir=(0.3, 0.0), mode=None, speed=2.0, fall_test=False))
        for k in range(60):
            now[0] += 0.05
            st.tick(now[0], wk, now[0])
            ctl.set(dict(dir=(0.3, 0.0), mode=None, speed=2.0, fall_test=False))
        self.assertAlmostEqual(st.read()["speed"], 0.6, places=6)        # |dir| scales the speed


class _Poller:
    """The browser side of POST /api/hub/live_frames: cursors + everything received."""

    def __init__(self, test):
        self.test = test
        self.run_id = None
        self.since = self.ev = self.rs = self.h = 0
        self.frames, self.events, self.reasons, self.health = [], [], [], []
        self.meta = None
        self.last = None

    def poll(self, ctrl=None, meta=None):
        body = dict(since=self.since, events_from=self.ev, reasons_from=self.rs,
                    health_from=self.h, meta=self.meta is None if meta is None else meta)
        if ctrl is not None:
            body["ctrl"] = ctrl
        st, d = self.test.req("POST", "/api/hub/live_frames", body)
        self.test.assertEqual(st, 200, d)
        if d.get("none"):
            return d
        if self.run_id is None:
            self.run_id = d["run_id"]
        self.test.assertEqual(d["run_id"], self.run_id)
        self.test.assertEqual(d["k0"], self.since)
        self.test.assertEqual((d["events_from"], d["reasons_from"], d["health_from"]),
                              (self.ev, self.rs, self.h))
        self.test.assertLessEqual(len(d["frames"]), S.LIVE_FRAMES_MAX)
        if "meta" in d:
            self.meta = d["meta"]
        self.frames += d["frames"]
        self.since += len(d["frames"])
        self.events += d["events"]
        self.ev += len(d["events"])
        self.reasons += d["reasons"]
        self.rs += len(d["reasons"])
        self.health += d["health"]
        self.h += len(d["health"])
        self.last = d
        return d

    def wait_done(self, timeout=20):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            d = self.poll()
            if d.get("done"):
                return d
            time.sleep(0.1)
        self.test.fail("live run did not end")


class _LiveHubCase(unittest.TestCase):
    """A sandbox server + its own FakeHub on free ports, recordings in a temp dir."""
    hub_kw: dict = {}

    @classmethod
    def setUpClass(cls):
        if S.PROXSIM_ERR:
            raise unittest.SkipTest("proxsim not importable: " + S.PROXSIM_ERR)
        cls.tmp = Path(tempfile.mkdtemp(prefix="px3d_drive_"))
        cls.httpd = S.make_server(0, layout_dir=cls.tmp / "layouts", quiet=True,
                                  rec_dir=cls.tmp / "rec")
        cls.port = cls.httpd.server_address[1]
        cls.th = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.th.start()
        cls.hub = FakeHub(**cls.hub_kw)

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.th.join(5)
        cls.hub.close()
        leftovers = list((cls.tmp / "rec").glob("*")) if (cls.tmp / "rec").exists() else []
        shutil.rmtree(cls.tmp, ignore_errors=True)
        assert not leftovers, leftovers

    req = ServerTest.req

    def connect(self, dev):
        st, d = self.req("POST", "/api/hub/connect", {"url": self.hub.url})
        self.assertEqual(st, 200, d)
        t_end = time.monotonic() + 5
        while time.monotonic() < t_end:
            st, d = self.req("GET", "/api/hub/status")
            if d["connected"] and dev in d["armbands"]:
                return d
            time.sleep(0.1)
        self.fail("hub never connected: %s" % d)

    def hub_safety(self):
        """Only reads + vibrate commands reached the hub; every command is {dev, cmd, pattern}
        with string values (no coordinate, heading or control number)."""
        with self.hub.lock:
            cmds = [json.loads(c) for c in self.hub.cmds]
            paths = {(m, p) for m, p in self.hub.requests}
        self.assertLessEqual(paths, {("GET", "/api/state"), ("GET", "/api/stream"),
                                     ("POST", "/api/cmd")})
        for c in cmds:
            self.assertEqual(set(c), {"dev", "cmd", "pattern"})
            self.assertEqual(c["cmd"], "vibrate")
            self.assertTrue(all(isinstance(v, str) for v in c.values()), c)
        self.assertEqual(self.httpd.hub.feed.stats()["n_listener_errors"], 0)
        self.assertEqual(self.httpd.hub.band.n_bad, 0)
        return cmds


class LiveFramesTest(_LiveHubCase):
    """POST /api/hub/live_frames on a normal live run: paging, and every live frame equals the
    final export's frame (same truth, same rounding)."""

    def test_live_frames_match_export(self):
        st, d = self.req("POST", "/api/hub/live_frames", {})
        self.assertEqual((st, d.get("none"), d["running"]), (200, True, False))
        self.connect("arm-02")
        st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing",
                                                                    "duration": 16},
                                                       "dev": "arm-02", "warn": False,
                                                       "realtime": 4})
        self.assertEqual(st, 200, d)
        self.assertIsNone(d["drive"])
        self.assertTrue(d["run_id"])
        # ctrl is only for drive runs (409); a bad ctrl is a 400 first
        st, e = self.req("POST", "/api/hub/live_frames", {"ctrl": {"dir": [1, 0]}})
        self.assertEqual(st, 409, e)
        self.assertIn("not a drive run", e["error"])
        st, e = self.req("POST", "/api/hub/live_frames", {"ctrl": {"dir": [3, 0]}})
        self.assertEqual(st, 400, e)
        pol = _Poller(self)
        d0 = pol.poll()
        m = pol.meta
        self.assertTrue(m["live"])
        self.assertIsNone(m["n_frames"])
        self.assertEqual((m["key"], m["group"], m["duration"], m["t0"], m["frame_dt"]),
                         ("sandbox", "sandbox", 16, 0.05, 0.05))
        self.assertTrue(m["title"].startswith("Live hub run: "))
        self.assertIn("LIVE hub health of arm-02", m["workers"][0]["health_source"])
        self.assertEqual(d0["metrics"]["min_pair"], ["tractor-1", "arm-02"])
        self.assertEqual(d0["health_cols"], ["t", "risk", "psi", "core", "hr", "state",
                                             "alertness", "fall"])
        self.assertEqual(d0["reasons"][0], ["baseline: no safety layer, vehicle keeps GO"])
        self.assertEqual(d0["falls"], [])
        self.assertIsNone(d0["drive"])
        time.sleep(0.3)
        d1 = pol.poll()
        self.assertNotIn("meta", d1)                       # since > 0 and meta false
        self.assertIn("meta", pol.poll(meta=True))
        self.assertTrue(d1["running"])
        d = pol.wait_done()
        self.assertFalse(d["running"])
        self.assertEqual(d["n"], len(pol.frames))
        for k, f in enumerate(pol.frames):                 # contiguous, t steps 0.05
            self.assertAlmostEqual(f["t"], 0.05 * (k + 1), delta=0.006)
        self.assertEqual(len(pol.frames), 320)
        st, last = self.req("POST", "/api/hub/live_frames", {"since": len(pol.frames)})
        self.assertEqual((last["frames"], last["done"], last["k0"]), ([], True, 320))
        st, big = self.req("POST", "/api/hub/live_frames", {"since": 10 ** 6})
        self.assertEqual((big["k0"], big["frames"]), (320, []))
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200)
        self.assertEqual(len(res["frames"]), len(pol.frames))
        self.assertIsNotNone(res["metrics"]["baseline"])  # a normal run keeps its baseline
        for k, (lf, ef) in enumerate(zip(pol.frames, res["frames"])):
            self.assertEqual(lf["t"], ef["t"], k)
            self.assertEqual(lf["w"], ef["w"], k)
            self.assertEqual(lf.get("links"), ef.get("links"), k)
            for lv, ev in zip(lf["v"], ef["v"]):
                for c in (0, 1, 2, 3, 4, 5, 7, 9, 10, 11, 12):
                    self.assertEqual(lv[c], ev[c], (k, c))
                if lv[6] is not None:
                    self.assertEqual(lv[6], ev[6], k)
                self.assertEqual(pol.reasons[lv[8]], res["reasons"][ev[8]], k)
        self.assertTrue(any(e[2] != "GO" for e in pol.events))
        self.assertEqual([e[:4] for e in pol.events], [e[:4] for e in res["events"]])
        for le, ee in zip(pol.events, res["events"]):
            self.assertEqual(pol.reasons[le[4]], res["reasons"][ee[4]])
        per_w = [[row for j, row in pol.health if j == jj] for jj in range(len(m["workers"]))]
        self.assertEqual(per_w, res["health"]["workers"])
        st, ls = self.req("GET", "/api/hub/live_status")
        self.assertEqual((ls["run_id"], ls["n_frames"], ls["drive"]), (pol.run_id, 320, None))
        self.hub_safety()


class DriveHttpTest(_LiveHubCase):
    """Drive with band end to end over HTTP against a FakeHub whose telemetry the test edits."""
    DEV = "arm-fab0"
    hub_kw = dict(devs=("arm-fab0",))

    def setUp(self):
        self.hub.set_tel(self.DEV, act=0.004, act_lvl="rest", state="worn", fall_st="none",
                         fall_left_s=None)

    def until(self, pol, cond, timeout, what, ctrl=None):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            d = pol.poll(ctrl)
            if cond(d):
                return d
            time.sleep(0.05)
        self.fail("%s: %s" % (what, pol.last and pol.last.get("drive")))

    def poster(self):
        """A thread that posts the control at 10 Hz (like the browser) while box['ctrl'] is set."""
        box = {"ctrl": None, "stop": threading.Event(), "codes": []}

        def go():
            far = 10 ** 6
            while not box["stop"].is_set():
                c = box["ctrl"]
                if c is not None:
                    st, _ = self.req("POST", "/api/hub/live_frames",
                                     {"since": far, "events_from": far, "reasons_from": far,
                                      "health_from": far, "ctrl": c})
                    box["codes"].append(st)
                box["stop"].wait(0.1)
        th = threading.Thread(target=go, daemon=True)
        th.start()
        box["thread"] = th
        return box

    def test_1_validation(self):
        dev = self.DEV
        self.connect(dev)
        st, d = self.req("POST", "/api/hub/live_frames", {"ctrl": {"dir": [1, 0]}})
        self.assertEqual((st, d.get("none")), (200, True))  # no run yet
        st, d = self.req("GET", "/api/ping")
        self.assertTrue(d["hub"]["drive"])
        base = {"settings": {"base": "crossing"}, "dev": dev}
        bad = [dict(base, drive={"mode": "fly"}), dict(base, drive={"mode": "keys", "x": 1}),
               dict(base, drive="keys"), dict(base, drive={"mode": "keys"}, extra=1),
               {"settings": {"base": "crossing", "worker": {"fall": {"t": 5}}}, "dev": dev,
                "drive": {"mode": "keys"}},
               {"settings": {"base": "crossing", "worker": {"sprint": {"t": 5}}}, "dev": dev,
                "drive": {}},
               {"settings": {"base": "crossing", "duration": 120}, "dev": dev, "realtime": 0.5,
                "drive": {"mode": "keys"}},
               {"settings": {"base": "radio_dropout"}, "dev": dev, "drive": {"mode": "path"}}]
        for body in bad:
            st, d = self.req("POST", "/api/hub/live_run", body)
            self.assertEqual(st, 400, (body, d))
            self.assertNotIn("Traceback", d["error"])
            self.assertFalse(self.httpd.run_lock.locked())
        st, d = self.req("POST", "/api/hub/live_run", bad[4])
        self.assertIn("no scripted sprint / fall", d["error"])
        st, d = self.req("POST", "/api/hub/live_run", bad[-1])
        self.assertIn("no walk path; use mode keys", d["error"])
        for body in ({"since": -1}, {"since": "a"}, {"since": 1.5}, {"x": 1}, {"meta": 1},
                     {"events_from": 2e6}, {"health_from": None}, {"ctrl": {"dir": [2, 0]}},
                     {"ctrl": {"dir": [1.2, 1.2]}}, {"ctrl": {"dir": [1]}},
                     {"ctrl": {"dir": ["a", 0]}}, {"ctrl": {"dir": [float("nan"), 0]}},
                     {"ctrl": {"mode": "fly"}}, {"ctrl": {"speed": 3}}, {"ctrl": {"speed": -0.1}},
                     {"ctrl": {"fall_test": "yes"}}, {"ctrl": {"x": 1}}, {"ctrl": [1, 0]}):
            st, d = self.req("POST", "/api/hub/live_frames", body)
            self.assertEqual(st, 400, (body, d))
        self.assertEqual(S._validate_ctrl({"dir": [3e-4, 0]})["dir"], None)
        dxy = S._validate_ctrl({"dir": [1.2, 0.9]})["dir"]
        self.assertAlmostEqual(dxy[0], 0.8)
        self.assertAlmostEqual(dxy[1], 0.6)
        self.assertEqual(S._validate_ctrl({"dir": [0.3, -0.4]})["dir"], (0.3, -0.4))
        # null sprint / fall are accepted (= clear); default duration 120 s; notes
        st, d = self.req("POST", "/api/hub/live_run", {
            "settings": {"base": "crossing", "worker": {"fall": None, "sprint": None}},
            "dev": dev, "warn": False, "realtime": 4, "drive": {"mode": "path"}})
        self.assertEqual(st, 200, d)
        self.assertEqual(d["duration"], S.DRIVE_DEFAULT_DURATION)
        self.assertEqual((d["drive"]["mode"], d["drive"]["worker"], d["drive"]["dev"]),
                         ("path", "arm-02", dev))
        self.assertIn("drive: shed occlusion off for the driven worker", d["notes"])
        self.assertTrue(any("realtime 4" in n for n in d["notes"]))
        self.assertEqual(d["drive"]["lag"], S.DRIVE_LAG)
        self.assertEqual(self.req("POST", "/api/hub/live_run", base)[0], 429)
        self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
        _Poller(self).wait_done(10)
        st, d = self.req("POST", "/api/hub/live_frames", {"ctrl": {"dir": [1, 0]}})
        self.assertEqual(st, 200)                          # ctrl on a finished run: ignored
        self.assertFalse(self.httpd.run_lock.locked())
        self.assertEqual(S._drive_default_duration("three_tractors_map"), 50.0)

    def test_2_keys_run(self):
        dev, wi = self.DEV, 0
        self.connect(dev)
        time.sleep(0.3)
        with self.hub.lock:
            self.hub.cmds.clear()
            self.hub.requests.clear()
        settings = {"base": "crossing", "duration": 60,
                    "worker": {"start": [40, 30], "cross": [40, 34], "timing": "keep"}}
        st, d = self.req("POST", "/api/hub/live_run", {"settings": settings, "dev": dev,
                                                       "warn": True, "realtime": 4,
                                                       "drive": {"mode": "keys"}})
        self.assertEqual(st, 200, d)
        self.assertEqual((d["drive"]["mode"], d["drive"]["worker_index"]), ("keys", wi))
        post = self.poster()
        try:
            post["ctrl"] = {"dir": [1, 0]}
            pol = _Poller(self)
            pol.poll()
            m = pol.meta
            self.assertTrue(m["title"].startswith("Drive with band: "))
            self.assertEqual(m["drive"]["mode"], "keys")
            self.assertIsNone(m["workers"][wi]["fall"])
            self.assertEqual(m["workers"][wi]["falls"], [])
            self.assertIn("driven live", m["workers"][wi]["health_source"])
            # 1. the band rests (act 0.004 g): no motion although a direction is posted
            d = self.until(pol, lambda d: d["drive"]["source"] == "band" and len(pol.frames) > 20,
                           3, "band source")
            time.sleep(0.4)
            d = pol.poll()
            self.assertEqual(d["drive"]["speed"], 0)
            self.assertEqual((d["drive"]["act"], d["drive"]["act_lvl"]), (0.004, "rest"))
            x0, y0 = pol.frames[0]["w"][wi][:2]
            for f in pol.frames:
                self.assertLess(math.hypot(f["w"][wi][0] - x0, f["w"][wi][1] - y0), 0.05)
            # 2. walking: act 0.08 g -> about 1.35 m/s within 1 s, along +x
            self.hub.set_tel(dev, act=0.08)
            t0 = time.monotonic()
            d = self.until(pol, lambda d: abs(d["drive"]["speed"] - S.act_to_speed(0.08)) < 0.02,
                           1.5, "walk speed")
            self.assertLess(time.monotonic() - t0, 1.2)
            self.assertAlmostEqual(d["drive"]["speed"], 1.35, delta=0.02)
            self.assertEqual(d["drive"]["source"], "band")
            k1 = len(pol.frames) - 1
            time.sleep(0.3)
            pol.poll()
            a, b = pol.frames[k1]["w"][wi], pol.frames[-1]["w"][wi]
            self.assertGreater(b[0] - a[0], 0.3)
            self.assertLess(abs(b[1] - a[1]), 0.02)
            self.assertAlmostEqual(b[2], 0.0, places=2)               # facing east
            # 3. no control posts: the dead-man stops the worker
            post["ctrl"] = None
            t0 = time.monotonic()
            self.until(pol, lambda d: d["drive"]["speed"] == 0 and
                       d["drive"]["source"] == "deadman", 1.5, "dead-man")
            self.assertLess(time.monotonic() - t0, 1.5)
            # 4. a manual speed (testing without a band)
            post["ctrl"] = {"dir": [1, 0], "speed": 2.0}
            d = self.until(pol, lambda d: abs(d["drive"]["speed"] - 2.0) < 1e-3, 2.0, "manual")
            self.assertEqual(d["drive"]["source"], "manual")
            # 5. the machine reacts (SLOW / STOP) and the armband buzzes
            self.until(pol, lambda d: any(e[2] in ("SLOW", "STOP") for e in pol.events)
                       and self.hub.cmds, 8.0, "SLOW / STOP + vibrate")
            # 6. the band's fall countdown: the worker falls in the frames and in the health
            self.hub.set_tel(dev, fall_st="countdown", fall_left_s=20)
            t0 = time.monotonic()
            d = self.until(pol, lambda d: pol.frames and pol.frames[-1]["w"][wi][4] == 1, 1.5,
                           "fall")
            self.assertLess(time.monotonic() - t0, 1.2)
            self.assertEqual(len(d["falls"]), 1)
            f0 = d["falls"][0]
            self.assertEqual((f0["worker"], f0["source"], f0["t_clear"]), (wi, "band", None))
            self.assertEqual(f0["duration"], 0.8)
            d = self.until(pol, lambda d: d["drive"]["fallen"] and d["drive"]["fall_st"]
                           == "countdown", 1.0, "fall readout")
            self.assertEqual((d["drive"]["fall_left_s"], d["drive"]["source"]), (20, "fallen"))
            self.assertTrue(d["drive"]["band_fallen"])
            self.assertTrue(any(j == wi and row[7] == 1 for j, row in pol.health))
            k_fall = next(k for k, f in enumerate(pol.frames) if f["w"][wi][4] == 1)
            self.assertAlmostEqual(pol.frames[k_fall]["t"] - f0["t"], 0.025, delta=0.006)
            # 7. fall_st none: the worker stands up where it lies
            self.hub.set_tel(dev, fall_st="none", fall_left_s=None)
            d = self.until(pol, lambda d: pol.frames[-1]["w"][wi][4] == 0 and
                           d["falls"][0]["t_clear"] is not None, 2.0, "stand up")
            hrows = [row for j, row in pol.health if j == wi]
            self.assertEqual((hrows[-1][7], max(r[7] for r in hrows)), (0, 1))
            k_up = next(k for k in range(k_fall, len(pol.frames))
                        if pol.frames[k]["w"][wi][4] == 0)
            lie, up = pol.frames[k_up - 1]["w"][wi], pol.frames[k_up]["w"][wi]
            self.assertLess(math.hypot(up[0] - lie[0], up[1] - lie[1]), 0.02)
            # every health fall flag equals the body's fallen flag of the same frame
            fl = {round(f["t"], 2): f["w"][wi][4] for f in pol.frames}
            hfl = [row for j, row in pol.health if j == wi]
            for row in hfl:
                if round(row[0], 2) in fl:
                    self.assertEqual(row[7], fl[round(row[0], 2)], row)
            # 8. cancel -> the replay: no baseline, the walked track, the falls, same frames
            self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
            pol.wait_done()
        finally:
            post["stop"].set()
            post["thread"].join(5)
        self.assertTrue(post["codes"])
        self.assertEqual(set(post["codes"]), {200})
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200, res)
        self.assertIsNone(res["metrics"]["baseline"])
        self.assertIsNone(res["sandbox"]["result"]["baseline"])
        mw = res["meta"]["workers"][wi]
        self.assertEqual(len(mw["falls"]), 1)
        self.assertIsNotNone(mw["falls"][0]["t_clear"])
        self.assertIsNone(mw["fall"])
        self.assertEqual(mw["path"][0][0], 0)
        self.assertTrue(all(q[0] > p[0] for p, q in zip(mw["path"], mw["path"][1:])))
        self.assertGreater(mw["path"][-1][1] - mw["path"][0][1], 1.0)
        dl = res["sandbox"]["live"]["drive"]
        self.assertEqual((dl["mode"], dl["worker_index"], len(dl["falls"])), ("keys", wi, 1))
        self.assertGreater(dl["band"]["rows"], 10)
        self.assertEqual(dl["band"]["last_act"], 0.08)
        self.assertTrue(res["sandbox"]["live"]["cancelled"])
        # a cancelled run replays what ran (no frozen tail up to the planned 120 s)
        self.assertEqual(res["meta"]["duration"], res["frames"][-1]["t"])
        self.assertLess(res["meta"]["duration"], S.DRIVE_DEFAULT_DURATION)
        self.assertEqual(res["meta"]["drive"]["mode"], "keys")
        self.assertEqual(len(res["frames"]), len(pol.frames))
        for lf, ef in zip(pol.frames, res["frames"]):
            self.assertEqual(lf["w"], ef["w"])
            self.assertEqual([v[:6] for v in lf["v"]], [v[:6] for v in ef["v"]])
        cmds = self.hub_safety()
        self.assertTrue(cmds)
        self.assertEqual({c["dev"] for c in cmds}, {dev})

    def test_3_path_run_and_fall_events(self):
        dev, wi = self.DEV, 0
        # a band without fall_st (today's firmware): a fresh session never saw one
        self.hub.set_tel(dev, fall_st=None, fall_left_s=None, act=0.08)
        self.connect(dev)
        time.sleep(0.3)
        st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing",
                                                                    "duration": 40},
                                                       "dev": dev, "warn": False, "realtime": 4,
                                                       "drive": {"mode": "path"}})
        self.assertEqual(st, 200, d)
        pol = _Poller(self)
        pol.poll()
        pts = [tuple(p) for p in pol.meta["drive"]["path"]]
        self.assertEqual(len(pts), 3)
        self.assertEqual([p[1:] for p in pol.meta["workers"][wi]["path"]], [list(p) for p in pts])
        d = self.until(pol, lambda d: d["drive"]["speed"] > 1.2 and d["drive"]["source"] == "band",
                       2.0, "path walk")
        time.sleep(0.4)
        d = pol.poll()
        s0 = d["drive"]["path_s"]
        self.assertGreater(s0, 1.0)
        for f in pol.frames:                               # on the scenario walk
            x, y = f["w"][wi][:2]
            px, py, _ = S.pose_on_path(S.project_on_path((x, y), pts), pts)
            self.assertLess(math.hypot(x - px, y - py), 0.05, f)
        self.hub.event(dev, "fall")
        d = self.until(pol, lambda d: pol.frames[-1]["w"][wi][4] == 1, 1.5, "ev fall")
        self.assertEqual(d["falls"][0]["source"], "band")
        self.assertIsNone(d["drive"]["fall_st"])
        self.hub.event(dev, "fall_cancel")
        d = self.until(pol, lambda d: pol.frames[-1]["w"][wi][4] == 0, 2.0, "ev fall_cancel")
        s1 = d["drive"]["path_s"]
        d = self.until(pol, lambda d: d["drive"]["path_s"] > s1 + 0.5, 2.0, "walks on")
        self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
        pol.wait_done()
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200, res)
        self.assertEqual(len(res["meta"]["workers"][wi]["falls"]), 1)
        self.assertEqual(res["sandbox"]["live"]["drive"]["mode"], "path")
        self.hub_safety()


    def test_4_final_firmware_fall_flow_and_demo(self):
        """The 2026-12-16 firmware over HTTP (the FakeHub runs the band's fall flow and demo
        mode): check does not fall (the worker keeps walking), countdown falls, help stays fallen,
        the hub cancel stands the worker up, a check cancelled by moving never falls; demo / task
        / check reach the drive block, the hub status table and the run labels; the status io and
        an unknown key break no reader."""
        dev, wi, hub = self.DEV, 0, self.hub
        hub.clear_tel(dev, "fall_st", "fall_left_s")
        hub.set_tel(dev, task="still", check=["imu_stuck"], x_future={"k": [1, {"z": None}]})
        hub.demo_on(dev, ttl_s=900, scn=("fever", "heatstroke"))
        post = None

        def status_band():
            st, d = self.req("GET", "/api/hub/status")
            self.assertEqual(st, 200, d)
            return d["armbands"][dev]
        try:
            self.connect(dev)
            t_end = time.monotonic() + 3
            while time.monotonic() < t_end and not status_band()["band"]["demo"]:
                time.sleep(0.1)
            a = status_band()
            self.assertEqual((a["hr"], a["core"]), (131.0, 38.41))     # demo values, used as real
            self.assertEqual(a["band"]["demo"]["scn"], ["fever", "heatstroke"])
            self.assertEqual(a["band"]["demo"]["sim"], ["hr", "skin", "core"])
            self.assertGreater(a["band"]["demo"]["left_s"], 880)
            self.assertEqual((a["band"]["task"], a["band"]["check"], a["band"]["fall_st"],
                              a["fall"]), ("still", ["imu_stuck"], "none", False))
            settings = {"base": "crossing", "duration": 60,
                        "worker": {"start": [40, 4], "cross": [40, 8], "timing": "keep"}}
            st, d = self.req("POST", "/api/hub/live_run", {"settings": settings, "dev": dev,
                                                           "warn": False, "realtime": 1,
                                                           "drive": {"mode": "keys"}})
            self.assertEqual(st, 200, d)
            post = self.poster()
            post["ctrl"] = {"dir": [1, 0], "speed": 1.0}
            pol = _Poller(self)
            pol.poll()
            self.assertIn("band DEMO mode: fever, heatstroke (sim hr, skin, core",
                          pol.meta["workers"][wi]["health_source"])
            d = self.until(pol, lambda d: d["drive"]["speed"] > 0.9 and d["drive"]["demo"], 3.0,
                           "walking with the demo block")
            dv = d["drive"]
            self.assertEqual((dv["task"], dv["check"], dv["fall_st"], dv["fall_left_s"]),
                             ("still", ["imu_stuck"], "none", None))
            self.assertEqual((dv["demo"]["sim"], dv["demo"]["scn"]),
                             (["hr", "skin", "core"], ["fever", "heatstroke"]))
            self.assertEqual(dv["source"], "manual")
            # 1. fall test -> check: NOT fallen, the worker keeps walking
            self.assertTrue(hub.fall_test(dev, check_s=1.5, countdown_s=1.5))
            d = self.until(pol, lambda d: d["drive"]["fall_st"] == "check", 1.0, "check")
            self.assertIn(d["drive"]["fall_left_s"], (1, 2))
            self.assertFalse(status_band()["fall"])
            k_check = len(pol.frames)
            while d["drive"]["fall_st"] == "check":
                self.assertFalse(d["drive"]["fallen"], d["drive"])
                self.assertFalse(d["drive"]["band_fallen"])
                d = pol.poll()
                time.sleep(0.05)
            self.assertTrue(all(f["w"][wi][4] == 0 for f in pol.frames[k_check:-3]))
            moved = pol.frames[-4]["w"][wi][0] - pol.frames[k_check]["w"][wi][0]
            self.assertGreater(moved, 0.5)                              # walked during the check
            # 2. countdown: fallen (body and health), seconds left on the card
            d = self.until(pol, lambda d: d["drive"]["fallen"] and d["drive"]["fall_st"]
                           == "countdown", 1.0, "countdown fall")
            self.assertIn(d["drive"]["fall_left_s"], (1, 2))
            self.assertEqual(d["drive"]["source"], "fallen")
            self.assertTrue(status_band()["fall"])
            self.until(pol, lambda d: pol.frames[-1]["w"][wi][4] == 1, 1.0, "body down")
            # 3. help: stays fallen, no seconds left
            d = self.until(pol, lambda d: d["drive"]["fall_st"] == "help", 2.5, "help")
            self.assertTrue(d["drive"]["fallen"])
            self.assertIsNone(d["drive"]["fall_left_s"])
            time.sleep(1.0)
            d = pol.poll()
            self.assertTrue(d["drive"]["fallen"] and d["drive"]["fall_st"] == "help")
            self.assertEqual(len(d["falls"]), 1)
            self.assertIsNone(d["falls"][0]["t_clear"])
            # 4. hub cancel (help_clear hub): stands up where it lies (the help_clear event can
            # land before the next telemetry row carries fall_st none: wait for both)
            self.assertTrue(hub.fall_cancel(dev))
            d = self.until(pol, lambda d: not d["drive"]["fallen"] and d["falls"][0]["t_clear"]
                           is not None and pol.frames[-1]["w"][wi][4] == 0
                           and d["drive"]["fall_st"] == "none", 2.0, "stand up")
            self.assertEqual(d["drive"]["fall_st"], "none")
            self.assertFalse(status_band()["fall"])
            # 5. a check cancelled by moving never falls
            self.assertTrue(hub.fall_test(dev, check_s=3.0, countdown_s=3.0))
            self.until(pol, lambda d: d["drive"]["fall_st"] == "check", 1.0, "check 2")
            self.assertTrue(hub.fall_cancel(dev, by="moved"))
            d = self.until(pol, lambda d: d["drive"]["fall_st"] == "none", 1.0, "moved")
            self.assertFalse(d["drive"]["fallen"])
            self.assertEqual(len(d["falls"]), 1)
            hrows = [row for j, row in pol.health if j == wi]
            self.assertEqual(hrows[-1][7], 0)
            self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
            pol.wait_done()
        finally:
            if post is not None:
                post["stop"].set()
                post["thread"].join(5)
            hub.fall_cancel(dev)
            hub.demo_off(dev)
            hub.clear_tel(dev, "task", "check", "x_future")
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200, res)
        live = res["sandbox"]["live"]
        self.assertGreater(live["band_demo_rows"], 10)
        self.assertEqual(live["drive"]["band"]["demo_rows"], live["band_demo_rows"])
        self.assertTrue(any(w.startswith("band demo mode:") for w in res["sandbox"]["warnings"]))
        self.assertIn("band DEMO mode", res["meta"]["workers"][wi]["health_source"])
        self.assertEqual(len(res["meta"]["workers"][wi]["falls"]), 1)
        self.hub_safety()


class SiteDriveHttpTest(_LiveHubCase):
    """Drive with band on the construction site (drive-only base) over HTTP, realtime 2: the
    rules, then the help walk end to end (the 2 nearest crew walk to the fallen worker, stop
    there, walk back after the clear) from Fall (test) and from the band's own fall flow."""
    DEV = "arm-fab0"
    hub_kw = dict(devs=("arm-fab0",))
    WI = 8                                               # arm-09, the default worker

    def setUp(self):
        self.hub.set_tel(self.DEV, act=0.1, act_lvl="moderate", state="worn", fall_st="none",
                         fall_left_s=None)

    def tearDown(self):                                  # a failed test leaves no run behind
        self.req("POST", "/api/hub/live_cancel", {})
        t_end = time.monotonic() + 20
        while self.httpd.live_running() and time.monotonic() < t_end:
            time.sleep(0.1)

    until = DriveHttpTest.until
    poster = DriveHttpTest.poster

    def body(self, **settings):
        st = {"base": "construction_site", "worker": {"index": self.WI}}
        st.update(settings)
        return {"settings": st, "dev": self.DEV, "warn": True, "realtime": 2,
                "drive": {"mode": "path"}}

    def test_1_validation(self):
        self.connect(self.DEV)
        site = {"base": "construction_site"}
        bad = [({"settings": site, "dev": self.DEV}, "drive only (send drive)"),
               (self.body(machine={"speed": 2}), "settings.machine: not editable"),
               (self.body(anchors=[]), "settings.anchors: not editable"),
               (self.body(tech="ble"), "settings.tech: not editable"),
               (self.body(variant={"a": 1}), "settings.variant: not editable"),
               (self.body(worker={"index": 8, "start": [40, 30]}),
                "settings.worker.start: not editable"),
               (self.body(safety=False), "always runs with the shield"),
               (self.body(duration=181), "duration"),
               (self.body(duration=9), "duration"),
               (self.body(worker={"index": 16}), "worker.index"),
               (dict(self.body(), realtime=2.5), "limited to 2")]
        for body, msg in bad:
            st, d = self.req("POST", "/api/hub/live_run", body)
            self.assertEqual(st, 400, (body, d))
            self.assertIn(msg, d["error"], body)
            self.assertFalse(self.httpd.run_lock.locked())
        # no duration -> 120 s; no worker index -> the default worker (arm-09)
        body = self.body()
        del body["settings"]["worker"]
        st, d = self.req("POST", "/api/hub/live_run", body)
        self.assertEqual(st, 200, d)
        self.assertEqual(d["duration"], 120)
        self.assertEqual((d["drive"]["worker"], d["drive"]["worker_index"]), ("arm-09", self.WI))
        self.assertEqual(S._drive_default_duration("construction_site"), 120)
        self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
        _Poller(self).wait_done(15)
        self.assertFalse(self.httpd.run_lock.locked())

    def check_meta(self, m):
        self.assertEqual(m["cols"]["v"][13:], list(S.E.V_EXT_COLS))
        self.assertEqual(len(m["cols"]["v"]), 18)
        self.assertEqual(m["assist"], S.SA.meta_block())
        self.assertNotIn("sitemap", m)
        self.assertEqual(m["scenario_meta"]["theme"], "construction")
        self.assertEqual(len(m["workers"]), 16)
        self.assertEqual(m["workers"][self.WI]["id"], "arm-09")

    def walk_help(self, pol, fall_on, fall_off):
        """Fall at about t = 6 s, both helpers arrive, clear, everybody back. -> (k_fall, k_clear)."""
        wi = self.WI
        self.until(pol, lambda d: d["drive"]["source"] == "band" and d["drive"]["speed"] > 1.0,
                   4.0, "band walk")
        self.until(pol, lambda d: pol.frames and pol.frames[-1]["t"] >= 6.0, 8.0, "t = 6 s")
        fall_on()
        self.until(pol, lambda d: d["drive"]["fallen"] and pol.frames[-1]["w"][wi][4] == 1, 4.0,
                   "fall")
        k_fall = next(k for k, f in enumerate(pol.frames) if f["w"][wi][4] == 1)
        d = self.until(pol, lambda d: (d["drive"].get("assist") or {}).get("helpers"), 2.0,
                       "helpers picked")
        a = d["drive"]["assist"]
        self.assertEqual((a["down"], a["radius_m"], a["why"]), (1, 40, None))
        self.assertEqual(a["target"]["worker"], "arm-09")
        self.assertEqual(len(a["helpers"]), 2)
        self.assertTrue(all(h["state"] in ("going", "arrived") for h in a["helpers"]))
        self.assertTrue(all(0 < h["dist_m"] <= 40 for h in a["helpers"]))
        d = self.until(pol, lambda d: [h["state"] for h in d["drive"]["assist"]["helpers"]]
                       == ["arrived", "arrived"], 12.0, "both arrived")
        self.assertTrue(all(h["dist_m"] <= 1.3 and h["eta_s"] == 0
                            for h in d["drive"]["assist"]["helpers"]))
        fall_off()
        d = self.until(pol, lambda d: not d["drive"]["fallen"] and
                       (d["drive"]["assist"] or {}).get("down") == 0, 4.0, "clear")
        self.assertTrue(all(h["state"] == "returning" for h in d["drive"]["assist"]["helpers"]))
        k_clear = len(pol.frames)
        self.until(pol, lambda d: d["drive"]["assist"] is None and "assist" not in
                   pol.frames[-1], 12.0, "everybody back")
        # the frames: down 1 with 2 helpers going -> arrived, then down 0 returning, then none
        blocks = [(k, f["assist"]) for k, f in enumerate(pol.frames) if "assist" in f]
        self.assertEqual(blocks[0][0], k_fall - 1)     # the fall tick (the body is down at t + dt/2)
        helpers = {r[0] for _k, b in blocks for r in b["h"]}
        self.assertEqual(len(helpers), 2)
        self.assertNotIn(wi, helpers)
        for j in helpers:
            seq = []
            for _k, b in blocks:
                for r in b["h"]:
                    if r[0] == j and (not seq or seq[-1] != r[1]):
                        seq.append(r[1])
            self.assertEqual(seq, [0, 1, 2], j)
        downs = [b["down"] for _k, b in blocks]
        self.assertEqual(downs, sorted(downs, reverse=True))        # down 1, then down 0
        self.assertEqual((downs[0], downs[-1]), (1, 0))
        self.assertLessEqual(next(k for k, b in blocks if b["down"] == 0), k_clear)
        self.assertTrue(all(b["ep"] == 1 and b["to"] == wi for _k, b in blocks))
        for k, b in blocks:                                   # fallen = the block's target
            self.assertEqual(len(b["h"][0]), len(S.SA.COLS))
        last = blocks[-1][0]
        self.assertTrue(all("assist" not in f for f in pol.frames[last + 1:]))
        return k_fall, k_clear, helpers

    def check_result(self, pol, helpers, source):
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200, res)
        m = res["meta"]
        self.assertEqual(m["assist"], S.SA.meta_block())
        self.assertIn("sitemap", m)                          # the replay keeps the site map
        self.assertEqual(m["scenario_meta"]["theme"], "construction")
        self.assertEqual(m["cols"]["v"][13:], list(S.E.V_EXT_COLS))
        self.assertIsNone(res["metrics"]["baseline"])
        self.assertEqual(len(res["frames"]), len(pol.frames))
        for k, (lf, ef) in enumerate(zip(pol.frames, res["frames"])):
            self.assertEqual(lf["t"], ef["t"], k)
            self.assertEqual(lf["w"], ef["w"], k)
            self.assertEqual(lf.get("assist"), ef.get("assist"), k)
            for lv, ev in zip(lf["v"], ef["v"]):
                self.assertEqual(len(lv), 18)
                for c in (0, 1, 2, 3, 4, 5, 7, 9, 10, 11, 12, 13, 14, 15, 16, 17):
                    self.assertEqual(lv[c], ev[c], (k, c))
                if lv[6] is not None:
                    self.assertEqual(lv[6], ev[6], k)
        live = res["sandbox"]["live"]
        eps = live["assist"]
        self.assertEqual(len(eps), 1)
        ep = eps[0]
        self.assertIsNone(ep["why"])
        self.assertIsNotNone(ep["t_clear"])
        self.assertEqual({h["index"] for h in ep["helpers"]}, helpers)
        for h in ep["helpers"]:
            self.assertTrue(ep["t_fall"] <= h["t_start"] < h["t_arrive"] <= ep["t_clear"]
                            < h["t_back"], h)
            self.assertLessEqual(h["walk_m"], 40)
            self.assertGreaterEqual(h["walk_m"] + 1e-6, h["straight_m"] - 1.2 - 0.1)
        self.assertEqual(len(m["workers"][self.WI]["falls"]), 1)
        self.assertEqual(len(live["drive"]["falls"]), 1)
        falls = pol.last["falls"]                            # the live block names the source
        self.assertEqual(len(falls), 1)
        self.assertEqual(falls[0]["source"], source)
        self.assertAlmostEqual(falls[0]["t"], ep["t_fall"], delta=0.06)
        # the export never carries private fields or worker estimates inside the camp
        def keys(o):
            if isinstance(o, dict):
                for k, v in o.items():
                    yield k
                    yield from keys(v)
            elif isinstance(o, list):
                for v in o:
                    yield from keys(v)
        self.assertFalse([k for k in keys(res) if str(k).startswith("_")])
        px0, py0, px1, py1 = m["sitemap"]["privacy"][0]
        wids = {w["id"] for w in m["workers"]}
        nodes = m.get("map_nodes") or []
        inside = lambda x, y: px0 <= x <= px1 and py0 <= y <= py1      # noqa: E731
        for f in res["frames"]:
            for r in f.get("est") or []:
                self.assertFalse(inside(r[2], r[3]), r)
            for r in f.get("map") or []:
                if nodes[r[0]] in wids:
                    self.assertFalse(inside(r[1], r[2]), r)
        return res

    def test_2_fall_test_help_and_return(self):
        self.connect(self.DEV)
        time.sleep(0.3)
        with self.hub.lock:
            self.hub.cmds.clear()
            self.hub.requests.clear()
        st, d = self.req("POST", "/api/hub/live_run", self.body(duration=40))
        self.assertEqual(st, 200, d)
        self.assertEqual(d["duration"], 40)
        post = self.poster()
        try:
            post["ctrl"] = {"fall_test": False}
            pol = _Poller(self)
            pol.poll()
            self.check_meta(pol.meta)
            self.assertTrue(pol.meta["title"].startswith("Drive with band: "))
            d = self.until(pol, lambda d: len(pol.frames) > 5, 3.0, "frames")
            self.assertTrue(all(len(v) == 18 for f in pol.frames for v in f["v"]))
            self.assertIsNone(d["drive"]["assist"])                     # no episode yet
            on = lambda: post.update(ctrl={"fall_test": True})          # noqa: E731
            off = lambda: post.update(ctrl={"fall_test": False})        # noqa: E731
            _kf, _kc, helpers = self.walk_help(pol, on, off)
            self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
            pol.wait_done(20)
        finally:
            post["stop"].set()
            post["thread"].join(5)
        self.assertEqual(set(post["codes"]), {200})
        res = self.check_result(pol, helpers, "test")
        self.assertTrue(res["sandbox"]["live"]["cancelled"])
        self.assertEqual({c["dev"] for c in self.hub_safety()} - {self.DEV}, set())

    def test_3_band_fall_flow(self):
        dev, hub = self.DEV, self.hub
        hub.clear_tel(dev, "fall_st", "fall_left_s")     # the FakeHub's fall flow sets them
        self.connect(dev)
        time.sleep(0.3)
        with hub.lock:
            hub.cmds.clear()
            hub.requests.clear()
        st, d = self.req("POST", "/api/hub/live_run", self.body(duration=40))
        self.assertEqual(st, 200, d)
        pol = _Poller(self)
        try:
            pol.poll()
            self.check_meta(pol.meta)
            seen = []

            def on():
                self.assertTrue(hub.fall_test(dev, check_s=0.3, countdown_s=1.0))

            def off():
                d = self.until(pol, lambda d: d["drive"]["fall_st"] == "help", 3.0, "help")
                seen.append(d["drive"]["fall_st"])
                self.assertTrue(hub.fall_cancel(dev))                   # help -> help_clear
            _kf, _kc, helpers = self.walk_help(pol, on, off)
            self.assertEqual(seen, ["help"])
            d = self.until(pol, lambda d: d["drive"]["fall_st"] == "none", 2.0, "none")
            self.assertEqual(self.req("POST", "/api/hub/live_cancel", {})[0], 200)
            pol.wait_done(20)
        finally:
            hub.fall_cancel(dev)
        self.check_result(pol, helpers, "band")
        cmds = self.hub_safety()
        self.assertEqual({c["dev"] for c in cmds} - {dev}, set())   # only the driven band

    def test_4_farm_drive_has_no_assist(self):
        self.connect(self.DEV)
        st, d = self.req("POST", "/api/hub/live_run", {
            "settings": {"base": "crossing", "duration": 12}, "dev": self.DEV, "warn": False,
            "realtime": 4, "drive": {"mode": "path"}})
        self.assertEqual(st, 200, d)
        pol = _Poller(self)
        pol.poll()
        self.assertNotIn("assist", pol.meta)
        self.assertEqual(len(pol.meta["cols"]["v"]), 13)
        d = self.until(pol, lambda d: len(pol.frames) > 10, 3.0, "frames")
        self.assertNotIn("assist", d["drive"])
        pol.wait_done(10)
        self.assertTrue(all("assist" not in f and len(v) == 13 for f in pol.frames
                            for v in f["v"]))
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertNotIn("assist", res["meta"])
        self.assertNotIn("assist", res["sandbox"]["live"])
        self.assertTrue(all("assist" not in f for f in res["frames"]))


class SwitchHttpTest(_LiveHubCase):
    """The LIVE DATA / SIMULATION switch (src/sandbox/mode.js) over HTTP: the status 'sim' flag
    that lets it pick the real board, and its exact one-click drive request ending in a replay
    marked live."""
    hub_kw = dict(devs=("arm-fab0", "arm-02"), sim_devs=("arm-02",))
    # the client's payload: panel.driveRequest({dev, mode: 'path', follow: true, warn: true,
    # workerIndex: 0}) on an untouched panel, then driveRun's live_run body
    SWITCH_BODY = {"settings": {"schema": 1, "base": "crossing", "safety": True, "seed": 0,
                                "worker": {"index": 0}},
                   "dev": "arm-fab0", "warn": True, "realtime": 1, "drive": {"mode": "path"}}

    def ensure_connected(self):
        """The switch's rule: no POST /api/hub/connect when the session already uses the URL."""
        st, d = self.req("GET", "/api/hub/status")
        self.assertEqual(st, 200, d)
        if d.get("session") and d.get("url") == self.hub.url and d["connected"] \
                and "arm-fab0" in d["armbands"]:
            return d
        return self.connect("arm-fab0")

    def test_1_status_sim_flag(self):
        st, d = self.req("POST", "/api/hub/connect", {"url": self.hub.url})
        self.assertEqual(st, 200, d)
        for row in d["armbands"].values():                 # the connect reply has the field too
            self.assertIn("sim", row)
            self.assertIn(row["sim"], (True, False, None))
        t_end = time.monotonic() + 5
        while time.monotonic() < t_end:
            st, d = self.req("GET", "/api/hub/status")
            a = d.get("armbands") or {}
            if d["connected"] and {"arm-fab0", "arm-02"} <= set(a) \
                    and all(a[k]["sim"] is not None for k in ("arm-fab0", "arm-02")):
                break
            time.sleep(0.1)
        else:
            self.fail("both armbands with a sim flag never listed: %s" % d)
        self.assertEqual(st, 200)
        self.assertEqual(d["url"], self.hub.url)
        self.assertIs(d["armbands"]["arm-fab0"]["sim"], False)
        self.assertIs(d["armbands"]["arm-02"]["sim"], True)
        # additive: the existing row keys and the band block are unchanged
        for k in ("risk", "psi", "core", "hr", "state", "fall", "stale_s", "stale", "k_total",
                  "can_self_evade", "reasons", "band"):
            self.assertIn(k, d["armbands"]["arm-fab0"])
        self.assertNotIn("sim", d["armbands"]["arm-fab0"]["band"])
        self.hub_safety()

    def test_2_switch_payload_and_replay_marker(self):
        dev = "arm-fab0"
        self.ensure_connected()
        st, d = self.req("POST", "/api/hub/live_run", self.SWITCH_BODY)
        self.assertEqual(st, 200, d)
        try:
            self.assertEqual((d["drive"]["mode"], d["drive"]["dev"], d["drive"]["worker_index"]),
                             ("path", dev, 0))
            st, f = self.req("POST", "/api/hub/live_frames", {"since": 0, "meta": True})
            self.assertEqual(st, 200, f)
            self.assertIs(f["meta"]["live"], True)
            t_end = time.monotonic() + 8
            ls = None
            while time.monotonic() < t_end:
                st, ls = self.req("GET", "/api/hub/live_status")
                if ((ls.get("drive") or {}).get("speed") or 0) > 0:
                    break
                time.sleep(0.1)
            else:
                self.fail("the band never moved the worker: %s" % (ls and ls.get("drive")))
            self.assertEqual((ls["drive"]["mode"], ls["drive"]["dev"], ls["dev"]),
                             ("path", dev, dev))
            self.assertFalse(ls["done"])
        finally:
            code = self.req("POST", "/api/hub/live_cancel", {})[0]
        self.assertEqual(code, 200)
        t_end = time.monotonic() + 20
        while time.monotonic() < t_end:
            st, ls = self.req("GET", "/api/hub/live_status")
            if ls["done"]:
                break
            time.sleep(0.1)
        else:
            self.fail("live run did not end")
        self.assertTrue(ls["cancelled"])
        self.assertIsNone(ls["error"])
        st, res = self.req("GET", "/api/hub/live_result")
        self.assertEqual(st, 200, res)
        self.assertTrue(res["sandbox"]["live"])
        self.assertEqual(res["sandbox"]["live"]["drive"]["mode"], "path")
        self.assertTrue(res["sandbox"]["live"]["cancelled"])
        self.assertFalse(self.httpd.run_lock.locked())
        self.hub_safety()


# ---------------------------------------------------------------------- live hub (real hub.py)
AS_DIR = ROOT.parent / "armband-system"
HUB_PY = AS_DIR / "hub" / "hub.py"
FAKE_DEVICE = AS_DIR / "hub" / "tools" / "fake_device.py"


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def _tree_alive(pid: int) -> list:
    import subprocess
    ps = ("Get-CimInstance Win32_Process | Where-Object { $_.ProcessId -eq %d -or $_.ParentProcessId "
          "-eq %d } | ForEach-Object { $_.ProcessId }" % (pid, pid))
    try:
        out = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True,
                             text=True, timeout=30).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    return [int(x) for x in out.split() if x.strip().isdigit()]


@unittest.skipUnless(HUB_PY.is_file() and FAKE_DEVICE.is_file() and sys.platform == "win32",
                     "armband-system hub.py / fake_device.py missing (or not Windows)")
class RealHubTest(unittest.TestCase):
    """One integration test against the REAL hub (armband-system/hub/hub.py, run as a subprocess,
    never imported) with the Python fake devices, a temp db and a free port."""

    def test_real_hub_snapshot_and_live_run(self):
        import signal
        import subprocess
        import urllib.request
        tmp = Path(tempfile.mkdtemp(prefix="px3d_realhub_"))
        hub_port = _free_port()
        hub_url = f"http://127.0.0.1:{hub_port}"
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
        log = open(tmp / "hub.log", "w", encoding="utf-8", errors="replace")
        proc = subprocess.Popen(
            [sys.executable, str(HUB_PY), "--sim", "--sim-exe", str(FAKE_DEVICE), "--speed", "60",
             "--duration-min", "1440", "--db", str(tmp / "hub.db"), "--port", str(hub_port),
             "--bind", "127.0.0.1"], stdout=log, stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, cwd=str(tmp), env=env,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
        children = []
        httpd = S.make_server(0, layout_dir=tmp / "layouts", quiet=True, rec_dir=tmp / "rec")
        th = threading.Thread(target=httpd.serve_forever, daemon=True)
        th.start()
        self.port = httpd.server_address[1]
        try:
            def hub_get(path):
                with urllib.request.urlopen(hub_url + path, timeout=3) as r:
                    return json.loads(r.read().decode("utf-8"))
            t_end = time.monotonic() + 40
            while time.monotonic() < t_end:
                self.assertIsNone(proc.poll(), "hub exited")
                try:
                    stt = hub_get("/api/state")
                    if (stt.get("devices", {}).get("arm-02") or {}).get("telemetry"):
                        break
                except OSError:
                    pass
                time.sleep(0.3)
            else:
                self.fail("hub never listed arm-02")
            children = [p for p in _tree_alive(proc.pid) if p != proc.pid]
            cmds0 = stt.get("counts", {}).get("cmds", 0)
            st, d = self.req("POST", "/api/hub/connect", {"url": hub_url})
            self.assertEqual(st, 200, d)
            t_end = time.monotonic() + 10
            while time.monotonic() < t_end:
                st, d = self.req("GET", "/api/hub/status")
                if d["connected"] and "arm-02" in d["armbands"] and not d["armbands"]["arm-02"]["stale"]:
                    break
                time.sleep(0.2)
            a = d["armbands"]["arm-02"]
            self.assertIn(a["risk"], ("ok", "caution", "warning", "danger"))
            self.assertIsNotNone(a["k_total"])
            st, r = self.req("POST", "/api/run", {"base": "crossing", "worker": {
                "health": {"source": "hub_snapshot", "dev": "arm-02"}}})
            self.assertEqual(st, 200, r)
            self.assertIn("hub snapshot of arm-02", r["meta"]["workers"][0]["health_source"])
            st, d = self.req("POST", "/api/hub/live_run", {"settings": {"base": "crossing"},
                                                           "dev": "arm-02", "warn": True,
                                                           "realtime": 4})
            self.assertEqual(st, 200, d)
            t_end = time.monotonic() + 40
            while time.monotonic() < t_end:
                st, d = self.req("GET", "/api/hub/live_status")
                if d["done"]:
                    break
                time.sleep(0.25)
            self.assertTrue(d["done"], d)
            self.assertIsNone(d["error"])
            self.assertGreaterEqual(d["warnings"]["sent"], 1, d["warnings"])
            self.assertEqual(d["warnings"]["failed"], 0, d["warnings"])
            time.sleep(0.5)
            stt = hub_get("/api/state")
            self.assertGreaterEqual(stt["counts"]["cmds"] - cmds0, d["warnings"]["sent"])
            evs = hub_get("/api/events?dev=arm-02&limit=200")
            items = evs if isinstance(evs, list) else evs.get("events", evs.get("rows", []))
            vib = [e for e in items if "vibrate" in json.dumps(e)]
            self.assertTrue(vib, str(evs)[:400])
            self.assertEqual(self.req("GET", "/api/hub/live_result")[0], 200)
        finally:
            httpd.shutdown()
            httpd.server_close()
            th.join(5)
            try:
                proc.send_signal(signal.CTRL_BREAK_EVENT)
                proc.wait(5)
            except (subprocess.TimeoutExpired, OSError, ValueError):
                pass
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)], capture_output=True)
            for c in children:
                subprocess.run(["taskkill", "/T", "/F", "/PID", str(c)], capture_output=True)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                pass
            log.close()
            alive = _tree_alive(proc.pid) + [c for c in children if _tree_alive(c)]
            shutil.rmtree(tmp, ignore_errors=True)
        self.assertEqual(alive, [], "hub processes left running")

    req = ServerTest.req


if __name__ == "__main__":
    unittest.main(verbosity=2)
