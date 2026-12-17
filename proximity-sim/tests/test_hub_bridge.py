"""Tests for proxsim.hub_bridge with an in-process fake hub (stdlib unittest, no network beyond 127.0.0.1).

The fake hub (http.server on 127.0.0.1:0) serves /api/state, a scriptable /api/stream (split chunks, comments,
several events per write, disconnects) and captures POST /api/cmd (answers 200 / 404 / 502 / 400 / slow).
Nothing is written into the project: temp files go to the system temp dir and are deleted.
"""
import json
import os
import queue
import socket
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402

from proxsim import hub_bridge as hb  # noqa: E402
from proxsim.health import envelope  # noqa: E402
from proxsim.jos3_bridge import NO_DATA_STALE_S, Jos3JsonlHealth  # noqa: E402
from proxsim.params_health import H  # noqa: E402
from proxsim.sim import run  # noqa: E402
from proxsim.types import Decision  # noqa: E402

TS0 = 1797487200000

try:
    import paho.mqtt.client  # noqa: F401
    HAVE_PAHO = True
except ImportError:
    HAVE_PAHO = False


def tel(ts, dev="arm-02", seq=1, **kw):
    d = {"v": 1, "type": "telemetry", "dev": dev, "role": "armband", "seq": seq, "ts": ts, "tsync": True,
         "hr": 95.0, "hr_ok": True, "core": 37.3, "core_var": 0.03, "psi": 1.5, "act_lvl": "light",
         "risk": "ok", "state": "working", "_truth": {"core": 37.35}, "new_future_key": [1, 2]}
    d.update(kw)
    return d


def ev(ts, name, dev="arm-02", seq=2, **kw):
    d = {"v": 1, "type": "event", "dev": dev, "seq": seq, "ts": ts, "tsync": True, "ev": name}
    d.update(kw)
    return d


def sse(obj) -> bytes:
    return ("data: %s\n\n" % json.dumps(obj, separators=(",", ":"))).encode()


class FakeClock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


# ---------------------------------------------------------------------- fake hub
class FakeHub:
    def __init__(self, hello=b"retry: 2000\n: hello\n\n"):
        self.hello = hello
        self.state = {"now_ms": 0, "speed": 60, "devices": {}}
        self.cmds = []                    # (parsed body, raw bytes)
        self.cmd_code = 200
        self.cmd_delay = 0.0
        self.n_state = 0
        self.n_stream = 0
        self.stream_status = 200
        self.state_trickle = False            # /api/state sends 1 byte every 0.5 s (an overloaded hub)
        self._conns = []
        self._lock = threading.Lock()
        self.stopping = threading.Event()
        hub = self

        class H_(BaseHTTPRequestHandler):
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
                if self.path == "/api/state" and hub.state_trickle:
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", "100000")
                    self.end_headers()
                    try:
                        while not hub.stopping.is_set():
                            self.wfile.write(b" ")
                            self.wfile.flush()
                            time.sleep(0.5)
                    except OSError:
                        pass
                    return None
                if self.path == "/api/state":
                    with hub._lock:
                        hub.n_state += 1
                        st = json.loads(json.dumps(hub.state))
                    return self._json(200, st)
                if self.path == "/api/stream":
                    if hub.stream_status != 200:
                        return self._json(hub.stream_status, {"ok": False})
                    q = queue.Queue()
                    with hub._lock:
                        hub.n_stream += 1
                        hub._conns.append(q)
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    try:
                        if hub.hello:
                            self.wfile.write(hub.hello)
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
                        with hub._lock:
                            if q in hub._conns:
                                hub._conns.remove(q)
                    return None
                return self._json(404, {"ok": False})

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(n)
                try:
                    body = json.loads(raw)
                except ValueError:
                    body = None
                with hub._lock:
                    hub.cmds.append((body, raw))
                if hub.cmd_delay:
                    time.sleep(hub.cmd_delay)
                code = hub.cmd_code
                if code == 200:
                    self._json(200, {"ok": True, "sent": dict(body or {}, v=1, type="cmd")})
                    hub.push(sse({"type": "cmd", "dev": body.get("dev"), "origin": "manual", "sent": True,
                                  "cmd": {"v": 1, "type": "cmd", "cmd": body.get("cmd"),
                                          "pattern": body.get("pattern")}}))
                else:
                    self._json(code, {"ok": False, "error": "fake %d" % code})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H_)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self.url = "http://127.0.0.1:%d" % self.port
        self._t = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        self._t.start()

    def push(self, data: bytes):
        with self._lock:
            for q in self._conns:
                q.put(data)

    def drop(self):
        """Close every open stream (the hub went away / restarted)."""
        with self._lock:
            for q in self._conns:
                q.put(None)

    def n_conns(self):
        with self._lock:
            return len(self._conns)

    def wait(self, cond, timeout=5.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if cond():
                return True
            time.sleep(0.02)
        return cond()

    def close(self):
        self.stopping.set()
        self.drop()
        self.server.shutdown()
        self.server.server_close()


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def dec(vid, cmd, worker="arm-02", r=5.0, S_p=8.0):
    return Decision(t=0.0, vehicle_id=vid, cmd=cmd, worst_worker=worker, r=r, rdot=-1.0, S_p=S_p, ttc=3.0)


# ====================================================================== SSE parser
class TestSSEParser(unittest.TestCase):
    def test_basic_multi_and_comments(self):
        p = hb.SSEParser()
        out = p.feed(b"retry: 2000\n: hello\n\ndata: {\"a\":1}\n\ndata: x\ndata: y\n\n: ping\n\n")
        self.assertEqual(out, [("message", '{"a":1}'), ("message", "x\ny")])
        self.assertEqual(p.retry_ms, 2000)
        self.assertEqual(p.n_comments, 2)

    def test_split_every_byte_and_line_endings(self):
        stream = (b"\xef\xbb\xbfdata: one\r\n\r\nevent: other\r\ndata:two\r\rid: 7\ndata: th\xc3\xa9\n"
                  b"data:  sp\n\ndata\n\n")
        p = hb.SSEParser()
        out = []
        for i in range(len(stream)):
            out += p.feed(stream[i:i + 1])
        self.assertEqual(out, [("message", "one"), ("other", "two"), ("message", "thé\n sp"),
                               ("message", "")])
        self.assertEqual(p.last_id, "7")
        # the same bytes in one chunk give the same events
        self.assertEqual(hb.SSEParser().feed(stream), out)

    def test_partial_event_waits(self):
        p = hb.SSEParser()
        self.assertEqual(p.feed(b"data: {\"a\""), [])
        self.assertEqual(p.feed(b":1}\n"), [])
        self.assertEqual(p.feed(b"\n"), [("message", '{"a":1}')])
        self.assertEqual(p.feed(b"data: no end yet"), [])


# ====================================================================== HubFeed (SSE)
class TestHubFeedSSE(unittest.TestCase):
    def setUp(self):
        self.hub = FakeHub()
        self.got = []
        self.lock = threading.Lock()

    def tearDown(self):
        self.hub.close()

    def listener(self, msg, rx, origin):
        with self.lock:
            self.got.append((msg, rx, origin))

    def msgs(self, origin=None):
        with self.lock:
            return [m for m, _, o in self.got if origin is None or o == origin]

    def test_parse_seed_and_chunks(self):
        self.hub.state["devices"] = {"arm-02": {"role": "armband", "telemetry": tel(TS0), "status": None,
                                                "age_ms": 2000, "pace": 60, "online": True}}
        feed = hb.HubFeed(self.hub.url)
        feed.add_listener(self.listener)
        feed.start()
        try:
            self.assertTrue(feed.wait_connected(3))
            self.assertTrue(self.hub.wait(lambda: self.hub.n_conns() == 1))
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("seed")) == 1))
            a, b = sse(tel(TS0 + 2000, seq=2)), sse(tel(TS0 + 4000, seq=3))
            self.hub.push(a[:7])                        # split inside "data: "
            time.sleep(0.05)
            self.hub.push(a[7:-1])
            time.sleep(0.05)
            self.hub.push(a[-1:] + b": ping\n\n" + b + sse({"type": "cmd", "dev": "arm-02", "sent": True}))
            self.hub.push(b"data: not json\n\ndata: [1,2]\n\n")
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("sse")) == 3))
            seqs = [m.get("seq") for m in self.msgs("sse")]
            self.assertEqual(seqs, [2, 3, None])
            self.assertTrue(self.hub.wait(lambda: feed.stats()["n_bad"] == 2))
            st = feed.stats()
            self.assertEqual(st["n_msgs"], 3)
            self.assertEqual(st["n_seeded"], 1)
            self.assertTrue(st["connected"])
        finally:
            self.assertTrue(feed.stop())
        self.assertGreaterEqual(feed.stats()["n_comments"], 2)   # ': hello' and ': ping'

    def test_reconnect_reseed(self):
        feed = hb.HubFeed(self.hub.url, backoff0=0.1, backoff_max=0.4)
        feed.add_listener(self.listener)
        feed.start()
        try:
            self.assertTrue(self.hub.wait(lambda: self.hub.n_stream == 1 and self.hub.n_state == 1))
            self.hub.push(sse(tel(TS0)))
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("sse")) == 1))
            self.hub.state["devices"] = {"arm-02": {"role": "armband", "telemetry": tel(TS0 + 2000, seq=2),
                                                    "age_ms": 500, "pace": 1}}
            self.hub.drop()
            self.assertTrue(self.hub.wait(lambda: self.hub.n_stream == 2, 5))
            self.assertTrue(self.hub.wait(lambda: feed.stats()["n_reconnects"] == 1))
            self.assertTrue(self.hub.wait(lambda: self.hub.n_state == 2))
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("seed")) == 1))
            self.hub.push(sse(tel(TS0 + 4000, seq=3)))
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("sse")) == 2))
            self.assertEqual(feed.stats()["last_error"], "stream closed by the hub")
        finally:
            feed.stop()

    def test_http_error_backoff(self):
        self.hub.stream_status = 503
        feed = hb.HubFeed(self.hub.url, backoff0=0.1, backoff_max=0.2)
        feed.start()
        try:
            self.assertTrue(self.hub.wait(lambda: feed.stats()["last_error"] is not None, 3))
            self.assertIn("503", feed.stats()["last_error"])
            self.assertFalse(feed.stats()["connected"])
        finally:
            feed.stop()

    def test_stop_latency_while_blocked(self):
        feed = hb.HubFeed(self.hub.url)
        feed.start()
        self.assertTrue(feed.wait_connected(3))
        time.sleep(0.3)                                  # blocked in recv, no data
        t0 = time.perf_counter()
        ended = feed.stop()
        dt = time.perf_counter() - t0
        self.assertTrue(ended)
        self.assertLess(dt, 2.0)
        print("\n[test_hub_bridge] stop() while blocked on read: %.3f s" % dt)

    def test_stop_latency_during_backoff(self):
        feed = hb.HubFeed("http://127.0.0.1:%d" % free_port(), backoff0=5.0, backoff_max=5.0, http_timeout=0.5)
        feed.start()
        t_end = time.monotonic() + 5.0                 # Windows: a closed port times out instead of refusing
        while feed.stats()["n_connect_errors"] < 1 and time.monotonic() < t_end:
            time.sleep(0.05)
        self.assertGreaterEqual(feed.stats()["n_connect_errors"], 1)
        time.sleep(0.2)                                # now waiting in the 5 s backoff
        t0 = time.perf_counter()
        self.assertTrue(feed.stop())
        self.assertLess(time.perf_counter() - t0, 2.0)

    def test_stop_latency_while_connecting(self):
        feed = hb.HubFeed("http://10.255.255.1:9", http_timeout=10.0)   # unroutable: connect() hangs
        feed.start()
        time.sleep(0.3)
        t0 = time.perf_counter()
        self.assertTrue(feed.stop())
        self.assertLess(time.perf_counter() - t0, 2.0)

    def test_listener_error_does_not_stop_reader(self):
        feed = hb.HubFeed(self.hub.url, seed=False)

        def bad(msg, rx, origin):
            raise RuntimeError("boom")
        feed.add_listener(bad)
        feed.add_listener(self.listener)
        feed.start()
        try:
            self.assertTrue(self.hub.wait(lambda: self.hub.n_conns() == 1))
            self.hub.push(sse(tel(TS0)) + sse(tel(TS0 + 2000, seq=2)))
            self.assertTrue(self.hub.wait(lambda: len(self.msgs("sse")) == 2))
            self.assertEqual(feed.stats()["n_listener_errors"], 2)
        finally:
            feed.stop()


# ====================================================================== HubHealth
class TestHubHealth(unittest.TestCase):
    def setUp(self):
        self.clk = FakeClock()
        self.h = hb.HubHealth(clock=self.clk)

    def test_no_data(self):
        s = self.h.get(3.0, "arm-02")
        self.assertEqual(s.risk, "unknown")
        self.assertEqual(s.stale_s, NO_DATA_STALE_S)
        self.assertEqual(s.t, 3.0)

    def test_latest_and_wall_stale(self):
        self.h.on_message(tel(TS0, seq=1, psi=2.0), rx=1000.0)
        self.h.on_message(tel(TS0 + 2000, seq=2, psi=3.0, risk="caution"), rx=1000.5)
        self.clk.t = 1003.0
        s = self.h.get(12.5, "arm-02")
        self.assertEqual((s.risk, s.psi, s.t), ("caution", 3.0, 12.5))
        self.assertAlmostEqual(s.stale_s, 2.5)
        self.assertAlmostEqual(s.truth_core, 37.35)       # only truth_core, as in jos3_bridge
        self.clk.t = 1100.0                                 # nothing new (feed down): stale keeps growing
        s = self.h.get(13.0, "arm-02")
        self.assertAlmostEqual(s.stale_s, 99.5)
        self.assertGreater(s.stale_s, H["STALE_MAX_S"])
        self.assertGreater(envelope(s).k_total, envelope(self.h.get(0, "arm-02")).k_total - 1e-9)
        self.assertIn("stale", " ".join(envelope(s).reasons))

    def test_dev_map(self):
        h = hb.HubHealth(clock=self.clk, dev_map={"worker-A": "arm-07"})
        h.on_message(tel(TS0, dev="arm-07", risk="warning"), rx=1000.0)
        self.assertEqual(h.get(0, "worker-A").risk, "warning")
        self.assertEqual(h.get(0, "arm-07").risk, "warning")

    def test_fall_hold_wall_clock(self):
        self.h.on_message(tel(TS0), rx=1000.0)
        self.h.on_message(ev(TS0 + 500, "fall"), rx=1000.0)
        self.clk.t = 1000.0 + H["FALL_HOLD_S"] - 0.5
        self.assertTrue(self.h.get(0, "arm-02").fall)
        self.clk.t = 1000.0 + H["FALL_HOLD_S"] + 0.5
        self.assertFalse(self.h.get(0, "arm-02").fall)
        h2 = hb.HubHealth(clock=self.clk, fall_hold_s=5.0)
        h2.on_message(ev(TS0, "fall", dev="arm-03"), rx=self.clk.t)
        self.assertTrue(h2.get(0, "arm-03").fall)          # a fall before any telemetry still counts
        self.assertFalse(envelope(h2.get(0, "arm-03")).can_self_evade)

    def test_removed(self):
        self.h.on_message(tel(TS0, seq=1), rx=1000.0)
        self.h.on_message(ev(TS0 + 1000, "removed", seq=2), rx=1000.1)
        s = self.h.get(0, "arm-02")
        self.assertEqual(s.state, "removed")
        self.assertFalse(envelope(s).tag_on_body)
        self.h.on_message(tel(TS0 + 2000, seq=3, state="removed", hr=None, hr_ok=False), rx=1000.2)
        self.assertEqual(self.h.get(0, "arm-02").state, "removed")
        self.h.on_message(ev(TS0 + 3000, "worn", seq=4), rx=1000.3)
        self.h.on_message(tel(TS0 + 4000, seq=5, state="worn"), rx=1000.4)
        self.assertEqual(self.h.get(0, "arm-02").state, "worn")
        self.h.on_message(tel(TS0 + 6000, seq=6, state="working"), rx=1000.5)
        self.assertEqual(self.h.get(0, "arm-02").state, "working")

    def test_carry_rules(self):
        self.h.on_message(tel(TS0, seq=1, psi=7.5, core=38.9, risk="danger", hr=150.0), rx=1000.0)
        self.h.on_message(tel(TS0 + 20000, seq=2, psi=None, core=None, core_var=None, risk=None,
                              hr=None, hr_ok=False), rx=1000.4)
        s = self.h.get(0, "arm-02")
        self.assertEqual((s.risk, s.psi, s.core, s.hr, s.hr_ok), ("danger", 7.5, 38.9, 150.0, True))
        self.h.on_message(tel(TS0 + 40000, seq=3, risk="unknown", psi=None, core=None, core_var=None, hr=None,
                              hr_ok=False), rx=1000.8)
        self.assertEqual(self.h.get(0, "arm-02").risk, "danger")
        # older than STALE_MAX_S (armband clock): not carried any more
        self.h.on_message(tel(TS0 + 1000 * (H["STALE_MAX_S"] + 5), seq=4, risk=None, psi=None, core=None,
                              core_var=None, hr=None, hr_ok=False), rx=1001.2)
        s = self.h.get(0, "arm-02")
        self.assertEqual((s.risk, s.psi, s.core), ("unknown", None, None))
        # a caution before a gap is NOT carried (only levels worse than S_UNKNOWN), as in jos3_bridge
        h = hb.HubHealth(clock=self.clk)
        h.on_message(tel(TS0, seq=1, risk="caution"), rx=1000.0)
        h.on_message(tel(TS0 + 2000, seq=2, risk=None), rx=1000.0)
        self.assertEqual(h.get(0, "arm-02").risk, "unknown")

    def test_same_as_offline_bridge(self):
        rows = [tel(TS0 + 2000 * i, seq=i + 1, psi=(None if i % 3 == 2 else 1.0 + i),
                    risk=("danger" if i == 4 else ("unknown" if i == 5 else "warning"))) for i in range(8)]
        off = Jos3JsonlHealth([json.dumps(r) for r in rows])
        for r in rows:
            self.h.on_message(r, rx=self.clk.t)
        a = self.h.get(0, "arm-02")
        b = off.get(off.sim_time(rows[-1]["ts"]), "arm-02")
        for f in ("risk", "psi", "core", "core_var", "hr", "hr_ok", "act_lvl", "state", "truth_core"):
            self.assertEqual(getattr(a, f), getattr(b, f), f)

    def test_not_health(self):
        self.h.on_message({"v": 1, "type": "telemetry", "dev": "robot-01", "role": "robot", "ts": TS0,
                           "risk": "danger", "mode": "cooling"}, rx=1000.0)
        self.h.on_message({"v": 1, "type": "status", "dev": "arm-02", "role": "armband", "online": True},
                          rx=1000.0)
        self.h.on_message({"type": "cmd", "dev": "arm-02", "cmd": {"cmd": "vibrate"}, "sent": True}, rx=1000.0)
        self.h.on_message({"v": 1, "type": "event", "dev": "hub", "ev": "fall", "ts": TS0}, rx=1000.0)
        self.h.on_message({"v": 1, "type": "event", "dev": "robot-01", "ev": "fall", "ts": TS0}, rx=1000.0)
        self.assertEqual(self.h.devs, [])
        self.assertEqual(self.h.get(0, "robot-01").stale_s, NO_DATA_STALE_S)
        self.assertFalse(self.h.get(0, "robot-01").fall)
        self.assertEqual(self.h.get(0, "arm-02").risk, "unknown")
        # telemetry without a role counts once the status said 'armband'
        m = tel(TS0)
        m["role"] = None
        self.h.on_message(m, rx=1000.0)
        self.assertEqual(self.h.devs, ["arm-02"])
        m2 = tel(TS0, dev="x-9")
        m2["role"] = None
        self.h.on_message(m2, rx=1000.0)                   # unknown role: not health
        self.assertNotIn("x-9", self.h.devs)

    def test_truth_never_decides(self):
        m = tel(TS0, risk="ok", psi=1.0, core=37.2)
        m["_truth"] = {"core": 41.0, "risk": "danger", "psi": 10}
        self.h.on_message(m, rx=self.clk.t)
        s = self.h.get(0, "arm-02")
        self.assertEqual((s.risk, s.psi, s.core, s.truth_core), ("ok", 1.0, 37.2, 41.0))

    def test_seed_duplicate_keeps_older_rx(self):
        row = tel(TS0, seq=9)
        self.h.on_message(row, rx=990.0, origin="seed")
        self.h.on_message(dict(row, _t=TS0, _rx=1), rx=999.0, origin="sse")
        self.clk.t = 1000.0
        self.assertAlmostEqual(self.h.get(0, "arm-02").stale_s, 10.0)
        self.assertEqual(self.h.stats()["n_duplicates"], 1)

    def test_seed_age_is_honest(self):
        hub = FakeHub()
        try:
            hub.state["devices"] = {"arm-02": {"role": "armband", "telemetry": tel(TS0), "age_ms": 30000,
                                               "last_t": TS0, "pace": 60, "online": True},
                                    "robot-01": {"role": "robot", "telemetry": {"v": 1, "type": "telemetry",
                                                                                "dev": "robot-01", "ts": TS0},
                                                 "age_ms": 0, "pace": 60}}
            feed = hb.HubFeed(hub.url)
            h = hb.HubHealth(feed)
            feed.start()
            try:
                self.assertTrue(hub.wait(lambda: h.devs == ["arm-02"]))
                s = h.get(0, "arm-02")
                # age_ms is device ms (real ms x pace 60): the larger reading (30 s) is used, not 0.5 s;
                # then it grows by wall time x pace 60 (device clock)
                self.assertGreaterEqual(s.stale_s, 30.0)
                self.assertLess(s.stale_s, 45.0)
                self.assertEqual(h.stats()["roles"].get("robot-01"), "robot")
            finally:
                feed.stop()
        finally:
            hub.close()

    def test_thread_safety(self):
        h = hb.HubHealth()
        stop = threading.Event()
        errs = []

        def writer():
            i = 0
            while not stop.is_set():
                i += 1
                h.on_message(tel(TS0 + 2000 * i, seq=i, psi=float(i % 10)))
                if i % 7 == 0:
                    h.on_message(ev(TS0 + 2000 * i, "fall", seq=i))

        def reader():
            try:
                while not stop.is_set():
                    h.get(1.0, "arm-02")
            except Exception as e:  # noqa: BLE001
                errs.append(e)
        ts = [threading.Thread(target=writer)] + [threading.Thread(target=reader) for _ in range(3)]
        for t in ts:
            t.start()
        time.sleep(0.4)
        stop.set()
        for t in ts:
            t.join()
        self.assertEqual(errs, [])
        self.assertLessEqual(h._store.n_telemetry("arm-02"), 2 * H["STALE_MAX_S"] / 2 + 2)   # pruned


# ====================================================================== HubRecorder
class TestRecorder(unittest.TestCase):
    def test_round_trip(self):
        fd, path = tempfile.mkstemp(prefix="proxsim_rec_", suffix=".jsonl")
        os.close(fd)
        try:
            rec = hb.HubRecorder(path)
            live = hb.HubHealth()
            msgs = [tel(TS0 + 2000 * i, seq=i + 1, psi=1.0 + 0.5 * i, risk=("warning" if i > 3 else "ok"))
                    for i in range(8)]
            msgs.insert(3, ev(TS0 + 5000, "fall", seq=99))
            msgs.append({"v": 1, "type": "status", "dev": "arm-02", "role": "armband", "online": True})
            msgs.append({"v": 1, "type": "telemetry", "dev": "robot-01", "role": "robot", "seq": 1, "ts": TS0})
            for m in msgs:
                rec.on_message(dict(m, _t=m.get("ts"), _rx=123), 0.0, "sse")
                live.on_message(dict(m, _t=m.get("ts")), 0.0, "sse")
            rec.on_message(msgs[-3], 0.0, "seed")                       # seeded copy: skipped
            rec.on_message({"type": "cmd", "dev": "arm-02", "sent": True}, 0.0, "sse")   # not a device msg
            rec.close()
            self.assertEqual(rec.stats()["n_written"], len(msgs))
            self.assertEqual(rec.stats()["n_skipped"], 1)
            off = Jos3JsonlHealth(path)
            self.assertEqual(off.devs, ["arm-02"])
            self.assertEqual(off.n_telemetry("arm-02"), 8)
            self.assertEqual(off.events("arm-02", "fall"), [(5.0, "fall")])
            a = off.get(off.duration_s(), "arm-02")
            b = live.get(0, "arm-02")
            for f in ("risk", "psi", "core", "hr", "state", "truth_core"):
                self.assertEqual(getattr(a, f), getattr(b, f), f)
            self.assertTrue(off.get(5.0 + 10.0, "arm-02").fall)
        finally:
            os.remove(path)


# ====================================================================== HubWarner
class TestWarnerLogic(unittest.TestCase):
    """Rise / resend / min_gap / drop / coalescing with dry_run and a fake clock (no I/O)."""

    def setUp(self):
        self.clk = FakeClock(0.0)
        self.w = hb.HubWarner(dry_run=True, clock=self.clk, resend_s=4.0, min_gap_s=1.0)

    def tearDown(self):
        self.w.close()

    def sent(self, n, timeout=2.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.w.stats()["n_dry"] >= n:
                break
            time.sleep(0.01)
        time.sleep(0.05)
        return [(h["dev"], h["pattern"]) for h in self.w.history]

    def test_rise_resend_drop(self):
        w = self.w
        w.update({"t1": dec("t1", "SLOW")}, 0.0)
        self.assertEqual(self.sent(1), [("arm-02", "warning")])
        self.clk.t = 2.0
        w.update({"t1": dec("t1", "SLOW")})                 # steady, < resend_s: nothing
        self.clk.t = 2.5
        w.update({"t1": dec("t1", "STOP")})                 # rise: at once
        self.assertEqual(self.sent(2)[-1], ("arm-02", "danger"))
        self.clk.t = 5.0
        w.update({"t1": dec("t1", "STOP")})                 # 2.5 s after the last request: nothing
        self.assertEqual(w.stats()["n_requests"], 2)
        self.clk.t = 6.6
        w.update({"t1": dec("t1", "STOP")})                 # resend after 4 s
        self.assertEqual(self.sent(3)[-1], ("arm-02", "danger"))
        self.clk.t = 7.0
        w.update({"t1": dec("t1", "GO")})                   # drop: nothing
        self.clk.t = 20.0
        w.update({"t1": dec("t1", "GO")})
        w.update({})
        time.sleep(0.1)
        self.assertEqual(w.stats()["n_requests"], 3)
        self.assertEqual(w.stats()["n_dry"], 3)

    def test_level_is_max_over_vehicles_and_no_worker(self):
        w = self.w
        w.update({"t1": dec("t1", "SLOW"), "t2": dec("t2", "STOP"), "t3": dec("t3", "STOP", worker=None),
                  "t4": dec("t4", "GO")})
        self.assertEqual(self.sent(1), [("arm-02", "danger")])
        st = w.stats()
        self.assertEqual((st["n_alert_decisions"], st["n_no_worker"], st["n_requests"]), (3, 1, 1))

    def test_min_gap_and_coalescing(self):
        w = self.w
        w.update({"t1": dec("t1", "SLOW")})
        self.assertEqual(self.sent(1), [("arm-02", "warning")])
        self.clk.t = 0.2
        w.update({"t1": dec("t1", "STOP")})                 # rise inside min_gap: pending
        self.clk.t = 0.3
        w.update({"t1": dec("t1", "SLOW")})                 # drop: no new request
        self.clk.t = 0.4
        w.update({"t1": dec("t1", "STOP")})                 # rise again: replaces the pending one
        time.sleep(0.15)
        self.assertEqual(w.stats()["n_dry"], 1)             # still held by min_gap
        self.assertEqual(w.stats()["n_coalesced"], 1)
        self.clk.t = 1.01
        self.assertEqual(self.sent(2), [("arm-02", "warning"), ("arm-02", "danger")])
        self.assertEqual(w.stats()["n_dry"], 2)

    def test_per_device_and_dev_map(self):
        w = hb.HubWarner(dry_run=True, clock=self.clk, dev_map={"w1": "arm-07"})
        try:
            w.update({"t1": dec("t1", "STOP", worker="w1"), "t2": dec("t2", "SLOW", worker="arm-03")})
            t_end = time.monotonic() + 2
            while w.stats()["n_dry"] < 2 and time.monotonic() < t_end:
                time.sleep(0.01)
            self.assertEqual(sorted((h["dev"], h["pattern"]) for h in w.history),
                             [("arm-03", "warning"), ("arm-07", "danger")])
        finally:
            w.close()

    def test_pattern_map_validation(self):
        with self.assertRaises(ValueError):
            hb.HubWarner(dry_run=True, pattern_map={"STOP": "proximity"}, autostart=False)
        with self.assertRaises(ValueError):
            hb.HubWarner(dry_run=True, pattern_map={"GO": "test"}, autostart=False)
        w = hb.HubWarner(dry_run=True, clock=self.clk, pattern_map={"SLOW": "caution"})
        try:
            w.update({"t1": dec("t1", "SLOW")})
            t_end = time.monotonic() + 2
            while w.stats()["n_dry"] < 1 and time.monotonic() < t_end:
                time.sleep(0.01)
            self.assertEqual(w.history[-1]["pattern"], "caution")
        finally:
            w.close()
        self.assertIsNone(hb.check_vibrate("arm-02", "danger"))
        self.assertIsNotNone(hb.check_vibrate("x" * 24, "danger"))
        self.assertIsNotNone(hb.check_vibrate("arm-02", "loud"))
        self.assertIsNotNone(hb.check_vibrate("", "test"))

    def test_invalid_dev_counted_not_sent(self):
        w = hb.HubWarner(dry_run=True, clock=self.clk)
        try:
            w.update({"t1": dec("t1", "STOP", worker="w" * 30)})
            t_end = time.monotonic() + 2
            while w.stats()["n_invalid"] < 1 and time.monotonic() < t_end:
                time.sleep(0.01)
            st = w.stats()
            self.assertEqual((st["n_invalid"], st["n_dry"], st["n_failed"]), (1, 0, 1))
        finally:
            w.close()


class TestWarnerHTTP(unittest.TestCase):
    def setUp(self):
        self.hub = FakeHub()

    def tearDown(self):
        self.hub.close()

    def wait_stats(self, w, key, n, timeout=4.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if w.stats()[key] >= n:
                return True
            time.sleep(0.02)
        return False

    def test_post_and_privacy_keys(self):
        w = hb.HubWarner(self.hub.url)
        try:
            w.update({"t1": dec("t1", "STOP", r=3.2, S_p=9.7)}, 12.3)
            self.assertTrue(self.wait_stats(w, "n_sent", 1))
        finally:
            w.close()
        body, raw = self.hub.cmds[0]
        self.assertEqual(set(body), {"dev", "cmd", "pattern"})
        self.assertEqual(body, {"dev": "arm-02", "cmd": "vibrate", "pattern": "danger"})
        for word in (b"3.2", b"9.7", b"12.3", b"S_p", b"x", b"y", b"pos", b"range"):
            self.assertNotIn(word, raw.replace(b"vibrate", b"").replace(b"danger", b"").replace(b"dev", b""))
        self.assertEqual(w.stats()["codes"], {"200": 1})

    def test_error_codes_counted(self):
        for code in (404, 502, 400):
            self.hub.cmd_code = code
            w = hb.HubWarner(self.hub.url)
            try:
                w.update({"t1": dec("t1", "STOP")})
                self.assertTrue(self.wait_stats(w, "n_failed", 1), code)
                st = w.stats()
                self.assertEqual(st["n_sent"], 0)
                self.assertEqual(st["codes"], {str(code): 1})
                self.assertEqual(st["errors"][-1]["status"], code)
            finally:
                w.close()

    def test_redirect_refused(self):
        """A hub answering POST /api/cmd with 302 must not send the bridge elsewhere nor count as sent."""
        hits = []

        class Sink(BaseHTTPRequestHandler):
            def do_GET(self):
                hits.append(self.path)
                self.send_response(200)
                self.end_headers()
            do_POST = do_GET

            def log_message(self, *a):
                pass

        class Redir(BaseHTTPRequestHandler):
            def do_POST(self):
                self.rfile.read(int(self.headers.get("Content-Length") or 0))
                self.send_response(302)
                self.send_header("Location", "http://127.0.0.1:%d/elsewhere?x=1" % sink.server_port)
                self.send_header("Content-Length", "0")
                self.end_headers()

            def log_message(self, *a):
                pass

        sink = ThreadingHTTPServer(("127.0.0.1", 0), Sink)
        redir = ThreadingHTTPServer(("127.0.0.1", 0), Redir)
        for s in (sink, redir):
            threading.Thread(target=s.serve_forever, daemon=True).start()
        w = hb.HubWarner("http://127.0.0.1:%d" % redir.server_port)
        try:
            w.update({"t1": dec("t1", "STOP")})
            self.assertTrue(self.wait_stats(w, "n_failed", 1))
            st = w.stats()
            self.assertEqual(st["n_sent"], 0)
            self.assertEqual(st["codes"], {"302": 1})
            time.sleep(0.2)
            self.assertEqual(hits, [])
        finally:
            w.close()
            for s in (sink, redir):
                s.shutdown()
                s.server_close()

    def test_connection_refused(self):
        w = hb.HubWarner("http://127.0.0.1:%d" % free_port())
        try:
            w.update({"t1": dec("t1", "SLOW")})
            self.assertTrue(self.wait_stats(w, "n_failed", 1))
            # Linux: refused at once; Windows retries the SYN to a closed local port (~2 s) -> timeout
            self.assertRegex(str(w.stats()["errors"][-1]["status"]).lower(), "refused|timeout")
        finally:
            w.close()

    def test_timeout_never_blocks_the_loop(self):
        self.hub.cmd_delay = 2.5
        w = hb.HubWarner(self.hub.url, timeout=0.5, min_gap_s=0.0, resend_s=0.0)
        try:
            t0 = time.perf_counter()
            for i in range(300):
                w.update({"t1": dec("t1", "STOP" if i % 2 else "SLOW"),
                          "t2": dec("t2", "SLOW", worker="arm-03")}, i * 0.05)
            dt = time.perf_counter() - t0
            self.assertLess(dt, 0.25)                       # 300 ticks, no I/O in the loop
            self.assertTrue(self.wait_stats(w, "n_failed", 1, 3.0))
            st = w.stats()
            self.assertIn("timeout", st["codes"])
            self.assertGreater(st["n_coalesced"], 100)      # latest level wins per device
            print("\n[test_hub_bridge] 300 warner updates with a hanging hub: %.1f ms, max update %.3f ms"
                  % (dt * 1000, st["max_update_ms"]))
        finally:
            self.assertTrue(w.close(drain=False, timeout=2.0))

    def test_resend_real_time_and_relay_feedback(self):
        feed = hb.HubFeed(self.hub.url, seed=False)
        w = hb.HubWarner(self.hub.url, resend_s=0.25, min_gap_s=0.1)
        feed.add_listener(w.on_feed)
        feed.start()
        try:
            self.assertTrue(feed.wait_connected(3))
            self.assertTrue(self.hub.wait(lambda: self.hub.n_conns() == 1))
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                w.update({"t1": dec("t1", "STOP")})
                time.sleep(0.02)
            self.assertTrue(self.wait_stats(w, "n_relayed", 3))
            self.hub.push(sse(ev(TS0, "vibrate", detail="danger")))
            self.assertTrue(self.wait_stats(w, "n_acked", 1))
            n = w.stats()["n_sent"]
            self.assertGreaterEqual(n, 4)                   # t=0, then every 0.25 s
            self.assertLessEqual(n, 6)
        finally:
            w.close()
            feed.stop()


# ====================================================================== MQTT (fake client)
class FakeMsg:
    def __init__(self, topic, payload):
        self.topic, self.payload = topic, payload


class FakeRC:
    is_failure = False


class FakeMqttClient:
    def __init__(self):
        self.subs, self.pubs, self.calls = [], [], []
        self.on_connect = self.on_disconnect = self.on_message = None

    def reconnect_delay_set(self, a, b):
        self.calls.append(("delay", a, b))

    def connect_async(self, host, port, keepalive=60):
        self.calls.append(("connect", host, port))

    def loop_start(self):
        self.calls.append(("loop_start",))
        self.on_connect(self, None, {}, FakeRC(), None)

    def loop_stop(self):
        self.calls.append(("loop_stop",))

    def disconnect(self):
        self.calls.append(("disconnect",))

    def subscribe(self, topics):
        self.subs.extend(topics)

    def publish(self, topic, payload, qos=0):
        self.pubs.append((topic, payload, qos))

        class R:
            rc = 0
        return R()


class TestMqtt(unittest.TestCase):
    def test_fake_client_feed_health_warner(self):
        client = FakeMqttClient()
        feed = hb.HubFeed("http://127.0.0.1:1", transport="mqtt", mqtt="broker.local:18830",
                          mqtt_client_factory=lambda: client)
        h = hb.HubHealth(feed)
        got = []
        feed.add_listener(lambda m, rx, o: got.append((m, o)))
        feed.start()
        try:
            self.assertIn(("connect", "broker.local", 18830), client.calls)
            self.assertEqual(sorted(t for t, _ in client.subs),
                             ["safedor/v1/+/event", "safedor/v1/+/status", "safedor/v1/+/telemetry"])
            self.assertTrue(feed.stats()["connected"])
            m = tel(TS0, risk="warning")
            del m["dev"], m["type"]                          # dev / type from the topic
            client.on_message(client, None, FakeMsg("safedor/v1/arm-05/telemetry", json.dumps(m).encode()))
            client.on_message(client, None, FakeMsg("safedor/v1/arm-05/event",
                                                    json.dumps(ev(TS0, "fall", dev="arm-05")).encode()))
            client.on_message(client, None, FakeMsg("safedor/v1/arm-05/telemetry", b"not json"))
            client.on_message(client, None, FakeMsg("safedor/v1/site/env", b'{"v":1,"type":"env"}'))
            s = h.get(0, "arm-05")
            self.assertEqual((s.risk, s.fall), ("warning", True))
            self.assertEqual(got[0][0]["dev"], "arm-05")
            self.assertEqual(got[0][1], "mqtt")
            self.assertEqual(feed.stats()["n_bad"], 2)
            w = hb.HubWarner(transport="mqtt", publish=feed.publish)
            try:
                w.update({"t1": dec("t1", "STOP", worker="arm-05")})
                t_end = time.monotonic() + 2
                while w.stats()["n_sent"] < 1 and time.monotonic() < t_end:
                    time.sleep(0.01)
            finally:
                w.close()
            topic, payload, qos = client.pubs[0]
            self.assertEqual((topic, qos), ("safedor/v1/arm-05/cmd", 1))
            self.assertEqual(set(json.loads(payload)), {"v", "type", "cmd", "pattern"})
            self.assertEqual(json.loads(payload), {"v": 1, "type": "cmd", "cmd": "vibrate", "pattern": "danger"})
            # reconnect counted
            client.on_disconnect(client, None, {}, "lost", None)
            self.assertFalse(feed.stats()["connected"])
            client.on_connect(client, None, {}, FakeRC(), None)
            self.assertEqual(feed.stats()["n_reconnects"], 1)
        finally:
            feed.stop()
        self.assertIn(("loop_stop",), client.calls)

    @unittest.skipIf(HAVE_PAHO, "paho-mqtt is installed")
    def test_missing_paho_message(self):
        feed = hb.HubFeed(transport="mqtt", mqtt="127.0.0.1:1883")
        with self.assertRaises(RuntimeError) as cm:
            feed.start()
        self.assertIn("pip install paho-mqtt>=2", str(cm.exception))
        with self.assertRaises(ValueError):
            hb.HubWarner(transport="mqtt")                  # needs a publish function

    @unittest.skipUnless(HAVE_PAHO and os.environ.get("PROXSIM_MQTT_BROKER"),
                         "needs paho-mqtt and env PROXSIM_MQTT_BROKER=host:port")
    def test_real_mqtt_broker(self):
        broker = os.environ["PROXSIM_MQTT_BROKER"]
        feed = hb.HubFeed(transport="mqtt", mqtt=broker)
        h = hb.HubHealth(feed)
        feed.start()
        try:
            self.assertTrue(feed.wait_connected(5))
            feed.publish("safedor/v1/arm-91/telemetry", json.dumps(tel(TS0, dev="arm-91")), 0)
            t_end = time.monotonic() + 5
            while "arm-91" not in h.devs and time.monotonic() < t_end:
                time.sleep(0.05)
            self.assertIn("arm-91", h.devs)
        finally:
            feed.stop()


# ====================================================================== sim.run hooks
class TestSimHooks(unittest.TestCase):
    ARRAYS = ("t", "wxy", "wfallen", "vpose", "vv", "vs", "vload", "vswing", "cmd", "act", "S_p", "r_dec", "ttc",
              "hb_ok", "worst", "r_est", "r_true", "var_r", "clear", "k_total", "v_h", "extra_margin", "evade",
              "risk", "n_ok", "n_lost", "n_nlos", "map_rmse_w", "map_rmse_v", "reason_idx")

    @classmethod
    def setUpClass(cls):
        cls.base = run("crossing", seed=3, lean=True)

    def assertSameArrays(self, a, b, n=None):
        for k in self.ARRAYS:
            x, y = getattr(a, k), getattr(b, k)
            if n is not None:
                y = y[:n]
            self.assertEqual(x.shape, y.shape, k)
            self.assertTrue(np.array_equal(x, y, equal_nan=x.dtype.kind == "f"), k)

    def test_identical_with_hooks_none_and_noop(self):
        a = run("crossing", seed=3, lean=True, on_tick=None, realtime=None, stop_event=None)
        self.assertSameArrays(a, self.base)
        self.assertEqual(a.reason_table, self.base.reason_table)
        calls = []
        b = run("crossing", seed=3, lean=True, on_tick=lambda t, d, h: calls.append(t),
                stop_event=threading.Event())
        self.assertSameArrays(b, self.base)
        self.assertEqual(len(calls), len(self.base.t))
        self.assertNotIn("stopped_early", b.extra)
        self.assertEqual(a.metrics().to_dict(), self.base.metrics().to_dict())

    def test_on_tick_gets_decisions_and_health(self):
        seen = []

        def cb(t, decs, hs):
            seen.append((t, decs, hs))
        log = run("crossing", seed=3, lean=True, on_tick=cb)
        self.assertEqual(len(seen), len(log.t))
        t, decs, hs = seen[100]
        self.assertAlmostEqual(t, float(log.t[100]))
        self.assertEqual(list(decs), log.vehicle_ids)
        self.assertIsInstance(decs[log.vehicle_ids[0]], Decision)
        self.assertEqual(list(hs), log.worker_ids)
        cmds = [d.cmd for _, ds, _ in seen for d in ds.values()]
        self.assertIn("STOP", cmds)
        code = {"GO": 0, "SLOW": 1, "STOP": 2}
        self.assertEqual([code[d[log.vehicle_ids[0]].cmd] for _, d, _ in seen], log.cmd[:, 0].tolist())
        seen.clear()
        run("crossing", seed=3, lean=True, safety=False, duration=1.0, on_tick=cb)
        self.assertTrue(seen and all(d == {} for _, d, _ in seen))

    def test_realtime_pacing(self):
        t0 = time.perf_counter()
        log = run("crossing", seed=3, lean=True, duration=2.0, realtime=4.0)
        dt = time.perf_counter() - t0
        self.assertEqual(len(log.t), 40)
        self.assertGreater(dt, 0.45)                         # 2 sim-s at 4x = 0.5 s wall
        self.assertLess(dt, 1.5)
        print("\n[test_hub_bridge] realtime 4x: 2.0 sim-s in %.3f wall-s" % dt)

    def test_stop_event_truncates(self):
        stop = threading.Event()

        def cb(t, decs, hs):
            if t >= 14.0:
                stop.set()
        log = run("crossing", seed=3, lean=True, on_tick=cb, stop_event=stop)
        n = len(log.t)
        self.assertEqual(n, int(round(14.0 / 0.05)))
        self.assertTrue(log.extra["stopped_early"])
        self.assertEqual(log.extra["ticks_done"], n)
        self.assertSameArrays(log, self.base, n=n)
        m = log.metrics()
        self.assertFalse(m.collision)
        self.assertEqual(m.first_stop_t, self.base.metrics().first_stop_t)
        self.assertTrue(log.events())
        stop0 = threading.Event()
        stop0.set()
        empty = run("crossing", seed=3, lean=True, stop_event=stop0)
        self.assertEqual(len(empty.t), 0)
        self.assertEqual(empty.metrics().stop_count, 0)


# ====================================================================== run_live with the fake hub
class TestRunLiveFakeHub(unittest.TestCase):
    def test_run_live(self):
        hub = FakeHub()
        stop = threading.Event()

        def pusher():
            i = 0
            while not stop.is_set():
                i += 1
                hub.push(sse(dict(tel(TS0 + 2000 * i, seq=i, risk="warning", psi=5.0), _t=TS0 + 2000 * i, _rx=0)))
                time.sleep(0.03)
        th = threading.Thread(target=pusher, daemon=True)
        th.start()
        fd, rec = tempfile.mkstemp(prefix="proxsim_live_", suffix=".jsonl")
        os.close(fd)
        try:
            log, st = hb.run_live("crossing", hub=hub.url, realtime=8.0, duration=20.0, record=rec, seed=3,
                                  lean=True, linger_s=1.0)
            self.assertEqual(len(log.t), 400)
            self.assertTrue(st["feed_thread_ended"])
            h = st["live"]["health"]["arm-02"]
            self.assertGreater(h["fresh"], 0.9 * h["n"])
            self.assertEqual(h["risks"].get("warning", 0) > 0, True)
            self.assertLess(h["max_stale_s"], 5.0)
            w = st["warner"]
            self.assertGreaterEqual(w["n_sent"], 1)
            self.assertEqual(w["n_failed"], 0)
            self.assertGreaterEqual(w["n_relayed"], 1)
            self.assertIsNotNone(st["live"]["first_stop_t"])
            self.assertIsNotNone(st["live"]["min_margin_m"])
            for body, _ in hub.cmds:
                self.assertEqual(set(body), {"dev", "cmd", "pattern"})
                self.assertIn(body["pattern"], ("warning", "danger"))
            self.assertGreater(Jos3JsonlHealth(rec).n_telemetry("arm-02"), 10)
            # k for the live (warning) health is above the healthy baseline
            self.assertGreater(float(np.nanmax(log.k_total)), 1.05)
            print("\n[test_hub_bridge] run_live fake hub: %d cmds, first STOP %.2f s, min margin %.2f m"
                  % (len(hub.cmds), st["live"]["first_stop_t"], st["live"]["min_margin_m"]))
        finally:
            stop.set()
            th.join(2)
            hub.close()
            os.remove(rec)

    def test_run_live_no_hub_fails_safe(self):
        stop = threading.Event()
        log, st = hb.run_live("crossing", hub="http://127.0.0.1:%d" % free_port(), realtime=None, duration=3.0,
                              wait_s=0.3, linger_s=0.0, seed=3, lean=True, dry_run=True, stop_event=stop)
        self.assertEqual(len(log.t), 60)
        h = st["live"]["health"]["arm-02"]
        self.assertEqual(h["fresh"], 0)                     # no data: unknown -> conservative envelope
        self.assertEqual(h["risks"], {"unknown": h["n"]})
        self.assertFalse(st["feed"]["connected"])
        self.assertEqual(st["feed"]["n_msgs"], 0)
        self.assertTrue(st["feed_thread_ended"])


# ====================================================================== review fixes (regressions)
class TestHealthClockAndFreshness(unittest.TestCase):
    """Device clock resets, honest seed age, link down / offline -> 'unknown' floor."""

    def setUp(self):
        self.clk = FakeClock()
        self.h = hb.HubHealth(clock=self.clk)

    def test_hub_restart_clock_goes_back(self):
        old = TS0 + 30 * 3600 * 1000
        for i in range(10):
            self.h.on_message(tel(old + 2000 * i, seq=100 + i, risk="ok", psi=1.0), rx=1000.0 + 0.03 * i)
        # hub restarted: --sim devices start again at the same --start time (ts and seq go back)
        for i in range(5):
            self.h.on_message(tel(TS0 + 2000 * i, seq=1 + i, risk="danger", psi=8.5, core=39.2),
                              rx=1001.0 + 0.03 * i)
        self.h.on_message(ev(TS0 + 11000, "removed", seq=7), rx=1001.2)
        self.clk.t = 1001.3
        s = self.h.get(0, "arm-02")
        self.assertEqual((s.risk, s.psi, s.core, s.state), ("danger", 8.5, 39.2, "removed"))
        self.assertFalse(envelope(s).tag_on_body)
        self.assertLess(s.stale_s, 1.0)
        st = self.h.stats()
        self.assertEqual(st["n_resets"], 1)
        self.assertEqual(self.h._store.n_telemetry("arm-02"), 5)      # old epoch forgotten (bounded store)

    def test_short_reset_by_seq(self):
        self.h.on_message(tel(TS0 + 30000, seq=40, risk="ok"), rx=1000.0)
        self.h.on_message(tel(TS0 + 2000, seq=1, risk="warning"), rx=1000.1)   # 28 s back, seq restarted
        self.assertEqual(self.h.get(0, "arm-02").risk, "warning")
        self.assertEqual(self.h.stats()["n_resets"], 1)

    def test_rows_buffered_behind_seed_stay_late(self):
        self.h.on_message(tel(TS0 + 200000, seq=100, risk="warning"), rx=999.0, origin="seed")
        self.h.on_message(tel(TS0, seq=1, risk="ok"), rx=1000.0, origin="sse")
        self.assertEqual(self.h.get(0, "arm-02").risk, "warning")
        st = self.h.stats()
        self.assertEqual((st["n_resets"], st["n_late"]), (0, 1))

    def test_removed_event_after_telemetry_whatever_its_ts(self):
        self.h.on_message(tel(TS0 + 1800000, seq=50), rx=1000.0)
        self.h.on_message(ev(1500, "removed", seq=1), rx=1000.5)          # board clock reset, ts tiny
        self.assertEqual(self.h.get(0, "arm-02").state, "removed")

    def test_link_down_and_offline_status(self):
        class Feed:
            connected = True
            pace = {}

            def add_listener(self, fn):
                pass
        feed = Feed()
        h = hb.HubHealth(feed, clock=self.clk)
        h.on_message(tel(TS0, risk="ok"), rx=self.clk.t)
        healthy = h.get(0, "arm-02")
        k_unknown = envelope(hb.HubHealth(clock=self.clk).get(0, "arm-02")).k_total
        self.assertLess(healthy.stale_s, 1.0)
        feed.connected = False                                           # link lost: unknown floor at once
        s = h.get(0, "arm-02")
        self.assertGreaterEqual(s.stale_s, hb.UNTRUSTED_STALE_S)
        self.assertGreater(s.stale_s, H["STALE_MAX_S"])
        self.assertGreaterEqual(envelope(s).k_total, k_unknown - 1e-9)
        feed.connected = True
        self.assertLess(h.get(0, "arm-02").stale_s, 1.0)
        h.on_message({"v": 1, "type": "status", "dev": "arm-02", "role": "armband", "online": False},
                     rx=self.clk.t)                                      # MQTT Last Will
        self.assertGreaterEqual(h.get(0, "arm-02").stale_s, hb.UNTRUSTED_STALE_S)
        h.on_message(tel(TS0 + 2000, seq=2, risk="ok"), rx=self.clk.t)   # newer data: trusted again
        self.assertLess(h.get(0, "arm-02").stale_s, 1.0)

    def test_stale_on_device_clock(self):
        class Feed:
            connected = True
            pace = {"arm-02": 60.0}

            def add_listener(self, fn):
                pass
        h = hb.HubHealth(Feed(), clock=self.clk)
        h.on_message(tel(TS0), rx=self.clk.t)
        self.clk.t += 1.5                                                # 1.5 wall s at --speed 60
        self.assertAlmostEqual(h.get(0, "arm-02").stale_s, 90.0)
        self.assertGreater(h.get(0, "arm-02").stale_s, H["STALE_MAX_S"])
        h2 = hb.HubHealth(Feed(), clock=self.clk, device_stale=False)
        h2.on_message(tel(TS0), rx=self.clk.t)
        self.clk.t += 1.5
        self.assertAlmostEqual(h2.get(0, "arm-02").stale_s, 1.5)

    def test_seed_age_counts_from_the_telemetry_row(self):
        info = {"telemetry": tel(TS0), "last_t": TS0 + 300000, "age_ms": 200, "pace": 1}
        age, t = hb.HubFeed.seed_age(info)
        self.assertAlmostEqual(age, 300.2)
        self.assertEqual(t, TS0)
        self.assertEqual(hb.HubFeed.seed_age({"telemetry": tel(TS0), "age_ms": 200})[0], hb.UNTRUSTED_STALE_S)
        # tsync false: the row's hub time is not in /api/state -> stale, stamped on the hub clock (last_t)
        age, t = hb.HubFeed.seed_age({"telemetry": tel(60000, tsync=False), "last_t": TS0, "age_ms": 100})
        self.assertGreaterEqual(age, hb.UNTRUSTED_STALE_S)
        self.assertEqual(t, TS0)

    def test_seed_through_feed(self):
        hub = FakeHub()
        try:
            hub.state["devices"] = {
                "arm-02": {"role": "armband", "telemetry": tel(TS0, risk="ok", psi=0.5), "last_t": TS0 + 300000,
                           "age_ms": 200, "pace": 1, "online": True},
                "arm-03": {"role": "armband", "telemetry": tel(TS0, dev="arm-03"), "last_t": TS0, "age_ms": 0,
                           "pace": 1, "online": False,
                           "status": {"v": 1, "type": "status", "dev": "arm-03", "online": False}},
                "arm-04": {"role": "armband", "telemetry": tel(TS0, dev="arm-04"), "last_t": TS0, "age_ms": 0,
                           "pace": 1, "online": True,
                           "status": {"v": 1, "type": "status", "dev": "arm-04", "online": False}}}
            feed = hb.HubFeed(hub.url)
            h = hb.HubHealth(feed)
            feed.start()
            try:
                self.assertTrue(hub.wait(lambda: h.devs == ["arm-02", "arm-03", "arm-04"]))
                self.assertGreater(h.get(0, "arm-02").stale_s, H["STALE_MAX_S"])     # ~300 s, not 0.2 s
                self.assertGreaterEqual(h.get(0, "arm-03").stale_s, hb.UNTRUSTED_STALE_S)  # hub: offline
                self.assertLess(h.get(0, "arm-04").stale_s, 5.0)     # old Last Will, the hub says online
                self.assertEqual(feed.pace, {"arm-02": 1, "arm-03": 1, "arm-04": 1})
            finally:
                feed.stop()
        finally:
            hub.close()

    def test_seeded_tsync_false_row_shares_the_stream_clock(self):
        self.h.on_message(dict(tel(50000, seq=10, tsync=False, risk="ok"), _t=TS0), rx=1000.0)
        info = {"telemetry": tel(60000, seq=15, tsync=False, risk="danger"), "last_t": TS0 + 10000,
                "age_ms": 500, "pace": 1}
        age, t = hb.HubFeed.seed_age(info)
        self.h.on_message(dict(info["telemetry"], _t=t), rx=1005.0 - age, origin="seed")
        self.clk.t = 1005.0
        s = self.h.get(0, "arm-02")
        self.assertEqual(s.risk, "danger")                                # newer row is the latest
        self.assertGreater(s.stale_s, H["STALE_MAX_S"])                    # but its age is not trusted

    def test_hub_restart_through_feed(self):
        hub = FakeHub()
        try:
            feed = hb.HubFeed(hub.url, backoff0=0.1, backoff_max=0.2)
            h = hb.HubHealth(feed)
            feed.start()
            self.assertTrue(feed.wait_connected(3))
            self.assertTrue(hub.wait(lambda: hub.n_conns() == 1 and hub.n_state == 1))
            old = TS0 + 3600 * 1000
            hub.push(b"".join(sse(dict(tel(old + 2000 * i, seq=50 + i, risk="caution", psi=4.4),
                                       _t=old + 2000 * i)) for i in range(5)))
            self.assertTrue(hub.wait(lambda: h.get(0, "arm-02").risk == "caution"))
            hub.state["devices"] = {"arm-02": {"role": "armband", "telemetry": tel(TS0 + 4000, seq=3, risk="danger",
                                                                                  psi=8.5),
                                               "last_t": TS0 + 4000, "age_ms": 100, "pace": 1, "online": True}}
            hub.drop()                                                     # the hub restarts
            self.assertTrue(hub.wait(lambda: h.get(0, "arm-02").risk == "danger", 5))
            hub.push(sse(dict(tel(TS0 + 6000, seq=4, risk="danger", psi=8.7), _t=TS0 + 6000)))
            self.assertTrue(hub.wait(lambda: h.get(0, "arm-02").psi == 8.7))
            self.assertLess(h.get(0, "arm-02").stale_s, 5.0)
            self.assertGreaterEqual(h.stats()["n_resets"], 1)
            feed.stop()
        finally:
            hub.close()

    def test_mqtt_board_reboot_tsync_false(self):
        client = FakeMqttClient()
        wall = [TS0]
        feed = hb.HubFeed(transport="mqtt", mqtt="b:1", mqtt_client_factory=lambda: client,
                          wall_ms=lambda: wall[0])
        h = hb.HubHealth(feed)
        feed.start()
        try:
            for i, (up, risk) in enumerate([(500000, "ok"), (502000, "ok"), (1000, "danger")]):
                wall[0] += 2000
                m = tel(up, seq=(i + 1 if up > 1000 else 1), tsync=False, risk=risk)
                client.on_message(client, None, FakeMsg("safedor/v1/arm-02/telemetry", json.dumps(m).encode()))
            self.assertEqual(h.get(0, "arm-02").risk, "danger")           # reboot: stamped receive time
            self.assertEqual(h.stats()["n_late"], 0)
        finally:
            feed.stop()


class TestFeedSeedDeadline(unittest.TestCase):
    def test_slow_state_does_not_block(self):
        hub = FakeHub()
        hub.state_trickle = True
        feed = hb.HubFeed(hub.url, http_timeout=1.0)
        try:
            feed.start()
            self.assertTrue(feed.wait_connected(3))
            self.assertTrue(hub.wait(lambda: hub.n_conns() == 1))
            hub.push(sse(tel(TS0)))
            t0 = time.monotonic()
            self.assertTrue(hub.wait(lambda: feed.stats()["n_msgs"] >= 1, 4))   # seed gave up, stream pumped
            self.assertLess(time.monotonic() - t0, 3.0)
            self.assertIn("seed /api/state failed", feed.stats()["last_error"] or "")
            # stop() while blocked in a trickling seed (reconnect -> seed again)
            hub.drop()
            time.sleep(0.9)
            t0 = time.perf_counter()
            self.assertTrue(feed.stop())
            self.assertLess(time.perf_counter() - t0, 2.0)
        finally:
            feed.stop()
            hub.close()

    def test_get_state_overall_deadline(self):
        hub = FakeHub()
        hub.state_trickle = True
        feed = hb.HubFeed(hub.url)
        try:
            t0 = time.perf_counter()
            with self.assertRaises(TimeoutError):
                feed.get_state(timeout=0.8)
            self.assertLess(time.perf_counter() - t0, 1.6)
        finally:
            hub.close()


def raw_server(reply: bytes):
    """127.0.0.1 TCP server that answers every request with `reply` and closes. -> (port, close)."""
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(16)
    hits = []

    def serve():
        while True:
            try:
                c, _ = srv.accept()
            except OSError:
                return
            try:
                c.settimeout(1.0)
                c.recv(4096)
                hits.append(1)
                c.sendall(reply)
                c.shutdown(socket.SHUT_WR)
                time.sleep(0.05)
                c.close()
            except OSError:
                pass
    threading.Thread(target=serve, daemon=True).start()
    return srv.getsockname()[1], srv.close, hits


class TestWarnerFixes(unittest.TestCase):
    def wait(self, cond, timeout=3.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end and not cond():
            time.sleep(0.01)
        return cond()

    def test_bad_status_line_never_kills_the_sender(self):
        port, close, hits = raw_server(b"SAFEDOR-HUB BUSY\r\n\r\n")
        w = hb.HubWarner("http://127.0.0.1:%d" % port, min_gap_s=0.05, resend_s=0.1)
        try:
            for _ in range(20):
                w.update({"t1": dec("t1", "STOP")})
                time.sleep(0.03)
            self.assertTrue(self.wait(lambda: w.stats()["n_failed"] >= 3))
            st = w.stats()
            self.assertTrue(w._thread.is_alive())
            self.assertEqual(st["n_sent"], 0)
            self.assertGreaterEqual(len(hits), 3)
            self.assertTrue(st["errors"])
        finally:
            self.assertTrue(w.close(drain=False, timeout=2.0))
            close()

    def test_send_exception_is_counted(self):
        w = hb.HubWarner(transport="mqtt", publish=lambda *a: True, min_gap_s=0.0)
        w._post = None
        w._send = lambda job: (_ for _ in ()).throw(RuntimeError("boom"))
        try:
            w.update({"t1": dec("t1", "STOP")})
            self.assertTrue(self.wait(lambda: w.stats()["n_send_errors"] == 1))
            self.assertTrue(w._thread.is_alive())
            self.assertEqual(w.stats()["n_failed"], 1)
        finally:
            w.close(drain=False)

    def test_stop_rise_is_never_downgraded(self):
        clk = FakeClock(0.0)
        w = hb.HubWarner(dry_run=True, clock=clk, min_gap_s=1.0)
        try:
            for i, cmd in enumerate(["SLOW", "STOP", "GO", "SLOW", "SLOW"]):
                clk.t = 0.05 * i
                w.update({"t1": dec("t1", cmd)})
                time.sleep(0.05)
            clk.t = 1.2
            self.assertTrue(self.wait(lambda: w.stats()["n_dry"] >= 2))
            time.sleep(0.05)
            self.assertEqual([h["pattern"] for h in w.history], ["warning", "danger"])
        finally:
            w.close()

    def test_pending_dropped_when_back_to_go(self):
        clk = FakeClock(0.0)
        w = hb.HubWarner(dry_run=True, clock=clk, min_gap_s=1.0)
        try:
            for i, cmd in enumerate(["SLOW", "GO", "STOP", "GO"]):
                clk.t = 0.05 * i
                w.update({"t1": dec("t1", cmd)})
                time.sleep(0.05)
            clk.t = 1.2
            self.assertTrue(self.wait(lambda: w.stats()["n_dropped_go"] == 1))
            self.assertEqual([h["pattern"] for h in w.history], ["warning"])
        finally:
            w.close()

    def test_failed_rise_retried_after_min_gap(self):
        hub = FakeHub()
        hub.cmd_code = 502
        clk = FakeClock(0.0)
        w = hb.HubWarner(hub.url, clock=clk, min_gap_s=1.0, resend_s=4.0)
        try:
            w.update({"t1": dec("t1", "STOP")})
            self.assertTrue(self.wait(lambda: w.stats()["n_failed"] == 1))
            hub.cmd_code = 200
            clk.t = 1.1                                              # well before resend_s
            w.update({"t1": dec("t1", "SLOW")})                      # level dropped, but danger still owed
            self.assertTrue(self.wait(lambda: w.stats()["n_sent"] == 1))
            self.assertEqual([b["pattern"] for b, _ in hub.cmds], ["danger", "danger"])
            self.assertEqual(w.stats()["n_retries"], 1)
        finally:
            w.close()
            hub.close()

    def test_relay_and_ack_are_matched_to_our_sends(self):
        w = hb.HubWarner("http://127.0.0.1:%d" % free_port(), timeout=0.3)
        try:
            w.update({"t1": dec("t1", "STOP")})
            self.assertTrue(self.wait(lambda: w.stats()["n_failed"] == 1))
            time.sleep(0.7)
            w.on_feed({"type": "event", "dev": "arm-02", "ev": "vibrate", "detail": "danger"})    # own heat alert
            w.on_feed({"type": "cmd", "dev": "arm-02", "origin": "manual", "sent": True,
                       "cmd": {"cmd": "vibrate", "pattern": "danger"}})                        # dashboard click
            st = w.stats()
            self.assertEqual((st["n_relayed"], st["n_acked"], st["n_vibrate_events"]), (0, 0, 1))
        finally:
            w.close(drain=False)
        hub = FakeHub()
        feed = hb.HubFeed(hub.url, seed=False)
        w = hb.HubWarner(hub.url, ack_window_s=0.5)
        feed.add_listener(w.on_feed)
        feed.start()
        try:
            self.assertTrue(hub.wait(lambda: hub.n_conns() == 1))
            w.update({"t1": dec("t1", "STOP")})
            self.assertTrue(self.wait(lambda: w.stats()["n_relayed"] == 1))
            hub.push(sse(ev(TS0, "vibrate", detail="danger")) + sse(ev(TS0 + 1, "vibrate", detail="danger", seq=3)))
            self.assertTrue(self.wait(lambda: w.stats()["n_vibrate_events"] == 2))
            self.assertEqual(w.stats()["n_acked"], 1)                       # one ack per send
            time.sleep(0.6)
            hub.push(sse(ev(TS0 + 2, "vibrate", detail="danger", seq=4)))   # outside the window: not ours
            self.assertTrue(self.wait(lambda: w.stats()["n_vibrate_events"] == 3))
            self.assertEqual(w.stats()["n_acked"], 1)
        finally:
            w.close()
            feed.stop()
            hub.close()


class TestRunLiveLinkDown(unittest.TestCase):
    def test_hub_down_mid_run_gives_unknown_floor(self):
        hub = FakeHub()
        stop = threading.Event()
        down_at = []

        def pusher():
            i = 0
            t0 = time.monotonic()
            while not stop.is_set():
                i += 1
                hub.push(sse(dict(tel(TS0 + 2000 * i, seq=i, risk="ok", psi=0.5), _t=TS0 + 2000 * i)))
                if not down_at and time.monotonic() - t0 > 1.0:
                    hub.stream_status = 503
                    down_at.append(time.monotonic())
                    hub.drop()
                time.sleep(0.03)
        seen = []

        def cb(t, decs, hs):
            seen.append((time.monotonic(), envelope(hs["arm-02"]).k_total, hs["arm-02"].stale_s))
        th = threading.Thread(target=pusher, daemon=True)
        th.start()
        try:
            log, st = hb.run_live("crossing", hub=hub.url, realtime=8.0, duration=20.0, seed=3, lean=True,
                                  warn=False, linger_s=0.0, wait_s=3.0, on_tick=cb)
        finally:
            stop.set()
            th.join(2)
            hub.close()
        k_unknown = envelope(hb.HubHealth().get(0, "arm-02")).k_total
        self.assertTrue(down_at)
        before = [k for w_, k, _ in seen if w_ < down_at[0] - 0.1]
        after = [(k, s) for w_, k, s in seen if w_ > down_at[0] + 0.2]
        self.assertTrue(before and after)
        self.assertAlmostEqual(min(before), 1.0)                          # healthy while the link is up
        self.assertTrue(all(k >= k_unknown - 1e-9 for k, _ in after))     # never below the no-data envelope
        self.assertTrue(all(s > H["STALE_MAX_S"] for _, s in after))


class TestReplayAndEmptyLog(unittest.TestCase):
    def test_replay_on_the_live_time_line(self):
        fd, path = tempfile.mkstemp(prefix="proxsim_replay_", suffix=".jsonl")
        os.close(fd)
        try:
            clk = FakeClock(100.0)
            rec = hb.HubRecorder(path, clock=clk)
            # --speed 60: device ts advance 60 s per wall s; the live sim ran realtime 4
            rec.on_message(dict(tel(TS0, seq=1, risk="ok", psi=1.0)), rx=100.5)
            clk.t = 101.0
            rec.mark_sim_start(4.0)
            for i in range(1, 9):                       # one row per 0.5 wall s = 2 sim s at realtime 4
                rec.on_message(dict(tel(TS0 + 30000 * i, seq=1 + i, risk=("danger" if i >= 5 else "ok"),
                                        psi=float(i))), rx=101.0 + 0.5 * i)
            rec.on_message(ev(TS0 + 30000 * 6 + 5, "fall", seq=50), rx=101.0 + 0.5 * 6)
            rec.close()
            r = hb.replay_health(path)
            self.assertEqual(r.get(0.0, "arm-02").psi, 1.0)                 # the row seen before the start
            self.assertEqual(r.get(2.0, "arm-02").psi, 1.0)
            self.assertEqual(r.get(9.9, "arm-02").psi, 4.0)
            self.assertEqual(r.get(10.0, "arm-02").risk, "danger")         # live sim t 10 = 2.5 wall s
            self.assertTrue(r.get(12.5, "arm-02").fall)
            self.assertEqual(r.get(16.0, "arm-02").psi, 8.0)
            plain = Jos3JsonlHealth(path)                                   # device-clock replay still reads it
            self.assertEqual(plain.n_telemetry("arm-02"), 9)
            self.assertEqual(plain.get(60.0, "arm-02").psi, 2.0)            # sim 60 s = device 60 s: not live t
            self.assertEqual(r.get(60.0, "arm-02").psi, 8.0)
        finally:
            os.remove(path)

    def test_zero_tick_log_is_metrics_only(self):
        from proxsim import viz
        stop = threading.Event()
        stop.set()
        log = run("crossing", seed=3, lean=True, stop_event=stop)
        self.assertEqual(len(log.t), 0)
        log.metrics()
        log.events()
        fd, path = tempfile.mkstemp(prefix="proxsim_empty_", suffix=".html")
        os.close(fd)
        try:
            with self.assertRaisesRegex(ValueError, "0 ticks"):
                viz.write_html(log, path)
        finally:
            os.remove(path)


if __name__ == "__main__":
    unittest.main()
