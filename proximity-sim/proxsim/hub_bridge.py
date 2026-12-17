"""Live bridge between proxsim and the SafeDor PC hub (armband-system/hub/hub.py).

Hackathon simulation and demo bridge. Not safety-certified. Not validated.

    from proxsim.hub_bridge import run_live
    log, stats = run_live("crossing", hub="http://127.0.0.1:8080", realtime=1.0)

Pieces (each usable alone):

    HubFeed      background reader of the hub's live stream with a listener API.
                 SSE (default, stdlib only): GET /api/stream, exact event-stream parsing, reconnect with
                 backoff 0.5 s doubling to 5 s, re-seed from GET /api/state after every (re)connect.
                 MQTT (optional, lazy paho import): safedor/v1/+/telemetry|event|status.
    HubHealth    types.HealthSource fed by a HubFeed: the LATEST armband state per device, stale_s on the
                 device clock (wall seconds since received x hub pace), at least UNTRUSTED_STALE_S while the
                 feed is down or the device reported offline (proxsim treats stale > STALE_MAX_S as
                 unknown -> worst-case radius). Device clock resets start a new epoch. Same carry rules as
                 jos3_bridge.Jos3JsonlHealth (it reuses that class as its row store).
    HubRecorder  every received device message -> JSONL that Jos3JsonlHealth reads back; replay_health()
                 replays it on the live run's time line.
    HubWarner    proxsim decisions -> armband vibration: SLOW -> "warning", STOP -> "danger" for the
                 decision's worst_worker, via POST /api/cmd (or MQTT safedor/v1/<dev>/cmd). Never blocks
                 the sim loop (sender thread, per-device coalescing, 1 s HTTP timeout).

Privacy (armband-system rule "No location. No productivity score."): the bridge only READS from the hub
and only ever SENDS {dev, cmd: "vibrate", pattern}. Positions, ranges, S_p, the map and any location stay
inside proxsim. Tests check the exact key sets.

Time bases: HubHealth.stale_s is the age of the latest telemetry on the DEVICE clock: wall seconds since the
bridge received it (time.monotonic) x the device's pace from /api/state (hub --speed for --sim devices, 1 for
real boards; never below 1, so it is never smaller than the wall age). With --speed 60 one wall second without
data is one simulated minute of unseen physiology. While the feed is down, or the device reported online:false
(MQTT Last Will), stale_s is at least UNTRUSTED_STALE_S (> STALE_MAX_S: 'unknown' floor). The fall hold uses
wall seconds. The carry rules (psi / core / hr / risk carried within STALE_MAX_S) work on the armband's own
clock (device ts), like the offline bridge.
"""
from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import math
import os
import signal
import socket
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Callable, Optional

from .health import envelope
from .jos3_bridge import NO_DATA_STALE_S, Jos3JsonlHealth, parse_line
from .params_health import H
from .types import HealthState

TOPIC_ROOT = "safedor/v1"                                # armband-system DATA-CONTRACT.md
VIBE_PATTERNS = ("caution", "warning", "danger", "test")  # hub.py VIBE_PATTERNS (firmware accepts these)
DEV_ID_MAX_BYTES = 23                                    # firmware DEV_ID_MAX 24 minus the NUL
DEFAULT_PATTERNS = {"SLOW": "warning", "STOP": "danger"}
CMD_RANK = {"GO": 0, "SLOW": 1, "STOP": 2}
PAHO_HINT = "pip install paho-mqtt>=2"
# stale_s given to a row whose freshness cannot be shown (link down, device reported offline, unknown seed age):
# above STALE_MAX_S, so proxsim uses the 'unknown' floor (worst-case radius) at once.
UNTRUSTED_STALE_S = 2.0 * float(H["STALE_MAX_S"])
HTTP_MAX_BODY = 8 << 20                                  # /api/state reply cap (bytes)


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    """Refuse HTTP redirects: a 3xx from the hub becomes an HTTPError (a failed send), so a hub that answers
    POST /api/cmd with a Location can neither send the bridge to another host nor count as a delivered buzz."""
    def redirect_request(self, req, fp, code, msg, headers, newurl):  # noqa: D102
        return None


# vibrate POSTs: no redirects, no proxy (the hub is on loopback / the LAN; a proxy would see the body)
_CMD_OPENER = urllib.request.build_opener(_NoRedirect(), urllib.request.ProxyHandler({}))

Listener = Callable[[dict, float, str], None]            # (message, rx wall-clock time, origin)


def _num(x: Any) -> Optional[float]:
    if isinstance(x, bool) or x is None:
        return None
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def import_paho():
    """Lazy import of paho.mqtt.client (>= 2). Raises RuntimeError with the install hint when missing."""
    try:
        import paho.mqtt.client as mqtt  # noqa: PLC0415  (optional dependency)
    except ImportError as e:
        raise RuntimeError("MQTT needs paho-mqtt: " + PAHO_HINT) from e
    if not hasattr(mqtt, "CallbackAPIVersion"):
        raise RuntimeError("paho-mqtt is older than 2.0: " + PAHO_HINT)
    return mqtt


def split_hostport(hostport: str, default_port: int = 1883) -> tuple[str, int]:
    host, _, port = str(hostport).rpartition(":")
    if not host:
        return str(hostport), default_port
    return host, int(port)


# ====================================================================== SSE parsing
class SSEParser:
    """Incremental text/event-stream parser (WHATWG rules).

    feed(bytes) -> [(event_name, data), ...] for every complete event. Handles LF, CRLF and CR line ends
    (also split across chunks), comments (':' lines, counted), multi-line data (joined with '\\n'),
    several events per chunk, partial chunks, 'retry' and 'id' fields, a leading BOM.
    """

    MAX_LINE = 1 << 20

    def __init__(self):
        self._buf = b""
        self._skip_lf = False
        self._data: list[str] = []
        self._event = ""
        self._first = True
        self.retry_ms: Optional[int] = None
        self.last_id: Optional[str] = None
        self.n_comments = 0
        self.n_overflow = 0

    def feed(self, chunk: bytes) -> list[tuple[str, str]]:
        if not chunk:
            return []
        if self._skip_lf:
            self._skip_lf = False
            if chunk[:1] == b"\n":
                chunk = chunk[1:]
        self._buf += chunk
        out: list[tuple[str, str]] = []
        buf = self._buf
        pos = 0
        n = len(buf)
        while pos < n:
            i_n = buf.find(b"\n", pos)
            i_r = buf.find(b"\r", pos)
            if i_n < 0 and i_r < 0:
                break
            if i_r >= 0 and (i_n < 0 or i_r < i_n):
                line = buf[pos:i_r]
                if i_r + 1 < n:
                    pos = i_r + 2 if buf[i_r + 1:i_r + 2] == b"\n" else i_r + 1
                else:
                    pos = i_r + 1
                    self._skip_lf = True        # a CRLF may be split across chunks
            else:
                line = buf[pos:i_n]
                pos = i_n + 1
            ev = self._line(line.decode("utf-8", "replace"))
            if ev is not None:
                out.append(ev)
        self._buf = buf[pos:]
        if len(self._buf) > self.MAX_LINE:     # a line without an end: drop it, do not grow forever
            self._buf = b""
            self.n_overflow += 1
        return out

    def _line(self, s: str) -> Optional[tuple[str, str]]:
        if self._first:
            self._first = False
            if s.startswith("﻿"):
                s = s[1:]
        if s == "":
            if not self._data:
                self._event = ""
                return None
            ev = (self._event or "message", "\n".join(self._data))
            self._data, self._event = [], ""
            return ev
        if s.startswith(":"):
            self.n_comments += 1
            return None
        if ":" in s:
            field, value = s.split(":", 1)
            if value.startswith(" "):
                value = value[1:]
        else:
            field, value = s, ""
        if field == "data":
            self._data.append(value)
        elif field == "event":
            self._event = value
        elif field == "id":
            if "\0" not in value:
                self.last_id = value
        elif field == "retry":
            if value.isdigit():
                self.retry_ms = int(value)
        return None


# ====================================================================== HubFeed
class HubFeed:
    """Background reader of the hub's live messages with a listener API.

    feed = HubFeed("http://127.0.0.1:8080").start()
    feed.add_listener(lambda msg, rx, origin: ...)      # rx = clock() when the bridge got it
    ...
    feed.stop()                                          # thread ends within ~read_timeout

    origin: "sse" (live stream), "seed" (GET /api/state after a (re)connect; rx is back-dated by the
    age the hub reports), "mqtt". Listener errors are counted and never stop the reader.
    """

    def __init__(self, hub: str = "http://127.0.0.1:8080", transport: str = "sse",
                 mqtt: Optional[str] = None, mqtt_client_factory: Optional[Callable[[], Any]] = None,
                 mqtt_user: Optional[str] = None, mqtt_pass: Optional[str] = None,
                 seed: bool = True, read_timeout: float = 0.5, http_timeout: float = 1.5,
                 backoff0: float = 0.5, backoff_max: float = 5.0, idle_timeout: float = 35.0,
                 clock: Callable[[], float] = time.monotonic, topic_root: str = TOPIC_ROOT,
                 wall_ms: Optional[Callable[[], float]] = None):
        if transport not in ("sse", "mqtt"):
            raise ValueError("transport must be 'sse' or 'mqtt'")
        self.hub = hub.rstrip("/")
        self.transport = transport
        self.mqtt = mqtt
        self.mqtt_client_factory = mqtt_client_factory
        self.mqtt_user, self.mqtt_pass = mqtt_user, mqtt_pass
        self.seed = seed
        self.read_timeout = float(read_timeout)
        self.http_timeout = float(http_timeout)
        self.backoff0, self.backoff_max = float(backoff0), float(backoff_max)
        self.idle_timeout = float(idle_timeout)
        self.clock = clock
        self.topic_root = topic_root
        self.wall_ms = wall_ms or (lambda: time.time() * 1000.0)   # MQTT tsync-false stamp (like hub.py)
        self.pace: dict[str, float] = {}                           # dev -> device-clock pace (/api/state)
        self._listeners: list[Listener] = []
        self._llock = threading.Lock()
        self._slock = threading.Lock()
        self._stop = threading.Event()
        self._connected_ev = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock: Optional[socket.socket] = None
        self._aux_sock: Optional[socket.socket] = None             # GET /api/state (seed)
        self._client = None
        self._had_connect = False
        # stats
        self.connected = False
        self.n_msgs = 0
        self.n_bad = 0
        self.n_reconnects = 0
        self.n_connect_errors = 0
        self.n_seeded = 0
        self.n_listener_errors = 0
        self.last_rx: Optional[float] = None
        self.last_error: Optional[str] = None
        self.retry_hint_ms: Optional[int] = None
        self.n_comments = 0
        u = urllib.parse.urlsplit(self.hub if "://" in self.hub else "http://" + self.hub)
        self._scheme = u.scheme
        self._host = u.hostname or "127.0.0.1"
        self._port = u.port or (443 if u.scheme == "https" else 80)
        self._base_path = u.path.rstrip("/")

    # ------------------------------------------------------------ listeners
    def add_listener(self, fn: Listener) -> None:
        with self._llock:
            self._listeners.append(fn)

    def remove_listener(self, fn: Listener) -> None:
        with self._llock:
            if fn in self._listeners:
                self._listeners.remove(fn)

    def _deliver(self, msg: dict, rx: float, origin: str) -> None:
        with self._llock:
            ls = list(self._listeners)
        for fn in ls:
            try:
                fn(msg, rx, origin)
            except Exception as e:  # noqa: BLE001  a listener must never stop the reader
                with self._slock:
                    self.n_listener_errors += 1
                    self.last_error = "listener %s: %s" % (type(e).__name__, e)

    # ------------------------------------------------------------ life cycle
    def start(self) -> "HubFeed":
        if self._thread is not None:
            return self
        self._stop.clear()
        if self.transport == "mqtt":
            self._start_mqtt()
        else:
            if self._scheme not in ("http", ""):
                raise ValueError("SSE transport supports http:// hub URLs only (local hub), got %r" % self.hub)
            self._thread = threading.Thread(target=self._run_sse, name="hub-feed-sse", daemon=True)
            self._thread.start()
        return self

    def stop(self, timeout: float = 2.0) -> bool:
        """Stop the reader. Returns True when the reader thread has ended (or there is none)."""
        self._stop.set()
        for sock in (self._sock, self._aux_sock):
            if sock is None:
                continue
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                try:
                    sock.close()               # still connecting: closing aborts connect()
                except OSError:
                    pass
        if self._client is not None:
            try:
                self._client.disconnect()
            except Exception:  # noqa: BLE001
                pass
            try:
                self._client.loop_stop()
            except Exception:  # noqa: BLE001
                pass
        ended = True
        if self._thread is not None:
            self._thread.join(timeout)
            ended = not self._thread.is_alive()
        self._set_connected(False)
        return ended

    def __enter__(self) -> "HubFeed":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    def wait_connected(self, timeout: float) -> bool:
        return self._connected_ev.wait(timeout)

    def _set_connected(self, on: bool) -> None:
        with self._slock:
            self.connected = on
        if on:
            self._connected_ev.set()
        else:
            self._connected_ev.clear()

    def stats(self) -> dict:
        with self._slock:
            return dict(transport=self.transport, connected=self.connected, n_msgs=self.n_msgs,
                        n_bad=self.n_bad, n_reconnects=self.n_reconnects,
                        n_connect_errors=self.n_connect_errors, n_seeded=self.n_seeded,
                        n_listener_errors=self.n_listener_errors, n_comments=self.n_comments,
                        last_rx=self.last_rx, last_error=self.last_error)

    def _error(self, text: str) -> None:
        with self._slock:
            self.last_error = text

    # ------------------------------------------------------------ SSE
    def _run_sse(self) -> None:
        delay = self.backoff0
        while not self._stop.is_set():
            t_conn = self.clock()
            got = False
            sock = None
            try:
                sock, rest = self._open_stream()
                with self._slock:
                    if self._had_connect:
                        self.n_reconnects += 1
                    self._had_connect = True
                self._set_connected(True)
                if self.seed:
                    self._seed()
                got = self._pump(sock, rest)
            except Exception as e:  # noqa: BLE001  any failure -> reconnect with backoff
                if not self._stop.is_set():
                    with self._slock:
                        if sock is None:
                            self.n_connect_errors += 1
                        self.last_error = "%s: %s" % (type(e).__name__, e)
            finally:
                self._sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                self._set_connected(False)
            if self._stop.is_set():
                break
            if got or self.clock() - t_conn >= self.backoff_max:
                delay = self.backoff0
            self._stop.wait(delay)
            delay = min(delay * 2.0, self.backoff_max)

    def _connect(self, slot: str = "_sock", timeout: Optional[float] = None) -> socket.socket:
        """TCP connect that stop() can abort (it shuts down / closes self.<slot>). Note: on Windows a closed
        local port is not refused at once (SYN retries ~2 s), so it ends as a timeout after http_timeout."""
        err: Optional[BaseException] = None
        for fam, typ, proto, _, addr in socket.getaddrinfo(self._host, self._port, 0, socket.SOCK_STREAM):
            if self._stop.is_set():
                break
            s = socket.socket(fam, typ, proto)
            setattr(self, slot, s)
            try:
                s.settimeout(self.http_timeout if timeout is None else max(0.05, timeout))
                s.connect(addr)
                return s
            except OSError as e:
                err = e
                setattr(self, slot, None)
                s.close()
        raise err if err is not None else ConnectionError("stopped")

    def _open_stream(self) -> tuple[socket.socket, bytes]:
        sock = self._connect()
        try:
            req = ("GET %s/api/stream HTTP/1.0\r\nHost: %s:%d\r\nAccept: text/event-stream\r\n"
                   "Cache-Control: no-store\r\nUser-Agent: proxsim-hub-bridge\r\n\r\n"
                   % (self._base_path, self._host, self._port))
            sock.sendall(req.encode("ascii"))
            sock.settimeout(self.read_timeout)
            buf = b""
            t0 = self.clock()
            while True:
                for sep in (b"\r\n\r\n", b"\n\n"):
                    if sep in buf:
                        head, rest = buf.split(sep, 1)
                        break
                else:
                    head = None
                if head is not None:
                    break
                if self._stop.is_set():
                    raise ConnectionError("stopped")
                if self.clock() - t0 > self.http_timeout:
                    raise TimeoutError("no HTTP header from the hub within %.1f s" % self.http_timeout)
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    raise ConnectionError("hub closed the connection before the header")
                buf += chunk
                if len(buf) > 65536:
                    raise ConnectionError("HTTP header too long")
            lines = head.decode("iso-8859-1").replace("\r\n", "\n").split("\n")
            parts = lines[0].split(None, 2)
            if len(parts) < 2 or not parts[0].startswith("HTTP/") or not parts[1].isdigit():
                raise ConnectionError("bad HTTP status line %r" % lines[0][:80])
            code = int(parts[1])
            hdr = {}
            for ln in lines[1:]:
                k, _, v = ln.partition(":")
                hdr[k.strip().lower()] = v.strip()
            if code != 200:
                raise ConnectionError("GET /api/stream -> HTTP %d" % code)
            if "text/event-stream" not in hdr.get("content-type", ""):
                raise ConnectionError("not an event stream (Content-Type %r)" % hdr.get("content-type"))
            if "chunked" in hdr.get("transfer-encoding", "").lower():
                raise ConnectionError("chunked transfer encoding is not supported")
            return sock, rest
        except BaseException:
            self._sock = None
            sock.close()
            raise

    def _pump(self, sock: socket.socket, rest: bytes) -> bool:
        parser = SSEParser()
        got = False
        last_bytes = self.clock()
        try:
            if rest:
                got = self._handle(parser.feed(rest)) or got
            while not self._stop.is_set():
                try:
                    chunk = sock.recv(65536)
                except socket.timeout:
                    if self.clock() - last_bytes > self.idle_timeout:
                        self._error("no bytes (not even a keep-alive) for %.0f s: reconnect" % self.idle_timeout)
                        break
                    continue
                except OSError as e:
                    if self._stop.is_set():
                        break
                    raise ConnectionError("stream read failed: %s" % e) from e
                if not chunk:
                    if not self._stop.is_set():
                        self._error("stream closed by the hub")
                    break
                last_bytes = self.clock()
                got = self._handle(parser.feed(chunk)) or got
        finally:
            with self._slock:
                self.n_comments += parser.n_comments
                if parser.retry_ms is not None:
                    self.retry_hint_ms = parser.retry_ms
        return got

    def _handle(self, events: list[tuple[str, str]]) -> bool:
        got = False
        for name, data in events:
            if name != "message":
                continue
            try:
                d = json.loads(data)
            except (ValueError, RecursionError):
                d = None
            if not isinstance(d, dict):
                with self._slock:
                    self.n_bad += 1
                continue
            rx = self.clock()
            with self._slock:
                self.n_msgs += 1
                self.last_rx = rx
            got = True
            self._deliver(d, rx, "sse")
        return got

    def get_state(self, timeout: Optional[float] = None) -> dict:
        """GET /api/state with an OVERALL deadline (default http_timeout) that stop() can abort. (urllib's
        timeout applies to each recv, so a hub that trickles bytes could block it for ever.) Raises on failure."""
        body = self._http_get("/api/state", self.http_timeout if timeout is None else float(timeout))
        d = json.loads(body.decode("utf-8"))
        if not isinstance(d, dict):
            raise ValueError("/api/state is not a JSON object")
        return d

    def _http_get(self, path: str, timeout: float) -> bytes:
        """Plain HTTP/1.0 GET -> body bytes (status 200 only). Deadline on the whole request (time.monotonic);
        stop() aborts it (self._aux_sock)."""
        t_end = time.monotonic() + timeout
        sock = self._connect("_aux_sock", timeout)
        try:
            req = ("GET %s%s HTTP/1.0\r\nHost: %s:%d\r\nAccept: application/json\r\n"
                   "User-Agent: proxsim-hub-bridge\r\n\r\n" % (self._base_path, path, self._host, self._port))
            sock.sendall(req.encode("ascii"))
            sock.settimeout(max(0.05, min(self.read_timeout, timeout)))
            buf = b""
            head, body, clen = None, b"", None
            while True:
                if self._stop.is_set():
                    raise ConnectionError("stopped")
                if time.monotonic() > t_end:
                    raise TimeoutError("GET %s: no complete reply within %.1f s" % (path, timeout))
                try:
                    chunk = sock.recv(65536)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                if len(buf) > HTTP_MAX_BODY:
                    raise ConnectionError("GET %s: reply too large" % path)
                if head is None:
                    for sep in (b"\r\n\r\n", b"\n\n"):
                        if sep in buf:
                            head = buf.split(sep, 1)[0]
                            hlen = len(head) + len(sep)
                            break
                    if head is not None:
                        for ln in head.decode("iso-8859-1").replace("\r\n", "\n").split("\n")[1:]:
                            k, _, v = ln.partition(":")
                            if k.strip().lower() == "content-length" and v.strip().isdigit():
                                clen = int(v.strip())
                if head is not None and clen is not None and len(buf) - hlen >= clen:
                    break
            if head is None:
                raise ConnectionError("GET %s: no HTTP header" % path)
            body = buf[hlen:] if clen is None else buf[hlen:hlen + clen]
            if clen is not None and len(body) < clen:
                raise ConnectionError("GET %s: reply cut short" % path)
            lines = head.decode("iso-8859-1").replace("\r\n", "\n").split("\n")
            parts = lines[0].split(None, 2)
            if len(parts) < 2 or not parts[0].startswith("HTTP/") or not parts[1].isdigit():
                raise ConnectionError("bad HTTP status line %r" % lines[0][:80])
            if int(parts[1]) != 200:
                raise ConnectionError("GET %s -> HTTP %s" % (path, parts[1]))
            if any(ln.lower().startswith("transfer-encoding:") and "chunked" in ln.lower() for ln in lines[1:]):
                raise ConnectionError("chunked transfer encoding is not supported")
            return body
        finally:
            self._aux_sock = None
            try:
                sock.close()
            except OSError:
                pass

    @staticmethod
    def seed_age(info: dict) -> tuple[float, Optional[int]]:
        """(age_s, t_ms) of the telemetry row in one /api/state device entry.

        age_s: honest age in DEVICE seconds. hub _age() counts device-time ms since the device's last
        telemetry OR event (data_rx is set for both) = age_ms. When that last message was a later event, the
        telemetry row is older by (last_t - row t), so age = age_ms + (last_t - t). t (the hub's _t of the row)
        is the row's _t, or its ts when tsync is not false (the hub then uses ts as _t). A tsync-false row's _t
        (hub receive time) is not in /api/state: its age cannot be shown, so it gets at least
        UNTRUSTED_STALE_S and t = last_t (the newest possible hub time, so seed and stream share one clock).
        Unknown age_ms or last_t -> also UNTRUSTED_STALE_S. Only the larger reading is ever used."""
        tel = info.get("telemetry") if isinstance(info.get("telemetry"), dict) else {}
        age_ms, last_t = _num(info.get("age_ms")), _num(info.get("last_t"))
        t = _num(tel.get("_t"))
        if t is None and tel.get("tsync") is not False:
            ts = _num(tel.get("ts"))
            t = ts if ts is not None and ts >= 0 else None
        if age_ms is None or last_t is None or t is None:
            age_s = max(UNTRUSTED_STALE_S, (age_ms or 0.0) / 1000.0)
            stamp = t if t is not None else last_t
            return age_s, (int(stamp) if stamp is not None else None)
        dev_ms = max(0.0, age_ms) + max(0.0, last_t - t)
        pace = max(1.0, _num(info.get("pace")) or 1.0)
        return max(dev_ms / 1000.0, dev_ms / 1000.0 / pace), int(t)

    def _seed(self) -> None:
        """Seed every device's latest messages from /api/state (see seed_age for the honest freshness). The
        telemetry rx is back-dated by its device-seconds age; HubHealth then adds wall time x pace. Each
        device's pace is kept in self.pace. Order: status first, unless the hub still marks the device offline
        (Last Will newer than the data): then telemetry first, so the offline status counts as the newer one."""
        try:
            st = self.get_state()
        except Exception as e:  # noqa: BLE001  the stream still works without a seed
            self._error("seed /api/state failed: %s: %s" % (type(e).__name__, e))
            return
        now = self.clock()
        devs = st.get("devices") if isinstance(st.get("devices"), dict) else {}
        for dev, info in sorted(devs.items()):
            if not isinstance(info, dict):
                continue
            role = info.get("role") if info.get("role") in ("armband", "robot") else None
            pace = _num(info.get("pace"))
            if pace is not None and pace > 0:
                with self._slock:
                    self.pace[dev] = pace
            age_s, t_ms = self.seed_age(info)
            status = info.get("status") if isinstance(info.get("status"), dict) else None
            order = ("status", "telemetry")
            if status is not None and status.get("online") is False and info.get("online") is not True:
                order = ("telemetry", "status")
            for key in order:
                m = info.get(key)
                if not isinstance(m, dict):
                    continue
                msg = dict(m)
                msg.setdefault("dev", dev)
                msg.setdefault("type", key)
                if role is not None and msg.get("role") is None:
                    msg["role"] = role
                rx = now
                if key == "telemetry":
                    if t_ms is not None:
                        msg["_t"] = t_ms
                    rx = now - age_s
                with self._slock:
                    self.n_seeded += 1
                self._deliver(msg, rx, "seed")

    # ------------------------------------------------------------ MQTT
    def _start_mqtt(self) -> None:
        factory = self.mqtt_client_factory
        if factory is None:
            mqtt = import_paho()

            def factory():
                return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                   client_id="proxsim-bridge-%d" % os.getpid())
        host, port = split_hostport(self.mqtt or "%s:1883" % self._host)
        c = factory()
        if self.mqtt_user:
            c.username_pw_set(self.mqtt_user, self.mqtt_pass)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        try:
            c.suppress_exceptions = True
        except Exception:  # noqa: BLE001
            pass
        if hasattr(c, "reconnect_delay_set"):
            c.reconnect_delay_set(1, max(1, int(round(self.backoff_max))))   # paho takes whole seconds
        c.connect_async(host, port, keepalive=30)
        c.loop_start()
        self._client = c

    def _on_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        if getattr(reason_code, "is_failure", False):
            with self._slock:
                self.n_connect_errors += 1
                self.last_error = "MQTT connect failed: %s" % reason_code
            return
        with self._slock:
            if self._had_connect:
                self.n_reconnects += 1
            self._had_connect = True
        self._set_connected(True)
        r = self.topic_root
        client.subscribe([(r + "/+/telemetry", 0), (r + "/+/event", 1), (r + "/+/status", 1)])

    def _on_disconnect(self, client, userdata, flags, reason_code, properties=None) -> None:
        if self.connected and not self._stop.is_set():
            self._error("MQTT disconnected: %s" % reason_code)
        self._set_connected(False)

    def _on_message(self, client, userdata, msg) -> None:
        try:
            parts = str(msg.topic).split("/")
            n_root = len(self.topic_root.split("/"))
            dev = parts[n_root] if len(parts) == n_root + 2 else None
            typ = parts[n_root + 1] if len(parts) == n_root + 2 else None
            payload = msg.payload
            text = payload.decode("utf-8", "replace") if isinstance(payload, (bytes, bytearray)) else str(payload)
            d = parse_line(text)
            if d is None or typ not in ("telemetry", "event", "status"):
                with self._slock:
                    self.n_bad += 1
                return
            if not d.get("type"):
                d["type"] = typ                 # like hub.py MqttLink: dev / type from the topic
            if not d.get("dev"):
                d["dev"] = dev
            if d.get("tsync") is False and typ != "status" and _num(d.get("_t")) is None:
                d["_t"] = int(self.wall_ms())   # no real clock on the board: stamp receive time, like hub.py
            rx = self.clock()
            with self._slock:
                self.n_msgs += 1
                self.last_rx = rx
            self._deliver(d, rx, "mqtt")
        except Exception as e:  # noqa: BLE001  never break paho's network loop
            with self._slock:
                self.n_bad += 1
                self.last_error = "MQTT message dropped: %s: %s" % (type(e).__name__, e)

    def publish(self, topic: str, payload: str, qos: int = 1) -> bool:
        """MQTT publish through this feed's client (HubWarner mqtt transport)."""
        if self._client is None:
            return False
        r = self._client.publish(topic, payload, qos=qos)
        return getattr(r, "rc", 1) == 0


# ====================================================================== HubHealth
def _msg_ts(msg: dict) -> Optional[int]:
    """Device-clock ms of a hub message: the hub's _t (it stamps its own receive time when the device has no
    real clock, tsync false), else the device ts."""
    for k in ("_t", "ts"):
        v = _num(msg.get(k))
        if v is not None:
            return int(v)
    return None


class HubHealth:
    """types.HealthSource fed by a HubFeed (live mode).

    get(t, worker_id) -> the LATEST HealthState of the worker's device (dev_map, default identity); t is
    only stored in HealthState.t. stale_s = age of that telemetry on the device clock: wall seconds since the
    bridge received it x the device's pace (HubFeed.pace from /api/state, at least 1; a seeded row starts as
    old as the hub says). It keeps growing while the feed is down, and is at least UNTRUSTED_STALE_S
    (> STALE_MAX_S, 'unknown' floor) while the feed is not connected or after a status online:false (MQTT Last
    Will) newer than the telemetry. fall = a 'fall' event received within fall_hold_s wall seconds. A
    'removed' event received after the latest telemetry (or with a newer device ts), or a telemetry state
    'removed', gives state 'removed'. psi / core / core_var / trusted hr and a known warning / danger risk are
    carried like Jos3JsonlHealth.get (within STALE_MAX_S of the armband clock). Only role 'armband' telemetry
    counts: robot telemetry, status, hub events and 'cmd' echoes are not health. `_truth` only reaches
    HealthState.truth_core (never used for decisions). Thread safe.

    Device clock resets (hub restart: --sim devices start again at the same --start time; a tsync-false board
    reboot on MQTT): a live row whose ts is more than STALE_MAX_S behind the latest one, or whose seq went
    down while ts went back, starts a new epoch: that device's rows and older band events are forgotten and
    the new row is the latest. (Stream rows that were buffered behind a seed snapshot are older by design and
    stay late rows.)
    """

    def __init__(self, feed: Optional[HubFeed] = None, dev_map: Optional[dict] = None,
                 fall_hold_s: float = H["FALL_HOLD_S"], clock: Callable[[], float] = time.monotonic,
                 keep_s: Optional[float] = None, link_check: bool = True, device_stale: bool = True):
        self.feed = feed
        self.dev_map = dict(dev_map or {})
        self.fall_hold_s = float(fall_hold_s)
        self.clock = clock
        self.link_check = bool(link_check)          # feed not connected -> UNTRUSTED_STALE_S at least
        self.device_stale = bool(device_stale)      # stale_s x pace (device clock); False: wall seconds
        self.keep_ms = 1000.0 * (float(keep_s) if keep_s is not None else 2.0 * float(H["STALE_MAX_S"]))
        self._store = Jos3JsonlHealth()            # row store + carry rules (no constants duplicated)
        self._lock = threading.RLock()
        self._last: dict[str, dict] = {}           # dev -> {ts, seq, rx, arr, origin, n}
        self._fall_rx: dict[str, float] = {}       # dev -> wall time of the latest fall event
        self._band: dict[str, tuple] = {}          # dev -> (ev 'removed'|'worn', device ts or None, rx, n)
        self._offline: dict[str, int] = {}         # dev -> arrival number of a status online:false
        self._roles: dict[str, str] = {}
        self._n_in = 0                             # arrival counter (orders seeded and streamed messages)
        self.n_telemetry = 0
        self.n_events = 0
        self.n_falls = 0
        self.n_ignored = 0
        self.n_duplicates = 0
        self.n_late = 0
        self.n_resets = 0
        if feed is not None:
            feed.add_listener(self.on_message)

    # ------------------------------------------------------------ ingest (HubFeed listener)
    def on_message(self, msg: dict, rx: Optional[float] = None, origin: str = "sse") -> None:
        rx = self.clock() if rx is None else float(rx)
        typ, dev = msg.get("type"), msg.get("dev")
        if not isinstance(dev, str) or not dev or dev == "hub":
            with self._lock:
                self.n_ignored += 1
            return
        role = msg.get("role") if msg.get("role") in ("armband", "robot") else None
        with self._lock:
            self._n_in += 1
            n = self._n_in
            if role is not None:
                self._roles[dev] = role
            if typ == "telemetry":
                if (role or self._roles.get(dev)) != "armband":
                    self.n_ignored += 1           # robot telemetry (or unknown role): not health
                    return
                self._telemetry(dev, msg, rx, origin, n)
            elif typ == "event":
                if self._roles.get(dev) == "robot":
                    self.n_ignored += 1
                    return
                self.n_events += 1
                ev = msg.get("ev")
                if ev == "fall":
                    self.n_falls += 1
                    self._fall_rx[dev] = max(rx, self._fall_rx.get(dev, -math.inf))
                elif ev in ("removed", "worn"):
                    self._band[dev] = (ev, _msg_ts(msg), rx, n)
            else:
                if typ == "status":               # not health, but online:false (Last Will) = no trusted data
                    if msg.get("online") is False:
                        self._offline[dev] = n
                    elif msg.get("online") is True:
                        self._offline.pop(dev, None)
                self.n_ignored += 1               # status, cmd echoes, env, anything else

    @staticmethod
    def _int_seq(x: Any) -> Optional[int]:
        return x if isinstance(x, int) and not isinstance(x, bool) else None

    def _clock_reset(self, last: dict, ts: int, seq: Any, origin: str) -> bool:
        if last["origin"] == "seed" and origin != "seed":
            return False                          # stream rows buffered behind the seed snapshot: older by design
        if last["ts"] - ts > float(H["STALE_MAX_S"]) * 1000.0:
            return True
        s_new, s_old = self._int_seq(seq), self._int_seq(last["seq"])
        return (origin != "seed" and last["origin"] != "seed" and s_new is not None and s_old is not None
                and s_new < s_old)

    def _reset(self, dev: str, ts: int) -> None:
        self._store.forget(dev)
        self._last.pop(dev, None)
        band = self._band.get(dev)
        if band is not None and band[1] is not None and band[1] > ts:
            del self._band[dev]                   # a band event on the old clock
        self.n_resets += 1

    def _telemetry(self, dev: str, msg: dict, rx: float, origin: str, n: int) -> None:
        ts = _msg_ts(msg)
        last = self._last.get(dev)
        if ts is None:
            ts = (last["ts"] + 1) if last is not None else 0
        seq = msg.get("seq")
        if last is not None:
            if ts == last["ts"] and seq == last["seq"]:
                # the same row twice (seed + stream): keep the OLDER receive time (honest freshness)
                self.n_duplicates += 1
                last["rx"] = min(last["rx"], rx)
                return
            if ts < last["ts"]:
                if self._clock_reset(last, ts, seq, origin):
                    self._reset(dev, ts)          # new device clock epoch: this row is the latest
                else:                             # late row: history for the carry rules only
                    self._store.add(dict(msg, ts=ts, role="armband"))
                    self.n_late += 1
                    return
        row = dict(msg, ts=ts, role="armband")
        self._store.add(row)
        self.n_telemetry += 1
        self._last[dev] = {"ts": ts, "seq": seq, "rx": rx, "arr": self.clock(), "origin": origin, "n": n}
        self._store.drop_before(dev, ts - self.keep_ms)

    # ------------------------------------------------------------ HealthSource API
    def _pace(self, dev: str) -> float:
        if not self.device_stale or self.feed is None:
            return 1.0
        p = _num(self.feed.pace.get(dev))
        return max(1.0, p) if p is not None else 1.0

    def link_up(self) -> bool:
        return self.feed is None or not self.link_check or bool(self.feed.connected)

    def get(self, t: float, worker_id: str = "") -> HealthState:
        dev = self.dev_map.get(worker_id, worker_id)
        now = self.clock()
        link_up = self.link_up()
        pace = self._pace(dev)
        with self._lock:
            frx = self._fall_rx.get(dev)
            fall = frx is not None and now - frx <= self.fall_hold_s
            band = self._band.get(dev)
            last = self._last.get(dev)
            if last is None:
                h = HealthState(t=float(t), risk="unknown", stale_s=NO_DATA_STALE_S, fall=fall)
                if band is not None and band[0] == "removed":
                    h.state = "removed"
                return h
            i = self._store.n_telemetry(dev) - 1
            h = self._store.state_at_row(dev, i, float(t), float(last["ts"]))
            state = h.state
            if band is not None and band[0] == "removed":
                if band[3] > last["n"] or (band[1] is not None and band[1] >= last["ts"]):
                    state = "removed"
            # age at arrival (seed back-dating) + time since, on the device clock
            stale = max(0.0, (last["arr"] - last["rx"]) + max(0.0, now - last["arr"]) * pace)
            if not link_up or self._offline.get(dev, -1) > last["n"]:
                stale = max(stale, UNTRUSTED_STALE_S)
            return dataclasses.replace(h, t=float(t), stale_s=stale, fall=fall, state=state)

    # ------------------------------------------------------------ info
    @property
    def devs(self) -> list[str]:
        with self._lock:
            return sorted(self._last)

    def snapshot(self, t: float = 0.0) -> dict:
        """{dev: HealthState} for every armband seen."""
        return {d: self.get(t, d) for d in self.devs}

    def stats(self) -> dict:
        with self._lock:
            return dict(devs=sorted(self._last), n_telemetry=self.n_telemetry, n_events=self.n_events,
                        n_falls=self.n_falls, n_ignored=self.n_ignored, n_duplicates=self.n_duplicates,
                        n_late=self.n_late, n_resets=self.n_resets, offline=sorted(self._offline),
                        roles=dict(self._roles))


# ====================================================================== HubRecorder
class HubRecorder:
    """Writes every received device message (telemetry / event / status) to JSONL, one object per line,
    as received from the hub (plus the hub's _t / _rx keys) and one bridge key: _bx = bridge receive time
    (wall seconds since the recorder started; back-dated by the age for seeded rows). run_live also writes a
    {"type": "bridge", "ev": "sim_start", "realtime": r, "_bx": ...} marker when the sim starts. A seeded copy
    of a row already written is skipped.

    Two ways to read it back:
      Jos3JsonlHealth(path)  device-clock replay (sim t -> device ts). Faithful only when the device clock ran
                             at wall speed (real boards, hub --speed 1). With --sim --speed 60 a 32 s live run
                             covers ~32 device-minutes, so this replay would show the wrong stretch.
      replay_health(path)    keyed on _bx and the sim_start marker: sim t of the live run -> the rows the
                             bridge had received by then (paced runs, realtime r > 0).
    """

    def __init__(self, path: str, feed: Optional[HubFeed] = None, flush_every: int = 20,
                 clock: Callable[[], float] = time.monotonic):
        self.path = os.fspath(path)
        self.clock = clock
        self._t0 = clock()
        self._f = open(self.path, "w", encoding="utf-8", newline="\n")
        self._lock = threading.Lock()
        self._seen: collections.OrderedDict = collections.OrderedDict()
        self.flush_every = max(1, int(flush_every))
        self.n_written = 0
        self.n_skipped = 0
        if feed is not None:
            feed.add_listener(self.on_message)

    def _write(self, d: dict) -> None:
        self._f.write(json.dumps(d, separators=(",", ":"), allow_nan=False, default=str) + "\n")

    def on_message(self, msg: dict, rx: Optional[float] = None, origin: str = "sse") -> None:
        if msg.get("type") not in ("telemetry", "event", "status"):
            return                                   # cmd echoes / hub env are not device messages
        key = (msg.get("dev"), msg.get("type"), msg.get("ts"), msg.get("seq"), msg.get("ev"))
        bx = round((self.clock() if rx is None else float(rx)) - self._t0, 3)
        with self._lock:
            if self._f is None:
                return
            if key in self._seen and msg.get("seq") is not None:
                self.n_skipped += 1
                return
            self._seen[key] = True
            if len(self._seen) > 512:
                self._seen.popitem(last=False)
            self._write(dict(msg, _bx=bx))
            self.n_written += 1
            if self.n_written % self.flush_every == 0:
                self._f.flush()

    def mark_sim_start(self, realtime: Optional[float]) -> None:
        """Marker line for replay_health: the sim starts now and runs `realtime` sim-s per wall-s."""
        with self._lock:
            if self._f is not None:
                self._write({"type": "bridge", "ev": "sim_start", "realtime": realtime,
                             "_bx": round(self.clock() - self._t0, 3)})
                self._f.flush()

    def close(self) -> None:
        with self._lock:
            if self._f is not None:
                self._f.close()
                self._f = None

    def stats(self) -> dict:
        return dict(path=self.path, n_written=self.n_written, n_skipped=self.n_skipped)


def replay_health(path: str, realtime: Optional[float] = None, dev_map: Optional[dict] = None,
                  **kw) -> Jos3JsonlHealth:
    """Jos3JsonlHealth that replays a HubRecorder file on the LIVE run's time line: every message gets
    ts = (_bx - _bx of the sim_start marker) x realtime x 1000, so get(t) at sim time t sees the rows the bridge
    had received when the live sim was at t (rows from before the start get negative ts). realtime: the
    marker's value unless given (1.0 when neither is known). Device-clock carry rules then run on this time
    line. Files without _bx fall back to the plain device-clock replay. Approximate: the marker is written
    just before sim.run builds the scenario (a few ms early). Not exact for runs without pacing."""
    rows, bx0, r_mark = [], None, None
    with open(os.fspath(path), encoding="utf-8") as f:
        for line in f:
            d = parse_line(line)
            if d is None:
                continue
            if d.get("type") == "bridge" and d.get("ev") == "sim_start":
                if bx0 is None:
                    bx0, r_mark = _num(d.get("_bx")), _num(d.get("realtime"))
                continue
            rows.append(d)
    if not any(_num(d.get("_bx")) is not None for d in rows):
        return Jos3JsonlHealth(path, dev_map=dev_map, **kw)
    r = float(realtime) if realtime is not None else (r_mark if r_mark and r_mark > 0 else 1.0)
    if bx0 is None:
        bx0 = min(_num(d.get("_bx")) for d in rows if _num(d.get("_bx")) is not None)
    h = Jos3JsonlHealth(dev_map=dev_map, **kw)
    for d in rows:
        bx = _num(d.get("_bx"))
        if bx is None:
            continue
        h.add(dict(d, ts=int(round((bx - bx0) * r * 1000.0))))
    if h.ts0_ms is not None:
        h.t0_min = -h.ts0_ms / 60000.0             # so ts_of(t) = t x 1000: sim t 0 = the sim_start marker
    return h


# ====================================================================== HubWarner
def check_vibrate(dev: Any, pattern: Any) -> Optional[str]:
    """Like hub.py check_cmd for 'vibrate' plus the device id rule. -> error text, or None when OK."""
    if not isinstance(dev, str) or not 1 <= len(dev.encode("utf-8", "replace")) <= DEV_ID_MAX_BYTES:
        return "dev must be a device id of 1-%d bytes" % DEV_ID_MAX_BYTES
    if pattern not in VIBE_PATTERNS:
        return "vibrate needs \"pattern\": one of %s" % ", ".join(VIBE_PATTERNS)
    return None


def http_cmd_body(dev: str, pattern: str) -> dict:
    """POST /api/cmd body. Exactly {dev, cmd, pattern}: nothing about positions, ranges or S_p."""
    return {"dev": dev, "cmd": "vibrate", "pattern": pattern}


def mqtt_cmd_payload(pattern: str) -> dict:
    """safedor/v1/<dev>/cmd payload. Exactly {v, type, cmd, pattern}."""
    return {"v": 1, "type": "cmd", "cmd": "vibrate", "pattern": pattern}


class HubWarner:
    """proxsim decisions -> armband vibration through the hub.

    update({vehicle_id: Decision}) once per tick (cheap, never blocks). A Decision with cmd SLOW / STOP and a
    worst_worker gives that worker level SLOW / STOP; a worker's level = max over vehicles. Decisions with no
    worst_worker (pure fail-safe) send nothing and are counted (n_no_worker).

    Send at once when a worker's level rises; while it stays >= SLOW re-send every resend_s (wall); at most
    one command per device per min_gap_s; nothing when it drops (there is no 'stop vibrate' command).
    A sender thread does the I/O with per-device coalescing: one pending command per device, carrying the
    HIGHEST level asked since the last send (a STOP held by min_gap_s is never downgraded to a warning by a
    later SLOW). A pending command is dropped if the worker's level is back to GO when it is due (no
    'danger' buzz after the danger has cleared). Every error (HTTP 404 / 502 / 400, bad reply, connection
    refused, timeout, anything else) is counted and kept in a short history; the sender thread never dies.
    After a failed send the next tick may retry at once (still at most one per min_gap_s), not after resend_s.

    Hub feedback (on_feed, a HubFeed listener) is matched to OUR sends: a hub 'cmd' relay counts only within
    relay_window_s after one of our tries for the same dev + pattern (one relay per try), and an armband
    'vibrate' event counts as an ack only within ack_window_s after such a relay (MQTT: after our publish),
    one ack per send. Dashboard clicks and the armband's own heat-alert buzzes outside those windows are not
    counted (n_vibrate_events counts every vibrate event).

    pattern_map (default SLOW -> 'warning', STOP -> 'danger') uses the armband's existing patterns, which it
    also plays for its own heat alerts: the worker cannot tell a proximity warning from a heat warning.
    HUB-BRIDGE.md proposes a dedicated 'proximity' pattern to the armband-system owner.
    """

    def __init__(self, hub: str = "http://127.0.0.1:8080", transport: str = "http",
                 publish: Optional[Callable[[str, str, int], bool]] = None, dev_map: Optional[dict] = None,
                 pattern_map: Optional[dict] = None, resend_s: float = 4.0, min_gap_s: float = 1.0,
                 timeout: float = 1.0, dry_run: bool = False, clock: Callable[[], float] = time.monotonic,
                 history: int = 50, topic_root: str = TOPIC_ROOT, autostart: bool = True,
                 relay_window_s: float = 1.0, ack_window_s: float = 1.0):
        if transport not in ("http", "mqtt"):
            raise ValueError("transport must be 'http' or 'mqtt'")
        if transport == "mqtt" and publish is None and not dry_run:
            raise ValueError("mqtt transport needs publish(topic, payload, qos) (e.g. HubFeed.publish)")
        pm = dict(DEFAULT_PATTERNS)
        pm.update(pattern_map or {})
        for k, p in pm.items():
            if k not in ("SLOW", "STOP"):
                raise ValueError("pattern_map keys are SLOW and STOP, got %r" % k)
            if p not in VIBE_PATTERNS:
                raise ValueError("pattern %r is not one the armband plays (%s)" % (p, ", ".join(VIBE_PATTERNS)))
        self.pattern_map = pm
        self.hub = hub.rstrip("/")
        self.transport = transport
        self.publish = publish
        self.dev_map = dict(dev_map or {})
        self.resend_s, self.min_gap_s = float(resend_s), float(min_gap_s)
        self.timeout = float(timeout)
        self.dry_run = bool(dry_run)
        self.clock = clock
        self.topic_root = topic_root
        self._cv = threading.Condition()
        self._level: dict[str, int] = {}
        self._last_req: dict[str, float] = {}
        self._last_try: dict[str, float] = {}
        self._pending: dict[str, dict] = {}
        self._peak: dict[str, int] = {}             # dev -> highest rank asked since the last send
        self._retry: set = set()                   # devs whose last send failed (retry on the next tick)
        self.relay_window_s = float(relay_window_s)
        self.ack_window_s = float(ack_window_s)
        self._inflight: collections.deque = collections.deque(maxlen=64)   # our tries, for relay / ack matching
        self._busy = False
        self._closing = False
        self._drop = False
        self.history: collections.deque = collections.deque(maxlen=int(history))
        self.errors: collections.deque = collections.deque(maxlen=int(history))
        self.codes: collections.Counter = collections.Counter()
        self.n_ticks = 0
        self.n_alert_decisions = 0
        self.n_no_worker = 0
        self.n_requests = 0
        self.n_coalesced = 0
        self.n_sent = 0
        self.n_failed = 0
        self.n_invalid = 0
        self.n_dry = 0
        self.n_dropped = 0
        self.n_dropped_go = 0
        self.n_retries = 0
        self.n_send_errors = 0
        self.n_relayed = 0
        self.n_relay_failed = 0
        self.n_vibrate_events = 0
        self.n_acked = 0
        self.max_update_s = 0.0
        self._thread: Optional[threading.Thread] = None
        if autostart:
            self.start()

    def start(self) -> "HubWarner":
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="hub-warner", daemon=True)
            self._thread.start()
        return self

    # ------------------------------------------------------------ sim side (never blocks)
    def update(self, decisions: dict, t: Optional[float] = None) -> None:
        t0 = time.perf_counter()
        now = self.clock()
        levels: dict[str, tuple[int, str, str]] = {}
        n_alert = n_nw = 0
        for vid, dec in (decisions or {}).items():
            rank = CMD_RANK.get(getattr(dec, "cmd", "GO"), 0)
            if rank == 0:
                continue
            n_alert += 1
            w = getattr(dec, "worst_worker", None)
            if not w:
                n_nw += 1
                continue
            dev = self.dev_map.get(w, w)
            if rank > levels.get(dev, (0, "", ""))[0]:
                levels[dev] = (rank, w, vid)
        notify = False
        with self._cv:
            self.n_ticks += 1
            self.n_alert_decisions += n_alert
            self.n_no_worker += n_nw
            for dev in set(self._level) | set(levels):
                rank, w, vid = levels.get(dev, (0, None, None))
                prev = self._level.get(dev, 0)
                self._level[dev] = rank
                if rank == 0:
                    self._retry.discard(dev)
                    continue                      # dropped to GO: no command exists for that
                if rank > prev:
                    self._retry.discard(dev)
                    notify = self._enqueue(dev, rank, w, vid, now, "rise", t) or notify
                elif dev in self._retry and dev not in self._pending:
                    self._retry.discard(dev)
                    self.n_retries += 1
                    notify = self._enqueue(dev, rank, w, vid, now, "retry", t) or notify
                elif now - self._last_req.get(dev, -math.inf) >= self.resend_s:
                    notify = self._enqueue(dev, rank, w, vid, now, "resend", t) or notify
            if notify:
                self._cv.notify_all()
        self.max_update_s = max(self.max_update_s, time.perf_counter() - t0)

    def _enqueue(self, dev, rank, worker, vid, now, why, t) -> bool:
        rank = max(rank, self._peak.get(dev, 0))   # never downgrade what is still owed since the last send
        self._peak[dev] = rank
        cmd = "STOP" if rank >= 2 else "SLOW"
        if dev in self._pending:
            self.n_coalesced += 1
        self._pending[dev] = dict(dev=dev, pattern=self.pattern_map[cmd], cmd=cmd, worker=worker,
                                  vehicle=vid, t_req=now, why=why, sim_t=t)
        self._last_req[dev] = now
        self.n_requests += 1
        return True

    # ------------------------------------------------------------ sender thread
    def _run(self) -> None:
        while True:
            with self._cv:
                job = None
                while job is None:
                    if self._closing and not self._pending:
                        return
                    now = self.clock()
                    pick, due = None, math.inf
                    for dev in self._pending:
                        d = self._last_try.get(dev, -math.inf) + self.min_gap_s
                        if d < due:
                            pick, due = dev, d
                    if pick is not None and due <= now:
                        job = self._pending.pop(pick)
                        self._peak.pop(pick, None)
                        if self._level.get(pick, 0) == 0:
                            self.n_dropped_go += 1    # back to GO before it was due: no stale buzz
                            job = None
                            continue
                        self._last_try[pick] = now
                        self._busy = True
                        break
                    if self._closing and self._drop:
                        self.n_dropped += len(self._pending)
                        self._pending.clear()
                        return
                    self._cv.wait(0.02 if pick is not None else 0.5)
            try:
                self._send(job)
            except Exception as e:  # noqa: BLE001  the sender thread must never die
                with self._cv:
                    self.n_send_errors += 1
                    self.n_failed += 1
                    rec = dict(wall=self.clock(), dev=job["dev"], pattern=job["pattern"], cmd=job["cmd"],
                               why=job["why"], sim_t=job["sim_t"], ok=False,
                               status="%s: %s" % (type(e).__name__, e))
                    self.codes[rec["status"].split(":")[0]] += 1
                    self.errors.append(rec)
                    self.history.append(rec)
                    self._failed(job)
            finally:
                with self._cv:
                    self._busy = False
                    self._cv.notify_all()

    def _send(self, job: dict) -> None:
        dev, pattern = job["dev"], job["pattern"]
        rec = dict(wall=self.clock(), dev=dev, pattern=pattern, cmd=job["cmd"], why=job["why"],
                   sim_t=job["sim_t"], worker=job["worker"], vehicle=job["vehicle"])
        err = check_vibrate(dev, pattern)
        if err:
            ok, status = False, "invalid: " + err
            with self._cv:
                self.n_invalid += 1
        elif self.dry_run:
            ok, status = True, "dry_run"
            body = http_cmd_body(dev, pattern) if self.transport == "http" else mqtt_cmd_payload(pattern)
            rec["body"] = body
            with self._cv:
                self.n_dry += 1
        elif self.transport == "http":
            entry = self._mark_tried(dev, pattern)   # before the POST: the hub's relay echo may beat the reply
            ok, status = self._post(http_cmd_body(dev, pattern))
            with self._cv:
                entry.update(ok=ok, status=status)
        else:
            entry = self._mark_tried(dev, pattern)
            try:
                ok = bool(self.publish("%s/%s/cmd" % (self.topic_root, dev),
                                       json.dumps(mqtt_cmd_payload(pattern), separators=(",", ":")), 1))
                status = "published" if ok else "publish failed"
            except Exception as e:  # noqa: BLE001
                ok, status = False, "%s: %s" % (type(e).__name__, e)
            with self._cv:
                entry.update(ok=ok, status=status, t_ok=self.clock() if ok else None)
        rec.update(ok=ok, status=status)
        with self._cv:
            self.codes[str(status)] += 1
            if ok and not self.dry_run:
                self.n_sent += 1
            elif not ok:
                self.n_failed += 1
                self.errors.append(rec)
                if not str(status).startswith("invalid"):
                    self._failed(job)
            self.history.append(rec)

    def _failed(self, job: dict) -> None:
        """(under _cv) A send failed: keep its level owed and let the next tick retry (min_gap_s still holds)."""
        dev = job["dev"]
        rank = 2 if job["cmd"] == "STOP" else 1
        if self._level.get(dev, 0) > 0:
            self._peak[dev] = max(self._peak.get(dev, 0), rank)
            self._retry.add(dev)

    def _mark_tried(self, dev: str, pattern: str) -> dict:
        entry = dict(dev=dev, pattern=pattern, t_try=self.clock(), ok=None, status=None, t_ok=None,
                     relayed=None, acked=False)
        with self._cv:
            self._inflight.append(entry)
        return entry

    def _post(self, body: dict) -> tuple[bool, Any]:
        data = json.dumps(body, separators=(",", ":")).encode("utf-8")
        req = urllib.request.Request(self.hub + "/api/cmd", data=data, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with _CMD_OPENER.open(req, timeout=self.timeout) as r:
                code = r.status
                text = r.read(4096)
            try:
                ok = bool(json.loads(text.decode("utf-8")).get("ok", code == 200))
            except (ValueError, AttributeError):
                ok = code == 200
            return (code == 200 and ok), code
        except urllib.error.HTTPError as e:
            return False, e.code
        except (urllib.error.URLError, OSError, ValueError) as e:
            reason = getattr(e, "reason", e)
            if isinstance(reason, (socket.timeout, TimeoutError)) or isinstance(e, (socket.timeout, TimeoutError)):
                return False, "timeout"
            if isinstance(reason, ConnectionRefusedError):
                return False, "connection refused"
            return False, "%s: %s" % (type(reason).__name__, reason)
        except Exception as e:  # noqa: BLE001  http.client.HTTPException (BadStatusLine, ...) and the rest
            return False, "%s: %s" % (type(e).__name__, str(e)[:80])

    # ------------------------------------------------------------ hub feedback (HubFeed listener)
    def on_feed(self, msg: dict, rx: Optional[float] = None, origin: str = "sse") -> None:
        """Matches hub relays ('cmd' broadcasts, sent true/false) and armband 'vibrate' events to OUR sends
        (see the class doc: time windows, one relay per try, one ack per send). rx: HubFeed clock; the windows
        use this warner's clock (both time.monotonic by default)."""
        dev = msg.get("dev")
        typ = msg.get("type")
        now = self.clock()
        with self._cv:
            if typ == "event" and msg.get("ev") == "vibrate":
                self.n_vibrate_events += 1
            if not self._inflight:
                return
            if typ == "cmd" and msg.get("origin") == "manual":
                c = msg.get("cmd") if isinstance(msg.get("cmd"), dict) else {}
                if c.get("cmd") != "vibrate":
                    return
                for e in self._inflight:
                    if e["ok"] is not False or isinstance(e["status"], int):
                        win = max(self.relay_window_s, self.timeout + 0.25)   # in flight, or the hub answered
                    elif e["status"] == "timeout":
                        win = self.timeout + 0.25          # a slow hub may still relay, but only while we waited
                    else:
                        continue                           # refused / bad reply: the hub never took it
                    if (e["dev"] == dev and e["pattern"] == c.get("pattern") and e["relayed"] is None
                            and -0.05 <= now - e["t_try"] <= win):
                        if msg.get("sent") is True:
                            e["relayed"] = now
                            self.n_relayed += 1
                        else:
                            e["relayed"] = False
                            self.n_relay_failed += 1
                        return
            elif typ == "event" and msg.get("ev") == "vibrate":
                for e in self._inflight:
                    if e["dev"] != dev or e["pattern"] != msg.get("detail") or e["acked"]:
                        continue
                    t_ref = e["relayed"] if isinstance(e["relayed"], float) else (
                        e["t_ok"] if self.transport == "mqtt" else None)
                    if t_ref is not None and -0.05 <= now - t_ref <= self.ack_window_s:
                        e["acked"] = True
                        self.n_acked += 1
                        return

    # ------------------------------------------------------------ end
    def close(self, drain: bool = True, timeout: float = 2.0) -> bool:
        """Stop the sender. drain=True first sends what is pending (up to timeout). -> thread ended."""
        with self._cv:
            self._closing = True
            self._drop = not drain
            self._cv.notify_all()
        if self._thread is None:
            return True
        self._thread.join(timeout)
        if self._thread.is_alive():
            with self._cv:
                self._drop = True
                self._cv.notify_all()
            self._thread.join(self.timeout + 0.5)
        return not self._thread.is_alive()

    def stats(self) -> dict:
        with self._cv:
            return dict(transport=self.transport, dry_run=self.dry_run, n_ticks=self.n_ticks,
                        n_alert_decisions=self.n_alert_decisions, n_no_worker=self.n_no_worker,
                        n_requests=self.n_requests, n_coalesced=self.n_coalesced, n_sent=self.n_sent,
                        n_failed=self.n_failed, n_invalid=self.n_invalid, n_dry=self.n_dry,
                        n_dropped=self.n_dropped, n_dropped_go=self.n_dropped_go, n_retries=self.n_retries,
                        n_send_errors=self.n_send_errors, n_pending=len(self._pending), codes=dict(self.codes),
                        n_relayed=self.n_relayed, n_relay_failed=self.n_relay_failed,
                        n_vibrate_events=self.n_vibrate_events, n_acked=self.n_acked,
                        max_update_ms=round(self.max_update_s * 1000.0, 3),
                        errors=[dict(e) for e in self.errors][-10:],
                        history=[dict(h) for h in self.history][-10:])


# ====================================================================== run_live
class _LiveStats:
    """Per-tick facts for the end summary (first STOP, min S_p margin, what health the sim used)."""

    def __init__(self, sample_every_s: float = 1.0):
        self.first_stop_t: Optional[float] = None
        self.first_slow_t: Optional[float] = None
        self.min_margin: Optional[float] = None
        self.min_margin_at: Optional[tuple] = None
        self.n_ticks = 0
        self.n_failsafe = 0
        self.sample_every_s = sample_every_s
        self._next_sample = 0.0
        self.samples: list = []
        self.health: dict = {}

    def update(self, t: float, decs: dict, hs: dict) -> None:
        self.n_ticks += 1
        for vid, d in decs.items():
            if d.cmd == "STOP" and self.first_stop_t is None:
                self.first_stop_t = float(t)
            if d.cmd == "SLOW" and self.first_slow_t is None:
                self.first_slow_t = float(t)
            if not d.heartbeat_ok:
                self.n_failsafe += 1
            if math.isfinite(d.r) and math.isfinite(d.S_p):
                m = float(d.r - d.S_p)
                if self.min_margin is None or m < self.min_margin:
                    self.min_margin, self.min_margin_at = m, (round(float(t), 2), vid, d.worst_worker)
        for wid, h in hs.items():
            s = self.health.setdefault(wid, dict(n=0, fresh=0, max_stale_s=0.0, max_psi=None, max_core=None,
                                                 risks=collections.Counter(), first=None, last=None, falls=0))
            s["n"] += 1
            if h.stale_s <= float(H["STALE_MAX_S"]):
                s["fresh"] += 1
            if h.stale_s < NO_DATA_STALE_S:
                s["max_stale_s"] = max(s["max_stale_s"], h.stale_s)
            if h.psi is not None:
                s["max_psi"] = h.psi if s["max_psi"] is None else max(s["max_psi"], h.psi)
            if h.core is not None:
                s["max_core"] = h.core if s["max_core"] is None else max(s["max_core"], h.core)
            s["risks"][h.risk] += 1
            s["falls"] += int(h.fall)
            row = _hrow(h)
            if s["first"] is None:
                s["first"] = row
            s["last"] = row
        if t >= self._next_sample:
            self._next_sample = t + self.sample_every_s
            for wid, h in hs.items():
                self.samples.append(dict(t=round(float(t), 2), worker=wid, **_hrow(h)))

    def to_dict(self) -> dict:
        health = {}
        for wid, s in self.health.items():
            d = dict(s)
            d["risks"] = dict(s["risks"])
            health[wid] = d
        return dict(n_ticks=self.n_ticks, first_stop_t=self.first_stop_t, first_slow_t=self.first_slow_t,
                    min_margin_m=self.min_margin, min_margin_at=self.min_margin_at,
                    n_failsafe_decisions=self.n_failsafe, health=health, samples=self.samples[-120:])


def _hrow(h: HealthState) -> dict:
    stale = None if h.stale_s >= NO_DATA_STALE_S else round(h.stale_s, 2)
    return dict(risk=h.risk, psi=h.psi, core=h.core, hr=h.hr, state=h.state, fall=h.fall, stale_s=stale,
                k_total=round(envelope(h).k_total, 3))


def run_live(name: Any = "crossing", hub: str = "http://127.0.0.1:8080", transport: str = "sse",
             dev_map: Optional[dict] = None, realtime: Optional[float] = 1.0, warn: bool = True,
             dry_run: bool = False, record: Optional[str] = None, mqtt: Optional[str] = None,
             mqtt_client_factory: Optional[Callable[[], Any]] = None, warn_via: Optional[str] = None,
             feed_kw: Optional[dict] = None, warner_kw: Optional[dict] = None, health_kw: Optional[dict] = None,
             wait_s: float = 5.0, linger_s: float = 1.0, stop_event: Any = None, on_tick: Any = None,
             **run_kw) -> tuple:
    """Run a proxsim scenario with live health from the hub and (optionally) armband warnings.

    Returns (Log, stats). Health comes from HubHealth (dev_map worker -> dev, default identity). Waits up to
    wait_s for the first armband telemetry (if none comes, health stays 'unknown' / stale: worst-case
    radius). linger_s keeps the feed open after the run so hub relays / armband answers are counted.
    run_kw go to sim.run (seed, tech, duration, safety, lean, ...). Threads are stopped in finally.
    """
    from .sim import run   # local import: sim imports jos3_bridge, keep module import light

    feed = HubFeed(hub, transport=transport, mqtt=mqtt, mqtt_client_factory=mqtt_client_factory,
                   **(feed_kw or {}))
    health = HubHealth(feed, dev_map=dev_map, **(health_kw or {}))
    recorder = HubRecorder(record, feed) if record else None
    warner = None
    live = _LiveStats()
    stats: dict = {}
    log = None
    try:
        if warn:
            via = warn_via or ("mqtt" if transport == "mqtt" else "http")
            warner = HubWarner(hub, transport=via, publish=feed.publish if via == "mqtt" else None,
                               dev_map=dev_map, dry_run=dry_run, **(warner_kw or {}))
            feed.add_listener(warner.on_feed)
        feed.start()
        t_end = time.monotonic() + max(0.0, float(wait_s))
        while time.monotonic() < t_end and not health.devs:
            if stop_event is not None and stop_event.is_set():
                break
            time.sleep(0.05)

        def tick(t, decs, hs):
            if warner is not None:
                warner.update(decs, t)
            live.update(t, decs, hs)
            if on_tick is not None:
                on_tick(t, decs, hs)

        if recorder is not None:
            recorder.mark_sim_start(realtime)
        log = run(name, health=health, on_tick=tick, realtime=realtime, stop_event=stop_event, **run_kw)
        if linger_s > 0:
            if warner is not None:
                t_end = time.monotonic() + float(linger_s)
                while time.monotonic() < t_end:
                    st = warner.stats()
                    if st["n_pending"] == 0 and (st["n_sent"] == 0 or st["n_relayed"] >= st["n_sent"]):
                        break
                    time.sleep(0.05)
            else:
                time.sleep(min(float(linger_s), 0.2))
    finally:
        if warner is not None:
            warner.close(drain=True, timeout=2.0)
        feed_ended = feed.stop()
        if recorder is not None:
            recorder.close()
        stats = dict(feed=feed.stats(), feed_thread_ended=feed_ended, health=health.stats(),
                     warner=warner.stats() if warner is not None else None,
                     recorder=recorder.stats() if recorder is not None else None,
                     live=live.to_dict(), hub=hub, transport=transport,
                     stopped_early=bool(log is not None and log.extra.get("stopped_early")))
    return log, stats


# ====================================================================== CLI
def _fmt(x, nd=2, unit=""):
    if x is None:
        return "-"
    if isinstance(x, float):
        return ("%." + str(nd) + "f%s") % (x, unit)
    return "%s%s" % (x, unit)


def _probe(feed: HubFeed, health: HubHealth, seconds: float, stop: threading.Event, out=sys.stdout) -> None:
    t_end = time.monotonic() + seconds
    while not stop.is_set() and time.monotonic() < t_end:
        stop.wait(1.0)
        snap = health.snapshot()
        st = feed.stats()
        print("[probe] connected=%s msgs=%d reconnects=%d%s" % (
            st["connected"], st["n_msgs"], st["n_reconnects"],
            (" last_error=%s" % st["last_error"]) if st["last_error"] else ""), file=out)
        if not snap:
            print("  (no armband telemetry yet)", file=out)
        for dev, h in snap.items():
            env = envelope(h)
            print("  %-10s risk=%-7s psi=%s core=%s hr=%s state=%s fall=%s stale=%ss k_total=%.2f" % (
                dev, h.risk, _fmt(h.psi, 1), _fmt(h.core, 2), _fmt(h.hr, 0), h.state, "yes" if h.fall else "no",
                _fmt(h.stale_s, 1), env.k_total), file=out)
        out.flush()


def _summary(log, stats: dict, out=sys.stdout) -> None:
    f, w, lv = stats["feed"], stats.get("warner"), stats["live"]
    print("---- hub bridge summary (simulation and demo only, not safety-certified) ----", file=out)
    if log is not None:
        print("scenario %s: %d ticks, sim %.2f s%s" % (log.name, len(log.t), float(log.t[-1]) if len(log.t) else 0.0,
                                                      " (stopped early)" if stats.get("stopped_early") else ""),
              file=out)
    print("feed %s: msgs %d, bad %d, reconnects %d, connect errors %d, seeded %d%s" % (
        f["transport"], f["n_msgs"], f["n_bad"], f["n_reconnects"], f["n_connect_errors"], f["n_seeded"],
        (", last error: %s" % f["last_error"]) if f["last_error"] else ""), file=out)
    for wid, s in lv["health"].items():
        last = s["last"] or {}
        print("health %s: fresh %d/%d ticks, max stale %.1f s, max psi %s, max core %s, risks %s, last %s" % (
            wid, s["fresh"], s["n"], s["max_stale_s"], _fmt(s["max_psi"], 1), _fmt(s["max_core"], 2),
            s["risks"], {k: last.get(k) for k in ("risk", "psi", "core", "state", "k_total")}), file=out)
    if w is not None:
        print("warnings%s: requested %d, sent %d, failed %d, coalesced %d, no-worker decisions %d, codes %s, "
              "hub relayed %d of ours, armband answered %d of ours (all vibrate events %d, incl. its own "
              "heat alerts)" % (
                  " (dry run)" if w["dry_run"] else "", w["n_requests"], w["n_sent"] + w["n_dry"], w["n_failed"],
                  w["n_coalesced"], w["n_no_worker"], w["codes"], w["n_relayed"], w["n_acked"],
                  w["n_vibrate_events"]), file=out)
    print("first STOP %s s, first SLOW %s s, min S_p margin (r - S_p) %s m at %s" % (
        _fmt(lv["first_stop_t"]), _fmt(lv["first_slow_t"]), _fmt(lv["min_margin_m"]), lv["min_margin_at"]),
        file=out)
    out.flush()


def parse_args(argv=None):
    p = argparse.ArgumentParser(prog="python -m proxsim.hub_bridge",
                                description="Live bridge proxsim <-> SafeDor hub (simulation and demo only, "
                                            "not safety-certified).")
    p.add_argument("--hub", default="http://127.0.0.1:8080", help="hub URL (SSE + POST /api/cmd)")
    p.add_argument("--mqtt", metavar="HOST:PORT", help="read devices and send commands over MQTT instead")
    p.add_argument("--scenario", default="crossing")
    p.add_argument("--realtime", type=float, default=1.0, help="sim seconds per wall second (0 = as fast as possible)")
    p.add_argument("--duration", type=float, default=None, help="sim seconds (default: the scenario's)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--map", action="append", default=[], metavar="WORKER=DEV", help="worker id -> hub device id")
    p.add_argument("--dry-run", action="store_true", help="record the warnings, send nothing")
    p.add_argument("--no-warn", action="store_true", help="health only, no vibrate commands")
    p.add_argument("--record", metavar="FILE.jsonl", help="write every device message to JSONL")
    p.add_argument("--probe", type=float, metavar="SECONDS", default=None,
                   help="no sim, no commands: print each armband's latest health once per second")
    p.add_argument("--wait", type=float, default=5.0, help="seconds to wait for the first armband telemetry")
    p.add_argument("--json", action="store_true", help="also print the stats as JSON")
    return p.parse_args(argv)


def main(argv=None) -> int:
    a = parse_args(argv)
    dev_map = {}
    for item in a.map:
        w, sep, d = item.partition("=")
        if not sep or not w or not d:
            print("--map needs WORKER=DEV, got %r" % item, file=sys.stderr)
            return 2
        dev_map[w] = d
    transport = "mqtt" if a.mqtt else "sse"
    stop = threading.Event()
    sigs = [signal.SIGINT] + ([signal.SIGBREAK] if hasattr(signal, "SIGBREAK") else [])
    old = {sg: signal.getsignal(sg) for sg in sigs}

    def on_sigint(signum, frame):
        if stop.is_set():
            raise KeyboardInterrupt
        print("\nstopping ... (Ctrl+C again to abort)", file=sys.stderr)
        stop.set()

    for sg in sigs:                          # Ctrl+C (and Ctrl+Break on Windows): stop cleanly, print the summary
        signal.signal(sg, on_sigint)
    try:
        if a.probe is not None:
            feed = HubFeed(a.hub, transport=transport, mqtt=a.mqtt)
            health = HubHealth(feed, dev_map=dev_map)
            rec = HubRecorder(a.record, feed) if a.record else None
            try:
                feed.start()
            except RuntimeError as e:
                print(str(e), file=sys.stderr)
                return 2
            try:
                _probe(feed, health, a.probe, stop)
            finally:
                feed.stop()
                if rec is not None:
                    rec.close()
            return 0
        kw = {}
        if a.duration is not None:
            kw["duration"] = a.duration
        try:
            log, stats = run_live(a.scenario, hub=a.hub, transport=transport, mqtt=a.mqtt, dev_map=dev_map,
                                  realtime=a.realtime if a.realtime > 0 else None, warn=not a.no_warn,
                                  dry_run=a.dry_run, record=a.record, wait_s=a.wait, stop_event=stop,
                                  seed=a.seed, lean=True, **kw)
        except RuntimeError as e:
            print(str(e), file=sys.stderr)
            return 2
        _summary(log, stats)
        if a.json:
            print(json.dumps(stats, default=str, indent=1))
        return 0
    finally:
        for sg, h in old.items():
            signal.signal(sg, h)


if __name__ == "__main__":
    sys.exit(main())
