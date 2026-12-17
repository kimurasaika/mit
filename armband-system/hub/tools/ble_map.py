#!/usr/bin/env python3
"""SafeFlow BLE room map. Run from armband-system/hub:
  python tools/ble_map.py --sim
  python tools/ble_map.py --lan --dev arm-fab0
  python tools/ble_map.py --no-scan --room data/room.json --hub ""
Open http://127.0.0.1:8098/ locally. Use --mqtt only after stopping other pos senders.
Positions are approximate. Only --publish exports a snapshot, without trail or dwell.
"""
import argparse
import asyncio
import hmac
import html
import json
import math
import mimetypes
import os
from pathlib import Path
import random
import re
import secrets
import shutil
from http.client import HTTPException
import socket
from statistics import median
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, quote
from urllib.request import urlopen

import ble_range as br

TOOLS = Path(__file__).resolve().parent
ORIGINS = ("http://localhost:8081", "http://127.0.0.1:8081")
ACTIVITY = ("pose", "task", "act_lvl", "work_task", "pos_moving")


def check(ok, message):
    if not ok:
        raise ValueError(message)


def number(v):
    return type(v) in (int, float) and math.isfinite(v)


def ident(v):
    return isinstance(v, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,23}", v)


def inside(x, y, polygon):
    hit = False
    a, b = polygon[-1]
    for c, d in polygon:
        if (min(a, c) <= x <= max(a, c) and min(b, d) <= y <= max(b, d)
                and abs((x-a)*(d-b) - (y-b)*(c-a)) < 1e-9):
            return True
        if (b > y) != (d > y) and x < a + (y-b)*(c-a)/(d-b):
            hit = not hit
        a, b = c, d
    return hit


def validate(room):
    check(isinstance(room, dict) and type(room.get("v")) is int and room["v"] == 1
          and room.get("units") == "m" and room.get("origin") == "top-left", "expected v1, m, top-left")
    check(isinstance(room.get("name"), str) and isinstance(room.get("scale_note"), str),
          "room name and scale_note required")
    for key in ("width", "height"):
        check(number(room.get(key)) and 0 < room[key] <= 100, key + " must be in (0,100]")
    w, h = room["width"], room["height"]

    def point(p):
        check(isinstance(p, list) and len(p) == 2 and all(map(number, p))
              and -.01 <= p[0] <= w+.01 and -.01 <= p[1] <= h+.01, "invalid room point")

    def polygon(poly):
        check(isinstance(poly, list) and len(poly) >= 3, "polygon needs 3 points")
        for p in poly:
            point(p)

    polygon(room.get("outline"))
    for group in ("walls", "doors", "zones", "obstacles"):
        check(isinstance(room.get(group), list), "invalid " + group)
        for item in room[group]:
            if group == "walls":
                check(isinstance(item, list) and len(item) == 2, "invalid wall")
                for p in item:
                    point(p)
                continue
            check(isinstance(item, dict), "invalid " + group)
            if group == "doors":
                point(item.get("at"))
                check(number(item.get("width")) and item["width"] > 0, "invalid door width")
            else:
                check(isinstance(item.get("name"), str), "missing name")
                polygon(item.get("polygon"))
                if group == "zones":
                    check(item.get("kind") in ("work", "rest", "walkway", "storage", "hazard", "other"),
                          "invalid zone kind")
    check(isinstance(room.get("poles"), dict), "invalid poles")
    for key, pole in room["poles"].items():
        check(ident(key) and isinstance(pole, dict) and isinstance(pole.get("label"), str)
              and len(pole["label"]) <= 40, "invalid pole id or label")
        point([pole.get("x"), pole.get("y")])
        check(inside(pole["x"], pole["y"], room["outline"]), "pole outside outline")
    if "image" in room:
        im = room["image"]
        check(isinstance(im, dict) and isinstance(im.get("src"), str)
              and re.fullmatch(r"[\w .-]+\.(png|jpe?g|webp)", im["src"], re.I)
              and all(number(im.get(k)) for k in ("opacity", "x", "y", "width", "height"))
              and im["width"] > 0 and im["height"] > 0 and 0 <= im["opacity"] <= 1, "invalid image")
    # A room can be echoed, served publicly or saved. Reject nested credentials too.
    check('"token":' not in json.dumps(room, separators=(",", ":")), "unexpected room token")
    return room


def validate_report(body):
    check(type(body.get("v")) is int and body["v"] == 1 and ident(body.get("pole"))
          and body.get("kind") in ("pc", "phone") and isinstance(body.get("label"), str)
          and len(body["label"]) <= 40, "invalid pole report")
    rows = body.get("readings")
    check(isinstance(rows, list) and len(rows) <= 16, "expected 0..16 readings")
    for r in rows:
        check(isinstance(r, dict) and ident(r.get("dev"))
              and all(number(r.get(k)) for k in ("rssi", "d", "A", "nexp"))
              and -127 <= r["rssi"] <= 0 and 0 <= r["d"] <= 200 and 1.4 <= r["nexp"] <= 4.5
              and type(r.get("n")) is int and r["n"] >= 1 and isinstance(r.get("calibrated"), bool),
              "invalid band reading")


def normal(values, fallback):
    total = sum(values)
    return [x / total for x in values] if total > 1e-200 else fallback


class Grid:
    """Shared room geometry. Beliefs and history belong to individual tracks."""
    def __init__(self, room):
        w, h = room["width"], room["height"]
        cell = .25
        while math.ceil(w/cell) * math.ceil(h/cell) > 20000:
            cell += .01
        self.cell = cell
        self.cols, self.rows = math.ceil(w/cell), math.ceil(h/cell)
        self.points = [((i+.5)*w/self.cols, (j+.5)*h/self.rows)
                       for j in range(self.rows) for i in range(self.cols)]
        self.outline = room["outline"]
        self.mask = [1 if inside(x, y, self.outline) else 1e-6 for x, y in self.points]
        check(1 in self.mask, "outline has no usable grid cells")
        self.uniform = normal(self.mask, [])
        self.w, self.h = math.ceil(w), math.ceil(h)

    def predict(self, belief, dt):
        sigma = max(.3, min(3, dt)) / self.cell
        # Separable Gaussian, clipped at the room bounds.
        for stride, size in ((1, self.cols), (self.cols, self.rows)):
            radius = min(size-1, math.ceil(3*sigma))
            kernels = [[(k*stride, math.exp(-.5*(k/sigma)**2))
                        for k in range(max(-i, -radius), min(size-i, radius+1))] for i in range(size)]
            belief = [sum(belief[i+k]*weight for k, weight in kernels[(i//stride) % size])
                      for i in range(len(belief))]
        masked = normal([v*m for v, m in zip(belief, self.mask)], self.uniform)
        return [.99*v + .01*u for v, u in zip(masked, self.uniform)]

    def estimate(self, belief, measures):
        for pole, row in measures:
            scale = 10*row["nexp"] / (6 if row["calibrated"] else 9)
            px, py, d = pole["x"], pole["y"], max(.3, row["d"])
            belief = [v * math.exp(-.2*(scale*math.log10(max(.3, math.hypot(x-px, y-py))/d))**2)
                      for v, (x, y) in zip(belief, self.points)]
        belief = normal(belief, self.uniform)
        x, y = (sum(v*p[k] for v, p in zip(belief, self.points)) for k in (0, 1))
        # A concave room can exclude its own centroid.
        if not inside(round(x, 2), round(y, 2), self.outline):
            x, y = min((p for p, m in zip(self.points, self.mask) if m == 1),
                       key=lambda p: math.dist(p, (x, y)))
        var = sum(v*((a-x)**2 + (b-y)**2) for v, (a, b) in zip(belief, self.points))
        return belief, round(x, 2), round(y, 2), round(math.sqrt(var), 2)


class Track:
    def __init__(self, grid):
        self.grid = grid
        self.belief = grid.uniform
        self.last = self.source = None
        self.history, self.trail = [], []
        self.counts = [0]*(grid.w*grid.h)

    def motion(self, now, source, point):
        if source != self.source or not point or (self.history and now-self.history[-1][0] > 2):
            self.history.clear()
        self.source = source
        if point:
            self.history.append((now, *point))
        self.history = [p for p in self.history if now-p[0] <= 10]
        med = [tuple(map(median, zip(*self.history[i:i+3]))) for i in range(len(self.history)-2)]
        if not med:
            return None, None
        spread = max(math.dist(a[1:], b[1:]) for a in med for b in med)
        speed = None
        if len(med) >= 4:
            speed = round(math.dist(med[-4][1:], med[-1][1:]) / (med[-1][0]-med[-4][0]), 2)
        return spread >= 1.5, speed

    def update(self, now, rings, measures):
        g = self.grid
        if self.last is not None:
            self.belief = g.predict(self.belief, now-self.last) if rings else g.uniform
        self.last = now
        mode = "2d" if len(rings) >= 2 else "ring" if rings else "none"
        x = y = r = point = None
        if rings:
            self.belief, a, b, radius = g.estimate(self.belief, measures)
            if mode == "2d":
                x, y, r = a, b, radius
                point = (x, y)
                self.trail.insert(0, (x, y, now))
                if r <= 2.5:
                    self.counts[min(g.h-1, int(y))*g.w + min(g.w-1, int(x))] += 1
            else:
                point = (rings[0]["d"],)
        moving, speed = self.motion(now, rings[0]["pole"] if mode == "ring" else None, point)
        self.trail = [p for p in self.trail if now-p[2] < 120]
        return dict(mode=mode, x=x, y=y, r=r, moving=moving, speed_mps=speed, rings=rings,
                    trail=[[a, b, round(t-now, 1)] for a, b, t in self.trail],
                    dwell=dict(cell=1., w=g.w, h=g.h, counts=self.counts.copy()))


def atomic(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            f.write(json.dumps(data, allow_nan=False).encode())
            f.close()
            os.replace(tmp, path)
        finally:
            f.close()
            tmp.unlink(missing_ok=True)


class Map:
    def __init__(self, room, path, dev=None, sim=False, clock=time.monotonic):
        self.lock = threading.RLock()
        self.path, self.dev, self.sim, self.clock = path, dev, sim, clock
        self.reset(room)

    def reset(self, room, save=False):
        grid = Grid(validate(room))
        if self.sim and len(room["poles"]) < 3:
            poles = dict(room["poles"])
            for i, corner in enumerate([(0, 0), (room["width"], 0), (0, room["height"])]):
                x, y = min((p for p, m in zip(grid.points, grid.mask) if m == 1),
                           key=lambda p: math.dist(p, corner))
                poles["virtual-"+str(i)] = dict(x=round(x, 2), y=round(y, 2), label="Virtual "+str(i+1))
            room = dict(room, poles=poles)
        if save:
            atomic(self.path, room)
        self.grid, self.room = grid, room
        self.poles, self.samples, self.tracks = {}, {}, {}
        self.snapshot = self.tick({})

    def edit(self, body):
        with self.lock:
            if "room" in body:
                room = body["room"]
            else:
                check(isinstance(body.get("poles"), dict), "provide room or poles")
                room = dict(self.room, poles={**self.room["poles"], **body["poles"]})
            self.reset(room, True)
            return dict(ok=True, room=room)

    def report(self, body, local=False):
        validate_report(body)
        with self.lock:
            key, now = body["pole"], self.clock()
            rows = [r for r in body["readings"] if not self.dev or r["dev"] == self.dev]
            check(not self.sim or local, "simulation only")
            self.poles[key] = (now, body["label"], body["kind"], [r["dev"] for r in rows],
                               bool(rows) and all(r["calibrated"] for r in rows))
            for r in rows:
                self.samples.setdefault(r["dev"], {})[key] = (now, r)
            return dict(ok=True, placed=key in self.room["poles"])

    def tick(self, activities):
        with self.lock:
            now = self.clock()
            placed = self.room["poles"]
            flags = {"simulated": True} if self.sim else {}
            poles, bands = [], []
            for key in dict.fromkeys([*placed, *self.poles]):
                p = placed.get(key, {})
                t, label, kind, heard, calibrated = self.poles.get(key, (None, key, "pc", [], False))
                age = None if t is None else now-t
                poles.append(dict(id=key, label=p.get("label", label), kind=kind, placed=bool(p),
                                  x=p.get("x"), y=p.get("y"), online=age is not None and age < br.STALE_S,
                                  age_s=None if age is None else round(age, 1), heard=heard,
                                  calibrated=calibrated, **flags))
            for dev, samples in self.samples.items():
                rings, measures = [], []
                for key, (t, row) in samples.items():
                    if key in placed and now-t < br.STALE_S:
                        rings.append(dict(pole=key, d=round(row["d"], 2), rssi=row["rssi"], age_s=round(now-t, 1)))
                        measures.append((placed[key], row))
                if dev not in self.tracks:
                    self.tracks[dev] = Track(self.grid)
                state = self.tracks[dev].update(now, rings, measures)
                bands.append(dict(dev=dev, activity=activities.get(dev), **state, **flags))
            self.snapshot = dict(v=1, t=round(time.time(), 1), room=self.room, poles=poles, bands=bands)
            return self.snapshot


def image_path(state):
    src = state.room.get("image", {}).get("src")
    if src:
        path = state.path.with_name(src)
        if path.resolve().parent == state.path.parent.resolve() and path.is_file():
            return path


class Publish:
    def __init__(self, folder):
        self.path = folder / "map.json"
        folder.mkdir(parents=True, exist_ok=True)
        check(not self.path.exists(), "map.json already exists, select a clean publish folder")
        self.image = None
        self.lock = threading.Lock()
        self.closed = False

    def write(self, state):
        with self.lock:
            if not self.closed:
                self._write(state)

    def _write(self, state):
        snap = state.snapshot
        bands = [{k: v for k, v in b.items() if k not in ("trail", "dwell")} for b in snap["bands"]]
        try:
            src = image_path(state)
            if src and not self.image:
                dest = self.path.with_name(src.name)
                if not dest.exists():
                    shutil.copyfile(src, dest)
                    self.image = dest
            atomic(self.path, dict(snap, bands=bands))
        except OSError:
            pass  # Windows may hold a reader lock during this tick.

    def close(self):
        # Ctrl+C can cancel the asyncio wait before the writer thread finishes.
        with self.lock:
            self.closed = True
        for path in (self.path, self.image):
            if path:
                for i in range(5):
                    try:
                        path.unlink(missing_ok=True)
                        break
                    except OSError:
                        time.sleep(.1)
                else:
                    print("WARNING: remove published file manually:", path)


def reject(value):
    raise ValueError("non-finite number")


def decode(data):
    def finite(s):
        value = float(s)
        return value if math.isfinite(value) else reject(s)
    body = json.loads(data.decode("utf-8"), parse_constant=reject, parse_float=finite)
    check(isinstance(body, dict), "expected JSON object")
    return body


def start_web(state, token, bind="127.0.0.1", port=8098):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            origin = self.headers.get("Origin")
            if origin in ORIGINS and (self.command == "GET" or self.path.split("?")[0] == "/api/room"):
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header("Vary", "Origin")
                if self.command == "OPTIONS":
                    self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                    self.send_header("Access-Control-Allow-Headers", "Content-Type")
                    self.send_header("Access-Control-Max-Age", "600")
            super().end_headers()

        def send(self, obj, code=200, mime="application/json"):
            data = obj if isinstance(obj, bytes) else json.dumps(obj, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def fail(self, code=404, error="not found"):
            self.send(dict(ok=False, error=error), code)

        def authorized(self, value):
            return isinstance(value, str) and hmac.compare_digest(token.encode(), value.encode())

        def do_OPTIONS(self):
            if self.path.split("?")[0] == "/api/room":
                self.send(b"", 204)
            else:
                self.fail()

        def do_POST(self):
            path = self.path.split("?")[0]
            if path not in ("/api/room", "/api/report"):
                return self.fail()
            try:
                size = int(self.headers.get("Content-Length", "0"))
                check(1 <= size <= 16384, "body must be 1..16384 bytes")
                body = decode(self.rfile.read(size))
                if not self.authorized(body.pop("token", None)):
                    return self.fail(403, "token")
                self.send(state.edit(body) if path == "/api/room" else state.report(body))
            except (ValueError, OverflowError, RecursionError) as e:
                self.fail(400, "invalid JSON body" if isinstance(e, (UnicodeError, json.JSONDecodeError)) else str(e))
            except OSError:
                self.fail(500, "room write failed")

        def do_GET(self):
            raw, _, query = self.path.partition("?")
            path = unquote(raw)
            lan = self.client_address[0] not in ("127.0.0.1", "::1")
            if lan and not self.authorized(parse_qs(query).get("token", [""])[0]):
                return self.fail(403, "token")
            if path == "/api/map":
                return self.send(state.snapshot)
            if path == "/api/room":
                return self.send(state.room)
            if path == "/pole":
                return self.send((TOOLS / "ble_map_pole.html").read_bytes(), 200, "text/html; charset=utf-8")
            if path == "/":
                snap = state.snapshot
                names = [p["label"] + (" online" if p["online"] else " offline") for p in snap["poles"]]
                names += [b["dev"] + " " + b["mode"] for b in snap["bands"]]
                page = """<!doctype html><meta name="viewport" content="width=device-width">
                <title>SafeFlow map</title><style>body{background:#111216;color:white;font:18px/1.7 system-ui;
                margin:6vw}a{color:#2fe0b5}</style><h1>SafeFlow / BLE map</h1>""" + "<br>".join(map(html.escape, names))
                page += """<p><a id="phone" href="/pole?id=phone-1">Phone pole</a> &middot;
                <a href="http://localhost:8081/judge/views/live-map.html">Judge map on laptop</a></p>
                Use the startup token for phones and editing. Refresh for current status.
                <script>const t=new URLSearchParams(location.search).get('token');
                if(t)document.querySelector('#phone').href+='&token='+encodeURIComponent(t)</script>"""
                return self.send(page.encode(), 200, "text/html; charset=utf-8")
            image = image_path(state)
            if image and path == "/api/"+image.name:
                return self.send(image.read_bytes(), 200, mimetypes.guess_type(image.name)[0])
            self.fail()

    server = ThreadingHTTPServer((bind, port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def existing_rows(cal):
    """Use the laptop's already running --web scanner without opening the adapter twice."""
    try:
        with urlopen("http://127.0.0.1:8099/api/distance", timeout=.5) as f:
            bands = decode(f.read())["bands"]
        rows = []
        for dev, r in bands.items():
            if not ident(dev) or r["age_s"] >= 1.5:
                continue
            c = cal.get(dev, {})
            rows.append(dict(dev=dev, rssi=r["rssi"], d=min(200, r["d"]), n=r["n"],
                             A=c.get("A", br.DEFAULT_A), nexp=c.get("n", br.DEFAULT_N),
                             calibrated=r["calibrated"]))
        return rows[:16]
    except (OSError, HTTPException, KeyError, ValueError, AttributeError, TypeError):
        return None


def activity(url):
    if not url:
        return {}
    try:
        with urlopen(url.rstrip("/")+"/api/state", timeout=.8) as f:
            devices = decode(f.read())["devices"]
        return {dev: {k: t.get(k) for k in ACTIVITY} for dev, info in devices.items()
                if info.get("online", True) and isinstance(t := info.get("telemetry"), dict)}
    except (OSError, HTTPException, KeyError, ValueError, AttributeError, TypeError):
        return {}


def payload(band, room):
    if band["mode"] == "none":
        return None
    if band["mode"] == "ring":
        return br.pos_cmd(band["rings"][0]["d"])
    poles = room["poles"]
    p = poles.get("main") or next(iter(poles.values()))
    x, y = [round(max(-500, min(500, band[k])), 2) for k in ("x", "y")]
    d = min(199.99, round(math.hypot(x-p["x"], y-p["y"]), 2))
    return json.dumps(dict(v=1, type="cmd", cmd="pos", x=x, y=y, d=d), separators=(",", ":"))


def simulate(state, seconds):
    room = state.room
    w, h = room["width"], room["height"]
    zone = next((z for z in room["zones"] if z["kind"] == "work"), None)
    stop = tuple(sum(axis)/len(axis) for axis in zip(*zone["polygon"])) if zone else (.8*w, .2*h)
    route = [(.2*w, .2*h), stop, (.8*w, .8*h), (.2*w, .8*h), (.2*w, .2*h)]
    spans = [math.dist(a, b)/.8 for a, b in zip(route, route[1:])]
    t = seconds % (sum(spans)+20)
    resting = spans[0] <= t < spans[0]+20
    if t >= spans[0]:
        t = max(spans[0], t-20)
    point = stop
    for a, b, dt in zip(route, route[1:], spans):
        if t < dt:
            point = tuple(x+(y-x)*t/dt for x, y in zip(a, b))
            break
        t -= dt
    if not inside(*point, room["outline"]):
        point = min((p for p, m in zip(state.grid.points, state.grid.mask) if m == 1),
                    key=lambda p: math.dist(p, point))
    for key, p in list(room["poles"].items())[:3]:
        d = max(.3, math.dist(point, (p["x"], p["y"])))
        rssi = max(-127, min(0, round(br.DEFAULT_A - 10*br.DEFAULT_N*math.log10(d) + random.gauss(0, 4))))
        row = dict(dev="sim-band", rssi=rssi, d=min(200, br.distance(rssi)), n=1,
                   A=br.DEFAULT_A, nexp=br.DEFAULT_N, calibrated=True)
        state.report(dict(v=1, pole=key, label=p["label"], kind="pc", readings=[row]), local=True)
    return {"sim-band": dict(pose="stand", task="still" if resting else "walking",
                             act_lvl="light" if resting else "moderate", work_task=None, pos_moving=None)}


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--room", type=Path, default=Path("data/room.json"))
    ap.add_argument("--port", type=int, default=8098)
    ap.add_argument("--token", default=secrets.token_urlsafe(12))
    ap.add_argument("--pole-id", default="main")
    ap.add_argument("--label", default="Main laptop")
    ap.add_argument("--dev")
    ap.add_argument("--cal", default="data/ble_cal.json")
    ap.add_argument("--window", type=float, default=br.WINDOW_S)
    ap.add_argument("--mqtt", nargs="?", const=br.MQTT_DEFAULT)
    ap.add_argument("--hub", default="http://127.0.0.1:8081")
    ap.add_argument("--publish", type=Path)
    ap.add_argument("--reuse-range", action="store_true",
                    help="read the existing local ble_range.py --web on 8099 instead of scanning")
    for flag in ("lan", "no-scan", "sim", "quiet"):
        ap.add_argument("--"+flag, action="store_true")
    a = ap.parse_args(argv)
    if a.reuse_range and (a.sim or a.mqtt or a.no_scan):
        ap.error("--reuse-range runs on its own without --sim, --mqtt or --no-scan")
    if a.sim and a.mqtt:
        ap.error("--sim cannot send --mqtt")
    if not ident(a.pole_id) or (a.dev and not ident(a.dev)) or len(a.label) > 40:
        ap.error("invalid id or label")
    if not a.token or not 0 < a.window < math.inf or not 0 <= a.port <= 65535:
        ap.error("invalid token, window or port")
    return a


async def run(a, scanner_cls=br.Scanner):
    server = scanner = publisher = export = None
    try:
        path = a.room
        if not path.exists():
            print("WARNING: missing room, using example dimensions until configured")
            path = TOOLS / "room.example.json"
        state = Map(decode(path.read_bytes()), a.room, None if a.sim else a.dev, a.sim)
        cal, rangers = br.load_cal(a.cal), {}

        def on_adv(dev, rssi, tx, name):
            if ident(dev) and (not a.dev or a.dev == dev):
                if dev not in rangers:
                    c = cal.get(dev, {})
                    rangers[dev] = br.Ranger(c.get("A", br.DEFAULT_A), c.get("n", br.DEFAULT_N), a.window)
                rangers[dev].add(time.monotonic(), rssi)

        server = start_web(state, a.token, "0.0.0.0" if a.lan else "127.0.0.1", a.port)
        if not a.sim and not a.no_scan and not a.reuse_range:
            scanner = scanner_cls(on_adv)
            await scanner.start()
        if a.mqtt:
            publisher = br.PosPublisher(a.mqtt, print)
        if a.publish:
            print("PRIVACY WARNING: publishing current worker location and room to", a.publish)
            export = Publish(a.publish)
        port = server.server_port
        print(f"http://127.0.0.1:{port}/")
        hosts = ["127.0.0.1"]
        if a.lan:
            print("Windows Firewall may ask to allow Python. Choose Private networks only if appropriate.")
            hosts = sorted(set(socket.gethostbyname_ex(socket.gethostname())[2])) or hosts
            for host in hosts:
                print(f"http://{host}:{port}/")
        if a.lan:
            print(f"Phone link (shared token after token=): http://{hosts[0]}:{port}/pole?id=phone-1&token="
                  + quote(a.token, safe=""), flush=True)
        else:
            print("Local editing token:", a.token, flush=True)
        start = time.monotonic()
        while True:
            now = time.monotonic()
            rows = br.report_rows(rangers, cal, now) if scanner else []
            if a.reuse_range:
                rows = await asyncio.to_thread(existing_rows, cal)
            acts = {} if a.sim else await asyncio.to_thread(activity, a.hub)

            def step():
                with state.lock:
                    if scanner or (a.reuse_range and rows is not None):
                        state.report(dict(v=1, pole=a.pole_id, label=a.label, kind="pc", readings=rows), local=True)
                    return state.tick(simulate(state, now-start) if a.sim else acts)

            snap = await asyncio.to_thread(step)
            for band in snap["bands"]:
                if not a.quiet:
                    print(band["dev"], band["mode"], len(band["rings"]), "poles", flush=True)
                if publisher and (msg := payload(band, snap["room"])):
                    publisher.send_payload(band["dev"], msg)
            if export:
                await asyncio.to_thread(export.write, state)
            await asyncio.sleep(max(0, 1-(time.monotonic()-now)))
    except (KeyboardInterrupt, asyncio.CancelledError):
        return 130
    except Exception as exc:
        print("Map error:", exc)
        return 2
    finally:
        if server:
            server.shutdown()
            server.server_close()
        if export:
            export.close()
        if publisher:
            publisher.stop()
        if scanner:
            await scanner.stop()


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(run(parse_args())))
    except KeyboardInterrupt:
        raise SystemExit(130)
