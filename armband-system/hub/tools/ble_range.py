#!/usr/bin/env python3
"""Laptop as a ranging "pole": estimate the distance to SafeFlow bands from their BLE signal strength.

Experiment (2026-12-17). The kit band (armband_kit, BLE_BEACON=1) advertises "SF-<dev>" every 100 ms
(firmware/src/drivers/ble_beacon.h). This tool scans with the laptop's Bluetooth, keeps the last
--window seconds of RSSI per band and turns the median into metres with the log-distance path-loss model.
Windows hands over only about 1 advertisement per second per device (measured 2026-12-17 for every device
around, passive or active, any WinRT sampling interval), so an estimate is the median of ~5 samples:

    rssi = A - 10 * n * log10(d)        A = RSSI at 1 m, n = path-loss exponent (2 = free space, 2-3 indoors)
    d    = 10 ** ((A - rssi) / (10 * n))

Not UWB: no time of flight, only signal strength. The body between band and laptop, which side of the
band faces the laptop and walls move RSSI by 5-10 dB, i.e. a factor 2-3 in distance. Read it as zones
(near / mid / far), and calibrate in the room you use it in.

Needs bleak (hub venv: pip install bleak) and Bluetooth on. Examples (from armband-system\\hub):
  python tools\\ble_range.py                          live distance to every SF-* band
  python tools\\ble_range.py --calibrate 1.0          hold the band 1.0 m from the laptop: sets A
  python tools\\ble_range.py --calibrate 3.0          a second distance: fits n as well
  python tools\\ble_range.py --truth 2.0 --secs 20    test at a measured 2.0 m: prints the error
  python tools\\ble_range.py --scan                   list every BLE device heard (is the band there?)
  python tools\\ble_range.py --web                    + a big-number page at http://127.0.0.1:8099/ (read it
                                                    from across the room; --bind 0.0.0.0 to open it on a phone)
  python tools\\ble_range.py --mqtt                   + send each band its distance (cmd pos, 1/s) through the
                                                    broker at 127.0.0.1:1883: the band then knows when the
                                                    wearer walks somewhere and stops reading the steps as
                                                    hammering (firmware work_task.h, PosMotion)

  python tools\\ble_range.py --pole pc-2 --label "PC 2" --report http://MAIN:8098 --token TOKEN
                                                    report local medians to the map server once a second

Calibration: data\\ble_cal.json (git-ignored), per band: A, n and the points they came from.
Test rows (--truth / --log): data\\ble\\ranges-<time>.csv.
Exit code: 0 ok, 1 no band heard, 2 bleak / Bluetooth missing, 130 Ctrl+C.
"""
import argparse
import asyncio
import csv
import json
import math
import os
import queue
import re
import urllib.request
import statistics
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

NAME_PREFIX = "SF-"
COMPANY = 0xFFFF            # manufacturer data company id the band uses (none, tests)
DEFAULT_A = -59.0           # RSSI at 1 m before calibration (typical +9 dBm BLE through a laptop antenna) [est]
DEFAULT_N = 2.2             # indoor path-loss exponent before calibration [est]
N_MIN, N_MAX = 1.4, 4.5     # a fitted n outside this = bad points (moved, blocked)
WINDOW_S = 5.0             # Windows reports ~1 advertisement / s per device (scanner duty cycle), so 5 s ~ 5 samples
ZONES = ((1.0, "NEAR"), (3.0, "MID"), (float("inf"), "FAR"))
CAL_SECS = 15


def band_id(name, manufacturer_data):
    """The band's dev id ('arm-fab0') from its advertisement, or None if it is not a SafeFlow band."""
    if name and name.startswith(NAME_PREFIX) and len(name) > len(NAME_PREFIX):
        return name[len(NAME_PREFIX):]
    md = (manufacturer_data or {}).get(COMPANY)
    if md and bytes(md[:2]) == b"SF":
        return "?"  # SafeFlow payload without the name (scan response missed): unnamed band
    return None


def tx_power(manufacturer_data):
    """The band's BLE TX power in dBm from its manufacturer data (version 1), else None."""
    md = (manufacturer_data or {}).get(COMPANY)
    if md and len(md) >= 4 and bytes(md[:2]) == b"SF" and md[2] == 1:
        v = md[3]
        return v - 256 if v > 127 else v
    return None


def distance(rssi, a=DEFAULT_A, n=DEFAULT_N):
    return 10 ** ((a - rssi) / (10.0 * n))


def zone(d):
    for limit, name in ZONES:
        if d < limit:
            return name
    return ZONES[-1][1]


def fit(points, n_default=DEFAULT_N):
    """(A, n) from [(distance m, median rssi)]. One point: n_default, A moved to fit it. Two or more
    distances: least squares on rssi = A - 10 n log10(d). Raises ValueError for unusable points."""
    pts = [(float(d), float(r)) for d, r in points if d and d > 0]
    if not pts:
        raise ValueError("no calibration point")
    xs = [-10.0 * math.log10(d) for d, _ in pts]
    if len({round(x, 6) for x in xs}) < 2:
        n = n_default
        a = statistics.mean(r - n * x for x, (_, r) in zip(xs, pts))
        return a, n
    mx, my = statistics.mean(xs), statistics.mean(r for _, r in pts)
    sxx = sum((x - mx) ** 2 for x in xs)
    n = sum((x - mx) * (r - my) for x, (_, r) in zip(xs, pts)) / sxx
    if not N_MIN <= n <= N_MAX:
        raise ValueError("fitted n %.2f is outside %.1f-%.1f: the band moved or was blocked during a point; "
                         "redo the points (or use --reset)" % (n, N_MIN, N_MAX))
    return my - n * mx, n


class Ranger:
    """RSSI samples of one band -> median, spread, rate and distance over the last window_s seconds."""

    def __init__(self, a=DEFAULT_A, n=DEFAULT_N, window_s=WINDOW_S):
        self.a, self.n, self.window_s = a, n, window_s
        self.samples = []  # (t, rssi)
        self.tx = None

    def add(self, t, rssi):
        if rssi is None or rssi >= 0 or rssi < -127:
            return
        self.samples.append((t, rssi))
        self._trim(t)

    def _trim(self, now):
        cut = now - self.window_s
        while self.samples and self.samples[0][0] < cut:
            self.samples.pop(0)

    def estimate(self, now):
        """dict(rssi, q1, q3, rate, d, d_lo, d_hi, zone) or None without samples in the window."""
        self._trim(now)
        if not self.samples:
            return None
        rs = sorted(r for _, r in self.samples)
        med = statistics.median(rs)
        q1 = rs[len(rs) // 4]
        q3 = rs[(3 * len(rs)) // 4]
        d = distance(med, self.a, self.n)
        return {"rssi": med, "q1": q1, "q3": q3, "n": len(rs), "rate": len(rs) / self.window_s,
                "d": d, "d_lo": distance(q3, self.a, self.n), "d_hi": distance(q1, self.a, self.n), "zone": zone(d)}


def fmt(dev, e):
    return ("%-10s rssi %4.0f dBm (q %4.0f..%4.0f, %4.1f adv/s)  ~%5.2f m  [%.1f-%.1f]  %s"
            % (dev, e["rssi"], e["q1"], e["q3"], e["rate"], e["d"], e["d_lo"], e["d_hi"], e["zone"]))


def _mtime(path):
    try:
        return os.path.getmtime(path)
    except OSError:
        return None


def load_cal(path):
    try:
        with open(path, encoding="utf-8") as f:
            c = json.load(f)
        return c if isinstance(c, dict) else {}
    except (OSError, ValueError):
        return {}


def save_cal(path, cal):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cal, f, indent=2, sort_keys=True)


class Scanner:
    """bleak scanning -> on_adv(dev, rssi, tx, name) for SafeFlow bands (or every device with all_devices)."""

    def __init__(self, on_adv, all_devices=False):
        self.on_adv, self.all_devices, self.sc = on_adv, all_devices, None

    def _cb(self, device, adv):
        name = adv.local_name or getattr(device, "name", None)
        dev = band_id(name, adv.manufacturer_data)
        if dev is None and not self.all_devices:
            return
        self.on_adv(dev if dev is not None else (name or device.address), adv.rssi, tx_power(adv.manufacturer_data),
                    name or device.address)

    async def start(self):
        try:
            from bleak import BleakScanner
        except ImportError:
            raise RuntimeError("needs bleak: use the hub venv python, or pip install bleak")
        self.sc = BleakScanner(detection_callback=self._cb)
        await self.sc.start()

    async def stop(self):
        if self.sc:
            await self.sc.stop()


TOPIC_ROOT = "safedor/v1"  # as hub.py
MQTT_DEFAULT = "127.0.0.1:1883"


class PosPublisher:
    """Sends {"v":1,"type":"cmd","cmd":"pos","d":<m>} to <TOPIC_ROOT>/<dev>/cmd (QoS 0) through MQTT (paho)."""

    def __init__(self, hostport, say):
        import paho.mqtt.client as mqtt  # lazy: only with --mqtt
        host, _, port = hostport.rpartition(":")
        self.host, self.port = host or hostport, int(port) if host else 1883
        self.say, self.connected, self.sent = say, False, 0
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="safedor-ble-range-%d" % os.getpid())
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.reconnect_delay_set(1, 10)
        c.connect_async(self.host, self.port, keepalive=30)
        c.loop_start()
        self.client = c

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        if getattr(reason_code, "is_failure", False):
            self.say("mqtt %s:%d connect failed: %s" % (self.host, self.port, reason_code))
            return
        self.connected = True
        self.say("mqtt %s:%d connected: sending cmd pos to %s/<dev>/cmd" % (self.host, self.port, TOPIC_ROOT))

    def _on_disconnect(self, client, userdata, flags, reason_code, properties=None):
        if self.connected:
            self.say("mqtt %s:%d disconnected" % (self.host, self.port))
        self.connected = False

    def send(self, dev, d):
        return self.send_payload(dev, pos_cmd(d))

    def send_payload(self, dev, text):
        if not self.connected:
            return False
        self.client.publish("%s/%s/cmd" % (TOPIC_ROOT, dev), text, qos=0)
        self.sent += 1
        return True

    def stop(self):
        self.client.loop_stop()
        self.client.disconnect()


def pos_cmd(d):
    """The band's cmd pos payload (firmware json_io: d = 0..200 m)."""
    return json.dumps({"v": 1, "type": "cmd", "cmd": "pos", "d": round(min(max(d, 0.0), 200.0), 2)},
                      separators=(",", ":"))


WEB_PORT = 8099
STALE_S = 6.0  # the page greys out when the newest estimate is older than this

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SafeFlow BLE distance</title>
<style>
  html,body{margin:0;height:100%;background:#111;color:#fff;font-family:system-ui,Segoe UI,sans-serif}
  body{display:flex;flex-direction:column;align-items:center;justify-content:center;transition:background .3s}
  #d{font-size:min(34vw,58vh);font-weight:800;line-height:1;font-variant-numeric:tabular-nums;letter-spacing:-.02em}
  #d small{font-size:.35em;font-weight:700;margin-left:.08em}
  #z{font-size:min(10vw,14vh);font-weight:800;letter-spacing:.08em;margin-top:.1em}
  #s{position:fixed;bottom:1.2em;left:0;right:0;text-align:center;font-size:min(3.2vw,2.6vh);opacity:.8}
  .NEAR{background:#b0281c}.MID{background:#b9770e}.FAR{background:#1d7a3e}.none{background:#333}
</style></head>
<body class="none"><div id="d">--</div><div id="z">waiting for the band</div><div id="s"></div>
<script>
const want = new URLSearchParams(location.search).get("dev");
async function tick() {
  let j = null;
  try { j = await (await fetch("api/distance", { cache: "no-store" })).json(); } catch (e) {}
  const bands = (j && j.bands) || {}, ids = Object.keys(bands).sort();
  const id = want && bands[want] ? want : ids[0], b = id ? bands[id] : null;
  const fresh = b && b.age_s < __STALE__;
  document.body.className = fresh ? b.zone : "none";
  document.getElementById("d").innerHTML = fresh ? b.d.toFixed(b.d < 10 ? 1 : 0) + "<small>m</small>" : "--";
  document.getElementById("z").textContent = !j ? "tool not running" : !b ? "no SF-* band heard"
    : fresh ? b.zone : "no signal (" + Math.round(b.age_s) + " s)";
  document.getElementById("s").textContent = b ? id + " \u00b7 RSSI " + Math.round(b.rssi) + " dBm \u00b7 "
    + b.rate.toFixed(1) + " adv/s \u00b7 likely " + b.d_lo.toFixed(1) + "-" + b.d_hi.toFixed(1) + " m \u00b7 "
    + (b.calibrated ? "calibrated" : "NOT calibrated (default model)") + (ids.length > 1 ? " \u00b7 ?dev= " + ids.join(", ") : "") : "";
}
tick(); setInterval(tick, 400);
</script></body></html>
""".replace("__STALE__", str(STALE_S))


class Live:
    """The newest estimate per band, shared with the --web page (another thread)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.bands = {}

    def set(self, dev, e, calibrated, wall=None):
        with self.lock:
            self.bands[dev] = dict(e, calibrated=bool(calibrated), at=time.time() if wall is None else wall)

    def snapshot(self, wall=None):
        now = time.time() if wall is None else wall
        with self.lock:
            out = {}
            for dev, b in self.bands.items():
                v = {k: (round(x, 3) if isinstance(x, float) else x) for k, x in b.items() if k != "at"}
                v["age_s"] = round(max(0.0, now - b["at"]), 1)
                out[dev] = v
        return {"bands": out, "now": round(now, 1)}


def start_web(live, bind="127.0.0.1", port=WEB_PORT):
    """Serve PAGE at / and live.snapshot() at /api/distance from a daemon thread. Returns the server."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                body, ctype, code = PAGE.encode(), "text/html; charset=utf-8", 200
            elif path == "/api/distance":
                body, ctype, code = json.dumps(live.snapshot()).encode(), "application/json", 200
            else:
                body, ctype, code = b'{"error":"not found"}', "application/json", 404
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer((bind, port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def report_rows(rangers, cal, now):
    rows = []
    for dev, ranger in rangers.items():
        e = ranger.estimate(now)
        if e and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,23}", dev):
            rows.append(dict(dev=dev, rssi=e["rssi"], d=min(200, e["d"]), n=e["n"],
                             A=ranger.a, nexp=ranger.n, calibrated=dev in cal))
    return rows[:16]


class Reporter:
    """One in flight and at most one pending. Drop superseded samples."""
    def __init__(self, args, say):
        self.args, self.say = args, say
        self.pending = queue.Queue(1)
        self.done = threading.Event()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def submit(self, rows):
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass
        self.pending.put_nowait(rows)

    def run(self):
        a = self.args
        warned, last = False, -math.inf
        while not self.done.is_set() or not self.pending.empty():
            try:
                rows = self.pending.get(timeout=.1)
            except queue.Empty:
                continue
            data = dict(v=1, pole=a.pole, label=a.label or a.pole, kind="pc", token=a.token, readings=rows)
            try:
                req = urllib.request.Request(a.report.rstrip("/")+"/api/report", json.dumps(data).encode(),
                                             {"Content-Type": "application/json"})
                with urllib.request.urlopen(req, timeout=2) as f:
                    answer = json.load(f)
                if not warned and answer.get("placed") is False:
                    self.say("place this pole on the map")
                    warned = True
            except Exception as exc:
                if time.monotonic()-last >= 10:
                    self.say("map report failed: " + type(exc).__name__)
                    last = time.monotonic()

    def stop(self):
        self.done.set()
        self.worker.join(.25)


async def run(a, scanner_cls=Scanner, clock=time.monotonic, out=sys.stdout, sleep=asyncio.sleep,
              publisher_cls=PosPublisher):
    cal = load_cal(a.cal)
    rangers, seen = {}, {}

    def ranger(dev):
        if dev not in rangers:
            c = cal.get(dev, {})
            rangers[dev] = Ranger(c.get("A", DEFAULT_A), c.get("n", DEFAULT_N), a.window)
        return rangers[dev]

    def on_adv(dev, rssi, tx, name):
        if a.dev and dev != a.dev:
            return
        seen[dev] = name
        r = ranger(dev)
        r.add(clock(), rssi)
        if tx is not None:
            r.tx = tx

    def say(s):
        out.write(s + "\n")
        out.flush()

    sc = scanner_cls(on_adv, all_devices=a.scan)
    try:
        await sc.start()
    except Exception as e:  # noqa: BLE001  bleak missing, Bluetooth off / no adapter
        say("error: cannot scan: %s (Bluetooth on? hub venv python?)" % e)
        return 2
    rows, code = [], 0
    keep_rows = bool(a.truth or a.log or a.calibrate)
    live, srv = Live(), None
    if a.web is not None:
        try:
            srv = start_web(live, a.bind, a.web)
        except OSError as e:
            say("error: cannot serve the page on %s:%d: %s (another --web running? use --web 8100)" % (a.bind, a.web, e))
            await sc.stop()
            return 2
        say("distance page: http://%s:%d/  (Ctrl+C stops)" % ("127.0.0.1" if a.bind == "0.0.0.0" else a.bind,
                                                             srv.server_address[1]))
    pub = None
    if a.mqtt and not a.calibrate:
        try:
            pub = publisher_cls(a.mqtt, say)
        except Exception as e:  # noqa: BLE001  paho missing / bad address
            say("error: cannot send cmd pos over MQTT %s: %s (hub venv python?)" % (a.mqtt, e))
            await sc.stop()
            return 2
    reporter = Reporter(a, say) if a.report and not a.calibrate else None
    t0 = clock()
    next_report = t0 + 1
    next_print = t0 + a.every
    secs = a.secs or (CAL_SECS if a.calibrate else None)
    try:
        if a.calibrate:
            say("calibration: hold the band %.2f m from the laptop, band side facing it, nobody in between; "
                "%d s ..." % (a.calibrate, secs))
        cal_mtime = _mtime(a.cal)
        while secs is None or clock() - t0 < secs:
            delay = min(next_report, next_print) - clock() if reporter else a.every
            await sleep(max(0, delay))
            now = clock()
            m = _mtime(a.cal)
            if m != cal_mtime and not a.calibrate:  # a --calibrate run in another window saved new points
                cal_mtime = m
                cal.clear()
                cal.update(load_cal(a.cal))
                for dev, r in rangers.items():
                    c = cal.get(dev, {})
                    r.a, r.n = c.get("A", DEFAULT_A), c.get("n", DEFAULT_N)
                say("calibration reloaded from %s" % a.cal)
            if reporter:
                if now + 1e-8 >= next_report:
                    reporter.submit(report_rows(rangers, cal, now))
                    next_report = now + 1
                if now + 1e-8 < next_print:
                    continue
                next_print = now + a.every
            for dev in sorted(rangers):
                e = rangers[dev].estimate(now)
                if not e:
                    continue
                line = fmt(dev, e)
                if a.truth:
                    err = e["d"] - a.truth
                    line += "  err %+.2f m (%+.0f %%)" % (err, 100 * err / a.truth)
                if not a.quiet:
                    say(line)
                live.set(dev, e, dev in cal)
                if pub:
                    pub.send(dev, e["d"])
                if keep_rows:
                    rows.append(dict(t=round(now - t0, 2), dev=dev, truth=a.truth or "", **{k: round(v, 3) if
                                     isinstance(v, float) else v for k, v in e.items()}))
            if not rangers and now - t0 > 12 and not a.scan and a.web is None and not reporter:
                say("no SF-* band heard in 12 s: band powered? firmware built with BLE_BEACON=1 (armband_kit)? "
                    "try --scan")
                code = 1
                break
    except (KeyboardInterrupt, asyncio.CancelledError):
        code = 130
    finally:
        await sc.stop()
        if reporter:
            reporter.stop()
        if pub:
            say("cmd pos sent: %d" % pub.sent)
            pub.stop()
        if srv:
            srv.shutdown()
            srv.server_close()
    if a.scan:
        for dev, name in sorted(seen.items()):
            e = rangers[dev].estimate(clock() + 0) if dev in rangers else None
            say("%-24s %s" % (name, "%4.0f dBm" % e["rssi"] if e else ""))
    if a.calibrate and code == 0:
        code = finish_calibration(a, cal, rows, say)
    if a.truth and rows:
        summarize_truth(a.truth, rows, say)
    if (a.truth or a.log) and rows:
        path = a.log or os.path.join(os.path.dirname(a.cal), "ble", "ranges-%s.csv" % time.strftime("%Y%m%d-%H%M%S"))
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        say("saved %s (%d rows)" % (path, len(rows)))
    return code


def finish_calibration(a, cal, rows, say):
    by = {}
    for r in rows:
        by.setdefault(r["dev"], []).append(r["rssi"])
    if not by:
        say("calibration failed: no band heard")
        return 1
    for dev, rs in by.items():
        med = statistics.median(rs)
        c = cal.get(dev, {}) if not a.reset else {}
        pts = [p for p in c.get("points", []) if abs(p[0] - a.calibrate) > 0.05] + [[a.calibrate, round(med, 1)]]
        try:
            A, n = fit(pts)
        except ValueError as e:
            say("%s: %s" % (dev, e))
            return 1
        cal[dev] = {"A": round(A, 2), "n": round(n, 3), "points": sorted(pts), "at": time.strftime("%Y-%m-%d %H:%M")}
        say("%s: %.2f m -> median %.1f dBm; model A %.1f dBm at 1 m, n %.2f (%d point%s)"
            % (dev, a.calibrate, med, A, n, len(pts), "" if len(pts) == 1 else "s"))
    save_cal(a.cal, cal)
    say("saved %s" % a.cal)
    return 0


def summarize_truth(truth, rows, say):
    for dev in sorted({r["dev"] for r in rows}):
        ds = [r["d"] for r in rows if r["dev"] == dev]
        med = statistics.median(ds)
        mae = statistics.mean(abs(d - truth) for d in ds)
        say("%s at %.2f m: median estimate %.2f m (error %+.2f m), mean abs error %.2f m, %d estimates"
            % (dev, truth, med, med - truth, mae, len(ds)))


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dev", help="only this band (dev id, e.g. arm-fab0)")
    ap.add_argument("--calibrate", type=float, metavar="M", help="add a calibration point at this measured distance")
    ap.add_argument("--reset", action="store_true", help="with --calibrate: forget the band's earlier points")
    ap.add_argument("--truth", type=float, metavar="M", help="test at this measured distance: error + CSV")
    ap.add_argument("--secs", type=float, help="stop after this long (default: until Ctrl+C; 15 s to calibrate)")
    ap.add_argument("--window", type=float, default=WINDOW_S, help="seconds of RSSI per estimate (default 5)")
    ap.add_argument("--every", type=float, default=0.5, help="print every this many seconds (default 0.5)")
    ap.add_argument("--scan", action="store_true", help="list every BLE device heard, not only bands")
    ap.add_argument("--cal", default=os.path.join("data", "ble_cal.json"), help="calibration file")
    ap.add_argument("--log", help="also write every estimate to this CSV")
    ap.add_argument("--quiet", action="store_true", help="no live lines (summary only)")
    ap.add_argument("--web", type=int, nargs="?", const=WEB_PORT, metavar="PORT",
                    help="also serve a big distance page (default port %d)" % WEB_PORT)
    ap.add_argument("--bind", default="127.0.0.1", help="--web address (0.0.0.0 = reachable from a phone on the LAN)")
    ap.add_argument("--mqtt", nargs="?", const=MQTT_DEFAULT, metavar="HOST:PORT",
                    help="send each band its distance as cmd pos through this broker (default %s)" % MQTT_DEFAULT)
    ap.add_argument("--pole", help="map pole id")
    ap.add_argument("--label", help="map pole label")
    ap.add_argument("--report", help="map server URL")
    ap.add_argument("--token", help="map server token (use - for a private prompt)")
    a = ap.parse_args(argv)
    if a.report and a.token == "-" and not a.calibrate:
        from getpass import getpass
        a.token = getpass("Map token: ")
    if a.report and not (a.pole and a.token):
        ap.error("--report requires --pole and --token")
    if a.report and (a.scan or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,23}", a.pole)
                     or len(a.label or "") > 40):
        ap.error("use a valid pole and label, without --scan")
    for k in ("calibrate", "truth"):
        v = getattr(a, k)
        if v is not None and not 0.1 <= v <= 50:
            ap.error("--%s must be 0.1..50 m" % k)
    if a.window <= 0 or a.every <= 0:
        ap.error("--window and --every must be > 0")
    return a


def main(argv=None):
    a = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        return asyncio.run(run(a))
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
