#!/usr/bin/env python3
"""Guided calibration of the SafeFlow armband: poses (stand / sit / lie), resting HR, light sensor.

The band captures each item itself when it gets {"v":1,"type":"cmd","cmd":"calib","pose":"<item>"} and answers
with a "calib" event ("stand start 5 s", then "stand ok 5.0 s" or "stand fail moving"). This tool tells the person
what to do, sends the command, waits for the answer, offers a retry, then checks the live telemetry "pose" / "tilt".

Two ways to reach the band:
  hub (default)    the running hub.py: commands via POST /api/cmd, events + telemetry from the live stream
                   GET /api/stream (Server-Sent Events). Works with the band on USB (hub --serial) or Wi-Fi (--mqtt).
                   Standard library only.
  --serial COMx    straight over USB when no hub holds the port. Needs pyserial (hub venv).

Examples (PowerShell, from armband-system\\hub):
  python tools\\band_calibrate.py                          # hub on localhost:8080, the only armband it knows
  python tools\\band_calibrate.py --dev arm-01             # pick the armband when the hub knows several
  python tools\\band_calibrate.py --serial COM8            # USB, no hub
  python tools\\band_calibrate.py --steps stand,sit,lie,shade,sun,rest_hr
  python tools\\band_calibrate.py --yes --no-check         # no prompts: a 3 s countdown before each capture
  python tools\\band_calibrate.py --show                   # what the band has stored
  python tools\\band_calibrate.py --clear                  # erase all calibration (asks first)
  python tools\\band_calibrate.py --check-only             # only the live pose check
  python tools\\band_calibrate.py --band-wizard            # start the band's own OLED wizard and follow it

Steps (default stand,sit,lie): stand, sit, lie = 5 s still capture of the gravity vector on the upper arm (do stand
first: sit and lie are measured from it); shade, sun = 5 s light-sensor capture (both -> the band sets its sun
thresholds); rest_hr = 60 s sitting still, the median trusted HR becomes the resting HR.
At a prompt: Enter = go, s = skip this step, q = quit. Ctrl+C during a capture sends "calib cancel" to the band.

Exit code: 0 = every requested step ended ok (--show: answer received; --clear: cleared; --check-only: every pose
detected as asked; --band-wizard: wizard done), 1 = a step failed / timed out / was skipped, 2 = cannot reach the
hub, the port or the armband, 130 = Ctrl+C.
"""
import argparse
import json
import queue
import re
import sys
import threading
import time
import urllib.error
import urllib.request

# Same list as hub.py CALIB_ITEMS and the firmware's strict parser.
CALIB_ITEMS = ("stand", "sit", "lie", "rest_hr", "shade", "sun", "clear", "show", "wizard", "cancel")
CAPTURE_ITEMS = ("stand", "sit", "lie", "rest_hr", "shade", "sun")  # the ones --steps takes, in status order
POSES = ("stand", "sit", "lie")
CAPTURE_S = {"stand": 5, "sit": 5, "lie": 5, "shade": 5, "sun": 5, "rest_hr": 60}
DEFAULT_STEPS = "stand,sit,lie"
EVENT_SLACK_S = 15      # wait capture seconds + this for the answer
SHORT_WAIT_S = 6        # show / clear / ping answers
CHECK_S = 6             # live check: watch telemetry this long per pose (telemetry comes every 2 s)
POSE_SETTLE_S = 4       # live check: telemetry dropped this long after the person is asked (the band's pose
                        # filter is ~1 s + a 2 s hold before it switches)
WIZARD_IDLE_S = 180     # --band-wizard: give up after this long without any calib event
COUNTDOWN_S = 3         # --yes: countdown before each capture / check
PROGRESS_EVERY_S = 10   # long captures (rest_hr): print the seconds left this often
SETTLE_S = 0.4          # serial: lines in the first moments after opening the port are dropped

INSTRUCTIONS = {
    "stand": "Stand up straight, arms relaxed at your sides.",
    "sit": "Sit on a chair, hands resting on your thighs.",
    "lie": "Lie on your back, arms at your sides.",
    "shade": "Cover or shade the light sensor (cupped hand, or step into the shade) and keep it there.",
    "sun": "Shine a lamp or phone torch on the light sensor (or step into the sun) and keep it there.",
    "rest_hr": "Sit down, still and relaxed, for 60 s: arm resting, no talking.",
}
# Failure reasons from the band (detail "<item> fail <reason>") -> what to do. Matched as a prefix.
FAIL_HINTS = (
    ("moving", "keep still for the whole capture"),
    ("bad g", "the accelerometer did not read about 1 g: keep still; if it repeats, check the IMU"),
    ("no imu", "this band has no working IMU: poses cannot be calibrated"),
    ("removed", "the band thinks it is not worn: strap it on the upper arm and wait a few seconds"),
    ("fall", "a fall alert is running: cancel it first (band button, or the hub's fall cancel)"),
    ("busy", "another capture or the band's own wizard is running: wait, or run with --band-wizard / cancel it"),
    ("cancel", "the capture was cancelled"),
    ("no ppg", "this band has no heart-rate sensor"),
    ("no hr", "no trusted heart rate: tighten the band a little, keep the arm still and relaxed"),
    ("hr range", "the resting HR was outside the plausible range: sit still and relaxed, then retry"),
    ("no light", "this band has no light sensor"),
    ("close to shade", "not much brighter than the shade reading: use a stronger lamp / torch, closer to the sensor"),
    ("close to sun", "not much darker than the sun reading: cover the sensor fully"),
)
NO_RETRY = ("no imu", "no ppg", "no light")  # a retry cannot help
REFUSAL_RE = re.compile(r"#\s*(?:bad cmd calib\b|unknown cmd calib\b)")


class CalibError(Exception):
    """Setup / transport problem (exit code 2)."""


# --------------------------------------------------------------------------------------------
# Pure helpers (no device, no network): tested in tools/test_band_calibrate.py
# --------------------------------------------------------------------------------------------
def build_cmd(item):
    """The command for the band: {"v":1,"type":"cmd","cmd":"calib","pose":item}."""
    if item not in CALIB_ITEMS:
        raise ValueError("calib item must be one of %s, not %r" % (", ".join(CALIB_ITEMS), item))
    return {"v": 1, "type": "cmd", "cmd": "calib", "pose": item}


def hub_body(dev, cmd):
    """POST /api/cmd body for a device command dict: {"dev": dev, "cmd": ..., extra fields} (the hub adds v, type)."""
    body = {"dev": dev}
    body.update({k: v for k, v in cmd.items() if k not in ("v", "type")})
    return body


def parse_steps(text):
    """'stand, SIT,lie' -> ['stand', 'sit', 'lie'] (order kept, duplicates dropped). ValueError for anything else."""
    out = []
    for part in (text or "").split(","):
        item = part.strip().lower()
        if not item:
            continue
        if item not in CAPTURE_ITEMS:
            raise ValueError("unknown step %r: use some of %s" % (part.strip(), ",".join(CAPTURE_ITEMS)))
        if item not in out:
            out.append(item)
    if not out:
        raise ValueError("no steps given: use some of %s" % ",".join(CAPTURE_ITEMS))
    return out


def _num(text):
    try:
        return int(text)
    except ValueError:
        return float(text)


def parse_detail(detail):
    """A calib event's detail -> dict. Always: item, kind, detail, words. kind is start / ok / fail / show / done /
    abort / other. Extra keys when present: secs (capture length), deg + ref ("34 deg from stand"), close_to +
    close_deg ("close to sit 6 deg"), unsaved (bool), bpm, hr_good + hr_total ("41/60 s"), mv, sun_on + sun_off,
    reason (fail / abort), names (show), step (wizard fail). None when detail is not a non-empty string."""
    if not isinstance(detail, str) or not detail.strip():
        return None
    detail = detail.strip()
    words = detail.split()
    item = words[0]
    second = words[1] if len(words) > 1 else ""
    rest = " ".join(words[2:])
    p = {"item": item, "kind": "other", "detail": detail, "words": words}
    if item == "show":
        p["kind"] = "show"
        names = words[1:]
        p["names"] = [] if names == ["none"] else names
        return p
    if item == "wizard":
        if second in ("start", "done"):
            p["kind"] = second
        elif second == "fail":
            p["kind"] = "fail"
            if len(words) > 2 and words[2] in CAPTURE_ITEMS:
                p["step"] = words[2]
                p["reason"] = " ".join(words[3:])
            else:
                p["step"] = None
                p["reason"] = rest
        elif second == "abort":
            p["kind"] = "abort"
            p["reason"] = rest
        return p
    if second == "start":
        p["kind"] = "start"
        m = re.match(r"(\d+(?:\.\d+)?)\s*s\b", rest)
        if m:
            p["secs"] = _num(m.group(1))
        return p
    if second == "fail":
        p["kind"] = "fail"
        p["reason"] = rest
        return p
    if second != "ok":
        return p
    p["kind"] = "ok"
    p["unsaved"] = bool(re.search(r"\bunsaved\b", rest))
    m = re.search(r"\bclose to (\S+) (\d+(?:\.\d+)?) deg\b", rest)
    if m:
        p["close_to"], p["close_deg"] = m.group(1), _num(m.group(2))
    m = re.search(r"(\d+(?:\.\d+)?) deg from (\S+)", rest)
    if m:
        p["deg"], p["ref"] = _num(m.group(1)), m.group(2)
    m = re.search(r"(\d+(?:\.\d+)?) bpm\b", rest)
    if m:
        p["bpm"] = _num(m.group(1))
    m = re.search(r"\b(\d+)/(\d+) s\b", rest)
    if m:
        p["hr_good"], p["hr_total"] = int(m.group(1)), int(m.group(2))
    else:
        m = re.match(r"(\d+(?:\.\d+)?) s\b", rest)
        if m:
            p["secs"] = _num(m.group(1))
    m = re.search(r"(\d+(?:\.\d+)?) mV\b", rest)
    if m:
        p["mv"] = _num(m.group(1))
    m = re.search(r"\bon (\d+) off (\d+)\b", rest)
    if m:
        p["sun_on"], p["sun_off"] = int(m.group(1)), int(m.group(2))
    return p


def calib_event(msg, dev=None):
    """parse_detail of a device "calib" event (from `dev` when given), else None."""
    if not isinstance(msg, dict) or msg.get("type") != "event" or msg.get("ev") != "calib":
        return None
    if dev is not None and msg.get("dev") != dev:
        return None
    return parse_detail(msg.get("detail"))


def is_refusal(line):
    """True for the band's log line that refuses a calib command (firmware without calib, or a bad pose)."""
    return isinstance(line, str) and bool(REFUSAL_RE.search(line))


def fail_hint(reason):
    reason = (reason or "").strip().lower()
    for key, hint in FAIL_HINTS:
        if reason.startswith(key):
            return hint
    return ""


def retryable(parsed):
    reason = ((parsed or {}).get("reason") or "").strip().lower()
    return not any(reason.startswith(k) for k in NO_RETRY)


def pose_of(tel):
    v = tel.get("pose") if isinstance(tel, dict) else None
    return v if isinstance(v, str) else None


def tilt_of(tel):
    v = tel.get("tilt") if isinstance(tel, dict) else None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or v != v:
        return None
    return int(round(v))


def status_calib(status):
    """The stored names from a status message's "calib" array, or None when it has none (older firmware)."""
    v = status.get("calib") if isinstance(status, dict) else None
    if not isinstance(v, list):
        return None
    return [x for x in v if isinstance(x, str)]


def majority(values):
    """(value, votes) of the most common value (None counts as a value); a tie goes to the one seen last.
    (None, 0) for an empty list."""
    counts, last = {}, {}
    for i, v in enumerate(values):
        counts[v] = counts.get(v, 0) + 1
        last[v] = i
    if not counts:
        return None, 0
    best = max(counts, key=lambda v: (counts[v], last[v]))
    return best, counts[best]


def median(values):
    vals = sorted(values)
    if not vals:
        return None
    n = len(vals)
    mid = vals[n // 2] if n % 2 else (vals[n // 2 - 1] + vals[n // 2]) / 2.0
    return int(round(mid))


def summarize_check(expected, samples):
    """samples = [(pose, tilt), ...] from telemetry while the person held `expected`. Majority pose, the median tilt
    of the samples with that pose, and whether it matches."""
    detected, votes = majority([p for p, _ in samples])
    tilt = median([t for p, t in samples if p == detected and t is not None])
    return {"expected": expected, "detected": detected, "votes": votes, "total": len(samples), "tilt": tilt,
            "match": bool(samples) and detected == expected}


def format_check(res, secs=CHECK_S):
    head = "now %s: " % res["expected"]
    if not res["total"]:
        return head + "no telemetry from the band in %g s  <-- NO DATA" % secs
    if res["detected"] is None:
        return head + "detected nothing, pose null (%d/%d): not calibrated, band removed or no IMU  <-- MISMATCH" % (
            res["votes"], res["total"])
    text = head + "detected %s (%d/%d), tilt %s" % (res["detected"], res["votes"], res["total"],
                                                   "%d deg" % res["tilt"] if res["tilt"] is not None else "n/a")
    if not res["match"]:
        text += "  <-- MISMATCH (asked for %s)" % res["expected"]
    return text


def armbands_in_state(state):
    """[(dev, online), ...] of the armbands in a /api/state payload (role armband, or a dev id starting arm-)."""
    devs = state.get("devices") if isinstance(state, dict) else None
    out = []
    for d, r in sorted((devs or {}).items()):
        r = r if isinstance(r, dict) else {}
        role = r.get("role")
        if role == "armband" or (role != "robot" and isinstance(d, str) and d.startswith("arm-")):
            out.append((d, bool(r.get("online"))))
    return out


def pick_armband(state, want=None):
    """(dev, note) for the armband to calibrate; dev is None (and note says why, with the list) when the choice is
    not clear. `want` (--dev) always wins."""
    arms = armbands_in_state(state)
    if want:
        if want in [d for d, _ in arms]:
            return want, None
        return want, "note: the hub has not seen %s yet; sending anyway" % want
    if len(arms) == 1:
        return arms[0][0], None
    online = [d for d, on in arms if on]
    if len(arms) > 1 and len(online) == 1:
        return online[0], "using %s, the only armband online (also known: %s)" % (
            online[0], ", ".join(d for d, on in arms if not on))
    if not arms:
        return None, "the hub knows no armband yet (is the band on? hub started with --serial / --mqtt?)"
    return None, "the hub knows several armbands, pick one with --dev: %s" % ", ".join(
        "%s (%s)" % (d, "online" if on else "offline") for d, on in arms)


def format_result(item, status, p, wait_s=None):
    """Lines that report one capture: status ok / fail / timeout / refused."""
    p = p or {}
    if status == "ok":
        bits = []
        if p.get("deg") is not None:
            bits.append("%s deg from %s" % (_fmt(p["deg"]), p.get("ref", "stand")))
        if p.get("bpm") is not None:
            bits.append("resting HR %s bpm" % _fmt(p["bpm"]))
            if p.get("hr_good") is not None:
                bits.append("trusted %d of %d s" % (p["hr_good"], p["hr_total"]))
        if p.get("mv") is not None:
            bits.append("%s mV" % _fmt(p["mv"]))
        if p.get("sun_on") is not None:
            bits.append("sun threshold on %d / off %d mV" % (p["sun_on"], p["sun_off"]))
        if p.get("secs") is not None:
            bits.append("%s s" % _fmt(p["secs"]))
        lines = ["  %s: OK%s" % (item, (", " + ", ".join(bits)) if bits else "")]
        if p.get("close_to"):
            lines.append("  WARNING: only %s deg from %s: the band may mix up %s and %s. Redo it with a clearer pose."
                         % (_fmt(p["close_deg"]), p["close_to"], item, p["close_to"]))
        if p.get("unsaved"):
            lines.append("  WARNING: kept in RAM only (not saved to flash): it is lost when the band restarts.")
        if item == "sun" and p.get("sun_on") is None:
            lines.append("  note: no sun thresholds yet: calibrate shade too.")
        return lines
    if status == "fail":
        reason = p.get("reason") or "?"
        hint = fail_hint(reason)
        return ["  %s: FAILED (%s)%s" % (item, reason, (": " + hint) if hint else "")]
    if status == "refused":
        return ["  %s: the band refused the command (%s): flash a firmware with calib support" % (
            item, p.get("reason", "?"))]
    if status == "skipped":
        return ["  %s: skipped" % item]
    return ["  %s: no answer from the band%s (band offline? firmware without calib? another program on the port?)"
            % (item, " within %g s" % wait_s if wait_s else "")]


def _fmt(v):
    return ("%g" % v) if isinstance(v, float) else str(v)


# --------------------------------------------------------------------------------------------
# Transports: send(cmd dict), poll(timeout) -> [message dicts], drain(), cached_calib(), recent_logs(), close()
# Messages are the device's JSON lines (event / telemetry / status); serial log lines come as {"type":"log"}.
# --------------------------------------------------------------------------------------------
class HubTransport:
    """The running hub: POST /api/cmd, live messages from GET /api/stream (SSE), /api/state for the rest."""
    kind = "hub"

    def __init__(self, base, dev=None, opener=None, http_timeout=5.0):
        if "://" not in base:
            base = "http://" + base
        self.base = base.rstrip("/")
        self.dev = dev
        self.http_timeout = http_timeout
        # never through a proxy: the hub is on this PC or this network
        self.opener = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.q = queue.Queue()
        self.up = threading.Event()
        self.stopping = threading.Event()
        self.err = None
        self.thread = None

    def get_json(self, path):
        try:
            with self.opener.open(self.base + path, timeout=self.http_timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise CalibError("cannot reach the hub at %s (%s): is hub.py running? for USB without the hub use "
                             "--serial COMx" % (self.base, getattr(e, "reason", e)))

    def state(self):
        return self.get_json("/api/state")

    def start(self, wait_s=5.0):
        self.thread = threading.Thread(target=self._reader, name="sse", daemon=True)
        self.thread.start()
        if not self.up.wait(wait_s):
            raise CalibError("no live stream from %s/api/stream (%s)" % (self.base, self.err or "timeout"))

    def _reader(self):
        while not self.stopping.is_set():
            try:
                with self.opener.open(self.base + "/api/stream", timeout=30) as r:
                    self.up.set()
                    while not self.stopping.is_set():
                        line = r.readline()
                        if not line:
                            break
                        line = line.decode("utf-8", "replace").strip()
                        if not line.startswith("data:"):
                            continue
                        try:
                            obj = json.loads(line[5:].strip())
                        except ValueError:
                            continue
                        if isinstance(obj, dict):
                            self.q.put(obj)
            except Exception as e:  # noqa: BLE001  URLError, socket timeout, connection reset: reconnect
                self.err = e
            if self.stopping.wait(1.0):
                break

    def send(self, cmd):
        data = json.dumps(hub_body(self.dev, cmd), separators=(",", ":")).encode("utf-8")
        req = urllib.request.Request(self.base + "/api/cmd", data=data, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with self.opener.open(req, timeout=self.http_timeout) as r:
                r.read()
        except urllib.error.HTTPError as e:
            try:
                err = json.loads(e.read().decode("utf-8")).get("error")
            except (ValueError, AttributeError, OSError):
                err = None
            raise CalibError("hub refused %s: HTTP %d %s" % (cmd.get("cmd"), e.code, err or e.reason))
        except (urllib.error.URLError, OSError) as e:
            raise CalibError("cannot reach the hub at %s (%s)" % (self.base, getattr(e, "reason", e)))

    def poll(self, timeout):
        out = []
        try:
            out.append(self.q.get(timeout=max(0.0, timeout)))
            while len(out) < 500:
                out.append(self.q.get_nowait())
        except queue.Empty:
            pass
        return [m for m in out if m.get("dev") == self.dev and m.get("type") in ("event", "telemetry", "status")]

    def drain(self):
        try:
            while True:
                self.q.get_nowait()
        except queue.Empty:
            pass

    def _device(self):
        try:
            return ((self.state().get("devices") or {}).get(self.dev)) or {}
        except (CalibError, AttributeError):
            return {}

    def cached_calib(self):
        return status_calib(self._device().get("status"))

    def recent_logs(self):
        logs = self._device().get("logs")
        return [x for x in logs if isinstance(x, str)] if isinstance(logs, list) else []

    def close(self):
        self.stopping.set()


def open_serial(port, baud):
    """Open the band's port like hub.py SerialLink: DTR / RTS low so the ESP32 is not reset or put in boot mode."""
    try:
        import serial  # lazy: only --serial needs pyserial
    except ImportError:
        raise CalibError("--serial needs pyserial: pip install -r requirements.txt (or use the hub venv python), "
                         "or calibrate through the hub")
    try:
        s = serial.serial_for_url(port, do_not_open=True)
        s.baudrate, s.timeout, s.write_timeout = baud, 0.1, 2.0
        if not port.startswith(("socket://", "rfc2217://", "loop://")):
            s.dtr = False  # do not hold the ESP32 in reset / boot mode
            s.rts = False
        s.open()
    except Exception as e:  # serial.SerialException, ValueError, OSError
        raise CalibError("cannot open %s: %s (is the hub or a serial monitor using it? then use the hub mode)"
                         % (port, e))
    return s


class SerialTransport:
    """The band on USB serial: one JSON line per command, JSON lines back, `#` lines are logs."""
    kind = "serial"

    def __init__(self, port, baud=115200, dev=None, ser=None, settle_s=SETTLE_S):
        self.port, self.baud, self.dev = port, baud, dev
        self.ser = ser
        self.settle_s = settle_s
        self.buf = b""
        self.logs = []

    def start(self):
        if self.ser is None:
            self.ser = open_serial(self.port, self.baud)
        end = time.monotonic() + self.settle_s  # half lines / boot noise right after opening
        while time.monotonic() < end:
            self.ser.read(self.ser.in_waiting or 1)
        self.buf = b""

    def send(self, cmd):
        try:
            self.ser.write((json.dumps(cmd, separators=(",", ":")) + "\n").encode("utf-8"))
            self.ser.flush()
        except Exception as e:  # noqa: BLE001  serial.SerialException, OSError
            raise CalibError("cannot write to %s: %s" % (self.port, e))

    def _lines(self):
        out = []
        while b"\n" in self.buf:
            raw, self.buf = self.buf.split(b"\n", 1)
            text = raw.decode("utf-8", "replace").strip()
            if not text:
                continue
            if text.startswith("#"):
                self.logs = (self.logs + [text[:200]])[-20:]
                out.append({"type": "log", "text": text})
                continue
            try:
                msg = json.loads(text)
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            if self.dev is None and isinstance(msg.get("dev"), str):
                self.dev = msg["dev"]
            out.append(msg)
        if len(self.buf) > 65536:
            self.buf = b""
        return out

    def poll(self, timeout):
        end = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:  # noqa: BLE001
                raise CalibError("lost %s: %s" % (self.port, e))
            if chunk:
                self.buf += chunk
                out = self._lines()
                if out:
                    return out
            if time.monotonic() >= end:
                return []

    def drain(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except Exception:  # noqa: BLE001
            pass
        self._lines()  # keep the logs, drop the messages
        self.buf = b""

    def cached_calib(self):
        return None

    def recent_logs(self):
        return list(self.logs)

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass


# --------------------------------------------------------------------------------------------
# Talking to the person
# --------------------------------------------------------------------------------------------
class Ui:
    def __init__(self, yes=False, out=None, inp=None, sleep=None, countdown_s=COUNTDOWN_S):
        self.yes = yes
        self.out = out or sys.stdout
        self.inp = inp or input
        self.sleep = sleep or time.sleep
        self.countdown_s = countdown_s

    def say(self, text=""):
        try:
            print(text, file=self.out, flush=True)
        except UnicodeEncodeError:
            print(text.encode("ascii", "replace").decode("ascii"), file=self.out, flush=True)

    def ask(self, prompt):
        try:
            return self.inp(prompt)
        except EOFError:
            return None

    def ready(self, text, key=None):
        """Show the instruction, wait for the person: 'go', 'skip' or 'quit'. --yes: a short countdown instead."""
        self.say(text)
        if self.yes:
            for n in range(self.countdown_s, 0, -1):
                self.say("  %d..." % n)
                self.sleep(1.0)
            return "go"
        ans = self.ask("  Press Enter when ready (s = skip, q = quit): ")
        if ans is None:
            return "quit"
        ans = ans.strip().lower()
        if ans in ("s", "skip"):
            return "skip"
        if ans in ("q", "quit", "exit"):
            return "quit"
        return "go"

    def confirm(self, question, default=False):
        if self.yes:
            return True
        ans = self.ask(question + (" [Y/n] " if default else " [y/N] "))
        if ans is None:
            return False
        ans = ans.strip().lower()
        if not ans:
            return default
        return ans in ("y", "yes")


# --------------------------------------------------------------------------------------------
# The flows
# --------------------------------------------------------------------------------------------
class Session:
    def __init__(self, tr, ui, clock=None, verbose=False, slack_s=EVENT_SLACK_S, check_s=CHECK_S):
        self.tr, self.ui = tr, ui
        self.clock = clock or time.monotonic
        self.verbose = verbose
        self.slack_s = slack_s
        self.check_s = check_s
        self.active = None  # capture / wizard started by us and not answered yet (Ctrl+C -> calib cancel)
        self.quit = False  # the person typed q (or stdin closed) at a prompt

    def _send(self, cmd):
        if self.verbose:
            self.ui.say("  > %s" % json.dumps(cmd, separators=(",", ":")))
        self.tr.send(cmd)

    def _log(self, msg):
        """A serial log line: returns its text when it refuses a calib command, else None (shown in --verbose)."""
        text = msg.get("text", "")
        if is_refusal(text):
            return text
        if self.verbose and "calib" in text.lower():
            self.ui.say("  band log: " + text)
        return None

    def _diagnose(self):
        logs = [x for x in self.tr.recent_logs() if "calib" in x.lower() or "cmd" in x.lower()]
        if logs:
            self.ui.say("  recent band logs: " + " | ".join(logs[-3:]))

    def wait_for(self, want, timeout_s):
        """Wait for a calib event whose item is `want` and kind is not 'start'. ('event', parsed),
        ('refused', {'reason'}) or ('timeout', None)."""
        deadline = self.clock() + timeout_s
        while True:
            left = deadline - self.clock()
            if left <= 0:
                return "timeout", None
            for msg in self.tr.poll(min(left, 0.5)):
                if msg.get("type") == "log":
                    ref = self._log(msg)
                    if ref:
                        return "refused", {"reason": ref.lstrip("# ").strip()}
                    continue
                p = calib_event(msg)
                if p is None:
                    continue
                if p["item"] == want and p["kind"] != "start":
                    return "event", p
                if self.verbose:
                    self.ui.say("  (calib event: %s)" % p["detail"])

    def capture(self, item):
        """Send calib <item>, wait for '<item> ok|fail ...'. Returns (status, parsed, waited_s) with status ok /
        fail / timeout / refused."""
        secs = CAPTURE_S.get(item, 0)
        self.tr.drain()
        self._send(build_cmd(item))
        self.active = item  # stays set if Ctrl+C interrupts the wait: run() then sends calib cancel
        res = self._capture_wait(item, secs)
        self.active = None
        return res

    def _capture_wait(self, item, secs):
        t0 = self.clock()
        deadline = t0 + secs + self.slack_s
        started, next_tick = None, None
        while True:
            now = self.clock()
            if now >= deadline:
                return "timeout", None, now - t0
            if next_tick is not None and now >= next_tick and started is not None:
                left = max(0, int(round(started[1] - (now - started[0]))))
                if left > 0:
                    self.ui.say("  ... %d s left" % left)
                next_tick = now + PROGRESS_EVERY_S
            for msg in self.tr.poll(min(deadline - now, 0.5)):
                if msg.get("type") == "log":
                    ref = self._log(msg)
                    if ref:
                        return "refused", {"reason": ref.lstrip("# ").strip()}, self.clock() - t0
                    continue
                p = calib_event(msg)
                if p is None:
                    continue
                if p["item"] != item:
                    if self.verbose:
                        self.ui.say("  (calib event: %s)" % p["detail"])
                    continue
                if p["kind"] == "start":
                    n = p.get("secs") or secs
                    started = (self.clock(), n)
                    self.ui.say("  capturing %s s: hold still ..." % _fmt(n))
                    deadline = self.clock() + n + self.slack_s
                    if n >= 2 * PROGRESS_EVERY_S:
                        next_tick = self.clock() + PROGRESS_EVERY_S
                elif p["kind"] in ("ok", "fail"):
                    return p["kind"], p, self.clock() - t0
                elif self.verbose:
                    self.ui.say("  (calib event: %s)" % p["detail"])

    def run_step(self, item, n, total, retries):
        """One step with its prompt and retries: (status, parsed); status also 'skipped' / 'quit'."""
        attempt = 0
        while True:
            text = "\n[%d/%d] %s%s\n  %s\n  The band captures %d s: keep still until it says ok." % (
                n, total, item.upper().replace("_", " "), " (retry %d)" % attempt if attempt else "",
                INSTRUCTIONS[item], CAPTURE_S[item])
            act = self.ui.ready(text, key=item)
            if act == "skip":
                self.ui.say("  %s: skipped" % item)
                return "skipped", None
            if act == "quit":
                return "quit", None
            status, p, waited = self.capture(item)
            for line in format_result(item, status, p, waited if status == "timeout" else None):
                self.ui.say(line)
            if status == "timeout":
                self._diagnose()
            if status in ("ok", "refused"):
                return status, p
            if attempt >= retries or not retryable(p):
                return status, p
            attempt += 1
            if not self.ui.confirm("  Try %s again? (retry %d of %d)" % (item, attempt, retries), default=True):
                return status, p

    def run_steps(self, steps, retries):
        """[(item, status, parsed), ...] for every requested step (steps after a quit: 'not run')."""
        if any(s in steps for s in ("sit", "lie")) and "stand" not in steps:
            self.ui.say("note: the band measures sit / lie from the stand pose: it must already have stand.")
        if "sun" in steps and "shade" not in steps:
            self.ui.say("note: the sun thresholds need shade too (stored already, or add it to --steps).")
        out = []
        quit_ = False
        for i, item in enumerate(steps, 1):
            if quit_:
                out.append((item, "not run", None))
                continue
            status, p = self.run_step(item, i, len(steps), retries)
            if status == "quit":
                quit_ = self.quit = True
                status = "not run"
            out.append((item, status, p))
            if status == "refused":
                quit_ = True  # the firmware does not know calib: the next steps would fail the same way
        return out

    def stored(self):
        """Stored calibration names: a fresh status (ping), else the hub's last status, else None (unknown)."""
        self.tr.drain()
        try:
            self._send({"v": 1, "type": "cmd", "cmd": "ping"})
        except CalibError:
            return self.tr.cached_calib()
        deadline = self.clock() + SHORT_WAIT_S
        while self.clock() < deadline:
            for msg in self.tr.poll(min(deadline - self.clock(), 0.5)):
                if msg.get("type") == "status":
                    got = status_calib(msg)
                    if got is not None:
                        return got
                    return self.tr.cached_calib()
        return self.tr.cached_calib()

    def check(self, poses):
        """Live check: the person takes each pose, telemetry pose / tilt are watched. [summary, ...]."""
        self.ui.say("\nLive check: take each pose when asked; the band's telemetry pose is watched for %g s."
                    % self.check_s)
        out = []
        for pose in poses:
            act = self.ui.ready("\nNow %s. %s" % (pose.upper(), INSTRUCTIONS[pose]), key=pose)
            if act == "skip":
                continue
            if act == "quit":
                break
            self.tr.drain()  # telemetry from before the person moved
            settle = self.clock() + POSE_SETTLE_S
            while self.clock() < settle:  # the band's pose needs ~3 s to follow the person
                self.tr.poll(min(settle - self.clock(), 0.5))
            samples = []
            deadline = self.clock() + self.check_s
            while self.clock() < deadline:
                for msg in self.tr.poll(min(deadline - self.clock(), 0.5)):
                    if msg.get("type") == "telemetry":
                        samples.append((pose_of(msg), tilt_of(msg)))
            res = summarize_check(pose, samples)
            self.ui.say("  " + format_check(res, self.check_s))
            out.append(res)
        if out:
            self.ui.say("live check: %d of %d poses detected as asked" % (sum(r["match"] for r in out), len(out)))
        return out

    def show(self):
        self.tr.drain()
        self._send(build_cmd("show"))
        kind, p = self.wait_for("show", SHORT_WAIT_S)
        if kind == "event":
            self.ui.say("band has: %s" % (" ".join(p.get("names") or []) or "nothing (not calibrated)"))
        elif kind == "refused":
            self.ui.say("the band refused calib show (%s): flash a firmware with calib support" % p["reason"])
        else:
            self.ui.say("no answer to calib show within %d s" % SHORT_WAIT_S)
            self._diagnose()
        got = self.stored()
        if got is not None:
            self.ui.say("status calib: [%s]" % ", ".join(got))
            missing = [x for x in CAPTURE_ITEMS if x not in got]
            if missing:
                self.ui.say("not calibrated: %s" % ", ".join(missing))
        else:
            self.ui.say("status calib: not reported (firmware without calib, or no status yet)")
        return 0 if kind == "event" else 1

    def clear(self):
        if not self.ui.confirm("Erase ALL calibration stored on the band (poses, resting HR, light)?"):
            self.ui.say("nothing changed")
            return 1
        self.tr.drain()
        self._send(build_cmd("clear"))
        kind, p = self.wait_for("clear", SHORT_WAIT_S)
        if kind == "event" and p["kind"] == "ok":
            self.ui.say("cleared: the band has no calibration now")
            if p.get("unsaved"):
                self.ui.say("WARNING: the erase was not saved to flash: the old calibration comes back after a restart")
            return 0
        if kind == "event":
            self.ui.say("clear failed: %s" % p["detail"])
        elif kind == "refused":
            self.ui.say("the band refused calib clear (%s)" % p["reason"])
        else:
            self.ui.say("no answer to calib clear within %d s" % SHORT_WAIT_S)
            self._diagnose()
        return 1

    def band_wizard(self, idle_s=WIZARD_IDLE_S):
        """Start the band's own STAND -> SIT -> LIE wizard and print its calib events until done / fail / abort."""
        self.tr.drain()
        self._send(build_cmd("wizard"))
        self.active = "wizard"  # stays set if Ctrl+C interrupts the wait: run() then sends calib cancel
        self.ui.say("Band wizard started: follow the band's OLED (STAND -> SIT -> LIE). Ctrl+C here cancels it.")
        code = self._follow_wizard(idle_s)
        self.active = None
        return code

    def _follow_wizard(self, idle_s):
        deadline = self.clock() + idle_s
        while True:
            left = deadline - self.clock()
            if left <= 0:
                self.ui.say("no calib event for %d s: giving up (the band may still be in its wizard)" % idle_s)
                self._diagnose()
                return 1
            for msg in self.tr.poll(min(left, 0.5)):
                if msg.get("type") == "log":
                    ref = self._log(msg)
                    if ref:
                        self.ui.say("the band refused calib wizard (%s)" % ref.lstrip("# ").strip())
                        return 1
                    continue
                p = calib_event(msg)
                if p is None:
                    continue
                deadline = self.clock() + idle_s
                if p["item"] == "wizard":
                    if p["kind"] == "done":
                        self.ui.say("  band: wizard done")
                        return 0
                    if p["kind"] == "fail":
                        step = p.get("step")
                        reason = p.get("reason") or "?"
                        hint = fail_hint(reason)
                        self.ui.say("  band: wizard FAILED%s (%s)%s" % (" at " + step if step else "", reason,
                                                                      (": " + hint) if hint else ""))
                        return 1
                    if p["kind"] == "abort":
                        self.ui.say("  band: wizard aborted (%s)" % (p.get("reason") or "?"))
                        return 1
                    self.ui.say("  band: %s" % p["detail"])
                elif p["kind"] in ("ok", "fail"):
                    for line in format_result(p["item"], p["kind"], p):
                        self.ui.say(line)
                elif p["kind"] == "start":
                    self.ui.say("  band: %s capturing %s s" % (p["item"], _fmt(p.get("secs") or "?")))
                else:
                    self.ui.say("  band: %s" % p["detail"])

    def cancel(self):
        """Ctrl+C: abort what we started on the band."""
        try:
            self.tr.send(build_cmd("cancel"))
            return True
        except Exception:  # noqa: BLE001  best effort on the way out
            return False


def summary_lines(results):
    lines = ["\nSummary:"]
    for item, status, p in results:
        if status == "ok":
            detail = format_result(item, status, p)[0].split(": OK", 1)[1].lstrip(", ")
            lines.append("  %-8s OK      %s" % (item, detail))
        elif status == "fail":
            lines.append("  %-8s FAILED  %s" % (item, (p or {}).get("reason", "")))
        else:
            lines.append("  %-8s %s" % (item, status.upper()))
    return lines


def run(a, tr, ui, clock=None):
    """Run the chosen mode on a started transport. Returns the exit code."""
    sess = Session(tr, ui, clock=clock, verbose=a.verbose, check_s=a.check_s)
    try:
        if a.show:
            return sess.show()
        if a.clear:
            return sess.clear()
        if a.band_wizard:
            return sess.band_wizard()
        if a.check_only:
            got = sess.stored()
            poses = [p for p in POSES if p in got] if got is not None else list(POSES)
            if not poses:
                ui.say("the band has no pose calibrated: run the calibration first")
                return 1
            res = sess.check(poses)
            return 0 if res and len(res) == len(poses) and all(r["match"] for r in res) else 1
        steps = a.steps_list
        ui.say("Calibrating %s: %s (retries %d)" % (getattr(tr, "dev", None) or "the band", ", ".join(steps),
                                                    a.retries))
        results = sess.run_steps(steps, a.retries)
        for line in summary_lines(results):
            ui.say(line)
        all_ok = all(st == "ok" for _, st, _ in results)
        if not a.no_check and not sess.quit and not any(st == "refused" for _, st, _ in results):
            got = sess.stored()
            ok_now = [it for it, st, _ in results if st == "ok"]
            poses = [p for p in POSES if p in ok_now or (got is not None and p in got)]
            if poses:
                sess.check(poses)
            elif any(p in steps for p in POSES):
                ui.say("live check skipped: no pose is calibrated")
        return 0 if all_ok else 1
    except KeyboardInterrupt:
        if sess.active and sess.cancel():
            ui.say("\ncancelled: sent calib cancel to the band")
        else:
            ui.say("\ncancelled")
        return 130


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0],
                                epilog=__doc__.split("\n\n", 1)[1],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group()
    g.add_argument("--hub", default="http://localhost:8080",
                   help="hub URL (default %(default)s): commands via POST /api/cmd, events via GET /api/stream")
    g.add_argument("--serial", metavar="COMx", help="talk to the band straight over USB (no hub on that port)")
    p.add_argument("--baud", type=int, default=115200, help="--serial baud rate (default %(default)s)")
    p.add_argument("--dev", help="armband id, e.g. arm-01 (hub mode: needed when the hub knows several armbands)")
    p.add_argument("--steps", default=DEFAULT_STEPS,
                   help="comma list of %s (default %s)" % (",".join(CAPTURE_ITEMS), DEFAULT_STEPS))
    p.add_argument("--retries", type=int, default=2, help="extra tries after a failed step (default %(default)s)")
    p.add_argument("--yes", "-y", action="store_true", help="no prompts: a %d s countdown before each capture "
                                                            "(--clear: no confirmation)" % COUNTDOWN_S)
    p.add_argument("--no-check", action="store_true", help="skip the live pose check after the steps")
    p.add_argument("--check-s", type=float, default=CHECK_S,
                   help="live check: watch telemetry this many seconds per pose (default %(default)s)")
    m = p.add_mutually_exclusive_group()
    m.add_argument("--show", action="store_true", help="ask the band what is stored (calib show + status)")
    m.add_argument("--clear", action="store_true", help="erase all calibration on the band (asks y/N unless --yes)")
    m.add_argument("--check-only", action="store_true", help="only the live pose check of the stored poses")
    m.add_argument("--band-wizard", action="store_true",
                   help="start the band's own OLED wizard (calib wizard) and follow its events")
    p.add_argument("--verbose", "-v", action="store_true",
                   help="show the commands sent, other calib events and the band's calib log lines")
    a = p.parse_args(argv)
    try:
        a.steps_list = parse_steps(a.steps)
    except ValueError as e:
        p.error(str(e))
    if a.retries < 0:
        p.error("--retries must be 0 or more")
    if a.check_s <= 0:
        p.error("--check-s must be more than 0")
    return a


def make_transport(a, ui):
    """Open the transport for the arguments (hub or serial) and pick the armband. Raises CalibError."""
    if a.serial:
        tr = SerialTransport(a.serial, a.baud, dev=a.dev)
        tr.start()
        ui.say("band on %s at %d baud" % (a.serial, a.baud))
        return tr
    tr = HubTransport(a.hub)
    state = tr.state()
    dev, note = pick_armband(state, a.dev)
    if dev is None:
        raise CalibError(note)
    if note:
        ui.say(note)
    rec = (state.get("devices") or {}).get(dev) or {}
    if rec and not rec.get("online"):
        ui.say("warning: the hub shows %s offline; trying anyway" % dev)
    tr.dev = dev
    tr.start()
    ui.say("hub %s, armband %s" % (tr.base, dev))
    return tr


def main(argv=None, transport=None, ui=None, clock=None):
    a = parse_args(argv)
    ui = ui or Ui(yes=a.yes)
    tr = transport
    try:
        if tr is None:
            tr = make_transport(a, ui)
        return run(a, tr, ui, clock)
    except CalibError as e:
        print("error: %s" % e, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130
    finally:
        if tr is not None and transport is None:
            tr.close()


if __name__ == "__main__":
    sys.exit(main())
