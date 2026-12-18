#!/usr/bin/env python3
"""SafeDor PC hub: ingest armband / robot JSON lines, store, dispatch the robot, serve the dashboard.

Sources (can be combined):
  --sim            spawn the PC simulator (arm-02 full_shift, arm-03 shade_light, robot-01)   stdlib only
  --serial COM5    real boards on USB (repeatable)                                           needs pyserial
  --mqtt host:port real boards on Wi-Fi                                                      needs paho-mqtt>=2

Message format: docs/DATA-CONTRACT.md. Dispatch policy: docs/ARCHITECTURE.md and docs/HUB.md.
"""
import argparse
import csv
import io
import json
import math
import os
import queue
import signal
import sqlite3
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(HERE, "web")
DEFAULT_DB = os.path.join(HERE, "data", "safedor.db")
FIRMWARE_DIR = os.path.normpath(os.path.join(HERE, "..", "firmware"))
DEFAULT_SIM_EXE = os.path.join(FIRMWARE_DIR, ".pio", "build", "native", "program.exe")
# Judge view (../../judge-view): served read-only under /judge/ so its pages reach /api/* on the same origin;
# /p3d/ = the proximity-3d app (three.js + the worker models) that the judge view's 3D worker imports.
JUDGE_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "judge-view"))
P3D_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "proximity-3d"))
STATIC_ROOTS = (("/judge/", JUDGE_DIR), ("/p3d/", P3D_DIR))
JUDGE_TYPES = {".html": "text/html; charset=utf-8", ".js": "application/javascript; charset=utf-8",
               ".css": "text/css; charset=utf-8", ".json": "application/json; charset=utf-8",
               ".svg": "image/svg+xml", ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg",
               ".webp": "image/webp", ".glb": "model/gltf-binary", ".md": "text/plain; charset=utf-8"}
PIO_EXE = r"C:\Users\User\.platformio\penv\Scripts\pio.exe"

TOPIC_ROOT = "safedor/v1"
RISK_RANK = {"ok": 0, "caution": 1, "warning": 2, "danger": 3}
MODES = ("idle", "going", "cooling", "returning")
KNOWN_CMDS = ("vibrate", "profile", "cooling", "cool", "env", "ping", "demo", "scn", "fall", "calib")
# Demo mode (armband virtual worker, docs/HUB.md section 8): {"cmd":"demo","on":bool,"ttl_s":60..7200},
# {"cmd":"scn","name":...}, {"cmd":"fall","action":...}. Heavy work is the existing "profile" work override.
DEMO_TTL_S = (60, 7200)
DEMO_SCENARIOS = ("fever", "dehydrated", "heatstroke", "clear")
FALL_ACTIONS = ("test", "cancel")
FALL_STATES = ("none", "check", "countdown", "help")
# Band calibration (armband, tools/band_calibrate.py): {"cmd":"calib","pose":<one of these>}. Captures: stand / sit /
# lie (gravity vector), rest_hr (60 s resting HR), shade / sun (light sensor); clear, show, wizard (the band's own
# OLED wizard), cancel. The band answers with "calib" events.
CALIB_ITEMS = ("stand", "sit", "lie", "rest_hr", "shade", "sun", "clear", "show", "wizard", "cancel")
IO_KEYS = ("vib", "buzzer", "button", "oled")
# "why" reasons that call the robot at warning: body reasons (firmware WHY_BODY: psi, core, hr, skin) and
# WBGT over the work-level limit. Heat index alone ("hi") only means a hot site; it never calls the robot.
BODY_REASONS = ("psi", "core", "hr", "skin")
ROBOT_REASONS = BODY_REASONS + ("wbgt",)
# Environment reasons ("wbgt" also carries the firmware's 1-h workload rule). The robot's fan cools a worker, not a
# site: an environment-only warning (no body reason) calls the robot only when the WBGT is the worker's own (its
# armband globe, wbgt_src in ENV_DISPATCH_SRC), at the lowest priority and for a capped job (docs/HUB.md section 5,
# rule 3b). WBGT from the site env (the robot's globe, in the sun) never calls it: the hub raises the advisory
# heat_advisory instead (rest / shade / water), as it does for heat index alone.
ENV_REASONS = ("wbgt", "hi", "sun")  # "sun" = minutes in hot sun (band light sensor): advisory only, never the robot
ENV_DISPATCH_SRC = ("local",)
# Simulated armband sensors (hub --sim, tools/sim_to_mqtt.py). The real armband carries the DS18B20 in a 40 mm black
# ball, so the simulated one has its globe too: its WBGT is its own (wbgt_src "local", sun or shade where the worker
# is). ARM_SENSORS_NO_GLOBE (--arm-no-globe) is the explicit no-globe mode: the robot's sun WBGT reaches the band as
# site env (wbgt_src "site").
DEFAULT_ARM_SENSORS = "ppg,skin,imu,amb,globe"
ARM_SENSORS_NO_GLOBE = "ppg,skin,imu,amb"
VIBE_PATTERNS = ("caution", "warning", "danger", "test")
# Device log lines (firmware lib/core, tools/fake_device.py) that mean "your command was refused".
CMD_REJECT_LOGS = ("# bad cmd", "# unknown cmd", "# bad vibrate", "# cool needs")
# Raw IMU recording lines (armband cmd imu_rec, tools/imu_record.py; USB only): counted, never kept as device logs
IMU_REC_LOGS = ("# imu ", "# wt ")
# ... and the ones that mean a robot refused a "cool" command (firmware robot_app.cpp onCommand).
COOL_REJECT_LOGS = ("# bad cmd cool:", "# cool needs")
WORK_LEVELS = ("auto", "light", "moderate", "heavy")
# Firmware device ids: char[DEV_ID_MAX] with DEV_ID_MAX 24 (firmware/include/config.h), so a "cool" target has
# 1-23 bytes (UTF-8, strlen). The firmware refuses a longer one ("# bad cmd cool: ... of 1-23 chars").
DEV_ID_MAX_BYTES = 23

# Policy constants (device time, ms). See docs/HUB.md.
CALM_HOLD_MS = 120000         # worker needs no robot this long -> release the robot ...
MIN_COOL_MS = 600000          # ... but only after at least 10 min of actual cooling (no shuttling)
REDISPATCH_COOLDOWN_MS = 600000  # after an auto release, no auto re-dispatch to that worker for 10 min (danger still goes)
RESEND_MS = 10000             # re-send a command that the device did not act on
MANUAL_STOP_HOLD_MS = 300000  # after a manual stop, no auto dispatch to that worker for 5 min
ADOPT_GUARD_MS = 30000        # after we told a robot to stop, do not "adopt" its stale cooling mode
# The hub stamps its own decisions with a device's extrapolated clock (last ts + receive age x pace). At high sim speed
# that can run a few device seconds ahead of the device's next message (pipe / scheduler delay x speed), so a message
# may carry a time slightly BEFORE a decision about it. Timers that start at a decision (adopt guard, re-dispatch
# cooldown, manual-stop hold, refusal hold, command re-send) accept such a negative age up to CLOCK_SLACK_MS; a larger
# step back is a clock jump and ends them. (Seen in the 4-h self test: a release stamped 1.8 s ahead of the robot's
# next "cooling" report made the hub adopt the job it had just ended.)
CLOCK_SLACK_MS = 30000
OFFLINE_MS = 10000            # no message for 10 s device time -> offline (dashboard, dispatch candidates)
ROBOT_STALE_MS = 30000        # robot telemetry older than this -> not used for dispatch
# Liveness of a running job: the robot or the target armband silent this long (its device time, measured with the
# hub's receive clock x sim speed) -> the hub acts (robot_offline / target_offline). Never less than
# LIVENESS_REAL_MIN_MS of real time, so pipe / scheduler hiccups at high simulation speed are not dropouts.
LIVENESS_MS = 30000
LIVENESS_REAL_MIN_MS = 2000
ENV_STALE_MS = 30000          # site env source silent this long (same measure) -> env_stale alert, WBGT UNKNOWN
ENV_SRC_FRESH_MS = 30000      # a site env source counts as current while it reported within this
ENV_PERIOD_MS_DEFAULT = 10000
# A robot that refuses "cool" for its current job this many times in a row (its "# bad cmd cool" log lines, Serial
# and simulator only: MQTT carries no logs) -> the hub ends the job, stops re-sending, raises the alert cmd_refused,
# and does not auto-dispatch that robot to that worker for REFUSE_HOLD_MS (robot clock).
CMD_REFUSE_MAX = 3
REFUSE_HOLD_MS = 300000
# Rule 3b cap: a pure environment-only job (dispatched for WBGT by the worker's own globe, priority 1, and no body
# reason seen since) ends at the latest this long after its dispatch (target's clock), whatever the robot did and
# whatever data is missing: a robot that never reports "cooling" (stuck, path blocked), a removed armband or a failed
# globe cannot keep the robot on a worker who never had a body reason. It usually ends earlier, at MIN_COOL_MS of
# actual cooling.
ENV_JOB_MAX_MS = 900000
# An auto job whose robot has not reported "cooling" this long after the dispatch (target's clock) -> alert
# robot_not_arrived for a person (robot stuck, path blocked, firmware). An environment-only job then ends (cap above);
# a job with a body reason is kept.
ARRIVE_MAX_MS = 900000
# Missing data is not calm (release_held), but it does not keep the robot forever either: a job whose release has been
# held this long (target's clock) is released and the hub raises the alert data_missing for a person to check the
# worker. No re-dispatch cooldown (this was not a calm release): a body reason with data dispatches at once.
RELEASE_HOLD_MAX_MS = 900000

TS_MAX = 4102444800000        # 2100-01-01: a larger (or negative) device ts is ignored, the hub stamps receive time
MAX_JSON_DEPTH = 8            # the contract nests 2 levels; deeper lines are rejected as bad
INT64 = 1 << 63               # SQLite INTEGER range

SIM_DEVICES = [  # (dev, role, scenario) spawned by --sim
    ("arm-02", "armband", "full_shift"),
    ("arm-03", "armband", "shade_light"),
    ("robot-01", "robot", "full_shift"),
]

# Telemetry columns stored in SQLite (contract fields + simulator truth).
TELEM_COLS = [
    ("role", "TEXT"), ("seq", "INTEGER"), ("tsync", "INTEGER"),
    ("hr", "REAL"), ("hr_q", "REAL"), ("hr_ok", "INTEGER"), ("skin", "REAL"),
    ("core", "REAL"), ("core_var", "REAL"), ("psi", "REAL"),
    ("act", "REAL"), ("act_lvl", "TEXT"),
    ("amb", "REAL"), ("rh", "REAL"), ("hi", "REAL"), ("globe", "REAL"),
    ("wbgt", "REAL"), ("wbgt_src", "TEXT"), ("wbgt_lim", "REAL"),
    ("light", "REAL"), ("sun", "INTEGER"), ("sun_min", "REAL"),  # light sensor: relative mV, sun now, hot-sun minutes
    ("sun_lim", "REAL"),  # its "go to the shade" limit (minutes) for the current work level
    ("risk", "TEXT"), ("why", "TEXT"), ("state", "TEXT"), ("cooling", "INTEGER"),
    ("mode", "TEXT"), ("target", "TEXT"), ("fan", "REAL"),
    ("bat_v", "REAL"), ("rssi", "REAL"), ("sensors", "TEXT"),
    # Demo marker (computed, not a contract field): NULL = demo off; demo on = the fields whose value came from the
    # band's virtual worker, joined with "," (demo.sim, e.g. "hr,skin,core"; "" = none). Those values are not measured.
    ("demo_sim", "TEXT"),
    ("truth_hr", "REAL"), ("truth_core", "REAL"), ("truth_skin", "REAL"),
]
EVENT_COLS = [("seq", "INTEGER"), ("ev", "TEXT"), ("risk", "TEXT"), ("prev", "TEXT"),
              ("mode", "TEXT"), ("target", "TEXT"), ("detail", "TEXT")]
STATUS_COLS = [("role", "TEXT"), ("fw", "TEXT"), ("online", "INTEGER"), ("uptime_s", "REAL"),
               ("sim", "INTEGER"), ("ip", "TEXT"), ("bat_v", "REAL"), ("rssi", "REAL"), ("sensors", "TEXT")]


def now_ms():
    return int(time.time() * 1000)


def log(msg):
    line = time.strftime("%H:%M:%S") + " " + msg
    try:
        print(line, flush=True)
    except UnicodeEncodeError:  # device text on a redirected stdout with a legacy code page
        try:
            print(line.encode("ascii", "backslashreplace").decode("ascii"), flush=True)
        except (OSError, ValueError):
            pass
    except (OSError, ValueError):  # stdout closed / broken pipe: logging must never stop the hub
        pass


_LOG_LAST = {}


def log_limited(key, msg, every_s=10.0):
    """log() at most once per every_s seconds per key (a flood of bad lines must not flood the log)."""
    now = time.time()
    last, n = _LOG_LAST.get(key, (0.0, 0))
    if now - last >= every_s:
        _LOG_LAST[key] = (now, 0)
        log(msg + (" (+%d similar not shown)" % n if n else ""))
    else:
        _LOG_LAST[key] = (last, n + 1)


def _num(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
        return None
    if isinstance(v, int) and not -INT64 <= v < INT64:
        return None
    return v


def _rank(v):
    """Risk rank of a value; anything that is not a known risk string is -1 (never a dict key error)."""
    return RISK_RANK.get(v, -1) if isinstance(v, str) else -1


def needs_robot(tel):
    """True when this armband telemetry should call the robot: risk danger, or warning with a body reason, or
    warning with WBGT over the limit measured by the worker's own globe (wbgt_src in ENV_DISPATCH_SRC) on a worn
    armband. Warning from heat index alone, from a WBGT that is not the worker's own (site env, none), or from the
    globe of a removed armband (it is not on the worker) does not: the robot cannot cool a hot site (env_advisory).
    No reasons known -> True (safety first)."""
    if not tel:
        return False
    rk = _rank(tel.get("risk"))
    if rk < 2:
        return False
    if rk >= 3:
        return True
    why = tel.get("why")
    if not isinstance(why, list) or not why:
        return True  # unknown reason: safety first
    if any(w in BODY_REASONS for w in why):
        return True
    return "wbgt" in why and tel.get("wbgt_src") in ENV_DISPATCH_SRC and tel.get("state") != "removed"


def need_priority(tel):
    """Dispatch / pre-emption priority of a worker (docs/HUB.md section 5):
    3 = danger with a body reason (or no reasons known: safety first), 2 = warning with a body reason (or danger
    from environment reasons only), 1 = warning from WBGT only, by the worker's own globe (an environment-only job,
    capped: rule 3b), 0 = does not need the robot (incl. WBGT from the site env and heat index alone)."""
    if not needs_robot(tel):
        return 0
    why = tel.get("why")
    known = isinstance(why, list) and bool(why)
    body = not known or any(w in BODY_REASONS for w in why)
    if _rank(tel.get("risk")) >= 3:
        return 3 if body else 2
    return 2 if body else 1


def env_advisory(tel):
    """True when the worker is at warning from environment reasons only (WBGT, heat index and / or time in hot sun,
    no body reason): the hub shows the advisory heat_advisory (rest / shade / water) while no robot is with that
    worker."""
    if not tel or _rank(tel.get("risk")) != 2:
        return False
    why = tel.get("why")
    if not isinstance(why, list) or not why or any(w in BODY_REASONS for w in why):
        return False
    return any(w in ENV_REASONS for w in why)


def id_bytes(s):
    """Length of a device id as the firmware counts it (UTF-8 bytes, strlen)."""
    return len(s.encode("utf-8", "replace"))


def valid_target(dev):
    """True if the firmware takes `dev` as a "cool" target: a string of 1..DEV_ID_MAX_BYTES bytes."""
    return isinstance(dev, str) and 1 <= id_bytes(dev) <= DEV_ID_MAX_BYTES


def check_cmd(name, cmd):
    """Validate a command against the firmware's strict parser (lib/core/json_io.cpp parseCommand): "v":1,
    cooling / cool need a bool "on", cool on:true needs a string "target" of 1-23 bytes (DEV_ID_MAX), vibrate
    needs a string "pattern". Returns an error string, or None when the device will accept it."""
    if cmd.get("v") != 1 or isinstance(cmd.get("v"), bool) or cmd.get("type") != "cmd":
        return "commands need \"v\":1 and \"type\":\"cmd\""
    if name in ("cooling", "cool"):
        if not isinstance(cmd.get("on"), bool):
            return "%s needs \"on\": true or false" % name
        tgt = cmd.get("target")
        if name == "cool" and cmd["on"] and (not isinstance(tgt, str) or not tgt):
            return "cool on needs target"
        if tgt is not None and not isinstance(tgt, str):
            return "target must be a device id string"
        # The robot refuses a longer target with on:true and ignores it with on:false; no device id is that long,
        # so a long target is a typo either way.
        if name == "cool" and tgt is not None and id_bytes(tgt) > DEV_ID_MAX_BYTES:
            return "cool target must be a device id of 1-%d bytes (firmware DEV_ID_MAX); got %d" % (
                DEV_ID_MAX_BYTES, id_bytes(tgt))
    elif name == "vibrate":
        if cmd.get("pattern") not in VIBE_PATTERNS:
            return "vibrate needs \"pattern\": one of %s" % ", ".join(VIBE_PATTERNS)
    elif name == "profile":
        for k in ("hr_rest", "age"):
            if k in cmd and cmd[k] is not None and _num(cmd[k]) is None:
                return "profile %s must be a number" % k
        if "work" in cmd and cmd["work"] is not None and cmd["work"] not in WORK_LEVELS:
            return "profile work must be one of %s" % ", ".join(WORK_LEVELS)
    elif name == "demo":
        if not isinstance(cmd.get("on"), bool):
            return "demo needs \"on\": true or false"
        ttl = cmd.get("ttl_s")
        if "ttl_s" in cmd and ttl is not None and (not isinstance(ttl, int) or isinstance(ttl, bool)
                                                    or not DEMO_TTL_S[0] <= ttl <= DEMO_TTL_S[1]):
            return "demo ttl_s must be a whole number of seconds, %d-%d" % DEMO_TTL_S
    elif name == "scn":
        if cmd.get("name") not in DEMO_SCENARIOS:
            return "scn needs \"name\": one of %s" % ", ".join(DEMO_SCENARIOS)
    elif name == "fall":
        if cmd.get("action") not in FALL_ACTIONS:
            return "fall needs \"action\": one of %s" % ", ".join(FALL_ACTIONS)
    elif name == "calib":
        if cmd.get("pose") not in CALIB_ITEMS:
            return "calib needs \"pose\": one of %s" % ", ".join(CALIB_ITEMS)
    return None


def sim_has_option(exe, opt):
    """True if the simulator's --help text mentions `opt` (e.g. "--body"). Unknown options make the C++ simulator
    exit with code 2, so the hub only passes options that this build has."""
    cmd = [sys.executable, "-I", exe, "--help"] if exe.lower().endswith(".py") else [exe, "--help"]
    try:
        p = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return False
    text = (p.stdout or b"") + (p.stderr or b"")
    return opt.encode("ascii") in text


def _safe_str(s):
    try:
        s.encode("utf-8")
        return s
    except UnicodeEncodeError:  # lone surrogate from a "\udXXX" escape: SQLite and print() would fail on it
        return s.encode("utf-8", "replace").decode("utf-8")


def _clean(v, depth=0):
    """Copy of a parsed JSON value that is safe to store and to re-serialise as strict JSON: NaN/inf -> None,
    ints outside int64 -> None, lone surrogates replaced. Raises ValueError when nested too deep."""
    if depth > MAX_JSON_DEPTH:
        raise ValueError("JSON nested deeper than %d levels" % MAX_JSON_DEPTH)
    if v is None or isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return _num(v)
    if isinstance(v, str):
        return _safe_str(v)
    if isinstance(v, list):
        return [_clean(x, depth + 1) for x in v]
    if isinstance(v, dict):
        return {_safe_str(k): _clean(x, depth + 1) for k, x in v.items()}
    return None


def parse_json(text, strict=False):
    """json.loads that never raises. Returns (value, n_nonfinite); (None, 0) when the text is not usable.
    NaN / Infinity / 1e999 become null (DATA-CONTRACT: no fake numbers); strict=True rejects them instead."""
    fixed = [0]

    def nonfinite(_s):
        if strict:
            raise ValueError("NaN / Infinity is not JSON")
        fixed[0] += 1
        return None

    def flt(s):
        f = float(s)
        return f if math.isfinite(f) else nonfinite(s)

    try:
        return _clean(json.loads(text, parse_constant=nonfinite, parse_float=flt)), fixed[0]
    except (ValueError, RecursionError):  # bad JSON, too deep, int with too many digits
        return None, 0


_NUM_FIELDS = frozenset([c for c, k in TELEM_COLS if k == "REAL"] + ["uptime_s"])
_BOOL_FIELDS = frozenset(["tsync", "hr_ok", "cooling", "online", "sim", "sun"])
_STR_FIELDS = frozenset(["act_lvl", "wbgt_src", "state", "ev", "detail", "fw", "ip", "src", "target"])


def normalize(msg):
    """Contract fields with the wrong JSON type become null (DATA-CONTRACT: missing = null), so the policy and
    the dashboard never meet e.g. a list where a risk string belongs. Unknown fields are kept as they are."""
    for k in list(msg):
        v = msg[k]
        if v is None:
            continue
        if k in _NUM_FIELDS:
            ok = _num(v) is not None
        elif k in _BOOL_FIELDS:
            ok = isinstance(v, bool)
        elif k in _STR_FIELDS:
            ok = isinstance(v, str)
        elif k in ("risk", "prev"):
            ok = isinstance(v, str) and v in RISK_RANK
        elif k == "mode":
            ok = isinstance(v, str) and v in MODES
        elif k == "role":
            ok = isinstance(v, str) and v in ("armband", "robot")
        elif k == "seq":
            ok = isinstance(v, int) and not isinstance(v, bool)
        elif k == "why":
            if isinstance(v, list):
                msg[k] = [w for w in v if isinstance(w, str)]
                continue
            ok = False
        elif k in ("sensors", "_truth"):
            ok = isinstance(v, dict)
        elif k == "acc":
            ok = isinstance(v, list) and len(v) == 3 and all(_num(x) is not None for x in v)
        elif k == "demo":  # null (demo off) or {"left_s": int, "sim": [str], "scn": [str]}
            ok = isinstance(v, dict)
            if ok:
                left = v.get("left_s")
                v["left_s"] = left if _num(left) is not None and left >= 0 else None
                for sub in ("sim", "scn"):
                    v[sub] = [x for x in v.get(sub) if isinstance(x, str)] if isinstance(v.get(sub), list) else []
        elif k == "fall_st":
            ok = isinstance(v, str) and v in FALL_STATES
        elif k == "fall_left_s":
            ok = _num(v) is not None and v >= 0
        elif k == "io":  # status: {"vib": bool, "buzzer": bool, "button": bool, "oled": bool}
            ok = isinstance(v, dict)
            if ok:
                for sub in list(v):
                    if not isinstance(v[sub], bool):
                        v[sub] = None
        else:
            continue
        if not ok:
            msg[k] = None
    return msg


def _col_value(v, kind):
    """Coerce one JSON value to an SQLite column value; wrong types become NULL."""
    if v is None:
        return None
    if kind == "REAL":
        return _num(v)
    if kind == "INTEGER":
        if isinstance(v, bool):
            return 1 if v else 0
        n = _num(v)
        if n is None:
            return None
        n = int(n)
        return n if -INT64 <= n < INT64 else None  # e.g. 1e300 would stop the SQLite writer
    if isinstance(v, (list, dict)):
        return json.dumps(v, separators=(",", ":"))
    if isinstance(v, str):
        return _safe_str(v)
    return str(v)


def fmt_dev_time(t):
    if t is None:
        return "--:--:--"
    try:
        return time.strftime("%H:%M:%S", time.localtime(t / 1000.0))
    except (OverflowError, OSError, ValueError):
        return "??:??:??"


# --------------------------------------------------------------------------------------------
# Storage: one writer thread, batched commits. Readers open their own connection (WAL mode).
# --------------------------------------------------------------------------------------------
class Store:
    def __init__(self, path):
        self.path = os.path.abspath(path)
        d = os.path.dirname(self.path)
        if d:
            os.makedirs(d, exist_ok=True)
        conn = sqlite3.connect(self.path)
        conn.execute("PRAGMA journal_mode=WAL")
        tcols = ", ".join("%s %s" % c for c in TELEM_COLS)
        ecols = ", ".join("%s %s" % c for c in EVENT_COLS)
        scols = ", ".join("%s %s" % c for c in STATUS_COLS)
        conn.executescript(
            "CREATE TABLE IF NOT EXISTS telemetry (id INTEGER PRIMARY KEY, run INTEGER, dev TEXT, ts INTEGER,"
            " t INTEGER, ts_rx INTEGER, %s, raw TEXT);"
            "CREATE TABLE IF NOT EXISTS events (id INTEGER PRIMARY KEY, run INTEGER, dev TEXT, ts INTEGER,"
            " t INTEGER, ts_rx INTEGER, %s, raw TEXT);"
            "CREATE TABLE IF NOT EXISTS status (id INTEGER PRIMARY KEY, run INTEGER, dev TEXT, ts_rx INTEGER, %s,"
            " raw TEXT);"
            "CREATE TABLE IF NOT EXISTS cmds (id INTEGER PRIMARY KEY, run INTEGER, dev TEXT, t INTEGER,"
            " ts_rx INTEGER, origin TEXT, cmd TEXT, sent INTEGER, raw TEXT);"
            % (tcols, ecols, scols))
        # Older files: add any missing column (never drop data).
        want = {"telemetry": TELEM_COLS, "events": EVENT_COLS, "status": STATUS_COLS, "cmds": []}
        for table, tc in want.items():
            have = {row[1] for row in conn.execute("PRAGMA table_info(%s)" % table)}
            for name, kind in [("run", "INTEGER")] + list(tc):
                if name not in have:
                    conn.execute("ALTER TABLE %s ADD COLUMN %s %s" % (table, name, kind))
        conn.executescript("CREATE INDEX IF NOT EXISTS ix_tel_run_dev_t ON telemetry(run, dev, t);"
                           "CREATE INDEX IF NOT EXISTS ix_ev_run_t ON events(run, t);")
        conn.commit()
        conn.close()
        # Every hub start is one "run". The simulator always starts at the same simulated time, so the
        # dashboard shows the current run only (API: all=1 for every run).
        self.run = now_ms()
        self.q = queue.Queue()
        self.thread = threading.Thread(target=self._run, name="db-writer", daemon=True)
        self.thread.start()

    def put(self, sql, params):
        self.q.put((sql, params))

    def insert(self, table, cols, vals):
        cols = ["run"] + list(cols)
        self.q.put(("INSERT INTO %s (%s) VALUES (%s)" % (table, ",".join(cols), ",".join("?" * len(cols))),
                    [self.run] + list(vals)))

    def _run(self):
        conn = sqlite3.connect(self.path, check_same_thread=False)
        conn.execute("PRAGMA journal_mode=WAL")
        conn.execute("PRAGMA synchronous=NORMAL")
        stop = False
        while not stop:
            item = self.q.get()
            if item is None:
                break
            batch = [item]
            deadline = time.monotonic() + 0.25
            while len(batch) < 5000:
                wait = deadline - time.monotonic()
                if wait <= 0:
                    break
                try:
                    nxt = self.q.get(timeout=wait)
                except queue.Empty:
                    break
                if nxt is None:
                    stop = True
                    break
                batch.append(nxt)
            try:
                with conn:
                    for sql, params in batch:
                        conn.execute(sql, params)
            except Exception:  # noqa: BLE001  one bad row must neither lose the batch nor stop this thread
                for sql, params in batch:
                    try:
                        with conn:
                            conn.execute(sql, params)
                    except Exception as e:  # noqa: BLE001
                        log_limited("db", "db error, row skipped: %s: %s" % (type(e).__name__, e))
        conn.close()

    def reader(self):
        c = sqlite3.connect(self.path, timeout=10)
        c.row_factory = sqlite3.Row
        return c

    def close(self):
        self.q.put(None)
        self.thread.join(10)


# --------------------------------------------------------------------------------------------
# Sources. Each has: name, kind, start(), stop(), send_cmd(dev, cmd) -> bool, send_env(env, devs)
# --------------------------------------------------------------------------------------------
class SimProcess:
    """One simulator process (one device). stdout -> ingest, commands -> stdin."""
    kind = "sim"

    def __init__(self, hub, exe, dev, role, scenario, args):
        self.hub, self.exe, self.dev, self.role, self.scenario = hub, exe, dev, role, scenario
        self.name = "sim:" + dev
        self.proc = None
        self.wlock = threading.Lock()
        self.returncode = None
        self.stderr_tail = []
        cmd = [sys.executable, "-u", exe] if exe.lower().endswith(".py") else [exe]
        cmd += ["--role", role, "--dev", dev, "--scenario", scenario, "--speed", str(args.speed)]
        if args.start:
            cmd += ["--start", args.start]
        if args.duration_min is not None:
            cmd += ["--duration-min", str(args.duration_min)]
        if args.seed is not None:
            cmd += ["--seed", str(args.seed)]
        if role == "armband" and args.arm_sensors and args.arm_sensors != "default":
            cmd += ["--sensors", args.arm_sensors]
        if role == "armband" and getattr(args, "body_pass", False):
            cmd += ["--body", args.body]  # only when this simulator build has --body (main() checks --help)
        if args.truth:
            cmd += ["--truth"]
        self.cmdline = cmd

    def start(self):
        self.proc = subprocess.Popen(self.cmdline, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, bufsize=0, cwd=os.path.dirname(self.exe) or None)
        threading.Thread(target=self._read_out, name=self.name + "-out", daemon=True).start()
        threading.Thread(target=self._read_err, name=self.name + "-err", daemon=True).start()

    def _read_out(self):
        for raw in iter(self.proc.stdout.readline, b""):
            try:  # keep draining stdout whatever happens, or the device blocks on a full pipe
                self.hub.ingest(raw.decode("utf-8", "replace"), self, hint_dev=self.dev)
            except Exception as e:  # noqa: BLE001  (ingest already guards; this is the last line)
                log_limited("read:" + self.name, "%s: line dropped (%s: %s)" % (self.name, type(e).__name__, e))
        self.returncode = self.proc.wait()
        log("%s exited with code %s" % (self.name, self.returncode))

    def _read_err(self):
        for raw in iter(self.proc.stderr.readline, b""):
            line = raw.decode("utf-8", "replace").rstrip()
            self.stderr_tail = (self.stderr_tail + [line])[-20:]
            if self.hub.args.verbose:
                log("[%s stderr] %s" % (self.dev, line))

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def send_line(self, line):
        if not self.running:
            return False
        with self.wlock:
            try:
                self.proc.stdin.write((line + "\n").encode("utf-8"))
                self.proc.stdin.flush()
                return True
            except (OSError, ValueError):
                return False

    def send_cmd(self, dev, cmd):
        return self.send_line(json.dumps(cmd, separators=(",", ":")))

    def send_env(self, env, armband_devs):
        if self.dev not in armband_devs:
            return
        line = dict(env)
        line["type"] = "cmd"
        line["cmd"] = "env"
        self.send_line(json.dumps(line, separators=(",", ":")))

    def stop(self):
        if self.proc is None:
            return
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()

    def info(self):
        return {"name": self.name, "kind": self.kind, "dev": self.dev, "scenario": self.scenario,
                "running": self.running, "code": self.returncode}


class SerialLink:
    """A board on a USB serial port. One JSON line per message; commands are written back as lines."""
    kind = "serial"

    def __init__(self, hub, port, baud):
        self.hub, self.port, self.baud = hub, port, baud
        self.name = "serial:" + port
        self.ser = None
        self.wlock = threading.Lock()
        self.stopping = False
        self.connected = False

    def start(self):
        import serial  # noqa: F401  (lazy: only needed in --serial mode)
        threading.Thread(target=self._run, name=self.name, daemon=True).start()

    def _run(self):
        import serial
        buf = b""
        while not self.stopping:
            try:
                # COM5, /dev/ttyACM0, or a pyserial URL such as socket://192.168.1.23:7000
                s = serial.serial_for_url(self.port, do_not_open=True)
                s.baudrate, s.timeout = self.baud, 0.3
                if not self.port.startswith(("socket://", "rfc2217://", "loop://")):
                    s.dtr = False  # do not hold the ESP32 in reset / boot mode
                    s.rts = False
                s.open()
                self.ser, self.connected = s, True
                log("%s open at %d baud" % (self.name, self.baud))
                while not self.stopping:
                    chunk = s.read(s.in_waiting or 1)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:  # a bad line must not close and reopen the port
                            self.hub.ingest(line.decode("utf-8", "replace"), self)
                        except Exception as e:  # noqa: BLE001
                            log_limited("read:" + self.name, "%s: line dropped (%s: %s)"
                                        % (self.name, type(e).__name__, e))
                    if len(buf) > 65536:
                        buf = b""
            except Exception as e:  # serial.SerialException, OSError
                if self.connected or not self.stopping:
                    log("%s: %s (retry in 2 s)" % (self.name, e))
            finally:
                self.connected = False
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
            for _ in range(20):
                if self.stopping:
                    break
                time.sleep(0.1)

    def send_line(self, line):
        with self.wlock:
            if self.ser is None:
                return False
            try:
                self.ser.write((line + "\n").encode("utf-8"))
                return True
            except Exception:
                return False

    def send_cmd(self, dev, cmd):
        return self.send_line(json.dumps(cmd, separators=(",", ":")))

    def send_env(self, env, armband_devs):
        if not any(self.hub.routes.get(d) is self for d in armband_devs):
            return
        line = dict(env)
        line["type"] = "cmd"
        line["cmd"] = "env"
        self.send_line(json.dumps(line, separators=(",", ":")))

    def stop(self):
        self.stopping = True

    def info(self):
        return {"name": self.name, "kind": self.kind, "port": self.port, "connected": self.connected}


class MqttLink:
    """MQTT broker link: subscribe device topics, publish commands and the retained site env."""
    kind = "mqtt"

    def __init__(self, hub, hostport, user=None, password=None):
        host, _, port = hostport.rpartition(":")
        if not host:
            host, port = hostport, "1883"
        self.hub, self.host, self.port = hub, host, int(port)
        self.user, self.password = user, password
        self.name = "mqtt:%s:%d" % (self.host, self.port)
        self.client = None
        self.connected = False

    def start(self):
        import paho.mqtt.client as mqtt  # lazy: only needed in --mqtt mode
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="safedor-hub-%d" % os.getpid())
        if self.user:
            c.username_pw_set(self.user, self.password)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        # An exception in a callback must never stop paho's network loop (that would stop ALL devices).
        c.suppress_exceptions = True
        c.reconnect_delay_set(1, 10)
        c.connect_async(self.host, self.port, keepalive=30)
        c.loop_start()
        self.client = c

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        if getattr(reason_code, "is_failure", False):
            log("%s connect failed: %s" % (self.name, reason_code))
            return
        self.connected = True
        log("%s connected" % self.name)
        client.subscribe([(TOPIC_ROOT + "/+/telemetry", 0), (TOPIC_ROOT + "/+/event", 1),
                          (TOPIC_ROOT + "/+/status", 1), (TOPIC_ROOT + "/+/motion", 0)])

    def _on_disconnect(self, client, userdata, flags, reason_code, properties=None):
        if self.connected:
            log("%s disconnected (%s)" % (self.name, reason_code))
        self.connected = False

    def _on_message(self, client, userdata, msg):
        try:
            parts = msg.topic.split("/")
            dev = parts[2] if len(parts) == 4 else None
            typ = parts[3] if len(parts) == 4 else None
            self.hub.ingest(msg.payload.decode("utf-8", "replace"), self, hint_dev=dev, hint_type=typ)
        except Exception as e:  # noqa: BLE001  (ingest already guards; this is the last line)
            log_limited("read:" + self.name, "%s: message dropped (%s: %s)" % (self.name, type(e).__name__, e))

    def send_cmd(self, dev, cmd):
        # Not connected: report "not sent" and do not publish. paho would queue a qos 1 message and deliver it
        # after the reconnect (a late, surprising vibrate / cool), while the API already answered "not sent".
        if self.client is None or not self.connected:
            return False
        r = self.client.publish("%s/%s/cmd" % (TOPIC_ROOT, dev), json.dumps(cmd, separators=(",", ":")), qos=1)
        return r.rc == 0

    def send_env(self, env, armband_devs):
        if self.client is not None:
            self.client.publish(TOPIC_ROOT + "/site/env", json.dumps(env, separators=(",", ":")), qos=1, retain=True)

    def stop(self):
        if self.client is not None:
            try:
                self.client.disconnect()
                self.client.loop_stop()
            except Exception:
                pass

    def info(self):
        return {"name": self.name, "kind": self.kind, "connected": self.connected}


# --------------------------------------------------------------------------------------------
# Hub core
# --------------------------------------------------------------------------------------------
class Hub:
    def __init__(self, args, store):
        self.args = args
        self.store = store
        self.lock = threading.RLock()
        self.devices = {}   # dev -> record (see _dev)
        self.routes = {}    # dev -> source that can reach it
        self.sources = []
        self.counts = {"lines": 0, "ok": 0, "bad": 0, "log": 0, "bad_version": 0, "nonfinite": 0, "cmds": 0,
                       "cmd_fail": 0, "cmd_rejected": 0, "dup_events": 0, "imu": 0, "imu_rec": 0}
        self.ev_seen = {}   # dev -> recent (seq, ev, ts) of events, to drop re-sent copies (see _ingest)
        self.newest_t = None
        self.newest_rx = None
        self.dispatch = {}  # robot dev -> dispatch record
        # Timers run on the clock of the device they are about (see _dev_now): a real NTP board and simulated
        # devices can share one hub.
        self.hold = {}      # armband dev -> its device time until which auto dispatch is suppressed
        self.released_at = {}  # armband dev -> its device time of the last auto release (re-dispatch cooldown)
        # armbands whose last auto release ended a pure environment-only job (rule 3b, no body reason during it): their
        # cooldown blocks only another environment-only dispatch; a body reason gets the robot at once.
        self.env_cooldown = set()
        self.stopped_at = {}  # robot dev -> its device time of our last "cool off"
        # robot dev -> {"target", "until"}: that robot refused "cool" for that worker CMD_REFUSE_MAX times; no auto
        # dispatch of the pair until "until" (robot clock). See _cool_refused.
        self.refuse_hold = {}
        # robot dev -> {"target", "returning"}: robot_not_arrived is active for that robot (it never reached the
        # target of its job). A robot still "going" to that target is not adopted as a new job meanwhile.
        self.not_arrived = {}
        # armband dev -> wbgt_seen: data_missing is active for that worker (its job was released after
        # RELEASE_HOLD_MAX_MS of release_held); cleared when its data is back.
        self.missing = {}
        self.alerts = {}    # key -> active hub alert {key, alert, dev, since, detail} (target_offline, robot_offline,
        #                     env_stale, cmd_refused, robot_not_arrived, data_missing, fall_help)
        # armband dev -> active heat_advisory {key, alert, dev, since, detail}: environment-only warning with no robot
        # at that worker (site WBGT, heat index alone, or an environment-only job that ended). Advice, not a fault:
        # kept apart from `alerts` (see _advisory_check).
        self.advisories = {}
        self.env_stale = None  # reason text while the site env is stale (WBGT UNKNOWN for armbands without a globe)
        self.env_had_globe = False  # a site env with a globe reading was sent at least once
        self.env = None
        self.env_sent_t = None
        self.env_period_ms = int(args.env_period_s * 1000)
        self.speed = float(args.speed) if args.sim else 1.0
        self.sim_info = None  # sim: {"exe", "body", "body_passed"} for /api/state
        self.subs = set()
        self.motion_subs = set()
        self.sub_lock = threading.Lock()
        self.stopping = threading.Event()
        self.bad_samples = []
        # The hub's receive clock (epoch ms). Tests replace it to run synthetic timelines without waiting.
        self.clock = now_ms

    # ---- helpers -------------------------------------------------------------------------
    def _dev(self, dev):
        r = self.devices.get(dev)
        if r is None:
            r = {"dev": dev, "role": None, "telemetry": None, "status": None, "last_t": None, "last_rx": None,
                 "data_rx": None, "pace": 1.0, "msgs": 0, "lost": 0, "seq": None, "online": True,
                 "warn_since": None, "need_since": None, "logs": [], "unavail": False}
            self.devices[dev] = r
        return r

    def now_t(self):
        """Newest device time seen + real time since, scaled by speed. Header clock / fallback only: the
        policy and online checks use each device's own clock (_dev_now, _age)."""
        if self.newest_t is None:
            return self.clock()
        sp = self.speed if self.speed > 0 else 1.0
        return int(self.newest_t + (self.clock() - self.newest_rx) * sp)

    def _age(self, r, wall=None):
        """Device-time ms since this device's last telemetry/event, from the hub's own receive clock times the
        device's pace (sim speed for simulator processes, else 1). Per device: devices on different clocks
        (simulated time vs a real NTP board) never make each other look offline."""
        if not r or r.get("data_rx") is None:
            return None
        wall = self.clock() if wall is None else wall
        return int(max(0, wall - r["data_rx"]) * r["pace"])

    def _silent(self, r, wall, limit=LIVENESS_MS):
        """True when a device has gone quiet for the policy: a retained online:false status (MQTT Last Will), or no
        telemetry/event for `limit` ms of its device time (_age) AND at least LIVENESS_REAL_MIN_MS of real time."""
        if not r or r.get("data_rx") is None or r.get("online") is False:
            return True
        real = max(0, wall - r["data_rx"])
        return real * r["pace"] > limit and real >= LIVENESS_REAL_MIN_MS

    def _dev_now(self, r, wall=None):
        """Current time on this device's own clock: its last device time + its age. None if never heard."""
        if not r or r.get("last_t") is None:
            return None
        return r["last_t"] + self._age(r, wall)

    def _clock(self, dev, wall=None):
        """_dev_now for a device id, falling back to the hub clock for a device never heard from."""
        t = self._dev_now(self.devices.get(dev), wall)
        return t if t is not None else self.now_t()

    def armbands(self):
        return [d for d, r in self.devices.items() if r["role"] == "armband"]

    # ---- ingest: every source calls this --------------------------------------------------
    def ingest(self, line, source, hint_dev=None, hint_type=None):
        """Every source calls this. Never raises: a line that breaks anything is counted as bad and ignored,
        so one bad device can stop neither a reader thread nor the MQTT network loop."""
        try:
            self._ingest(line, source, hint_dev, hint_type)
        except Exception as e:  # noqa: BLE001  last resort (RecursionError included); _ingest validates first
            with self.lock:
                self._bad(str(line))
            log_limited("ingest", "ingest error %s: %s | line: %.120s" % (type(e).__name__, e, line))

    def _ingest(self, line, source, hint_dev, hint_type):
        line = line.strip()
        if not line:
            return
        rx = self.clock()
        if line.startswith(IMU_REC_LOGS):  # 25 lines/s while a band records: would flush its real log lines
            with self.lock:
                self.counts["lines"] += 1
                self.counts["imu_rec"] += 1
            return
        if line.startswith("#"):
            actions = []
            with self.lock:
                self.counts["lines"] += 1
                self.counts["log"] += 1
                hint_dev = hint_dev or getattr(source, "last_dev", None)  # serial: last device on that port
                if hint_dev:
                    r = self._dev(hint_dev)
                    r["logs"] = (r["logs"] + [line[:200]])[-20:]
                if line.startswith(CMD_REJECT_LOGS):  # the device's strict parser refused a command we sent
                    self.counts["cmd_rejected"] += 1
                    log_limited("reject:%s" % hint_dev, "%s rejected a command: %s" % (hint_dev or "?", line[:160]))
                    if hint_dev and line.startswith(COOL_REJECT_LOGS):
                        self._cool_refused(hint_dev, line, actions)
            self._run_actions(actions)
            return
        msg, nonfinite = parse_json(line)  # cleaned: strict-JSON safe, depth-limited
        with self.lock:
            self.counts["lines"] += 1
            if not isinstance(msg, dict):
                self._bad(line)
                return
            v = msg.get("v")
            if v != 1 or isinstance(v, bool):
                self.counts["bad_version"] += 1
                self._bad(line)
                return
            normalize(msg)
            typ = msg.get("type") or hint_type
            dev = msg.get("dev") or hint_dev
            if typ == "imu":  # raw accelerometer batches for task-lab/ (cmd "imu"): not the hub's, not bad
                self.counts["imu"] += 1
                return
            if typ == "motion" or hint_type == "motion":
                # Ephemeral UI samples only. Never store them, advance the device
                # clock, run dispatch, or let them keep stale health data online.
                if (typ != "motion" or hint_type not in (None, "motion") or
                        not isinstance(dev, str) or hint_dev not in (None, dev) or
                        type(msg.get("base_seq")) is not int or type(msg.get("seq")) is not int):
                    self._bad(line)
                    return
                r = self.devices.get(dev)
                if (not r or not r["online"] or r["role"] != "armband" or
                        (r["telemetry"] or {}).get("seq") != msg["base_seq"] or
                        msg["seq"] <= r.get("motion_seq", -1)):
                    return
                r["motion_seq"] = msg["seq"]
                self.counts["ok"] += 1
                self.broadcast(dict(msg, dev=dev, type="motion", _rx=rx), motion=True)
                return
            if typ not in ("telemetry", "event", "status") or not isinstance(dev, str) or not dev:
                self._bad(line)
                return
            msg["type"], msg["dev"] = typ, dev  # MQTT: may come from the topic
            self.counts["ok"] += 1
            if nonfinite:
                self.counts["nonfinite"] += 1
            ts = _num(msg.get("ts"))
            if ts is not None and not 0 <= ts <= TS_MAX:
                ts = None
            if "ts" in msg and ts is None:
                msg["ts"] = None
            r = self._dev(dev)
            if typ == "event" and isinstance(msg.get("seq"), int):
                # The firmware re-sends an event whose MQTT delivery it could not confirm, so the same event can
                # arrive twice. Same dev + seq + ev + ts = the same event: count it, store and act on it once.
                key = (msg["seq"], msg.get("ev"), msg.get("ts"))
                seen = self.ev_seen.get(dev)
                if seen is None:
                    seen = self.ev_seen[dev] = []
                if key in seen:
                    self.counts["dup_events"] += 1
                    r["last_rx"] = rx
                    return
                seen.append(key)
                del seen[:-256]
            if msg.get("role") is not None:
                r["role"] = msg["role"]
            if msg.get("tsync") is False and typ != "status":
                t = rx  # no real clock on the device: the hub stamps its own receive time
            elif ts is not None and typ != "status":
                t = int(ts)
            else:
                # status (no ts), or ts missing / out of range: continue this device's own clock
                t = self._dev_now(r, rx)
                if t is None:
                    t = rx
            seq = msg.get("seq")
            # A late (re-sent) event carries its old seq: it must not move the device's seq back, or the next
            # telemetry would count the gap as lost messages.
            late = typ == "event" and isinstance(seq, int) and isinstance(r["seq"], int) and seq <= r["seq"]
            if not late and isinstance(seq, int) and isinstance(r["seq"], int) and seq > r["seq"] + 1:
                r["lost"] += seq - r["seq"] - 1
            if not late and isinstance(seq, int):
                r["seq"] = seq
            r["msgs"] += 1
            r["last_rx"] = rx
            if getattr(source, "kind", None) == "sim":
                r["pace"] = self.speed if self.speed > 0 else 1.0
            else:
                r["pace"] = 1.0
            if typ != "status":
                r["last_t"] = t
                r["data_rx"] = rx
                if self.newest_t is None or t >= self.newest_t:
                    self.newest_t, self.newest_rx = t, rx
            r["online"] = True
            if source is not None and hasattr(source, "send_cmd"):
                self.routes[dev] = source
                if source.kind == "serial":
                    source.last_dev = dev
            actions = []
            if typ == "telemetry":
                self._store_telemetry(dev, msg, ts, t, rx, line)
                r["telemetry"] = msg
                r.pop("motion_seq", None)
                if r["role"] == "armband":
                    if _rank(msg.get("risk")) < 2:
                        r["warn_since"] = None
                    elif r["warn_since"] is None:
                        r["warn_since"] = t
                    if not needs_robot(msg):
                        r["need_since"] = None
                    elif r["need_since"] is None:
                        r["need_since"] = t
                self._fall_check(dev, msg, t, actions)
                self._maybe_env(dev, r, msg, t, rx, actions)
                self._dispatch_eval(actions)
            elif typ == "event":
                self._store_event(dev, msg, ts, t, rx, line)
                self._fall_check(dev, msg, t, actions)
            else:
                self._store_status(dev, msg, rx, line)
                r["status"] = msg
                if msg.get("online") is False:
                    r["online"] = False
            out = dict(msg)
            out["_t"] = t
            out["_rx"] = rx
        self.broadcast(out)
        self._run_actions(actions)

    def _bad(self, line):
        self.counts["bad"] += 1
        self.bad_samples = (self.bad_samples + [line[:160]])[-5:]

    # ---- storage ---------------------------------------------------------------------------
    def _store_telemetry(self, dev, msg, ts, t, rx, raw):
        truth = msg.get("_truth") if isinstance(msg.get("_truth"), dict) else {}
        vals = []
        for name, kind in TELEM_COLS:
            if name.startswith("truth_"):
                vals.append(_col_value(truth.get(name[6:]), kind))
            elif name == "demo_sim":  # normalize(): demo is null or a dict whose "sim" holds strings only
                demo = msg.get("demo")
                vals.append(_col_value(",".join(demo["sim"]), kind) if isinstance(demo, dict) else None)
            else:
                vals.append(_col_value(msg.get(name), kind))
        cols = ["dev", "ts", "t", "ts_rx"] + [c for c, _ in TELEM_COLS] + ["raw"]
        self.store.insert("telemetry", cols, [dev, ts, t, rx] + vals + [raw])

    def _store_event(self, dev, msg, ts, t, rx, raw):
        vals = [_col_value(msg.get(c), k) for c, k in EVENT_COLS]
        cols = ["dev", "ts", "t", "ts_rx"] + [c for c, _ in EVENT_COLS] + ["raw"]
        self.store.insert("events", cols, [dev, ts, t, rx] + vals + [raw])

    def _store_status(self, dev, msg, rx, raw):
        vals = [_col_value(msg.get(c), k) for c, k in STATUS_COLS]
        cols = ["dev", "ts_rx"] + [c for c, _ in STATUS_COLS] + ["raw"]
        self.store.insert("status", cols, [dev, rx] + vals + [raw])

    def _hub_event(self, ev, detail, t, target=None, mode=None, extra=None):
        """Hub decisions go into the events table as dev='hub' and onto the live stream."""
        msg = {"v": 1, "type": "event", "dev": "hub", "ev": ev, "detail": detail, "ts": t, "target": target,
               "mode": mode}
        if extra:
            msg.update(extra)
        raw = json.dumps(msg, separators=(",", ":"))
        self._store_event("hub", msg, t, t, self.clock(), raw)
        return msg

    # ---- hub alerts ------------------------------------------------------------------------
    def _alert_on(self, key, name, dev, detail, t, actions, target=None, extra=None):
        """Raise a hub alert once (event `name`, dev='hub'); it stays in /api/state until _alert_off."""
        if key in self.alerts:
            return False
        self.alerts[key] = {"key": key, "alert": name, "dev": dev, "since": t, "detail": detail}
        ex = {"alert": name, "about": dev}
        ex.update(extra or {})
        actions.append(("event", self._hub_event(name, detail, t, target=target, extra=ex)))
        log("ALERT %s: %s" % (name, detail))
        return True

    def _alert_off(self, key, detail, t, actions):
        a = self.alerts.pop(key, None)
        if a is None:
            return
        actions.append(("event", self._hub_event("alert_clear", detail, t, target=a["dev"],
                                                 extra={"alert": a["alert"], "about": a["dev"]})))
        log("alert cleared %s: %s" % (a["alert"], detail))

    def _fall_check(self, dev, msg, t, actions):
        """fall_help: an armband's fall countdown ran out (event "help"; or telemetry fall_st "help" when that event
        was lost): the worker may be down, a person must go and check. Cleared by the band's help_clear or
        fall_cancel event, or when its telemetry reports any other fall_st (back to "none")."""
        key = "fall_help:" + dev
        if msg.get("type") == "event":
            ev = msg.get("ev")
            if ev == "help":
                self._alert_on(key, "fall_help", dev, "%s: possible fall (%s) and no response to the countdown: the "
                               "worker may be down, go and check now" % (dev, msg.get("detail") or "?"), t, actions,
                               target=dev)
            elif ev in ("help_clear", "fall_cancel") and key in self.alerts:
                self._alert_off(key, "%s: %s by %s" % (dev, "help cleared" if ev == "help_clear" else "fall cancelled",
                                                       msg.get("detail") or "?"), t, actions)
            return
        st = msg.get("fall_st")
        if st == "help":
            self._alert_on(key, "fall_help", dev, "%s: fall state HELP (no response to the countdown): the worker may "
                           "be down, go and check now" % dev, t, actions, target=dev)
        elif st in FALL_STATES and key in self.alerts:
            self._alert_off(key, "%s: fall state back to %s" % (dev, st), t, actions)

    # ---- site environment -----------------------------------------------------------------
    def _maybe_env(self, dev, r, msg, t, rx, actions):
        """Site env from the best current source: a robot with a globe, else an armband with its own globe
        (wbgt_src "local"), else a robot with air only. The current source is kept while it reports (no flipping
        between two robots); a better one (with a globe; a robot over an armband) takes over at once."""
        role = r["role"]
        globe = msg.get("globe") is not None
        if not globe and msg.get("amb") is None:
            return
        if role == "armband":
            if msg.get("wbgt_src") != "local" or not globe:
                return
        elif role != "robot":
            return
        r["env_src_rx"] = rx
        cur = self.env.get("src") if self.env else None
        if cur is not None and cur != dev:
            co = self.devices.get(cur)
            cur_fresh = (co is not None and co.get("env_src_rx") is not None and co.get("online") is not False
                         and (rx - co["env_src_rx"]) * co["pace"] < ENV_SRC_FRESH_MS)
            if cur_fresh:
                cur_globe = self.env.get("globe") is not None
                better = globe and (not cur_globe or (role == "robot" and co.get("role") == "armband"))
                if not better:
                    return
        elif (cur == dev and self.env_sent_t is not None and 0 <= t - self.env_sent_t < self.env_period_ms):
            return
        env = {"v": 1, "type": "env", "src": dev, "ts": t}
        for k in ("amb", "rh", "globe", "wbgt", "hi"):
            env[k] = _num(msg.get(k))
        self.env, self.env_sent_t = env, t
        if env["globe"] is not None:
            self.env_had_globe = True
        actions.append(("env", env))

    def _env_check(self, wall, actions):
        """env_stale: the site env exists but its source went silent (ENV_STALE_MS), or it lost its globe reading
        (a globe-less source took over after the globe source went quiet), while an online armband depends on it
        (wbgt_src not "local"). Its WBGT is then UNKNOWN, not calm: the armband drops site env 120 s after its ts and
        loses the "wbgt" reason. See _release_hold. A site that never had a globe reading is not "stale"."""
        reason, src = None, None
        if self.env is not None:
            src = self.env.get("src")
            so = self.devices.get(src)
            if so is None or self._silent(so, wall, ENV_STALE_MS):
                reason = "site env source %s %s" % (src, self._why_silent(so, wall))
            elif self.env.get("globe") is None and self.env_had_globe:
                reason = "site env from %s has no globe reading" % src
        deps = []
        if reason is not None:
            for a in self.armbands():
                ar = self.devices[a]
                if not self._silent(ar, wall) and (ar["telemetry"] or {}).get("wbgt_src") != "local":
                    deps.append(a)
        t = self._clock(src, wall) if src else self.now_t()
        if reason is not None and deps:
            self.env_stale = reason
            self._alert_on("env_stale", "env_stale", src, "%s: WBGT UNKNOWN for %s (not calm; no auto release on "
                           "missing data)" % (reason, ", ".join(sorted(deps))), t, actions)
        else:
            self.env_stale = None
            if "env_stale" in self.alerts:
                self._alert_off("env_stale", "site env current again (%s)" % (src or "-") if reason is None
                                else "no online armband depends on the site env", t, actions)

    # ---- robot dispatch policy -----------------------------------------------------------
    # Every timer runs on the clock of the device it is about: robot timers on that robot's clock, worker
    # timers on that armband's clock (_dev_now). So the policy is the same at any sim speed, and a real NTP
    # board can share the hub with simulated devices.
    @staticmethod
    def _new_dispatch(robot, target, rnow, anow, manual, adopted=False):
        # calm_since: since when (armband clock) the target has had no body-level need (need_priority < 2), the clock
        # of the release (rule 3). need: "body" / "env" (environment only, own globe: capped job, rule 3b) / "calm"
        # (the target's current need). env_job: dispatched for an environment-only need (priority 1, rule 3b); with
        # body_seen False it is a pure environment-only job (_env_only). body_seen: the target had a body-level need
        # at some time during the job. hold / hold_since: why and since when (armband clock) the release is held.
        return {"robot": robot, "target": target, "since": anow if anow is not None else rnow, "manual": manual,
                "adopted": adopted, "cool_sent_t": rnow, "arm_cooling": False, "arm_sent_t": None,
                "calm_since": None, "cool_start": None, "danger_seen": False, "wbgt_seen": False, "hold": None,
                "hold_since": None, "refused": 0, "need": None, "env_job": False, "body_seen": False}

    @staticmethod
    def _env_only(d):
        """A pure environment-only job (rule 3b): auto, dispatched for WBGT by the worker's own globe (priority 1), and
        no body-level need seen since. It is capped (ENV_JOB_MAX_MS), missing data does not hold it, a worker with a
        body reason may pre-empt it (rule 5), and its release sets only the environment-only cooldown (rule 4)."""
        return not d["manual"] and bool(d.get("env_job")) and not d["body_seen"]

    def _held(self, a, anow):
        """Manual-stop hold active for this worker (its clock)."""
        h = self.hold.get(a)
        return h is not None and anow is not None and 0 <= h - anow <= MANUAL_STOP_HOLD_MS + CLOCK_SLACK_MS

    def _cooldown(self, a, anow):
        """Re-dispatch cooldown after an auto release active for this worker (its clock)."""
        rel = self.released_at.get(a)
        return rel is not None and anow is not None and -CLOCK_SLACK_MS <= anow - rel < REDISPATCH_COOLDOWN_MS

    def _refused(self, robot, a, wall):
        """True while `robot` must not be auto-dispatched to worker `a`: it refused "cool" for `a` (_cool_refused)."""
        h = self.refuse_hold.get(robot)
        if h is None or h["target"] != a:
            return False
        rnow = self._clock(robot, wall)
        return 0 <= h["until"] - rnow <= REFUSE_HOLD_MS + CLOCK_SLACK_MS

    def _cool_refused(self, robot, line, actions):
        """A robot logged that it refused a "cool" command. CMD_REFUSE_MAX refusals in a row for its current job
        (the robot never acted on it in between) -> end the job without re-sending, raise cmd_refused, and hold the
        (robot, worker) pair for auto dispatch for REFUSE_HOLD_MS. Otherwise the hub would re-send the refused
        command every RESEND_MS forever, the robot would stay idle, and the job would block dispatch for others."""
        d = self.dispatch.get(robot)
        if d is None:
            return
        d["refused"] += 1
        if d["refused"] < CMD_REFUSE_MAX:
            return
        tgt = d["target"]
        rnow = self._clock(robot)
        self.refuse_hold[robot] = {"target": tgt, "until": rnow + REFUSE_HOLD_MS}
        detail = ("%s refused cool for %s %d times (%s): %s job ended, command not re-sent; no auto dispatch of %s "
                  "to %s for %d min" % (robot, tgt, d["refused"], line[2:120], "manual" if d["manual"] else "auto",
                                         robot, tgt, REFUSE_HOLD_MS // 60000))
        self._alert_on("cmd_refused:" + robot, "cmd_refused", robot, detail, rnow, actions, target=tgt,
                       extra={"robot": robot})
        if d["arm_cooling"]:
            actions.append(("cmd", tgt, {"v": 1, "type": "cmd", "cmd": "cooling", "on": False}, "auto"))
        self.dispatch.pop(robot, None)

    def _refuse_check(self, wall, actions):
        """End a refusal hold (and its cmd_refused alert) when its time is over, or when the robot does go to /
        cool that worker after all (it took the command, e.g. one sent by hand)."""
        for robot, h in list(self.refuse_hold.items()):
            rr = self.devices.get(robot) or {}
            rt = rr.get("telemetry") or {}
            took = rt.get("mode") in ("going", "cooling") and rt.get("target") == h["target"]
            if took or not self._refused(robot, h["target"], wall):
                self.refuse_hold.pop(robot, None)
                self._alert_off("cmd_refused:" + robot, "%s %s" % (
                    robot, "took a cool command for %s" % h["target"] if took
                    else "refusal hold for %s over: auto dispatch may try again" % h["target"]),
                    self._clock(robot, wall), actions)

    def _release_hold(self, d, at):
        """Why a calm-looking target must NOT be released: its "calm" may only be missing data. None = no hold.
        Not used for a pure environment-only job (_env_only): it never had body evidence to protect, so missing data
        does not keep the robot there (rule 3b)."""
        return self._missing_data(at, d["wbgt_seen"])

    def _missing_data(self, at, wbgt_seen):
        if at.get("state") == "removed":
            return "armband removed: body data missing"
        if at.get("wbgt") is None and wbgt_seen:
            return "WBGT became unknown during the job (%s)" % ("site env stale" if self.env_stale else "no globe data")
        if self.env_stale and at.get("wbgt_src") != "local":
            return "site env stale: WBGT unknown"
        return None

    def _not_arrived_on(self, robot, d, rt, t, actions):
        """robot_not_arrived: the robot has not reported "cooling" ARRIVE_MAX_MS after the dispatch of an auto job."""
        if robot in self.not_arrived:
            return
        tgt = d["target"]
        self.not_arrived[robot] = {"target": tgt, "returning": False}
        self._alert_on("robot_not_arrived:" + robot, "robot_not_arrived", robot, (
            "%s has not reached %s %d min after the dispatch (robot reports %s%s): %s; check the robot (stuck, path "
            "blocked)" % (robot, tgt, ARRIVE_MAX_MS // 60000, rt.get("mode") or "?",
                          " %s" % rt.get("target") if rt.get("target") else "",
                          "environment-only job ended" if self._env_only(d)
                          else "job kept (the worker has had a body reason)")), t, actions, target=tgt,
            extra={"robot": robot})

    def _alert_checks(self, wall, actions):
        """Clear robot_not_arrived when the robot reports "cooling" (it reached a worker) or is back "idle" after
        "returning" (it can move; a robot that never left idle stays flagged), and data_missing when the worker's
        armband reports with data again (worn, WBGT known)."""
        for robot, na in list(self.not_arrived.items()):
            rr = self.devices.get(robot) or {}
            mode = (rr.get("telemetry") or {}).get("mode")
            if mode == "returning":
                na["returning"] = True
            if mode == "cooling" or (mode == "idle" and na["returning"]):
                self.not_arrived.pop(robot, None)
                self._alert_off("robot_not_arrived:" + robot, "%s %s" % (
                    robot, "reached a worker (cooling)" if mode == "cooling" else "is back idle: available again"),
                    self._clock(robot, wall), actions)
        for a, wbgt_seen in list(self.missing.items()):
            ar = self.devices.get(a) or {}
            at = ar.get("telemetry")
            if at and self._missing_data(at, wbgt_seen) is None:
                self.missing.pop(a, None)
                self._alert_off("data_missing:" + a, "%s reports with data again (risk %s)" % (a, at.get("risk")),
                                self._clock(a, wall), actions)

    def _job_priority(self, d, wall):
        """Priority of a running job = need_priority of its target, except that a job that has seen its target at
        danger keeps priority 3 until it has cooled MIN_COOL_MS (counted from dispatch while still going): two
        workers at danger never make the robot shuttle between them."""
        ar = self.devices.get(d["target"]) or {}
        p = need_priority(ar.get("telemetry") or {})
        if d["danger_seen"] and p < 3:
            anow = self._dev_now(ar, wall)
            ref = d["cool_start"] if d["cool_start"] is not None else d["since"]
            if anow is None or ref is None or anow - ref < MIN_COOL_MS:
                p = 3
        return p

    def _liveness(self, wall, actions):
        """Robot offline -> unavailable + job ended; target armband offline -> auto job ended. Runs on every
        telemetry message and on the hub tick, so a silent device never leaves the policy waiting."""
        for robot, rr in list(self.devices.items()):
            if rr["role"] != "robot" or not rr["telemetry"]:
                continue
            silent = self._silent(rr, wall)
            key = "robot_offline:" + robot
            rnow = self._clock(robot, wall)
            if silent and not rr["unavail"]:
                rr["unavail"] = True
                d = self.dispatch.get(robot)
                detail = "%s %s: unavailable, no dispatch until it reports again" % (robot, self._why_silent(rr, wall))
                if d is not None:
                    detail += "; job for %s ended" % d["target"]
                self._alert_on(key, "robot_offline", robot, detail, rnow, actions,
                               target=d["target"] if d else None, extra={"robot": robot})
                if d is not None:
                    self._end_job(robot, d, actions)
            elif not silent and rr["unavail"]:
                rr["unavail"] = False
                self._alert_off(key, "%s reports again: available for dispatch" % robot, rnow, actions)
        for robot, d in list(self.dispatch.items()):
            tgt = d["target"]
            ar = self.devices.get(tgt)
            if ar is None or ar.get("data_rx") is None or not self._silent(ar, wall):
                continue  # a manual job to a device never heard has nothing to watch
            anow = self._clock(tgt, wall)
            detail = "%s (target of %s) %s: %s" % (
                tgt, robot, self._why_silent(ar, wall),
                "manual job kept (a person sent the robot)" if d["manual"] else "cooling stopped, robot sent back")
            self._alert_on("target_offline:" + tgt, "target_offline", tgt, detail, anow, actions, target=tgt,
                           extra={"robot": robot})
            if not d["manual"]:
                self._end_job(robot, d, actions)
        for key in [k for k in self.alerts if k.startswith("target_offline:")]:
            a = key.split(":", 1)[1]
            ar = self.devices.get(a)
            if ar is not None and not self._silent(ar, wall):
                self._alert_off(key, "%s reports again" % a, self._clock(a, wall), actions)

    def _why_silent(self, r, wall):
        if r and r.get("online") is False:
            return "reported offline (online:false, e.g. MQTT Last Will)"
        age = self._age(r, wall)
        return "silent" if age is None else "silent for %d s" % (age // 1000)

    def _end_job(self, robot, d, actions):
        """End a job because a device went silent: robot cool off + armband cooling off. No re-dispatch cooldown
        (this was not a calm release); the event is the alert itself."""
        tgt = d["target"]
        actions.append(("cmd", robot, {"v": 1, "type": "cmd", "cmd": "cool", "target": tgt, "on": False}, "auto"))
        actions.append(("cmd", tgt, {"v": 1, "type": "cmd", "cmd": "cooling", "on": False}, "auto"))
        self.stopped_at[robot] = self._clock(robot)
        self.dispatch.pop(robot, None)

    def _dispatch_eval(self, actions):
        """Run the dispatch policy (docs/HUB.md section 5)."""
        wall = self.clock()
        self._liveness(wall, actions)
        self._env_check(wall, actions)
        self._refuse_check(wall, actions)
        self._alert_checks(wall, actions)
        robots = [d for d, r in self.devices.items() if r["role"] == "robot" and r["telemetry"]]
        for robot in robots:
            rr = self.devices[robot]
            if rr["unavail"]:
                continue  # offline: its job was ended by _liveness; nothing to adopt until it reports again
            rt = rr["telemetry"]
            rnow = self._dev_now(rr, wall)
            mode, rtarget = rt.get("mode"), rt.get("target")  # normalized: str in MODES / str / None
            d = self.dispatch.get(robot)
            if (d is None and mode in ("going", "cooling") and rtarget in self.devices
                    and not self._silent(self.devices[rtarget], wall)):
                st = self.stopped_at.get(robot)
                na = self.not_arrived.get(robot)
                # a robot message with a time slightly before our stop (extrapolated clock) is still "just stopped":
                # it reports the cooling it did before it took the cool off; adopting it re-creates the job. A robot
                # still "going" to the target it never reached (robot_not_arrived) is stuck, not on a job: adopting
                # it would re-create the job the cap just ended, again and again.
                stuck = na is not None and mode == "going" and rtarget == na["target"]
                if not stuck and (st is None or not -CLOCK_SLACK_MS <= rnow - st <= ADOPT_GUARD_MS):
                    anow = self._dev_now(self.devices[rtarget], wall)
                    d = self.dispatch[robot] = self._new_dispatch(robot, rtarget, rnow, anow, manual=False,
                                                                  adopted=True)
                    # a job adopted for an environment-only need is capped like one the hub dispatched (rule 3b)
                    d["env_job"] = need_priority(self.devices[rtarget]["telemetry"] or {}) == 1
                    actions.append(("event", self._hub_event("dispatch_adopt", "%s already %s %s" % (
                        robot, mode, rtarget), d["since"], target=rtarget, extra={"robot": robot})))
            if d is None:
                continue
            tgt = d["target"]
            ar = self.devices.get(tgt) or {}
            at = ar.get("telemetry") or {}
            anow = self._dev_now(ar, wall)
            if need_priority(at) >= 3:
                d["danger_seen"] = True
            if at.get("wbgt") is not None:
                d["wbgt_seen"] = True
            if mode in ("going", "cooling") and rtarget == tgt:
                d["refused"] = 0  # the robot acts on this job: earlier refusals were not "in a row"
            # Robot did not act on "cool" (still idle, or busy with another target after a pre-emption): send it
            # again (robot clock).
            if (mode == "idle" or (mode in ("going", "cooling") and rtarget != tgt)) and (
                    d["cool_sent_t"] is None or not -CLOCK_SLACK_MS <= rnow - d["cool_sent_t"] < RESEND_MS):
                d["cool_sent_t"] = rnow
                actions.append(("cmd", robot, {"v": 1, "type": "cmd", "cmd": "cool", "target": tgt, "on": True},
                                "auto"))
            # While the robot cools this worker, the armband must know (sim: cools the virtual body).
            if mode == "cooling" and rtarget == tgt:
                if d["cool_start"] is None:
                    d["cool_start"] = anow  # armband clock: the minimum cooling time counts from here
                need = not d["arm_cooling"] or (at.get("cooling") is False and d["arm_sent_t"] is not None
                                                and anow is not None
                                                and not -CLOCK_SLACK_MS <= anow - d["arm_sent_t"] < RESEND_MS)
                if need:
                    d["arm_cooling"], d["arm_sent_t"] = True, anow
                    actions.append(("cmd", tgt, {"v": 1, "type": "cmd", "cmd": "cooling", "on": True}, "auto"))
            elif d["arm_cooling"]:
                d["arm_cooling"], d["arm_sent_t"] = False, anow
                actions.append(("cmd", tgt, {"v": 1, "type": "cmd", "cmd": "cooling", "on": False}, "auto"))
            # Release (rule 3): the worker has had no body-level need (need_priority < 2) for 120 s (armband clock)
            # AND, if the robot started cooling, it cooled for at least MIN_COOL_MS. No body-level need = risk <=
            # caution, warning from heat index or site WBGT only (needs_robot False: a hot site does not hold the
            # robot), or (rule 3b) warning from WBGT by the worker's own globe only: such an environment-only need
            # gets the robot for MIN_COOL_MS of actual cooling, then the job ends and the re-dispatch cooldown
            # applies; a body reason during the job makes it a normal job (it stays while the body reason does).
            # So a robot never stays on one worker all shift unless that worker keeps a body reason. Calm that
            # may only be missing data (WBGT unknown, armband removed) does not count (_release_hold), for at most
            # RELEASE_HOLD_MAX_MS (then release + alert data_missing). A pure environment-only job (_env_only) is
            # never held and ends at the latest ENV_JOB_MAX_MS after its dispatch (robot stuck, band removed, globe
            # failed). An auto job whose robot never reached "cooling" in ARRIVE_MAX_MS raises robot_not_arrived.
            if not d["manual"] and ar.get("last_t") is not None:
                lt = ar["last_t"]
                pr = need_priority(at)
                d["need"] = "body" if pr >= 2 else ("env" if pr == 1 else "calm")
                if pr >= 2:
                    d["body_seen"] = True
                env_only = self._env_only(d)
                waited = None if d["since"] is None else lt - d["since"]  # since the dispatch (armband clock)
                if d["cool_start"] is None and waited is not None and waited >= ARRIVE_MAX_MS:
                    self._not_arrived_on(robot, d, rt, lt, actions)
                if env_only and waited is not None and waited >= ENV_JOB_MAX_MS:
                    cooled = None if d["cool_start"] is None else lt - d["cool_start"]
                    self._release(robot, d, actions, "auto", (
                        "environment-only job (WBGT by its own globe, no body reason during it) capped at %d min "
                        "after the dispatch (%s; %s at %s: %s); re-dispatch cooldown %d min for an environment-only "
                        "need (a body reason still dispatches)" % (
                            ENV_JOB_MAX_MS // 60000, "the robot never started cooling" if cooled is None
                            else "cooled %d min" % (cooled // 60000), tgt, at.get("risk"),
                            ",".join(at.get("why") or []) or "-", REDISPATCH_COOLDOWN_MS // 60000)))
                elif pr < 2:
                    hold = None if env_only else self._release_hold(d, at)
                    if hold:
                        if d["hold"] != hold:
                            actions.append(("event", self._hub_event("release_held", "%s stays with %s: %s" % (
                                robot, tgt, hold), lt, target=tgt, extra={"robot": robot})))
                        if d["hold_since"] is None or lt < d["hold_since"]:
                            d["hold_since"] = lt
                        d["hold"], d["calm_since"] = hold, None
                        if lt - d["hold_since"] >= RELEASE_HOLD_MAX_MS:
                            self.missing[tgt] = d["wbgt_seen"]
                            self._alert_on("data_missing:" + tgt, "data_missing", tgt, (
                                "%s: %s for %d min during a job with a body reason: %s released (missing data is "
                                "not calm, but the robot cannot wait forever); a person must check the worker"
                                % (tgt, hold, RELEASE_HOLD_MAX_MS // 60000, robot)), lt, actions, target=tgt,
                                extra={"robot": robot})
                            self._release(robot, d, actions, "auto", "release held %d min (%s): data still missing, "
                                          "alert data_missing; no re-dispatch cooldown" % (
                                              RELEASE_HOLD_MAX_MS // 60000, hold), cooldown=False)
                    elif d["calm_since"] is None or lt < d["calm_since"]:
                        d["hold"], d["hold_since"], d["calm_since"] = None, None, lt
                    elif lt - d["calm_since"] >= CALM_HOLD_MS:
                        cooled = None if d["cool_start"] is None else lt - d["cool_start"]
                        if pr == 0:  # needs no robot: no minimum if the robot never got there
                            done = cooled is None or cooled < 0 or cooled >= MIN_COOL_MS
                        else:  # environment-only need: the robot stays for its minimum of actual cooling
                            done = cooled is not None and (cooled < 0 or cooled >= MIN_COOL_MS)
                        if done and pr == 0:
                            self._release(robot, d, actions, "auto", "%s at %s%s%s for %d s%s%s" % (
                                tgt, at.get("risk"), "" if _rank(at.get("risk")) < 2 else " (%s: no robot need)" % (
                                    ",".join(at.get("why") or []) or "-"),
                                ", armband removed" if at.get("state") == "removed" else "", CALM_HOLD_MS // 1000,
                                "" if cooled is None else ", cooled %d min" % (cooled // 60000),
                                "; environment-only job (no body reason during it): re-dispatch cooldown %d min for "
                                "an environment-only need only" % (REDISPATCH_COOLDOWN_MS // 60000) if env_only
                                else ""))
                        elif done:
                            self._release(robot, d, actions, "auto", (
                                "environment-only need (%s, own globe): cooled %d min, no body reason for %d s%s; "
                                "the robot cannot cool the site, re-dispatch cooldown %d min%s" % (
                                    ",".join(at.get("why") or []), cooled // 60000, (lt - d["calm_since"]) // 1000,
                                    "" if d["body_seen"] else " (none during the job)",
                                    REDISPATCH_COOLDOWN_MS // 60000,
                                    "" if d["body_seen"] else " for an environment-only need (a body reason still "
                                                              "dispatches)")))
                else:
                    d["hold"], d["hold_since"], d["calm_since"] = None, None, None
        # New dispatch: any idle robot without a job takes the worker most at risk (need_priority first, then the
        # one that needed the robot longest). This is a safety queue, not a ranking of workers.
        targeted = {d["target"] for d in self.dispatch.values()}
        for robot in robots:
            rr = self.devices[robot]
            rt = rr["telemetry"]
            if robot in self.dispatch or rt.get("mode") != "idle" or rr["unavail"]:
                continue
            age = self._age(rr, wall)
            if age is None or age > ROBOT_STALE_MS:
                continue
            cands = []
            for a, pr, since in self._candidates(wall, targeted):
                if not self._refused(robot, a, wall):
                    cands.append((-pr, since, a))
            if not cands:
                continue
            cands.sort()
            tgt = cands[0][2]
            at = self.devices[tgt]["telemetry"]
            d = self.dispatch[robot] = self._new_dispatch(robot, tgt, self._dev_now(rr, wall),
                                                          self._dev_now(self.devices[tgt], wall), manual=False)
            pr0 = -cands[0][0]
            d["danger_seen"] = pr0 >= 3
            d["body_seen"] = pr0 >= 2
            d["env_job"] = pr0 == 1  # kept whatever the priority at release: rule 4 cooldown, rule 5 pre-emption
            d["need"] = "body" if pr0 >= 2 else "env"
            targeted.add(tgt)
            actions.append(("cmd", robot, {"v": 1, "type": "cmd", "cmd": "cool", "target": tgt, "on": True}, "auto"))
            # Demo risk dispatches on purpose (the stage demo shows band -> hub -> robot); the event says so.
            demo = at.get("demo")
            actions.append(("event", self._hub_event("dispatch", "%s -> %s (risk %s: %s)%s%s" % (
                robot, tgt, at.get("risk"), ",".join(at.get("why") or []) or "?",
                "" if pr0 >= 2 else "; environment only, own globe: priority 1, released after %d min of cooling "
                                    "unless a body reason appears" % (MIN_COOL_MS // 60000),
                "; DEMO: %s from the band's virtual worker" % (",".join(demo["sim"]) or "no field")
                if isinstance(demo, dict) else ""),
                d["since"], target=tgt, extra={"robot": robot, "priority": pr0})))
        # Pre-emption (rule 5), every robot busy: a waiting worker at danger with a body reason (priority 3) takes the
        # robot from the auto job with the lowest priority below 3; a waiting worker with a body reason at warning
        # (priority 2) takes it from a pure environment-only job (_env_only: own-globe WBGT, no body reason during
        # the job, now below priority 2), else the safety queue would run backwards (a rising core waiting up to
        # 10 min of cooling behind a hot globe). A job with a body reason is pre-empted only by danger (no shuttling
        # between two body reasons); manual jobs never. The highest priority waiting goes first, then the longest.
        waiting = sorted((-pr, since, a) for a, pr, since in self._candidates(wall, targeted) if pr >= 2)
        for npr, _, a in waiting:
            pr = -npr
            best = None
            for robot, d in self.dispatch.items():
                rr = self.devices.get(robot)
                if d["manual"] or rr is None or rr["unavail"] or self._refused(robot, a, wall):
                    continue
                jp = self._job_priority(d, wall)
                if pr < 3 and not (self._env_only(d) and jp < 2):
                    continue
                if jp < 3 and (best is None or jp < best[0]):
                    best = (jp, robot, d)
            if best is None:
                continue
            targeted.discard(best[2]["target"])
            targeted.add(a)
            self._preempt(best[1], best[2], a, best[0], pr, wall, actions)
        self._advisory_check(wall, actions)

    def _advisory_check(self, wall, actions):
        """heat_advisory: an online worker at warning from environment reasons only (env_advisory) with no robot job.
        The robot is not sent for WBGT from the site env (its globe is in the sun; it cannot cool a hot site) nor for
        heat index alone, and an environment-only job by the worker's own globe ends after its minimum cooling
        (rule 3b). Then a person has to act: rest in the shade, water, lighter work (Thai WBGT limits). Advice, not
        a fault: kept in self.advisories (/api/state `advisories`), events heat_advisory / advisory_clear."""
        served = {d["target"] for d in self.dispatch.values()}
        for a in self.armbands():
            ar = self.devices[a]
            at = ar["telemetry"] or {}
            age = self._age(ar, wall)
            online = ar["online"] and age is not None and age <= OFFLINE_MS
            want = online and a not in served and env_advisory(at)
            cur = self.advisories.get(a)
            if want:
                detail = self._advisory_detail(a, at, ar, wall)
                if cur is None:
                    t = self._clock(a, wall)
                    self.advisories[a] = {"key": "heat_advisory:" + a, "alert": "heat_advisory", "dev": a,
                                          "since": t, "detail": detail}
                    actions.append(("event", self._hub_event("heat_advisory", detail, t, target=a, extra={
                        "alert": "heat_advisory", "about": a, "advisory": True})))
                else:
                    cur["detail"] = detail  # the reason the robot is not there may change (e.g. cooldown -> waiting)
            elif cur is not None:
                self.advisories.pop(a, None)
                t = self._clock(a, wall)
                why = ("robot with %s" % a if a in served else "%s offline" % a if not online
                       else "%s no longer at warning from the environment only (risk %s: %s)" % (
                           a, at.get("risk"), ",".join(at.get("why") or []) or "-"))
                actions.append(("event", self._hub_event("advisory_clear", why, t, target=a, extra={
                    "alert": "heat_advisory", "about": a, "advisory": True})))

    def _advisory_detail(self, a, at, ar, wall):
        why = [w for w in (at.get("why") or []) if isinstance(w, str)]
        env = []
        src = at.get("wbgt_src")
        if "wbgt" in why:
            w, lim, lvl = _num(at.get("wbgt")), _num(at.get("wbgt_lim")), at.get("act_lvl")
            env.append("WBGT %s C from %s%s" % (
                "--" if w is None else "%.1f" % w,
                {"local": "its own globe", "site": "the site env (robot globe, no globe on this armband)"}.get(
                    src, "no current source (%s)" % (src or "?")),
                "" if lim is None else ", Thai limit %g C%s (or the 1-h workload rule)" % (
                    lim, " for %s work" % lvl if isinstance(lvl, str) else "")))
        if "hi" in why:
            hi = _num(at.get("hi"))
            env.append("heat index %s C" % ("--" if hi is None else "%.1f" % hi))
        if "sun" in why:
            sm, sl = _num(at.get("sun_min")), _num(at.get("sun_lim"))
            env.append("%s%s min in hot sun without a 15-min shade break (light sensor)" % (
                "--" if sm is None else "%d" % sm, "" if sl is None else " of %d" % sl))
        pr = need_priority(at)
        anow = self._dev_now(ar, wall)
        if pr == 0 and "wbgt" in why and src in ENV_DISPATCH_SRC and at.get("state") == "removed":
            robot = "armband removed (its globe is not on the worker): robot not sent"
        elif pr == 0 and "wbgt" in why:
            robot = "robot not sent: it cannot cool a hot site"
        elif pr == 0:
            robot = "robot not sent for heat index or sun time alone"
        elif self._cooldown(a, anow):
            robot = ("the robot's job ended (no body reason, WBGT by its own globe only); no auto re-dispatch before "
                     "%s" % fmt_dev_time(self.released_at[a] + REDISPATCH_COOLDOWN_MS))
        elif self._held(a, anow):
            robot = "auto dispatch paused (manual stop)"
        else:
            robot = "waiting for a free robot"
        return ("%s: warning from the environment only (%s); %s. Move the worker to the shade, rest, drink water, "
                "lighter work (Thai WBGT limits: light 34, moderate 32, heavy 30 C)" % (a, "; ".join(env), robot))

    def _candidates(self, wall, targeted):
        """Workers that may get a robot now: (dev, need_priority, need_since) for online armbands that need the
        robot and have no job, without a manual-stop hold, and (below danger) outside the re-dispatch cooldown."""
        out = []
        for a in self.armbands():
            ar = self.devices[a]
            at = ar["telemetry"] or {}
            pr = need_priority(at)
            if pr == 0 or a in targeted or not ar["online"]:
                continue
            if not valid_target(a):  # e.g. an MQTT topic id longer than any firmware id: every robot would refuse it
                log_limited("badid:" + a, "%s needs the robot, but its id is not a valid cool target (1-%d bytes): "
                            "not dispatched" % (a, DEV_ID_MAX_BYTES), 60.0)
                continue
            age = self._age(ar, wall)
            if age is None or age > OFFLINE_MS:
                continue
            anow = self._dev_now(ar, wall)
            if self._held(a, anow) or (_rank(at.get("risk")) < 3 and self._cooldown(a, anow)
                                       and (pr < 2 or a not in self.env_cooldown)):
                continue  # danger skips the re-dispatch cooldown, not a manual-stop hold; a body reason skips the
                #           cooldown of a pure environment-only job (rule 4)
            out.append((a, pr, ar["need_since"] if ar["need_since"] is not None else anow))
        return out

    def _preempt(self, robot, d, new, old_prio, new_prio, wall, actions):
        """Give the robot of job d to `new` (priority 3: danger with a body reason; or priority 2, a body reason at
        warning, when d is a pure environment-only job). The old worker's cooling flag goes off; the robot gets cool
        on with the new target (firmware RobotApp re-targets: going -> the new worker). The old worker gets no
        cooldown: it is the next in the queue (an environment-only worker keeps its heat_advisory meanwhile)."""
        old = d["target"]
        ot = (self.devices.get(old) or {}).get("telemetry") or {}
        nt = self.devices[new]["telemetry"] or {}
        if d["arm_cooling"]:
            actions.append(("cmd", old, {"v": 1, "type": "cmd", "cmd": "cooling", "on": False}, "auto"))
        nd = self.dispatch[robot] = self._new_dispatch(robot, new, self._dev_now(self.devices[robot], wall),
                                                       self._dev_now(self.devices[new], wall), manual=False)
        nd["danger_seen"] = new_prio >= 3  # only a danger job is protected from the next danger (no ping-pong)
        nd["body_seen"] = True
        nd["need"] = "body"
        actions.append(("cmd", robot, {"v": 1, "type": "cmd", "cmd": "cool", "target": new, "on": True}, "auto"))
        actions.append(("event", self._hub_event("preempt", "%s: %s (priority %d%s, risk %s: %s) pre-empted by %s "
                                                 "(priority %d, %s: %s)" % (
                                                     robot, old, old_prio,
                                                     ", environment-only job" if self._env_only(d) else "",
                                                     ot.get("risk"), ",".join(ot.get("why") or []) or "-", new,
                                                     new_prio, nt.get("risk"), ",".join(nt.get("why") or []) or "?"),
                                                 nd["since"], target=new,
                                                 extra={"robot": robot, "prev": old, "priority": new_prio})))

    def _release(self, robot, d, actions, origin, why, cooldown=True):
        """End job d: robot cool off, armband cooling off, event release / manual_stop. An auto release with
        `cooldown` starts the re-dispatch cooldown (rule 4): for a pure environment-only job (_env_only, decided by
        how the job was dispatched, whatever the worker's priority now) only the environment-only one."""
        tgt = d["target"]
        wall = self.clock()
        rnow = self._clock(robot, wall)
        anow = self._dev_now(self.devices.get(tgt), wall)
        actions.append(("cmd", robot, {"v": 1, "type": "cmd", "cmd": "cool", "target": tgt, "on": False}, origin))
        actions.append(("cmd", tgt, {"v": 1, "type": "cmd", "cmd": "cooling", "on": False}, origin))
        actions.append(("event", self._hub_event("release" if origin == "auto" else "manual_stop",
                                                 "%s released from %s: %s" % (robot, tgt, why),
                                                 anow if anow is not None else rnow, target=tgt,
                                                 extra={"robot": robot})))
        self.stopped_at[robot] = rnow
        if origin == "auto" and cooldown and anow is not None:
            self.released_at[tgt] = anow
            if self._env_only(d):
                self.env_cooldown.add(tgt)
            else:
                self.env_cooldown.discard(tgt)
        self.dispatch.pop(robot, None)

    def tick(self):
        """Run the policy without a new message (main loop, every 0.3 s): liveness, env_stale and timers must not
        wait for telemetry from a device that went silent."""
        actions = []
        with self.lock:
            self._dispatch_eval(actions)
        self._run_actions(actions)

    # ---- commands ----------------------------------------------------------------------------
    def _run_actions(self, actions):
        """Execute queued actions. Returns the commands that could not be sent: [(dev, cmd), ...]."""
        failed = []
        for a in actions:
            if a[0] == "cmd":
                if not self.send_cmd(a[1], a[2], a[3]):
                    failed.append((a[1], a[2]))
            elif a[0] == "env":
                self._send_env(a[1])
            elif a[0] == "event":
                self.broadcast(dict(a[1], _t=a[1]["ts"], _rx=self.clock()))
        return failed

    def _send_env(self, env):
        arms = self.armbands()
        for s in list(self.sources):
            try:
                s.send_env(env, arms)
            except Exception as e:
                log("env to %s failed: %s" % (s.name, e))
        self.store.insert("cmds", ["dev", "t", "ts_rx", "origin", "cmd", "sent", "raw"],
                          ["site", env.get("ts"), self.clock(), "env", "env", 1, json.dumps(env, separators=(",", ":"))])

    def send_cmd(self, dev, cmd, origin):
        src = self.routes.get(dev)
        targets = [src] if src is not None else [s for s in self.sources if s.kind == "mqtt"]
        ok = False
        for s in targets:
            try:
                ok = s.send_cmd(dev, cmd) or ok
            except Exception as e:
                log("cmd to %s via %s failed: %s" % (dev, s.name, e))
        with self.lock:
            self.counts["cmds"] += 1
            if not ok:
                self.counts["cmd_fail"] += 1
            t = self._clock(dev)  # the target's own clock (devices may run on different clocks)
        raw = json.dumps(cmd, separators=(",", ":"))
        self.store.insert("cmds", ["dev", "t", "ts_rx", "origin", "cmd", "sent", "raw"],
                          [dev, t, self.clock(), origin, cmd.get("cmd"), 1 if ok else 0, raw])
        self.broadcast({"type": "cmd", "dev": dev, "cmd": cmd, "origin": origin, "sent": ok, "_t": t,
                        "_rx": self.clock()})
        if self.args.verbose or origin != "auto":
            log("cmd -> %s %s (%s)%s" % (dev, raw, origin, "" if ok else " NOT SENT"))
        return ok

    def manual_cmd(self, body):
        """POST /api/cmd. Returns (http_status, result dict)."""
        if not isinstance(body, dict):
            return 400, {"ok": False, "error": "body must be a JSON object"}
        dev, name = body.get("dev"), body.get("cmd")
        if not isinstance(dev, str) or not dev:
            return 400, {"ok": False, "error": "missing dev"}
        if name not in KNOWN_CMDS:
            return 400, {"ok": False, "error": "unknown cmd; use one of %s" % ", ".join(KNOWN_CMDS)}
        has_mqtt = any(s.kind == "mqtt" for s in self.sources)
        if dev not in self.routes and not has_mqtt:
            return 404, {"ok": False, "error": "no route to %s (not seen yet)" % dev}
        cmd = {"v": 1, "type": "cmd"}
        cmd.update({k: v for k, v in body.items() if k not in ("dev", "v", "type")})
        err = check_cmd(name, cmd)  # the firmware rejects these; say so instead of "sent"
        if err:
            return 400, {"ok": False, "error": err}
        actions = []
        with self.lock:
            wall = self.clock()
            role = (self.devices.get(dev) or {}).get("role")
            if name == "cool" and role in ("robot", None):
                d = self.dispatch.get(dev)
                rnow = self._dev_now(self.devices.get(dev), wall)
                if cmd.get("on"):
                    tgt = cmd.get("target")
                    if not isinstance(tgt, str) or not tgt:
                        return 400, {"ok": False, "error": "cool on needs target"}
                    if d is not None and d["target"] != tgt and d["arm_cooling"]:
                        actions.append(("cmd", d["target"], {"v": 1, "type": "cmd", "cmd": "cooling", "on": False},
                                        "manual"))
                    nd = self.dispatch[dev] = self._new_dispatch(dev, tgt, rnow, self._dev_now(
                        self.devices.get(tgt), wall), manual=True)
                    if nd["since"] is None:
                        nd["since"] = self.now_t()
                    self.hold.pop(tgt, None)
                    actions.append(("event", self._hub_event("manual_dispatch", "%s -> %s (by hand)" % (dev, tgt),
                                                             nd["since"], target=tgt, extra={"robot": dev})))
                    actions.insert(0, ("cmd", dev, cmd, "manual"))
                else:
                    if d is not None:
                        cmd.setdefault("target", d["target"])
                        self.hold[d["target"]] = self._clock(d["target"], wall) + MANUAL_STOP_HOLD_MS
                        self._release(dev, d, actions, "manual", "stopped by hand")
                    else:
                        cmd.setdefault("target", None)
                        actions.append(("cmd", dev, cmd, "manual"))
                    self.stopped_at[dev] = self._clock(dev, wall)
            else:
                actions.append(("cmd", dev, cmd, "manual"))
        # 200 / 502 = the command to `dev` itself. The side commands (the armband's "cooling off" on a Stop or a
        # re-target) are only warnings: the robot got its command, and a manual job's armband may well be dead
        # (rule 6 keeps manual jobs for exactly that case).
        failed = self._run_actions(actions)
        warnings = []
        for fd, c in failed:
            if fd == dev and c.get("cmd") == name:
                continue
            what = str(c.get("cmd"))
            if isinstance(c.get("on"), bool):
                what += " on" if c["on"] else " off"
            warnings.append("%s to %s not delivered (device offline, not seen yet, or sim ended?)" % (what, fd))
        if any(fd == dev and c.get("cmd") == name for fd, c in failed):
            res = {"ok": False, "error": "could not send to %s (device offline or sim ended?)" % dev, "cmd": cmd}
            if warnings:
                res["warnings"] = warnings
            return 502, res
        res = {"ok": True, "sent": cmd}
        if warnings:
            res["warnings"] = warnings
        return 200, res

    # ---- live stream (SSE) ---------------------------------------------------------------
    def subscribe(self, motion=False):
        q = queue.Queue(maxsize=20000)
        with self.sub_lock:
            self.subs.add(q)
            if motion:
                self.motion_subs.add(q)
        return q

    def unsubscribe(self, q):
        with self.sub_lock:
            self.subs.discard(q)
            self.motion_subs.discard(q)

    def broadcast(self, obj, motion=False):
        targets = self.motion_subs if motion else self.subs
        if not targets:
            return
        data = json.dumps(obj, separators=(",", ":"))
        with self.sub_lock:
            for q in list(targets):
                if motion and q.qsize() >= 4:  # drop previews before they can delay alarms
                    continue
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass

    # ---- state for the API ----------------------------------------------------------------
    def state(self):
        with self.lock:
            now = self.now_t()
            wall = self.clock()
            devs = {}
            for d, r in sorted(self.devices.items()):
                age = self._age(r, wall)  # per device (own receive clock), see _age
                online = r["online"] and age is not None and age <= OFFLINE_MS
                devs[d] = {"role": r["role"], "telemetry": r["telemetry"], "status": r["status"],
                           "last_t": r["last_t"], "last_rx": r["last_rx"], "age_ms": age, "online": online,
                           "pace": r["pace"], "msgs": r["msgs"], "lost": r["lost"], "warn_since": r["warn_since"],
                           "need_since": r["need_since"],
                           "route": getattr(self.routes.get(d), "name", None), "logs": r["logs"][-5:],
                           "unavailable": bool(r["unavail"]) if r["role"] == "robot" else None}
            clocks = {a: self._dev_now(self.devices.get(a), wall) for a in set(self.hold) | set(self.released_at)}
            return {
                "now_ms": wall, "now_t": now, "speed": self.speed,
                "sources": [s.info() for s in self.sources],
                "counts": dict(self.counts), "bad_samples": list(self.bad_samples),
                "devices": devs,
                "dispatch": {k: dict(v) for k, v in self.dispatch.items()},
                "hold": {k: v for k, v in self.hold.items() if self._held(k, clocks[k])},
                "cooldown": {k: v + REDISPATCH_COOLDOWN_MS for k, v in self.released_at.items()
                             if self._cooldown(k, clocks[k])},
                # cooldowns after a pure environment-only job: they block only environment-only re-dispatch
                "cooldown_env_only": sorted(k for k in self.env_cooldown if k in self.released_at
                                            and self._cooldown(k, clocks[k])),
                "refuse_hold": {k: dict(v) for k, v in self.refuse_hold.items()},
                "env": self.env, "env_sent_t": self.env_sent_t, "env_stale": self.env_stale,
                "alerts": sorted((dict(a) for a in self.alerts.values()), key=lambda a: a["key"]),
                "advisories": sorted((dict(a) for a in self.advisories.values()), key=lambda a: a["key"]),
                "sim": self.sim_info,
                "policy": {"calm_hold_s": CALM_HOLD_MS // 1000, "min_cool_s": MIN_COOL_MS // 1000,
                           "redispatch_cooldown_s": REDISPATCH_COOLDOWN_MS // 1000, "resend_s": RESEND_MS // 1000,
                           "manual_stop_hold_s": MANUAL_STOP_HOLD_MS // 1000, "offline_s": OFFLINE_MS // 1000,
                           "liveness_s": LIVENESS_MS // 1000, "liveness_real_min_s": LIVENESS_REAL_MIN_MS / 1000.0,
                           "env_stale_s": ENV_STALE_MS // 1000, "cmd_refuse_max": CMD_REFUSE_MAX,
                           "refuse_hold_s": REFUSE_HOLD_MS // 1000, "arrive_max_s": ARRIVE_MAX_MS // 1000,
                           "release_hold_max_s": RELEASE_HOLD_MAX_MS // 1000, "robot_reasons": list(ROBOT_REASONS),
                           "body_reasons": list(BODY_REASONS), "env_reasons": list(ENV_REASONS),
                           "env_period_s": self.env_period_ms / 1000.0,
                           # rule 3b: environment-only need (no body reason) -> robot only for the worker's own
                           # globe, priority 1, job ends after min_cool_s of cooling (at the latest max_job_s after
                           # the dispatch, missing data never holds it) unless a body reason appears; a body reason
                           # at warning pre-empts it (rule 5); site WBGT / heat index alone -> no dispatch, advisory
                           # heat_advisory instead
                           "env_only": {"dispatch_wbgt_src": list(ENV_DISPATCH_SRC), "priority": 1,
                                        "max_cool_s": MIN_COOL_MS // 1000, "max_job_s": ENV_JOB_MAX_MS // 1000,
                                        "release": "after max_cool_s of cooling and calm_hold_s without a body "
                                                   "reason, at the latest max_job_s after the dispatch; then "
                                                   "redispatch_cooldown_s for an environment-only need only",
                                        "preempted_by_priority": 2,
                                        "site_wbgt_dispatch": False, "advisory": "heat_advisory"}},
                "db": self.store.path, "run": self.store.run,
            }


# --------------------------------------------------------------------------------------------
# Web server (standard library only)
# --------------------------------------------------------------------------------------------
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "application/javascript; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8")}
HISTORY_COLS = ["t", "ts", "ts_rx"] + [c for c, _ in TELEM_COLS]


def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        server_version = "SafeDorHub/1.0"

        def log_message(self, fmt, *a):
            if hub.args.verbose:
                log("http " + (fmt % a))

        def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, separators=(",", ":"))
            if isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self._cors()
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _cors(self):
            # --cors: let a dashboard on another origin (a teammate's page, file://) read /api/* and post /api/cmd.
            if hub.args.cors:
                self.send_header("Access-Control-Allow-Origin", "*")

        def do_OPTIONS(self):  # CORS preflight for POST /api/cmd with a JSON body
            if not hub.args.cors:
                return self._send(404, {"ok": False, "error": "not found"})
            self.send_response(204)
            self._cors()
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Max-Age", "600")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _static(self, prefix, root, path):
            """GET <prefix><file> from root (STATIC_ROOTS): known file types only, never outside the folder."""
            rel = path[len(prefix):] or "index.html"
            full = os.path.normpath(os.path.join(root, *rel.split("/")))
            ctype = JUDGE_TYPES.get(os.path.splitext(full)[1].lower())
            if (ctype is None or os.path.commonpath([full, root]) != root
                    or not os.path.isfile(full)):
                return self._send(404, {"ok": False, "error": "not found"})
            with open(full, "rb") as f:
                return self._send(200, f.read(), ctype)

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[-1] for k, v in parse_qs(u.query).items()}
            try:
                if u.path == "/judge":
                    return self._send(302, b"", "text/plain", {"Location": "/judge/"})
                for prefix, root in STATIC_ROOTS:
                    if u.path.startswith(prefix):
                        return self._static(prefix, root, u.path)
                if u.path in STATIC:
                    fname, ctype = STATIC[u.path]
                    with open(os.path.join(WEB_DIR, fname), "rb") as f:
                        return self._send(200, f.read(), ctype)
                if u.path == "/api/state":
                    return self._send(200, hub.state())
                if u.path == "/api/history":
                    return self._history(q)
                if u.path == "/api/events":
                    return self._events(q)
                if u.path == "/api/stream":
                    return self._stream(q.get("motion") == "1")
                if u.path == "/api/export.csv":
                    return self._export(q)
                if u.path == "/favicon.ico":
                    return self._send(204, b"", "image/x-icon")
                return self._send(404, {"ok": False, "error": "not found"})
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return None
            except (ValueError, OverflowError, sqlite3.Error) as e:  # e.g. since=abc, since=inf
                return self._send(400, {"ok": False, "error": str(e)})

        def do_POST(self):
            u = urlparse(self.path)
            if u.path != "/api/cmd":
                return self._send(404, {"ok": False, "error": "not found"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                return self._send(400, {"ok": False, "error": "bad Content-Length"})
            if n <= 0 or n > 16384:
                return self._send(400, {"ok": False, "error": "body size"})
            try:
                text = self.rfile.read(n).decode("utf-8")
            except UnicodeDecodeError:
                return self._send(400, {"ok": False, "error": "body is not UTF-8"})
            # strict: NaN / Infinity would be forwarded to the devices as non-JSON; too deep -> rejected too
            body, _ = parse_json(text, strict=True)
            if body is None:
                return self._send(400, {"ok": False, "error": "bad JSON"})
            code, res = hub.manual_cmd(body)
            return self._send(code, res)

        def _history(self, q):
            dev = q.get("dev")
            if not dev:
                return self._send(400, {"ok": False, "error": "dev required"})
            since = int(float(q.get("since", "0")))
            limit = max(1, min(int(q.get("limit", "2000")), 50000))
            sql = "SELECT %s FROM telemetry WHERE dev=? AND t>?" % ",".join(HISTORY_COLS)
            args = [dev, since]
            if q.get("all") != "1":
                sql += " AND run=?"
                args.append(hub.store.run)
            c = hub.store.reader()
            try:
                rows = c.execute(sql + " ORDER BY t DESC, id DESC LIMIT ?", args + [limit]).fetchall()
            finally:
                c.close()
            out = []
            for row in reversed(rows):
                d = dict(row)
                for k in ("why", "sensors"):
                    if d.get(k):
                        try:
                            d[k] = json.loads(d[k])
                        except ValueError:
                            pass
                out.append(d)
            return self._send(200, {"dev": dev, "rows": out})

        def _events(self, q):
            limit = max(1, min(int(q.get("limit", "100")), 5000))
            dev = q.get("dev")
            c = hub.store.reader()
            try:
                sql = "SELECT id, run, dev, ts, t, ts_rx, seq, ev, risk, prev, mode, target, detail FROM events"
                where, args = [], []
                if q.get("all") != "1":
                    where.append("run=?")
                    args.append(hub.store.run)
                if dev:
                    where.append("dev=?")
                    args.append(dev)
                if where:
                    sql += " WHERE " + " AND ".join(where)
                sql += " ORDER BY t DESC, id DESC LIMIT ?"
                args.append(limit)
                rows = [dict(r) for r in c.execute(sql, args).fetchall()]
            finally:
                c.close()
            return self._send(200, {"events": rows})

        def _export(self, q):
            dev = q.get("dev")
            cols = ["run", "dev", "t", "ts", "ts_rx"] + [c for c, _ in TELEM_COLS]
            sql = "SELECT %s FROM telemetry" % ",".join(cols)
            where, args = [], []
            if q.get("all") != "1":
                where.append("run=?")
                args.append(hub.store.run)
            if dev:
                where.append("dev=?")
                args.append(dev)
            if where:
                sql += " WHERE " + " AND ".join(where)
            sql += " ORDER BY t, id"
            c = hub.store.reader()
            buf = io.StringIO()
            w = csv.writer(buf, lineterminator="\n")
            w.writerow(["time_iso"] + cols)
            try:
                for row in c.execute(sql, args):
                    t = row["t"]
                    try:
                        iso = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t / 1000.0)) if t else ""
                    except (OverflowError, OSError, ValueError, TypeError):  # odd t in an old row
                        iso = ""
                    w.writerow([iso] + [row[k] for k in cols])
            finally:
                c.close()
            name = "safedor-%s.csv" % (dev or "all")
            return self._send(200, buf.getvalue(), "text/csv; charset=utf-8",
                              {"Content-Disposition": 'attachment; filename="%s"' % name})

        def _stream(self, motion=False):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Accel-Buffering", "no")
            self._cors()
            self.end_headers()
            q = hub.subscribe(motion=motion)
            try:
                self.wfile.write(b"retry: 2000\n: hello\n\n")
                self.wfile.flush()
                idle = 0.0
                while not hub.stopping.is_set():
                    try:
                        data = q.get(timeout=1.0)
                    except queue.Empty:
                        idle += 1.0
                        if idle >= 15:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                            idle = 0.0
                        continue
                    idle = 0.0
                    chunks = [data]
                    while len(chunks) < 500:
                        try:
                            chunks.append(q.get_nowait())
                        except queue.Empty:
                            break
                    self.wfile.write("".join("data: %s\n\n" % c for c in chunks).encode("utf-8"))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                hub.unsubscribe(q)

    return Handler


# --------------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------------
def parse_args(argv=None):
    p = argparse.ArgumentParser(description="SafeDor PC hub (ingest + store + dispatch + dashboard)")
    p.add_argument("--sim", action="store_true", help="spawn the PC simulator: arm-02, arm-03, robot-01")
    p.add_argument("--serial", action="append", default=[], metavar="COMx",
                   help="board on a serial port (repeat); pyserial URLs like socket://host:port also work")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--mqtt", metavar="HOST:PORT", help="MQTT broker with the boards, e.g. 192.168.1.10:1883")
    p.add_argument("--mqtt-user", default=os.environ.get("SAFEDOR_MQTT_USER"))
    p.add_argument("--mqtt-pass", default=os.environ.get("SAFEDOR_MQTT_PASS"))
    p.add_argument("--speed", type=float, default=60, help="sim: simulated seconds per real second (0 = max)")
    p.add_argument("--start", help="sim: start time, e.g. 2026-12-16T08:00:00+07:00")
    p.add_argument("--duration-min", type=float, default=None, help="sim: simulated minutes (default: sim's 240)")
    p.add_argument("--seed", type=int, default=None, help="sim: random seed")
    p.add_argument("--arm-sensors", default=DEFAULT_ARM_SENSORS,
                   help="sim: --sensors for the armbands (default %(default)s: the armband has its own globe, "
                        "wbgt_src local); 'default' = the simulator's own default")
    p.add_argument("--arm-no-globe", action="store_true",
                   help="sim: armbands without a globe (--arm-sensors %s): the robot's globe reaches them as site "
                        "env (wbgt_src site)" % ARM_SENSORS_NO_GLOBE)
    p.add_argument("--sim-exe", default=DEFAULT_SIM_EXE, help="sim: simulator exe (or a .py fake device)")
    p.add_argument("--no-truth", dest="truth", action="store_false", help="sim: do not ask for _truth values")
    p.add_argument("--body", default=None, help="sim: armband body model passed as --body (e.g. jos3, simple) when "
                                                "the simulator has that option; default: the simulator's own")
    p.add_argument("--db", default=DEFAULT_DB, help="SQLite file (default hub/data/safedor.db)")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--bind", default="127.0.0.1", help="0.0.0.0 = reachable from phones / other laptops")
    p.add_argument("--cors", action="store_true",
                   help="send Access-Control-Allow-Origin: * so a dashboard on another origin (or file://) can use "
                        "/api/*; any web page open on this PC can then read the data and send commands")
    p.add_argument("--env-period-s", type=float, default=ENV_PERIOD_MS_DEFAULT / 1000.0,
                   help="site env to armbands at most this often (device time)")
    p.add_argument("--open", action="store_true", help="open the dashboard in the browser")
    p.add_argument("--exit-when-done", action="store_true", help="sim: exit when every sim process has ended")
    p.add_argument("--verbose", action="store_true")
    a = p.parse_args(argv)
    if a.arm_no_globe:
        if a.arm_sensors not in (DEFAULT_ARM_SENSORS, ARM_SENSORS_NO_GLOBE):
            p.error("--arm-no-globe and --arm-sensors %s: choose one" % a.arm_sensors)
        a.arm_sensors = ARM_SENSORS_NO_GLOBE
    a.body_pass = False  # set by main() after checking the simulator's --help
    if not (a.sim or a.serial or a.mqtt):
        p.error("choose at least one source: --sim, --serial COMx or --mqtt host:port")
    return a


def sim_build_hint(exe):
    return ("Simulator not found: %s\nBuild it first (PlatformIO, open source):\n"
            '  cd "%s"\n  & "%s" run -e native\n'
            "or run hub\\run-sim.ps1, which builds it and starts the hub.\n"
            "For a quick test without the C++ sim: python hub.py --sim --sim-exe tools\\fake_device.py"
            % (exe, FIRMWARE_DIR, PIO_EXE))


def main(argv=None):
    args = parse_args(argv)
    if args.sim:
        args.sim_exe = os.path.abspath(args.sim_exe)
        if not os.path.isfile(args.sim_exe):
            print(sim_build_hint(args.sim_exe), file=sys.stderr)
            return 2
        if args.body:
            args.body_pass = sim_has_option(args.sim_exe, "--body")
    if args.serial:
        try:
            import serial  # noqa: F401
        except ImportError:
            print("--serial needs pyserial: pip install -r requirements.txt", file=sys.stderr)
            return 2
    if args.mqtt:
        try:
            import paho.mqtt.client  # noqa: F401
        except ImportError:
            print("--mqtt needs paho-mqtt>=2: pip install -r requirements.txt", file=sys.stderr)
            return 2

    store = Store(args.db)
    hub = Hub(args, store)
    if args.sim:
        hub.sim_info = {"exe": os.path.basename(args.sim_exe), "body": args.body if args.body_pass else None,
                        "body_asked": args.body, "body_passed": args.body_pass, "arm_sensors": args.arm_sensors}
    try:
        server = ThreadingHTTPServer((args.bind, args.port), make_handler(hub))
    except OSError as e:
        print("cannot listen on %s:%d: %s" % (args.bind, args.port, e), file=sys.stderr)
        store.close()
        return 2
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name="http", daemon=True).start()

    sims = []
    if args.sim:
        for dev, role, scen in SIM_DEVICES:
            sims.append(SimProcess(hub, args.sim_exe, dev, role, scen, args))
    hub.sources.extend(sims)
    hub.sources.extend(SerialLink(hub, p, args.baud) for p in args.serial)
    if args.mqtt:
        hub.sources.append(MqttLink(hub, args.mqtt, args.mqtt_user, args.mqtt_pass))
    for s in hub.sources:
        s.start()

    stop = threading.Event()

    def on_signal(signum, frame):
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, on_signal)

    host = "localhost" if args.bind in ("127.0.0.1", "0.0.0.0") else args.bind
    url = "http://%s:%d/" % (host, args.port)
    log("SafeDor hub on %s (bind %s) | sources: %s | db: %s"
        % (url, args.bind, ", ".join(s.name for s in hub.sources), store.path))
    if args.sim:
        log("sim: %s speed x%g%s, armband sensors %s%s" % (
            os.path.basename(args.sim_exe), args.speed, " +truth" if args.truth else "", args.arm_sensors,
            "" if "globe" in args.arm_sensors.split(",") or args.arm_sensors == "default"
            else " (no globe: armbands run on the site WBGT)"))
        if args.body and args.body_pass:
            log("sim: armband body model --body %s" % args.body)
        elif args.body:
            log("sim: this simulator build has no --body option; armbands use its built-in body model")
    log("Ctrl+C to stop")
    if args.open:
        webbrowser.open(url)

    last_report = time.time()
    try:
        while not stop.is_set():
            time.sleep(0.3)
            try:  # liveness / env_stale / timers also run when no device sends anything
                hub.tick()
            except Exception as e:  # noqa: BLE001  the policy tick must never stop the hub
                log_limited("tick", "policy tick error %s: %s" % (type(e).__name__, e))
            if args.exit_when_done and sims and not any(s.running for s in sims):
                time.sleep(1.0)  # let the readers drain
                log("all sim processes ended")
                break
            if time.time() - last_report > 30:
                last_report = time.time()
                c = hub.counts
                log("msgs ok %d, bad %d, log %d, cmds %d | device time %s"
                    % (c["ok"], c["bad"], c["log"], c["cmds"], fmt_dev_time(hub.newest_t)))
    except KeyboardInterrupt:
        pass
    log("stopping ...")
    hub.stopping.set()
    for s in hub.sources:
        try:
            s.stop()
        except Exception:
            pass
    server.shutdown()
    server.server_close()
    store.close()
    c = hub.counts
    log("stopped. msgs ok %d, bad %d, '#' logs %d, cmds %d" % (c["ok"], c["bad"], c["log"], c["cmds"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
