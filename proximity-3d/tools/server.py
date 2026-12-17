"""server.py - sandbox server for proximity-3d: static files + live proxsim runs ("What if").

    python tools/server.py [--port 8765] [--open]

Binds 127.0.0.1 only. Serves the proximity-3d app (index.html dev entry at "/", src/, vendor/,
assets/, data/, dist/) and a small JSON API that runs the real Python simulator
(../proximity-sim, imported, never edited) so the 3D app can replay a run with edited settings:

    GET  /api/ping        {ok, proxsim:{ok, ...}, scenarios:[...], busy}
    GET  /api/scenarios   base scenarios with their editable defaults, enums, ranges, bounds
    GET  /api/constants   proxsim constants + preview test vectors (export3d.build_params) + the
                          per-tech tables (T_R_SENSE_BY_TECH, Z_NLOS_MARGIN_BY_TECH, ...)
    POST /api/facts       settings -> machine facts + S_p at cruise for the edited machine/worker
                          (fast, no run; feeds src/sandbox/preview.js)
    POST /api/run         settings -> proxsim.sim.run -> export dict (same schema as data/<key>.js)
    GET  /api/layout      the saved layout.json (404 if none)
    POST /api/layout      validate + save layout.json (fixed file name in proximity-3d/layouts/)

Live SafeDor hub (proxsim.hub_bridge only; the hub URL must be http:// on this machine or the
local network; nothing but {dev, cmd: "vibrate", pattern} is ever sent to the hub):

    POST /api/hub/connect      {url, transport: "sse"} -> one HubFeed + HubHealth + HubRecorder
    POST /api/hub/disconnect
    GET  /api/hub/status       {connected, url, msgs, reconnects, last_error, armbands: {dev: {...}}}
                               armbands[dev].sim: the device's own status 'sim' flag (false = real
                               board, true = simulated device, null = no status message seen yet)
    POST /api/hub/live_run     {settings, dev, warn, realtime, drive?} -> the edited scenario runs in
                               real time with the armband's live health; SLOW / STOP buzz the
                               armband. drive = {mode: "keys" | "path"}: "Drive with band (live)",
                               worker settings.worker.index walks at the band's speed in the
                               browser's direction (position is simulated; speed comes from the band).
                               base "construction_site" (drive only, DRIVE_BASES): the pre-computed
                               site's 16 crew; on a fall the nearest crew walk over to help
                               (tools/site_assist.py, frames[k].assist)
    POST /api/hub/live_frames  {since, events_from, reasons_from, health_from, meta, ctrl?} -> the
                               run's new frames (DATA-SCHEMA rows w / v / links) + table entries
                               while it runs; ctrl = {dir, mode, speed, fall_test} steers a drive.
                               Never touches the hub (positions never leave this server)
    GET  /api/hub/live_status  {running, t, duration, cmds, warnings, done, run_id, n_frames, drive}
    POST /api/hub/live_cancel
    GET  /api/hub/live_result  the finished live run, exported like POST /api/run

Settings (POST /api/run, /api/facts), every field optional except "base"; see SANDBOX.md:

    {"schema": 1, "base": "crossing", "seed": 0, "tech": "uwb_twr", "safety": true,
     "duration": null, "brake_policy": null, "variant": {"occluded": true},
     "machine": {"index": 0, "speed_kmh": 12, "brake_decel": 2.5, "receivers": 3,
                 "lane_start": [5, 30], "lane_end": [95, 30], "load_length": 0},
     "worker": {"index": 0, "health": "healthy" | {"preset": "custom", "core": 39.2, "psi": 8,
                "alertness": null, "hr": null, "risk": "ok"} | {"source": "hub_recording", ...},
                "armband_side": "left", "facing": "auto", "walk_speed": 1.3,
                "start": [45, 1.6], "cross": [45, 30], "timing": "collide",
                "sprint": {"t": 8, "duration": 2, "speed": 3.5, "direction": "toward_machine"},
                "fall": {"t": 10, "dir": "toward_lane"}},
     "anchors": [{"id": "A1", "x": 30, "y": 10}]}          (map scenarios: moved anchor poles)

    worker.health may also be {"source": "hub_snapshot", "dev": "arm-02"} (the armband's live
    state, frozen for the run) or {"source": "hub_recording", "dev": "arm-02", "last_s": 60} (the
    last 60 s of the hub recording replayed on the run's time line). Both need /api/hub/connect.

One run at a time (429 while busy), at most 2 /api/facts at once (429). Invalid input -> 400 with
a message (never a traceback). HEAD = headers only. 15 s socket timeout.
Simulation only. Not safety-certified.
"""
from __future__ import annotations

import argparse
import copy
import dataclasses
import http.server
import inspect
import ipaddress
import json
import math
import mimetypes
import os
import re
import signal
import sys
import tempfile
import threading
import time
import traceback
import urllib.parse
import urllib.request
import uuid
import webbrowser
from pathlib import Path
from typing import Any, Optional

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                                   # proximity-3d/
SIM = ROOT.parent / "proximity-sim"
LAYOUT_DIR = ROOT / "layouts"
LAYOUT_FILE = "layout.json"                          # the only file the server writes
DEFAULT_PORT = 8765
SETTINGS_SCHEMA = 1
LAYOUT_SCHEMA = 2                                    # v1 files are migrated (migrate_layout)
DISCLAIMER = "Simulation only. Not safety-certified."
MAX_BODY = 64 * 1024                                 # bytes, request body
MAX_DURATION = 180.0                                 # s of sim time per run
MAX_PAIR_SECONDS = 600.0                             # duration * vehicles * workers budget
MAX_MAP_DURATION = 60.0                              # map runs are ~10x slower per tick
MAX_FACTS_PARALLEL = 2                               # concurrent /api/facts (429 above)
SOCKET_TIMEOUT = 15.0                                # s, per blocking socket read / write
BOUNDS = (-50.0, -50.0, 150.0, 110.0)                # editable world box [xmin, ymin, xmax, ymax] m
STATIC_TOP = {"index.html", "src", "vendor", "assets", "data", "dist"}
MIME = {
    ".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
    ".json": "application/json", ".svg": "image/svg+xml", ".png": "image/png",
    ".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".webp": "image/webp", ".gif": "image/gif",
    ".ico": "image/x-icon", ".mp4": "video/mp4", ".wasm": "application/wasm",
    ".txt": "text/plain; charset=utf-8", ".md": "text/plain; charset=utf-8",
    ".woff2": "font/woff2", ".glb": "model/gltf-binary", ".bin": "application/octet-stream",
}

# ---------------------------------------------------------------- proxsim (import only)
sys.path.insert(0, str(SIM))
PROXSIM_ERR: Optional[str] = None
try:
    from proxsim import export3d as E
    from proxsim import scenarios as SC
    from proxsim import sim as SIMMOD
    from proxsim.health import envelope
    from proxsim.jos3_bridge import ScriptedHealth, StaticHealth
    from proxsim.params import P, vehicle_class_of
    from proxsim.predict import pose_on_path, project_on_path
    from proxsim.safety import SafetyController
    from proxsim.types import HealthState
    from proxsim import hub_bridge as HB
    from proxsim.jos3_bridge import NO_DATA_STALE_S, parse_line
    from proxsim.params_health import H as HP
    # export3d.Capture monkeypatches the module-global sim.resolve while a run is captured; the
    # server keeps the original so /api/facts and /api/scenarios (no run lock) never hit the patch
    # (the patched resolve would overwrite the running capture's health recorder).
    _ORIG_RESOLVE = SIMMOD.resolve
except Exception as exc:                             # serve the static app even without proxsim
    PROXSIM_ERR = f"{type(exc).__name__}: {exc}"
# the construction drive's help walk (tools/site_assist.py); without it the farm still works and
# the construction site is not offered for a drive
SA: Any = None
SITE_ASSIST_ERR: Optional[str] = None
if not PROXSIM_ERR:
    try:
        if str(HERE) not in sys.path:                # imported as tools.server
            sys.path.append(str(HERE))
        import site_assist as SA
    except Exception as exc:
        SITE_ASSIST_ERR = f"{type(exc).__name__}: {exc}"


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    """Never follow an HTTP redirect. hub_bridge.HubWarner posts the vibrate command with urllib's
    global opener; a "hub" that answers with a 3xx could otherwise send the bridge to any Location
    (public hosts included), around validate_hub_url. Refused, the 3xx surfaces as an HTTPError, so
    the warner counts the send as failed. (proxsim's own CLI still follows redirects: reported.)"""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


# this server process only fetches from the hub (HubFeed uses raw sockets; HubWarner uses urlopen)
urllib.request.install_opener(urllib.request.build_opener(_NoRedirect()))


class BadRequest(ValueError):
    """Client error: becomes a 400 with this message."""


class HubUnavailable(Exception):
    """The request needs a live hub connection (or no live run in progress): 409."""


# ---------------------------------------------------------------- base scenarios
CROSSING_FAMILY = {"crossing", "crossing_heat", "body_block_nlos", "jos3_shift"}
BASES = {   # key -> (title, group, allowed variant keys)
    "crossing": ("Worker crosses the tractor lane", "crossing", ("occluded",)),
    "crossing_heat": ("Crossing, worker in heat strain", "crossing", ("occluded",)),
    "body_block_nlos": ("Crossing, armband behind the body", "radio", ("occluded",)),
    "fall_in_path": ("Worker falls next to the lane", "worker", ()),
    "panic_run": ("Impaired worker sprints toward the lane", "worker", ()),
    "radio_dropout": ("Radio dropout, fail-safe STOP", "radio", ()),
    "pendulum_load": ("Front loader with a hanging bale", "machine", ()),
    "cooling_robot_approach": ("SafeDor cooling robot approaches a hot worker", "robot", ()),
    "three_tractors_map": ("Three tractors, four workers, map without GPS", "map", ("mode",)),
    "jos3_shift": ("Crossing with JOS-3 health at a shift minute", "jos3", ("occluded", "t0_min")),
}
# bases that only Drive with band (LIVE DATA) may use: not in /api/run, /api/facts or the
# panel's base list. Construction: the full crew of the pre-computed scene, crowd anchors on.
DRIVE_BASES = {
    "construction_site": ("Construction site (live drive)", "construction", ()),
}
CONSTRUCTION_DRIVE = dict(default_worker="arm-09", duration=120.0, max_duration=180.0,
                          realtime_max=2.0)
# the only settings a construction drive takes (worker: only its index); the rest is the scene's
CONSTRUCTION_TOP_KEYS = {"schema", "base", "seed", "safety", "duration", "worker"}
CONSTRUCTION_MIN_DURATION = 10.0
TECHS = ("uwb_twr", "wifi_ftm", "ble_rssi")
HEALTH_NAMES = ("scenario", "healthy", "caution", "warning", "danger", "impaired", "custom")
HEALTH_SOURCES = ("preset", "hub_snapshot", "hub_recording")   # hub_*: live hub (POST /api/hub/connect)
RISK_NAMES = ("ok", "caution", "warning", "danger", "unknown")
RANGES = {
    "seed": (0, 2 ** 31 - 1), "duration": (1.0, MAX_DURATION), "speed_kmh": (0.2, 30.0),
    "brake_decel": (0.3, 10.0), "receivers": (1, 3), "load_length": (0.0, 5.0),
    "walk_speed": (0.3, 3.0), "sprint_duration": (0.2, 10.0), "sprint_speed": (0.5, 6.0),
    "core": (35.0, 42.5), "psi": (0.0, 10.0), "alertness": (0.0, 1.0), "hr": (40.0, 220.0),
    "t0_min": (0.0, 1440.0), "index": (0, 15), "last_s": (5.0, 1800.0),
}
ENUMS = {
    "tech": TECHS, "brake_policy": ("spec", "best"), "health": HEALTH_NAMES, "risk": RISK_NAMES,
    "armband_side": ("left", "right"), "facing": ("auto", "toward", "away"),
    "timing": ("collide", "keep"), "sprint_direction": ("toward_machine", "path"),
    "fall_dir": ("toward_lane", "random", "scenario"), "mode": ("anchored", "relative"),
}
TOP_KEYS = {"schema", "base", "seed", "tech", "safety", "duration", "brake_policy", "variant",
            "machine", "worker", "anchors"}
MACHINE_KEYS = {"index", "speed_kmh", "brake_decel", "receivers", "lane_start", "lane_end",
                "load_length"}
WORKER_KEYS = {"index", "health", "armband_side", "facing", "walk_speed", "start", "cross",
               "timing", "sprint", "fall"}
ANCHOR_KEYS = {"id", "x", "y"}
MAX_ANCHORS = 16
ANCHOR_MIN_GAP = 2.0                                 # m between two anchor poles
ANCHOR_MIN_SPREAD = 2.0                              # m: three anchors must not lie on one line
_ANCHOR_ID_RE = re.compile(r"^[A-Za-z0-9_.:-]{1,24}$")
_DEV_RE = re.compile(r"^[A-Za-z0-9_.:-]{1,23}$")      # hub device id (firmware DEV_ID_MAX 24 - NUL)

# live hub
HUB_DEFAULT_URL = "http://127.0.0.1:8080"
HUB_REC_SEGMENT_S = 15 * 60                          # recording rotates every 15 min ...
HUB_REC_SEGMENT_BYTES = 16 << 20                     # ... or 16 MB; 2 segments kept. Coverage: 15-30
                                                     # min at hub speed 1; ~6-12 min at --speed 60
                                                     # with 3 fake devices (~45 KB/s)
HUB_PREVIEW_CACHE_S = 5.0                            # /api/facts reuses a recording replay this long
HUB_REC_KEEP_S = 130.0                               # rows kept before a replay window (carry rules)
LIVE_REALTIME = (0.5, 4.0)                           # sim-s per wall-s for a live run
MAX_LIVE_DURATION = 90.0                             # s of sim time per live run
MAX_LIVE_WALL_S = 120.0                              # duration / realtime
LIVE_LINGER_S = 1.0                                  # wait for hub relays after the run
LIVE_FRAMES_MAX = 400                                # frames per POST /api/hub/live_frames reply

# "Drive with band (live)": a live run where ONE worker is driven by a person wearing the real
# armband. The band sets the SPEED (its activity telemetry), the browser sets the DIRECTION (keys /
# pad, or "follow the scenario walk"). Position is simulated; speed comes from the band. proxsim
# moves the worker (truth, radio, tracking, SLOW / STOP, buzz are the normal ones).
#
# Armband telemetry (one row every ~2 s): act = 10 s mean ENMO (g); act_lvl = 60 s mean as a name;
# acc = 2 s mean vector (orientation, NOT motion energy: never used for speed); state; and (firmware
# of 2026-12-16, armband-system/docs/DATA-CONTRACT.md lines 71-73 and 87-89, json_io.cpp
# buildArmTelemetry) fall_st none|check|countdown|help (always sent) + fall_left_s (int in check /
# countdown, null in none / help); demo null | {left_s, sim, scn}; task still|walking|fast|null
# (experimental, display only: never used for speed or risk); check [] | [sensor flag names].
# Firmware cut points:
#     rest < 0.02 g <= light < 0.07 g <= moderate < 0.20 g <= heavy
# Lag: act is a 10 s mean sent every 2 s, so a start / stop shows up about 2-6 s late (the trend
# rule below recovers the newest 2 s on the first row after a change; small changes still take up
# to ~10 s); act_lvl (60 s mean) only as a fallback: 10-60 s. The cut points are wrist / hip values:
# tune them on the real band.
DRIVE_MODES = ("keys", "path")
DRIVE_DEFAULT_DURATION = 120.0                       # s of sim time when the settings give none
MAX_DRIVE_WALL_S = 190.0                             # duration / realtime of a drive run
DRIVE_ACT_START, DRIVE_ACT_STOP = 0.025, 0.015       # g: start walking at >=, keep walking until <
DRIVE_ACT_CURVE = ((0.025, 0.8), (0.07, 1.3), (0.20, 1.9))   # (act g, m/s), linear, flat outside
DRIVE_LVL_SPEED = {"rest": 0.0, "light": 0.8, "moderate": 1.3, "heavy": 1.9}   # act_lvl fallback
DRIVE_TREND_GAIN = 4.0                               # = 10 s window / 2 s period - 1
DRIVE_TREND_MIN_DELTA = 0.01                         # g between the 2 newest rows to use the trend
DRIVE_TREND_GAP_S = (1.0, 3.5)                       # the 2 newest rows must be this far apart
DRIVE_ACT_MAX = 0.5                                  # g, clamp of the trend estimate
DRIVE_ACT_VALID_MAX = 8.0                            # g, a larger act is invalid (ignored)
DRIVE_STALE_S = 6.0                                  # no telemetry for 3 periods -> speed 0
DRIVE_ACC_UP, DRIVE_ACC_DOWN = 1.2, 3.0              # m/s^2 ramp toward the target (sim time)
DRIVE_CTRL_TIMEOUT_S = 1.0                           # keys mode dead-man: no ctrl post -> stop
DRIVE_MAX_SPEED = 2.5                                # m/s, manual override (ctrl.speed) cap
DRIVE_FALL_HOLD_S = 30.0                             # ev "fall" without fall_st: fallen this long
DRIVE_PATH_BLEND_M = 1.0                             # path mode: an offset fades over ~1 m walked
DRIVE_TRACK_DT = 0.25                                # s, walked track in the final export
DRIVE_DIR_MAX = 1.5                                  # ctrl.dir component / norm limit
BAND_MAX_DEVS = 64                                   # BandFeed keeps at most this many devices
FALL_STATES = ("none", "check", "countdown", "help")    # fall_flow.cpp fallStateName
# check = a fall candidate while the band waits to see if the worker moves (DATA-CONTRACT.md line 88):
# NOT fallen. countdown (beeping, button cancels) and help (alarm raised) = fallen.
FALLEN_STATES = ("countdown", "help")
FALL_EVENTS = ("fall", "fall_cancel", "help", "help_clear")
# band label values (task names, check flags, demo sim / scn names) are display text only: a short
# lower-case identifier is kept even when it is not in today's list (a newer firmware may add one)
BAND_NAME_RE = re.compile(r"[a-z][a-z0-9_+]{0,23}")
BAND_LIST_MAX = 16                                   # names kept per list (check, demo sim / scn)
DRIVE_LAG = dict(telemetry_s=2, act_window_s=10, act_lvl_window_s=60,
                 note="speed follows the band's activity: about 2-6 s to start or stop (10 s mean "
                      "sent every 2 s); act_lvl fallback up to 60 s")


# ---------------------------------------------------------------- validation helpers
def _num(v: Any, name: str, lo: float, hi: float, integer: bool = False) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise BadRequest(f"{name}: expected a number, got {type(v).__name__}")
    try:
        fv = float(v)
    except OverflowError:
        raise BadRequest(f"{name}: number too large") from None
    if not math.isfinite(fv):
        raise BadRequest(f"{name}: must be finite")
    if integer and float(v) != int(v):
        raise BadRequest(f"{name}: expected an integer")
    if not lo <= v <= hi:
        raise BadRequest(f"{name}: {v} is outside [{lo:g}, {hi:g}]")
    return int(v) if integer else float(v)


def _enum(v: Any, name: str, allowed) -> str:
    if not isinstance(v, str) or v not in allowed:
        raise BadRequest(f"{name}: expected one of {list(allowed)}, got {v!r}")
    return v


def _bool(v: Any, name: str) -> bool:
    if not isinstance(v, bool):
        raise BadRequest(f"{name}: expected true or false")
    return v


def _point(v: Any, name: str) -> tuple:
    if not isinstance(v, (list, tuple)) or len(v) != 2:
        raise BadRequest(f"{name}: expected [x, y] in metres")
    x = _num(v[0], name + "[0]", BOUNDS[0], BOUNDS[2])
    y = _num(v[1], name + "[1]", BOUNDS[1], BOUNDS[3])
    return (x, y)


def _obj(v: Any, name: str, keys: set) -> dict:
    if not isinstance(v, dict):
        raise BadRequest(f"{name}: expected an object")
    extra = sorted(set(v) - keys)
    if extra:
        raise BadRequest(f"{name}: unknown field(s) {extra}; allowed {sorted(keys)}")
    return v


def validate_settings(raw: Any, bases: Optional[dict] = None) -> dict:
    """Strict check of the settings JSON -> normalised dict (absent = keep the base value).
    bases: the allowed bases (default BASES; POST /api/hub/live_run with drive adds DRIVE_BASES)."""
    bases = BASES if bases is None else bases
    s = _obj(raw, "settings", TOP_KEYS)
    if "schema" in s and s["schema"] != SETTINGS_SCHEMA:
        raise BadRequest(f"schema: expected {SETTINGS_SCHEMA}")
    if "base" not in s:
        raise BadRequest("base: required (one of %s)" % sorted(bases))
    out: dict = {"schema": SETTINGS_SCHEMA, "base": _enum(s["base"], "base", tuple(bases))}
    if out["base"] in DRIVE_BASES:
        return _validate_drive_base(s, out)
    lo, hi = RANGES["seed"]
    out["seed"] = _num(s.get("seed", 0), "seed", lo, hi, integer=True)
    if s.get("tech") is not None:
        out["tech"] = _enum(s["tech"], "tech", TECHS)
    out["safety"] = _bool(s.get("safety", True), "safety")
    if s.get("duration") is not None:
        out["duration"] = _num(s["duration"], "duration", *RANGES["duration"])
    if s.get("brake_policy") is not None:
        out["brake_policy"] = _enum(s["brake_policy"], "brake_policy", ENUMS["brake_policy"])

    allowed_var = set(BASES[out["base"]][2])
    var = _obj(s.get("variant") or {}, "variant", allowed_var)
    ov: dict = {}
    if "occluded" in var:
        ov["occluded"] = _bool(var["occluded"], "variant.occluded")
    if "mode" in var:
        ov["mode"] = _enum(var["mode"], "variant.mode", ENUMS["mode"])
    if "t0_min" in var:
        ov["t0_min"] = _num(var["t0_min"], "variant.t0_min", *RANGES["t0_min"])
    out["variant"] = ov

    m = _obj(s.get("machine") or {}, "machine", MACHINE_KEYS)
    om: dict = {"index": _num(m.get("index", 0), "machine.index", *RANGES["index"], integer=True)}
    for k in ("speed_kmh", "brake_decel", "load_length"):
        if m.get(k) is not None:
            om[k] = _num(m[k], "machine." + k, *RANGES[k])
    if m.get("receivers") is not None:
        om["receivers"] = _num(m["receivers"], "machine.receivers", *RANGES["receivers"],
                               integer=True)
    for k in ("lane_start", "lane_end"):
        if m.get(k) is not None:
            om[k] = _point(m[k], "machine." + k)
    out["machine"] = om

    w = _obj(s.get("worker") or {}, "worker", WORKER_KEYS)
    ow: dict = {"index": _num(w.get("index", 0), "worker.index", *RANGES["index"], integer=True)}
    if w.get("health") is not None:
        ow["health"] = _validate_health(w["health"])
    if w.get("armband_side") is not None:
        ow["armband_side"] = _enum(w["armband_side"], "worker.armband_side", ENUMS["armband_side"])
    if w.get("facing") is not None:
        ow["facing"] = _enum(w["facing"], "worker.facing", ENUMS["facing"])
    if w.get("walk_speed") is not None:
        ow["walk_speed"] = _num(w["walk_speed"], "worker.walk_speed", *RANGES["walk_speed"])
    for k in ("start", "cross"):
        if w.get(k) is not None:
            ow[k] = _point(w[k], "worker." + k)
    if w.get("timing") is not None:
        ow["timing"] = _enum(w["timing"], "worker.timing", ENUMS["timing"])
    if "sprint" in w:
        ow["sprint"] = None if w["sprint"] is None else _validate_sprint(w["sprint"])
    if "fall" in w:
        ow["fall"] = None if w["fall"] is None else _validate_fall(w["fall"])
    out["worker"] = ow
    if s.get("anchors") is not None:
        out["anchors"] = _validate_anchors(s["anchors"])
    return out


def _validate_drive_base(s: dict, out: dict) -> dict:
    """Settings of a drive-only base (construction_site): seed, duration (10..180 s) and
    worker.index; safety stays on. Every other key -> 400 (the scene is the pre-computed one)."""
    for k in sorted(set(s) - CONSTRUCTION_TOP_KEYS):
        if s[k] is not None:
            raise BadRequest(f"settings.{k}: not editable on the construction site (drive only)")
    lo, hi = RANGES["seed"]
    out["seed"] = _num(s.get("seed", 0), "seed", lo, hi, integer=True)
    if _bool(s.get("safety", True), "safety") is not True:
        raise BadRequest("safety: the construction drive always runs with the shield")
    out["safety"] = True
    if s.get("duration") is not None:
        out["duration"] = _num(s["duration"], "duration", CONSTRUCTION_MIN_DURATION,
                               CONSTRUCTION_DRIVE["max_duration"])
    w = _obj(s.get("worker") or {}, "worker", WORKER_KEYS)
    for k in sorted(set(w) - {"index"}):
        if w[k] is not None:
            raise BadRequest(f"settings.worker.{k}: not editable on the construction site "
                             "(drive only)")
    out["variant"] = {}
    out["machine"] = {"index": 0}
    # no index: the default worker (CONSTRUCTION_DRIVE, resolved in _build_drive_base)
    out["worker"] = {"index": None if w.get("index") is None else
                     _num(w["index"], "worker.index", *RANGES["index"], integer=True)}
    return out


def _base_title(key: str) -> str:
    """The title of a base (BASES, then DRIVE_BASES)."""
    if key in BASES:
        return BASES[key][0]
    return DRIVE_BASES[key][0]


def _validate_anchors(v: Any) -> list:
    """Moved anchor poles (map scenarios): [{id, x, y}], ids of the base's own anchors."""
    if not isinstance(v, list) or len(v) > MAX_ANCHORS:
        raise BadRequest(f"anchors: expected a list of at most {MAX_ANCHORS} {{id, x, y}}")
    out, seen = [], set()
    for i, a in enumerate(v):
        a = _obj(a, f"anchors[{i}]", ANCHOR_KEYS)
        aid = a.get("id")
        if not isinstance(aid, str) or not _ANCHOR_ID_RE.match(aid):
            raise BadRequest(f"anchors[{i}].id: 1-24 chars of A-Z a-z 0-9 _ . : -")
        if aid in seen:
            raise BadRequest(f"anchors[{i}].id: duplicate {aid!r}")
        seen.add(aid)
        out.append({"id": aid, "x": _num(a.get("x"), f"anchors[{i}].x", BOUNDS[0], BOUNDS[2]),
                    "y": _num(a.get("y"), f"anchors[{i}].y", BOUNDS[1], BOUNDS[3])})
    return out


def _dev(v: Any, name: str = "dev") -> str:
    if not isinstance(v, str) or not _DEV_RE.match(v):
        raise BadRequest(f"{name}: a hub device id of 1-23 chars of A-Z a-z 0-9 _ . : - (e.g. 'arm-02')")
    return v


_PRIVATE_V4 = tuple(ipaddress.ip_network(n) for n in
                    ("127.0.0.0/8", "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))
_HUB_NETLOC_RE = re.compile(r"^(localhost|\d{1,3}(?:\.\d{1,3}){3}|\[::1\])(?::(\d{1,5}))?$", re.I)


def validate_hub_url(raw: Any, self_port: Optional[int] = None) -> str:
    """A hub URL typed by the user -> 'http://host:port', or BadRequest.

    Only http:// to this machine or the local network: localhost, 127.0.0.0/8, ::1, 10.0.0.0/8,
    172.16.0.0/12, 192.168.0.0/16 as literal addresses (no other host names: DNS could point
    anywhere), port 1-65535, no user / password, no path (except '/'), query or fragment, no
    percent-encoding, backslashes, spaces or control characters."""
    if not isinstance(raw, str) or not raw.strip():
        raise BadRequest("url: required, e.g. " + HUB_DEFAULT_URL)
    u = raw.strip()
    if len(u) > 100:
        raise BadRequest("url: at most 100 characters")
    if any(ord(c) <= 32 or ord(c) >= 127 for c in u):
        raise BadRequest("url: no spaces, control or non-ASCII characters")
    if any(c in u for c in "\\%@?#"):
        raise BadRequest("url: no user / password, query, fragment, percent-encoding or backslash")
    if not u.lower().startswith("http://"):
        raise BadRequest("url: only http:// hub URLs are allowed (a SafeDor hub on this machine or "
                         "the local network)")
    rest = u[7:]
    netloc, _, path = rest.partition("/")
    if path:
        raise BadRequest("url: no path; give only http://host:port")
    m = _HUB_NETLOC_RE.match(netloc)
    if not m:
        raise BadRequest("url: the host must be localhost or an IP address on this machine or the "
                         "local network (127.x, 10.x, 172.16-31.x, 192.168.x)")
    host = m.group(1).lower()
    port = int(m.group(2)) if m.group(2) is not None else 80
    if not 1 <= port <= 65535:
        raise BadRequest("url: port must be 1-65535")
    if host == "localhost":
        ip = ipaddress.ip_address("127.0.0.1")
    elif host == "[::1]":
        ip = ipaddress.ip_address("::1")
    else:
        try:
            ip = ipaddress.ip_address(host)
        except ValueError:
            raise BadRequest(f"url: {host!r} is not a valid IPv4 address") from None
    if not (ip.is_loopback if ip.version == 6 else any(ip in n for n in _PRIVATE_V4)):
        raise BadRequest(f"url: {host} is not on this machine or the local network (allowed: "
                         "localhost, 127.x, 10.x, 172.16-31.x, 192.168.x)")
    if self_port is not None and ip.is_loopback and port == self_port:
        raise BadRequest("url: that is this sandbox server, not the SafeDor hub")
    return f"http://{host}:{port}"


def _validate_health(h: Any) -> dict:
    if isinstance(h, str):
        return {"source": "preset", "preset": _enum(h, "worker.health", HEALTH_NAMES[:-1])}
    h = _obj(h, "worker.health", {"source", "preset", "core", "psi", "alertness", "hr", "risk",
                                  "dev", "last_s"})
    src = _enum(h.get("source", "preset"), "worker.health.source", HEALTH_SOURCES)
    if src in ("hub_snapshot", "hub_recording"):
        # live hub (POST /api/hub/connect): the armband's state now, frozen for the run, or the
        # last `last_s` seconds of the server's own hub recording (no client file names)
        allowed = {"source", "dev"} | ({"last_s"} if src == "hub_recording" else set())
        extra = sorted(set(h) - allowed)
        if extra:
            raise BadRequest(f"worker.health: {extra} not used with source {src!r}")
        out = {"source": src, "dev": _dev(h.get("dev"), "worker.health.dev")}
        if src == "hub_recording":
            out["last_s"] = _num(h.get("last_s", 60.0), "worker.health.last_s", *RANGES["last_s"])
        return out
    for k in ("dev", "last_s"):
        if k in h:
            raise BadRequest(f"worker.health.{k}: only used with a hub source")
    preset = _enum(h.get("preset", "custom"), "worker.health.preset", HEALTH_NAMES)
    out: dict = {"source": "preset", "preset": preset}
    if preset != "custom":
        if set(h) - {"source", "preset"}:
            raise BadRequest("worker.health: core / psi / alertness / hr / risk need preset 'custom'")
        return out
    if h.get("core") is None:
        raise BadRequest("worker.health.core: required for preset 'custom'")
    out["core"] = _num(h["core"], "worker.health.core", *RANGES["core"])
    out["psi"] = None if h.get("psi") is None else _num(h["psi"], "worker.health.psi",
                                                        *RANGES["psi"])
    out["alertness"] = None if h.get("alertness") is None else _num(
        h["alertness"], "worker.health.alertness", *RANGES["alertness"])
    out["hr"] = None if h.get("hr") is None else _num(h["hr"], "worker.health.hr", *RANGES["hr"])
    out["risk"] = _enum(h.get("risk", "ok"), "worker.health.risk", RISK_NAMES)
    return out


def _validate_sprint(v: Any) -> dict:
    v = _obj(v, "worker.sprint", {"t", "duration", "speed", "direction"})
    if v.get("t") is None:
        raise BadRequest("worker.sprint.t: required (s)")
    return {"t": _num(v["t"], "worker.sprint.t", 0.0, MAX_DURATION),
            "duration": _num(v.get("duration", 2.0), "worker.sprint.duration",
                             *RANGES["sprint_duration"]),
            "speed": None if v.get("speed") is None else _num(v["speed"], "worker.sprint.speed",
                                                              *RANGES["sprint_speed"]),
            "direction": _enum(v.get("direction", "toward_machine"), "worker.sprint.direction",
                               ENUMS["sprint_direction"])}


def _validate_fall(v: Any) -> dict:
    v = _obj(v, "worker.fall", {"t", "dir"})
    if v.get("t") is None:
        raise BadRequest("worker.fall.t: required (s)")
    return {"t": _num(v["t"], "worker.fall.t", 0.0, MAX_DURATION),
            "dir": _enum(v.get("dir", "toward_lane"), "worker.fall.dir", ENUMS["fall_dir"])}


def _validate_drive(v: Any) -> dict:
    """live_run body.drive = {mode: keys|path} (strict keys; mode defaults to keys)."""
    v = _obj(v, "drive", {"mode"})
    return {"mode": _enum(v.get("mode", "keys"), "drive.mode", DRIVE_MODES)}


def _validate_ctrl(v: Any) -> dict:
    """live_frames body.ctrl = {dir, mode, speed, fall_test} (strict keys; the full control state).
    dir: null or [dx, dy] in the sim frame (x east, y north), each component and the norm at most
    1.5; a norm over 1 is scaled to 1, a norm under 1e-3 means null; the norm scales the speed.
    mode: absent / null = keep. speed: null = the band's speed, else a manual 0..2.5 m/s.
    fall_test: true = force a fall (testing without a band)."""
    v = _obj(v, "ctrl", {"dir", "mode", "speed", "fall_test"})
    out: dict = {"dir": None, "mode": None, "speed": None,
                 "fall_test": _bool(v.get("fall_test", False), "ctrl.fall_test")}
    d = v.get("dir")
    if d is not None:
        if not isinstance(d, (list, tuple)) or len(d) != 2:
            raise BadRequest("ctrl.dir: expected null or [dx, dy]")
        dx = _num(d[0], "ctrl.dir[0]", -DRIVE_DIR_MAX, DRIVE_DIR_MAX)
        dy = _num(d[1], "ctrl.dir[1]", -DRIVE_DIR_MAX, DRIVE_DIR_MAX)
        n = math.hypot(dx, dy)
        if n > DRIVE_DIR_MAX:
            raise BadRequest(f"ctrl.dir: length {n:.3g} is over {DRIVE_DIR_MAX:g}")
        if n >= 1e-3:
            f = 1.0 / n if n > 1.0 else 1.0
            out["dir"] = (dx * f, dy * f)
    if v.get("mode") is not None:
        out["mode"] = _enum(v["mode"], "ctrl.mode", DRIVE_MODES)
    if v.get("speed") is not None:
        out["speed"] = _num(v["speed"], "ctrl.speed", 0.0, DRIVE_MAX_SPEED)
    return out


# ---------------------------------------------------------------- health sources (adapters)
_PARAMS_CACHE: dict = {}


def proxsim_params() -> dict:
    """export3d.build_params() (cached): constants, health table, preview vectors."""
    if "p" not in _PARAMS_CACHE:
        _PARAMS_CACHE["p"] = E.build_params()
    return _PARAMS_CACHE["p"]


def _state_from_dict(d: dict) -> "HealthState":
    names = {f.name for f in dataclasses.fields(HealthState)}
    return HealthState(**{k: v for k, v in d.items() if k in names})


def preset_state(name: str) -> "HealthState":
    """healthy / danger / impaired: scenarios.HEALTH_PRESETS. caution / warning: the example
    states proxsim exports for the JS preview (export3d.build_params envelope_vectors), so no
    health number is retyped here."""
    if name in SC.HEALTH_PRESETS:
        return SC.HEALTH_PRESETS[name]()
    for ev in proxsim_params().get("envelope_vectors", []):
        if ev.get("name", "").split(" ")[0] == name:
            return _state_from_dict(ev["state"])
    raise BadRequest(f"health preset {name!r} is not exported by this proxsim version")


def custom_state(h: dict) -> "HealthState":
    ref = SC.healthy_state()          # core_var / act_lvl of the healthy preset
    return HealthState(t=0.0, risk=h["risk"], psi=h["psi"], core=h["core"], core_var=ref.core_var,
                       hr=h["hr"], hr_ok=h["hr"] is not None, act_lvl=ref.act_lvl,
                       state="working", alertness=h["alertness"])


class _TargetHealth:
    """Health of one worker replaced (static state, optional armband fall event); the other
    workers keep the scenario's own source.

    The armband fall flag: an edited fall (fall_event_t) wins; with no fall edit
    (keep_base_fall) the scenario's own fall flag at t is kept (e.g. fall_in_path's scripted
    armband event), so a health edit never silently drops it; a removed fall (fall: null) gives
    fall = False."""

    def __init__(self, base, target: str, state=None, fall_event_t: Optional[float] = None,
                 base_state0=None, keep_base_fall: bool = False):
        self.base, self.target, self.state = base, target, state
        self.fall_event_t = fall_event_t
        self.base_state0 = base_state0
        self.keep_base_fall = keep_base_fall

    def get(self, t: float, worker_id: str = ""):
        if worker_id != self.target:
            return self.base.get(t, worker_id)
        h = self.state if self.state is not None else self.base_state0
        h = dataclasses.replace(h, t=float(t))
        if self.fall_event_t is not None:
            h = dataclasses.replace(h, fall=t >= self.fall_event_t)
        elif self.keep_base_fall:
            h = dataclasses.replace(h, fall=bool(self.base.get(t, worker_id).fall))
        else:
            h = dataclasses.replace(h, fall=False)
        return h


class _DevHealth:
    """Health of one worker taken from a hub HealthSource (live HubHealth, a frozen snapshot or a
    replayed recording) under the hub device id `dev`; the other workers keep the scenario's own
    source. band_fall (live runs: HubSession.band_fall): a callable -> None (the band never sent
    fall_st: keep the source's fall flag, HubHealth's 30 s hold after an ev 'fall') or the band's
    own fall state (band_fallen: countdown / help = fallen, check = not). An edited fall
    (fall_event_t) sets the armband fall flag from that time on."""

    def __init__(self, base, target: str, src, dev: str, fall_event_t: Optional[float] = None,
                 band_fall=None):
        self.base, self.target, self.src, self.dev = base, target, src, dev
        self.fall_event_t = fall_event_t
        self.band_fall = band_fall

    def get(self, t: float, worker_id: str = ""):
        if worker_id != self.target:
            return self.base.get(t, worker_id)
        h = dataclasses.replace(self.src.get(t, self.dev), t=float(t))
        bf = self.band_fall() if self.band_fall is not None else None
        if bf is not None:
            h = dataclasses.replace(h, fall=bool(bf))
        if self.fall_event_t is not None and t >= self.fall_event_t:
            h = dataclasses.replace(h, fall=True)
        return h


class _DriveHealth(_DevHealth):
    """_DevHealth of a driven worker (Drive with band): the armband fall flag is the drive's own
    sim-side fall flag (flag(), set in on_tick of tick t), not HubHealth's 30 s event hold. health
    .get of tick t+dt runs after world.step to t+dt, so the body fall (spec.fall_at) and
    HealthState.fall switch on the SAME tick, and a fall_cancel / help_clear stands the worker up
    for the safety envelope too."""

    def __init__(self, base, target: str, src, dev: str, flag):
        super().__init__(base, target, src, dev)
        self.flag = flag

    def get(self, t: float, worker_id: str = ""):
        h = super().get(t, worker_id)
        if worker_id == self.target:
            h = dataclasses.replace(h, fall=bool(self.flag()))
        return h


# ---------------------------------------------------------------- geometry helpers
def _seg_speed(path) -> Optional[float]:
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if t1 > t0 and d > 1e-6:
            return d / (t1 - t0)
    return None


def _path_pos(path, t: float) -> tuple:
    if t <= path[0][0] or len(path) == 1:
        return (path[0][1], path[0][2])
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        if t0 <= t <= t1:
            f = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
            return (x0 + f * (x1 - x0), y0 + f * (y1 - y0))
    return (path[-1][1], path[-1][2])


def _path_dir(path, t: float) -> Optional[tuple]:
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if t0 <= t < t1 and d > 1e-6:
            return ((x1 - x0) / d, (y1 - y0) / d)
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):   # first moving segment
        d = math.hypot(x1 - x0, y1 - y0)
        if d > 1e-6:
            return ((x1 - x0) / d, (y1 - y0) / d)
    return None


def _veh_pose_at(v, t: float) -> tuple:
    """Planned pose of a vehicle that drives its path at cruise from t = 0 (no safety)."""
    if len(v.path) < 2:
        return (v.path[0][0], v.path[0][1], 0.0)
    total = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(v.path, v.path[1:]))
    return pose_on_path(min(v.v_cruise * t, total), v.path)


def _rx_world(v, pose) -> list:
    x, y, h = pose
    c, s = math.cos(h), math.sin(h)
    return [(x + c * mx - s * my, y + s * mx + c * my) for mx, my in v.receivers]


def _first_time_within(wpath, v, r_target: float, dt: float = 0.01,
                       t_max: Optional[float] = None) -> Optional[float]:
    """Generalised scenarios._first_time_within: the worker's planned path vs a vehicle driving
    ANY polyline at cruise (proxsim's helper assumes the default east lane). The scan stops at
    t_max (the run's duration), so a slow machine on a long lane cannot make it scan thousands
    of seconds of a path the run never reaches."""
    t, t_end = 0.0, wpath[-1][0]
    if t_max is not None:
        t_end = min(t_end, float(t_max))
    while t <= t_end:
        wx, wy = _path_pos(wpath, t)
        r = min(math.hypot(wx - rx, wy - ry) for rx, ry in _rx_world(v, _veh_pose_at(v, t)))
        if r <= r_target:
            return t
        t += dt
    return None


def _appear_range(base: str, v, tech: str, bp: str) -> float:
    """Range where the worker steps out of the shed, recomputed for the EDITED machine with the
    scenario's own rule (scenarios.appear_range / pendulum_load), proxsim constants only."""
    if base == "pendulum_load":
        return min(SafetyController(v, P, tech=tech, brake_policy=b).protective_distance(
            v.v_cruise)[0] for b in ("spec", "best"))
    c = SafetyController(v, P, tech=tech, brake_policy=bp)
    sp_h = c.protective_distance(v.v_cruise, envelope(SC.healthy_state()))[0]
    sp_d = c.protective_distance(v.v_cruise, envelope(SC.danger_state()))[0]
    return sp_h + SC.APPEAR_FRAC * (sp_d - sp_h)


def _strip_occlusion(scen, wid: str) -> None:
    t_app = scen.meta.get("t_appear")
    if t_app is None:
        return
    scen.dropouts = [d for d in scen.dropouts
                     if not (len(d) > 2 and d[2] == wid and float(d[0]) == 0.0
                             and abs(float(d[1]) - float(t_app)) < 1e-9)]
    for k in ("t_appear", "r_appear", "obstacles"):
        scen.meta.pop(k, None)
    roster = dict(scen.meta.get("roster") or {})
    roster.pop(wid, None)
    scen.meta["roster"] = roster


def _occlude(scen, w, v, r_app: float, warnings: list) -> None:
    """Generalised scenarios._occlude: hide the worker behind a shed (range dropout + roster)
    until its planned range to the machine drops to r_app. The shed rectangle sits beside the
    walk, on the machine's side (identical to proxsim's for the default north walk)."""
    t_app = _first_time_within(w.path, v, r_app, t_max=scen.duration)
    if t_app is None:
        warnings.append(f"the worker never comes within {r_app:.1f} m of {v.id} during the run: "
                        "no shed")
        return
    p0 = (w.path[0][1], w.path[0][2])
    pa = _path_pos(w.path, t_app)
    d = _path_dir(w.path, 0.0) or (0.0, 1.0)
    n = (-d[1], d[0])
    vs = (v.path[0][0] - p0[0], v.path[0][1] - p0[1])
    if n[0] * vs[0] + n[1] * vs[1] < 0:
        n = (-n[0], -n[1])
    a = (p0[0] - 2.0 * d[0], p0[1] - 2.0 * d[1])
    pts = [(q[0] + n[0] * o, q[1] + n[1] * o) for q in (a, pa) for o in (0.6, 9.0)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    scen.meta.update(t_appear=t_app, r_appear=r_app,
                     obstacles=[[min(xs), min(ys), max(xs), max(ys)]])
    scen.meta.setdefault("roster", {})[w.id] = (t_app, math.inf)
    scen.dropouts = list(scen.dropouts) + [(0.0, t_app, w.id, None)]


def _walk_meets_lane(p0, p1, lane) -> Optional[tuple]:
    """First point where the segment p0 -> p1 meets the lane polyline -> (point, distance from
    p0), or None. Parallel overlaps count at their first point."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    best = None
    for a, b in zip(lane, lane[1:]):
        ex, ey = b[0] - a[0], b[1] - a[1]
        den = dx * ey - dy * ex
        wx, wy = a[0] - p0[0], a[1] - p0[1]
        if abs(den) < 1e-12:
            if abs(wx * dy - wy * dx) > 1e-9:            # parallel, not on the same line
                continue
            L2 = dx * dx + dy * dy
            ua, ub = sorted(((q[0] - p0[0]) * dx + (q[1] - p0[1]) * dy) / L2 for q in (a, b))
            lo, hi = max(ua, 0.0), min(ub, 1.0)
            if lo > hi:                                    # collinear but no overlap
                continue
            u = lo
        else:
            u = (wx * ey - wy * ex) / den                  # along p0 -> p1
            s = (wx * dy - wy * dx) / den                  # along a -> b
            if not (-1e-9 <= u <= 1 + 1e-9 and -1e-9 <= s <= 1 + 1e-9):
                continue
        u = min(max(u, 0.0), 1.0)
        if best is None or u < best:
            best = u
    if best is None:
        return None
    pt = (p0[0] + best * dx, p0[1] + best * dy)
    return pt, best * math.hypot(dx, dy)


# ---------------------------------------------------------------- build the scenario
def _apply_anchors(scen, anchors: list, warnings: list) -> None:
    """Moved anchor poles -> the Scenario's AnchorSpec list (radio ranges AND the map use it)."""
    if not scen.anchors:
        why = " (relative map: no anchor poles)" if scen.map_mode == "relative" else ""
        raise BadRequest(f"anchors: this scenario has no anchor poles{why}")
    idx = {a.id: i for i, a in enumerate(scen.anchors)}
    moved = []
    for a in anchors:
        if a["id"] not in idx:
            raise BadRequest(f"anchors: unknown anchor {a['id']!r}; this scenario has "
                             f"{sorted(idx)}")
        i = idx[a["id"]]
        old = scen.anchors[i]
        if abs(old.x - a["x"]) > 1e-9 or abs(old.y - a["y"]) > 1e-9:
            moved.append(f"{a['id']} ({a['x']:.1f}, {a['y']:.1f})")
        scen.anchors[i] = dataclasses.replace(old, x=float(a["x"]), y=float(a["y"]))
    pts = [(a.id, a.x, a.y) for a in scen.anchors]
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            if math.hypot(pts[i][1] - pts[j][1], pts[i][2] - pts[j][2]) < ANCHOR_MIN_GAP:
                raise BadRequest(f"anchors: {pts[i][0]} and {pts[j][0]} are closer than "
                                 f"{ANCHOR_MIN_GAP:g} m")
    if scen.map_mode == "anchored" and len(pts) >= 3:
        # multilateration needs a real triangle: the best triple's height over its longest side
        best = 0.0
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                for k in range(j + 1, len(pts)):
                    (_, ax, ay), (_, bx, by), (_, cx, cy) = pts[i], pts[j], pts[k]
                    area2 = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
                    side = max(math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by),
                               math.hypot(ax - cx, ay - cy))
                    best = max(best, area2 / side if side > 0 else 0.0)
        if best < ANCHOR_MIN_SPREAD:
            raise BadRequest("anchors: the anchor poles lie (almost) on one line; the anchored "
                             "map needs a triangle (move one pole sideways)")
    if moved:
        warnings.append("anchor poles moved (radio ranges and the map use them): " + ", ".join(moved))


def build_scenario(s: dict, hub: Any = None, preview: bool = False) -> tuple:
    """Validated settings -> (Scenario, HealthSource, run kwargs, warnings, adapters used).
    hub: the server's live HubSession (needed by the hub_snapshot / hub_recording sources).
    preview: for /api/facts (a hub recording replay may come from the short preview cache)."""
    if PROXSIM_ERR:
        raise RuntimeError("proxsim is not importable: " + PROXSIM_ERR)
    base = s["base"]
    if base in DRIVE_BASES:
        return _build_drive_base(s)
    warnings: list = []
    tech = s.get("tech") or "uwb_twr"
    bp = s.get("brake_policy")
    kw: dict = {"tech": tech}
    var = s.get("variant", {})
    for k in ("occluded", "mode", "t0_min"):
        if k in var:
            kw[k] = var[k]
    if bp is not None:
        kw["brake_policy"] = bp
    scen, src, _label = _ORIG_RESOLVE(base, **kw)
    scen = copy.deepcopy(scen)
    scen.tech = tech
    bp = bp or scen.meta.get("brake_policy", "spec")

    m, wk = s.get("machine", {}), s.get("worker", {})
    if m.get("index", 0) >= len(scen.vehicles):
        raise BadRequest(f"machine.index: {base} has {len(scen.vehicles)} machine(s)")
    if wk.get("index", 0) >= len(scen.workers):
        raise BadRequest(f"worker.index: {base} has {len(scen.workers)} worker(s)")
    vi, wi = m.get("index", 0), wk.get("index", 0)
    v, w = scen.vehicles[vi], scen.workers[wi]
    if "duration" in s:                              # first: the shed scan is bounded by it
        scen.duration = s["duration"]
    if "anchors" in s:
        _apply_anchors(scen, s["anchors"], warnings)
    kind = vehicle_class_of(v)
    occ_before = scen.meta.get("t_appear") is not None
    geometry_changed = False

    # -- machine
    if "speed_kmh" in m:
        v.v_cruise = m["speed_kmh"] / 3.6
        v.v_slow = min(v.v_slow, v.v_cruise)
        geometry_changed = True
    if "brake_decel" in m:
        v.a_brake = m["brake_decel"]
        geometry_changed = True
    if "receivers" in m:
        n = m["receivers"]
        L, W = v.length, v.width
        full = SC.tractor_receivers(L, W)                       # FL, FR, rear centre
        if n == 3:
            v.receivers = full
        elif n == 2:
            v.receivers = full[:2] if kind == "tractor" else [(L / 2.0, 0.0), (-L / 2.0, 0.0)]
        else:
            v.receivers = [(full[0][0], 0.0)] if kind == "tractor" else [(L / 2.0, 0.0)]
        geometry_changed = True
    if "load_length" in m:
        if kind != "tractor":
            raise BadRequest("machine.load_length: only a tractor can carry a hanging load")
        v.pendulum_L = m["load_length"]
        if v.pendulum_L > 0 and v.pendulum_x == 0.0:
            v.pendulum_x = P.PENDULUM_PIVOT_X
        geometry_changed = True
    if "lane_start" in m or "lane_end" in m:
        a = m.get("lane_start", tuple(v.path[0]))
        b = m.get("lane_end", tuple(v.path[-1]))
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 5.0:
            raise BadRequest("machine.lane_start / lane_end: the lane must be at least 5 m long")
        if len(v.path) > 2:
            warnings.append(f"{v.id}: the lane edit replaces its {len(v.path)}-point path "
                            "with a straight lane")
        v.path = [tuple(a), tuple(b)]
        geometry_changed = True

    # -- worker path
    path_keys = {"start", "cross", "timing", "walk_speed"}
    rebuild = bool(path_keys & set(wk)) or (geometry_changed and base in CROSSING_FAMILY | {
        "pendulum_load"} and any(k in m for k in ("speed_kmh", "lane_start", "lane_end")))
    ws = wk.get("walk_speed") or _seg_speed(w.path) or P.WALK_SPEED
    if rebuild and (base in CROSSING_FAMILY or base == "pendulum_load" or "cross" in wk):
        start = wk.get("start", (w.path[0][1], w.path[0][2]))
        if "cross" in wk:
            cross = wk["cross"]
        elif len(w.path) >= 2:
            cross = (w.path[1][1], w.path[1][2])
        else:
            raise BadRequest("worker.cross: required for a standing worker (where to walk to)")
        d0 = math.hypot(cross[0] - start[0], cross[1] - start[1])
        if d0 < 1.0:
            raise BadRequest("worker.start / cross: must be at least 1 m apart")
        u = ((cross[0] - start[0]) / d0, (cross[1] - start[1]) / d0)
        beyond = inspect.signature(SC.crossing_worker).parameters["beyond"].default
        timing = wk.get("timing", "collide")
        end = (cross[0] + u[0] * beyond, cross[1] + u[1] * beyond)
        if timing == "collide":
            # the worker is ON the lane (where the walk start -> crossing point -> beyond meets
            # it) when the machine's centre gets there at cruise: a sure hit without the safety
            # layer, as scenarios.crossing_worker does for the default lane
            hit = _walk_meets_lane(start, end, v.path)
            if hit is None:
                raise BadRequest("worker.start / cross: the walk from the start through the "
                                 "crossing point does not cross the machine's lane, so timing "
                                 "'collide' has no meeting point (move a point onto the other "
                                 "side of the lane, or use timing 'keep')")
            xpt, s_x = hit
            t_c = project_on_path(xpt, v.path) / max(v.v_cruise, 1e-6)
            if t_c > MAX_DURATION:
                raise BadRequest(f"worker.cross: {v.id} reaches the crossing at t = {t_c:.0f} s "
                                 f"(over {MAX_DURATION:g} s); move the crossing point closer to "
                                 "the lane start or raise the speed")
            if t_c > scen.duration:
                warnings.append(f"{v.id} reaches the crossing at t = {t_c:.1f} s, after the run "
                                f"ends ({scen.duration:g} s)")
            t_s = t_c - s_x / ws                     # leave the start at t_s
            if t_s >= 0:
                pts = [(0.0, *start)] + ([(t_s, *start)] if t_s > 1e-6 else [])
                p_start, t_start = start, t_s
            else:
                p_start = (xpt[0] - u[0] * ws * t_c, xpt[1] - u[1] * ws * t_c)
                t_start = 0.0
                warnings.append(f"collide timing: the worker starts at ({p_start[0]:.1f}, "
                                f"{p_start[1]:.1f}) to reach the lane when {v.id} does")
                pts = [(0.0, *p_start)]
            # straight walk along u from p_start: on the lane at t_c, then the crossing point
            # (unless the moved start is already past it), then `beyond`
            a_cross = (cross[0] - p_start[0]) * u[0] + (cross[1] - p_start[1]) * u[1]
            if a_cross > 1e-6:
                pts.append((t_start + a_cross / ws, *cross))
            a_end = (end[0] - p_start[0]) * u[0] + (end[1] - p_start[1]) * u[1]
            pts.append((t_start + a_end / ws, *end))
        else:
            t_cross = d0 / ws
            pts = [(0.0, *start), (t_cross, *cross), (t_cross + beyond / ws, *end)]
        w.path = [(float(t), float(x), float(y)) for t, x, y in pts]
    elif "walk_speed" in wk:
        old = _seg_speed(w.path)
        if old is None:
            warnings.append("worker.walk_speed: this worker does not walk (ignored)")
        else:
            out, t = [w.path[0]], w.path[0][0]
            for (t0, x0, y0), (t1, x1, y1) in zip(w.path, w.path[1:]):
                d = math.hypot(x1 - x0, y1 - y0)
                t += d / ws if d > 1e-6 else (t1 - t0)
                out.append((t, x1, y1))
            w.path = out
    elif "start" in wk:                              # move the whole scripted path
        dx, dy = wk["start"][0] - w.path[0][1], wk["start"][1] - w.path[0][2]
        w.path = [(t, x + dx, y + dy) for t, x, y in w.path]

    # -- armband side / facing
    if "armband_side" in wk:
        w.tag_side = wk["armband_side"]
    if wk.get("facing", "auto") != "auto":
        d = _path_dir(w.path, 0.0)
        if d is None:
            warnings.append("worker.facing: a standing worker has no facing (ignored)")
        else:
            left = (-d[1], d[0])
            p = (w.path[0][1], w.path[0][2])
            r = (v.path[0][0] - p[0], v.path[0][1] - p[1])
            mach_left = left[0] * r[0] + left[1] * r[1] > 0
            side = ("left" if mach_left else "right") if wk["facing"] == "toward" else \
                ("right" if mach_left else "left")
            if "armband_side" in wk and wk["armband_side"] != side:
                warnings.append(f"worker.facing '{wk['facing']}' overrides armband_side")
            w.tag_side = side

    # -- sprint / fall
    if "sprint" in wk:
        sp = wk["sprint"]
        if sp is None:
            w.sprint, w.sprint_trigger = None, None
            scen.meta.pop("sprint_trigger", None)
        else:
            t0 = sp["t"]
            spd = sp["speed"] or P.SPRINT_SPEED
            d = _path_dir(w.path, t0) if sp["direction"] == "path" else None
            if d is None:
                wx, wy = _path_pos(w.path, t0)
                vx, vy, _ = _veh_pose_at(v, t0)
                n = math.hypot(vx - wx, vy - wy) or 1.0
                d = ((vx - wx) / n, (vy - wy) / n)
            w.sprint = (t0, t0 + sp["duration"], d[0] * spd, d[1] * spd)
            w.sprint_trigger = None
            scen.meta.pop("sprint_trigger", None)
    fall_event_t = None
    if "fall" in wk:
        fl = wk["fall"]
        if fl is None:
            w.fall_at, w.fall_dir = None, None
            for k in ("fall_at", "fall_event_t"):
                scen.meta.pop(k, None)
        else:
            w.fall_at = fl["t"]
            if fl["dir"] == "random":
                w.fall_dir = None
            elif fl["dir"] == "toward_lane":
                wx, wy = _path_pos(w.path, fl["t"])
                s_ = project_on_path((wx, wy), v.path)
                lx, ly, _ = pose_on_path(s_, v.path)
                w.fall_dir = math.atan2(ly - wy, lx - wx)
            fall_event_t = fl["t"] + P.FALL_DETECT_DELAY
            scen.meta.update(fall_at=fl["t"], fall_event_t=fall_event_t)

    # -- occlusion (shed) for the edited geometry
    occluded = var.get("occluded", True)
    if occ_before and (rebuild or geometry_changed or not occluded):
        _strip_occlusion(scen, w.id)
        if occluded:
            _occlude(scen, w, v, _appear_range(base, v, tech, bp), warnings)

    # -- cost budget (duration set above)
    dur = float(scen.duration)
    if scen.map_mode and dur > MAX_MAP_DURATION:
        raise BadRequest(f"duration: map runs are limited to {MAX_MAP_DURATION:g} s")
    pair_s = dur * max(1, len(scen.vehicles)) * max(1, len(scen.workers))
    if pair_s > MAX_PAIR_SECONDS:
        raise BadRequest(f"duration: {dur:g} s x {len(scen.vehicles)} machines x "
                         f"{len(scen.workers)} workers is over the budget of "
                         f"{MAX_PAIR_SECONDS:g} machine-worker-seconds")

    # -- health
    base_src = src if src is not None else StaticHealth(SIMMOD.healthy_state())
    h = wk.get("health")
    state = None
    hub_src = h is not None and h["source"] != "preset"
    if h is not None and not hub_src and h["preset"] != "scenario":
        state = custom_state(h) if h["preset"] == "custom" else preset_state(h["preset"])
    health = base_src
    hlabel = None
    if hub_src:
        if hub is None:
            raise HubUnavailable("worker.health: the live hub is not connected (connect it first: "
                                 "POST /api/hub/connect)")
        hsrc, hlabel = hub.health_source(h, preview=preview)
        health = _DevHealth(base_src, w.id, hsrc, h["dev"], fall_event_t=fall_event_t)
        if fall_event_t is not None:
            hlabel += f" + armband fall event at t={fall_event_t:g} s"
        if isinstance(base_src, ScriptedHealth):
            warnings.append("worker.health: the hub health replaces the scenario's scripted "
                            "health timeline")
        hlabel = "sandbox: " + hlabel
    elif state is not None or "fall" in wk:
        state0 = base_src.get(0.0, w.id)
        if state0.fall:
            state0 = dataclasses.replace(state0, fall=False)
        keep_fall = "fall" not in wk
        health = _TargetHealth(base_src, w.id, state=state, fall_event_t=fall_event_t,
                               base_state0=state0, keep_base_fall=keep_fall)
        scripted = isinstance(base_src, ScriptedHealth)
        base_falls = keep_fall and scripted and getattr(w, "fall_at", None) is not None
        if state is not None and scripted:
            warnings.append("worker.health: the static state replaces the scenario's scripted "
                            "health timeline" + (" (its armband fall event is kept)"
                                                 if base_falls else ""))
        if state is None:
            hlabel = "scenario start state (static)"
        elif h["preset"] == "custom":
            hlabel = (f"custom: core {h['core']:g} C, PSI {'-' if h['psi'] is None else h['psi']}"
                      f", HR {'-' if h['hr'] is None else h['hr']}, alertness "
                      f"{'-' if h['alertness'] is None else h['alertness']}, risk {h['risk']}")
        else:
            hlabel = f"static preset '{h['preset']}'"
        if fall_event_t is not None:
            hlabel += f" + armband fall event at t={fall_event_t:g} s"
        elif base_falls:
            hlabel += " + the scenario's armband fall event"
        hlabel = "sandbox: " + hlabel
    note = (scen.note + "; " if scen.note else "") + "sandbox edit"
    scen.note = note
    run_kw = dict(tech=tech, safety=s.get("safety", True), brake_policy=bp)
    info = dict(vehicle_index=vi, worker_index=wi, health_label=hlabel, kind=kind)
    return scen, health, run_kw, warnings, info


def _build_drive_base(s: dict) -> tuple:
    """build_scenario of a drive-only base (construction_site): the pre-computed scene's site (16
    crew, crowd-located anchors, UWB), built with duration = the run's duration so every scripted
    walk completes and each worker then holds at its last work spot (the 60 s default would cut
    four walks mid-step). The machines keep their own scripts. No shed / anchor / layout edits.
    Its own budget (no MAX_MAP_DURATION / MAX_PAIR_SECONDS): duration <= 180 s."""
    if SA is None:
        raise BadRequest("base: the construction drive is not available (tools/site_assist.py: "
                         f"{SITE_ASSIST_ERR})")
    dur = float(s.get("duration", CONSTRUCTION_DRIVE["duration"]))
    if not CONSTRUCTION_MIN_DURATION <= dur <= CONSTRUCTION_DRIVE["max_duration"]:
        raise BadRequest(f"duration: the construction drive takes {CONSTRUCTION_MIN_DURATION:g}"
                         f"-{CONSTRUCTION_DRIVE['max_duration']:g} s")
    scen, src, _label = _ORIG_RESOLVE("construction_site", mode="anchored", crew=16,
                                      crowd_anchors=True, duration=dur)
    scen = copy.deepcopy(scen)                       # meta holds the module's SITE dict
    scen.duration = dur
    scen.tech = "uwb_twr"
    wi = s.setdefault("worker", {}).get("index")
    if wi is None:
        wi = s["worker"]["index"] = [w.id for w in scen.workers].index(
            CONSTRUCTION_DRIVE["default_worker"])
    if wi >= len(scen.workers):
        raise BadRequest(f"worker.index: {s['base']} has {len(scen.workers)} worker(s)")
    scen.note = (scen.note + "; " if scen.note else "") + "sandbox drive"
    health = src if src is not None else StaticHealth(SIMMOD.healthy_state())
    run_kw = dict(tech="uwb_twr", safety=True,
                  brake_policy=scen.meta.get("brake_policy", "spec"))
    info = dict(vehicle_index=0, worker_index=wi, health_label=None,
                kind=vehicle_class_of(scen.vehicles[0]))
    return scen, health, run_kw, [], info


# ---------------------------------------------------------------- run + export (adapter)
def run_settings(s: dict, hub: Any = None) -> dict:
    """Build, run (under export3d.Capture) and export. Adapter: export3d.run_export takes a
    scenario NAME and only records the health of the scenario's own source, so a Scenario object
    with an edited HealthSource runs here under our own Capture with the source wrapped in
    export3d._RecHealth (the export then shows the edited health)."""
    t_wall = time.perf_counter()
    scen, health, run_kw, warnings, info = build_scenario(s, hub)
    seed = s.get("seed", 0)
    rec = E._RecHealth(health)
    with E.Capture() as cap:
        cap.health = rec
        log = SIMMOD.run(scen, seed=seed, health=rec, **run_kw)
    cap.health = rec            # Capture's patched resolve may have been hit by another thread
    return export_run(s, scen, health, run_kw, warnings, info, log, cap, t_wall,
                      time.perf_counter() - t_wall)


def export_run(s: dict, scen, health, run_kw: dict, warnings: list, info: dict, log, cap,
               t_wall: float, t_sim: float, title: Optional[str] = None,
               baseline_health: Any = None, baseline: bool = True,
               build_options: Optional[dict] = None) -> dict:
    """A captured Log -> the /api/run export (+ the no-shield baseline run and the result card).
    baseline=False skips the no-safety baseline run (a driven walk cannot be replayed honestly):
    metrics.baseline is then null. build_options (the construction drive): export3d.build_run
    size options; export3d.export_log is mirrored with them (no baseline, scenario note)."""
    if len(cap.truths) != len(log.t) or len(log.frames) != len(log.t):
        raise RuntimeError("capture out of step")
    log.extra["px3d_capture"] = cap
    seed = s.get("seed", 0)
    bl = None
    if baseline and run_kw["safety"]:
        bl = SIMMOD.run(scen, seed=seed, health=baseline_health or health, lean=True,
                        **{k: v for k, v in run_kw.items() if k != "safety"}, safety=False)
    title = title or f"What if: {_base_title(s['base'])}"
    if build_options is None:
        d = E.export_log(log, cap, key="sandbox", title=title, group="sandbox", baseline=bl)
    else:
        import numpy as np
        d = E.build_run("sandbox", log, cap, title=title, group="sandbox",
                        options=dict(build_options))
        mt = E.metrics_dict(log)
        mt["baseline"] = None
        if log.scenario.map_mode:
            sel = log.t > 5.0
            w_ = log.map_rmse_w[sel]
            mt["map_rmse_workers_mean"] = E._r(np.nanmean(w_), 3) if np.isfinite(w_).any() \
                else None
        d["metrics"] = mt
        d["meta"]["note"] = log.scenario.note
        d = E.strip_private(d)
    m = d["meta"]
    m["key"], m["title"], m["group"] = "sandbox", title, "sandbox"
    if info["health_label"]:
        m["workers"][info["worker_index"]]["health_source"] = info["health_label"]
    frames = d.get("frames") or []
    vi = info["vehicle_index"]
    sps = [f["v"][vi][6] for f in frames if f["v"][vi][6] is not None]
    d["sandbox"] = dict(
        settings=s, base=s["base"], warnings=warnings, disclaimer=DISCLAIMER,
        vehicle_index=vi, worker_index=info["worker_index"],
        timing=dict(total_s=round(time.perf_counter() - t_wall, 3), sim_s=round(t_sim, 3),
                    sim_runtime_s=round(float(log.runtime_s), 3)),
        result=dict(first_stop=d["metrics"].get("first_stop"),
                    min_clearance=d["metrics"].get("min_clearance"),
                    collision=d["metrics"].get("collision"),
                    baseline=d["metrics"].get("baseline"),
                    S_p_min=min(sps) if sps else None, S_p_max=max(sps) if sps else None),
    )
    return d


def machine_facts(s: dict, hub: Any = None) -> dict:
    """POST /api/facts: controller facts of the edited machine + S_p for the edited health."""
    scen, health, run_kw, warnings, info = build_scenario(s, hub, preview=True)
    v = scen.vehicles[info["vehicle_index"]]
    wid = scen.workers[info["worker_index"]].id
    c = SafetyController(v, P, tech=run_kw["tech"], brake_policy=run_kw["brake_policy"])
    h = health.get(0.0, wid)
    env = envelope(h, height=scen.workers[info["worker_index"]].height)
    env_h = envelope(SC.healthy_state(), height=scen.workers[info["worker_index"]].height)
    sp, parts = c.protective_distance(v.v_cruise, env)
    sp_h = c.protective_distance(v.v_cruise, env_h)[0]
    return dict(
        ok=True, tech=run_kw["tech"], brake_policy=run_kw["brake_policy"], warnings=warnings,
        machine=dict(id=v.id, kind=info["kind"], a=c.a, a_eff=c.a_eff, T_r=c.T_r,
                     C_static=c.C_static, body_reach=c.body_reach, swing=c.swing,
                     v_cruise=v.v_cruise, v_slow=v.v_slow, a_brake=v.a_brake,
                     length=v.length, width=v.width, receivers=[list(r) for r in v.receivers],
                     pendulum_L=v.pendulum_L, path=[list(p) for p in v.path]),
        worker=dict(id=wid, height=scen.workers[info["worker_index"]].height,
                    state=E._safe_value(dataclasses.asdict(h)),
                    envelope=dict(v_h=env.v_h, extra_margin=env.extra_margin,
                                  k_total=env.k_total, can_self_evade=env.can_self_evade)),
        S_p=sp, S_p_healthy=sp_h, k=sp / sp_h, parts=E._safe_value(parts),
        disclaimer=DISCLAIMER)


# ---------------------------------------------------------------- scenarios / constants
_SCEN_CACHE: dict = {}


def scenario_defaults() -> dict:
    if "d" in _SCEN_CACHE:
        return _SCEN_CACHE["d"]
    bases = []
    for key, (title, group, var) in BASES.items():
        try:
            scen, src, _ = _ORIG_RESOLVE(key, tech="uwb_twr")
        except Exception as exc:                     # a base that does not build: list it disabled
            bases.append(dict(key=key, title=title, group=group, error=str(exc)))
            continue
        v, w = scen.vehicles[0], scen.workers[0]
        machines = [dict(id=x.id, kind=vehicle_class_of(x), speed_kmh=round(x.v_cruise * 3.6, 3),
                         brake_decel=x.a_brake, receivers=len(x.receivers),
                         lane_start=list(x.path[0]), lane_end=list(x.path[-1]),
                         path_points=len(x.path), load_length=x.pendulum_L)
                    for x in scen.vehicles]
        workers = [dict(id=x.id, start=[x.path[0][1], x.path[0][2]],
                        cross=([x.path[1][1], x.path[1][2]] if key in CROSSING_FAMILY | {
                            "pendulum_load"} and len(x.path) >= 2 else None),
                        walk_speed=_seg_speed(x.path), armband_side=x.tag_side,
                        fall_t=x.fall_at, sprint_t=(x.sprint[0] if x.sprint and not
                                                    x.sprint_trigger else None),
                        sprint_trigger=list(x.sprint_trigger) if x.sprint_trigger else None,
                        height=x.height)
                   for x in scen.workers]
        bases.append(dict(
            key=key, title=title, group=group, duration=scen.duration, tech=scen.tech,
            map_mode=scen.map_mode, variants=list(var), machines=machines, workers=workers,
            health=E.health_source_label(src) if src is not None else "static preset 'healthy'",
            shed=scen.meta.get("t_appear") is not None, t_appear=scen.meta.get("t_appear"),
            obstacles=scen.meta.get("obstacles") or [], note=scen.note))
    _SCEN_CACHE["d"] = dict(
        ok=True, schema=SETTINGS_SCHEMA, bases=bases, enums={k: list(v) for k, v in ENUMS.items()},
        ranges={k: list(v) for k, v in RANGES.items()}, bounds=list(BOUNDS),
        limits=dict(max_duration=MAX_DURATION, max_map_duration=MAX_MAP_DURATION,
                    max_pair_seconds=MAX_PAIR_SECONDS, max_body=MAX_BODY),
        health_presets=[n for n in HEALTH_NAMES], disclaimer=DISCLAIMER,
        drive_bases=drive_bases_info())
    return _SCEN_CACHE["d"]


def drive_bases() -> list:
    """The drive-only bases this server can run (none without tools/site_assist.py)."""
    return list(DRIVE_BASES) if SA is not None and not PROXSIM_ERR else []


def drive_bases_info() -> list:
    """GET /api/scenarios drive_bases: what the LIVE DATA switch needs for a drive-only base."""
    out = []
    for key in drive_bases():
        title, group, _var = DRIVE_BASES[key]
        cd = CONSTRUCTION_DRIVE
        try:
            scen, _src, _ = _ORIG_RESOLVE(key, mode="anchored", crew=16, crowd_anchors=True,
                                          duration=cd["duration"])
        except Exception as exc:                     # listed disabled, as a broken base
            out.append(dict(key=key, title=title, group=group, error=str(exc)))
            continue
        ids = [w.id for w in scen.workers]
        a = SA.ASSIST
        out.append(dict(
            key=key, title=title, group=group, duration=cd["duration"],
            max_duration=cd["max_duration"], realtime_max=cd["realtime_max"],
            default_worker=cd["default_worker"], default_worker_index=ids.index(cd["default_worker"]),
            workers=[dict(id=w.id, role=w.role) for w in scen.workers],
            assist=dict(radius_m=a["radius_m"], n=a["n"], hurry_mps=a["hurry_mps"],
                        stop_m=a["stop_m"])))
    return out


def constants_payload() -> dict:
    if "c" in _SCEN_CACHE:
        return _SCEN_CACHE["c"]
    p = dict(proxsim_params())
    p["derived"] = E._safe_value(dict(
        T_R_SENSE_BY_TECH=getattr(P, "T_R_SENSE_BY_TECH", None),
        Z_NLOS_MARGIN_BY_TECH=getattr(P, "Z_NLOS_MARGIN_BY_TECH", None),
        SOURCE_TIMEOUT_BY_TECH=getattr(P, "SOURCE_TIMEOUT_BY_TECH", None),
        VEHICLE_CLASSES=getattr(P, "VEHICLE_CLASSES", None),
        APPEAR_FRAC=SC.APPEAR_FRAC, DEFAULT_TECH=getattr(P, "DEFAULT_TECH", "uwb_twr")))
    p["presets"] = {n: E._safe_value(dataclasses.asdict(preset_state(n)))
                    for n in ("healthy", "caution", "warning", "danger", "impaired")}
    p["ok"] = True
    _SCEN_CACHE["c"] = p
    return p


def proxsim_info() -> dict:
    if PROXSIM_ERR:
        return dict(ok=False, error=PROXSIM_ERR, path=str(SIM))
    return dict(ok=True, path=str(SIM), export_schema=getattr(E, "SCHEMA_VERSION", None),
                export_log=hasattr(E, "export_log"), sim_dt=float(P.SIM_DT),
                hub_recording=True, hub_bridge=True)


# ---------------------------------------------------------------- live SafeDor hub
def _fin(v: Any, nd: int = 3) -> Optional[float]:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return None
    return round(float(v), nd)


def armband_row(h: "HealthState") -> dict:
    """One armband's live HealthState for GET /api/hub/status. k_total and reasons come from
    proxsim's own health.envelope (never recomputed in JS). stale = older than STALE_MAX_S (or no
    trusted data): proxsim then uses its 'unknown' floor (the max with the carried risk), a
    cautious radius but not the worst case (the danger preset is larger)."""
    env = envelope(h)
    no_data = h.stale_s >= NO_DATA_STALE_S
    return dict(risk=h.risk, psi=_fin(h.psi, 2), core=_fin(h.core, 2), hr=_fin(h.hr, 1),
                state=h.state, fall=bool(h.fall), stale_s=None if no_data else _fin(h.stale_s, 2),
                stale=bool(no_data or h.stale_s > float(HP["STALE_MAX_S"])),
                k_total=_fin(env.k_total, 3), can_self_evade=bool(env.can_self_evade),
                reasons=[str(r) for r in (env.reasons or [])][:6],
                state_full=E._safe_value(dataclasses.asdict(h)))


class HubRecording:
    """Every device message of the live hub -> JSONL in the temp dir, size-capped: segments of
    HUB_REC_SEGMENT_S (or HUB_REC_SEGMENT_BYTES), the two newest kept (15-30 min at hub speed 1;
    a fast hub fills 16 MB sooner: ~6-12 min at --speed 60 with 3 devices). Each segment is one
    proxsim.hub_bridge.HubRecorder (fixed file names per server port, deleted on close; leftovers
    of a killed server are removed by purge_stale_recordings at the next start / connect).
    replay(dev, last_s) -> hub_bridge.replay_health() of the last `last_s` seconds on a run's time
    line (sim t = 0 is `last_s` seconds ago)."""

    def __init__(self, rec_dir: Path, tag: str):
        self.dir = Path(rec_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.paths = [self.dir / f"px3d-hub-{tag}-a.jsonl", self.dir / f"px3d-hub-{tag}-b.jsonl"]
        self.lock = threading.Lock()
        self.segs: list = []                     # [recorder, path, t0 (monotonic)] oldest first
        self._next = 0
        self._n = 0
        self.closed = False
        with self.lock:
            self._new_segment()

    def _new_segment(self) -> None:
        path = self.paths[self._next]
        self._next ^= 1
        if len(self.segs) >= 2:
            old = self.segs.pop(0)
            old[0].close()
        first: list = []

        def clock() -> float:                    # HubRecorder's own t0 = the first call
            v = time.monotonic()
            if not first:
                first.append(v)
            return v

        rec = HB.HubRecorder(str(path), flush_every=1, clock=clock)
        self.segs.append([rec, path, first[0]])

    def on_message(self, msg: dict, rx: Optional[float] = None, origin: str = "sse") -> None:
        with self.lock:
            if self.closed:
                return
            cur = self.segs[-1]
            self._n += 1
            big = self._n % 400 == 0 and _size(cur[1]) > HUB_REC_SEGMENT_BYTES
            if time.monotonic() - cur[2] > HUB_REC_SEGMENT_S or big:
                self._new_segment()
                cur = self.segs[-1]
            cur[0].on_message(msg, rx, origin)

    def info(self) -> dict:
        with self.lock:
            if not self.segs:
                return dict(bytes=0, covered_s=0.0, files=[])
            return dict(bytes=sum(_size(p) for _, p, _ in self.segs),
                        covered_s=round(time.monotonic() - self.segs[0][2], 1),
                        files=[p.name for _, p, _ in self.segs])

    def replay(self, dev: str, last_s: float) -> tuple:
        """-> (Jos3JsonlHealth from hub_bridge.replay_health, info dict). BadRequest when the
        recording has no telemetry of `dev` in the window."""
        with self.lock:
            segs = [(p, t0) for _, p, t0 in self.segs]
        if not segs:
            raise BadRequest("worker.health: the hub recording is empty")
        now = time.monotonic()
        base = segs[0][1]
        covered = now - base
        start = covered - float(last_s)
        clipped = start < 0
        start = max(start, 0.0)
        keep_from = start - HUB_REC_KEEP_S
        rows, n_dev = [], 0
        for path, t0 in segs:
            if t0 - base < keep_from and path != segs[-1][0] and segs[-1][1] - base <= keep_from:
                continue                          # the newer segment covers the whole window
            try:
                f = open(path, encoding="utf-8", errors="replace")
            except OSError:
                continue
            with f:
                for line in f:
                    d = parse_line(line)
                    if d is None or not isinstance(d.get("_bx"), (int, float)):
                        continue
                    bx = float(d["_bx"]) + (t0 - base)
                    if bx < keep_from:
                        continue
                    d["_bx"] = round(bx, 3)
                    rows.append(d)
                    if d.get("type") == "telemetry" and d.get("dev") == dev and bx >= start - 60.0:
                        n_dev += 1
        if n_dev == 0:
            raise BadRequest(f"worker.health: the hub recording has no telemetry from {dev!r} in the "
                             f"last {last_s:g} s")
        rows.sort(key=lambda d: d["_bx"])
        # a view file per call, outside self.lock (the feed thread's on_message never waits on it)
        fd, view = tempfile.mkstemp(prefix=VIEW_PREFIX, suffix=".jsonl", dir=str(self.dir))
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
                f.write(json.dumps({"type": "bridge", "ev": "sim_start", "realtime": 1.0,
                                    "_bx": round(start, 3)}) + "\n")
                for d in rows:
                    f.write(json.dumps(d, separators=(",", ":"), allow_nan=False,
                                       default=str) + "\n")
            h = HB.replay_health(view, realtime=1.0)
        finally:
            try:
                os.unlink(view)
            except OSError:
                pass
        return h, dict(covered_s=round(covered, 1), window_s=round(covered - start, 1),
                       clipped=clipped, rows=len(rows))

    def close(self, delete: bool = True) -> None:
        with self.lock:
            self.closed = True
            for rec, path, _ in self.segs:
                rec.close()
            paths = [p for _, p, _ in self.segs]
            self.segs = []
        if delete:
            for p in paths:
                try:
                    p.unlink()
                except OSError:
                    pass


def _size(p: Path) -> int:
    try:
        return p.stat().st_size
    except OSError:
        return 0


VIEW_PREFIX = "px3d-hub-view-"
VIEW_STALE_S = 600.0                                 # a replay view older than this is a leftover


def purge_stale_recordings(rec_dir: Path) -> list:
    """Delete recordings a killed server left in rec_dir (px3d-hub-*-a/b.jsonl, old replay views).
    A recording of a running server (this process or another) is open for writing, and Windows
    refuses to delete an open file, so only leftovers go. -> names deleted."""
    d = Path(rec_dir)
    if not d.is_dir():
        return []
    out = []
    now = time.time()
    for p in list(d.glob("px3d-hub-*-a.jsonl")) + list(d.glob("px3d-hub-*-b.jsonl")) + \
            list(d.glob(VIEW_PREFIX + "*.jsonl")):
        try:
            young = now - p.stat().st_mtime < VIEW_STALE_S
            if young and (p.name.startswith(VIEW_PREFIX) or os.name != "nt"):
                continue                             # POSIX deletes open files: age rule only
            p.unlink()
            out.append(p.name)
        except OSError:
            pass                                     # open (a live recording) or already gone
    return out


class HubSession:
    """One live connection to a SafeDor hub through proxsim.hub_bridge only: HubFeed (SSE, read
    only: GET /api/stream + GET /api/state) -> HubHealth (types.HealthSource) + HubRecording."""

    def __init__(self, url: str, rec_dir: Path, tag: str):
        self.url = url
        self.t_start = time.time()
        self.rec = HubRecording(rec_dir, tag)
        self.feed = HB.HubFeed(url, transport="sse")
        self.health = HB.HubHealth(self.feed)
        self.feed.add_listener(self.rec.on_message)
        # raw band values a drive needs (act, fall_st, fall events: HubHealth keeps none of them);
        # added before start() so the /api/state seed reaches it too; lives with the session
        self.band = BandFeed()
        self.feed.add_listener(self.band.on_message)
        self.feed.start()
        self._preview: dict = {}                     # (dev, last_s) -> (monotonic, source, label)
        self._preview_lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return bool(self.feed.connected)

    def band_fall(self, dev: str) -> Optional[bool]:
        """The band's own fall state (band_fallen) once it has sent fall_st in this connection,
        else None (an older band: HubHealth's ev 'fall' hold stays). The 2026-12-16 firmware sends
        ev 'fall' when the still check STARTS (DATA-CONTRACT.md line 120), so the event alone must
        not mark the worker fallen: its fall_st rows decide (check = not fallen)."""
        snap = self.band.snapshot(dev)
        if not snap or not snap.get("seen_st"):
            return None
        return band_fallen(snap, time.monotonic())

    def demo_note(self, dev: str) -> str:
        """'' or '; <demo_text>' when the band's newest row says demo mode is on."""
        snap = self.band.snapshot(dev)
        row = snap["rows"][-1] if snap and snap["rows"] else None
        return f"; {demo_text(row['demo'])}" if row is not None and row["demo"] else ""

    def health_now(self, dev: str):
        """HubHealth's latest HealthState of `dev`, with the band's fall rule (band_fall)."""
        h = self.health.get(0.0, dev)
        bf = self.band_fall(dev)
        return h if bf is None else dataclasses.replace(h, fall=bool(bf))

    def armbands(self) -> dict:
        """dev -> armband_row + band (band_info) + sim (the device's status 'sim' flag: False =
        real board, True = simulated device, None = no status message with a bool sim yet)."""
        out = {}
        for dev in self.health.devs:
            row = armband_row(self.health_now(dev))
            snap = self.band.snapshot(dev)
            row["band"] = band_info(snap["rows"][-1] if snap and snap["rows"] else None)
            row["sim"] = snap["sim"] if snap else None
            out[dev] = row
        return out

    def status(self) -> dict:
        st = self.feed.stats()
        return dict(ok=True, session=True, connected=bool(st["connected"]), url=self.url,
                    msgs=st["n_msgs"], reconnects=st["n_reconnects"], bad=st["n_bad"],
                    last_error=st["last_error"], since_s=round(time.time() - self.t_start, 1),
                    armbands=self.armbands(), recording=self.rec.info(),
                    stale_max_s=float(HP["STALE_MAX_S"]), disclaimer=DISCLAIMER)

    def require(self, dev: str) -> None:
        if not self.connected:
            err = self.feed.stats()["last_error"]
            raise HubUnavailable(f"the hub at {self.url} is not connected"
                                 + (f" ({err})" if err else ""))
        if dev not in self.health.devs:
            seen = ", ".join(self.health.devs) or "none yet"
            raise BadRequest(f"worker.health.dev: no armband telemetry from {dev!r} (armbands seen: "
                             f"{seen})")

    def health_source(self, h: dict, preview: bool = False) -> tuple:
        """hub_snapshot / hub_recording settings -> (HealthSource keyed by dev, label).
        preview (/api/facts, polled ~1/s while the panel shows the hub): a recording replay is
        reused for HUB_PREVIEW_CACHE_S, so the preview never re-reads megabytes every second."""
        dev = h["dev"]
        self.require(dev)
        if h["source"] == "hub_snapshot":
            st = self.health_now(dev)
            row = armband_row(st)
            when = time.strftime("%H:%M:%S")
            stale = "no data" if row["stale_s"] is None else f"{row['stale_s']:g} s"
            label = (f"hub snapshot of {dev} at {when}, frozen for the whole run: risk {st.risk}, "
                     f"PSI {'-' if row['psi'] is None else row['psi']}, core "
                     f"{'-' if row['core'] is None else row['core']} C, stale {stale}"
                     + (" (STALE: unknown-health floor)" if row["stale"] else "")
                     + self.demo_note(dev))
            return StaticHealth(st), label
        key = (dev, float(h["last_s"]))
        if preview:
            with self._preview_lock:
                hit = self._preview.get(key)
            if hit and time.monotonic() - hit[0] < HUB_PREVIEW_CACHE_S:
                return hit[1], hit[2]
        src, info = self.rec.replay(dev, h["last_s"])
        label = (f"hub recording of {dev}: the last {info['window_s']:g} s replayed on the run's "
                 f"time line (t = 0 was {info['window_s']:g} s ago)"
                 + ("; the recording is shorter than asked" if info["clipped"] else ""))
        if preview:
            with self._preview_lock:
                self._preview = {key: (time.monotonic(), src, label)}
        return src, label

    def close(self) -> None:
        self.feed.stop()
        self.rec.close(delete=True)


# ---------------------------------------------------------------- drive with band (live)
def _band_num(v: Any, lo: float, hi: float) -> Optional[float]:
    """A finite number in [lo, hi] (bool excluded), else None (= missing)."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    try:
        f = float(v)
    except (OverflowError, ValueError):
        return None
    return f if math.isfinite(f) and lo <= f <= hi else None


def _band_name(v: Any) -> Optional[str]:
    """A short lower-case identifier (task, check flag, demo sim / scn name), else None."""
    return v if isinstance(v, str) and BAND_NAME_RE.fullmatch(v) else None


def _band_names(v: Any) -> Optional[list]:
    """A JSON list of identifiers -> the valid ones (order kept, duplicates dropped, at most
    BAND_LIST_MAX); not a list -> None (= missing)."""
    if not isinstance(v, list):
        return None
    out: list = []
    for x in v:
        n = _band_name(x)
        if n is not None and n not in out:
            out.append(n)
            if len(out) >= BAND_LIST_MAX:
                break
    return out


def _band_demo(v: Any) -> Optional[dict]:
    """telemetry "demo" (DATA-CONTRACT.md line 87: null when off, else {left_s, sim, scn}) ->
    {left_s: int | None, sim: [names], scn: [names]} or None (off, or not an object)."""
    if not isinstance(v, dict):
        return None
    left = _band_num(v.get("left_s"), 0.0, 1e6)
    return dict(left_s=int(left) if left is not None else None,
                sim=_band_names(v.get("sim")) or [], scn=_band_names(v.get("scn")) or [])


def _band_row(msg: dict, rx: float) -> dict:
    """One telemetry message -> the sanitized row a drive uses. Every key is read with .get, so a
    missing or unknown key (io, scn, acc, sensors, a future key, ...) changes nothing. Invalid
    values count as missing: act not a finite number in [0, 8] g, act_lvl outside
    rest|light|moderate|heavy, fall_st outside none|check|countdown|help, demo not an object, task
    not a short identifier, check not a list. demo / task / check are display only: speed comes
    from act / act_lvl, the fall from fall_st and the fall events."""
    ts = None
    for k in ("_t", "ts"):                           # hub_bridge's rule: the hub's _t, else ts
        ts = _band_num(msg.get(k), -1e18, 1e18)
        if ts is not None:
            break
    lvl = msg.get("act_lvl")
    st = msg.get("state")
    fst = msg.get("fall_st")
    left = _band_num(msg.get("fall_left_s"), 0.0, 1e6)
    return dict(ts=ts, rx=float(rx), act=_band_num(msg.get("act"), 0.0, DRIVE_ACT_VALID_MAX),
                act_lvl=lvl if isinstance(lvl, str) and lvl in DRIVE_LVL_SPEED else None,
                state=st[:24] if isinstance(st, str) and st else None,
                fall_st=fst if isinstance(fst, str) and fst in FALL_STATES else None,
                fall_left_s=int(left) if left is not None else None,
                demo=_band_demo(msg.get("demo")), task=_band_name(msg.get("task")),
                check=_band_names(msg.get("check")))


def demo_text(demo: Optional[dict]) -> str:
    """Label of a band in demo mode (never mistake its values for measurements), e.g. 'band
    DEMO mode: fever, heatstroke (sim hr, skin, core from the band's virtual worker, not
    measured), 742 s left'. '' when demo is off."""
    if not demo:
        return ""
    scn = ", ".join(demo.get("scn") or []) or "no scenario"
    sim = ", ".join(demo.get("sim") or []) or "no field"
    left = demo.get("left_s")
    return (f"band DEMO mode: {scn} (sim {sim} from the band's virtual worker, not measured)"
            + (f", {left} s left" if left is not None else ""))


def band_info(row: Optional[dict]) -> dict:
    """The display-only band values of the newest row (drive card, hub status table): demo, task,
    check, fall_st, fall_left_s. All None without a row."""
    if row is None:
        return dict(demo=None, task=None, check=None, fall_st=None, fall_left_s=None)
    demo = row.get("demo")
    return dict(demo=dict(demo, sim=list(demo["sim"]), scn=list(demo["scn"])) if demo else None,
                task=row.get("task"),
                check=list(row["check"]) if row.get("check") is not None else None,
                fall_st=row.get("fall_st"), fall_left_s=row.get("fall_left_s"))


class BandFeed:
    """HubFeed listener: the raw armband values a drive needs, per device (HubHealth keeps none of
    act / fall_st / fall_cancel / help). Per dev: the 2 newest accepted telemetry rows (see
    _band_row), seen_st (a valid fall_st was ever seen), the newest fall-related event
    (fall / fall_cancel / help / help_clear, with its receive time) and the receive time of the
    newest 'removed' event ('worn' clears it), and sim: the bool 'sim' of the device's newest
    status message (DATA-CONTRACT.md 'Status'; None until one is seen). on_message never raises;
    it never blocks on anything but its own short lock. Thread safe."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.devs: dict = {}
        self.n_msgs = 0
        self.n_bad = 0

    def on_message(self, msg: Any, rx: Optional[float] = None, origin: str = "sse") -> None:
        try:
            self._ingest(msg, rx)
        except Exception:                            # a listener must never raise
            with self.lock:
                self.n_bad += 1

    def _dev(self, dev: str) -> Optional[dict]:
        d = self.devs.get(dev)
        if d is None:
            if len(self.devs) >= BAND_MAX_DEVS:
                return None
            d = self.devs[dev] = dict(rows=[], seen_st=False, fall_ev=None, removed_rx=None,
                                      n_rows=0, n_demo=0, sim=None)
        return d

    def _ingest(self, msg: Any, rx: Optional[float]) -> None:
        if not isinstance(msg, dict):
            with self.lock:
                self.n_bad += 1
            return
        typ, dev = msg.get("type"), msg.get("dev")
        if typ == "status":
            # only the device's own sim flag (real board or simulated device); a status without
            # a bool sim creates no entry, never counts as bad, never touches the telemetry rows
            sim = msg.get("sim")
            if isinstance(dev, str) and dev and dev != "hub" and msg.get("role") != "robot" \
                    and isinstance(sim, bool):
                with self.lock:
                    self.n_msgs += 1
                    d = self._dev(dev)
                    if d is not None:
                        d["sim"] = sim
            return
        if not isinstance(dev, str) or not dev or dev == "hub" or typ not in ("telemetry", "event"):
            return
        rxf = _band_num(rx, -1e18, 1e18)
        rxf = self.clock() if rxf is None else rxf
        if typ == "telemetry":
            if msg.get("role") == "robot":
                return
            row = _band_row(msg, rxf)
            with self.lock:
                self.n_msgs += 1
                d = self._dev(dev)
                if d is None:
                    return
                rows = d["rows"]
                last = rows[-1] if rows else None
                if last is not None and row["ts"] is not None and last["ts"] is not None \
                        and row["ts"] <= last["ts"]:
                    if last["ts"] - row["ts"] > 60000.0:
                        rows.clear()                 # the device clock was reset: start again
                    else:
                        return                       # a duplicate (seed + stream) or a late row
                rows.append(row)
                del rows[:-2]
                d["n_rows"] += 1
                if row["demo"] is not None:
                    d["n_demo"] += 1
                if row["fall_st"] is not None:
                    d["seen_st"] = True
            return
        ev = msg.get("ev")
        if ev not in FALL_EVENTS and ev not in ("removed", "worn"):
            return
        with self.lock:
            self.n_msgs += 1
            d = self._dev(dev)
            if d is None:
                return
            if ev in FALL_EVENTS:
                d["fall_ev"] = (ev, rxf)
            elif ev == "removed":
                d["removed_rx"] = rxf
            else:
                d["removed_rx"] = None

    def snapshot(self, dev: str) -> Optional[dict]:
        with self.lock:
            d = self.devs.get(dev)
            if d is None:
                return None
            return dict(rows=[dict(r) for r in d["rows"]], seen_st=d["seen_st"],
                        fall_ev=d["fall_ev"], removed_rx=d["removed_rx"], n_rows=d["n_rows"],
                        n_demo=d["n_demo"], sim=d["sim"])


def act_to_speed(e: float) -> float:
    """Walking speed (m/s) for an activity estimate e (g, 10 s mean ENMO) while moving: linear
    through DRIVE_ACT_CURVE, flat outside (0.8 m/s below its first point, 1.9 above its last)."""
    pts = DRIVE_ACT_CURVE
    if e <= pts[0][0]:
        return pts[0][1]
    for (a, va), (b, vb) in zip(pts, pts[1:]):
        if e <= b:
            return va + (vb - va) * (e - a) / (b - a)
    return pts[-1][1]


def band_speed(snap: Optional[dict], now: float, moving: bool) -> tuple:
    """The band's speed target -> (target m/s, moving, source, act_est).

    source: no_band (no telemetry row, or the newest has neither act nor act_lvl), stale (newest
    row older than DRIVE_STALE_S), removed (state 'removed' or a newer ev 'removed'), band (from
    act) or band_lvl (from act_lvl, only when act is missing). From act: e = act, or when the 2
    newest rows are 1-3.5 s apart and differ by >= 0.01 g, e = act + 4 (act - act_prev) (recovers
    the newest 2 s of a 10 s mean); clamp [0, 0.5]; hysteresis: start at e >= 0.025, keep moving
    until e < 0.015; speed act_to_speed(e) while moving, else 0."""
    rows = (snap or {}).get("rows") or []
    if not rows:
        return 0.0, False, "no_band", None
    row = rows[-1]
    if row["act"] is None and row["act_lvl"] is None:
        return 0.0, False, "no_band", None
    if now - row["rx"] > DRIVE_STALE_S:
        return 0.0, False, "stale", None
    rrx = snap.get("removed_rx")
    if row["state"] == "removed" or (rrx is not None and rrx > row["rx"]):
        return 0.0, False, "removed", None
    if row["act"] is None:
        v = DRIVE_LVL_SPEED[row["act_lvl"]]
        return v, v > 0.0, "band_lvl", None
    e = row["act"]
    if len(rows) >= 2 and rows[-2]["act"] is not None:
        prev = rows[-2]
        if prev["ts"] is not None and row["ts"] is not None:
            gap = (row["ts"] - prev["ts"]) / 1000.0
        else:
            gap = row["rx"] - prev["rx"]
        delta = row["act"] - prev["act"]
        if DRIVE_TREND_GAP_S[0] <= gap <= DRIVE_TREND_GAP_S[1] and abs(delta) >= DRIVE_TREND_MIN_DELTA:
            e = row["act"] + DRIVE_TREND_GAIN * delta
    e = min(max(e, 0.0), DRIVE_ACT_MAX)
    moving = e >= DRIVE_ACT_STOP if moving else e >= DRIVE_ACT_START
    return (act_to_speed(e) if moving else 0.0), moving, "band", e


def band_fallen(snap: Optional[dict], now: float) -> bool:
    """The band's fall rule. st = fall_st of the newest row; ev = the newest fall-related event.
    If ev exists and (st is None or ev is newer than the newest row): help -> fallen;
    fall_cancel / help_clear -> not fallen; fall -> (seen_st ? st in {countdown, help} :
    received less than DRIVE_FALL_HOLD_S ago). Else fallen = st in {countdown, help}.
    The 2026-12-16 firmware sends ev 'fall' when the still check starts and fall_st on every row
    (DATA-CONTRACT.md lines 88 and 120), so with it: check = not fallen (the worker may still
    move), countdown / help = fallen, a cancel / clear stands up before the next row."""
    if not snap:
        return False
    rows = snap.get("rows") or []
    row = rows[-1] if rows else None
    st = row["fall_st"] if row is not None else None
    ev = snap.get("fall_ev")
    if ev is not None and (st is None or row is None or ev[1] > row["rx"]):
        name, erx = ev
        if name == "help":
            return True
        if name in ("fall_cancel", "help_clear"):
            return False
        if snap.get("seen_st"):
            return st in FALLEN_STATES
        return now - erx < DRIVE_FALL_HOLD_S
    return st in FALLEN_STATES


def _names_worker(dec, wid: str) -> bool:
    """The decision lists wid among the workers it acts on: safety.py writes one reason per
    worker whose own command is SLOW / STOP, each starting "<id>: " (or "(at SLOW speed) <id>: ")."""
    a, b = f"{wid}: ", f"(at SLOW speed) {wid}: "
    return any(isinstance(r, str) and (r.startswith(a) or r.startswith(b))
               for r in (getattr(dec, "reasons", None) or []))


def band_decisions(decs: dict, wid: str, named: bool = False) -> dict:
    """The decisions that buzz the driven worker's band (HubWarner.update): those whose worst
    worker is wid. named (construction drive, crew around): also a SLOW / STOP whose worst worker
    is another worker but that lists wid among the workers it acts on, passed on with worst_worker
    = wid. Without it the band's level flaps whenever a helper and the driven worker share a
    machine's zone (the worst-worker tie-break flips between them every few ticks)."""
    out = {vid: d for vid, d in decs.items() if d.worst_worker == wid}
    if named:
        for vid, d in decs.items():
            if vid not in out and d.cmd != "GO" and _names_worker(d, wid):
                out[vid] = dataclasses.replace(d, worst_worker=wid)
    return out


class DriveControl:
    """The browser's control of a drive (HTTP handler thread -> sim thread). set() takes a
    validated ctrl (_validate_ctrl): every post is the full state (dir, speed, fall_test) and
    stamps the receive time for the dead-man; an absent mode keeps the current one."""

    def __init__(self, mode: str, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.mode = mode
        self.dir: Optional[tuple] = None
        self.speed: Optional[float] = None
        self.fall_test = False
        self.rx: Optional[float] = None

    def set(self, ctrl: dict) -> None:
        with self.lock:
            if ctrl.get("mode") is not None:
                self.mode = ctrl["mode"]
            self.dir = ctrl.get("dir")
            self.speed = ctrl.get("speed")
            self.fall_test = bool(ctrl.get("fall_test", False))
            self.rx = self.clock()

    def snapshot(self, now: Optional[float] = None) -> dict:
        now = self.clock() if now is None else now
        with self.lock:
            return dict(mode=self.mode, dir=self.dir, speed=self.speed, fall_test=self.fall_test,
                        age=None if self.rx is None else max(0.0, now - self.rx))


def drive_polyline(path) -> Optional[list]:
    """(x, y) points of a worker path [(t, x, y)], consecutive points closer than 1e-6 m dropped;
    None when fewer than 2 points remain (a standing worker)."""
    pts: list = []
    for p in path:
        q = (float(p[1]), float(p[2]))
        if not pts or math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) > 1e-6:
            pts.append(q)
    return pts if len(pts) >= 2 else None


def prepare_drive_worker(scen, wi: int, mode: str, warnings: list) -> Optional[list]:
    """Turn worker wi of a built Scenario into a driven worker. -> its walk polyline (start ->
    crossing point -> beyond) or None. The scripted sprint / fall are cleared (the human drives),
    the shed occlusion is removed (else safety ignores the worker until the planned t_appear), and
    spec.path becomes the drive's single waypoint."""
    w = scen.workers[wi]
    pts = drive_polyline(w.path)
    if mode == "path" and pts is None:
        raise BadRequest(f"worker {wi} has no walk path; use mode keys")
    w.sprint = None
    w.sprint_trigger = None
    w.fall_at = None
    for k in ("fall_at", "fall_event_t", "sprint_trigger"):
        scen.meta.pop(k, None)
    if scen.meta.get("t_appear") is not None:
        _strip_occlusion(scen, w.id)
        warnings.append("drive: shed occlusion off for the driven worker")
    x0, y0 = float(w.path[0][1]), float(w.path[0][2])
    if pts is not None:
        # initial facing: a 2-point path 1 mm long over 1e6 s, so world._Worker._initial_facing
        # faces along the walk (the first tick moves the body by ~5e-11 m). The first on_tick
        # replaces it with ONE point; _path_pos returns path[0] for a 1-point path, so the
        # _Worker's cached `times` (taken from this path at init) are never used again.
        d = math.hypot(pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
        ux, uy = (pts[1][0] - pts[0][0]) / d, (pts[1][1] - pts[0][1]) / d
        w.path = [(0.0, x0, y0), (1e6, x0 + 1e-3 * ux, y0 + 1e-3 * uy)]
    else:
        w.path = [(0.0, x0, y0)]
    return pts


class DriveStepper:
    """The proxsim adapter of a drive (sim thread; no proxsim edit). sim.run shares the run's
    WorkerSpec objects with its World, and world._Worker.step re-reads spec.path / spec.fall_at on
    every step, so tick() (called from on_tick of tick t, after the decisions) sets the waypoint
    for the step t -> t+dt: spec.path = [(0, x, y)] (always ONE point: the _Worker caches the path
    times at init). A fall sets spec.fall_at = t + dt/2 (never an exact float equality) and resets
    the _Worker's private fall_started / fall_dir (export3d.build_run reads the same attributes),
    so every fall slides forward from where the worker stands. A clear (after the 0.8 s fall
    animation) moves the drive to the lying position, so the worker stands up there (no snap) and
    the next fall starts from the right place."""

    def __init__(self, spec, pts: Optional[list], mode: str, band_fn, ctl: DriveControl,
                 dt: float, fall_duration: float, bounds=BOUNDS):
        self.spec, self.pts, self.mode = spec, pts, mode
        self.band_fn, self.ctl = band_fn, ctl
        self.dt, self.fall_duration, self.bounds = float(dt), float(fall_duration), bounds
        self.path_len = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                            for a, b in zip(pts, pts[1:])) if pts else 0.0
        self.x, self.y = float(spec.path[0][1]), float(spec.path[0][2])
        self.v = 0.0
        self.s = project_on_path((self.x, self.y), pts) if pts else 0.0
        self.off = (0.0, 0.0)
        if pts:
            px, py, _ = pose_on_path(self.s, pts)
            self.off = (self.x - px, self.y - py)
        self.moving = False
        self.fallen = False
        self.fall_t: Optional[float] = None
        self.last_u: Optional[tuple] = None
        self.falls: list = []
        self.track: list = [(0.0, self.x, self.y)]
        self.lock = threading.Lock()
        self.readout = dict(mode=mode, x=_fin(self.x, 3), y=_fin(self.y, 3), facing=None,
                            speed=0.0, target=0.0, source="deadman" if mode == "keys" else "no_band",
                            act_est=None, band_fallen=False, fallen=False, fall_test=False,
                            dir=None, path_s=_fin(self.s, 3) if pts else None,
                            path_len=_fin(self.path_len, 3) if pts else None, t=0.0)

    def _target(self, c: dict, snap: Optional[dict], now: float) -> tuple:
        """-> (target m/s, source, act_est), contract precedence: fallen, deadman, no_dir,
        end_of_path, manual, then the band (no_band, stale, removed, band, band_lvl)."""
        bt, self.moving, bsrc, act_est = band_speed(snap, now, self.moving)
        keys = self.mode == "keys"
        if self.fallen:
            return 0.0, "fallen", act_est
        if keys and (c["age"] is None or c["age"] > DRIVE_CTRL_TIMEOUT_S):
            return 0.0, "deadman", act_est
        if keys and c["dir"] is None:
            return 0.0, "no_dir", act_est
        if not keys and self.s >= self.path_len - 1e-9:
            return 0.0, "end_of_path", act_est
        tgt, src = (float(c["speed"]), "manual") if c["speed"] is not None else (bt, bsrc)
        if keys:
            tgt *= math.hypot(c["dir"][0], c["dir"][1])
        return tgt, src, act_est

    def tick(self, t: float, wk, now: float) -> None:
        """One sim tick (on_tick of tick t). wk = the run World's _Worker of the driven worker."""
        sp, dt = self.spec, self.dt
        snap = self.band_fn(now)
        c = self.ctl.snapshot(now)
        band_f = band_fallen(snap, now)
        want = bool(c["fall_test"]) or band_f
        if want and not self.fallen:                  # fall: forward, from where it stands
            fa = float(t) + 0.5 * dt
            sp.fall_at = fa
            wk.fall_started = False
            wk.fall_dir = (math.cos(wk.facing), math.sin(wk.facing))
            self.fallen, self.fall_t, self.v = True, fa, 0.0
            ep = dict(t=fa, duration=self.fall_duration, dir=float(wk.facing),
                      dist=float(wk.fall_dist), tag_down=bool(wk.fall_tag_down), t_clear=None,
                      source="band" if band_f else "test")
            with self.lock:
                self.falls.append(ep)
        elif not want and self.fallen and t >= self.fall_t + self.fall_duration - 1e-9:
            self.x, self.y = float(wk.x), float(wk.y)  # stand up where it lies
            sp.path = [(0.0, self.x, self.y)]
            sp.fall_at = None
            wk.fall_started = False
            self.fallen = False
            with self.lock:
                self.falls[-1]["t_clear"] = float(t) + 0.5 * dt
            if self.pts:
                px, py, _ = pose_on_path(self.s, self.pts)
                self.off = (self.x - px, self.y - py)
        m = c.get("mode")
        if m in DRIVE_MODES and m != self.mode:
            if m == "path" and self.pts:
                self.s = project_on_path((self.x, self.y), self.pts)
                px, py, _ = pose_on_path(self.s, self.pts)
                self.off = (self.x - px, self.y - py)
                self.mode = "path"
            elif m == "keys":
                self.mode = "keys"
        target, source, act_est = self._target(c, snap, now)
        if self.fallen:
            self.v = 0.0
        else:
            self.v += max(-DRIVE_ACC_DOWN * dt, min(DRIVE_ACC_UP * dt, target - self.v))
            self.v = max(0.0, self.v)
        if not self.fallen and self.v > 1e-6:
            ds = self.v * dt
            if self.mode == "keys":
                if c["dir"] is not None:
                    n = math.hypot(c["dir"][0], c["dir"][1])
                    self.last_u = (c["dir"][0] / n, c["dir"][1] / n)
                if self.last_u is not None:             # decelerate along the last direction
                    self.x += ds * self.last_u[0]
                    self.y += ds * self.last_u[1]
            else:
                self.s = min(self.s + ds, self.path_len)
                ox, oy = self.off
                on = math.hypot(ox, oy)
                if on > 0.0:                            # fade the offset over ~1 m walked, never
                    shrink = min(on * ds / DRIVE_PATH_BLEND_M, ds)   # faster than the walk
                    f = max(0.0, 1.0 - shrink / on)
                    self.off = (ox * f, oy * f)
                px, py, _ = pose_on_path(self.s, self.pts)
                self.x, self.y = px + self.off[0], py + self.off[1]
            b = self.bounds
            self.x = min(max(self.x, b[0]), b[2])
            self.y = min(max(self.y, b[1]), b[3])
        if not self.fallen:
            sp.path = [(0.0, self.x, self.y)]           # the waypoint for the step t -> t+dt
        self.track.append((float(t) + dt, self.x, self.y))
        d = c["dir"]
        ro = dict(mode=self.mode, x=_fin(self.x, 3), y=_fin(self.y, 3), facing=_fin(wk.facing, 4),
                  speed=_fin(self.v, 3), target=_fin(target, 3), source=source,
                  act_est=_fin(act_est, 4), band_fallen=bool(band_f), fallen=self.fallen,
                  fall_test=bool(c["fall_test"]),
                  dir=[_fin(d[0], 3), _fin(d[1], 3)] if d is not None else None,
                  path_s=_fin(self.s, 3) if self.pts else None,
                  path_len=_fin(self.path_len, 3) if self.pts else None, t=_fin(t, 2))
        with self.lock:
            self.readout = ro

    def read(self) -> dict:
        with self.lock:
            return dict(self.readout)

    def falls_out(self, worker: Optional[int] = None) -> list:
        """The fall episodes, rounded like export3d.build_run's meta fall (+ t_clear, source)."""
        with self.lock:
            eps = [dict(e) for e in self.falls]
        out = []
        for e in eps:
            d = dict(t=E._r(e["t"], 3), duration=E._r(e["duration"], 3), dir=E._r(e["dir"], 4),
                     dist=E._r(e["dist"], 3), tag_down=bool(e["tag_down"]),
                     t_clear=E._r(e["t_clear"], 3) if e["t_clear"] is not None else None)
            if worker is not None:
                d = dict(worker=worker, **d, source=e["source"])
            out.append(d)
        return out

    def export_path(self) -> list:
        """The walked track [(t, x, y)] decimated to DRIVE_TRACK_DT (spec positions: the frames
        carry the true positions, fall slide included): first point at t = 0, t strictly
        increasing, the last point kept."""
        tr = list(self.track)
        out = [tr[0]]
        for p in tr[1:]:
            if p[0] >= out[-1][0] + DRIVE_TRACK_DT - 1e-9:
                out.append(p)
        if len(tr) > 1 and tr[-1][0] > out[-1][0] + 1e-9:
            out.append(tr[-1])
        return out


def _drive_default_duration(base: str) -> float:
    """DRIVE_DEFAULT_DURATION, cut to what the base's cost budget allows (map runs: 60 s; three
    machines x four workers: 50 s). A drive-only base has its own default (construction: 120 s)."""
    if base in DRIVE_BASES:
        return float(CONSTRUCTION_DRIVE["duration"])
    dur = DRIVE_DEFAULT_DURATION
    b = next((x for x in scenario_defaults()["bases"] if x["key"] == base), None)
    if b is not None and "error" not in b:
        if b.get("map_mode"):
            dur = min(dur, MAX_MAP_DURATION)
        pairs = max(1, len(b.get("machines") or [])) * max(1, len(b.get("workers") or []))
        dur = min(dur, MAX_PAIR_SECONDS / pairs)
    return float(dur)


class LiveRun:
    """POST /api/hub/live_run: the edited Scenario runs in real time (sim.run realtime=r,
    stop_event) with the target worker's health = the armband's LIVE HubHealth, under
    export3d.Capture so it can be exported like /api/run when it ends. With warn, a
    proxsim.hub_bridge.HubWarner turns the target worker's SLOW / STOP into armband vibrations
    (POST /api/cmd {dev, cmd: "vibrate", pattern}: nothing else is sent). Equivalent to
    hub_bridge.run_live, but it reuses the server's HubFeed / HubHealth (one hub connection) and
    runs a Scenario object. Holds the server's run lock until it ends.

    Live frames: every tick also becomes a DATA-SCHEMA frame row {t, w, v, links} built in on_tick
    from the capture's truth of that tick, the decisions and the health (the same numbers and
    rounding as export3d.build_run), plus append-only events / reasons / health tables, so
    POST /api/hub/live_frames can stream the run to the browser while it goes (est / reach /
    rings / sweep / map / rr are only in the final export). The header meta comes from a 2-tick
    skeleton run under its own Capture (in __init__, run lock held, never nested).

    drive = {mode: keys|path} (Drive with band): the target worker is driven. Speed from the band
    (HubSession.band, a BandFeed), direction from the browser (DriveControl), moved by
    DriveStepper; its armband fall flag is the drive's own (_DriveHealth). The export at the end
    has no no-safety baseline and replays the walked track."""

    def __init__(self, server, session: HubSession, s: dict, dev: str, warn: bool,
                 realtime: float, drive: Optional[dict] = None):
        self.server, self.session, self.s, self.dev = server, session, s, dev
        self.warn, self.realtime = bool(warn), float(realtime)
        self.drive_cfg = dict(drive) if drive else None
        site = s["base"] in DRIVE_BASES
        if site and self.drive_cfg is None:
            raise BadRequest(f"base: {s['base']} is drive only (send drive)")
        if site and self.realtime > CONSTRUCTION_DRIVE["realtime_max"] + 1e-9:
            raise BadRequest(f"realtime: the construction drive is limited to "
                             f"{CONSTRUCTION_DRIVE['realtime_max']:g}")
        self.scen, base_health, self.run_kw, self.warnings, self.info = build_scenario(s, None)
        session.require(dev)
        dur = float(self.scen.duration)
        if self.drive_cfg is None:
            if dur > MAX_LIVE_DURATION:
                raise BadRequest(f"duration: a live run is limited to {MAX_LIVE_DURATION:g} s")
            if dur / self.realtime > MAX_LIVE_WALL_S:
                raise BadRequest(f"duration / realtime: a live run is limited to "
                                 f"{MAX_LIVE_WALL_S:g} s of wall time")
        elif dur / self.realtime > MAX_DRIVE_WALL_S:
            raise BadRequest(f"duration / realtime: a drive run is limited to {MAX_DRIVE_WALL_S:g} "
                             "s of wall time")
        wi = self.info["worker_index"]
        w = self.scen.workers[wi]
        self.wid = w.id
        self.base_health = base_health
        label = f"sandbox: LIVE hub health of {dev} ({session.url}), realtime {self.realtime:g}"
        self.ctl: Optional[DriveControl] = None
        self.stepper: Optional[DriveStepper] = None
        self.drive_pts: Optional[list] = None
        self._band_n0 = 0
        snap0 = session.band.snapshot(dev)
        self._band_demo0 = snap0["n_demo"] if snap0 else 0
        if self.drive_cfg is None:
            fe = self.scen.meta.get("fall_event_t") if "fall" in s.get("worker", {}) else None
            self.health = _DevHealth(base_health, w.id, session.health, dev, fall_event_t=fe,
                                     band_fall=lambda: session.band_fall(dev))
            label += f" + armband fall event at t={fe:g} s" if fe else ""
        else:
            mode = self.drive_cfg["mode"]
            self.drive_pts = prepare_drive_worker(self.scen, wi, mode, self.warnings)
            if abs(self.realtime - 1.0) > 1e-9:
                self.warnings.append(f"drive: realtime {self.realtime:g} - the band runs on wall "
                                     "time; use 1 for a real walk")
            self.ctl = DriveControl(mode)
            self.health = _DriveHealth(base_health, w.id, session.health, dev,
                                       lambda: self.stepper is not None and self.stepper.fallen)
            label += "; driven live: position from the browser (simulated), speed from the band"
            self._band_n0 = snap0["n_rows"] if snap0 else 0
        dnote = session.demo_note(dev)
        label += dnote + (" at the start" if dnote else "")
        self.info["health_label"] = label
        self.stop_ev = threading.Event()
        self.lock = threading.Lock()
        self.t = 0.0
        self.cmds: dict = {}
        self.worst: dict = {}
        self.first_slow = self.first_stop = None
        self.health_row: Optional[dict] = None
        self._next_hrow = 0.0
        self.warner = None
        self.done = False
        self.error: Optional[str] = None
        self.result: Optional[dict] = None
        self.t_started = time.time()
        self.wall_s: Optional[float] = None
        self.run_id = uuid.uuid4().hex[:12]
        self.cap = None                              # the run's Capture (set in _run)
        # live frame buffers: the sim thread appends under self.lock; rows never change afterwards
        self.wids = [x.id for x in self.scen.workers]
        self.vids = [x.id for x in self.scen.vehicles]
        self._widx = {x: j for j, x in enumerate(self.wids)}
        self._wheight = {x.id: x.height for x in self.scen.workers}
        self.frames: list = []
        self.events: list = []
        self.health_log: list = []
        self._prev_cmd: dict = {}
        self._prev_hrow: dict = {}
        self._meas_i = 0
        self._env_cache: dict = {}
        # mirror of sim.run's GO heartbeat per vehicle (same inputs, so the same applied command:
        # the actuator reason text and failsafe bit 2 match the final export)
        self._hb = {vid: SIMMOD.GoHeartbeat(P.GO_TIMEOUT) for vid in self.vids}
        # the construction drive's help walk (ASSIST): the grid + scipy graph are built here
        # (about 0.2 s once per process, run lock held), so the first fall costs about 10 ms
        self.assist = SA.AssistStepper(self.scen, self.wid, self.scen.dt, grid=SA.site_grid()) \
            if site and self.drive_cfg is not None else None
        self._build_header()
        if self.drive_cfg is not None:
            band = session.band
            self.stepper = DriveStepper(w, self.drive_pts, self.drive_cfg["mode"],
                                        lambda now: band.snapshot(dev), self.ctl, self.scen.dt,
                                        self._fall_duration)
        self.thread = threading.Thread(target=self._run, name="px3d-live-run", daemon=True)

    def _build_header(self) -> None:
        """The header meta of the live frames: a 2-tick skeleton run of the same Scenario, seed and
        health under its own Capture -> export3d.export_log meta (the World draws the same random
        fall direction / distance as the real run, same seed). Planned duration, live: true,
        n_frames: null; for a drive the driven worker's nominal walk path, no scripted fall."""
        scen = self.scen
        dt = float(scen.dt)
        rec0 = E._RecHealth(self.health)
        with E.Capture() as cap0:
            cap0.health = rec0
            log0 = SIMMOD.run(scen, seed=self.s.get("seed", 0), health=rec0, duration=2 * dt,
                              **self.run_kw)
        cap0.health = rec0
        base_key = tuple(log0.reason_table[0])        # "baseline: no safety layer, ..."
        self.reasons: list = [list(base_key)]
        self._reason_map: dict = {base_key: 0}
        self._fall_duration = float(cap0.world.P["fall_duration"]) if cap0.world else 0.8
        title = ("Drive with band: " if self.drive_cfg else "Live hub run: ") + \
            _base_title(self.s["base"])
        self.title = title
        d0 = E.export_log(log0, cap0, key="sandbox", title=title, group="sandbox", baseline=None)
        m = d0["meta"]
        m.update(key="sandbox", title=title, group="sandbox", live=True, n_frames=None,
                 duration=E._r(scen.duration, 3), t0=E._r(dt, 3), frame_dt=E._r(dt, 3))
        wi, vi = self.info["worker_index"], self.info["vehicle_index"]
        m["workers"][wi]["health_source"] = self.info["health_label"]
        if self.drive_cfg is not None:
            sp = scen.workers[wi]
            x0, y0 = float(sp.path[0][1]), float(sp.path[0][2])
            poly = self.drive_pts or [(x0, y0)]
            nominal, cum = [(0.0, poly[0][0], poly[0][1])], 0.0
            for a, b in zip(poly, poly[1:]):             # t = distance / WALK_SPEED (nominal)
                cum += math.hypot(b[0] - a[0], b[1] - a[1])
                nominal.append((cum / float(P.WALK_SPEED), b[0], b[1]))
            mw = m["workers"][wi]
            mw["path"] = [[E._r(t, 3), E._r(x, 3), E._r(y, 3)] for t, x, y in nominal]
            mw["fall"] = None
            mw["sprint"] = None
            mw["falls"] = []
            bb = m.get("bbox") or [x0, y0, x0, y0]
            xs = [bb[0], bb[2], x0 - 15.0, x0 + 15.0] + [p[0] for p in poly]
            ys = [bb[1], bb[3], y0 - 15.0, y0 + 15.0] + [p[1] for p in poly]
            m["bbox"] = [E._r(min(xs)), E._r(min(ys)), E._r(max(xs)), E._r(max(ys))]
            m["drive"] = self._drive_meta(poly)
        if self.assist is not None:
            # live frames carry no site-map rows (map / est are only in the final export):
            # without a sitemap the browser shows no empty site map
            m.pop("sitemap", None)
            m["assist"] = SA.meta_block()
        # construction machines (task / tool columns): the header declares the 5 V_EXT_COLS
        self._v_ext = list((m.get("cols") or {}).get("v") or [])[len(E.COLS["v"]):] == \
            list(E.V_EXT_COLS)
        self.live_meta = m
        self.live_metrics = dict(min_pair=[scen.vehicles[vi].id, self.wid])
        self._rx_index = {r["id"]: i for i, r in enumerate(m["receivers"])}

    def _drive_meta(self, poly: list) -> dict:
        return dict(worker_index=self.info["worker_index"], mode=self.drive_cfg["mode"],
                    path=[[E._r(x, 3), E._r(y, 3)] for x, y in poly])

    def start(self) -> "LiveRun":
        self.thread.start()
        return self

    def cancel(self) -> None:
        self.stop_ev.set()

    def _tick(self, t, decs, hs) -> None:
        if self.warner is not None:
            # only the armband the user picked buzzes; on the construction drive also for a
            # machine whose worst worker is a helper next to the fallen driven worker
            mine = band_decisions(decs, self.wid, named=self.assist is not None)
            self.warner.update(mine, t)
        with self.lock:
            self.t = float(t)
            for vid, d in decs.items():
                self.cmds[vid] = d.cmd
                self.worst[vid] = d.worst_worker
                if d.cmd == "STOP" and self.first_stop is None:
                    self.first_stop = float(t)
                if d.cmd == "SLOW" and self.first_slow is None:
                    self.first_slow = float(t)
            if t >= self._next_hrow and self.wid in hs:
                self._next_hrow = t + 0.25
                self.health_row = armband_row(hs[self.wid])
        cap = self.cap
        if cap is not None and cap.world is not None and cap.truths:
            if self.assist is not None:
                # construction drive: the drive first (a fall sets the World's fall direction,
                # which gives the help target), then the helpers' waypoints for t -> t+dt; the
                # frame reads the truth of tick t (cap.truths[-1]), so the order does not move it
                self.stepper.tick(t, cap.world.workers[self.wid], time.monotonic())
                block = self.assist.tick(t, cap.world, self.stepper.fallen)
                self._add_frame(t, decs, hs, assist=block)
                return
            self._add_frame(t, decs, hs)             # tick t as it is (before the drive moves)
            if self.stepper is not None:              # the waypoint for the step t -> t+dt
                self.stepper.tick(t, cap.world.workers[self.wid], time.monotonic())

    def _add_frame(self, t: float, decs: dict, hs: dict, assist: Optional[dict] = None) -> None:
        """Frame k (= this tick) in export3d.build_run's row layout and rounding (sim thread).
        Construction machines get the 5 V_EXT_COLS (task, tools, s) as build_run writes them;
        assist = the construction drive's help block of this tick (frames[k].assist)."""
        cap, r = self.cap, E._r
        _tt, ws, vs = cap.truths[-1]
        tools = cap.tools[-1] if self._v_ext and cap.tools else None
        world = cap.world
        wrows, hrows = [], []
        for j, wid in enumerate(self.wids):
            x, y, fac, spd, fallen, falling, tx, ty, _down = ws[wid]
            h = hs.get(wid) or SIMMOD.healthy_state()
            key = (wid, SIMMOD._env_key(h))
            env = self._env_cache.get(key)
            if env is None:
                if len(self._env_cache) > 4096:
                    self._env_cache.clear()
                env = envelope(h, height=self._wheight[wid])
                self._env_cache[key] = env
            wk = world.workers.get(wid)
            sw = wk.sprint if wk is not None else None
            sprinting = sw is not None and sw[0] < t <= sw[1] + 1e-9 and not fallen
            wrows.append([r(x), r(y), r(fac, 3), r(spd), int(fallen), int(falling), r(tx), r(ty),
                          int(SIMMOD.RISK_CODE.get(h.risk, SIMMOD.RISK_CODE["unknown"])),
                          r(env.k_total, 3), int(bool(env.can_self_evade)), int(sprinting)])
            row = E._health_row(t, h)
            prev = self._prev_hrow.get(j)
            if prev is None or row[1:] != prev[1:]:
                self._prev_hrow[j] = row
                hrows.append([j, row])
        vrows, evs, new_reasons = [], [], []
        n_reasons = len(self.reasons)                # only this thread appends to it
        for i, vid in enumerate(self.vids):
            x, y, hd, vel, cmd_active, swing = vs[vid]
            dec = decs.get(vid)
            if dec is None:                          # safety off: the vehicle keeps GO
                cmd, key, S_p, ttc, r_used, fs, worst = "GO", tuple(self.reasons[0]), None, None, \
                    None, 0, -1
            else:
                hb = self._hb[vid]
                if not SIMMOD._in_windows(t, self.scen.go_drops, vid):
                    hb.receive(t, dec.cmd)
                applied = hb.command(t)
                reasons = list(dec.reasons)
                if applied != dec.cmd:               # sim.run's text, so the tables agree
                    reasons.insert(0, f"actuator: no GO for > GO_TIMEOUT {P.GO_TIMEOUT:g} s "
                                      f"(GO link lost) -> {applied}")
                key = tuple(reasons)
                cmd = dec.cmd
                S_p, ttc, r_used = r(dec.S_p), r(dec.ttc), r(dec.r)
                fs = (0 if dec.heartbeat_ok else 1) | (2 if applied == "STOP" and cmd != "STOP"
                                                       else 0)
                worst = self._widx.get(dec.worst_worker, -1)
            ridx = self._reason_map.get(key)
            if ridx is None:
                ridx = n_reasons + len(new_reasons)
                self._reason_map[key] = ridx
                new_reasons.append(list(key))
            code = SIMMOD.CMD_CODE[cmd]
            vrows.append([r(x), r(y), r(hd, 3), r(vel), code, SIMMOD.CMD_CODE[cmd_active], S_p,
                          ttc, ridx, r(swing, 3), fs, r_used, worst])
            if tools is not None:
                task, ta, tb, tc, s_ = tools[vid]
                vrows[-1] += [P.TASK_NAMES.index(task) if task in P.TASK_NAMES else 0,
                              r(ta, 3), r(tb, 3), r(tc, 3), r(s_, 2)]
            if self._prev_cmd.get(vid) != code:
                self._prev_cmd[vid] = code
                evs.append([r(t, 2), vid, cmd, "; ".join(list(key)[:2]), ridx])
        links = []
        meas = cap.meas
        n_meas = len(meas)
        key_t = round(float(t), 6)
        for (tm, tag, rx, rr, ok, nl_true, nl_flag) in meas[self._meas_i:n_meas]:
            if round(tm, 6) != key_t or tag not in self._widx or rx not in self._rx_index:
                continue
            links.append([self._widx[tag], self._rx_index[rx], r(rr) if ok else None,
                          (1 if nl_true else 0) | (2 if nl_flag else 0), int(ok)])
        self._meas_i = n_meas
        fr: dict = {"t": r(t, 2), "w": wrows, "v": vrows}
        if links:
            fr["links"] = links
        if assist is not None:
            fr["assist"] = assist
        with self.lock:
            self.frames.append(fr)
            self.events.extend(evs)
            self.reasons.extend(new_reasons)
            self.health_log.extend(hrows)

    def _run(self) -> None:
        t_wall = time.perf_counter()
        feed = self.session.feed
        try:
            if self.warn:
                self.warner = HB.HubWarner(self.session.url, transport="http",
                                           dev_map={self.wid: self.dev})
                feed.add_listener(self.warner.on_feed)
            rec = E._RecHealth(self.health)
            with E.Capture() as cap:
                cap.health = rec
                self.cap = cap
                log = SIMMOD.run(self.scen, seed=self.s.get("seed", 0), health=rec,
                                 on_tick=self._tick, realtime=self.realtime, stop_event=self.stop_ev,
                                 **self.run_kw)
            cap.health = rec
            t_sim = time.perf_counter() - t_wall
            if self.warner is not None and not self.stop_ev.is_set():
                t_end = time.monotonic() + LIVE_LINGER_S    # count the hub's relays / acks
                while time.monotonic() < t_end:
                    st = self.warner.stats()
                    if st["n_pending"] == 0 and (st["n_sent"] == 0 or st["n_relayed"] >= st["n_sent"]):
                        break
                    time.sleep(0.05)
            if len(log.t) == 0:
                self.error = "cancelled before the first tick: nothing to replay"
            else:
                info = dict(self.info)
                drive = self.stepper is not None
                wi = info["worker_index"]
                if drive:                            # the export replays the walked track
                    sp = self.scen.workers[wi]
                    sp.path = self.stepper.export_path()
                    sp.fall_at = None                # the falls are patched in below
                opts = None
                if self.assist is not None:
                    # helpers still out get their scripted path back (meta.workers[j].path is the
                    # script; the frames hold the true positions); the export keeps the site map
                    # and uses the pre-computed scene's size options at stride 1 (frame k = tick
                    # k = live frame k)
                    self.assist.finish()
                    opts = dict(next(k for k in E.RUN_KEYS
                                     if k["key"] == "construction_site")["options"])
                    opts.pop("crew_sweep", None)
                    opts["frame_stride"] = 1
                d = export_run(self.s, self.scen, self.health, self.run_kw, list(self.warnings), info,
                               log, cap, t_wall, t_sim, title=self.title,
                               baseline_health=self.base_health, baseline=not drive,
                               build_options=opts)
                snap = self.session.band.snapshot(self.dev)
                demo_rows = (snap["n_demo"] if snap else 0) - self._band_demo0
                live = dict(dev=self.dev, hub=self.session.url, warn=self.warn,
                            realtime=self.realtime, cancelled=bool(log.extra.get("stopped_early")),
                            warnings_sent=self._warn_stats(), run_id=self.run_id,
                            band_demo_rows=demo_rows)
                if demo_rows > 0:
                    note = (f"band demo mode: {demo_rows} telemetry row(s) of {self.dev} during the "
                            "run carried simulated values (demo.sim) from the band's virtual "
                            "worker, not measurements")
                    d.setdefault("sandbox", {}).setdefault("warnings", []).append(note)
                if live["cancelled"] and d.get("frames"):
                    # a cancelled run (a drive always ends with Stop) replays what ran, not a
                    # frozen tail up to the planned duration
                    d["meta"]["duration"] = d["frames"][-1]["t"]
                if drive:
                    falls = self.stepper.falls_out()
                    mw = d["meta"]["workers"][wi]
                    mw["falls"] = falls
                    mw["fall"] = next(({k: v for k, v in f.items() if k != "t_clear"}
                                       for f in falls if f["t_clear"] is None), None)
                    d["meta"]["drive"] = self._drive_meta(self.drive_pts or
                                                          [(sp.path[0][1], sp.path[0][2])])
                    row = snap["rows"][-1] if snap and snap["rows"] else None
                    live["drive"] = dict(
                        mode=self.drive_cfg["mode"], mode_end=self.stepper.mode, worker_index=wi,
                        falls=falls,
                        band=dict(rows=(snap["n_rows"] if snap else 0) - self._band_n0,
                                  last_act=_fin(row["act"], 4) if row else None,
                                  last_act_lvl=row["act_lvl"] if row else None,
                                  demo_rows=demo_rows),
                        lag=dict(DRIVE_LAG))
                if self.assist is not None:          # the help walk, as it was streamed
                    d["meta"]["assist"] = SA.meta_block()
                    with self.lock:
                        blocks = {f["t"]: f["assist"] for f in self.frames if "assist" in f}
                    for f in d.get("frames") or []:
                        b = blocks.get(f["t"])
                        if b is not None:
                            f["assist"] = b
                    live["assist"] = self.assist.episodes()
                d["sandbox"]["live"] = live
                self.result = d
        except Exception as exc:                   # reported in live_status, never raised
            traceback.print_exc()
            self.error = f"{type(exc).__name__}: {exc}"[:300]
        finally:
            if self.warner is not None:
                self.warner.close(drain=True, timeout=2.0)
                feed.remove_listener(self.warner.on_feed)
            self.wall_s = round(time.perf_counter() - t_wall, 2)
            self.done = True
            try:
                self.server.run_lock.release()
            except RuntimeError:
                pass

    def _warn_stats(self) -> Optional[dict]:
        if self.warner is None:
            return None
        st = self.warner.stats()
        return dict(sent=st["n_sent"], failed=st["n_failed"], relayed=st["n_relayed"],
                    acked=st["n_acked"], pending=st["n_pending"], codes=st["codes"],
                    last=[dict(t=_fin(hh.get("sim_t"), 2), cmd=hh.get("cmd"),
                               pattern=hh.get("pattern"), ok=hh.get("ok"),
                               status=str(hh.get("status"))[:60])
                          for hh in st["history"][-5:]])

    def drive_block(self) -> Optional[dict]:
        """The drive readout (live_status.drive, live_frames.drive): the stepper's last tick plus
        the band's newest values now. None for a normal live run. Never holds self.lock."""
        if self.stepper is None:
            return None
        now = time.monotonic()
        ro = self.stepper.read()
        c = self.ctl.snapshot(now)
        snap = self.session.band.snapshot(self.dev)
        row = snap["rows"][-1] if snap and snap["rows"] else None
        rrx = snap["removed_rx"] if snap else None
        bstate = row["state"] if row is not None else None
        if rrx is not None and (row is None or rrx > row["rx"]):
            bstate = "removed"
        out = dict(worker_index=self.info["worker_index"], worker=self.wid, dev=self.dev)
        out.update(ro)
        out.update(act=_fin(row["act"], 4) if row else None,
                   act_lvl=row["act_lvl"] if row else None, band_state=bstate,
                   band_age_s=_fin(now - row["rx"], 2) if row else None,
                   ctrl_age_s=_fin(c["age"], 2), lag=dict(DRIVE_LAG))
        out.update(band_info(row))                   # fall_st, fall_left_s, demo, task, check
        if self.assist is not None:                  # construction: help walk (null = none)
            out["assist"] = self.assist.summary()
        return out

    def status(self) -> dict:
        with self.lock:
            d = dict(ok=True, running=not self.done, done=self.done, t=round(self.t, 2),
                     duration=float(self.scen.duration), realtime=self.realtime, dev=self.dev,
                     worker=self.wid, warn=self.warn, cmds=dict(self.cmds),
                     worst=dict(self.worst), first_slow=self.first_slow, first_stop=self.first_stop,
                     health=self.health_row, cancelled=self.stop_ev.is_set(), error=self.error,
                     result_ready=self.result is not None, wall_s=self.wall_s,
                     base=self.s["base"], disclaimer=DISCLAIMER, run_id=self.run_id,
                     n_frames=len(self.frames), notes=list(self.warnings))
        d["warnings"] = self._warn_stats()
        d["drive"] = self.drive_block()
        return d

    def frames_since(self, since: int, ev_from: int = 0, rs_from: int = 0, h_from: int = 0,
                     want_meta: bool = False) -> dict:
        """POST /api/hub/live_frames reply: frames since..since+LIVE_FRAMES_MAX-1 and the table
        entries from the given cursors. Slices are copied under self.lock; status / drive are read
        after it (no nested locks); the rows are never mutated, so they are dumped outside the
        lock. done is reported only once every frame has been handed out."""
        finished = self.done                         # read first: then the frames are complete
        with self.lock:
            n = len(self.frames)
            k0 = min(int(since), n)
            frames = self.frames[k0:k0 + LIVE_FRAMES_MAX]
            events = self.events[ev_from:]
            reasons = self.reasons[rs_from:]
            health = self.health_log[h_from:]
        st = self.status()
        out = dict(ok=True, run_id=self.run_id, running=not finished,
                   done=finished and k0 + len(frames) >= n, status=st, k0=k0, n=n, t=st["t"],
                   frames=frames, events_from=ev_from, events=events, reasons_from=rs_from,
                   reasons=reasons, health_from=h_from, health=health,
                   falls=self.stepper.falls_out(self.info["worker_index"]) if self.stepper else [],
                   drive=st["drive"])
        if want_meta or since == 0:
            out.update(meta=self.live_meta, metrics=self.live_metrics,
                       health_cols=list(E.COLS["health"]))
        return out


# ---------------------------------------------------------------- layout.json
LAYOUT_KEYS = {"schema", "kind", "saved", "scenario", "props", "variants", "sandbox", "note"}
PROP_KEYS = {"id", "kind", "x", "y", "heading", "scenario"}
PROP_KINDS = ("pickup", "water_tank", "straw", "drums", "shed", "anchor", "tree")
VARIANT_VALUES = {"tractor": ("auto", "green", "orange"), "worker": ("auto", "worker_a", "worker_b")}
_ID_RE = re.compile(r"^[A-Za-z0-9_.:#-]{1,48}$")
# ids of the v2 kinds: trees = env.treeList index, anchors = the anchor's id in the export
_KIND_ID_RE = {"tree": re.compile(r"^tree-\d{1,4}$"),
               "anchor": re.compile(r"^anchor-[A-Za-z0-9_.:-]{1,24}$")}


def migrate_layout(o: dict) -> dict:
    """layout.json schema 1 -> 2 (same as src/sandbox/layout.js migrateLayout):
    - a prop without its own scenario gets the file's `scenario` (v1 applied such props there),
    - 'tree' / 'anchor' entries are dropped (v1 could not move trees or anchor poles, so such an
      entry never named a real object),
    - schema = 2. Anything else is kept and validated as v2."""
    if not isinstance(o, dict) or o.get("schema") != 1:
        return o
    out = dict(o, schema=2)
    props = o.get("props", [])
    if isinstance(props, list):
        newp = []
        for p in props:
            if isinstance(p, dict) and p.get("kind") in ("tree", "anchor"):
                continue
            if isinstance(p, dict) and p.get("scenario") is None and isinstance(o.get("scenario"), str):
                p = dict(p, scenario=o["scenario"])
            newp.append(p)
        out["props"] = newp
    return out


def validate_layout(raw: Any) -> dict:
    """Same rules as src/sandbox/layout.js validateLayout(). Accepts schema 1 (migrated) and 2."""
    o = _obj(raw, "layout", LAYOUT_KEYS)
    if o.get("schema") == 1:
        o = migrate_layout(o)
    if o.get("schema") != LAYOUT_SCHEMA:
        raise BadRequest(f"layout.schema: expected {LAYOUT_SCHEMA} (or 1, migrated)")
    if o.get("kind") != "px3d-layout":
        raise BadRequest("layout.kind: expected 'px3d-layout'")
    props = o.get("props", [])
    if not isinstance(props, list) or len(props) > 200:
        raise BadRequest("layout.props: expected a list of at most 200 props")
    out_props, seen = [], set()
    for i, p in enumerate(props):
        p = _obj(p, f"layout.props[{i}]", PROP_KEYS)
        pid = p.get("id")
        if not isinstance(pid, str) or not _ID_RE.match(pid):
            raise BadRequest(f"layout.props[{i}].id: 1-48 chars of A-Z a-z 0-9 _ . : # -")
        scn = p.get("scenario")              # the scene the prop belongs to (ids repeat per scene)
        if scn is not None and (not isinstance(scn, str) or not _ID_RE.match(scn)):
            raise BadRequest(f"layout.props[{i}].scenario: 1-48 chars of A-Z a-z 0-9 _ . : # -")
        if (scn, pid) in seen:
            raise BadRequest(f"layout.props[{i}].id: duplicate {pid!r}"
                             + (f" in scenario {scn!r}" if scn else ""))
        seen.add((scn, pid))
        kind = _enum(p.get("kind"), f"layout.props[{i}].kind", PROP_KINDS)
        if kind in _KIND_ID_RE and not _KIND_ID_RE[kind].match(pid):
            raise BadRequest(f"layout.props[{i}].id: a {kind} id looks like "
                             + ("'tree-12'" if kind == "tree" else "'anchor-A1'"))
        q = dict(
            id=pid, kind=kind,
            x=_num(p.get("x"), f"layout.props[{i}].x", BOUNDS[0], BOUNDS[2]),
            y=_num(p.get("y"), f"layout.props[{i}].y", BOUNDS[1], BOUNDS[3]),
            heading=_num(p.get("heading", 0.0), f"layout.props[{i}].heading", -7.0, 7.0))
        if scn is not None:
            q["scenario"] = scn
        out_props.append(q)
    var = _obj(o.get("variants") or {}, "layout.variants", set(VARIANT_VALUES))
    out_var = {k: _enum(var.get(k, "auto"), f"layout.variants.{k}", vals)
               for k, vals in VARIANT_VALUES.items()}
    out = dict(schema=LAYOUT_SCHEMA, kind="px3d-layout", props=out_props, variants=out_var)
    for k in ("saved", "scenario", "note"):
        if o.get(k) is not None:
            if not isinstance(o[k], str) or len(o[k]) > 200:
                raise BadRequest(f"layout.{k}: a string of at most 200 chars")
            out[k] = o[k]
    if o.get("sandbox") is not None:
        out["sandbox"] = validate_settings(o["sandbox"])
    return out


# ---------------------------------------------------------------- HTTP
class SandboxServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 128                         # index.html loads ~35 scripts at once

    def __init__(self, addr, handler, root: Path = ROOT, layout_dir: Path = LAYOUT_DIR,
                 quiet: bool = False, rec_dir: Optional[Path] = None):
        super().__init__(addr, handler)
        self.root = Path(root).resolve()
        self.layout_dir = Path(layout_dir)
        self.quiet = quiet
        self.run_lock = threading.Lock()
        self.facts_sem = threading.BoundedSemaphore(MAX_FACTS_PARALLEL)
        self.layout_lock = threading.Lock()
        # live hub: at most one HubSession and one LiveRun; recordings in the temp dir
        self.rec_dir = Path(rec_dir) if rec_dir else Path(tempfile.gettempdir()) / "px3d-hub"
        self.hub: Optional[HubSession] = None
        self.live: Optional[LiveRun] = None
        self.hub_lock = threading.Lock()
        self.connect_lock = threading.Lock()         # connect / disconnect / shutdown: one at a time
        purge_stale_recordings(self.rec_dir)         # leftovers of a killed server

    def live_running(self) -> bool:
        return self.live is not None and not self.live.done

    def shutdown_hub(self) -> None:
        """Stop a live run (its warner drains), the hub feed and the recording (files deleted)."""
        with self.connect_lock:
            with self.hub_lock:
                live, sess = self.live, self.hub
                self.hub = None
            if live is not None and not live.done:
                live.cancel()
                live.thread.join(8.0)
            if sess is not None:
                sess.close()

    def server_close(self):
        try:
            self.shutdown_hub()
        finally:
            super().server_close()


_QUIET_OK = {("POST", "/api/hub/live_frames"), ("GET", "/api/hub/live_status"),
             ("GET", "/api/hub/status")}


class Handler(http.server.BaseHTTPRequestHandler):
    server_version = "px3d-sandbox/1"
    sys_version = ""
    timeout = SOCKET_TIMEOUT                         # a stalled client cannot pin a thread forever
    _head = False                                    # HEAD request: headers only, never a body

    def log_message(self, fmt, *args):
        if not self.server.quiet:
            sys.stderr.write("[server] %s\n" % (fmt % args))

    def log_request(self, code="-", size="-"):
        """Polled endpoints (several per second while a live run goes) log only their errors."""
        try:
            ok = 200 <= int(code) < 300
        except (TypeError, ValueError):
            ok = False
        if ok and (self.command, urllib.parse.urlsplit(self.path).path) in _QUIET_OK:
            return
        super().log_request(code, size)

    # -- responses
    def _send(self, code: int, body: bytes, ctype: str, head: bool = False):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.end_headers()
        if not (head or self._head):
            self.wfile.write(body)

    def _json(self, code: int, obj: Any):
        body = json.dumps(obj, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self._send(code, body, "application/json")

    def _err(self, code: int, msg: str):
        self._json(code, {"ok": False, "error": msg})

    # -- request checks
    def _host_ok(self) -> bool:
        """Only same-machine hosts (blocks DNS rebinding) and same-origin browsers."""
        port = self.server.server_address[1]
        host = (self.headers.get("Host") or "").lower()
        if host not in {f"127.0.0.1:{port}", f"localhost:{port}"}:
            return False
        origin = self.headers.get("Origin")
        return origin is None or origin.lower() in {f"http://127.0.0.1:{port}",
                                                     f"http://localhost:{port}"}

    def _read_json(self) -> Any:
        ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
        if ctype != "application/json":
            raise BadRequest("Content-Type must be application/json")
        try:
            n = int(self.headers.get("Content-Length") or "-1")
        except ValueError:
            n = -1
        if n < 0:
            raise BadRequest("Content-Length required")
        if n > MAX_BODY:
            self.close_connection = True
            raise _TooLarge()
        raw = self.rfile.read(n)
        if len(raw) != n:
            self.close_connection = True
            raise BadRequest("request body shorter than Content-Length")
        try:
            return json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError as exc:
            raise BadRequest(f"invalid JSON: {exc.msg}") from None
        except (UnicodeDecodeError, ValueError) as exc:   # e.g. an int over 4300 digits
            raise BadRequest(f"invalid JSON: {str(exc)[:120]}") from None
        except RecursionError:
            raise BadRequest("invalid JSON: nested too deeply") from None

    def _discard_body(self) -> None:
        """Read and drop the small body of a POST that takes no input (live_cancel / disconnect
        get '{}'). Closing a socket with unread request bytes makes Windows send RST, and the
        client can then lose the reply (WinError 10053)."""
        try:
            n = int(self.headers.get("Content-Length") or "0")
        except ValueError:
            n = 0
        if 0 < n <= MAX_BODY:
            self.rfile.read(n)
        elif n > MAX_BODY:
            self.close_connection = True

    # -- verbs
    def do_GET(self):
        self._dispatch("GET")

    def do_HEAD(self):
        self._dispatch("HEAD")

    def do_POST(self):
        self._dispatch("POST")

    def do_PUT(self):
        self._err(405, "method not allowed")

    do_DELETE = do_PATCH = do_PUT

    def _dispatch(self, verb: str):
        self._head = verb == "HEAD"
        try:
            if not self._host_ok():
                return self._err(403, "forbidden host or origin (local use only)")
            path = urllib.parse.urlsplit(self.path).path
            if path.startswith("/api/"):
                return self._api(verb, path)
            if verb == "POST":
                return self._err(405, "method not allowed")
            return self._static(path, head=verb == "HEAD")
        except _TooLarge:
            return self._safe_err(413, f"request body over {MAX_BODY} bytes")
        except BadRequest as exc:
            return self._safe_err(400, str(exc))
        except HubUnavailable as exc:
            return self._safe_err(409, str(exc))
        except (ConnectionError, TimeoutError):      # client went away / stalled (WinError 10053)
            self.close_connection = True
            return None
        except Exception:                            # never send a traceback to the client
            traceback.print_exc()
            return self._safe_err(500, "internal server error (see the server console)")

    def _safe_err(self, code: int, msg: str):
        """_err that never raises (the client may already be gone)."""
        try:
            self._err(code, msg)
        except (OSError, ValueError):
            self.close_connection = True

    def _api(self, verb: str, path: str):
        routes = {
            ("GET", "/api/ping"): self._ping, ("GET", "/api/scenarios"): self._scenarios,
            ("GET", "/api/constants"): self._constants, ("POST", "/api/run"): self._run,
            ("POST", "/api/facts"): self._facts, ("GET", "/api/layout"): self._layout_get,
            ("POST", "/api/layout"): self._layout_post,
            ("POST", "/api/hub/connect"): self._hub_connect,
            ("POST", "/api/hub/disconnect"): self._hub_disconnect,
            ("GET", "/api/hub/status"): self._hub_status,
            ("POST", "/api/hub/live_run"): self._hub_live_run,
            ("GET", "/api/hub/live_status"): self._hub_live_status,
            ("POST", "/api/hub/live_cancel"): self._hub_live_cancel,
            ("GET", "/api/hub/live_result"): self._hub_live_result,
            ("POST", "/api/hub/live_frames"): self._hub_live_frames,
        }
        fn = routes.get(("GET" if verb == "HEAD" else verb, path))
        if fn is None:
            if any(p == path for _, p in routes):
                return self._err(405, "method not allowed")
            return self._err(404, "unknown API endpoint")
        return fn()

    def _ping(self):
        busy = self.server.run_lock.locked()
        hub = self.server.hub
        self._json(200, dict(ok=True, server="proximity-3d sandbox", proxsim=proxsim_info(),
                             scenarios=list(BASES), busy=busy, disclaimer=DISCLAIMER,
                             hub=dict(session=hub is not None,
                                      connected=bool(hub is not None and hub.connected),
                                      url=hub.url if hub is not None else None,
                                      default_url=HUB_DEFAULT_URL,
                                      live_running=self.server.live_running(),
                                      drive=True, drive_bases=drive_bases())))

    def _scenarios(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        self._json(200, scenario_defaults())

    def _constants(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        self._json(200, constants_payload())

    def _facts(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        s = validate_settings(self._read_json())
        if not self.server.facts_sem.acquire(blocking=False):
            return self._err(429, "too many preview requests at once; try again")
        try:
            try:
                d = machine_facts(s, self.server.hub)
            except (BadRequest, HubUnavailable):
                raise
            except (ValueError, KeyError, ZeroDivisionError) as exc:
                raise BadRequest(f"proxsim rejected the settings: {exc}")
        finally:
            self.server.facts_sem.release()
        self._json(200, d)

    def _run(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        s = validate_settings(self._read_json())
        if not self.server.run_lock.acquire(blocking=False):
            return self._err(429, "a simulation is already running; try again when it ends")
        try:
            try:
                d = run_settings(s, self.server.hub)
            except (BadRequest, HubUnavailable):
                raise
            except (ValueError, KeyError, ZeroDivisionError) as exc:
                raise BadRequest(f"proxsim rejected the settings: {exc}")
        finally:
            self.server.run_lock.release()
        self._json(200, d)

    # -- live hub
    def _hub_connect(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        body = _obj(self._read_json(), "body", {"url", "transport"})
        url = validate_hub_url(body.get("url"), self.server.server_address[1])
        if body.get("transport", "sse") != "sse":
            raise BadRequest("transport: only 'sse' (the hub's live stream) is supported here")
        srv = self.server
        # one critical section: close the old session, start the new one, publish it. Parallel
        # connects queue here, so exactly one HubFeed / recorder exists (they share file names).
        with srv.connect_lock:
            with srv.hub_lock:
                if srv.live_running():
                    raise HubUnavailable("a live run is in progress; cancel it first")
                old, srv.hub = srv.hub, None
            if old is not None:
                old.close()
            purge_stale_recordings(srv.rec_dir)
            sess = HubSession(url, srv.rec_dir, str(srv.server_address[1]))
            with srv.hub_lock:
                srv.hub = sess
        sess.feed.wait_connected(2.0)
        self._json(200, sess.status())

    def _hub_disconnect(self):
        self._discard_body()
        srv = self.server
        with srv.connect_lock:
            with srv.hub_lock:
                if srv.live_running():
                    raise HubUnavailable("a live run is in progress; cancel it first")
                old, srv.hub = srv.hub, None
            if old is not None:
                old.close()
        self._json(200, dict(ok=True, session=False, connected=False))

    def _hub_status(self):
        hub = self.server.hub
        if hub is None:
            return self._json(200, dict(ok=True, session=False, connected=False, url=None,
                                        default_url=HUB_DEFAULT_URL, armbands={},
                                        disclaimer=DISCLAIMER))
        self._json(200, hub.status())

    def _hub_live_run(self):
        if PROXSIM_ERR:
            return self._err(503, "proxsim is not importable: " + PROXSIM_ERR)
        body = _obj(self._read_json(), "body", {"settings", "dev", "warn", "realtime", "drive"})
        raw = body.get("settings")
        if body.get("drive") is None:
            if isinstance(raw, dict) and isinstance(raw.get("base"), str) and \
                    raw["base"] in drive_bases():
                raise BadRequest(f"base: {raw['base']} is drive only (send drive)")
            s = validate_settings(raw)
        else:                                        # a drive may also use a drive-only base
            s = validate_settings(raw, bases={**BASES, **{k: DRIVE_BASES[k]
                                                         for k in drive_bases()}})
        if s.get("worker", {}).get("health") is not None:
            raise BadRequest("settings.worker.health: a live run always uses the armband's live "
                             "health (leave worker.health out)")
        dev = _dev(body.get("dev"))
        warn = _bool(body.get("warn", True), "warn")
        realtime = _num(body.get("realtime", 1.0), "realtime", *LIVE_REALTIME)
        drive = None if body.get("drive") is None else _validate_drive(body["drive"])
        if drive is not None:
            wk = s.get("worker", {})
            for k in ("sprint", "fall"):
                if wk.get(k) is not None:
                    raise BadRequest(f"settings.worker.{k}: a driven worker has no scripted "
                                     "sprint / fall")
            if "duration" not in s:
                s = dict(s, duration=_drive_default_duration(s["base"]))
        srv = self.server
        hub = srv.hub
        if hub is None:
            raise HubUnavailable("the live hub is not connected (POST /api/hub/connect first)")
        if not srv.run_lock.acquire(blocking=False):
            return self._err(429, "a simulation is already running; try again when it ends")
        try:
            try:
                live = LiveRun(srv, hub, s, dev, warn, realtime, drive=drive)
            except (BadRequest, HubUnavailable):
                raise
            except (ValueError, KeyError, ZeroDivisionError) as exc:
                raise BadRequest(f"proxsim rejected the settings: {exc}")
            with srv.hub_lock:
                if srv.hub is not hub:
                    raise HubUnavailable("the hub connection changed; try again")
                srv.live = live
            live.start()                              # the run thread releases run_lock
        except BaseException:
            srv.run_lock.release()
            raise
        self._json(200, live.status())

    def _hub_live_status(self):
        live = self.server.live
        if live is None:
            return self._json(200, dict(ok=True, running=False, done=False, none=True))
        self._json(200, live.status())

    def _hub_live_cancel(self):
        self._discard_body()
        live = self.server.live
        if live is None or live.done:
            return self._json(200, dict(ok=True, running=False))
        live.cancel()
        self._json(200, dict(ok=True, running=True, cancelling=True))

    def _hub_live_result(self):
        live = self.server.live
        if live is None:
            return self._err(404, "no live run yet")
        if not live.done:
            raise HubUnavailable("the live run is still running")
        if live.result is None:
            return self._err(404, "the live run has no result: " + (live.error or "unknown"))
        self._json(200, live.result)

    def _hub_live_frames(self):
        """POST /api/hub/live_frames: the one live poll, control up and frames down. Never
        contacts the hub and never takes the run lock."""
        body = _obj(self._read_json(), "body", {"since", "events_from", "reasons_from",
                                                "health_from", "meta", "ctrl"})
        cur = {k: _num(body.get(k, 0), k, 0, 1e6, integer=True)
               for k in ("since", "events_from", "reasons_from", "health_from")}
        want_meta = _bool(body.get("meta", False), "meta")
        ctrl = None if body.get("ctrl") is None else _validate_ctrl(body["ctrl"])
        live = self.server.live
        if live is None:
            return self._json(200, dict(ok=True, none=True, running=False, done=False))
        if ctrl is not None:
            if live.ctl is None:
                raise HubUnavailable("the live run is not a drive run")
            if not live.done:                        # a finished run ignores the control
                live.ctl.set(ctrl)
        self._json(200, live.frames_since(cur["since"], cur["events_from"], cur["reasons_from"],
                                          cur["health_from"], want_meta))

    def _layout_get(self):
        p = self.server.layout_dir / LAYOUT_FILE
        if not p.is_file():
            return self._err(404, "no saved layout")
        try:
            obj = validate_layout(json.loads(p.read_text(encoding="utf-8")))
        except (BadRequest, json.JSONDecodeError) as exc:
            return self._err(500, f"saved layout is invalid: {exc}")
        self._json(200, obj)

    def _layout_post(self):
        obj = validate_layout(self._read_json())
        body = json.dumps(obj, indent=1, allow_nan=False)
        if len(body) > MAX_BODY:
            raise _TooLarge()
        d = self.server.layout_dir
        with self.server.layout_lock:
            d.mkdir(parents=True, exist_ok=True)
            tmp = d / (LAYOUT_FILE + ".tmp")
            tmp.write_text(body, encoding="utf-8", newline="\n")
            os.replace(tmp, d / LAYOUT_FILE)
        self._json(200, dict(ok=True, file=f"layouts/{LAYOUT_FILE}", props=len(obj["props"])))

    # -- static files
    def _static(self, path: str, head: bool = False):
        full = resolve_static(self.server.root, path)
        if full is None:
            return self._err(404, "not found")
        ctype = MIME.get(full.suffix.lower()) or mimetypes.guess_type(full.name)[0] or \
            "application/octet-stream"
        self._send(200, full.read_bytes(), ctype, head=head)


class _TooLarge(Exception):
    pass


def resolve_static(root: Path, url_path: str) -> Optional[Path]:
    """URL path -> a file inside root, or None. No directory listing, no traversal: rejects
    '..', backslashes, drive letters, NUL, encoded separators that decode to any of those, and
    anything outside the allowed top-level entries (index.html, src, vendor, assets, data, dist)."""
    p = urllib.parse.unquote(url_path)
    if p in ("", "/"):
        p = "/index.html"
    if "\\" in p or "\x00" in p or ":" in p or "%" in p:
        return None
    parts = [x for x in p.split("/") if x not in ("",)]
    if not parts or any(x in (".", "..") or x.startswith(".") for x in parts):
        return None
    if any(x.endswith((" ", ".")) or x != x.strip() for x in parts):   # Windows name aliases
        return None
    if parts[0] not in STATIC_TOP:
        return None
    full = (root / Path(*parts)).resolve()
    try:
        full.relative_to(root)
    except ValueError:
        return None
    if not full.is_file():
        return None
    return full


def make_server(port: int = DEFAULT_PORT, root: Path = ROOT, layout_dir: Path = LAYOUT_DIR,
                quiet: bool = False, rec_dir: Optional[Path] = None) -> SandboxServer:
    return SandboxServer(("127.0.0.1", port), Handler, root=root, layout_dir=layout_dir,
                         quiet=quiet, rec_dir=rec_dir)


# ---------------------------------------------------------------- CLI
def sp_vectors() -> list:
    """Test vectors for tools/test_sandbox.mjs: S_p by proxsim for edited machines / health /
    tech (via /api/facts' code path), so preview.js is checked against Python, not retyped."""
    cases = []
    healths = ["healthy", "caution", "warning", "danger", "impaired",
               {"preset": "custom", "core": 38.9, "psi": 6.5, "alertness": 0.5, "hr": 150,
                "risk": "warning"},
               {"preset": "custom", "core": 37.0, "psi": None, "alertness": None, "hr": None,
                "risk": "ok"}]
    combos = [("crossing", {"speed_kmh": 12}, "uwb_twr"), ("crossing", {"speed_kmh": 6}, "wifi_ftm"),
              ("crossing", {"speed_kmh": 20, "brake_decel": 1.5}, "ble_rssi"),
              ("crossing", {"speed_kmh": 9, "receivers": 2}, "uwb_twr"),
              ("crossing", {"speed_kmh": 15, "receivers": 1, "brake_decel": 4}, "wifi_ftm"),
              ("cooling_robot_approach", {"speed_kmh": 1.8}, "uwb_twr"),
              ("cooling_robot_approach", {"receivers": 3}, "ble_rssi"),
              ("pendulum_load", {}, "uwb_twr"),
              ("pendulum_load", {"load_length": 1.5, "speed_kmh": 8}, "wifi_ftm")]
    for i, (base, mach, tech) in enumerate(combos):
        for j, h in enumerate(healths):
            if (i + j) % 2:                          # every machine x half the health states
                continue
            st = validate_settings({"base": base, "tech": tech, "machine": mach,
                                    "worker": {"health": h}})
            f = machine_facts(st)
            cases.append(dict(base=base, tech=tech, machine_edit=mach, health=h,
                              state=f["worker"]["state"], height=f["worker"]["height"],
                              machine=f["machine"], S_p=f["S_p"], S_p_healthy=f["S_p_healthy"],
                              parts=f["parts"]))
    return cases


def settings_schema() -> dict:
    """The settings rules src/sandbox/layout.js validateSettings() mirrors (checked by
    tools/test_sandbox.mjs)."""
    return dict(schema=SETTINGS_SCHEMA, bases={k: list(v[2]) for k, v in BASES.items()},
                top=sorted(TOP_KEYS), machine=sorted(MACHINE_KEYS), worker=sorted(WORKER_KEYS),
                ranges={k: list(v) for k, v in RANGES.items()},
                enums={k: list(v) for k, v in ENUMS.items()}, bounds=list(BOUNDS),
                health=list(HEALTH_NAMES), risk=list(RISK_NAMES), max_duration=MAX_DURATION)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--open", action="store_true", help="open the app in the default browser")
    ap.add_argument("--quiet", action="store_true", help="no request log")
    ap.add_argument("--sp-vectors", action="store_true",
                    help="print preview test vectors computed by proxsim (JSON) and exit")
    a = ap.parse_args(argv)
    if a.sp_vectors:
        if PROXSIM_ERR:
            print(json.dumps({"error": PROXSIM_ERR}))
            return 1
        print(json.dumps(dict(cases=sp_vectors(), constants=constants_payload(),
                              settings=settings_schema()), allow_nan=False))
        return 0
    httpd = make_server(a.port, quiet=a.quiet)
    url = "http://127.0.0.1:%d/" % httpd.server_address[1]
    print(f"[server] {url}  (proximity-3d sandbox; Ctrl+C to stop)", flush=True)
    print("[server] proxsim: " + ("OK " + str(SIM) if not PROXSIM_ERR else
                                  "NOT available (" + PROXSIM_ERR + "): replay only"), flush=True)
    print(f"[server] {DISCLAIMER}", flush=True)
    if a.open:
        webbrowser.open(url)

    def _stop(signum, frame):                        # Ctrl+Break / closing the console window
        raise KeyboardInterrupt
    for name in ("SIGBREAK", "SIGTERM"):
        if hasattr(signal, name):
            try:
                signal.signal(getattr(signal, name), _stop)
            except (ValueError, OSError):
                pass
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()                         # live run, hub feed, recording files
    return 0


if __name__ == "__main__":
    sys.exit(main())
