#!/usr/bin/env python3
"""Tiny Python stand-in for the C++ PC simulator (firmware/.pio/build/native/program.exe).

Only for testing the hub when the real simulator is not built. Same CLI subset and the same
contract messages (docs/DATA-CONTRACT.md), with a deliberately simple physiology model:
it is NOT the firmware algorithm (no PPG, no Kalman filter). Standard library only.

  python fake_device.py --role armband --dev arm-02 --scenario full_shift --speed 60 --truth
  python fake_device.py --role robot --dev robot-01 --scenario full_shift --speed 60

stdin: JSON command lines (cool / cooling / env / profile / vibrate / ping / demo / scn / fall). stdout: JSON lines.
Commands are parsed as strictly as the firmware (lib/core/json_io.cpp): "v":1 is required, cooling / cool need a
bool "on", vibrate needs a string "pattern", cool on:true needs a string "target" of 1-23 bytes (firmware
DEV_ID_MAX 24); demo needs a bool "on" (ttl_s 60-7200 if given), scn a "name" of fever / dehydrated / heatstroke /
clear, fall an "action" of test / cancel; anything else is refused with a "# bad cmd ..." log line (the hub counts
those as cmd_rejected).

Demo mode and the fall flow follow the contract in docs/HUB.md section 8 with the same timings (demo on: still-check
5 s, countdown 10 s; off: 15 s, 30 s), but this fake has no movement or button: only the hub cancels. The scheduled
fall of shade_light starts the flow too (src tree+rule, like the firmware sim), so it reaches help 45 s later and stays
there until the hub sends fall cancel ("Cancel alert"). Scenarios shift its simple body (fever +1.0 C core, dehydrated
+20 bpm and +0.3 C, heatstroke core towards 40.5 C, fast); while demo is on the reported core is always the virtual
worker's (demo.sim lists "core", like the firmware), as are hr / skin without a ppg / skin sensor.

--body jos3|simple is accepted for CLI compatibility with the C++ simulator; this file always uses its own simple
model. --silent 30-40,90-95 (minutes after start; or env SAFEDOR_FAKE_SILENT="robot-01@30-40;arm-02@50-55") makes
the device send nothing in those windows while it still obeys commands: a Wi-Fi drop-out for the hub's liveness
checks.

--poison (or env SAFEDOR_FAKE_POISON=1, so it also works when hub.py spawns this file) adds hostile lines
that the hub must survive: wrong JSON types, deep nesting, NaN / Infinity, huge numbers, lone surrogates.
They are written once at boot and then one per minute of simulated time.
"""
import argparse
import json
import math
import os
import queue
import random
import sys
import threading
import time
from datetime import datetime

WORK_DELTA = {"rest": 0.1, "light": 0.4, "moderate": 0.9, "heavy": 1.6}
HR_DELTA = {"rest": 5, "light": 20, "moderate": 35, "heavy": 50}
ENMO = {"rest": 0.008, "light": 0.05, "moderate": 0.12, "heavy": 0.25}
WBGT_LIM = {"rest": 34.0, "light": 34.0, "moderate": 32.0, "heavy": 30.0}
RISK_RANK = {"ok": 0, "caution": 1, "warning": 2, "danger": 3}
DEMO_TTL_DEFAULT_S = 900
SCENARIOS = ("fever", "dehydrated", "heatstroke", "clear")
FALL_MS = {True: (5000, 10000), False: (15000, 30000)}  # demo on / off: (still-check, countdown)
DEV_ID_MAX_BYTES = 23  # firmware DEV_ID_MAX 24 (include/config.h) minus the NUL
# Hostile lines for --poison (%(dev)s / %(role)s filled in). Each one once stopped or corrupted a hub source.
POISON = [
    '{"v":1,"type":"telemetry","dev":"%(dev)s","role":"%(role)s","risk":["warning"],"why":"psi",'
    '"mode":"going","target":["arm-02"]}',
    '{"v":1,"type":"telemetry","dev":"%(dev)s","role":"%(role)s","risk":{"a":1},"mode":["cooling"],'
    '"target":{"a":1},"seq":true,"hr":"fast","sensors":[1]}',
    '{"v":1,"type":"telemetry","dev":"%(dev)s","x":' + "[" * 3000 + "]" * 3000 + "}",
    '{"v":1,"type":"event","dev":"%(dev)s","ev":"risk_change","risk":[1],"prev":{"x":[]},"mode":[1],'
    '"target":[1]}',
    '{"v":1,"type":"status","dev":"%(dev)s","role":"%(role)s","fw":"poison","online":true,"uptime_s":NaN,'
    '"bat_v":Infinity,"rssi":-Infinity,"sensors":{"ppg":NaN}}',
    '{"v":1,"type":"event","dev":"%(dev)s","ev":"poison","seq":99999999999999999999999,"ts":1e300,'
    '"detail":"\\ud800 lone surrogate","x":1e999}',
    '{"v":1,"type":"event","dev":"%(dev)s","ev":"poison","ts":-5,"tsync":true}',
    '{"v":true,"type":"telemetry","dev":"%(dev)s"}',
    '{"v":1,"type":["telemetry"],"dev":"%(dev)s"}',
    '{"v":1,"type":"telemetry","dev":["%(dev)s"]}',
    '[1,2,3]',
    'not json at all',
]


def r1(x, nd=2):
    return None if x is None else round(x, nd)


def wet_bulb(t, rh):
    """Stull (2011) wet-bulb approximation, degrees C."""
    return (t * math.atan(0.151977 * math.sqrt(rh + 8.313659)) + math.atan(t + rh) - math.atan(rh - 1.676331)
            + 0.00391838 * rh ** 1.5 * math.atan(0.023101 * rh) - 4.686035)


def heat_index(t, rh):
    """NWS Rothfusz heat index, degrees C."""
    f = t * 9 / 5 + 32
    hi = 0.5 * (f + 61.0 + (f - 68.0) * 1.2 + rh * 0.094)
    if hi >= 80:
        hi = (-42.379 + 2.04901523 * f + 10.14333127 * rh - 0.22475541 * f * rh - 0.00683783 * f * f
              - 0.05481717 * rh * rh + 0.00122874 * f * f * rh + 0.00085282 * f * rh * rh
              - 0.00000199 * f * f * rh * rh)
    return (hi - 32) * 5 / 9


class Weather:
    def __init__(self, sun):
        self.sun = sun

    def at(self, hour):
        warm = min(1.0, max(0.0, (hour - 7.0) / 6.0))
        if hour > 15:
            warm = max(0.6, 1.0 - (hour - 15) * 0.1)
        amb = 29.0 + 6.0 * warm
        rh = 75.0 - 20.0 * warm
        solar = max(0.0, math.sin(math.pi * (hour - 6.0) / 12.0))
        globe = amb + (15.0 if self.sun else 2.0) * solar
        return amb, rh, globe


def _stdout_line(text):
    sys.stdout.write(text + "\n")
    sys.stdout.flush()


def parse_windows(spec):
    """'30-40,90-95' (minutes) -> [(1800000, 2400000), ...] in ms after start."""
    out = []
    for part in (spec or "").replace(";", ",").split(","):
        part = part.strip()
        if not part:
            continue
        a, _, b = part.partition("-")
        out.append((int(float(a) * 60000), int(float(b) * 60000)))
    return out


def silent_windows(a):
    """--silent plus this device's entries in env SAFEDOR_FAKE_SILENT ("dev@30-40;dev2@5-6")."""
    wins = parse_windows(a.silent)
    for item in os.environ.get("SAFEDOR_FAKE_SILENT", "").split(";"):
        dev, _, spec = item.strip().partition("@")
        if dev == a.dev:
            wins += parse_windows(spec)
    return wins


class Device:
    def __init__(self, a, out=None):
        self.a = a
        self.out = out or _stdout_line  # one line of text per call (tests collect them in memory)
        self.silent = silent_windows(a)
        self.dropped = 0
        self.bad_cmds = 0
        self.rng = random.Random(a.seed if a.seed is not None else hash(a.dev) & 0xffff)
        start = datetime.fromisoformat(a.start)
        self.t0 = int(start.timestamp() * 1000)
        self.hour0 = start.hour + start.minute / 60.0
        self.seq = 0
        self.ms = 0
        # default: all sensors, like the C++ simulator (the armband has its own globe; --sensors ppg,skin,imu,amb
        # = no globe, it then runs on the site env)
        sensors = (a.sensors or ("ppg,skin,imu,amb,globe" if a.role == "armband" else "amb,globe")).split(",")
        self.sensors = {k: (k in sensors) for k in (["ppg", "skin", "imu", "amb", "globe"]
                                                     if a.role == "armband" else ["amb", "globe"])}
        self.weather = Weather(sun=(a.scenario != "shade_light" and a.scenario != "rest"))
        # armband state
        self.hr_rest, self.age, self.work_override = float(a.hr_rest), float(a.age), "auto"
        self.core = 37.0
        self.core_est = 37.0
        self.core_var = 0.05
        self.cooling = False
        self.env = None
        self.risk = None
        self.state = "worn"
        self.rest_until = None
        self.fall_done = False
        # demo mode (virtual worker) and the fall flow
        self.demo_until = None  # device ms when demo turns itself off; None = demo off
        self.scn = []
        self.fall_st, self.fall_until, self.fall_src = "none", None, None
        self.io = {"vib": True, "buzzer": True, "button": True, "oled": False}
        self.removed = False
        # robot state
        self.mode, self.target, self.mode_until = "idle", None, None

    # ---- output ------------------------------------------------------------------------------
    def ts(self):
        return self.t0 + self.ms

    def is_silent(self):
        return any(s <= self.ms < e for s, e in self.silent)

    def line(self, text):
        if self.is_silent():
            self.dropped += 1  # nothing leaves the device during a drop-out
            return
        self.out(text)

    def emit(self, typ, body):
        self.seq += 1
        msg = {"v": 1, "type": typ, "dev": self.a.dev}
        if typ in ("telemetry", "status"):
            msg["role"] = self.a.role
        msg["seq"] = self.seq
        if typ != "status":
            msg["ts"] = self.ts()
            msg["tsync"] = True
        msg.update(body)
        self.line(json.dumps(msg, separators=(",", ":")))

    def event(self, ev, **kw):
        body = {"ev": ev}
        body.update(kw)
        self.emit("event", body)

    def status(self):
        self.emit("status", {"fw": "0.1.0-fake", "online": True, "uptime_s": self.ms // 1000,
                             "sensors": self.sensors, "bat_v": None, "rssi": None, "ip": None, "sim": True,
                             **({"io": self.io} if self.a.role == "armband" else {})})

    def logline(self, text):
        self.line("# " + text)

    def poison(self, i):
        self.line(POISON[i % len(POISON)] % {"dev": self.a.dev, "role": self.a.role})

    # ---- commands -------------------------------------------------------------------------
    def reject(self, name, why):
        self.bad_cmds += 1
        self.logline("bad cmd%s: %s" % (" " + name if name else "", why))

    def command(self, line):
        """One command line, parsed like the firmware's strict parser (lib/core/json_io.cpp parseCommand)."""
        try:
            c = json.loads(line)
        except ValueError:
            c = None
        if not isinstance(c, dict):
            self.reject("", "not a JSON command")
            return
        typ = c.get("type")
        if typ == "cmd":
            name = c.get("cmd")
            if not isinstance(name, str):
                self.reject("", "not a JSON command")
                return
        elif typ == "env":
            name = "env"
        else:
            self.reject("", "not a JSON command")
            return
        v = c.get("v")
        if not isinstance(v, int) or isinstance(v, bool) or v != 1:
            self.reject(name, "v must be 1")
            return
        if name in ("cooling", "cool") and not isinstance(c.get("on"), bool):
            self.reject(name, "on must be true or false")
            return
        ttl = c.get("ttl_s")
        if name == "demo" and (not isinstance(c.get("on"), bool) or (ttl is not None and (
                not isinstance(ttl, int) or isinstance(ttl, bool) or not 60 <= ttl <= 7200))):
            self.reject(name, 'demo needs a bool "on" and an optional "ttl_s" of 60-7200')
            return
        if name == "scn" and c.get("name") not in SCENARIOS:
            self.reject(name, '"name" must be one of %s' % ", ".join(SCENARIOS))
            return
        if name == "fall" and c.get("action") not in ("test", "cancel"):
            self.reject(name, '"action" must be test or cancel')
            return
        if name == "vibrate" and not isinstance(c.get("pattern"), str):
            self.reject(name, 'vibrate needs a string "pattern"')
            return
        tgt = c.get("target")
        if name == "cool" and c["on"] and (not isinstance(tgt, str)
                                           or not 1 <= len(tgt.encode("utf-8", "replace")) <= DEV_ID_MAX_BYTES):
            # firmware: Command::target is char[DEV_ID_MAX = 24], so 1-23 bytes (strlen)
            self.reject(name, 'cool on:true needs a string "target" of 1-%d chars' % DEV_ID_MAX_BYTES)
            return
        if name == "ping":
            self.status()
        elif name == "cooling" and self.a.role == "armband":
            self.cooling = c["on"]
            self.logline("cooling %s" % ("on" if self.cooling else "off"))
        elif name == "env" and self.a.role == "armband":
            self.env = c
        elif name == "profile" and self.a.role == "armband":
            if isinstance(c.get("hr_rest"), (int, float)):
                self.hr_rest = float(c["hr_rest"])
            if isinstance(c.get("age"), (int, float)):
                self.age = float(c["age"])
            if c.get("work") in ("auto", "light", "moderate", "heavy"):
                self.work_override = c["work"]
            self.logline("profile hr_rest=%g age=%g work=%s" % (self.hr_rest, self.age, self.work_override))
        elif name == "vibrate" and self.a.role == "armband":
            if c["pattern"] not in ("caution", "warning", "danger", "test"):
                self.logline("bad vibrate pattern")
                return
            self.event("vibrate", detail=c["pattern"])
        elif name == "demo" and self.a.role == "armband":
            if c["on"]:
                self.demo_on(ttl or DEMO_TTL_DEFAULT_S)
            elif self.demo_until is not None:
                self.demo_off("hub")
        elif name == "scn" and self.a.role == "armband":
            if c["name"] == "clear":
                self.scn = []
            elif c["name"] not in self.scn:
                self.scn.append(c["name"])
            if self.demo_until is None:
                self.demo_on(DEMO_TTL_DEFAULT_S)
            self.event("scn", detail=c["name"])
        elif name == "fall" and self.a.role == "armband":
            if c["action"] == "test":
                self.fall_start("demo")
            else:
                self.fall_cancel("hub")
        elif name == "cool" and self.a.role == "robot":
            if c["on"]:
                if self.mode in ("idle", "returning") or c["target"] != self.target:
                    self.target = c["target"]
                    self.set_mode("going", 60000)
            elif self.mode in ("going", "cooling"):
                self.set_mode("returning", 60000)
            else:
                self.logline("cool off ignored in mode %s" % self.mode)
        else:
            self.logline("unknown cmd %s" % name)

    # ---- demo mode + fall flow ---------------------------------------------------------------
    def demo_on(self, ttl_s):
        if self.demo_until is None:
            self.pre_demo = (self.core, self.core_est)  # the real body comes back when demo ends
        self.demo_until = self.ms + ttl_s * 1000
        self.event("demo", detail="on %d s" % ttl_s)

    def demo_off(self, why):
        self.demo_until, self.scn = None, []
        self.core, self.core_est = self.pre_demo
        self.event("demo", detail="off " + why)

    def fall_start(self, src):
        if self.fall_st != "none" or self.removed:
            self.logline("fall candidate ignored (%s)" % ("flow running" if self.fall_st != "none" else "removed"))
            return
        self.fall_st, self.fall_src = "check", src
        self.fall_until = self.ms + FALL_MS[self.demo_until is not None][0]
        self.event("fall", detail=src)

    def fall_cancel(self, by):
        if self.fall_st in ("check", "countdown"):
            self.event("fall_cancel", detail=by)
        elif self.fall_st == "help":
            self.event("help_clear", detail=by)
        else:
            return
        self.fall_st, self.fall_until = "none", None

    def step_demo_fall(self):
        if self.demo_until is not None and self.ms >= self.demo_until:
            self.demo_off("timeout")
        if self.fall_until is not None and self.ms >= self.fall_until:
            if self.fall_st == "check":  # this fake never moves: still -> countdown
                self.fall_st = "countdown"
                self.fall_until = self.ms + FALL_MS[self.demo_until is not None][1]
            elif self.fall_st == "countdown":
                self.fall_st, self.fall_until = "help", None
                self.event("help", detail=self.fall_src)

    def demo_sim(self):
        """Telemetry fields that come from the virtual worker now (demo on only)."""
        if self.demo_until is None:
            return []
        return ([] if self.sensors["ppg"] else ["hr"]) + ([] if self.sensors["skin"] else ["skin"]) + ["core"]

    def set_mode(self, mode, dur):
        self.mode = mode
        self.mode_until = self.ms + dur if dur else None
        if mode == "idle":
            self.target = None
        self.event("robot_mode", mode=mode, target=self.target)

    # ---- simulation ----------------------------------------------------------------------
    def hour(self):
        return self.hour0 + self.ms / 3600000.0

    def work_level(self, h):
        sc = self.a.scenario
        if self.rest_until is not None and self.ms < self.rest_until:
            return "rest"
        if sc == "rest":
            return "rest"
        if sc == "shade_light":
            return "light"
        if 12.0 <= h < 12.75:
            return "rest"  # lunch
        return "heavy"

    def step_armband(self, dt):
        h = self.hour()
        sc = self.a.scenario
        if sc == "shade_light" and not self.fall_done and h >= 10.25:
            self.fall_done = True
            self.fall_start("tree+rule")  # impact 3.4 g, then still: both candidate sources fire
            self.rest_until = self.ms + 10 * 60000
            self.event("rest_start")
        if self.rest_until is not None and self.ms >= self.rest_until:
            self.rest_until = None
            self.event("rest_end")
        if sc == "removed":
            off = 9.0 <= h < 9.0 + 5 / 60.0
            if off and not self.removed:
                self.removed = True
                self.event("removed")
            elif not off and self.removed:
                self.removed = False
                self.event("worn")
        amb, rh, globe = self.weather.at(h)
        lvl = self.work_level(h)
        if self.work_override != "auto":
            lvl = self.work_override
        env_ok = (self.env is not None and isinstance(self.env.get("ts"), (int, float))
                  and abs(self.ts() - self.env["ts"]) < 120000)
        tw = wet_bulb(amb, rh)
        wbgt_true = 0.7 * tw + 0.2 * globe + 0.1 * amb
        # true physiology (simple first-order model)
        target = 36.9 + WORK_DELTA[lvl] + 0.12 * max(0.0, wbgt_true - 25.0) - (1.8 if self.cooling else 0.0)
        tau = (12.0 if self.cooling or target < self.core else 25.0) * 60.0
        scn = self.scn if self.demo_until is not None else []
        if scn:  # demo scenarios: fast, so they show on stage
            target += (1.0 if "fever" in scn else 0.0) + (0.3 if "dehydrated" in scn else 0.0)
            if "heatstroke" in scn:
                target = max(target, 40.5)
            tau = 60.0
        self.core += (target - self.core) * dt / tau
        hr_true = self.hr_rest + HR_DELTA[lvl] + 25.0 * (self.core - 37.0) + (220 - self.age - 188) * 0.2 + (
            20.0 if "dehydrated" in scn else 0.0)
        skin_true = 33.0 + 0.3 * (amb - 30.0) + 0.5 * (self.core - 37.0) - (1.0 if self.cooling else 0.0)
        self.truth = {"hr": hr_true, "core": self.core, "skin": skin_true}
        # what the armband "measures"
        artifact = (sc == "artifact" and int(self.ms / 30000) % 3 == 0) or (lvl == "heavy" and self.rng.random() < 0.08)
        self.hr_q = max(0.0, min(1.0, (0.35 if artifact else 0.85) + self.rng.gauss(0, 0.05)))
        self.hr_ok = self.hr_q >= 0.6
        self.hr = hr_true + self.rng.gauss(0, 2.0) + (self.rng.gauss(0, 15) if artifact else 0.0)
        if "core" in self.demo_sim():
            self.core_est = self.core  # reported as the virtual worker's core (demo.sim lists "core")
        elif self.hr_ok:
            self.core_est += (self.core + 0.05 - self.core_est) * min(1.0, dt / 240.0)
            self.core_var = max(0.02, self.core_var * 0.97)
        else:
            self.core_var = min(0.5, self.core_var + 0.002 * dt)
        self.skin = skin_true + self.rng.gauss(0, 0.05)
        self.lvl = lvl
        self.amb, self.rh = amb + self.rng.gauss(0, 0.1), rh + self.rng.gauss(0, 0.3)
        if self.sensors["globe"]:
            self.globe, self.wbgt_src = globe, "local"
        elif env_ok and self.env.get("globe") is not None:
            self.globe, self.wbgt_src = self.env["globe"], "site"
        else:
            self.globe, self.wbgt_src = None, "none"
        if not self.sensors["amb"]:
            if env_ok and self.env.get("amb") is not None:
                self.amb, self.rh = self.env["amb"], self.env.get("rh")
                if self.wbgt_src == "local":
                    self.wbgt_src = "site"
            else:
                self.amb = self.rh = None
        if self.globe is not None and self.amb is not None and self.rh is not None:
            self.wbgt = 0.7 * wet_bulb(self.amb, self.rh) + 0.2 * self.globe + 0.1 * self.amb
        else:
            self.wbgt, self.wbgt_src = None, "none"
        self.hi = heat_index(self.amb, self.rh) if self.amb is not None and self.rh is not None else None
        if self.removed:
            self.state = "removed"
        elif self.ms < 60000:
            self.state = "worn"
        else:
            self.state = "resting" if lvl == "rest" else "working"

    def assess(self):
        if self.removed:
            return "ok", [], None
        core = self.core_est
        hr = self.hr if self.has_hr() else self.hr_rest
        psi = 5 * (core - 37.0) / (39.5 - 37.0) + 5 * (hr - self.hr_rest) / (180.0 - self.hr_rest)
        psi = max(0.0, min(10.0, psi))
        lim = WBGT_LIM[self.lvl]
        why = []
        risk = "ok"

        def bump(level, reason):
            nonlocal risk
            if RISK_RANK[level] > RISK_RANK[risk]:
                risk = level
            if reason not in why:
                why.append(reason)

        if psi >= 7:
            bump("danger", "psi")
        elif psi >= 5:
            bump("warning", "psi")
        elif psi >= 3:
            bump("caution", "psi")
        if core >= 38.5:
            bump("danger", "core")
        elif core >= 38.0:
            bump("warning", "core")
        if self.wbgt is not None:
            if self.wbgt > lim + 2:
                bump("warning", "wbgt")
            elif self.wbgt > lim:
                bump("caution", "wbgt")
        if self.hi is not None and self.hi >= 41:
            bump("caution", "hi")
        return risk, why, psi

    def has_hr(self):
        return self.sensors["ppg"] or self.demo_until is not None

    def telemetry_armband(self):
        risk, why, psi = self.assess()
        # Hysteresis: go up at once, go down only after 3 lower readings in a row (6 s).
        if self.risk is not None and RISK_RANK[risk] < RISK_RANK[self.risk]:
            self.down = getattr(self, "down", 0) + 1
            if self.down < 3:
                risk = self.risk
                why = getattr(self, "last_why", why)
        else:
            self.down = 0
        self.last_why = why
        if risk != self.risk:
            if self.risk is not None:
                self.event("risk_change", risk=risk, prev=self.risk, detail="psi %.1f core %.2f" % (psi or 0,
                                                                                                    self.core_est))
                if RISK_RANK[risk] > RISK_RANK[self.risk] and risk != "caution":
                    self.event("vibrate", detail=risk)
            self.risk = risk
        on = not self.removed
        hr_on = on and self.has_hr()
        skin_on = on and (self.sensors["skin"] or self.demo_until is not None)
        body = {
            "hr": r1(self.hr, 1) if hr_on else None, "hr_q": r1(self.hr_q) if hr_on else 0.0,
            "hr_ok": self.hr_ok and hr_on,
            "skin": r1(self.skin) if skin_on else None,
            "core": r1(self.core_est), "core_var": r1(self.core_var, 3),
            "psi": r1(psi, 1),
            "act": r1(ENMO[self.lvl] + abs(self.rng.gauss(0, 0.005)), 3), "act_lvl": self.lvl,
            # task: experimental label like the firmware (null when the band is off the arm); check: no sensor flags
            "task": None if self.removed else {"rest": "still", "heavy": "fast"}.get(self.lvl, "walking"),
            "check": [],
            "acc": [r1(self.rng.gauss(0, 0.01), 3), r1(self.rng.gauss(0, 0.01), 3), r1(1 + self.rng.gauss(0, 0.01), 3)],
            "amb": r1(self.amb, 1), "rh": r1(self.rh, 1), "hi": r1(self.hi, 1),
            "globe": r1(self.globe, 1), "wbgt": r1(self.wbgt, 1), "wbgt_src": self.wbgt_src,
            "wbgt_lim": WBGT_LIM[self.lvl],
            "risk": risk, "why": why, "state": self.state, "cooling": self.cooling,
            "bat_v": None, "rssi": None, "sensors": self.sensors,
            "demo": None if self.demo_until is None else {
                "left_s": max(0, (self.demo_until - self.ms) // 1000), "sim": self.demo_sim(), "scn": list(self.scn)},
            "fall_st": self.fall_st,
            "fall_left_s": None if self.fall_until is None else max(0, -(-(self.fall_until - self.ms) // 1000)),
        }
        if self.a.truth:
            body["_truth"] = {k: r1(v, 2) for k, v in self.truth.items()}
        self.emit("telemetry", body)

    def step_robot(self):
        if self.mode_until is not None and self.ms >= self.mode_until:
            if self.mode == "going":
                self.set_mode("cooling", 0)
            elif self.mode == "returning":
                self.set_mode("idle", 0)

    def telemetry_robot(self):
        amb, rh, globe = self.weather.at(self.hour())
        amb += self.rng.gauss(0, 0.1)
        if not self.sensors["amb"]:
            amb = rh = None
        if not self.sensors["globe"]:
            globe = None
        wbgt = 0.7 * wet_bulb(amb, rh) + 0.2 * globe + 0.1 * amb if amb is not None and globe is not None else None
        self.emit("telemetry", {
            "amb": r1(amb, 1), "rh": r1(rh, 1), "hi": r1(heat_index(amb, rh), 1) if amb is not None else None,
            "globe": r1(globe, 1), "wbgt": r1(wbgt, 1), "mode": self.mode, "target": self.target,
            "fan": 100 if self.mode == "cooling" else 0, "bat_v": None, "rssi": None, "sensors": self.sensors})

    def boot(self):
        self.logline("fake_device %s role=%s scenario=%s speed=%g%s" % (
            self.a.dev, self.a.role, self.a.scenario, self.a.speed,
            " (--body %s ignored: simple fake model)" % self.a.body if self.a.body else ""))
        self.status()
        self.event("boot", detail="fw 0.1.0-fake sensors " + ",".join(k for k, v in self.sensors.items() if v))
        if self.a.poison:
            for i in range(len(POISON)):
                self.poison(i)

    def step(self, step_ms=1000):
        """Advance one step of simulated time (commands are handled by the caller first)."""
        if self.a.role == "armband":
            self.step_demo_fall()
            self.step_armband(step_ms / 1000.0)
            if self.ms % 2000 == 0:
                self.telemetry_armband()
        else:
            self.step_robot()
            if self.ms % 2000 == 0:
                self.telemetry_robot()
        if self.ms % 30000 == 0 and self.ms > 0:
            self.status()
        if self.a.poison and self.ms % 60000 == 1000:
            self.poison(self.ms // 60000)
        self.ms += step_ms


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Python stand-in for the C++ PC simulator (hub tests only)")
    p.add_argument("--role", choices=["armband", "robot"], required=True)
    p.add_argument("--dev", required=True)
    p.add_argument("--scenario", default="full_shift")
    p.add_argument("--speed", type=float, default=60)
    p.add_argument("--start", default="2026-12-16T08:00:00+07:00")
    p.add_argument("--duration-min", type=float, default=240)
    p.add_argument("--seed", type=int, default=None)
    p.add_argument("--sensors", default=None)
    p.add_argument("--hr-rest", type=float, default=68)
    p.add_argument("--age", type=float, default=32)
    p.add_argument("--truth", action="store_true")
    p.add_argument("--poison", action="store_true", help="also write hostile lines (hub robustness test)")
    p.add_argument("--body", choices=["jos3", "simple"], default=None,
                   help="accepted like the C++ simulator's --body; this fake always uses its own simple model")
    p.add_argument("--silent", default="", metavar="M-M[,M-M]",
                   help="send nothing in these windows (minutes after start), still obey commands")
    a = p.parse_args(argv)
    a.poison = a.poison or os.environ.get("SAFEDOR_FAKE_POISON") == "1"
    return a


def main():
    a = parse_args()

    cmds = queue.Queue()

    def reader():
        try:
            for line in sys.stdin:
                cmds.put(line)
        except (OSError, ValueError):
            pass

    threading.Thread(target=reader, daemon=True).start()
    d = Device(a)
    d.boot()
    end_ms = int(a.duration_min * 60000)
    step = 1000
    real0 = time.perf_counter()
    try:
        while d.ms < end_ms:
            while True:
                try:
                    d.command(cmds.get_nowait())
                except queue.Empty:
                    break
            d.step(step)
            if a.speed > 0:
                wait = real0 + d.ms / 1000.0 / a.speed - time.perf_counter()
                if wait > 0:
                    time.sleep(wait)
    except (OSError, KeyboardInterrupt):  # reader went away (broken pipe) or Ctrl+C
        try:
            sys.stdout = open(os.devnull, "w")
        except OSError:
            pass
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
