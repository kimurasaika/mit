#!/usr/bin/env python3
"""Tests for tools/band_calibrate.py and the hub's calib command check (standard library only).

  python -I -B tools/test_band_calibrate.py                     (from armband-system/hub)
  python -I -B -m unittest discover -s tools -p test_band_calibrate.py

No hardware, no network, no real port: the flows run against a fake band on a fake clock, the hub transport
against a fake URL opener, the serial transport against a fake pyserial object.
"""
import importlib.util
import io
import json
import os
import queue
import sys
import time
import unittest
import urllib.error
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
HUB_DIR = os.path.dirname(HERE)
sys.dont_write_bytecode = True  # leave no __pycache__ in the project
sys.path.insert(0, HERE)
import band_calibrate as bc  # noqa: E402

DEFAULT_OK = {"stand": "stand ok 5.0 s", "sit": "sit ok 5.0 s 34 deg from stand",
              "lie": "lie ok 5.0 s 88 deg from stand", "rest_hr": "rest_hr ok 64 bpm 41/60 s",
              "shade": "shade ok 820 mV", "sun": "sun ok 2140 mV on 1612 off 1348"}
TILT = {"stand": 3, "sit": 35, "lie": 87}


def load_hub():
    spec = importlib.util.spec_from_file_location("safedor_hub_calibtest", os.path.join(HUB_DIR, "hub.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeBand:
    """Band + transport stand-in: answers calib / ping like the contract says, telemetry every 2 s with the pose of
    the person (set by ScriptUi when it says "go"). Time only moves inside poll() (and Ui sleeps)."""
    kind = "fake"

    def __init__(self, clock, outcomes=None, poses=None, stored=None, dev="arm-01", silent=False, refuse=False,
                 status_calib=True, wizard=None):
        self.clock, self.dev = clock, dev
        self.outcomes = {k: list(v) for k, v in (outcomes or {}).items()}
        self.poses = poses or {}  # person's pose -> (reported pose, tilt)
        self.stored = list(stored or [])
        self.silent, self.refuse, self.status_has_calib = silent, refuse, status_calib
        self.wizard = wizard or ["wizard start", "stand start 5 s", "stand ok 5.0 s", "sit start 5 s",
                                 "sit ok 5.0 s 34 deg from stand", "lie start 5 s", "lie ok 5.0 s 88 deg from stand",
                                 "wizard done"]
        self.person = None
        self.sent = []
        self.pending = []
        self.next_tel = clock.t + 2.0

    def _emit(self, delay, msg):
        self.pending.append((self.clock.t + delay, msg))

    def _event(self, delay, detail):
        self._emit(delay, {"v": 1, "type": "event", "dev": self.dev, "ev": "calib", "detail": detail})

    def send(self, cmd):
        self.sent.append(dict(cmd))
        if self.silent:
            return
        if cmd.get("cmd") == "ping":
            st = {"v": 1, "type": "status", "dev": self.dev, "role": "armband", "online": True}
            if self.status_has_calib:
                st["calib"] = [x for x in bc.CAPTURE_ITEMS if x in self.stored]
            self._emit(0.3, st)
            return
        if cmd.get("cmd") != "calib":
            return
        item = cmd["pose"]
        if self.refuse:
            self._emit(0.05, {"type": "log", "text": "# bad cmd calib: pose"})
            return
        if item in bc.CAPTURE_ITEMS:
            outs = self.outcomes.get(item)
            out = outs.pop(0) if outs else "ok"
            if out is None:  # no answer this time
                return
            n = bc.CAPTURE_S[item]
            self._event(0.2, "%s start %d s" % (item, n))
            if out == "ok":
                detail = DEFAULT_OK[item]
            elif out.startswith("fail"):
                detail = "%s %s" % (item, out)
            else:
                detail = out
            if detail.split()[1] == "ok" and item not in self.stored:
                self.stored.append(item)
            self._event(0.2 + n, detail)
        elif item == "show":
            self._event(0.2, "show " + (" ".join(x for x in bc.CAPTURE_ITEMS if x in self.stored) or "none"))
        elif item == "clear":
            self.stored = []
            self._event(0.2, "clear ok")
        elif item == "wizard":
            for i, d in enumerate(self.wizard):
                self._event(0.5 + 3.0 * i, d)

    def _telemetry(self):
        p = self.person
        rep, tilt = self.poses.get(p, (p if p in bc.POSES and p in self.stored else None, TILT.get(p)))
        return {"v": 1, "type": "telemetry", "dev": self.dev, "role": "armband", "pose": rep,
                "tilt": tilt if rep is not None else None}

    def poll(self, timeout):
        end = self.clock.t + timeout
        first = min([t for t, _ in self.pending] + [self.next_tel])
        if first > end:
            self.clock.t = end
            return []
        self.clock.t = max(self.clock.t, first)
        out = [m for t, m in self.pending if t <= self.clock.t]
        self.pending = [(t, m) for t, m in self.pending if t > self.clock.t]
        if self.next_tel <= self.clock.t:
            out.append(self._telemetry())
            self.next_tel += 2.0
        return out

    def drain(self):
        self.pending = [(t, m) for t, m in self.pending if t > self.clock.t]

    def cached_calib(self):
        return None

    def recent_logs(self):
        return []

    def close(self):
        pass

    def calib_sent(self):
        return [c["pose"] for c in self.sent if c.get("cmd") == "calib"]


class ScriptUi(bc.Ui):
    """The person: obeys every prompt (sets band.person) unless `answers` says skip / quit for that key."""

    def __init__(self, band, answers=None, confirms=None):
        super().__init__(yes=False, out=io.StringIO())
        self.band = band
        self.answers = {k: list(v) for k, v in (answers or {}).items()}
        self.confirms = list(confirms or [])
        self.keys = []

    def ready(self, text, key=None):
        self.say(text)
        self.keys.append(key)
        acts = self.answers.get(key)
        act = acts.pop(0) if acts else "go"
        if act == "go":
            self.band.person = key
        return act

    def confirm(self, question, default=False):
        self.say(question)
        return self.confirms.pop(0) if self.confirms else default

    @property
    def text(self):
        return self.out.getvalue()


def run_main(argv, band=None, ui=None, clock=None, **band_kw):
    clock = clock or FakeClock()
    band = band or FakeBand(clock, **band_kw)
    ui = ui or ScriptUi(band)
    code = bc.main(argv, transport=band, ui=ui, clock=clock)
    return code, band, ui, clock


# --------------------------------------------------------------------------------------------
class HubCheckCmdTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.hub = load_hub()

    def test_same_items_and_known(self):
        self.assertEqual(self.hub.CALIB_ITEMS, bc.CALIB_ITEMS)
        self.assertIn("calib", self.hub.KNOWN_CMDS)

    def test_every_built_cmd_passes(self):
        for item in bc.CALIB_ITEMS:
            cmd = bc.build_cmd(item)
            self.assertIsNone(self.hub.check_cmd("calib", cmd), item)

    def test_bad_pose_refused(self):
        base = {"v": 1, "type": "cmd", "cmd": "calib"}
        for bad in ({}, {"pose": "jump"}, {"pose": "STAND"}, {"pose": ["stand"]}, {"pose": 1}, {"pose": None},
                    {"pose": True}, {"pose": ""}, {"name": "stand"}):
            err = self.hub.check_cmd("calib", dict(base, **bad))
            self.assertIsNotNone(err, bad)
            self.assertIn("calib needs \"pose\"", err)
        self.assertIsNotNone(self.hub.check_cmd("calib", {"cmd": "calib", "pose": "stand"}))  # no v / type

    def test_hub_body_matches_manual_cmd_shape(self):
        # what manual_cmd builds from the body: {"v":1,"type":"cmd"} + body minus dev / v / type
        body = bc.hub_body("arm-01", bc.build_cmd("sit"))
        self.assertEqual(body, {"dev": "arm-01", "cmd": "calib", "pose": "sit"})
        cmd = {"v": 1, "type": "cmd"}
        cmd.update({k: v for k, v in body.items() if k not in ("dev", "v", "type")})
        self.assertEqual(cmd, bc.build_cmd("sit"))
        self.assertIsNone(self.hub.check_cmd(body["cmd"], cmd))


class PureTest(unittest.TestCase):
    def test_build_cmd(self):
        self.assertEqual(bc.build_cmd("rest_hr"), {"v": 1, "type": "cmd", "cmd": "calib", "pose": "rest_hr"})
        for bad in ("jump", "", None, "Stand"):
            with self.assertRaises(ValueError):
                bc.build_cmd(bad)

    def test_parse_steps(self):
        self.assertEqual(bc.parse_steps("stand,sit,lie"), ["stand", "sit", "lie"])
        self.assertEqual(bc.parse_steps(" Stand , SIT,,sit, rest_hr "), ["stand", "sit", "rest_hr"])
        for bad in ("", " , ", "stand,jump", "show", "wizard", "clear"):
            with self.assertRaises(ValueError):
                bc.parse_steps(bad)

    def test_parse_detail_captures(self):
        p = bc.parse_detail("stand start 5 s")
        self.assertEqual((p["item"], p["kind"], p["secs"]), ("stand", "start", 5))
        self.assertEqual(bc.parse_detail("rest_hr start 60 s")["secs"], 60)
        p = bc.parse_detail("stand ok 5.0 s")
        self.assertEqual((p["kind"], p["secs"], p["unsaved"]), ("ok", 5.0, False))
        self.assertNotIn("close_to", p)
        p = bc.parse_detail("sit ok 5.0 s 34 deg from stand")
        self.assertEqual((p["secs"], p["deg"], p["ref"]), (5.0, 34, "stand"))
        p = bc.parse_detail("lie ok 5.0 s 88 deg from stand close to sit 7 deg unsaved")
        self.assertEqual((p["deg"], p["close_to"], p["close_deg"], p["unsaved"]), (88, "sit", 7, True))
        p = bc.parse_detail("stand ok 5.0 s close to sit 4 deg")
        self.assertEqual((p["close_to"], p["close_deg"]), ("sit", 4))
        self.assertNotIn("deg", p)
        p = bc.parse_detail("rest_hr ok 64 bpm 41/60 s")
        self.assertEqual((p["bpm"], p["hr_good"], p["hr_total"]), (64, 41, 60))
        self.assertNotIn("secs", p)
        self.assertEqual(bc.parse_detail("shade ok 820 mV")["mv"], 820)
        p = bc.parse_detail("sun ok 2140 mV")
        self.assertEqual((p["mv"], p.get("sun_on")), (2140, None))
        p = bc.parse_detail("sun ok 2140 mV on 1612 off 1348")
        self.assertEqual((p["mv"], p["sun_on"], p["sun_off"]), (2140, 1612, 1348))

    def test_parse_detail_fail_and_others(self):
        for d, reason in (("stand fail moving", "moving"), ("sit fail bad g", "bad g"), ("lie fail no imu", "no imu"),
                          ("rest_hr fail no hr", "no hr"), ("sun fail close to shade 120 mV", "close to shade 120 mV"),
                          ("stand fail", "")):
            p = bc.parse_detail(d)
            self.assertEqual((p["kind"], p["reason"]), ("fail", reason), d)
        self.assertEqual(bc.parse_detail("clear ok")["kind"], "ok")
        self.assertTrue(bc.parse_detail("clear ok unsaved")["unsaved"])
        p = bc.parse_detail("rest_hr fail no hr 12/60 s")
        self.assertEqual((p["kind"], p["reason"]), ("fail", "no hr 12/60 s"))
        self.assertEqual(bc.parse_detail("show stand sit lie rest_hr")["names"], ["stand", "sit", "lie", "rest_hr"])
        self.assertEqual(bc.parse_detail("show none")["names"], [])
        self.assertEqual(bc.parse_detail("show")["names"], [])
        self.assertEqual(bc.parse_detail("wizard start")["kind"], "start")
        self.assertEqual(bc.parse_detail("wizard done")["kind"], "done")
        p = bc.parse_detail("wizard fail sit moving")
        self.assertEqual((p["kind"], p["step"], p["reason"]), ("fail", "sit", "moving"))
        p = bc.parse_detail("wizard fail busy")
        self.assertEqual((p["step"], p["reason"]), (None, "busy"))
        p = bc.parse_detail("wizard abort button")
        self.assertEqual((p["kind"], p["reason"]), ("abort", "button"))
        self.assertEqual(bc.parse_detail("stand weird thing")["kind"], "other")
        for bad in (None, "", "   ", 5, ["stand ok"]):
            self.assertIsNone(bc.parse_detail(bad))

    def test_calib_event(self):
        ev = {"v": 1, "type": "event", "dev": "arm-01", "ev": "calib", "detail": "stand ok 5.0 s"}
        self.assertEqual(bc.calib_event(ev)["kind"], "ok")
        self.assertEqual(bc.calib_event(ev, "arm-01")["item"], "stand")
        self.assertIsNone(bc.calib_event(ev, "arm-02"))
        self.assertIsNone(bc.calib_event(dict(ev, ev="risk_change")))
        self.assertIsNone(bc.calib_event(dict(ev, type="telemetry")))
        self.assertIsNone(bc.calib_event(dict(ev, detail=None)))
        self.assertIsNone(bc.calib_event("stand ok"))

    def test_refusal_hints_retry(self):
        self.assertTrue(bc.is_refusal("# bad cmd calib: pose must be one of ..."))
        self.assertTrue(bc.is_refusal("# unknown cmd calib"))
        self.assertFalse(bc.is_refusal("# unknown cmd calibrate"))
        self.assertFalse(bc.is_refusal("# bad cmd vibrate: pattern"))
        self.assertFalse(bc.is_refusal("# calib stand start"))
        self.assertFalse(bc.is_refusal(None))
        self.assertIn("still", bc.fail_hint("moving"))
        self.assertIn("lamp", bc.fail_hint("close to shade 120 mV"))
        self.assertIn("cover", bc.fail_hint("close to sun 1900 mV"))
        self.assertIn("still", bc.fail_hint("no hr 12/60 s"))
        self.assertIn("range", bc.fail_hint("hr range 190 bpm"))
        self.assertEqual(bc.fail_hint("martian"), "")
        self.assertFalse(bc.retryable({"reason": "no imu"}))
        self.assertFalse(bc.retryable({"reason": "no light"}))
        self.assertTrue(bc.retryable({"reason": "moving"}))
        self.assertTrue(bc.retryable(None))

    def test_telemetry_and_status_fields(self):
        self.assertEqual(bc.pose_of({"pose": "sit"}), "sit")
        self.assertIsNone(bc.pose_of({"pose": None}))
        self.assertIsNone(bc.pose_of({"pose": 3}))
        self.assertIsNone(bc.pose_of({}))
        self.assertEqual(bc.tilt_of({"tilt": 12}), 12)
        self.assertEqual(bc.tilt_of({"tilt": 11.6}), 12)
        for bad in ({"tilt": None}, {"tilt": True}, {"tilt": "12"}, {}, None):
            self.assertIsNone(bc.tilt_of(bad))
        self.assertEqual(bc.status_calib({"calib": ["stand", "sit", 3]}), ["stand", "sit"])
        self.assertEqual(bc.status_calib({"calib": []}), [])
        self.assertIsNone(bc.status_calib({"online": True}))
        self.assertIsNone(bc.status_calib({"calib": "stand"}))
        self.assertIsNone(bc.status_calib(None))

    def test_majority_median(self):
        self.assertEqual(bc.majority([]), (None, 0))
        self.assertEqual(bc.majority(["sit", "sit", "stand"]), ("sit", 2))
        self.assertEqual(bc.majority(["sit", "stand"]), ("stand", 1))  # tie: the latest
        self.assertEqual(bc.majority([None, None, "sit"]), (None, 2))
        self.assertIsNone(bc.median([]))
        self.assertEqual(bc.median([12, 3, 40]), 12)
        self.assertEqual(bc.median([10, 13]), 12)  # 11.5 rounds to even

    def test_summarize_and_format_check(self):
        r = bc.summarize_check("sit", [("sit", 30), ("sit", 34), ("stand", 2)])
        self.assertEqual((r["detected"], r["votes"], r["total"], r["tilt"], r["match"]), ("sit", 2, 3, 32, True))
        self.assertEqual(bc.format_check(r), "now sit: detected sit (2/3), tilt 32 deg")
        r = bc.summarize_check("lie", [("sit", 40), ("sit", 41), ("lie", 85)])
        self.assertFalse(r["match"])
        self.assertIn("MISMATCH (asked for lie)", bc.format_check(r))
        r = bc.summarize_check("stand", [("unknown", None)] * 3)
        self.assertIn("detected unknown (3/3), tilt n/a  <-- MISMATCH", bc.format_check(r))
        r = bc.summarize_check("stand", [(None, None), (None, None)])
        self.assertIn("pose null", bc.format_check(r))
        self.assertIn("MISMATCH", bc.format_check(r))
        r = bc.summarize_check("stand", [])
        self.assertFalse(r["match"])
        self.assertIn("NO DATA", bc.format_check(r))

    def test_pick_armband(self):
        def st(**devs):
            return {"devices": {d: {"role": r, "online": on} for d, (r, on) in devs.items()}}
        one = st(**{"arm-01": ("armband", True), "robot-01": ("robot", True)})
        self.assertEqual(bc.pick_armband(one), ("arm-01", None))
        self.assertEqual(bc.pick_armband(st(**{"arm-07": (None, False)}))[0], "arm-07")  # role unknown, arm- id
        self.assertEqual(bc.pick_armband(st(**{"band-x": ("armband", True)}))[0], "band-x")
        dev, note = bc.pick_armband(st(**{"robot-01": ("robot", True)}))
        self.assertIsNone(dev)
        self.assertIn("no armband", note)
        dev, note = bc.pick_armband(st(**{"arm-02": ("armband", True), "arm-03": ("armband", True)}))
        self.assertIsNone(dev)
        self.assertIn("--dev", note)
        self.assertIn("arm-02 (online)", note)
        self.assertIn("arm-03 (online)", note)
        dev, note = bc.pick_armband(st(**{"arm-02": ("armband", False), "arm-03": ("armband", True)}))
        self.assertEqual(dev, "arm-03")
        self.assertIn("only armband online", note)
        self.assertEqual(bc.pick_armband(one, "arm-01"), ("arm-01", None))
        dev, note = bc.pick_armband(one, "arm-09")
        self.assertEqual(dev, "arm-09")
        self.assertIn("not seen", note)
        self.assertIsNone(bc.pick_armband(None)[0])
        self.assertIsNone(bc.pick_armband({"devices": None})[0])

    def test_format_result(self):
        p = bc.parse_detail("sit ok 5.0 s 9 deg from stand close to stand 9 deg unsaved")
        lines = bc.format_result("sit", "ok", p)
        self.assertEqual(lines[0], "  sit: OK, 9 deg from stand, 5 s")
        self.assertTrue(any("WARNING: only 9 deg from stand" in x for x in lines))
        self.assertTrue(any("RAM only" in x for x in lines))
        lines = bc.format_result("rest_hr", "ok", bc.parse_detail("rest_hr ok 64 bpm 41/60 s"))
        self.assertEqual(lines, ["  rest_hr: OK, resting HR 64 bpm, trusted 41 of 60 s"])
        self.assertTrue(any("calibrate shade" in x for x in bc.format_result("sun", "ok",
                                                                             bc.parse_detail("sun ok 2140 mV"))))
        self.assertEqual(len(bc.format_result("sun", "ok", bc.parse_detail("sun ok 2140 mV on 1612 off 1348"))), 1)
        self.assertEqual(bc.format_result("stand", "fail", {"reason": "moving"}),
                         ["  stand: FAILED (moving): keep still for the whole capture"])
        self.assertIn("within 20 s", bc.format_result("stand", "timeout", None, 20)[0])
        self.assertIn("refused", bc.format_result("stand", "refused", {"reason": "bad cmd calib: x"})[0])


# --------------------------------------------------------------------------------------------
class FlowTest(unittest.TestCase):
    def test_default_flow_all_ok_with_live_check(self):
        code, band, ui, _ = run_main(["--steps", "stand,sit,lie"])
        self.assertEqual(code, 0, ui.text)
        self.assertEqual(band.calib_sent(), ["stand", "sit", "lie"])
        self.assertEqual(band.sent[3], {"v": 1, "type": "cmd", "cmd": "ping"})
        self.assertEqual(ui.keys, ["stand", "sit", "lie", "stand", "sit", "lie"])
        t = ui.text
        self.assertIn("capturing 5 s", t)
        self.assertIn("sit: OK, 34 deg from stand, 5 s", t)
        self.assertIn("now stand: detected stand (3/3), tilt 3 deg", t)
        self.assertIn("now lie: detected lie (3/3), tilt 87 deg", t)
        self.assertIn("live check: 3 of 3 poses detected as asked", t)
        self.assertNotIn("MISMATCH", t)
        for c in band.sent:
            self.assertIsNone(load_hub_cached().check_cmd(c["cmd"], c), c)

    def test_retry_then_ok(self):
        code, band, ui, _ = run_main(["--steps", "stand,sit", "--no-check"], outcomes={"sit": ["fail moving"]})
        self.assertEqual(code, 0, ui.text)
        self.assertEqual(band.calib_sent(), ["stand", "sit", "sit"])
        self.assertIn("sit: FAILED (moving): keep still", ui.text)
        self.assertIn("Try sit again? (retry 1 of 2)", ui.text)
        self.assertIn("SIT (retry 1)", ui.text)

    def test_retries_run_out(self):
        code, band, ui, _ = run_main(["--steps", "lie", "--no-check"], outcomes={"lie": ["fail moving"] * 5})
        self.assertEqual(code, 1)
        self.assertEqual(band.calib_sent(), ["lie"] * 3)
        self.assertIn("lie      FAILED  moving", ui.text)
        code, band, ui, _ = run_main(["--steps", "lie", "--no-check", "--retries", "0"],
                                     outcomes={"lie": ["fail moving"] * 5})
        self.assertEqual((code, band.calib_sent()), (1, ["lie"]))

    def test_retry_declined(self):
        clock = FakeClock()
        band = FakeBand(clock, outcomes={"stand": ["fail removed"]})
        ui = ScriptUi(band, confirms=[False])
        code, band, ui, _ = run_main(["--steps", "stand", "--no-check"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.calib_sent()), (1, ["stand"]))
        self.assertIn("strap it on the upper arm", ui.text)

    def test_no_retry_when_hardware_missing(self):
        code, band, ui, _ = run_main(["--steps", "stand,rest_hr,shade", "--no-check"],
                                     outcomes={"stand": ["fail no imu"], "rest_hr": ["fail no ppg"],
                                               "shade": ["fail no light"]})
        self.assertEqual(code, 1)
        self.assertEqual(band.calib_sent(), ["stand", "rest_hr", "shade"])

    def test_silent_band_times_out(self):
        code, band, ui, clock = run_main(["--steps", "stand", "--no-check", "--retries", "0"], silent=True)
        self.assertEqual(code, 1)
        self.assertIn("no answer from the band within 20 s", ui.text)
        self.assertLess(clock.t - 1000.0, 30)

    def test_lost_answer_then_retry(self):
        code, band, ui, _ = run_main(["--steps", "sun", "--no-check"], outcomes={"sun": [None]})
        self.assertEqual(code, 0, ui.text)
        self.assertEqual(band.calib_sent(), ["sun", "sun"])
        self.assertIn("sun threshold on 1612 / off 1348 mV", ui.text)
        self.assertIn("note: the sun thresholds need shade too", ui.text)

    def test_refused_stops_the_run(self):
        code, band, ui, _ = run_main(["--steps", "stand,sit,lie"], refuse=True)
        self.assertEqual(code, 1)
        self.assertEqual(band.calib_sent(), ["stand"])
        self.assertIn("refused the command (bad cmd calib: pose)", ui.text)
        self.assertIn("sit      NOT RUN", ui.text)
        self.assertNotIn({"v": 1, "type": "cmd", "cmd": "ping"}, band.sent)  # no live check

    def test_close_and_unsaved_warnings(self):
        code, band, ui, _ = run_main(["--steps", "stand,sit", "--no-check"],
                                     outcomes={"sit": ["sit ok 5.0 s 9 deg from stand close to stand 9 deg unsaved"]})
        self.assertEqual(code, 0)
        self.assertIn("WARNING: only 9 deg from stand", ui.text)
        self.assertIn("RAM only", ui.text)

    def test_rest_hr_progress(self):
        code, band, ui, _ = run_main(["--steps", "rest_hr", "--no-check"])
        self.assertEqual(code, 0)
        self.assertIn("capturing 60 s", ui.text)
        self.assertIn("s left", ui.text)
        self.assertIn("rest_hr: OK, resting HR 64 bpm, trusted 41 of 60 s", ui.text)

    def test_live_check_mismatch_marked(self):
        code, band, ui, _ = run_main(["--steps", "stand,sit,lie"], poses={"lie": ("sit", 40)})
        self.assertEqual(code, 0)  # the steps were ok; the check only reports
        self.assertIn("now lie: detected sit (3/3), tilt 40 deg  <-- MISMATCH (asked for lie)", ui.text)
        self.assertIn("live check: 2 of 3 poses detected as asked", ui.text)

    def test_live_check_uses_stored_poses(self):
        code, band, ui, _ = run_main(["--steps", "sit"], stored=["stand"])
        self.assertEqual(code, 0)
        self.assertEqual(ui.keys, ["sit", "stand", "sit"])  # stand was stored before: checked too
        self.assertIn("note: the band measures sit / lie from the stand pose", ui.text)

    def test_skip_and_quit(self):
        clock = FakeClock()
        band = FakeBand(clock)
        ui = ScriptUi(band, answers={"sit": ["skip"]})
        code, band, ui, _ = run_main(["--steps", "stand,sit,lie", "--no-check"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.calib_sent()), (1, ["stand", "lie"]))
        self.assertIn("sit      SKIPPED", ui.text)
        clock = FakeClock()
        band = FakeBand(clock)
        ui = ScriptUi(band, answers={"sit": ["quit"]})
        code, band, ui, _ = run_main(["--steps", "stand,sit,lie", "--no-check"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.calib_sent()), (1, ["stand"]))
        self.assertIn("lie      NOT RUN", ui.text)

    def test_yes_mode_countdown(self):
        clock = FakeClock()
        band = FakeBand(clock)
        out = io.StringIO()
        ui = bc.Ui(yes=True, out=out, inp=lambda _p: self.fail("--yes must not prompt"), sleep=clock.sleep)
        code, band, ui, _ = run_main(["--yes", "--steps", "stand,sit,lie", "--no-check"], band=band, ui=ui,
                                     clock=clock)
        self.assertEqual(code, 0, out.getvalue())
        self.assertEqual(out.getvalue().count("3..."), 3)

    def test_check_only(self):
        code, band, ui, _ = run_main(["--check-only"], stored=["stand", "sit", "rest_hr"])
        self.assertEqual(code, 0, ui.text)
        self.assertEqual(ui.keys, ["stand", "sit"])
        self.assertEqual(band.calib_sent(), [])
        code, band, ui, _ = run_main(["--check-only"], stored=["stand", "sit"], poses={"sit": ("stand", 4)})
        self.assertEqual(code, 1)
        code, band, ui, _ = run_main(["--check-only"], stored=[])
        self.assertEqual(code, 1)
        self.assertIn("no pose calibrated", ui.text)
        # status without "calib" (older firmware): check all three poses
        code, band, ui, _ = run_main(["--check-only"], stored=["stand", "sit", "lie"], status_calib=False)
        self.assertEqual((code, ui.keys), (0, ["stand", "sit", "lie"]))

    def test_show(self):
        code, band, ui, _ = run_main(["--show"], stored=["stand", "sit", "lie", "rest_hr"])
        self.assertEqual(code, 0)
        self.assertEqual(band.calib_sent(), ["show"])
        self.assertIn("band has: stand sit lie rest_hr", ui.text)
        self.assertIn("status calib: [stand, sit, lie, rest_hr]", ui.text)
        self.assertIn("not calibrated: shade, sun", ui.text)
        code, band, ui, _ = run_main(["--show"])
        self.assertIn("band has: nothing", ui.text)
        code, band, ui, _ = run_main(["--show"], silent=True)
        self.assertEqual(code, 1)
        self.assertIn("no answer to calib show", ui.text)

    def test_clear(self):
        clock = FakeClock()
        band = FakeBand(clock, stored=["stand"])
        ui = ScriptUi(band, confirms=[False])
        code, band, ui, _ = run_main(["--clear"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.sent, band.stored), (1, [], ["stand"]))
        clock = FakeClock()
        band = FakeBand(clock, stored=["stand"])
        ui = ScriptUi(band, confirms=[True])
        code, band, ui, _ = run_main(["--clear"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.calib_sent(), band.stored), (0, ["clear"], []))
        clock = FakeClock()
        band = FakeBand(clock, stored=["stand"])
        ui = bc.Ui(yes=True, out=io.StringIO(), inp=lambda _p: self.fail("--yes must not prompt"))
        code, band, ui, _ = run_main(["--clear", "--yes"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.stored), (0, []))

    def test_band_wizard(self):
        code, band, ui, _ = run_main(["--band-wizard"])
        self.assertEqual(code, 0, ui.text)
        self.assertEqual(band.calib_sent(), ["wizard"])
        self.assertIn("band: wizard start", ui.text)
        self.assertIn("sit: OK, 34 deg from stand", ui.text)
        self.assertIn("band: wizard done", ui.text)
        code, band, ui, _ = run_main(["--band-wizard"], wizard=["wizard start", "stand start 5 s",
                                                                 "stand fail moving", "wizard fail stand moving"])
        self.assertEqual(code, 1)
        self.assertIn("wizard FAILED at stand (moving): keep still", ui.text)
        code, band, ui, _ = run_main(["--band-wizard"], wizard=["wizard start", "wizard abort button"])
        self.assertEqual(code, 1)
        self.assertIn("wizard aborted (button)", ui.text)
        code, band, ui, clock = run_main(["--band-wizard"], silent=True)
        self.assertEqual(code, 1)
        self.assertIn("no calib event for 180 s", ui.text)

    def test_ctrl_c_during_capture_sends_cancel(self):
        clock = FakeClock()
        band = FakeBand(clock)
        real_poll = band.poll

        def poll(timeout):
            out = real_poll(timeout)
            if any(bc.calib_event(m) and bc.calib_event(m)["kind"] == "start" for m in out):
                raise KeyboardInterrupt
            return out
        band.poll = poll
        code, band, ui, _ = run_main(["--steps", "stand"], band=band, clock=clock)
        self.assertEqual(code, 130)
        self.assertEqual(band.calib_sent(), ["stand", "cancel"])
        self.assertIn("sent calib cancel", ui.text)

    def test_ctrl_c_at_prompt_sends_nothing(self):
        clock = FakeClock()
        band = FakeBand(clock)
        ui = bc.Ui(out=io.StringIO(), inp=mock.Mock(side_effect=KeyboardInterrupt))
        code, band, ui, _ = run_main(["--steps", "stand"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.sent), (130, []))

    def test_eof_at_prompt_quits(self):
        clock = FakeClock()
        band = FakeBand(clock)
        ui = bc.Ui(out=io.StringIO(), inp=mock.Mock(side_effect=EOFError))
        code, band, ui, _ = run_main(["--steps", "stand"], band=band, ui=ui, clock=clock)
        self.assertEqual((code, band.sent), (1, []))

    def test_ui_answers(self):
        ui = bc.Ui(out=io.StringIO(), inp=lambda _p: " S ")
        self.assertEqual(ui.ready("x"), "skip")
        ui.inp = lambda _p: "q"
        self.assertEqual(ui.ready("x"), "quit")
        ui.inp = lambda _p: ""
        self.assertEqual(ui.ready("x"), "go")
        self.assertFalse(ui.confirm("sure?"))
        self.assertTrue(ui.confirm("sure?", default=True))
        ui.inp = lambda _p: "y"
        self.assertTrue(ui.confirm("sure?"))
        ui.inp = lambda _p: "nope"
        self.assertFalse(ui.confirm("sure?", default=True))

    def test_bad_arguments(self):
        with mock.patch("sys.stderr", io.StringIO()):
            for argv in (["--steps", "stand,jump"], ["--steps", "show"], ["--retries", "-1"], ["--check-s", "0"],
                         ["--show", "--clear"], ["--hub", "x", "--serial", "COM8"]):
                with self.assertRaises(SystemExit, msg=argv) as cm:
                    bc.parse_args(argv)
                self.assertEqual(cm.exception.code, 2)


_HUB = []


def load_hub_cached():
    if not _HUB:
        _HUB.append(load_hub())
    return _HUB[0]


# --------------------------------------------------------------------------------------------
class PipeResp:
    """A streaming HTTP response: readline() blocks until a line is pushed (b"" after close)."""

    def __init__(self, data=b""):
        self.q = queue.Queue()
        self.push(data)

    def push(self, data):
        for line in io.BytesIO(data).readlines():
            self.q.put(line)

    def readline(self):
        while True:
            try:
                line = self.q.get(timeout=0.1)
            except queue.Empty:
                continue
            return line

    def close(self):
        self.q.put(b"")

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class FakeOpener:
    """urllib opener stand-in for the hub: /api/state, /api/stream (SSE), POST /api/cmd. `answers` maps a posted
    calib pose to SSE data that the stream delivers after the POST, like a band answering."""

    def __init__(self, state, stream=b"", cmd_error=None, answers=None):
        self.state, self.stream, self.cmd_error = state, stream, cmd_error
        self.answers = answers or {}
        self.posts = []
        self.urls = []
        self.streams = 0
        self.pipe = None

    def open(self, req, timeout=None):
        url = req if isinstance(req, str) else req.full_url
        self.urls.append(url)
        if url.endswith("/api/state"):
            return io.BytesIO(json.dumps(self.state).encode("utf-8"))
        if url.endswith("/api/stream"):
            self.streams += 1
            if self.streams > 1:
                return io.BytesIO(b"retry: 2000\n\n")
            self.pipe = PipeResp(self.stream)
            return self.pipe
        if url.endswith("/api/cmd"):
            body = json.loads(req.data.decode("utf-8"))
            self.posts.append(body)
            if self.pipe is not None and body.get("pose") in self.answers:
                self.pipe.push(self.answers[body["pose"]])
            if self.cmd_error:
                raise urllib.error.HTTPError(url, 400, "Bad Request", {}, io.BytesIO(
                    json.dumps({"ok": False, "error": self.cmd_error}).encode("utf-8")))
            return io.BytesIO(b'{"ok":true}')
        raise urllib.error.URLError("unexpected url " + url)


def sse(*msgs):
    out = b"retry: 2000\n: hello\n\n"
    for m in msgs:
        out += b"data: " + (m if isinstance(m, bytes) else json.dumps(m).encode("utf-8")) + b"\n\n"
    return out


STATE = {"devices": {
    "arm-01": {"role": "armband", "online": True, "status": {"calib": ["stand", "sit"]},
               "logs": ["# calib stand start", "# wifi ok", "# bad cmd calib: pose"]},
    "robot-01": {"role": "robot", "online": True, "status": {}, "logs": []}}}


class HubTransportTest(unittest.TestCase):
    def test_stream_filter_send_and_state(self):
        ev = {"v": 1, "type": "event", "dev": "arm-01", "ev": "calib", "detail": "stand ok 5.0 s"}
        stream = sse(ev, {"v": 1, "type": "event", "dev": "arm-02", "ev": "calib", "detail": "stand ok 5.0 s"},
                     {"type": "cmd", "dev": "arm-01", "cmd": {"cmd": "calib"}},
                     {"v": 1, "type": "event", "dev": "hub", "ev": "dispatch"}, b"{not json",
                     {"v": 1, "type": "telemetry", "dev": "arm-01", "pose": "stand", "tilt": 2})
        fo = FakeOpener(STATE, stream)
        tr = bc.HubTransport("localhost:8080", dev="arm-01", opener=fo)
        try:
            tr.start(wait_s=2)
            got = []
            end = time.monotonic() + 2
            while len(got) < 2 and time.monotonic() < end:
                got += tr.poll(0.2)
            self.assertEqual([m["type"] for m in got], ["event", "telemetry"])
            self.assertEqual(got[0]["detail"], "stand ok 5.0 s")
            tr.send(bc.build_cmd("stand"))
            self.assertEqual(fo.posts[-1], {"dev": "arm-01", "cmd": "calib", "pose": "stand"})
            self.assertIn("http://localhost:8080/api/cmd", fo.urls)
            self.assertEqual(tr.cached_calib(), ["stand", "sit"])
            self.assertEqual(len(tr.recent_logs()), 3)
            tr.drain()
            self.assertEqual(tr.poll(0.05), [])
        finally:
            tr.close()
            fo.pipe.close()

    def test_hub_refusal_is_reported(self):
        fo = FakeOpener(STATE, sse(), cmd_error="calib needs \"pose\": one of stand, ...")
        tr = bc.HubTransport("http://127.0.0.1:9/", dev="arm-01", opener=fo)
        with self.assertRaises(bc.CalibError) as cm:
            tr.send(bc.build_cmd("stand"))
        self.assertIn("HTTP 400 calib needs", str(cm.exception))
        self.assertEqual(tr.base, "http://127.0.0.1:9")

    def test_main_picks_the_only_armband(self):
        ev = {"v": 1, "type": "event", "dev": "arm-01", "ev": "calib", "detail": "show stand sit"}
        stale = dict(ev, detail="show none")  # already on the stream before the command: must not count
        fo = FakeOpener(STATE, sse(stale), answers={"show": sse(ev)[len(sse()):]})
        out = io.StringIO()
        with mock.patch.object(bc.urllib.request, "build_opener", return_value=fo), \
                mock.patch.object(bc, "SHORT_WAIT_S", 1):
            code = bc.main(["--show"], ui=bc.Ui(out=out))
        self.assertEqual(code, 0, out.getvalue())
        self.assertIn("armband arm-01", out.getvalue())
        self.assertIn("band has: stand sit", out.getvalue())
        self.assertIn("status calib: [stand, sit]", out.getvalue())  # the hub's last status (no ping answer)
        self.assertEqual(fo.posts, [{"dev": "arm-01", "cmd": "calib", "pose": "show"},
                                    {"dev": "arm-01", "cmd": "ping"}])
        fo.pipe.close()

    def test_main_several_armbands_exit_2(self):
        state = {"devices": {"arm-02": {"role": "armband", "online": True},
                             "arm-03": {"role": "armband", "online": True}}}
        fo = FakeOpener(state)
        err = io.StringIO()
        with mock.patch.object(bc.urllib.request, "build_opener", return_value=fo), \
                mock.patch("sys.stderr", err):
            code = bc.main(["--show"], ui=bc.Ui(out=io.StringIO()))
        self.assertEqual(code, 2)
        self.assertIn("pick one with --dev: arm-02 (online), arm-03 (online)", err.getvalue())
        self.assertEqual(fo.posts, [])

    def test_hub_unreachable_exit_2(self):
        class Down:
            def open(self, req, timeout=None):
                raise urllib.error.URLError("connection refused")
        err = io.StringIO()
        with mock.patch.object(bc.urllib.request, "build_opener", return_value=Down()), \
                mock.patch("sys.stderr", err):
            code = bc.main([], ui=bc.Ui(out=io.StringIO()))
        self.assertEqual(code, 2)
        self.assertIn("is hub.py running?", err.getvalue())


# --------------------------------------------------------------------------------------------
class FakeSerial:
    def __init__(self, data=b""):
        self.rx = bytearray(data)
        self.tx = bytearray()
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        chunk = bytes(self.rx[:n])
        del self.rx[:n]
        return chunk

    def write(self, b):
        self.tx += b
        return len(b)

    def flush(self):
        pass

    def close(self):
        self.closed = True


class SerialTransportTest(unittest.TestCase):
    def test_lines_logs_and_send(self):
        data = (b'{"v":1,"type":"telemetry","dev":"arm-01","pose":"sit","tilt":33}\r\n'
                b'# calib sit start\n\n[1,2]\nnot json\n'
                b'{"v":1,"type":"event","dev":"arm-01","ev":"calib","detail":"sit ok 5.0 s 33 deg from stand"}\n'
                b'{"v":1,"type":"ev')
        ser = FakeSerial(data)
        tr = bc.SerialTransport("COM99", ser=ser, settle_s=0)
        got = tr.poll(0.2)
        self.assertEqual([m["type"] for m in got], ["telemetry", "log", "event"])
        self.assertEqual(tr.dev, "arm-01")
        self.assertEqual(got[1]["text"], "# calib sit start")
        self.assertEqual(tr.recent_logs(), ["# calib sit start"])
        self.assertEqual(tr.poll(0.05), [])  # the half line waits for its end
        ser.rx += b'ent"}\n'
        self.assertEqual(tr.poll(0.2)[0]["type"], "event")
        tr.send(bc.build_cmd("lie"))
        self.assertEqual(bytes(ser.tx), b'{"v":1,"type":"cmd","cmd":"calib","pose":"lie"}\n')
        ser.rx += b'{"v":1,"type":"telemetry","dev":"arm-01"}\n'
        tr.drain()
        self.assertEqual(tr.poll(0.05), [])
        tr.close()
        self.assertTrue(ser.closed)

    def test_refusal_over_serial(self):
        ser = FakeSerial()
        tr = bc.SerialTransport("COM99", ser=ser, settle_s=0)
        orig_send = tr.send

        def send(cmd):
            orig_send(cmd)
            ser.rx += b"# unknown cmd calib\n"
        tr.send = send
        sess = bc.Session(tr, bc.Ui(out=io.StringIO()), clock=time.monotonic)
        status, p, _ = sess.capture("stand")
        self.assertEqual((status, p["reason"]), ("refused", "unknown cmd calib"))

    def test_open_serial_keeps_dtr_rts_low(self):
        calls = []

        class Port:
            def __init__(self):
                self.dtr = self.rts = None

            def open(self):
                calls.append(("open", self.dtr, self.rts, self.baudrate))

        fake = mock.Mock()
        fake.serial_for_url = mock.Mock(return_value=Port())
        with mock.patch.dict(sys.modules, {"serial": fake}):
            bc.open_serial("COM8", 115200)
            fake.serial_for_url.assert_called_with("COM8", do_not_open=True)
            self.assertEqual(calls, [("open", False, False, 115200)])
            calls.clear()
            fake.serial_for_url.return_value = Port()
            bc.open_serial("socket://127.0.0.1:7000", 115200)  # no modem lines on a socket
            self.assertEqual(calls, [("open", None, None, 115200)])
            fake.serial_for_url.side_effect = OSError("access denied")
            with self.assertRaises(bc.CalibError) as cm:
                bc.open_serial("COM8", 115200)
            self.assertIn("hub or a serial monitor", str(cm.exception))

    def test_no_pyserial(self):
        with mock.patch.dict(sys.modules, {"serial": None}):
            with self.assertRaises(bc.CalibError) as cm:
                bc.open_serial("COM8", 115200)
        self.assertIn("pyserial", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
