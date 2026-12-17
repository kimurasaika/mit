#!/usr/bin/env python3
"""Tests for validate.py and the schemas.  Run:  python tools/test_validate.py   (or python -m unittest discover tools)

The messages under test are embedded below (FIXTURES), so the tests do not depend on the files in examples/.
Each one is a line copied byte for byte from a capture of firmware 0.1.0 as of 2026-12-16 (the build with task,
check, demo, fall_st, fall_left_s and status io): arm-02/03/04 = the PC simulator, arm-90 = port-example/host_port.cpp,
arm-fab0 = the XIAO ESP32-S3 board read through the hub, 'old-*' = the same board BEFORE the new fields (they must
fail). Light sensor and alarm OK (added later on 2026-12-16): arm-07 / arm-09 = the simulator with --sensors
imu,amb,light / ppg,skin,imu,amb,light; arm-91 = a scratch port of lib/core with a scripted button press (the
simulator presses the button only in the fall flow); telemetry-light-board = arm-fab0 on venue Wi-Fi, as the hub
returned it from GET /api/state (json.dumps of the parsed message, so not byte for byte; it has no sun_lim: an older
build). telemetry-check-air_range is an INJECTED fault (simulator --amb-bias 30: the band's air sensor reads +30 C), the
only way to get a non-empty check in a capture. cmd-* / env-* are the hand-written commands of examples/to-board. The
ExamplesPass class also checks whatever is in examples/ (file-name agnostic)."""
import io
import json
import socket
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import validate  # noqa: E402

ROOT = HERE.parent
FROM_BOARD = ROOT / "examples" / "from-board"
# captures from before task/check/demo/fall_st/fall_left_s and status io (they must fail); either place
BEFORE_NEW_FIELDS = (ROOT / "examples" / "before-new-fields", FROM_BOARD / "before-new-fields")
TO_BOARD = ROOT / "examples" / "to-board"
VALIDATE = HERE / "validate.py"
PING = '{"v":1,"type":"cmd","cmd":"ping"}'
NEW_TELEMETRY_KEYS = ("task", "check", "demo", "fall_st", "fall_left_s")
ALL_EVS = {"boot", "risk_change", "removed", "worn", "rest_start", "rest_end", "fall", "fall_cancel", "help",
           "help_clear", "demo", "scn", "vibrate", "sun_break", "sun_reset", "alarm_ack"}
LIGHT_KEYS = ("light", "sun", "sun_min", "sun_lim")

# name -> one JSON line (see the module docstring for the sources)
FIXTURES = {
    'telemetry-warning': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":1613,"ts":1797385814000,"tsync":true,"hr":114.3,"hr_q":0.95,"hr_ok":true,"skin":35.95,"core":37.98,"core_var":0.0582,"psi":3.9,"act":0.075,"act_lvl":"moderate","task":"walking","check":[],"acc":[1,0.004,0],"amb":31.49,"rh":63.7,"hi":37,"globe":37.68,"wbgt":31,"wbgt_src":"local","wbgt_lim":32,"risk":"warning","why":["core"],"state":"working","cooling":false,"bat_v":4.09,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-boot-nulls': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":3,"ts":1797382802000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":34.89,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":[0.978,0.032,-0.002],"amb":29.61,"rh":70.1,"hi":34.1,"globe":27.01,"wbgt":25.9,"wbgt_src":"local","wbgt_lim":32,"risk":"ok","why":[],"state":"worn","cooling":false,"bat_v":4.15,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-removed': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":3378,"ts":1797389100000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":[0,0,1],"amb":32.64,"rh":61.4,"hi":39.1,"globe":34.31,"wbgt":29.1,"wbgt_src":"local","wbgt_lim":32,"risk":"warning","why":["wbgt"],"state":"removed","cooling":false,"bat_v":4.03,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-danger': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":3989,"ts":1797390216000,"tsync":true,"hr":152.6,"hr_q":0.69,"hr_ok":true,"skin":37.15,"core":38.68,"core_var":0.0763,"psi":7.1,"act":0.222,"act_lvl":"heavy","task":"walking","check":[],"acc":[1,0.009,0],"amb":33.08,"rh":58.8,"hi":39.3,"globe":41.41,"wbgt":33,"wbgt_src":"local","wbgt_lim":30,"risk":"danger","why":["psi","core"],"state":"working","cooling":false,"bat_v":4.01,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-no-sensors-no-ntp': '{"v":1,"type":"telemetry","dev":"arm-90","role":"armband","seq":3,"ts":2000,"tsync":false,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":null,"amb":null,"rh":null,"hi":null,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":32,"risk":"ok","why":[],"state":"worn","cooling":false,"bat_v":null,"rssi":null,"sensors":{"ppg":false,"skin":false,"imu":false,"amb":false,"globe":false},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-demo': '{"v":1,"type":"telemetry","dev":"arm-03","role":"armband","seq":87,"ts":1797382942000,"tsync":true,"hr":185.6,"hr_q":1,"hr_ok":true,"skin":33.69,"core":40.09,"core_var":0.01,"psi":10,"act":0.128,"act_lvl":"moderate","task":"walking","check":[],"acc":[0.963,0.019,0.001],"amb":29.66,"rh":69.9,"hi":34.2,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":32,"risk":"danger","why":["psi","core"],"state":"working","cooling":false,"bat_v":4.15,"rssi":null,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":{"left_s":799,"sim":["hr","skin","core"],"scn":["fever","dehydrated","heatstroke"]},"fall_st":"none","fall_left_s":null}',
    'telemetry-fall-countdown': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":1460,"ts":1797390930000,"tsync":true,"hr":79.7,"hr_q":1,"hr_ok":true,"skin":35.06,"core":37.42,"core_var":0.0098,"psi":1.2,"act":0.001,"act_lvl":"light","task":"still","check":[],"acc":[0.15,0.1,0.983],"amb":33.52,"rh":57.3,"hi":39.8,"globe":33.98,"wbgt":29.1,"wbgt_src":"local","wbgt_lim":34,"risk":"caution","why":["hi"],"state":"working","cooling":false,"bat_v":4.1,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"countdown","fall_left_s":20}',
    'telemetry-fall-help': '{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":1472,"ts":1797390950000,"tsync":true,"hr":78.5,"hr_q":1,"hr_ok":true,"skin":35.05,"core":37.42,"core_var":0.0098,"psi":1.1,"act":0.004,"act_lvl":"rest","task":"still","check":[],"acc":[0.999,0,0],"amb":33.57,"rh":56.8,"hi":39.8,"globe":33.99,"wbgt":29,"wbgt_src":"local","wbgt_lim":34,"risk":"caution","why":["hi"],"state":"working","cooling":false,"bat_v":4.1,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"help","fall_left_s":null}',
    'telemetry-check-air_range': '{"v":1,"type":"telemetry","dev":"arm-04","role":"armband","seq":965,"ts":1797384602000,"tsync":true,"hr":99.7,"hr_q":1,"hr_ok":true,"skin":34.66,"core":37.37,"core_var":0.0182,"psi":2,"act":0.063,"act_lvl":"moderate","task":"walking","check":["air_range"],"acc":[0.999,-0.007,-0.001],"amb":60.53,"rh":14.5,"hi":69.9,"globe":30.87,"wbgt":null,"wbgt_src":"none","wbgt_lim":32,"risk":"caution","why":["hi"],"state":"working","cooling":false,"bat_v":4.11,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-demo-fever-board': '{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":461,"ts":1797411456147,"tsync":true,"hr":115.7,"hr_q":1,"hr_ok":true,"skin":33.96,"core":37.53,"core_var":0.01,"psi":3,"act":0.695,"act_lvl":"heavy","task":"fast","check":[],"acc":[-0.575,-0.835,2.243],"amb":32.49,"rh":34.6,"hi":32,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":30,"risk":"caution","why":["core"],"state":"working","cooling":false,"bat_v":null,"rssi":-74,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":{"left_s":114,"sim":["hr","skin","core"],"scn":["fever"]},"fall_st":"none","fall_left_s":null}',
    'telemetry-fall-check-board': '{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":377,"ts":1797411340160,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.23,"core_var":0.5468,"psi":null,"act":0.004,"act_lvl":"rest","task":"still","check":[],"acc":[-0.42,-0.189,0.913],"amb":30.16,"rh":37.6,"hi":29.6,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"risk":"caution","why":["core"],"state":"resting","cooling":false,"bat_v":null,"rssi":-85,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":null,"fall_st":"check","fall_left_s":14}',
    'status': '{"v":1,"type":"status","dev":"arm-02","role":"armband","seq":1012,"ts":1797384690000,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":1890,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"bat_v":4.11,"rssi":null,"ip":null,"sim":true,"io":{"vib":true,"buzzer":true,"button":true,"oled":false}}',
    'status-board': '{"v":1,"type":"status","dev":"arm-fab0","role":"armband","seq":373,"ts":1797411335708,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":661,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"bat_v":null,"rssi":-83,"ip":"172.20.10.2","sim":false,"io":{"vib":false,"buzzer":true,"button":true,"oled":true}}',
    'status-last-will': '{"v":1,"type":"status","dev":"arm-02","online":false}',
    'event-boot': '{"v":1,"type":"event","dev":"arm-02","seq":1,"ts":1797382800000,"tsync":true,"ev":"boot","detail":"fw 0.1.0 sensors ppg skin imu amb globe"}',
    'event-worn': '{"v":1,"type":"event","dev":"arm-02","seq":3542,"ts":1797389406000,"tsync":true,"ev":"worn"}',
    'event-fall': '{"v":1,"type":"event","dev":"arm-02","seq":1447,"ts":1797390904400,"tsync":true,"ev":"fall","detail":"tree+rule"}',
    'event-fall-demo': '{"v":1,"type":"event","dev":"arm-03","seq":110,"ts":1797382980120,"tsync":true,"ev":"fall","detail":"demo"}',
    'event-fall_cancel': '{"v":1,"type":"event","dev":"arm-02","seq":4032,"ts":1797390292880,"tsync":true,"ev":"fall_cancel","detail":"button"}',
    'event-help': '{"v":1,"type":"event","dev":"arm-02","seq":1471,"ts":1797390949400,"tsync":true,"ev":"help","detail":"tree+rule"}',
    'event-help_clear': '{"v":1,"type":"event","dev":"arm-02","seq":1475,"ts":1797390954440,"tsync":true,"ev":"help_clear","detail":"button"}',
    'event-demo': '{"v":1,"type":"event","dev":"arm-03","seq":26,"ts":1797382840160,"tsync":true,"ev":"demo","detail":"on 900 s"}',
    'event-demo-off-timeout': '{"v":1,"type":"event","dev":"arm-02","seq":96,"ts":1797382948120,"tsync":true,"ev":"demo","detail":"off timeout"}',
    'event-scn': '{"v":1,"type":"event","dev":"arm-03","seq":32,"ts":1797382850040,"tsync":true,"ev":"scn","detail":"fever"}',
    'event-risk_change': '{"v":1,"type":"event","dev":"arm-02","seq":3717,"ts":1797389730000,"tsync":true,"ev":"risk_change","risk":"danger","prev":"warning","detail":"psi 5.6 core 38.45 why core"}',
    'event-risk_change-demo-off': '{"v":1,"type":"event","dev":"arm-03","seq":140,"ts":1797383026160,"tsync":true,"ev":"risk_change","risk":"ok","prev":"danger","detail":"demo off"}',
    'event-vibrate': '{"v":1,"type":"event","dev":"arm-02","seq":3718,"ts":1797389730000,"tsync":true,"ev":"vibrate","detail":"danger"}',
    'telemetry-sun-warning': '{"v":1,"type":"telemetry","dev":"arm-07","role":"armband","seq":2513,"ts":1797391052000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.7,"core_var":0.0296,"psi":null,"act":0.324,"act_lvl":"heavy","task":"walking","check":[],"acc":[1.12,0.12,0],"amb":33.68,"rh":59.5,"hi":41.1,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":30,"light":2186,"sun":true,"sun_min":30,"sun_lim":30,"risk":"warning","why":["sun"],"state":"working","cooling":false,"bat_v":4.06,"rssi":null,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false,"light":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-removed-light': '{"v":1,"type":"telemetry","dev":"arm-09","role":"armband","seq":1295,"ts":1797388814000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":[0,-0.001,1],"amb":32.5,"rh":60.4,"hi":38.4,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":32,"light":null,"sun":null,"sun_min":3,"sun_lim":45,"risk":"caution","why":["hi"],"state":"removed","cooling":false,"bat_v":4.1,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":false,"light":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'telemetry-light-board': '{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":445,"ts":1797431540208,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.24,"core_var":0.0579,"psi":null,"act":0.007,"act_lvl":"light","task":"walking","check":[],"acc":[-0.508,0.181,0.846],"amb":22.79,"rh":51.3,"hi":22.5,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"light":2099,"sun":true,"sun_min":0,"risk":"ok","why":[],"state":"working","cooling":false,"bat_v":null,"rssi":-59,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false,"light":true},"demo":null,"fall_st":"none","fall_left_s":null}',
    'status-light': '{"v":1,"type":"status","dev":"arm-07","role":"armband","seq":2,"ts":1797386400000,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":0,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false,"light":true},"bat_v":4.15,"rssi":null,"ip":null,"sim":true,"io":{"vib":true,"buzzer":true,"button":true,"oled":false}}',
    'event-boot-light': '{"v":1,"type":"event","dev":"arm-07","seq":1,"ts":1797386400000,"tsync":true,"ev":"boot","detail":"fw 0.1.0 sensors imu amb light"}',
    'event-sun_break': '{"v":1,"type":"event","dev":"arm-07","seq":2494,"ts":1797391021000,"tsync":true,"ev":"sun_break","detail":"sun 30 min hi 40.6 heavy"}',
    'event-sun_reset': '{"v":1,"type":"event","dev":"arm-07","seq":3075,"ts":1797392101000,"tsync":true,"ev":"sun_reset","detail":"shade 15 min after sun 33 min"}',
    'event-risk_change-sun': '{"v":1,"type":"event","dev":"arm-07","seq":2511,"ts":1797391051000,"tsync":true,"ev":"risk_change","risk":"warning","prev":"caution","detail":"psi null core 37.70 why sun"}',
    'event-alarm_ack': '{"v":1,"type":"event","dev":"arm-91","seq":7,"ts":1797390006760,"tsync":true,"ev":"alarm_ack","detail":"warning"}',
    'event-vibrate-port': '{"v":1,"type":"event","dev":"arm-91","seq":5,"ts":1797390005000,"tsync":true,"ev":"vibrate","detail":"warning"}',
    'old-telemetry-board': '{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":448,"ts":833645,"tsync":false,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.19,"core_var":0.0579,"psi":null,"act":0.003,"act_lvl":"rest","amb":25.34,"rh":46.4,"hi":25.1,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"risk":"ok","why":[],"state":"resting","cooling":false,"bat_v":null,"rssi":null,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false}}',
    'old-status-board': '{"v":1,"type":"status","dev":"arm-fab0","role":"armband","seq":449,"ts":835372,"tsync":false,"fw":"0.1.0","online":true,"uptime_s":833,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"bat_v":null,"rssi":null,"ip":null,"sim":false}',
    'cmd-ping': '{"v":1,"type":"cmd","cmd":"ping"}',
    'cmd-vibrate': '{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}',
    'cmd-cooling': '{"v":1,"type":"cmd","cmd":"cooling","on":true}',
    'cmd-profile': '{"v":1,"type":"cmd","cmd":"profile","hr_rest":70,"age":40,"work":"moderate"}',
    'cmd-env': '{"v":1,"type":"cmd","cmd":"env","src":"robot-01","amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}',
    'env-site': '{"v":1,"type":"env","src":"robot-01","amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}',
}

# Hostile lines from armband-system/hub/tools/fake_device.py POISON (dev filled in). The hub survives each one;
# validate.py must not crash on any of them and must fail every one.
POISON = [
    '{"v":1,"type":"telemetry","dev":"arm-07","role":"armband","risk":["warning"],"why":"psi","mode":"going",'
    '"target":["arm-02"]}',
    '{"v":1,"type":"telemetry","dev":"arm-07","role":"armband","risk":{"a":1},"mode":["cooling"],"target":{"a":1},'
    '"seq":true,"hr":"fast","sensors":[1]}',
    '{"v":1,"type":"telemetry","dev":"arm-07","x":' + "[" * 3000 + "]" * 3000 + "}",
    '{"v":1,"type":"event","dev":"arm-07","ev":"risk_change","risk":[1],"prev":{"x":[]},"mode":[1],"target":[1]}',
    '{"v":1,"type":"status","dev":"arm-07","role":"armband","fw":"poison","online":true,"uptime_s":NaN,'
    '"bat_v":Infinity,"rssi":-Infinity,"sensors":{"ppg":NaN}}',
    '{"v":1,"type":"event","dev":"arm-07","ev":"poison","seq":99999999999999999999999,"ts":1e300,'
    '"detail":"\\ud800 lone surrogate","x":1e999}',
    '{"v":1,"type":"event","dev":"arm-07","ev":"poison","ts":-5,"tsync":true}',
    '{"v":true,"type":"telemetry","dev":"arm-07"}',
    '{"v":1,"type":["telemetry"],"dev":"arm-07"}',
    '{"v":1,"type":"telemetry","dev":["arm-07"]}',
    '[1,2,3]',
    'not json at all',
]


def example(name):
    """An embedded fixture by name ('telemetry-warning' or 'telemetry-warning.json')."""
    return FIXTURES[name[:-5] if name.endswith(".json") else name]


def check_texts(texts, schema="message"):
    """Feed lines (str) to a fresh Checker; return it."""
    c = validate.Checker(schema)
    for i, t in enumerate(texts, 1):
        c.feed_line(t.encode("utf-8"), "test", i)
    return c


def reasons(checker):
    return " | ".join(r for f in checker.failures for r in f["reasons"])


def warnings(checker):
    return " | ".join(w["warning"] for w in checker.warnings)


def mutate(name, **changes):
    msg = json.loads(example(name))
    for k, v in changes.items():
        if v is KeyError:
            msg.pop(k, None)
        else:
            msg[k] = v
    return json.dumps(msg, separators=(",", ":"))


def with_demo(name="telemetry-demo", **demo):
    """A fixture with fields of its demo object changed (KeyError = remove the field)."""
    msg = json.loads(example(name))
    for k, v in demo.items():
        if v is KeyError:
            msg["demo"].pop(k, None)
        else:
            msg["demo"][k] = v
    return json.dumps(msg, separators=(",", ":"))


def stream(items, seq0, ts0, step_ms=2000):
    """Lines with consecutive seq and ts. items: fixture names, ("name", {changes}) pairs or '#' log strings."""
    out, seq, ts = [], seq0, ts0
    for it in items:
        if isinstance(it, str) and it.startswith("#"):
            out.append(it)
            continue
        name, changes = (it, {}) if isinstance(it, str) else it
        out.append(mutate(name, **dict(changes, seq=seq, ts=ts)))
        seq += 1
        ts += step_ms
    return out


CAPTURE_MSGS, CAPTURE_LOGS = 14, 2


def capture_lines():
    """A small arm-02 capture: 2 logs and 14 messages (12 telemetry, 1 status, 1 event), seq 1599-1612; a
    telemetry-warning with its own seq 1613 and ts follows on without a gap."""
    items = (["# safedor armband fw 0.1.0", "telemetry-warning", "status", "telemetry-warning",
              ("event-vibrate", {"detail": "warning"})] + ["telemetry-warning"] * 9
             + ["# risk warning", "telemetry-warning"])
    ts_next = json.loads(example("telemetry-warning"))["ts"]
    return stream(items, 1599, ts_next - CAPTURE_MSGS * 2000)


def run(args, data=None, timeout=60):
    return subprocess.run([sys.executable, str(VALIDATE)] + [str(a) for a in args], input=data,
                          capture_output=True, timeout=timeout, cwd=str(ROOT))


class FixturesPass(unittest.TestCase):
    def test_every_fixture_passes_strict(self):
        for name, text in FIXTURES.items():
            if name.startswith("old-"):
                continue
            schema = "cmd" if name.startswith(("cmd-", "env-")) else "message"
            c = check_texts([text], schema)
            with self.subTest(fixture=name):
                self.assertEqual(c.failures, [], reasons(c))
                self.assertEqual(c.warnings, [], warnings(c))
                self.assertTrue(c.passed(strict=True), (c.unknown_keys, c.decimals))

    def test_capture_passes_strict(self):
        c = check_texts(capture_lines())
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(c.warnings, [], warnings(c))
        self.assertEqual((c.messages, c.logs), (CAPTURE_MSGS, CAPTURE_LOGS))

    def test_fall_flow_stream_passes_strict(self):
        # The order the firmware sends (armband_app.cpp fallEvents + sendTelemetry): fall -> check -> countdown ->
        # help -> help_clear, with fall_left_s counting down and null outside check / countdown.
        items = [("telemetry-fall-countdown", {"fall_st": "none", "fall_left_s": None}), "event-fall",
                 ("telemetry-fall-countdown", {"fall_st": "check", "fall_left_s": 15}),
                 ("telemetry-fall-countdown", {"fall_st": "check", "fall_left_s": 1}),
                 ("telemetry-fall-countdown", {"fall_left_s": 30}),
                 ("telemetry-fall-countdown", {"fall_left_s": 0}),
                 "event-help", "telemetry-fall-help", "event-help_clear",
                 ("telemetry-fall-help", {"fall_st": "none"})]
        c = check_texts(stream(items, 1446, 1797390904000))
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(c.warnings, [], warnings(c))
        self.assertEqual(c.by_ev, {"fall": 1, "help": 1, "help_clear": 1})

    def test_fixtures_cover_every_new_event(self):
        evs = {json.loads(t).get("ev") for n, t in FIXTURES.items() if n.startswith("event-")}
        self.assertLessEqual({"fall", "fall_cancel", "help", "help_clear", "demo", "scn"}, evs)


class LightSensorAndAlarmOk(unittest.TestCase):
    """light, sun, sun_min, sun_lim, sensors.light, reason sun, events sun_break / sun_reset / alarm_ack (2026-12-16)."""

    def assertPassStrict(self, lines):
        c = check_texts(lines)
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(c.warnings, [], warnings(c))
        self.assertTrue(c.passed(strict=True), (c.unknown_keys, c.decimals))
        return c

    def assertFails(self, text, needle):
        c = check_texts([text])
        self.assertTrue(c.failures, text)
        self.assertIn(needle, reasons(c))

    def assertWarns(self, lines, needle):
        c = check_texts(lines)
        self.assertEqual(c.failures, [], reasons(c))
        self.assertIn(needle, warnings(c))
        self.assertFalse(c.passed(strict=True))
        return c

    def test_light_keys_are_optional(self):
        # The contract does not make them always-present; older builds (and arm-fab0 without sun_lim) leave them out.
        self.assertPassStrict([example("telemetry-warning")])
        for k in LIGHT_KEYS:
            with self.subTest(drop=k):
                c = check_texts([mutate("telemetry-sun-warning", **{k: KeyError})])
                self.assertEqual(c.failures, [], reasons(c))
        msg = json.loads(example("telemetry-sun-warning"))
        del msg["sensors"]["light"]
        self.assertEqual(check_texts([json.dumps(msg)]).failures, [])

    def test_missing_sun_lim_is_a_note_not_a_failure(self):
        c = self.assertPassStrict([example("telemetry-light-board")])
        self.assertEqual(c.summary()["telemetry_without_sun_lim"]["count"], 1)
        p = run(["--strict", "--require", "none", "-"], (example("telemetry-light-board") + "\n").encode())
        self.assertEqual(p.returncode, 0, p.stdout)
        self.assertIn(b"have sun_min but no sun_lim", p.stdout)

    def test_light_types_and_ranges(self):
        base = "telemetry-sun-warning"
        self.assertFails(mutate(base, light="2186"), "$.light")
        self.assertFails(mutate(base, light=-1), "$.light")
        self.assertFails(mutate(base, sun="yes"), "$.sun")
        self.assertFails(mutate(base, sun=1), "$.sun")
        self.assertFails(mutate(base, sun_min=1.5), "$.sun_min")
        self.assertFails(mutate(base, sun_min=-1), "$.sun_min")
        self.assertFails(mutate(base, sun_lim=0), "$.sun_lim")
        msg = json.loads(example(base))
        msg["sensors"]["light"] = "true"
        self.assertFails(json.dumps(msg), "$.sensors.light")
        c = check_texts([mutate(base, light=2186.4)])  # the firmware prints whole mV: a note
        self.assertEqual(c.failures, [])
        self.assertIn("light", c.decimals)

    def test_light_must_rules(self):
        self.assertFails(mutate("telemetry-sun-warning", light=None), "light null => sun null")
        self.assertFails(mutate("telemetry-removed-light", light=2100, sun=True), "state removed => light and sun null")
        self.assertPassStrict([example("telemetry-removed-light")])  # sun_min / sun_lim kept while removed

    def test_light_should_rules(self):
        base = "telemetry-sun-warning"
        msg = json.loads(example(base))
        msg["sensors"]["light"] = False
        self.assertWarns([json.dumps(msg)], "sensors.light false => light, sun, sun_min, sun_lim null")
        self.assertWarns([mutate(base, sun=None)], "light a number => sun true or false")
        self.assertWarns([mutate(base, sun_min=None, sun_lim=None)], "sun_min null (no light sensor)")
        self.assertWarns([mutate(base, light=1500)], "sun true => light >= SUN_MV_OFF 1700")
        self.assertWarns([mutate(base, sun=False, why=["core"], risk="caution")], "sun false => light <= SUN_MV_ON")
        self.assertWarns([mutate(base, sun_lim=50)], "sun_lim is one of the warning limits")
        self.assertWarns([mutate("telemetry-warning", why=["core", "sun"])], "why lists sun => the band has a light")
        # hysteresis band: both values are fine between 1700 and 1900
        self.assertPassStrict([mutate(base, light=1800)])
        self.assertPassStrict([mutate(base, light=1800, sun=False, why=["core"], risk="caution")])

    def test_reason_sun_enum_and_order(self):
        self.assertPassStrict([mutate("telemetry-warning", why=["core"])])
        all7 = ["psi", "core", "hr", "wbgt", "hi", "skin", "sun"]
        self.assertEqual(check_texts([mutate("telemetry-sun-warning", why=all7)]).failures, [])
        self.assertWarns([mutate("telemetry-sun-warning", why=["sun", "core"])], "is not in the order")

    def test_status_sensors_light(self):
        self.assertPassStrict([example("status-light")])
        self.assertPassStrict([example("status-board")])  # an older build: no sensors.light
        msg = json.loads(example("status-light"))
        msg["sensors"]["light"] = 1
        self.assertFails(json.dumps(msg), "$.sensors.light")

    def test_new_events_pass(self):
        for name in ("event-sun_break", "event-sun_reset", "event-alarm_ack", "event-boot-light",
                     "event-risk_change-sun"):
            with self.subTest(event=name):
                self.assertPassStrict([example(name)])
        for d in ("sun 45 min hi 38.2 moderate", "sun 20 min hi null unknown", "sun 60 min hi 33.0 rest"):
            self.assertPassStrict([mutate("event-sun_break", detail=d)])
        for p in ("caution", "danger", "test"):
            self.assertPassStrict([mutate("event-alarm_ack", detail=p)])

    def test_new_events_detail_must(self):
        self.assertFails(mutate("event-sun_break", detail=KeyError), "$: missing required key")
        self.assertFails(mutate("event-sun_reset", detail=KeyError), "$: missing required key")
        self.assertFails(mutate("event-alarm_ack", detail=KeyError), "$: missing required key")
        self.assertFails(mutate("event-alarm_ack", detail="loud"), "$.detail")
        self.assertFails(mutate("event-alarm_ack", ev="alarm_ok"), "$.ev")

    def test_new_events_detail_should(self):
        self.assertWarns([mutate("event-sun_break", detail="sun 30")], "$.detail")
        self.assertWarns([mutate("event-sun_break", detail="sun 30 min hi 40.6 hard")], "$.detail")
        self.assertWarns([mutate("event-sun_reset", detail="shade after sun 33 min")], "$.detail")
        self.assertWarns([mutate("event-sun_reset", detail="shade 15 min after sun 0 min")], "$.detail")
        self.assertWarns([mutate("event-boot-light", detail="fw 0.1.0 sensors light imu amb")], "$.detail")
        self.assertWarns([mutate("event-risk_change-sun", detail="psi null core 37.70 why shade")], "$.detail")

    # -- stream checks
    def _vib_ack(self, ack_ts_after, vib="warning", ack="warning"):
        v = json.loads(example("event-vibrate-port"))
        v["detail"] = vib
        a = mutate("event-alarm_ack", seq=v["seq"] + 1, ts=v["ts"] + ack_ts_after, detail=ack)
        return [json.dumps(v, separators=(",", ":")), a]

    def test_alarm_ack_follows_its_vibrate(self):
        self.assertPassStrict(self._vib_ack(1760))
        self.assertPassStrict(self._vib_ack(1100 + 3000 + 900))   # inside the window + slack
        self.assertPassStrict([example("event-alarm_ack")])        # capture starts after the vibrate: not checked
        self.assertWarns(self._vib_ack(4800, vib="caution", ack="caution"), "alarm_ack 4800 ms after the caution vibrate")
        self.assertWarns(self._vib_ack(500, ack="danger"), "but the last vibrate was warning")
        two = self._vib_ack(500)
        two.append(mutate("event-alarm_ack", seq=json.loads(two[1])["seq"] + 1, ts=json.loads(two[1])["ts"] + 300))
        self.assertWarns(two, "a second alarm_ack for one vibrate")
        v, a = self._vib_ack(500)
        rem = mutate("event-worn", dev="arm-91", ev="removed", seq=json.loads(v)["seq"] + 1, ts=json.loads(v)["ts"] + 200)
        a = mutate("event-alarm_ack", seq=json.loads(v)["seq"] + 2, ts=json.loads(v)["ts"] + 400)
        self.assertWarns([v, rem, a], "alarm_ack with no vibrate since")

    def test_sun_events_and_sun_min_stream(self):
        tel = "telemetry-sun-warning"
        brk = ("event-sun_break", {"detail": "sun 30 min hi 40.6 heavy"})
        rst = ("event-sun_reset", {"detail": "shade 15 min after sun 30 min"})
        ok = [(tel, {"sun_min": 29, "why": ["core"], "risk": "caution"}), brk, (tel, {}), (tel, {}), rst,
              (tel, {"sun_min": 0, "why": [], "risk": "ok"}), (tel, {"sun_min": 1, "why": [], "risk": "ok"})]
        self.assertPassStrict(stream(ok, 2490, 1797391017000, 1000))
        self.assertWarns(stream([brk, (tel, {}), brk, (tel, {})], 2490, 1797391017000, 1000),
                         "a second sun_break with no sun_reset")
        self.assertWarns(stream([(tel, {}), (tel, {"sun_min": 12})], 2490, 1797391017000),
                         "sun_min went down from 30 to 12")
        self.assertWarns(stream([(tel, {}), (tel, {"sun_min": 0})], 2490, 1797391017000),
                         "sun_min went from 30 to 0 with no sun_reset")
        self.assertWarns(stream([(tel, {}), rst, (tel, {})], 2490, 1797391017000, 1000),
                         "sun_min 30 right after sun_reset")
        self.assertWarns(stream([(tel, {"sun_min": 33}), rst], 2490, 1797391017000, 1000),
                         "sun_reset says after sun 30 min but the telemetry before had sun_min 33")
        self.assertWarns(stream([brk, (tel, {"sun_min": 32})], 2490, 1797391017000, 1000),
                         "sun_min 32 right after sun_break")
        self.assertWarns(stream([brk, (tel, {"sun_min": 29})], 2490, 1797391017000, 1000),
                         "sun_min 29 right after sun_break")
        # a mid-minute break edge (work level / heat index moved the limit) may be followed by a minute boundary
        # before the next telemetry: sun_min + 1 is fine (sun_exposure.cpp:25-34, 109-116)
        self.assertPassStrict(stream([brk, (tel, {"sun_min": 31})], 2490, 1797391017000, 1000))
        # a seq gap (MQTT dropped telemetry) or a reboot turns the sun_min checks off until the next telemetry
        a = mutate(tel, seq=100, ts=1797391017000)
        b = mutate(tel, seq=140, ts=1797391019000, sun_min=0)
        c = check_texts([a, b])
        self.assertEqual([w["warning"] for w in c.warnings], ["arm-07 seq gap 100 -> 140 (39 messages missing)"])

    def test_repeated_and_late_events_are_notes(self):
        t0 = json.loads(example("telemetry-sun-warning"))["ts"]
        lines = [mutate("telemetry-sun-warning", seq=10, ts=t0),
                 mutate("event-sun_break", seq=11, ts=t0 + 500),
                 mutate("event-sun_break", seq=11, ts=t0 + 500),            # re-sent copy (no broker echo)
                 mutate("telemetry-sun-warning", seq=12, ts=t0 + 2000),
                 mutate("event-sun_reset", seq=9, ts=t0 - 1000, detail="shade 15 min after sun 30 min"),  # re-sent
                 mutate("telemetry-sun-warning", seq=13, ts=t0 + 4000)]
        c = self.assertPassStrict(lines)
        s = c.summary()
        self.assertEqual((s["repeated_events"]["count"], s["late_events"]["count"]), (1, 1))
        self.assertEqual(c.by_ev, {"sun_break": 2, "sun_reset": 1})
        # a boot event with a lower seq is a reboot, not a late event: still a warning
        boot = mutate("event-boot-light", seq=1, ts=t0 + 6000)
        self.assertWarns(lines + [boot], "seq went from 13 to 1 (reboot or duplicate?)")

    def test_stream_checks_skip_a_seq_gap(self):
        # A lost message (vibrate, alarm_ack, removed, sun_reset) may sit in a seq gap: no alarm OK or sun_break
        # streak warning across it, only the seq gap itself.
        v, a = self._vib_ack(500, vib="warning", ack="danger")
        a = json.loads(a)
        a["seq"] += 3
        c = check_texts([v, json.dumps(a)])
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(len(c.warnings), 1, warnings(c))
        self.assertIn("seq gap", warnings(c))
        brk = ("event-sun_break", {"detail": "sun 30 min hi 40.6 heavy"})
        lines = stream([brk, ("telemetry-sun-warning", {})], 2490, 1797391017000, 1000)
        lines += stream([brk, ("telemetry-sun-warning", {})], 2500, 1797391027000, 1000)
        c = check_texts(lines)
        self.assertEqual([w["warning"] for w in c.warnings], ["arm-07 seq gap 2491 -> 2500 (8 messages missing)"])

    def test_odd_detail_types_do_not_crash_the_stream_checks(self):
        t = json.loads(example("event-vibrate-port"))
        lines = []
        for i, (ev, detail) in enumerate([("vibrate", ["warning"]), ("vibrate", {"p": 1}), ("alarm_ack", ["warning"]),
                                          ("sun_break", 30), ("sun_reset", None), ("demo", ["off hub"]),
                                          (["removed"], None), ("alarm_ack", "warning")]):
            m = dict(t, seq=t["seq"] + i, ts=t["ts"] + 100 * i, ev=ev, detail=detail)
            lines.append(json.dumps(m))
        c = check_texts(lines)  # must not raise
        self.assertEqual(len(c.failures), 7, reasons(c))

    def test_light_examples_cover_the_new_events(self):
        evs = {json.loads(t).get("ev") for n, t in FIXTURES.items() if n.startswith("event-")}
        self.assertLessEqual({"sun_break", "sun_reset", "alarm_ack"}, evs)


class ExamplesPass(unittest.TestCase):
    """Whatever is in examples/ (kept up to date by hand): new-format files pass, before-new-fields/ files fail."""

    def setUp(self):
        if not FROM_BOARD.is_dir() or not TO_BOARD.is_dir():
            self.skipTest("examples/ not present")

    def test_every_example_passes_strict(self):
        files = sorted(FROM_BOARD.glob("*.json")) + sorted(TO_BOARD.glob("*.json"))
        self.assertGreaterEqual(len(files), 10)
        for f in files:
            schema = "cmd" if f.parent == TO_BOARD else "message"
            c = validate.Checker(schema)
            validate.check_path(c, f)
            with self.subTest(example=f.name):
                self.assertEqual(c.failures, [], reasons(c))
                self.assertEqual(c.warnings, [], warnings(c))
                self.assertEqual(c.messages, 1)
                self.assertTrue(c.passed(strict=True), (c.unknown_keys, c.decimals))

    def test_captures_pass_strict(self):
        caps = sorted(FROM_BOARD.glob("capture-*.jsonl"))
        self.assertTrue(caps)
        for f in caps:
            c = validate.Checker("message")
            validate.check_path(c, f)
            with self.subTest(capture=f.name):
                self.assertEqual(c.failures, [], reasons(c))
                self.assertEqual(c.warnings, [], warnings(c))
                self.assertTrue(c.passed(strict=True))
                self.assertGreater(c.messages, 0)

    def test_before_new_fields_examples_fail(self):
        files = [f for d in BEFORE_NEW_FIELDS if d.is_dir() for f in sorted(d.glob("*.json*"))]
        if not files:
            self.skipTest("no examples/before-new-fields/")
        for f in files:
            c = validate.Checker("message")
            validate.check_path(c, f)
            with self.subTest(file=f.name):
                self.assertFalse(c.passed(), f.name)
                self.assertRegex(reasons(c), r'missing required key(s "task", "check", "demo", "fall_st", '
                                             r'"fall_left_s"| "io")')

    def test_boot_capture_starts_with_boot_status_telemetry(self):
        f = FROM_BOARD / "capture-sim-boot.jsonl"
        if not f.exists():
            self.skipTest("no capture-sim-boot.jsonl")
        msgs = [json.loads(l) for l in f.read_text(encoding="utf-8").splitlines() if l.startswith("{")]
        self.assertEqual([(m["type"], m["seq"]) for m in msgs[:3]], [("event", 1), ("status", 2), ("telemetry", 3)])
        self.assertEqual(msgs[0]["ev"], "boot")

    def test_examples_cover_every_armband_event(self):
        evs = {json.loads(f.read_text(encoding="utf-8")).get("ev") for f in FROM_BOARD.glob("event-*.json")}
        self.assertEqual(evs, ALL_EVS)

    def test_no_truth_in_examples(self):
        for f in [p for p in FROM_BOARD.rglob("*") if p.is_file()] + [p for p in TO_BOARD.rglob("*") if p.is_file()]:
            self.assertNotIn("_truth", f.read_text(encoding="utf-8"), f.name)

    def test_to_board_examples_have_no_fixed_ts(self):
        # A board with NTP drops env whose ts is >= 120 s from its clock, silently: examples must not carry one.
        for f in TO_BOARD.glob("*.json"):
            self.assertNotIn('"ts"', f.read_text(encoding="utf-8"), f.name)


class BadMessagesFail(unittest.TestCase):
    def assertFails(self, text, expect, schema="message"):
        c = check_texts([text], schema)
        self.assertEqual(len(c.failures), 1, "expected a failure for: %s" % text[:120])
        self.assertIn(expect, reasons(c))

    def assertPasses(self, text, schema="message"):
        c = check_texts([text], schema)
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(c.warnings, [], warnings(c))
        self.assertTrue(c.passed(strict=True), (c.unknown_keys, c.decimals))

    def assertShould(self, text, expect, schema="message"):
        c = check_texts([text], schema)
        self.assertEqual(c.failures, [], reasons(c))
        self.assertIn("should:", warnings(c))
        self.assertIn(expect, warnings(c))
        self.assertTrue(c.passed())
        self.assertFalse(c.passed(strict=True))

    def test_v_not_1(self):
        self.assertFails(mutate("telemetry-warning.json", v=2), "$.v")
        self.assertFails(mutate("telemetry-warning.json", v="1"), "$.v")
        self.assertFails(example("telemetry-warning.json").replace('"v":1,', '"v":1.0,'), "$.v: expected integer")
        self.assertFails(mutate("telemetry-warning.json", v=KeyError), 'missing required key "v"')

    def test_missing_header_fields(self):
        for key in ("dev", "seq", "ts", "tsync", "role"):
            with self.subTest(key=key):
                self.assertFails(mutate("telemetry-warning.json", **{key: KeyError}), 'missing required key "%s"' % key)
        self.assertFails(mutate("telemetry-warning.json", type=KeyError), 'missing required key "type"')
        self.assertFails(mutate("event-fall.json", seq=KeyError), 'missing required key "seq"')

    def test_missing_keys_are_one_reason(self):
        c = check_texts([mutate("telemetry-warning.json", hr_q=KeyError, hr_ok=KeyError, skin=KeyError)])
        self.assertEqual(len(c.failures), 1)
        self.assertEqual(c.failures[0]["reasons"], ['$: missing required keys "hr_q", "hr_ok", "skin"'])

    def test_wrong_types(self):
        self.assertFails(mutate("telemetry-warning.json", hr="114.3"), "$.hr: expected number|null, got string")
        self.assertFails(mutate("telemetry-warning.json", seq=4.0), "$.seq: expected integer")
        self.assertFails(mutate("telemetry-warning.json", hr_ok=1), "$.hr_ok: expected boolean")
        self.assertFails(mutate("telemetry-warning.json", why="core"), "$.why: expected array")
        self.assertFails(mutate("telemetry-warning.json", hr_q=None), "$.hr_q: expected number")

    def test_acc_optional_list_of_three_numbers(self):
        for ok in ([-0.686, 0.701, -0.024], [0, 0, 1], None):
            c = check_texts([mutate("telemetry-warning.json", acc=ok)])
            self.assertEqual(c.failures, [], ok)
            self.assertNotIn("acc", c.unknown_keys)
        self.assertPasses(mutate("telemetry-warning.json", acc=KeyError))  # optional: older builds have no acc
        self.assertFails(mutate("telemetry-warning.json", acc=[0.1, 0.2]), "$.acc")
        self.assertFails(mutate("telemetry-warning.json", acc=[0.1, 0.2, 0.3, 0.4]), "$.acc")
        self.assertFails(mutate("telemetry-warning.json", acc=[0.1, "0.2", 0.3]), "$.acc[1]: expected number")
        self.assertFails(mutate("telemetry-warning.json", acc=[0.1, True, 0.3]), "$.acc[1]: expected number")
        self.assertFails(mutate("telemetry-warning.json", acc="0.1,0.2,0.3"), "$.acc: expected array|null")

    def test_nan_and_infinity(self):
        base = example("telemetry-warning.json")
        self.assertFails(base.replace('"hr":114.3', '"hr":NaN'), "non-finite number NaN")
        self.assertFails(base.replace('"skin":35.95', '"skin":Infinity'), "non-finite number Infinity")
        self.assertFails(base.replace('"skin":35.95', '"skin":1e999'), "overflows to infinity")

    def test_enums(self):
        self.assertFails(mutate("telemetry-warning.json", risk="high"), "$.risk: must be one of")
        self.assertFails(mutate("telemetry-warning.json", state="sleeping"), "$.state")
        self.assertFails(mutate("telemetry-warning.json", act_lvl="extreme"), "$.act_lvl")
        self.assertFails(mutate("telemetry-warning.json", why=["core", "mood"]), "$.why[1]")
        self.assertFails(mutate("telemetry-warning.json", wbgt_lim=31), "$.wbgt_lim")
        self.assertFails(mutate("event-fall.json", ev="teleport"), "$.ev")

    def test_ranges_and_ids(self):
        self.assertFails(mutate("telemetry-warning.json", hr_q=1.2), "$.hr_q")
        self.assertFails(mutate("telemetry-warning.json", core=45.0), "$.core")
        self.assertFails(mutate("telemetry-warning.json", dev="robot-01"), "$.dev")
        self.assertFails(mutate("telemetry-warning.json", dev="arm-02/x"), "$.dev")
        self.assertFails(mutate("telemetry-warning.json", dev="arm-" + "x" * 20), "$.dev")
        self.assertFails(mutate("telemetry-warning.json", role="robot"), "$.role")

    def test_must_rules(self):
        self.assertFails(mutate("telemetry-warning.json", hr=None), "hr_ok true => hr is a number")
        self.assertFails(mutate("telemetry-warning.json", core=None), "core null => core_var and psi null")
        self.assertFails(mutate("telemetry-warning.json", state="removed"), "state removed => core, core_var, psi null")
        self.assertFails(mutate("telemetry-warning.json", risk="ok"), "risk ok => why is []")
        self.assertFails(mutate("telemetry-warning.json", wbgt_src="none"), "wbgt null <=> wbgt_src none")
        self.assertFails(mutate("telemetry-warning.json", ts=123456), "tsync true => ts is epoch ms")
        self.assertFails(mutate("event-risk_change.json", prev=KeyError), 'missing required key "prev"')
        self.assertFails(mutate("event-vibrate.json", detail="buzz"), "$.detail")
        self.assertFails(mutate("status.json", fw=KeyError), 'missing required key "fw"')
        self.assertFails(mutate("status.json", ip="not-an-ip"), "$.ip")

    def test_should_rules_warn_and_strict_fails(self):
        self.assertShould(mutate("telemetry-warning.json", hr_q=0.5), "hr_ok true => hr_q >= 0.6")
        self.assertShould(mutate("telemetry-warning.json", tsync=False), "tsync false => ts is uptime")
        self.assertShould(mutate("telemetry-boot-nulls.json", hr_q=0.3), "hr null => hr_q 0")
        self.assertShould(mutate("telemetry-removed.json", act_lvl="moderate"), "state removed => hr, skin")
        self.assertShould(mutate("event-risk_change.json", detail="psi 7.2 core 38.6"), "$.detail")
        self.assertShould(mutate("event-boot.json", detail="fw 0.1.0 sensors ppg,skin"), "$.detail")
        # The DATA-CONTRACT status example (no seq / ts / tsync) is a SHOULD, not a failure.
        self.assertShould(mutate("status.json", seq=KeyError, ts=KeyError, tsync=KeyError),
                          'missing required keys "seq", "ts", "tsync"')

    def test_bad_commands(self):
        self.assertFails(mutate("cmd-vibrate.json", pattern="buzz"), "$.pattern: must be one of", "cmd")
        self.assertFails(mutate("cmd-vibrate.json", pattern=5), "$.pattern: expected string", "cmd")
        self.assertFails(mutate("cmd-vibrate.json", pattern=KeyError), 'missing required key "pattern"', "cmd")
        self.assertFails(mutate("cmd-cooling.json", on="yes"), "$.on: expected boolean", "cmd")
        self.assertFails(mutate("cmd-ping.json", v="1"), "$.v", "cmd")
        self.assertFails(example("cmd-ping.json").replace('"v":1,', '"v":1.0,'), "$.v: expected integer", "cmd")
        self.assertFails(mutate("cmd-ping.json", cmd="cool"), "$.cmd: must be one of", "cmd")
        self.assertFails(mutate("cmd-profile.json", hr_rest="75"), "$.hr_rest", "cmd")
        self.assertFails(mutate("cmd-profile.json", work="extreme"), "$.work", "cmd")
        self.assertFails(mutate("cmd-env.json", amb="34"), "$.amb", "cmd")
        self.assertFails(mutate("telemetry-warning.json"), "$.type", "cmd")

    def test_profile_null_fields_pass(self):
        # The firmware ignores null (checked on the simulator: "# profile hr_rest=68 age=32 work=auto"); so does the hub.
        c = check_texts([mutate("cmd-profile.json", work=None, age=None)], "cmd")
        self.assertEqual(c.failures, [], reasons(c))

    def test_command_in_message_stream_gets_a_hint(self):
        self.assertFails(example("cmd-ping.json"), "check it with --schema cmd")
        self.assertFails(example("env-site.json"), "check it with --schema cmd")

    def test_over_long_lines(self):
        long_tel = mutate("telemetry-warning.json", pad="x" * 600)
        self.assertGreater(len(long_tel), validate.MAX_OUT_BYTES)
        self.assertFails(long_tel, "max 1022")
        self.assertFails(mutate("cmd-ping.json", pad="x" * 500), "max 511", "cmd")
        ok = mutate("telemetry-warning.json", pad="x" * (1022 - len(mutate("telemetry-warning.json", pad=""))))
        self.assertEqual(len(ok), 1022)
        self.assertEqual(check_texts([ok]).failures, [])

    def test_nesting_depth_like_the_hub(self):
        # hub.py _clean: a value deeper than 8 levels -> the whole line is bad. 7 nested lists: scalar at level 8.
        ok = mutate("telemetry-warning.json", x=[[[[[[[1]]]]]]])
        self.assertEqual(check_texts([ok]).failures, [])
        self.assertFails(mutate("telemetry-warning.json", x=[[[[[[[[1]]]]]]]]), "nested 9 levels deep")
        deep = {"a": {"b": {"c": {"d": {"e": {"f": {"g": {"h": {"i": 1}}}}}}}}}
        self.assertFails(mutate("telemetry-warning.json", x=deep), "the hub drops lines deeper than 8")

    def test_command_nesting_like_arduinojson(self):
        # Checked on the simulator: ping + 9 nested lists (10 containers) -> status; 10 nested lists -> "# bad cmd".
        nine = PING[:-1] + ',"x":' + "[" * 9 + "1" + "]" * 9 + "}"
        ten = PING[:-1] + ',"x":' + "[" * 10 + "1" + "]" * 10 + "}"
        self.assertEqual(check_texts([nine], "cmd").failures, [])
        self.assertFails(ten, "nests 11 objects/arrays", "cmd")

    def test_not_json(self):
        self.assertFails("hello", "not JSON")
        self.assertFails('{"v":1,"type":"telemetry"', "not JSON")
        self.assertFails("[1,2,3]", "$: expected object")
        self.assertFails(example("event-fall.json")[:-1] + ',"ev":"fall"}', "duplicate key")

    def test_poison_lines_never_crash_and_all_fail(self):
        c = check_texts(POISON)
        self.assertEqual(len(c.failures), len(POISON), reasons(c))
        self.assertEqual(c.failures[8]["type"], None)  # "type": ["telemetry"] is reported, not a TypeError
        self.assertIn("$.type", " ".join(c.failures[8]["reasons"]))


class NewFields(unittest.TestCase):
    """task, check, demo, fall_st, fall_left_s (telemetry), io (status), the new events and commands (2026-12-16)."""

    assertFails = BadMessagesFail.assertFails
    assertPasses = BadMessagesFail.assertPasses
    assertShould = BadMessagesFail.assertShould

    # ---- captures from before the new fields fail ----
    def test_old_board_telemetry_fails_required(self):
        self.assertFails(example("old-telemetry-board"),
                         '$: missing required keys "task", "check", "demo", "fall_st", "fall_left_s"')

    def test_new_telemetry_without_each_new_key_fails(self):
        for name in ("telemetry-warning", "telemetry-demo", "telemetry-fall-check-board", "telemetry-no-sensors-no-ntp"):
            for key in NEW_TELEMETRY_KEYS:
                with self.subTest(fixture=name, key=key):
                    self.assertFails(mutate(name, **{key: KeyError}), 'missing required key "%s"' % key)
        old = mutate("telemetry-warning", **{k: KeyError for k in NEW_TELEMETRY_KEYS})
        self.assertFails(old, '$: missing required keys "task", "check", "demo", "fall_st", "fall_left_s"')

    def test_old_board_status_without_io_fails(self):
        self.assertFails(example("old-status-board"), 'missing required key "io"')
        self.assertFails(mutate("status", io=KeyError), 'missing required key "io"')
        self.assertFails(mutate("status-board", io=KeyError), 'missing required key "io"')

    # ---- task ----
    def test_task_enum_or_null(self):
        for ok in ("still", "walking", "fast", None):  # worn with task null: seen on the board
            self.assertPasses(mutate("telemetry-warning", task=ok))
        for bad in ("bending", "running", "Walking", "", 1, ["walking"]):
            with self.subTest(task=bad):
                self.assertFails(mutate("telemetry-warning", task=bad), "$.task")

    # ---- check ----
    def test_check_known_unique_names(self):
        self.assertPasses(mutate("telemetry-warning", check=["hr_spike", "air_range"]))
        self.assertPasses(mutate("telemetry-warning", check=list(validate.CHECK_ORDER)))
        self.assertFails(mutate("telemetry-warning", check=None), "$.check: expected array, got null")
        self.assertFails(mutate("telemetry-warning", check="hr_spike"), "$.check: expected array")
        self.assertFails(mutate("telemetry-warning", check=["hr_spike", "battery_low"]), "$.check[1]: must be one of")
        self.assertFails(mutate("telemetry-warning", check=["hr_spike", "hr_spike"]), "$.check")
        self.assertFails(mutate("telemetry-warning", check=[{"hr_spike": 1}]), "$.check[0]")

    def test_check_order_warns(self):
        c = check_texts([mutate("telemetry-warning", check=["air_range", "hr_spike"])])
        self.assertEqual(c.failures, [], reasons(c))
        self.assertIn('check ["air_range","hr_spike"] is not in the order hr_range,hr_spike', warnings(c))
        self.assertTrue(c.passed())
        self.assertFalse(c.passed(strict=True))

    def test_check_only_for_fitted_sensors_should(self):
        base = "telemetry-no-sensors-no-ntp"
        for flag, rule in (("hr_stuck", "sensors.ppg false => no hr_*"),
                           ("skin_range", "sensors.skin false => no skin_*"),
                           ("air_spike", "sensors.amb false => no air_*"),
                           ("imu_stuck", "sensors.imu false => no imu_stuck")):
            with self.subTest(flag=flag):
                self.assertShould(mutate(base, check=[flag]), rule)

    # ---- fall_st / fall_left_s ----
    def test_fall_st_enum_never_null(self):
        self.assertFails(mutate("telemetry-warning", fall_st=None), "$.fall_st")
        self.assertFails(mutate("telemetry-warning", fall_st="falling"), "$.fall_st")

    def test_fall_left_s_int_in_check_and_countdown(self):
        for st in ("check", "countdown"):
            self.assertPasses(mutate("telemetry-warning", fall_st=st, fall_left_s=0))
            self.assertPasses(mutate("telemetry-warning", fall_st=st, fall_left_s=10))
            with self.subTest(fall_st=st):
                self.assertFails(mutate("telemetry-warning", fall_st=st, fall_left_s=None),
                                 "fall_st check or countdown => fall_left_s is an integer")
                self.assertFails(mutate("telemetry-warning", fall_st=st, fall_left_s=3.5), "$.fall_left_s: expected")
                self.assertFails(mutate("telemetry-warning", fall_st=st, fall_left_s=-1), "$.fall_left_s")
                self.assertFails(mutate("telemetry-warning", fall_st=st, fall_left_s="5"), "$.fall_left_s")

    def test_fall_left_s_null_in_none_and_help(self):
        for st in ("none", "help"):
            self.assertPasses(mutate("telemetry-warning", fall_st=st, fall_left_s=None))
            for bad in (0, 5):
                with self.subTest(fall_st=st, left=bad):
                    self.assertFails(mutate("telemetry-warning", fall_st=st, fall_left_s=bad),
                                     "fall_st none or help => fall_left_s null")

    def test_fall_left_s_over_default_timer_should(self):
        self.assertShould(mutate("telemetry-warning", fall_st="check", fall_left_s=16), "check <= 15 s")
        self.assertShould(mutate("telemetry-warning", fall_st="countdown", fall_left_s=31), "countdown <= 30 s")
        self.assertPasses(mutate("telemetry-warning", fall_st="check", fall_left_s=15))
        self.assertPasses(mutate("telemetry-warning", fall_st="countdown", fall_left_s=30))

    def test_fall_left_s_with_demo_timers_should(self):
        # demo on: the flow runs on the demo timers (5 s check, 10 s countdown; fall_flow.h, armband_app.cpp tick)
        self.assertPasses(mutate("telemetry-demo", fall_st="check", fall_left_s=5))
        self.assertPasses(mutate("telemetry-demo", fall_st="countdown", fall_left_s=10))
        self.assertShould(mutate("telemetry-demo", fall_st="check", fall_left_s=6), "demo on => demo fall timers: check <= 5 s")
        self.assertShould(mutate("telemetry-demo", fall_st="countdown", fall_left_s=11),
                          "demo on => demo fall timers: countdown <= 10 s")
        # demo off: 15 s is fine (field timers), as on the real board
        self.assertPasses(example("telemetry-fall-check-board"))

    # ---- demo ----
    def test_demo_null_or_object(self):
        self.assertPasses(example("telemetry-demo"))
        self.assertPasses(example("telemetry-demo-fever-board"))
        self.assertFails(mutate("telemetry-demo", demo=True), "$.demo: expected object|null")
        self.assertFails(mutate("telemetry-demo", demo="on"), "$.demo: expected object|null")
        for key in ("left_s", "sim", "scn"):
            with self.subTest(missing=key):
                self.assertFails(with_demo(**{key: KeyError}), 'missing required key "%s"' % key)

    def test_demo_left_s_whole_seconds(self):
        for ok in (0, 1, 900, 7200):
            self.assertPasses(with_demo(left_s=ok))
        for bad in (-1, 7201, 1.5, "900", None):
            with self.subTest(left_s=bad):
                self.assertFails(with_demo(left_s=bad), "$.demo.left_s")

    def test_demo_sim_ordered_subset_no_repeats(self):
        board = "telemetry-demo-fever-board"
        self.assertPasses(with_demo(board, sim=["hr", "skin", "core"]))
        for bad in (["core", "hr", "skin"], ["skin", "hr", "core"], ["hr", "hr", "core"], ["hr", "skin", "core", "core"],
                    ["hr", "skin", "core", "act"], "core", None):
            with self.subTest(sim=bad):
                self.assertFails(with_demo(board, sim=bad), "$.demo.sim")

    def test_demo_sim_must_list_core(self):
        # In demo mode core is always the virtual worker's (armband_app.cpp demoSim); without "core" a reader would
        # take a virtual core for an estimate from real data.
        self.assertFails(with_demo(sim=["hr", "skin"]), 'does not contain "core"')
        self.assertFails(with_demo(sim=[]), 'does not contain "core"')

    def test_demo_sim_never_replaces_a_real_sensor(self):
        self.assertFails(mutate("telemetry-warning", demo={"left_s": 300, "sim": ["hr", "core"], "scn": []}),
                         "demo.sim lists hr => sensors.ppg false")
        self.assertFails(mutate("telemetry-warning", demo={"left_s": 300, "sim": ["skin", "core"], "scn": []}),
                         "demo.sim lists skin => sensors.skin false")
        self.assertPasses(mutate("telemetry-warning", demo={"left_s": 300, "sim": ["core"], "scn": ["fever"]}))

    def test_demo_scn_known_unique(self):
        for ok in ([], ["heatstroke"], ["dehydrated", "fever"], ["fever", "dehydrated", "heatstroke"]):
            self.assertPasses(with_demo(scn=ok))
        for bad in (["fever", "fever"], ["clear"], ["cold"], ["fever", "dehydrated", "heatstroke", "fever"], None,
                    "fever"):
            with self.subTest(scn=bad):
                self.assertFails(with_demo(scn=bad), "$.demo.scn")

    def test_demo_should_rules(self):
        # ppg false and no demo: hr must be null; with demo.sim "hr" a number is fine (the demo fixtures pass strict).
        self.assertShould(mutate("telemetry-fall-check-board", hr=80.1, hr_q=1, hr_ok=True),
                          "sensors.ppg false => hr null, unless demo.sim lists hr")
        self.assertShould(mutate("telemetry-fall-check-board", skin=34.2), "sensors.skin false => skin null, unless")
        no_hr = json.loads(with_demo(sim=["skin", "core"]))
        no_hr.update(hr=None, hr_q=0, hr_ok=False)
        self.assertShould(json.dumps(no_hr), "demo on and sensors.ppg false => demo.sim lists hr")
        no_skin = json.loads(with_demo(sim=["hr", "core"]))
        no_skin.update(skin=None)
        self.assertShould(json.dumps(no_skin), "demo on and sensors.skin false => demo.sim lists skin")
        self.assertShould(mutate("telemetry-demo", core=None, core_var=None, psi=None),
                          "demo on and not removed => core and core_var set")

    def test_task_should_rules(self):
        self.assertShould(mutate("telemetry-removed", task="still"), "state removed => hr, skin, act, act_lvl, task")
        self.assertShould(mutate("telemetry-no-sensors-no-ntp", task="walking"), "sensors.imu false => act and task")

    # ---- status io ----
    def test_status_io(self):
        self.assertPasses(example("status-board"))
        self.assertPasses(example("status-last-will"))  # the broker's Last Will has no io: fine
        for key in ("vib", "buzzer", "button", "oled"):
            with self.subTest(missing=key):
                io_ = json.loads(example("status"))["io"]
                io_.pop(key)
                self.assertFails(mutate("status", io=io_), 'missing required key "%s"' % key)
        self.assertFails(mutate("status", io={"vib": 1, "buzzer": True, "button": True, "oled": False}),
                         "$.io.vib: expected boolean")
        self.assertFails(mutate("status", io=None), "$.io: expected object")
        self.assertFails(mutate("status", io=[True, True, True, False]), "$.io: expected object")
        c = check_texts([mutate("status", io={"vib": True, "buzzer": True, "button": True, "oled": False, "led": True})])
        self.assertEqual(c.failures, [], reasons(c))  # extra keys inside io are tolerated

    # ---- events ----
    def test_new_events_pass_with_every_detail(self):
        cases = {"fall": ("tree", "rule", "tree+rule", "demo"), "fall_cancel": ("moved", "button", "hub"),
                 "help": ("tree", "rule", "tree+rule", "demo"), "help_clear": ("button", "hub"),
                 "scn": ("fever", "dehydrated", "heatstroke", "clear"),
                 "demo": ("on 60 s", "on 120 s", "on 900 s", "on 7200 s", "off hub", "off timeout")}
        for ev, details in cases.items():
            for d in details:
                with self.subTest(ev=ev, detail=d):
                    self.assertPasses(mutate("event-fall", ev=ev, detail=d))

    def test_new_events_need_a_known_detail(self):
        cases = {"fall": ("slip", "Tree", "tree, rule"), "fall_cancel": ("timeout", "demo"),
                 "help": ("button", "hub"), "help_clear": ("moved", "timeout"), "scn": ("cold", "Fever"),
                 "demo": ("on 59 s", "on 7201 s", "on 900s", "on 0900 s", "on", "off", "off button", "on 900.5 s")}
        for ev, details in cases.items():
            with self.subTest(ev=ev, detail=None):
                self.assertFails(mutate("event-fall", ev=ev, detail=KeyError), 'missing required key "detail"')
            for d in details:
                with self.subTest(ev=ev, detail=d):
                    self.assertFails(mutate("event-fall", ev=ev, detail=d), "$.detail")

    def test_risk_change_demo_off(self):
        self.assertPasses(example("event-risk_change-demo-off"))
        self.assertShould(mutate("event-risk_change-demo-off", risk="caution"), "risk_change 'demo off' => risk ok")
        self.assertShould(mutate("event-risk_change-demo-off", detail="demo of"), "$.detail")

    # ---- commands ----
    def test_demo_command(self):
        head = {"v": 1, "type": "cmd", "cmd": "demo"}
        for ok in ({"on": True}, {"on": True, "ttl_s": 60}, {"on": True, "ttl_s": 7200}, {"on": True, "ttl_s": None},
                   {"on": False}, {"on": False, "ttl_s": 900}):
            with self.subTest(cmd=ok):
                self.assertPasses(json.dumps(dict(head, **ok)), "cmd")
        for bad, expect in (({}, 'missing required key "on"'), ({"on": "true"}, "$.on: expected boolean"),
                            ({"on": 1}, "$.on: expected boolean"), ({"on": True, "ttl_s": 59}, "$.ttl_s"),
                            ({"on": True, "ttl_s": 7201}, "$.ttl_s"), ({"on": True, "ttl_s": 900.5}, "$.ttl_s"),
                            ({"on": True, "ttl_s": "900"}, "$.ttl_s"), ({"on": True, "ttl_s": True}, "$.ttl_s")):
            with self.subTest(cmd=bad):
                self.assertFails(json.dumps(dict(head, **bad)), expect, "cmd")

    def test_scn_command(self):
        for name in ("fever", "dehydrated", "heatstroke", "clear"):
            self.assertPasses('{"v":1,"type":"cmd","cmd":"scn","name":"%s"}' % name, "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"scn"}', 'missing required key "name"', "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"scn","name":"cold"}', "$.name: must be one of", "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"scn","name":["fever"]}', "$.name", "cmd")

    def test_fall_command(self):
        for action in ("test", "cancel"):
            self.assertPasses('{"v":1,"type":"cmd","cmd":"fall","action":"%s"}' % action, "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"fall"}', 'missing required key "action"', "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"fall","action":"trigger"}', "$.action: must be one of", "cmd")
        self.assertFails('{"v":1,"type":"cmd","cmd":"fall","action":"Test"}', "$.action", "cmd")

    def test_new_command_keys_are_known(self):
        c = check_texts(['{"v":1,"type":"cmd","cmd":"demo","on":true,"ttl_s":300}',
                         '{"v":1,"type":"cmd","cmd":"scn","name":"fever"}',
                         '{"v":1,"type":"cmd","cmd":"fall","action":"test"}'], "cmd")
        self.assertEqual(c.unknown_keys, {})
        self.assertTrue(c.passed(strict=True))


class LogsAndStreams(unittest.TestCase):
    def test_hash_lines_skipped(self):
        c = check_texts(["# safedor armband fw 0.1.0", "   # indented log", "", example("event-boot.json"),
                         "# bad cmd ping: v must be 1"])
        self.assertEqual(c.failures, [])
        self.assertEqual(c.logs, 3)
        self.assertEqual(c.blank, 1)
        self.assertEqual(c.messages, 1)

    def test_json_overflow_log_warns(self):
        c = check_texts([example("event-boot.json"), "# json overflow"])
        self.assertIn("json overflow", warnings(c))

    def test_crlf_accepted(self):
        c = validate.Checker()
        c.feed_line(example("status.json").encode() + b"\r\n", "test", 1)
        self.assertEqual(c.failures, [])

    def test_seq_gap_warns_and_strict_fails(self):
        a = mutate("event-fall.json", seq=10)
        b = mutate("event-worn.json", seq=13, ts=json.loads(a)["ts"] + 400)
        c = check_texts([a, b])
        self.assertEqual(c.failures, [])
        self.assertEqual(len(c.warnings), 1)
        self.assertIn("seq gap 10 -> 13", c.warnings[0]["warning"])
        self.assertTrue(c.passed())
        self.assertFalse(c.passed(strict=True))

    def test_data_gap_over_5_s_fails_and_status_does_not_count(self):
        t0 = json.loads(example("telemetry-warning.json"))["ts"]
        a = mutate("telemetry-warning.json", seq=100, ts=t0)
        st = mutate("status.json", seq=101, ts=t0 + 4000)
        b = mutate("telemetry-warning.json", seq=102, ts=t0 + 8000)
        c = check_texts([a, st, b])
        self.assertEqual(len(c.failures), 1, reasons(c))
        self.assertIn("for 8.0 s", reasons(c))
        self.assertIn("at least every 5 s", reasons(c))
        ok = check_texts([a, mutate("event-vibrate.json", seq=101, ts=t0 + 4000),
                          mutate("telemetry-warning.json", seq=102, ts=t0 + 8000)])
        self.assertEqual(ok.failures, [], reasons(ok))

    def test_data_gap_ignored_across_ntp_sync_and_reboot(self):
        a = mutate("telemetry-no-sensors-no-ntp.json", seq=10, ts=20000)
        synced = mutate("telemetry-no-sensors-no-ntp.json", seq=11, ts=1797385814000, tsync=True)
        reboot = mutate("telemetry-no-sensors-no-ntp.json", seq=3, ts=60000)
        c = check_texts([a, synced, reboot])
        self.assertEqual(c.failures, [], reasons(c))

    def test_unknown_key_is_a_note_not_a_failure(self):
        c = check_texts([mutate("telemetry-warning.json", spo2=97)])
        self.assertEqual(c.failures, [])
        self.assertIn("spo2", c.unknown_keys)
        self.assertFalse(c.passed(strict=True))

    def test_too_many_decimals_is_a_note(self):
        c = check_texts([mutate("telemetry-warning.json", skin=35.951234)])
        self.assertEqual(c.failures, [])
        self.assertIn("skin", c.decimals)

    def test_last_will_passes(self):
        self.assertEqual(check_texts([example("status-last-will.json")]).failures, [])

    def test_demo_and_fall_flow_telemetry_are_counted(self):
        c = check_texts([example("telemetry-demo"), example("telemetry-demo-fever-board"),
                         mutate("telemetry-fall-check-board", dev="arm-08"), example("telemetry-fall-countdown"),
                         mutate("telemetry-fall-help", dev="arm-09")])  # another band: no ts gap
        self.assertEqual(c.failures, [], reasons(c))
        s = c.summary(strict=True)
        self.assertEqual(s["demo_telemetry"], 2)
        self.assertEqual(s["by_fall_st"], {"check": 1, "countdown": 1, "help": 1})
        self.assertTrue(s["pass"])  # the demo note is information, not a warning: --strict still passes
        data = (example("telemetry-demo") + "\n" + example("telemetry-fall-check-board") + "\n").encode()
        p = run(["--strict", "--require", "none", "-"], data)
        self.assertEqual(p.returncode, 0, p.stdout)
        self.assertIn(b"note: 1 telemetry messages in demo mode", p.stdout)
        self.assertIn(b"fall flow telemetry: check 1", p.stdout)

    def test_events_are_counted_by_ev(self):
        c = check_texts([example("event-fall"), example("event-help"), example("event-help_clear"),
                         mutate("event-fall", seq=1476, ts=1797390955000, detail="rule")])
        self.assertEqual(c.by_ev, {"fall": 2, "help": 1, "help_clear": 1})
        self.assertEqual(c.summary()["by_ev"], {"fall": 2, "help": 1, "help_clear": 1})

    def test_stdin_mode(self):
        data = ("\n".join(capture_lines()) + "\n").encode()
        p = run(["-"], data)
        self.assertEqual(p.returncode, 0, p.stdout.decode() + p.stderr.decode())
        self.assertIn(b"PASS", p.stdout)
        self.assertIn(b"events: vibrate 1", p.stdout)
        bad = data + mutate("telemetry-warning.json", risk="high").encode() + b"\n"
        p = run(["-"], bad)
        self.assertEqual(p.returncode, 1)
        line = len(capture_lines()) + 1
        self.assertIn(b"FAIL <stdin>:%d telemetry seq=1613: $.risk" % line, p.stdout)

    def test_no_messages_fails(self):
        p = run(["--strict", "-"], b"")
        self.assertEqual(p.returncode, 1, p.stdout)
        self.assertIn(b"0 messages checked, need at least 1", p.stdout)
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "only-logs.jsonl"
            f.write_bytes(b"# safedor armband fw 0.1.0\n# json overflow\n\n")
            p = run([f])
            self.assertEqual(p.returncode, 1, p.stdout)

    def test_live_stream_needs_telemetry_and_status(self):
        p = run(["-"], example("telemetry-warning.json").encode() + b"\n")
        self.assertEqual(p.returncode, 1)
        self.assertIn(b"no status message", p.stdout)
        p = run(["--require", "telemetry", "-"], example("telemetry-warning.json").encode() + b"\n")
        self.assertEqual(p.returncode, 0, p.stdout)

    def test_old_capture_fails_on_the_command_line(self):
        data = (example("old-telemetry-board") + "\n" + example("old-status-board") + "\n").encode()
        for args in (["-"], ["--strict", "-"]):
            p = run(args, data)
            self.assertEqual(p.returncode, 1, p.stdout)
            self.assertIn(b'missing required keys "task", "check", "demo", "fall_st", "fall_left_s"', p.stdout)
            self.assertIn(b'missing required key "io"', p.stdout)

    def test_utf16_and_bom_captures(self):
        text = "\n".join(capture_lines()) + "\n"
        with tempfile.TemporaryDirectory() as d:
            for name, data in (("ps51.jsonl", b"\xff\xfe" + text.replace("\n", "\r\n").encode("utf-16-le")),
                               ("bom.jsonl", b"\xef\xbb\xbf" + text.encode("utf-8"))):
                f = Path(d) / name
                f.write_bytes(data)
                c = validate.Checker()
                validate.check_path(c, f)
                with self.subTest(file=name):
                    self.assertEqual(c.failures, [], reasons(c))
                    self.assertEqual((c.messages, c.logs), (CAPTURE_MSGS, CAPTURE_LOGS))
                    self.assertEqual(len(c.infos), 1)
        p = run(["-"], b"\xff\xfe" + text.encode("utf-16-le"))
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn(b"UTF-16", p.stdout)

    def test_patterns_are_expanded_here(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ("cmd-ping", "cmd-vibrate", "cmd-profile"):
                (Path(d) / (n + ".json")).write_text(example(n) + "\n", encoding="utf-8")
            p = run(["--schema", "cmd", str(Path(d) / "cmd-*.json")])
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            self.assertIn(b"3 messages", p.stdout)
            p = run([str(Path(d) / "nothing-*.json")])
            self.assertEqual(p.returncode, 2)
            self.assertIn(b"no file matches", p.stderr)

    def test_json_report(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "telemetry-danger.json"
            f.write_text(example("telemetry-danger") + "\n", encoding="utf-8")
            p = run(["--json", f])
        self.assertEqual(p.returncode, 0)
        report = json.loads(p.stdout)
        self.assertTrue(report["pass"])
        self.assertEqual(report["by_type"], {"telemetry": 1})
        self.assertEqual(report["by_ev"], {})
        self.assertEqual((report["demo_telemetry"], report["by_fall_st"]), (0, {}))

    def test_quiet_prints_summary_only(self):
        bad = mutate("telemetry-warning.json", risk="high").encode() + b"\n"
        p = run(["--quiet", "--require", "none", "-"], bad)
        self.assertEqual(p.returncode, 1)
        self.assertNotIn(b"FAIL <stdin>", p.stdout)
        self.assertIn(b"failed 1", p.stdout)

    def test_send_shortcuts_and_files(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "cmds.txt"
            f.write_text(example("cmd-profile.json") + "\n\n" + example("cmd-cooling.json") + "\n", encoding="utf-8")
            got = validate.resolve_sends(["ping", "ping-without-v", PING, str(f)])
        self.assertEqual(got, [PING, '{"type":"cmd","cmd":"ping"}', PING, example("cmd-profile.json"),
                               example("cmd-cooling.json")])
        for name in ("demo-on", "demo-off", "scn-fever", "scn-clear", "fall-test", "fall-cancel"):
            self.assertIn(name, validate.SEND_SHORTCUTS)
        for cmd in validate.SEND_SHORTCUTS.values():
            c = check_texts([cmd], "cmd")
            if '"v"' in cmd:
                self.assertEqual(c.failures, [], reasons(c))
                self.assertTrue(c.passed(strict=True), cmd)
            else:
                self.assertIn('missing required key', reasons(c))
        with self.assertRaises(validate.UsageError):
            validate.resolve_sends(["pong"])

    def test_missing_file_is_exit_2(self):
        p = run([ROOT / "no-such-file.jsonl"])
        self.assertEqual(p.returncode, 2)
        p = run(["--json", ROOT / "no-such-file.jsonl"])
        self.assertEqual(p.returncode, 2)
        self.assertFalse(json.loads(p.stdout)["pass"])

    def test_help_shows_examples_and_exit_codes(self):
        p = run(["--help"])
        self.assertIn(b"--serial COM5 --seconds 120", p.stdout)
        self.assertIn(b"Exit codes", p.stdout)


try:
    import serial  # noqa: F401
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False


class FakeBoard:
    """A TCP server that pyserial's socket:// URL reads like a COM port. Sends `payload`, answers a ping line with
    a status line, then closes the connection; unplug=True also stops listening, so the port does not come back."""

    def __init__(self, payload, answer_ping=False, hold_s=0.5, unplug=False):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(2)
        self.port = self.srv.getsockname()[1]
        self.payload, self.answer_ping, self.hold_s, self.unplug = payload, answer_ping, hold_s, unplug
        self.received = b""
        self.done = threading.Event()
        self.t = threading.Thread(target=self.serve, daemon=True)
        self.t.start()

    def serve(self):
        conn, _ = self.srv.accept()
        conn.settimeout(0.2)
        end = threading.Event()
        # pyserial's socket:// open() empties the input buffer right after it connects; bytes sent before that
        # are thrown away. A real COM port open does the same. So wait before "the board" starts talking.
        end.wait(0.5)
        conn.sendall(self.payload)
        waited = 0.0
        while waited < self.hold_s + (3.0 if self.answer_ping else 0.0):
            try:
                data = conn.recv(4096)
                if data:
                    self.received += data
                    if self.answer_ping and b'"cmd":"ping"' in data:
                        conn.sendall(example("status.json").encode() + b"\n")
                        break
            except socket.timeout:
                pass
            end.wait(0.05)
            waited += 0.25
        conn.close()
        if self.unplug:  # no listener any more: a reconnect is refused, like a COM port that is gone
            self.srv.close()
        self.done.set()

    def url(self):
        return "socket://127.0.0.1:%d" % self.port

    def close(self):
        self.done.wait(10)
        self.srv.close()


@unittest.skipUnless(HAVE_SERIAL, "pyserial not installed")
class SerialMode(unittest.TestCase):
    def test_reads_lines_from_a_socket_port(self):
        """A half line first, then real lines. The read window is long enough that a slow CI box still sees all."""
        payload = (b'"tsync":true}\n# safedor armband fw 0.1.0\n' + example("event-boot.json").encode() + b"\n"
                   + example("status.json").encode() + b"\n")
        board = FakeBoard(payload)
        c = validate.Checker()
        validate.check_serial(c, board.url(), 115200, 4.0, io.StringIO())
        board.close()
        self.assertEqual(c.failures, [], reasons(c))
        self.assertEqual(c.skipped, 1)
        self.assertEqual(c.logs, 1)
        self.assertEqual(c.messages, 2)

    def test_send_writes_the_command_and_reads_the_answer(self):
        board = FakeBoard(example("telemetry-warning.json").encode() + b"\n", answer_ping=True)
        c = validate.Checker()
        validate.check_serial(c, board.url(), 115200, 5.0, io.StringIO(), sends=[PING])
        board.close()
        self.assertEqual(c.sent, [PING])
        self.assertIn(PING.encode() + b"\n", board.received)
        self.assertEqual(c.by_type, {"telemetry": 1, "status": 1})

    def test_banner_only_port_fails(self):
        board = FakeBoard(b"# safedor armband fw 0.1.0\n")
        p = run(["--serial", board.url(), "--seconds", "2"])
        board.close()
        self.assertEqual(p.returncode, 1, p.stdout)
        self.assertIn(b"0 messages checked", p.stdout)

    def test_lost_port_fails(self):
        board = FakeBoard(example("telemetry-warning.json").encode() + b"\n" + example("status.json").encode() + b"\n",
                          hold_s=0.3, unplug=True)
        c = validate.Checker()
        validate.check_serial(c, board.url(), 115200, 3.0, io.StringIO())
        board.close()
        self.assertIn("did not come back", reasons(c))

    def test_silent_board_fails_like_hub_offline(self):
        board = FakeBoard(example("telemetry-warning.json").encode() + b"\n" + example("status.json").encode() + b"\n",
                          hold_s=3.0)
        old = validate.HUB_OFFLINE_MS
        validate.HUB_OFFLINE_MS = 1000  # 10 s in the tool; shortened so the test stays fast
        try:
            c = validate.Checker()
            validate.check_serial(c, board.url(), 115200, 2.5, io.StringIO())
        finally:
            validate.HUB_OFFLINE_MS = old
        board.close()
        self.assertIn("no telemetry or event for", reasons(c))

    def test_missing_port_is_exit_2_and_lists_ports(self):
        p = run(["--serial", "COM_DOES_NOT_EXIST", "--seconds", "1"])
        self.assertEqual(p.returncode, 2)
        self.assertIn(b"port COM_DOES_NOT_EXIST not found", p.stderr)
        self.assertIn(b"Serial ports on this PC", p.stderr)
        self.assertNotIn(b"busy", p.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=1)
