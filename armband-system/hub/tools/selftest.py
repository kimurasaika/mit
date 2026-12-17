#!/usr/bin/env python3
"""End-to-end self test of the hub in --sim mode (standard library only).

Runs hub.py --sim headless at high speed with a throw-away database, probes the HTTP API while it
runs (and, as a supervisor would, answers a fall_help alert that is 5 min old with "fall cancel": the simulator has
no button), waits for the simulated shift to end, stops the hub with Ctrl+Break, then checks the database:

  python tools/selftest.py                       # real simulator if built, else tools/fake_device.py
  python tools/selftest.py --fake                # force the Python fake device
  python tools/selftest.py --sim-exe path\\to\\program.exe --speed 200 --duration-min 240
  python tools/selftest.py --body simple --seed 3     # body model (if the simulator has --body), seed
  python tools/selftest.py --arm-no-globe             # armbands without a globe (site WBGT from the robot)

Cooling effect: the hub run (robot really dispatched) is compared with an uncooled run of the same simulator,
same seed and scenario, started directly without the hub: true core 30 min after the dispatch must be lower in
the cooled run. The measured difference is printed; its size is not asserted (it depends on the body model).

It also runs in-process checks on hub.py itself (no simulator needed): hostile device lines through all
three readers (direct ingest, MQTT callback, simulator stdout reader), NaN / Infinity, the dispatch
policy on synthetic timelines (minimum cooling time, re-dispatch cooldown, heat index alone, devices on
different clocks, clock skew), and, with tools/fake_device.py stepped in-process on a test clock: liveness (target
armband or robot silent), pre-emption by danger, environment-only need (site WBGT never dispatches, own-globe WBGT
gets a capped job that a body reason at warning pre-empts, that missing data never holds and that ends 15 min after
its dispatch even if the robot never arrives: robot_not_arrived), the environment-only cooldown, a bounded
release_held for body jobs (data_missing), stale site env (no release on missing data), demo mode and the fall flow
(demo / scn / fall commands, the new telemetry and status fields, the fall_help alert) and the strict command
contract. The 4-h run also checks that no auto dispatch came from site WBGT alone, that no job with a body reason kept
the robot long after the worker's last body reason and that no environment-only job outlived its cap, and prints
every dispatch / release with the true core at that time. With the fake device, hostile lines also come from the live
devices (--poison).

Prints PASS / FAIL per check and exits 0 only when every check passes.
"""
import argparse
import importlib.util
import json
import os
import shutil
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

HUB_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HUB = os.path.join(HUB_DIR, "hub.py")
FAKE = os.path.join(HUB_DIR, "tools", "fake_device.py")
REAL = os.path.normpath(os.path.join(HUB_DIR, "..", "firmware", ".pio", "build", "native", "program.exe"))
RANK = {"ok": 0, "caution": 1, "warning": 2, "danger": 3}
SUPERVISOR_MS = 300000  # hub run: a fall_help alert this old (device time) is answered with "fall cancel"
FALL_SRCS = ("tree", "rule", "tree+rule", "demo")  # contract: detail of the band's "fall" / "help" events

results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print("%-4s %s%s" % ("PASS" if ok else "FAIL", name, (" - " + detail) if detail else ""), flush=True)


def info(text):
    print("INFO %s" % text, flush=True)


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def http(url, data=None, timeout=10):
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def read_stream(url, want=3, timeout=10):
    """Read SSE 'data:' lines; return the parsed messages."""
    out = []
    t_end = time.time() + timeout
    with urllib.request.urlopen(url, timeout=timeout) as r:
        while time.time() < t_end and len(out) < want:
            line = r.readline()
            if not line:
                break
            line = line.decode("utf-8", "replace").strip()
            if line.startswith("data: "):
                try:
                    out.append(json.loads(line[6:]))
                except ValueError:
                    pass
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--sim-exe", help="simulator exe (default: real one if built, else fake_device.py)")
    p.add_argument("--fake", action="store_true", help="use tools/fake_device.py")
    p.add_argument("--speed", type=float, default=200)
    p.add_argument("--duration-min", type=float, default=240)
    p.add_argument("--seed", type=int, default=1, help="simulator seed (hub run and uncooled run)")
    p.add_argument("--body", default="jos3", help="armband body model, passed through hub --sim --body when the "
                                                  "simulator has --body (default %(default)s; 'none' = do not ask)")
    p.add_argument("--cool-window-min", type=float, default=30, help="compare true core this long after dispatch")
    p.add_argument("--arm-sensors", default=None, help="armband sensors for the hub run and the uncooled run "
                                                       "(default: hub.py DEFAULT_ARM_SENSORS, with the globe)")
    p.add_argument("--arm-no-globe", action="store_true", help="armbands without a globe (hub.py --arm-no-globe): "
                                                               "they run on the robot's site WBGT")
    p.add_argument("--tmp", help="folder for the throw-away DB and hub log (default: system temp)")
    p.add_argument("--keep", action="store_true", help="keep the DB and log")
    a = p.parse_args()
    if a.body and a.body.lower() == "none":
        a.body = None

    exe = FAKE if a.fake else (a.sim_exe or (REAL if os.path.isfile(REAL) else FAKE))
    exe = os.path.abspath(exe)
    sys.dont_write_bytecode = True  # leave no __pycache__ in the project
    m = load_module("safedor_hub_selftest", HUB)
    if a.arm_no_globe:
        a.arm_sensors = m.ARM_SENSORS_NO_GLOBE
    a.arm_sensors = a.arm_sensors or m.DEFAULT_ARM_SENSORS
    info("armband sensors: %s (%s)" % (a.arm_sensors, "own globe, wbgt_src local" if "globe" in a.arm_sensors.split(",")
                                       else "no globe: site WBGT from the robot"))
    a.body_pass = bool(a.body) and m.sim_has_option(exe, "--body")
    a.body_label = (a.body if a.body_pass else "built-in") if os.path.basename(exe).lower() != "fake_device.py" \
        else "fake simple model"
    if a.body_pass and a.body_label == "fake simple model":
        info("body model: --body %s passed, but fake_device.py always runs its own simple model" % a.body)
    elif a.body_pass:
        info("body model: --body %s (passed through hub --sim)" % a.body)
    else:
        info("body model: this simulator has no --body option, so its built-in model runs%s"
             % (" (asked for %s)" % a.body if a.body else ""))
    work = tempfile.mkdtemp(prefix="safedor-selftest-", dir=a.tmp)
    db = os.path.join(work, "selftest.db")
    hub_log = os.path.join(work, "hub.log")
    port = free_port()
    base = "http://127.0.0.1:%d" % port
    info("simulator: %s" % exe)
    info("speed x%g, %g simulated min (~%.0f s real), port %d, db %s"
         % (a.speed, a.duration_min, a.duration_min * 60 / max(a.speed, 1), port, db))

    cmd = [sys.executable, HUB, "--sim", "--sim-exe", exe, "--speed", str(a.speed), "--duration-min",
           str(a.duration_min), "--port", str(port), "--db", db, "--seed", str(a.seed), "--arm-sensors", a.arm_sensors]
    if a.body:
        cmd += ["--body", a.body]  # the hub passes it on only if the simulator has --body
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
    fake = os.path.basename(exe).lower() == "fake_device.py"
    env = dict(os.environ)
    if fake:
        env["SAFEDOR_FAKE_POISON"] = "1"  # the fake devices also send hostile lines
        info("fake devices send poison lines too (SAFEDOR_FAKE_POISON=1)")
    logf = open(hub_log, "w", encoding="utf-8")
    hub = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, creationflags=flags, env=env)
    t_start = time.time()
    try:
        # ---- wait for the web server --------------------------------------------------------
        st = None
        for _ in range(100):
            if hub.poll() is not None:
                break
            try:
                code, body = http(base + "/api/state", timeout=2)
                if code == 200:
                    st = json.loads(body)
                    break
            except (urllib.error.URLError, OSError):
                pass
            time.sleep(0.2)
        check("hub starts and serves /api/state", st is not None,
              "" if st else "hub exited, see %s" % hub_log)
        if st is None:
            return finish(a, work, hub, logf)

        code, body = http(base + "/")
        check("GET / returns the dashboard", code == 200 and b"SafeFlow" in body, "HTTP %s" % code)

        msgs = read_stream(base + "/api/stream", want=5, timeout=15)
        check("GET /api/stream delivers live messages (SSE)", len(msgs) >= 1,
              "%d messages, types %s" % (len(msgs), sorted({m.get("type") for m in msgs})))

        status_line = raw_request(port, b"POST /api/cmd HTTP/1.1\r\nHost: x\r\nContent-Type: application/json\r\n"
                                        b"Content-Length: abc\r\nConnection: close\r\n\r\n{}")
        check("POST /api/cmd with a non-numeric Content-Length -> HTTP 400", b" 400 " in status_line,
              status_line.decode("latin-1") or "no response")
        code, body = http(base + "/api/history?dev=arm-02&since=inf")
        check("GET /api/history?since=inf -> HTTP 400", code == 400, "HTTP %s" % code)
        code, body = http(base + "/api/cmd", b'{"dev":"arm-03","cmd":"vibrate","pattern":NaN}')
        check("POST /api/cmd with NaN in the body -> HTTP 400", code == 400, "HTTP %s" % code)

        # ---- probe while running ------------------------------------------------------------
        devs = {}
        sent_vibrate = sent_long = False
        a.supervisor = []  # fall_help alerts this test answered like a person: (dev, alert since, HTTP code)
        deadline = t_start + a.duration_min * 60 / max(a.speed, 1) + 120
        while time.time() < deadline:
            code, body = http(base + "/api/state")
            st = json.loads(body)
            devs = st["devices"]
            # The PC sim has no button: a fall flow that reaches help stays there. Act as the supervisor on the
            # dashboard ("Cancel alert" = fall cancel) once the alert is SUPERVISOR_MS old (device time), so a sim that
            # clears help by itself (simulated long press) gets there first.
            for al in st.get("alerts", []):
                key = (al.get("dev"), al.get("since"))
                if al.get("alert") != "fall_help" or any(s[:2] == key for s in a.supervisor):
                    continue
                if (st.get("now_t") or 0) - (al.get("since") or 0) >= SUPERVISOR_MS:
                    code, _ = http(base + "/api/cmd", json.dumps({"dev": al["dev"], "cmd": "fall",
                                                                 "action": "cancel"}).encode())
                    a.supervisor.append(key + (code,))
                    info("supervisor: %s fall_help since %s -> POST fall cancel, HTTP %s" % (al["dev"], hm(key[1]),
                                                                                            code))
            if not sent_vibrate and "arm-03" in devs:
                code, body = http(base + "/api/cmd", json.dumps({"dev": "arm-03", "cmd": "vibrate",
                                                                 "pattern": "test"}).encode())
                check("POST /api/cmd vibrate test to arm-03 accepted", code == 200, body.decode()[:120])
                sent_vibrate = True
            if not sent_long and "robot-01" in devs:
                # The firmware refuses a cool target over 23 bytes (DEV_ID_MAX 24): the hub must say 400, not keep a
                # manual job for it and re-send the refused command every 10 s.
                code, body = http(base + "/api/cmd", json.dumps({"dev": "robot-01", "cmd": "cool", "on": True,
                                                                 "target": "arm-" + "x" * 26}).encode())
                check("POST /api/cmd cool with a 30-char target -> HTTP 400 (firmware takes 1-23)", code == 400,
                      "HTTP %s %s" % (code, body.decode()[:120]))
                sent_long = True
            running = [s for s in st["sources"] if s.get("running")]
            if not running and st["sources"]:
                break
            time.sleep(1.0)
        info("simulation finished after %.0f s real" % (time.time() - t_start))
        check("/api/state lists arm-02, arm-03, robot-01",
              all(d in devs for d in ("arm-02", "arm-03", "robot-01")), ", ".join(sorted(devs)))
        codes = [s.get("code") for s in st["sources"]]
        check("every sim process exited with code 0", all(c == 0 for c in codes), "codes %s" % codes)

        code, body = http(base + "/api/history?dev=arm-02&limit=100")
        rows = json.loads(body).get("rows", []) if code == 200 else []
        check("GET /api/history?dev=arm-02 returns rows (with the demo marker demo_sim)",
              code == 200 and len(rows) > 0 and "demo_sim" in rows[0], "%d rows" % len(rows))
        code, body = http(base + "/api/events?limit=20")
        evs = json.loads(body).get("events", []) if code == 200 else []
        check("GET /api/events returns events", code == 200 and len(evs) > 0, "%d events" % len(evs))
        code, body = http(base + "/api/export.csv?dev=arm-02")
        lines = body.decode("utf-8", "replace").splitlines() if code == 200 else []
        check("GET /api/export.csv?dev=arm-02 returns CSV (with a demo_sim column)", code == 200 and len(lines) > 10
              and lines[0].startswith("time_iso,") and "demo_sim" in lines[0].split(","), "%d lines" % len(lines))
        code, body = http(base + "/api/state")
        try:
            json.loads(body, parse_constant=strict_const)
            strict = True
        except ValueError as e:
            strict = str(e)
        check("GET /api/state is strict JSON (no NaN / Infinity)", strict is True, "" if strict is True else strict)
        c = st["counts"]
        info("ingest counts: %s" % json.dumps(c))
        check("no command refused by a device's strict parser (firmware json_io / fake_device)",
              c.get("cmd_rejected", -1) == 0, "cmd_rejected %s" % c.get("cmd_rejected"))
        sim = st.get("sim") or {}
        check("hub reports the body model it passed (/api/state sim)", sim.get("body_passed") == a.body_pass,
              json.dumps(sim))
        if st.get("bad_samples"):
            info("bad line samples: %s" % st["bad_samples"])
        if fake:
            check("live poison lines counted as bad, ingest went on to the end", c.get("bad", 0) > 0
                  and c.get("nonfinite", 0) > 0, "bad %s, nonfinite %s" % (c.get("bad"), c.get("nonfinite")))
    finally:
        rc = stop_hub(hub)
    check("hub stops cleanly on Ctrl+Break (exit code 0)", rc == 0, "exit code %s" % rc)
    s = socket.socket()
    try:
        port_free = s.connect_ex(("127.0.0.1", port)) != 0
    finally:
        s.close()
    check("port %d is free after stop" % port, port_free)
    db_checks(db, a, m)
    cooling_effect_checks(db, exe, a, work)
    inproc_checks(work, m)
    return finish(a, work, None, logf)


def strict_const(name):
    raise ValueError("not strict JSON: %s" % name)


def raw_request(port, data, timeout=5):
    """Send raw bytes, return the HTTP status line (b"" if the server closed without answering)."""
    s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    out = b""
    try:
        s.sendall(data)
        while True:
            chunk = s.recv(4096)
            if not chunk:
                break
            out += chunk
    except OSError:
        pass
    finally:
        s.close()
    return out.split(b"\r\n", 1)[0]


def stop_hub(hub):
    if hub.poll() is None:
        try:
            if os.name == "nt":
                os.kill(hub.pid, signal.CTRL_BREAK_EVENT)
            else:
                hub.send_signal(signal.SIGINT)
            hub.wait(20)
        except subprocess.TimeoutExpired:
            hub.kill()
            hub.wait(5)
            return "killed"
    return hub.returncode


def db_checks(db, a, m):
    c = sqlite3.connect(db)
    c.row_factory = sqlite3.Row
    q = lambda sql, *args: c.execute(sql, args).fetchall()  # noqa: E731

    counts = {r["dev"]: r["n"] for r in q("SELECT dev, COUNT(*) n FROM telemetry GROUP BY dev")}
    check("telemetry stored from all 3 devices", all(counts.get(d, 0) > 0 for d in ("arm-02", "arm-03", "robot-01")),
          json.dumps(counts))

    arm = q("SELECT t, risk, cooling, wbgt_src, core, truth_core, hr, hr_ok, truth_hr FROM telemetry "
            "WHERE dev='arm-02' ORDER BY t, id")
    first_warn = next((r["t"] for r in arm if RANK.get(r["risk"], -1) >= 2), None)
    peak = max((RANK.get(r["risk"], -1) for r in arm), default=-1)
    check("arm-02 reaches warning or danger", first_warn is not None,
          "first at %s, peak %s" % (hm(first_warn), [k for k, v in RANK.items() if v == peak]))

    cool_cmds = [json.loads(r["raw"]) for r in q("SELECT raw FROM cmds WHERE dev='robot-01' AND cmd='cool' ORDER BY id")]
    disp = [x for x in cool_cmds if x.get("on") is True and x.get("target") == "arm-02"]
    rel = [x for x in cool_cmds if x.get("on") is False]
    check("hub dispatched robot-01 to arm-02 (cool on)", len(disp) > 0, "%d cool-on, %d cool-off" % (len(disp), len(rel)))

    rob = q("SELECT t, mode, target FROM telemetry WHERE dev='robot-01' ORDER BY t, id")
    t_going = next((r["t"] for r in rob if r["mode"] == "going" and r["target"] == "arm-02"), None)
    t_cool = next((r["t"] for r in rob if r["mode"] == "cooling" and r["target"] == "arm-02"
                   and t_going is not None and r["t"] >= t_going), None)
    check("robot-01 goes going -> cooling for arm-02", t_going is not None and t_cool is not None,
          "going %s, cooling %s" % (hm(t_going), hm(t_cool)))

    arm_cool_cmd = q("SELECT COUNT(*) n FROM cmds WHERE dev='arm-02' AND cmd='cooling' AND raw LIKE '%\"on\":true%'")[0]["n"]
    t_c = next((r["t"] for r in arm if r["cooling"] == 1), None)
    check("arm-02 received cooling on (cmd sent + telemetry cooling=true)", arm_cool_cmd > 0 and t_c is not None,
          "%d cmds, first cooling=true at %s" % (arm_cool_cmd, hm(t_c)))

    # (No "risk falls after cooling" check here: in full_shift the scheduled breaks lower the risk too. The
    # cooling effect is measured against an uncooled run of the same seed in cooling_effect_checks.)

    globe = "globe" in a.arm_sensors.split(",")
    src = {r["wbgt_src"]: r["n"] for r in q("SELECT wbgt_src, COUNT(*) n FROM telemetry WHERE dev='arm-02' GROUP BY wbgt_src")}
    if globe:
        check("arm-02 has its own globe: telemetry wbgt_src 'local' (never 'site')",
              src.get("local", 0) > 0 and not src.get("site"), json.dumps(src))
    else:
        check("arm-02 without a globe: telemetry gets wbgt_src 'site' (site env delivered)", src.get("site", 0) > 0,
              json.dumps(src))
    env_n = q("SELECT COUNT(*) n FROM cmds WHERE cmd='env'")[0]["n"]
    info("site env sent %d times" % env_n)

    fall_flow_checks(q, a)

    vib = q("SELECT detail FROM events WHERE dev='arm-03' AND ev='vibrate'")
    check("manual command round trip: arm-03 answered with a vibrate event", any("test" in (r["detail"] or "")
                                                                                 for r in vib),
          "%d vibrate events, details %s" % (len(vib), sorted({r["detail"] for r in vib})))

    hub_ev = q("SELECT ev, COUNT(*) n FROM events WHERE dev='hub' GROUP BY ev")
    info("hub decisions: %s" % {r["ev"]: r["n"] for r in hub_ev})
    dispatch_policy_checks(q, m)
    # honest accuracy view (simulation truth)
    pairs = [(r["core"], r["truth_core"]) for r in arm if r["core"] is not None and r["truth_core"] is not None]
    if pairs:
        mae = sum(abs(x - y) for x, y in pairs) / len(pairs)
        worst = max(abs(x - y) for x, y in pairs)
        info("arm-02 core estimate vs truth: mean abs error %.3f C, worst %.3f C, n=%d" % (mae, worst, len(pairs)))
    else:
        info("no _truth values in telemetry (simulator run without --truth?)")
    hp = [(r["hr"], r["truth_hr"]) for r in arm if r["hr_ok"] == 1 and r["hr"] is not None and r["truth_hr"] is not None]
    if hp:
        info("arm-02 trusted HR vs truth: mean abs error %.1f bpm, n=%d, untrusted share %.0f%%"
             % (sum(abs(x - y) for x, y in hp) / len(hp), len(hp),
                100.0 * sum(1 for r in arm if not r["hr_ok"]) / max(1, len(arm))))
    c.close()


def fall_flow_checks(q, a):
    """Fall flow in the hub run (docs/HUB.md section 8). arm-03 (shade_light) has a scheduled fall: the band's "fall"
    event must carry a contract detail, and any help it reaches must end (the sim has no button: a simulated long press
    or the supervisor's fall cancel above). arm-02 (full_shift) has no fall in its scenario: it must never reach help.
    No fall_help alert may be left at the end, and every worker's last fall_st must be "none" (missing = older
    firmware without a fall flow)."""
    fev = q("SELECT dev, t, ev, detail FROM events WHERE dev IN ('arm-02', 'arm-03') AND ev IN "
            "('fall', 'fall_cancel', 'help', 'help_clear') ORDER BY t, id")

    def flow(dev):
        return ", ".join("%s %s %s" % (hm(r["t"]), r["ev"], r["detail"]) for r in fev if r["dev"] == dev) or "none"

    falls = [r for r in fev if r["dev"] == "arm-03" and r["ev"] == "fall"]
    check("arm-03 fall event (scheduled fall) with a contract detail (%s)" % " | ".join(FALL_SRCS),
          falls and all(r["detail"] in FALL_SRCS for r in falls), flow("arm-03"))
    check("arm-02 (full_shift, no fall in the scenario) never reaches fall help",
          not any(r["dev"] == "arm-02" and r["ev"] == "help" for r in fev), "arm-02: %s" % flow("arm-02"))
    hub_ev = [json.loads(r["raw"]) for r in q("SELECT raw FROM events WHERE dev='hub' AND ev IN ('fall_help', "
                                              "'alert_clear') ORDER BY t, id")]
    raised = [e for e in hub_ev if e.get("ev") == "fall_help"]
    cleared = [e for e in hub_ev if e.get("ev") == "alert_clear" and e.get("alert") == "fall_help"]
    last = {}
    for dev in ("arm-02", "arm-03"):
        rows = q("SELECT raw FROM telemetry WHERE dev=? ORDER BY t DESC, id DESC LIMIT 1", dev)
        last[dev] = json.loads(rows[0]["raw"]).get("fall_st") if rows else None
    unended = [r for r in fev if r["ev"] == "help" and not any(
        x["dev"] == r["dev"] and x["ev"] == "help_clear" and x["t"] >= r["t"] for x in fev)]
    sup = getattr(a, "supervisor", [])
    check("every fall help ends: help_clear after each help, every fall_help alert cleared, last fall_st none",
          not unended and len(cleared) == len(raised) and all(v in (None, "none") for v in last.values())
          and all(s[2] == 200 for s in sup),
          "fall_help alerts %d raised / %d cleared, last fall_st %s, supervisor fall cancel %s" % (
              len(raised), len(cleared), last,
              ", ".join("%s@%s HTTP %s" % (s[0], hm(s[1]), s[2]) for s in sup) or "none"))


BODY = ("psi", "core", "hr", "skin")


def body_level(r):
    """Body-level need in one stored telemetry row (independent of hub.py): danger, or warning with a body reason or
    with no reasons known."""
    rk = RANK.get(r["risk"], -1)
    if rk >= 3:
        return True
    if rk < 2:
        return False
    try:
        why = json.loads(r["why"]) if r["why"] else None
    except ValueError:
        why = None
    return not isinstance(why, list) or not why or any(w in BODY for w in why)


def own_globe_wbgt(r):
    try:
        why = json.loads(r["why"]) if r["why"] else []
    except ValueError:
        why = []
    return RANK.get(r["risk"], -1) == 2 and isinstance(why, list) and "wbgt" in why and r["wbgt_src"] == "local"


def dispatch_policy_checks(q, m):
    """The 4-h run: every auto dispatch has a body reason or WBGT by the worker's own globe (never site WBGT alone),
    and no auto job keeps the robot on a worker much longer than the minimum cooling + calm hold after the worker's
    last body reason. Prints every dispatch with the true core at that time."""
    tel = {}
    for dev in ("arm-02", "arm-03"):
        tel[dev] = q("SELECT t, risk, why, wbgt, wbgt_src, state, truth_core, core FROM telemetry WHERE dev=? "
                     "ORDER BY t, id", dev)
    evs = q("SELECT t, ev, target, detail, raw FROM events WHERE dev='hub' AND ev IN ('dispatch', 'release', 'preempt', "
            "'target_offline', 'robot_offline', 'cmd_refused', 'manual_dispatch', 'manual_stop', 'dispatch_adopt') "
            "ORDER BY t, id")
    adv = q("SELECT t, ev, target FROM events WHERE dev='hub' AND ev IN ('heat_advisory', 'advisory_clear') ORDER BY t, id")

    def at(dev, t):
        rows, best = tel.get(dev) or [], None
        for r in rows:  # rows are few thousand; linear is fine
            if r["t"] > t:
                break
            best = r
        return best

    bad, lines = [], []
    jobs, cur = [], None  # [target, start, end, end_reason, priority at dispatch (None: adopted / manual)]
    for e in evs:
        raw = json.loads(e["raw"]) if e["raw"] else {}
        if e["ev"] in ("dispatch", "preempt", "manual_dispatch", "dispatch_adopt"):
            if cur is not None:
                cur[2], cur[3] = e["t"], "pre-empted" if e["ev"] == "preempt" else e["ev"]
                jobs.append(cur)
            cur = [e["target"], e["t"], None, None, raw.get("priority") if e["ev"] == "dispatch" else None]
            r = at(e["target"], e["t"])
            if e["ev"] in ("dispatch", "preempt"):
                ok = r is not None and (body_level(r) or own_globe_wbgt(r))
                if not ok:
                    bad.append("%s %s" % (hm(e["t"]), e["target"]))
                lines.append("%s %s -> %s at %s: risk %s why %s wbgt %s (%s), true core %s C, est. core %s C%s" % (
                    e["ev"], raw.get("robot", "?"), e["target"], hm(e["t"]), r and r["risk"], r and r["why"],
                    r and r["wbgt"], r and r["wbgt_src"], fmt2(r and r["truth_core"]), fmt2(r and r["core"]),
                    " [priority %s]" % raw["priority"] if "priority" in raw else ""))
        elif cur is not None and e["target"] == cur[0]:
            cur[2], cur[3] = e["t"], e["ev"]
            jobs.append(cur)
            r = at(e["target"], e["t"])
            lines.append("%s %s at %s: true core %s C | %s" % (e["ev"], e["target"], hm(e["t"]),
                                                              fmt2(r and r["truth_core"]), (e["detail"] or "")[:150]))
            cur = None
    end_t = max((rows[-1]["t"] for rows in tel.values() if rows), default=None)
    if cur is not None:
        cur[2], cur[3] = end_t, "run end"
        jobs.append(cur)
    for ln in lines:
        info("dispatch log: " + ln)
    n_d = sum(1 for e in evs if e["ev"] == "dispatch")
    n_r = sum(1 for e in evs if e["ev"] == "release")
    n_p = sum(1 for e in evs if e["ev"] == "preempt")
    info("4-h run: %d dispatches, %d releases, %d pre-emptions, %d heat advisories (%d cleared); robot jobs: %s" % (
        n_d, n_r, n_p, sum(1 for x in adv if x["ev"] == "heat_advisory"),
        sum(1 for x in adv if x["ev"] == "advisory_clear"),
        ", ".join("%s %s-%s (%.1f min, %s)" % (j[0], hm(j[1]), hm(j[2]), (j[2] - j[1]) / 60000.0, j[3]) for j in jobs)
        or "none"))
    check("4-h run: no auto dispatch on WBGT from the site alone (each has a body reason or WBGT by its own globe)",
          not bad, "%d dispatches/pre-emptions, bad: %s" % (n_d + n_p, ", ".join(bad) or "none"))
    # No auto job keeps the robot long after the worker's last body reason: at most MIN_COOL + CALM_HOLD (+ the robot's
    # travel and the 2 s telemetry period). For a job with a body reason, periods with the band removed are missing
    # data (rule 3: the release is held) and do not count as "no body reason", but only for RELEASE_HOLD_MAX_MS (then
    # the hub must release it). A pure environment-only job (dispatched at priority 1, no body reason during it) is
    # checked on its own: it never had body evidence, so band-removed time counts, and it must end ENV_JOB_MAX_MS
    # after its dispatch at the latest (rule 3b cap).
    limit = m.MIN_COOL_MS + m.CALM_HOLD_MS + 3 * 60000
    env_limit = m.ENV_JOB_MAX_MS + 60000
    worst, env_worst, n_env = (0, None), (0, None), 0
    for tgt, t0, t1, why, prio in jobs:
        rows = [r for r in tel.get(tgt) or [] if t0 <= r["t"] <= t1]
        if prio == 1 and not any(body_level(r) for r in rows):
            n_env += 1
            removed = sum(1 for r in rows if r["state"] == "removed")
            if t1 - t0 > env_worst[0]:
                env_worst = (t1 - t0, "%s job %s-%s, ended by %s, %d of %d rows band removed" % (
                    tgt, hm(t0), hm(t1), why, removed, len(rows)))
            continue
        start, removed_since = t0, None
        for r in rows:
            if r["state"] == "removed":
                removed_since = r["t"] if removed_since is None else removed_since
            else:
                removed_since = None
            held = removed_since is not None and r["t"] - removed_since <= m.RELEASE_HOLD_MAX_MS
            if body_level(r) or held:
                start = r["t"]
            elif r["t"] - start > worst[0]:
                worst = (r["t"] - start, "%s job %s-%s, no body reason since %s" % (tgt, hm(t0), hm(t1), hm(start)))
    check("4-h run: no auto job with a body reason keeps the robot more than %d min after the worker's last body "
          "reason (band-removed time excluded for at most %d min)" % (limit // 60000, m.RELEASE_HOLD_MAX_MS // 60000),
          worst[0] <= limit, "longest %.1f min%s" % (worst[0] / 60000.0, (" (%s)" % worst[1]) if worst[1] else ""))
    check("4-h run: no environment-only job lasts more than %d min (band-removed time counted)"
          % (m.ENV_JOB_MAX_MS // 60000), env_worst[0] <= env_limit, "%d environment-only jobs, longest %.1f min%s" % (
              n_env, env_worst[0] / 60000.0, (" (%s)" % env_worst[1]) if env_worst[1] else ""))


# ------------------------------------------------------------------------------------------------
# Cooling effect: the hub run (robot dispatched for real) against an uncooled run of the same seed.
# ------------------------------------------------------------------------------------------------
def sim_cmdline(exe, args):
    return ([sys.executable, "-u", exe] if exe.lower().endswith(".py") else [exe]) + list(args)


def uncooled_run(exe, a, work):
    """arm-02 as hub.py --sim starts it (same scenario, seed, sensors, body model), but alone, at full speed and with
    no command at all: no robot, no cooling. Returns (exit code, {ts: (truth core, estimated core)}, stderr tail)."""
    args = ["--role", "armband", "--dev", "arm-02", "--scenario", "full_shift", "--speed", "0",
            "--duration-min", str(a.duration_min), "--seed", str(a.seed), "--sensors", a.arm_sensors, "--truth"]
    if a.body_pass:
        args += ["--body", a.body]
    path = os.path.join(work, "uncooled.jsonl")
    try:
        with open(path, "wb") as f:
            p = subprocess.run(sim_cmdline(exe, args), stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.PIPE,
                               timeout=900)
        rc, err = p.returncode, (p.stderr or b"").decode("utf-8", "replace").strip()[-300:]
    except (OSError, subprocess.SubprocessError) as e:
        return None, {}, "%s: %s" % (type(e).__name__, e)
    rows = {}
    with open(path, "rb") as f:
        for raw in f:
            if not raw.startswith(b"{"):
                continue
            try:
                msg = json.loads(raw)
            except ValueError:
                continue
            if msg.get("type") == "telemetry" and isinstance(msg.get("ts"), int):
                tr = msg.get("_truth") if isinstance(msg.get("_truth"), dict) else {}
                rows[msg["ts"]] = (tr.get("core"), msg.get("core"))
    return rc, rows, err


def value_at(series, t, idx, tol=10000):
    """Value idx of the last sample at or before t (within tol ms) in [(t, v1, v2), ...] sorted by t."""
    best = None
    for row in series:
        if row[0] > t:
            break
        best = row
    if best is None or t - best[0] > tol or best[idx] is None:
        return None
    return best[idx]


def fmt2(v):
    return "--" if v is None else "%.2f" % v


def cooling_effect_checks(db, exe, a, work):
    c = sqlite3.connect(db)
    c.row_factory = sqlite3.Row
    try:
        ev = c.execute("SELECT t FROM events WHERE dev='hub' AND ev='dispatch' AND target='arm-02' "
                       "ORDER BY t, id LIMIT 1").fetchone()
        arm = c.execute("SELECT t, truth_core, core, cooling FROM telemetry WHERE dev='arm-02' ORDER BY t, id").fetchall()
    finally:
        c.close()
    win = int(a.cool_window_min * 60000)
    t_d = ev["t"] if ev else None
    check("cooling effect: hub dispatched the robot to arm-02 (start of the comparison)", t_d is not None,
          "dispatch at %s" % hm(t_d))
    if t_d is None:
        return
    t_e = t_d + win
    end_t = arm[-1]["t"] if arm else None
    check("cooling effect: the run covers %g min after the dispatch" % a.cool_window_min,
          end_t is not None and end_t >= t_e, "dispatch %s + %g min = %s, run ends %s" % (
              hm(t_d), a.cool_window_min, hm(t_e), hm(end_t)))
    cooled = [(r["t"], r["truth_core"], r["core"]) for r in arm]
    cool_s = 2 * sum(1 for r in arm if t_d <= r["t"] <= t_e and r["cooling"] == 1)
    check("cooling effect: arm-02 was cooled within %g min after the dispatch (telemetry cooling=true)"
          % a.cool_window_min, cool_s > 0, "cooled %.1f of %g min" % (cool_s / 60.0, a.cool_window_min))
    t0 = time.time()
    rc, ref, err = uncooled_run(exe, a, work)
    check("cooling effect: uncooled run of the same seed (no hub, no commands) ran to the end",
          rc == 0 and len(ref) > 0, "exit %s, %d telemetry rows, %.0f s%s" % (
              rc, len(ref), time.time() - t0, (" | " + err) if err and rc != 0 else ""))
    if not ref:
        return
    ref_s = sorted((t, v[0], v[1]) for t, v in ref.items())
    c0, u0 = value_at(cooled, t_d, 1), value_at(ref_s, t_d, 1)
    check("cooling effect: both runs have the same true core at the dispatch (same seed, same scenario)",
          c0 is not None and u0 is not None and abs(c0 - u0) <= 0.02, "cooled run %s C, uncooled run %s C at %s"
          % (fmt2(c0), fmt2(u0), hm(t_d)))
    c1, u1 = value_at(cooled, t_e, 1), value_at(ref_s, t_e, 1)
    body = a.body_label
    check("cooling effect: true core %g min after the dispatch is lower in the cooled run" % a.cool_window_min,
          c1 is not None and u1 is not None and c1 < u1,
          "cooled %s C vs uncooled %s C at %s: %s C (robot cooled %.1f of the %g min; body model %s)" % (
              fmt2(c1), fmt2(u1), hm(t_e), "--" if c1 is None or u1 is None else "%+.2f" % (c1 - u1),
              cool_s / 60.0, a.cool_window_min, body))
    diffs = [(r[0], r[1] - ref[r[0]][0]) for r in cooled
             if t_d <= r[0] <= t_e and r[1] is not None and r[0] in ref and ref[r[0]][0] is not None]
    if diffs:
        tm, dm = min(diffs, key=lambda x: x[1])
        info("cooling effect: largest true-core difference in the window %+.2f C at %s (n=%d)" % (dm, hm(tm), len(diffs)))
    e1, f1 = value_at(cooled, t_e, 2), value_at(ref_s, t_e, 2)
    info("cooling effect: armband ESTIMATED core at %s: cooled %s C vs uncooled %s C" % (hm(t_e), fmt2(e1), fmt2(f1)))


# ------------------------------------------------------------------------------------------------
# In-process checks on hub.py (no web server, no simulator): robustness and dispatch policy.
# ------------------------------------------------------------------------------------------------
T_SIM = 1797382800000  # 2026-12-16T08:00:00+07:00, the simulator's default start


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestSource:
    """Stands in for a source: records every command the hub sends."""
    kind, name = "test", "test"

    def __init__(self):
        self.cmds = []

    def send_cmd(self, dev, cmd):
        self.cmds.append((dev, dict(cmd)))
        return True

    def send_env(self, env, devs):
        pass

    def info(self):
        return {"name": self.name, "kind": self.kind}


class FakeMqttMsg:
    def __init__(self, topic, payload):
        self.topic, self.payload = topic, payload


def new_hub(m, store, argv=("--mqtt", "127.0.0.1:1")):
    h = m.Hub(m.parse_args(list(argv)), store)
    src = TestSource()
    h.sources.append(src)
    return h, src


def tel(dev, role, seq, ts, **kw):
    msg = {"v": 1, "type": "telemetry", "dev": dev, "role": role, "seq": seq, "ts": ts, "tsync": True}
    msg.update(kw)
    return json.dumps(msg, separators=(",", ":"))


def inproc_checks(work, m):
    fd = load_module("safedor_fake_selftest", FAKE)
    db = os.path.join(work, "inproc.db")
    store = m.Store(db)
    try:
        poison_checks(m, fd, store, work)
        policy_checks(m, store)
        clock_skew_checks(m, store)
        worlds = []
        liveness_checks(m, fd, store, worlds)
        preempt_checks(m, fd, store, worlds)
        env_only_checks(m, fd, store, worlds)
        env_stale_checks(m, fd, store, worlds)
        demo_fall_checks(m, fd, store, worlds)
        contract_checks(m, fd, store, worlds)
        refusal_checks(m, fd, store)
        dup_event_checks(m, store)
        check("in-process: SQLite writer thread still alive after poison", store.thread.is_alive())
    finally:
        store.close()
    c = sqlite3.connect(db)
    try:
        n = {d: c.execute("SELECT COUNT(*) FROM telemetry WHERE dev=? AND seq>=1000", (d,)).fetchone()[0]
             for d in ("arm-90", "robot-90", "robot-66", "arm-91")}
    finally:
        c.close()
    check("in-process: valid rows after the poison lines are stored", all(v == 5 for v in n.values()), json.dumps(n))


def dup_event_checks(m, store):
    """The firmware re-sends an event whose MQTT delivery it could not confirm: the hub keeps one copy, and a late
    event does not move the device's seq back (which would count lost messages)."""
    h, src = new_hub(m, store)
    dev = "arm-77"
    for s in (10, 11, 12):
        h.ingest(tel(dev, "armband", s, 1797000000000 + s * 2000), src)
    ev = {"v": 1, "type": "event", "dev": dev, "role": "armband", "seq": 11, "ts": 1797000022000, "tsync": True,
          "ev": "fall", "detail": "tree"}
    line = json.dumps(ev)
    h.ingest(line, src)  # late copy of seq 11 (first time the hub sees this event)
    h.ingest(line, src)  # same event again
    h.ingest(tel(dev, "armband", 13, 1797000026000), src)
    r = h.devices[dev]
    check("in-process: re-sent event counted once (dup_events 1)", h.counts.get("dup_events") == 1,
          json.dumps(h.counts.get("dup_events")))
    check("in-process: late event does not count lost messages", r["lost"] == 0 and r["seq"] == 13,
          "lost %s seq %s" % (r["lost"], r["seq"]))
    mq = m.MqttLink.__new__(m.MqttLink)  # no broker: only the send_cmd guard is tested
    mq.client, mq.connected = object(), False  # publish() on this object would raise
    check("in-process: MQTT send_cmd while disconnected returns False and publishes nothing",
          mq.send_cmd(dev, {"v": 1, "type": "cmd", "cmd": "ping"}) is False)


def poison_checks(m, fd, store, work):
    h, src = new_hub(m, store)
    extra = ['{"v":1,"type":"telemetry","dev":"%(dev)s","x":' + "[" * 20 + "]" * 20 + "}",
             '{"v":1,"type":"telemetry","dev":"%(dev)s","role":"%(role)s","seq":99999999999999999999999,"ts":1e300}',
             '{"v":1,"type":"telemetry","dev":"%(dev)s","role":"%(role)s","risk":"warning","why":[["psi"]],'
             '"state":"\\ud800","core":1e400}']
    lines = fd.POISON + extra
    errors = []
    for dev, role in (("arm-90", "armband"), ("robot-90", "robot")):
        for p in lines:
            try:
                h.ingest(p % {"dev": dev, "role": role}, src)
            except Exception as e:  # noqa: BLE001
                errors.append("%s: %s" % (type(e).__name__, e))
        for k in range(5):
            kw = {"risk": "warning", "why": ["psi"]} if role == "armband" else {"mode": "idle", "target": None}
            h.ingest(tel(dev, role, 1000 + k, T_SIM + k * 2000, **kw), src)
    check("in-process: ingest() never raises on poison lines", not errors, "; ".join(errors[:3]))
    seqs = {d: h.devices.get(d, {}).get("seq") for d in ("arm-90", "robot-90")}
    check("in-process: direct ingest goes on after poison", all(v == 1004 for v in seqs.values()), json.dumps(seqs))

    # MQTT callback: wrong-typed target on a robot topic, then valid messages on the same link
    link = m.MqttLink(h, "127.0.0.1:1")
    raised = None
    try:
        link._on_message(None, None, FakeMqttMsg("safedor/v1/robot-66/telemetry",
                                                 b'{"v":1,"role":"robot","mode":"cooling","target":["x"]}'))
        link._on_message(None, None, FakeMqttMsg("safedor/v1/robot-66/telemetry", b"[" * 5000))
        for k in range(5):
            link._on_message(None, None, FakeMqttMsg("safedor/v1/robot-66/telemetry", json.dumps(
                {"v": 1, "role": "robot", "seq": 1000 + k, "ts": T_SIM + k * 2000, "mode": "idle"}).encode()))
    except Exception as e:  # noqa: BLE001
        raised = "%s: %s" % (type(e).__name__, e)
    r66 = h.devices.get("robot-66", {})
    check("in-process: MQTT callback survives poison (target list, deep nesting)",
          raised is None and r66.get("seq") == 1004, raised or "seq %s" % r66.get("seq"))

    # Simulator stdout reader thread: a device process that prints poison, then valid lines
    pfile = os.path.join(work, "poison_lines.txt")
    with open(pfile, "w", encoding="utf-8", newline="\n") as f:
        for p in lines:
            f.write(p % {"dev": "arm-91", "role": "armband"} + "\n")
        for k in range(5):
            f.write(tel("arm-91", "armband", 1000 + k, T_SIM + k * 2000, risk="ok", why=[]) + "\n")
    script = os.path.join(work, "poison_device.py")
    with open(script, "w", encoding="utf-8") as f:
        f.write("import os, sys\nsys.stdout.write(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),"
                " 'poison_lines.txt'), encoding='utf-8').read())\nsys.stdout.flush()\n")
    sp = m.SimProcess(h, script, "arm-91", "armband", "poison", m.parse_args(["--sim", "--no-truth"]))
    sp.start()
    t_end = time.time() + 20
    while sp.returncode is None and time.time() < t_end:
        time.sleep(0.05)
    sp.stop()
    r91 = h.devices.get("arm-91", {})
    check("in-process: simulator reader thread survives poison and reads to EOF",
          sp.returncode == 0 and r91.get("seq") == 1004, "code %s, seq %s" % (sp.returncode, r91.get("seq")))

    # NaN / Infinity: stored as null, /api/state stays strict JSON
    h.ingest('{"v":1,"type":"telemetry","dev":"arm-92","role":"armband","seq":1,"ts":%d,"tsync":true,'
             '"hr":NaN,"core":Infinity,"skin":-Infinity,"psi":1e999,"risk":"ok","why":[]}' % T_SIM, src)
    st = h.state()
    try:
        json.dumps(st, allow_nan=False)
        strict = True
    except ValueError as e:
        strict = str(e)
    t92 = st["devices"].get("arm-92", {}).get("telemetry") or {}
    check("in-process: NaN/Infinity become null, state() is strict JSON",
          strict is True and t92.get("hr") is None and t92.get("core") is None and t92.get("risk") == "ok"
          and st["counts"]["nonfinite"] >= 1, "strict %s, hr %r, nonfinite %s" % (
              strict, t92.get("hr"), st["counts"]["nonfinite"]))
    check("in-process: poison counted as bad lines", st["counts"]["bad"] >= 10, "bad %d" % st["counts"]["bad"])


def cool_cmds(src, start, robot):
    return [c for d, c in src.cmds[start:] if d == robot and c.get("cmd") == "cool"]


def policy_checks(m, store):
    # Devices on different clocks: robot on simulated time (a day ahead), armband on the real clock.
    h, src = new_hub(m, store)
    for k in range(5):
        h.ingest(tel("robot-71", "robot", k, T_SIM + k * 2000, mode="idle", target=None), src)
        h.ingest(tel("arm-71", "armband", k, int(time.time() * 1000), risk="warning", why=["psi"]), src)
    st = h.state()["devices"]
    sent = [c for c in cool_cmds(src, 0, "robot-71") if c.get("on") and c.get("target") == "arm-71"]
    check("in-process: real-clock armband next to a simulated robot is online and gets the robot",
          st["arm-71"]["online"] and st["robot-71"]["online"] and len(sent) >= 1,
          "arm online %s, robot online %s, cool-on %d" % (st["arm-71"]["online"], st["robot-71"]["online"], len(sent)))

    # Heat index alone (resting worker, hot site) does not call the robot; a body reason does.
    h, src = new_hub(m, store)
    for k in range(10):
        h.ingest(tel("robot-61", "robot", k, T_SIM + k * 2000, mode="idle", target=None), src)
        h.ingest(tel("arm-61", "armband", k, T_SIM + k * 2000, risk="warning", why=["hi"], act_lvl="rest"), src)
    n_hi = len(cool_cmds(src, 0, "robot-61"))
    h.ingest(tel("arm-61", "armband", 10, T_SIM + 20000, risk="warning", why=["hi", "psi"]), src)
    h.ingest(tel("robot-61", "robot", 10, T_SIM + 20000, mode="idle", target=None), src)
    n_body = len(cool_cmds(src, 0, "robot-61"))
    check("in-process: warning from heat index alone does not dispatch; with psi it does",
          n_hi == 0 and n_body >= 1, "cool cmds: hi only %d, hi+psi %d" % (n_hi, n_body))

    # Shuttle guard: minimum cooling time, re-dispatch cooldown, danger bypass, hi-only warning counts as calm.
    h, src = new_hub(m, store)
    robot = {"mode": "idle", "target": None, "until": None}
    s = {"phase": 1}
    seen = 0
    t = T_SIM
    for k in range(4000):
        t = T_SIM + k * 2000
        for dev, c in src.cmds[seen:]:
            if dev == "robot-51" and c.get("cmd") == "cool":
                if c.get("on"):
                    robot.update(mode="going", target=c.get("target"), until=t + 30000)
                    if s["phase"] == 2:
                        s.update(phase=3, d2=t)
                    elif s["phase"] == 4:
                        s.update(phase=5, d4=t)
                elif robot["mode"] != "idle":
                    robot.update(mode="returning", until=t + 30000)
                    if s["phase"] == 1:
                        s.update(phase=2, r1=t)
                    elif s["phase"] == 3:
                        s.update(phase=4, r3=t)
        seen = len(src.cmds)
        if s["phase"] == 5:
            break
        if robot["until"] is not None and t >= robot["until"]:
            robot.update(mode="cooling" if robot["mode"] == "going" else "idle", until=None)
            if robot["mode"] == "idle":
                robot["target"] = None
        if robot["mode"] == "cooling":
            s.setdefault("cs%d" % s["phase"], t)
        ph = s["phase"]
        if ph in (1, 3):
            cs = s.get("cs%d" % ph)
            calm = cs is not None and t >= cs + 180000
            risk, why = (("caution", ["psi"]) if ph == 1 else ("warning", ["hi"])) if calm else ("warning", ["psi"])
        elif ph == 2:
            risk, why = ("warning", ["psi"]) if t >= s["r1"] + 180000 else ("caution", ["wbgt"])
        else:
            risk, why = ("danger", ["core"]) if t >= s["r3"] + 60000 else ("ok", [])
        h.ingest(tel("robot-51", "robot", k, t, mode=robot["mode"], target=robot["target"]), src)
        h.ingest(tel("arm-51", "armband", k, t, risk=risk, why=why), src)
    mn, cd = m.MIN_COOL_MS, m.REDISPATCH_COOLDOWN_MS
    ok1 = "r1" in s and "cs1" in s and mn <= s["r1"] - s["cs1"] <= mn + 10000
    check("in-process: robot cools at least %d min before release" % (mn // 60000), ok1,
          "cooled %.1f min" % ((s["r1"] - s["cs1"]) / 60000.0) if "r1" in s and "cs1" in s else "phase %s" % s["phase"])
    ok2 = "d2" in s and cd <= s["d2"] - s["r1"] <= cd + 4000
    check("in-process: no re-dispatch to the same worker for %d min after release" % (cd // 60000), ok2,
          "re-dispatch %.1f min after release (worker back at warning after 3 min)" % ((s["d2"] - s["r1"]) / 60000.0)
          if "d2" in s else "phase %s" % s["phase"])
    ok3 = "r3" in s and "cs3" in s and s["r3"] - s["cs3"] <= mn + 10000
    check("in-process: warning from heat index only counts as calm for release", ok3,
          "released %.1f min after cooling start" % ((s["r3"] - s["cs3"]) / 60000.0) if ok3 else "phase %s" % s["phase"])
    ok4 = "d4" in s and s["d4"] - (s["r3"] + 60000) <= 4000
    check("in-process: danger dispatches at once despite the cooldown", ok4,
          "%.0f s after danger" % ((s["d4"] - s["r3"] - 60000) / 1000.0) if "d4" in s else "phase %s" % s["phase"])


def clock_skew_checks(m, store):
    """The hub stamps its decisions with a device's extrapolated clock (last ts + receive age x pace). At high sim
    speed a release can be stamped seconds ahead of the device's next message. Seen in the 4-h run at x200: the robot's
    next report (still "cooling", sent before it took the cool off) was 1.8 s "older" than the stop, and the hub
    adopted the job it had just ended. Here: release stamped 3 s ahead, then messages with an older time."""
    h, src = new_hub(m, store)
    wall = [T_SIM]
    h.clock = lambda: wall[0]
    env = {"risk": "warning", "why": ["wbgt"], "wbgt": 33.0, "wbgt_src": "local", "wbgt_lim": 32.0, "state": "working"}
    for k in range(5):
        wall[0] = T_SIM + k * 2000
        h.ingest(tel("robot-81", "robot", k, T_SIM + k * 2000, mode="cooling", target="arm-81"), src)
        h.ingest(tel("arm-81", "armband", k, T_SIM + k * 2000, **env), src)
    d = h.dispatch.get("robot-81")
    pre = d is not None and d.get("adopted")
    wall[0] = T_SIM + 8000 + 3000  # 3 s of device time with no message: the hub's clocks run 3 s ahead
    if d is not None:
        d["need"], d["body_seen"] = "env", False
        actions = []
        with h.lock:
            h._release("robot-81", d, actions, "auto", "test: release with a skewed clock")
        h._run_actions(actions)
    n0 = len(src.cmds)
    h.ingest(tel("robot-81", "robot", 5, T_SIM + 10000, mode="cooling", target="arm-81"), src)  # sent before cool off
    h.ingest(tel("arm-81", "armband", 5, T_SIM + 10000, **env), src)
    adopted = "robot-81" in h.dispatch
    h.ingest(tel("robot-81", "robot", 6, T_SIM + 10500, mode="idle", target=None), src)
    h.ingest(tel("arm-81", "armband", 6, T_SIM + 10500, **env), src)
    ons = [c for dv, c in src.cmds[n0:] if dv == "robot-81" and c.get("cmd") == "cool" and c.get("on")]
    check("in-process: a message stamped just before the hub's release (extrapolated clock) is not adopted as a job "
          "and does not end the re-dispatch cooldown", pre and not adopted and not ons and "arm-81" in h.state()["cooldown"],
          "precondition adopted job %s, re-adopted %s, cool-on after release %d, cooldown %s" % (
              pre, adopted, len(ons), sorted(h.state()["cooldown"])))


# ------------------------------------------------------------------------------------------------
# Fake world: hub.Hub + tools/fake_device.py devices stepped in-process on a test clock.
# ------------------------------------------------------------------------------------------------
class WorldSource:
    """Source for a FakeWorld: hub commands go to the fake devices as command lines (like the simulator's stdin)."""
    kind, name = "test", "fake-world"

    def __init__(self):
        self.devs = {}       # dev -> fake_device.Device
        self.synthetic = {}  # dev -> {"cooling": bool}: armbands whose telemetry the test writes itself
        self.cmds = []       # (world ms, dev, cmd) for every command the hub sent
        self.now = 0

    def send_cmd(self, dev, cmd):
        self.cmds.append((self.now, dev, dict(cmd)))
        d = self.devs.get(dev)
        if d is not None:
            d.pending.append(json.dumps(cmd, separators=(",", ":")))
            return True
        if dev in self.synthetic:
            if cmd.get("cmd") == "cooling" and isinstance(cmd.get("on"), bool):
                self.synthetic[dev]["cooling"] = cmd["on"]
            return True
        return False

    def send_env(self, env, armband_devs):
        line = dict(env)
        line["type"], line["cmd"] = "cmd", "env"
        text = json.dumps(line, separators=(",", ":"))
        for dev in armband_devs:
            if dev in self.devs:
                self.devs[dev].pending.append(text)

    def info(self):
        return {"name": self.name, "kind": self.kind}


class FakeWorld:
    """hub.Hub with fake_device.Device objects stepped 1 s at a time. hub.clock = the world's clock (pace 1), so
    hours of policy run in about a second, deterministically, with no real waiting."""

    def __init__(self, m, fd, store, specs, seed=1):
        self.h = m.Hub(m.parse_args(["--mqtt", "127.0.0.1:1"]), store)
        self.src = WorldSource()
        self.h.sources.append(self.src)
        self.ms = 0
        self.h.clock = lambda: T_SIM + self.ms
        self.events = []  # (world ms, hub event message)
        orig = self.h._hub_event

        def record(*args, **kw):
            msg = orig(*args, **kw)
            self.events.append((self.ms, msg))
            return msg

        self.h._hub_event = record
        self.devs = {}
        self.seq = {}
        for dev, role, scen, extra in specs:
            if role == "synthetic":
                self.src.synthetic[dev] = {"cooling": False}
                continue
            out = []
            argv = ["--role", role, "--dev", dev, "--scenario", scen, "--seed", str(seed), "--speed", "0",
                    "--truth"] + list(extra)
            d = fd.Device(fd.parse_args(argv), out=out.append)
            d.outbox, d.pending = out, []
            self.devs[dev] = self.src.devs[dev] = d
        for d in self.devs.values():
            d.boot()
        self._flush()

    def _flush(self):
        for dev, d in self.devs.items():
            lines = list(d.outbox)
            del d.outbox[:]
            for ln in lines:
                self.h.ingest(ln, self.src, hint_dev=dev)  # like SimProcess: "#" log lines belong to this device

    def synth(self, dev, **kw):
        """One armband telemetry line written by the test (risks the fake physiology does not produce)."""
        self.seq[dev] = self.seq.get(dev, 0) + 1
        msg = {"v": 1, "type": "telemetry", "dev": dev, "role": "armband", "seq": self.seq[dev], "ts": T_SIM + self.ms,
               "tsync": True, "cooling": self.src.synthetic[dev]["cooling"], "wbgt": 31.0, "wbgt_src": "site",
               "wbgt_lim": 30.0, "state": "working"}
        msg.update(kw)
        self.h.ingest(json.dumps(msg, separators=(",", ":")), self.src)

    def step(self, synth=None):
        for d in self.devs.values():
            cmds, d.pending = d.pending, []
            for c in cmds:
                d.command(c)
            d.step(1000)
        self.ms += 1000
        self.src.now = self.ms
        self._flush()
        if synth is not None and self.ms % 2000 == 0:
            synth(self)
        self.h.tick()

    def run_to(self, minute, synth=None):
        while self.ms < int(minute * 60000):
            self.step(synth)

    def evs(self, name, since=0, until=None):
        return [(t, e) for t, e in self.events if e.get("ev") == name and t >= since and (until is None or t <= until)]

    def cmds(self, dev, name=None, since=0, until=None, **match):
        return [(t, c) for t, d, c in self.src.cmds if d == dev and (name is None or c.get("cmd") == name)
                and t >= since and (until is None or t <= until) and all(c.get(k) == v for k, v in match.items())]

    def bad_cmds(self):
        return sum(d.bad_cmds for d in self.devs.values())


def mmss(ms):
    return "-" if ms is None else "%d:%02d" % (ms // 60000, (ms // 1000) % 60)


def first(items):
    return items[0] if items else (None, None)


ARM02 = ("arm-02", "armband", "full_shift", ["--sensors", "ppg,skin,imu,amb"])
ROBOT01 = ("robot-01", "robot", "full_shift", [])


def liveness_checks(m, fd, store, worlds):
    live, real = m.LIVENESS_MS, m.LIVENESS_REAL_MIN_MS
    # 1. Target armband silent 40:00-46:00 while the robot cools it.
    w = FakeWorld(m, fd, store, [(ARM02[0], ARM02[1], ARM02[2], ARM02[3] + ["--silent", "40-46"]), ROBOT01])
    worlds.append(w)
    w.run_to(40)
    d = w.h.dispatch.get("robot-01")
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    check("liveness (fake devices): precondition robot-01 cools arm-02 at 40:00",
          d is not None and d["target"] == "arm-02" and rt.get("mode") == "cooling",
          "job %s, robot %s %s" % (d and d["target"], rt.get("mode"), rt.get("target")))
    w.run_to(45)
    t_al, e_al = first(w.evs("target_offline"))
    t_off, _ = first(w.cmds("robot-01", "cool", since=40 * 60000, on=False))
    ok = t_al is not None and 40 * 60000 + live <= t_al <= 40 * 60000 + live + 5000
    check("liveness: arm-02 silent while targeted -> target_offline alert after %d s" % (live // 1000), ok,
          "alert at %s (silent from 40:00 + %d s)%s" % (mmss(t_al), live // 1000,
                                                        " | " + e_al["detail"] if e_al else ""))
    check("liveness: target_offline -> robot cool off sent and the job ended",
          t_off is not None and t_al is not None and abs(t_off - t_al) <= 1000 and "robot-01" not in w.h.dispatch
          and bool(w.cmds("arm-02", "cooling", since=t_al or 0, until=(t_al or 0) + 1000, on=False)),
          "cool off at %s, job %s" % (mmss(t_off), w.h.dispatch.get("robot-01", {}).get("target")))
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    resent = w.cmds("robot-01", "cool", since=(t_al or 0) + 1000, until=46 * 60000, on=True)
    check("liveness: no dispatch to the silent armband, robot back to idle",
          not resent and rt.get("mode") == "idle" and "target_offline:arm-02" in w.h.alerts,
          "cool-on while silent %d, robot %s, alert active %s" % (len(resent), rt.get("mode"),
                                                                 "target_offline:arm-02" in w.h.alerts))
    w.run_to(48)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "target_offline"])
    check("liveness: target_offline clears when arm-02 reports again",
          t_cl is not None and 46 * 60000 <= t_cl <= 46 * 60000 + 5000 and not w.h.alerts,
          "cleared at %s" % mmss(t_cl))
    info("liveness: after the drop-out arm-02 risk %s, robot job %s (%d dispatch events after 46:00)" % (
        (w.h.devices["arm-02"]["telemetry"] or {}).get("risk"), w.h.dispatch.get("robot-01", {}).get("target"),
        len(w.evs("dispatch", since=46 * 60000))))

    # 2. Robot silent 40:00-50:00 while it cools arm-02.
    w = FakeWorld(m, fd, store, [ARM02, (ROBOT01[0], ROBOT01[1], ROBOT01[2], ["--silent", "40-50"])])
    worlds.append(w)
    w.run_to(40)
    d = w.h.dispatch.get("robot-01")
    check("liveness: precondition robot-01 cools arm-02 at 40:00 (second run)", d is not None and d["target"] == "arm-02",
          "job %s" % (d and d["target"]))
    w.run_to(45)
    t_al, e_al = first(w.evs("robot_offline"))
    ok = t_al is not None and 40 * 60000 + live <= t_al <= 40 * 60000 + live + 5000
    check("liveness: robot silent -> robot_offline alert after %d s" % (live // 1000), ok,
          "alert at %s%s" % (mmss(t_al), " | " + e_al["detail"] if e_al else ""))
    arm_off = w.cmds("arm-02", "cooling", since=t_al or 0, until=(t_al or 0) + 1000, on=False)
    st = w.h.state()
    check("liveness: robot_offline -> arm-02 cooling off, job ended, robot unavailable on /api/state",
          bool(arm_off) and "robot-01" not in w.h.dispatch and st["devices"]["robot-01"]["unavailable"] is True
          and any(a["alert"] == "robot_offline" for a in st["alerts"]),
          "cooling off %d, job %s, unavailable %s" % (len(arm_off), w.h.dispatch.get("robot-01", {}).get("target"),
                                                       st["devices"]["robot-01"]["unavailable"]))
    w.run_to(50)
    ons = w.cmds("robot-01", "cool", since=(t_al or 0) + 1000, until=50 * 60000, on=True)
    check("liveness: no dispatch while the robot is offline", not ons and "robot-01" not in w.h.dispatch,
          "cool-on sent %d" % len(ons))
    w.run_to(52)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "robot_offline"])
    need = m.need_priority(w.h.devices["arm-02"]["telemetry"] or {})
    t_re, _ = first(w.evs("dispatch", since=50 * 60000))
    ok = (t_cl is not None and 50 * 60000 <= t_cl <= 50 * 60000 + 5000
          and not w.h.devices["robot-01"]["unavail"] and (need == 0 or t_re is not None))
    check("liveness: robot reports again -> alert clears, available again%s" % (
        ", dispatched to arm-02" if need else ""), ok,
        "cleared at %s, re-dispatch at %s (arm-02 priority %d)" % (mmss(t_cl), mmss(t_re), need))

    # 3. Manual job: target silent -> alert, but the job a person started stays.
    w = FakeWorld(m, fd, store, [(ARM02[0], ARM02[1], ARM02[2], ARM02[3] + ["--silent", "20-25"]), ROBOT01])
    worlds.append(w)
    w.run_to(5)
    code, res = w.h.manual_cmd({"dev": "robot-01", "cmd": "cool", "target": "arm-02", "on": True})
    w.run_to(24)
    t_al, _ = first(w.evs("target_offline"))
    d = w.h.dispatch.get("robot-01")
    offs = w.cmds("robot-01", "cool", since=5 * 60000, until=25 * 60000, on=False)
    check("liveness: manual job with a silent target -> alert raised, job kept",
          code == 200 and t_al is not None and d is not None and d["manual"] and not offs,
          "manual %s, alert at %s, job %s, cool off %d" % (code, mmss(t_al), d and d["target"], len(offs)))
    info("liveness thresholds: %d s device time and at least %.1f s real time" % (live // 1000, real / 1000.0))


def preempt_checks(m, fd, store, worlds):
    # arm-11: warning from WBGT only (own globe: an environment-only job, priority 1) from the start (gets the robot),
    # then danger (psi) at 10:00. arm-12: ok, danger (core, psi) at 5:00, warning (psi) at 13:00.
    # (An environment-only job ends after MIN_COOL_MS of cooling, ~11:00 here, so the danger comes before that.)
    def synth(w):
        t = w.ms / 60000.0
        if t < 10:
            w.synth("arm-11", risk="warning", why=["wbgt"], wbgt=33.0, wbgt_src="local")
        else:
            w.synth("arm-11", risk="danger", why=["psi"], wbgt=33.0, wbgt_src="local")
        if t < 5:
            w.synth("arm-12", risk="ok", why=[])
        elif t < 13:
            w.synth("arm-12", risk="danger", why=["core", "psi"])
        else:
            w.synth("arm-12", risk="warning", why=["psi"])

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-11", "synthetic", "", []), ("arm-12", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(4.5, synth)
    d = w.h.dispatch.get("robot-01")
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    check("pre-emption (fake robot): precondition robot-01 cools arm-11 (warning from WBGT only, own globe)",
          d is not None and d["target"] == "arm-11" and rt.get("mode") == "cooling", "job %s, robot %s %s" % (
              d and d["target"], rt.get("mode"), rt.get("target")))
    w.run_to(8, synth)
    t_p, e_p = first(w.evs("preempt"))
    on12 = w.cmds("robot-01", "cool", since=5 * 60000, until=5 * 60000 + 4000, on=True, target="arm-12")
    off11 = w.cmds("arm-11", "cooling", since=5 * 60000, until=5 * 60000 + 4000, on=False)
    check("pre-emption: danger (body reason) takes the robot from a WBGT-only job at once",
          t_p is not None and 5 * 60000 <= t_p <= 5 * 60000 + 4000 and on12 and off11,
          "preempt at %s, cool on arm-12 %d, arm-11 cooling off %d%s" % (
              mmss(t_p), len(on12), len(off11), " | " + e_p["detail"] if e_p else ""))
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    d = w.h.dispatch.get("robot-01") or {}
    check("pre-emption: robot re-targets and cools arm-12 (armband gets cooling on)",
          rt.get("mode") == "cooling" and rt.get("target") == "arm-12" and w.src.synthetic["arm-12"]["cooling"],
          "robot %s %s, arm-12 cooling %s" % (rt.get("mode"), rt.get("target"), w.src.synthetic["arm-12"]["cooling"]))
    cs = d.get("cool_start")
    protect_end = (cs - T_SIM + m.MIN_COOL_MS) if cs is not None else None
    w.run_to(25, synth)
    pre = w.evs("preempt")
    mid = [t for t, _ in pre if 5 * 60000 + 4000 < t < (protect_end or 0)]
    t2 = next((t for t, _ in pre if t >= (protect_end or 0)), None)
    check("pre-emption: no ping-pong - a danger job keeps the robot %d min of cooling" % (m.MIN_COOL_MS // 60000),
          protect_end is not None and not mid, "pre-emptions inside the protected time: %d (protected until %s)" % (
              len(mid), mmss(protect_end)))
    check("pre-emption: after that, danger (arm-11) pre-empts the lower-priority job (arm-12 at warning)",
          t2 is not None and protect_end is not None and t2 - protect_end <= 4000 and len(pre) == 2,
          "second pre-emption at %s, %d in total" % (mmss(t2), len(pre)))

    # Manual jobs are never pre-empted.
    def synth2(w):
        w.synth("arm-11", risk="warning", why=["wbgt"], wbgt=33.0, wbgt_src="local")
        w.synth("arm-12", risk="ok" if w.ms < 10 * 60000 else "danger", why=[] if w.ms < 10 * 60000 else ["core"])

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-11", "synthetic", "", []), ("arm-12", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(0.5, synth2)
    code, _ = w.h.manual_cmd({"dev": "robot-01", "cmd": "cool", "target": "arm-11", "on": True})
    w.run_to(15, synth2)
    d = w.h.dispatch.get("robot-01") or {}
    check("pre-emption: a manual job is not pre-empted by danger",
          code == 200 and not w.evs("preempt") and d.get("target") == "arm-11" and d.get("manual"),
          "manual %s, pre-emptions %d, job %s manual %s" % (code, len(w.evs("preempt")), d.get("target"), d.get("manual")))


def env_only_checks(m, fd, store, worlds):
    """Environment-only need (docs/HUB.md section 5, rule 3b): WBGT from the site never dispatches (advisory instead);
    WBGT by the worker's own globe gets a capped job; a body reason during the job makes it a normal job."""
    mn, cd, calm = m.MIN_COOL_MS, m.REDISPATCH_COOLDOWN_MS, m.CALM_HOLD_MS

    # (a) arm-21: warning from site WBGT only for 30 min, then psi too; arm-22: warning from heat index only.
    def synth_a(w):
        t = w.ms / 60000.0
        w.synth("arm-21", risk="warning", why=["wbgt"] if t < 30 else ["psi", "wbgt"], wbgt=33.5, wbgt_src="site",
                wbgt_lim=32.0, act_lvl="moderate")
        w.synth("arm-22", risk="warning", why=["hi"], wbgt=30.0, wbgt_src="local", hi=43.0, act_lvl="light",
                wbgt_lim=34.0)

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-21", "synthetic", "", []), ("arm-22", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(29.5, synth_a)
    ons = w.cmds("robot-01", "cool", on=True)
    adv = {a["dev"]: a for a in w.h.state()["advisories"]}
    t_a, e_a = first([(t, e) for t, e in w.evs("heat_advisory") if e.get("target") == "arm-21"])
    check("env-only (a): warning from site WBGT alone (or heat index alone) -> no auto dispatch in 29.5 min",
          not ons and not w.h.dispatch, "cool-on sent %d, jobs %s" % (len(ons), sorted(w.h.dispatch)))
    check("env-only (a): heat_advisory raised at once for both, /api/state advisories says why",
          t_a is not None and t_a <= 4000 and "arm-22" in adv and "hot site" in adv.get("arm-21", {}).get("detail", "")
          and not w.h.alerts, "advisory at %s | %s" % (mmss(t_a), (adv.get("arm-21") or {}).get("detail", "-")[:160]))
    w.run_to(31, synth_a)
    t_d, e_d = first([(t, e) for t, e in w.evs("dispatch") if e.get("target") == "arm-21"])
    t_c, e_c = first([(t, e) for t, e in w.evs("advisory_clear") if e.get("target") == "arm-21"])
    check("env-only (a): a body reason (psi) with the same site WBGT dispatches at once (priority 2), advisory clears",
          t_d is not None and 30 * 60000 <= t_d <= 30 * 60000 + 4000 and (e_d or {}).get("priority") == 2
          and t_c is not None and abs(t_c - t_d) <= 2000 and "arm-21" not in {a["dev"] for a in w.h.state()["advisories"]},
          "dispatch at %s priority %s, advisory cleared at %s" % (mmss(t_d), (e_d or {}).get("priority"), mmss(t_c)))

    # (b) arm-23: warning from WBGT by its own globe only, for 60 min.
    def synth_b(w):
        w.synth("arm-23", risk="warning", why=["wbgt"], wbgt=33.0, wbgt_src="local", wbgt_lim=32.0, act_lvl="moderate")

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-23", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(60, synth_b)
    disp = w.evs("dispatch")
    rel = w.evs("release")
    cool = [t for t, c in w.cmds("arm-23", "cooling", on=True)]
    t_d1 = disp[0][0] if disp else None
    t_r1 = rel[0][0] if rel else None
    cs = cool[0] if cool else None
    check("env-only (b): WBGT by its own globe dispatches at priority 1",
          t_d1 is not None and t_d1 <= 4000 and disp[0][1].get("priority") == 1,
          "dispatch at %s priority %s" % (mmss(t_d1), disp[0][1].get("priority") if disp else "-"))
    check("env-only (b): the job ends %d min after cooling started (no body reason), not at once and not later"
          % (mn // 60000), t_r1 is not None and cs is not None and mn <= t_r1 - cs <= mn + 4000,
          "cooling on at %s, release at %s (%.2f min)%s" % (
              mmss(cs), mmss(t_r1), ((t_r1 - cs) / 60000.0) if t_r1 and cs else -1,
              " | " + rel[0][1]["detail"] if rel else ""))
    t_d2 = disp[1][0] if len(disp) > 1 else None
    adv_cd = [(t, e) for t, e in w.evs("heat_advisory") if t_r1 is not None and t_r1 <= t <= t_r1 + 4000]
    check("env-only (b): re-dispatch cooldown %d min after the release, heat_advisory meanwhile" % (cd // 60000),
          t_d2 is not None and cd <= t_d2 - t_r1 <= cd + 4000 and adv_cd,
          "second dispatch %.2f min after the release, advisory at release %s" % (
              ((t_d2 - t_r1) / 60000.0) if t_d2 and t_r1 else -1, bool(adv_cd)))
    on_min = sum(next((tr for tr, _ in rel if tr > t0), 60 * 60000) - t0 for t0, _ in disp) / 60000.0  # job time
    info("env-only (b): 60 min of warning from own-globe WBGT: %d dispatches, %d releases, robot on arm-23 %.1f of 60 min"
         % (len(disp), len(rel), on_min))
    check("env-only (b): the robot does not stay on the worker all the time (no body reason)",
          len(rel) >= 2 and on_min < 45, "%d releases, on the worker %.1f of 60 min" % (len(rel), on_min))

    # (b2) arm-24: own-globe WBGT only, plus a body reason (psi) 5:00-14:00 during the job.
    def synth_b2(w):
        t = w.ms / 60000.0
        w.synth("arm-24", risk="warning", why=["psi", "wbgt"] if 5 <= t < 14 else ["wbgt"], wbgt=33.0,
                wbgt_src="local", wbgt_lim=32.0, act_lvl="moderate")

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-24", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(25, synth_b2)
    rel = w.evs("release")
    cool = [t for t, c in w.cmds("arm-24", "cooling", on=True)]
    t_r = rel[0][0] if rel else None
    check("env-only (b2): a body reason during the job makes it a normal job: released %d s after the body reason "
          "ended (14:00), not at the %d-min minimum" % (calm // 1000, mn // 60000),
          t_r is not None and cool and 14 * 60000 + calm <= t_r <= 14 * 60000 + calm + 4000 and t_r - cool[0] > mn,
          "cooling on at %s, release at %s%s" % (mmss(cool[0] if cool else None), mmss(t_r),
                                                 " | " + rel[0][1]["detail"] if rel else ""))

    # (b3) arm-25: own-globe WBGT only; a body reason (psi) from 13:00, after the first job ended (~11:00).
    def synth_b3(w):
        t = w.ms / 60000.0
        w.synth("arm-25", risk="warning", why=["psi", "wbgt"] if t >= 13 else ["wbgt"], wbgt=33.0, wbgt_src="local",
                wbgt_lim=32.0, act_lvl="moderate")

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-25", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(14, synth_b3)
    rel = w.evs("release")
    disp = w.evs("dispatch")
    t_d2 = disp[1][0] if len(disp) > 1 else None
    check("env-only (b3): after a pure environment-only job, a body reason gets the robot at once (no cooldown wait)",
          rel and rel[0][0] < 13 * 60000 and t_d2 is not None and 13 * 60000 <= t_d2 <= 13 * 60000 + 4000
          and disp[1][1].get("priority") == 2 and "arm-25" in w.h.state()["cooldown_env_only"],
          "release at %s, second dispatch at %s priority %s" % (
              mmss(rel[0][0] if rel else None), mmss(t_d2), disp[1][1].get("priority") if t_d2 else "-"))
    env_only_cooldown_checks(m, fd, store, worlds)
    env_only_preempt_checks(m, fd, store, worlds)
    env_only_cap_checks(m, fd, store, worlds)


OWN_GLOBE = dict(wbgt=33.0, wbgt_src="local", wbgt_lim=32.0, act_lvl="moderate")


def env_only_cooldown_checks(m, fd, store, worlds):
    """Rule 4: the environment-only cooldown follows how the job was dispatched (priority 1, no body reason during
    it), not the worker's priority at the release."""
    # arm-41: own-globe WBGT warning 0-8:00, caution 8:00-13:00 (the job ends at its 10 min of cooling, ~11:00, while
    # the worker is at caution), then warning from psi + core at 13:00.
    def synth_41(w):
        t = w.ms / 60000.0
        if t < 8:
            w.synth("arm-41", risk="warning", why=["wbgt"], **OWN_GLOBE)
        elif t < 13:
            w.synth("arm-41", risk="caution", why=[], **dict(OWN_GLOBE, wbgt=31.0))
        else:
            w.synth("arm-41", risk="warning", why=["psi", "core"], core=38.2, **OWN_GLOBE)

    # arm-43: own-globe WBGT warning until its globe fails at 5:00 (then the site WBGT: priority 0, advisory only), a
    # body reason (psi) at 14:00.
    def synth_43(w):
        t = w.ms / 60000.0
        if t < 5:
            w.synth("arm-43", risk="warning", why=["wbgt"], **OWN_GLOBE)
        else:
            w.synth("arm-43", risk="warning", why=["wbgt"] if t < 14 else ["psi", "wbgt"], wbgt=33.5, wbgt_src="site",
                    wbgt_lim=32.0, act_lvl="moderate")

    for arm, synth, t_body in (("arm-41", synth_41, 13), ("arm-43", synth_43, 14)):
        w = FakeWorld(m, fd, store, [ROBOT01, (arm, "synthetic", "", [])])
        worlds.append(w)
        w.run_to(t_body - 0.5, synth)
        rel = w.evs("release")
        disp = w.evs("dispatch")
        st = w.h.state()
        at = w.h.devices[arm]["telemetry"] or {}
        check("env-only cooldown (%s): a pure environment-only job released at priority 0 (%s) still gets the "
              "environment-only cooldown" % (arm, "caution" if arm == "arm-41" else "globe failed, site WBGT"),
              disp and disp[0][1].get("priority") == 1 and rel and m.need_priority(at) == 0
              and arm in st["cooldown_env_only"],
              "dispatch priority %s, release at %s (%s), cooldown_env_only %s" % (
                  disp[0][1].get("priority") if disp else "-", mmss(rel[0][0] if rel else None),
                  (rel[0][1]["detail"] if rel else "-")[:110], st["cooldown_env_only"]))
        w.run_to(t_body + 1, synth)
        t_d2, e_d2 = first(w.evs("dispatch", since=t_body * 60000 - 30000))
        check("env-only cooldown (%s): a body reason %d min after that release gets the robot at once" % (
            arm, t_body - (rel[0][0] // 60000 if rel else 0)),
            t_d2 is not None and t_body * 60000 <= t_d2 <= t_body * 60000 + 4000 and (e_d2 or {}).get("priority") == 2,
            "body reason at %d:00, dispatch at %s priority %s" % (t_body, mmss(t_d2), (e_d2 or {}).get("priority")))


def env_only_preempt_checks(m, fd, store, worlds):
    """Rule 5: a body reason at warning (priority 2) pre-empts a pure environment-only job (priority 1), not a job with
    a body reason; the environment-only worker is the next in the queue (no cooldown) and keeps its advisory."""
    # arm-26: own-globe WBGT only all the time. arm-27: ok, warning from core 2:00-8:00.
    def synth_c(w):
        t = w.ms / 60000.0
        w.synth("arm-26", risk="warning", why=["wbgt"], **OWN_GLOBE)
        body = 2 <= t < 8
        w.synth("arm-27", risk="warning" if body else "ok", why=["core"] if body else [], core=38.3 if body else 37.2,
                **dict(OWN_GLOBE, wbgt=29.0))

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-26", "synthetic", "", []), ("arm-27", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(1.9, synth_c)
    d = w.h.dispatch.get("robot-01") or {}
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    check("env-only pre-emption: precondition robot-01 cools arm-26 (environment-only job, priority 1)",
          d.get("target") == "arm-26" and d.get("env_job") and not d.get("body_seen") and rt.get("mode") == "cooling",
          "job %s env_job %s body_seen %s, robot %s %s" % (d.get("target"), d.get("env_job"), d.get("body_seen"),
                                                           rt.get("mode"), rt.get("target")))
    w.run_to(5, synth_c)
    t_p, e_p = first(w.evs("preempt"))
    on27 = w.cmds("robot-01", "cool", since=2 * 60000, until=2 * 60000 + 4000, on=True, target="arm-27")
    off26 = w.cmds("arm-26", "cooling", since=2 * 60000, until=2 * 60000 + 4000, on=False)
    st = w.h.state()
    adv = {a["dev"]: a for a in st["advisories"]}
    check("env-only pre-emption: a worker at warning from core (priority 2) takes the robot from the environment-only "
          "job at once (it waited ~10 min before)",
          t_p is not None and 2 * 60000 <= t_p <= 2 * 60000 + 4000 and (e_p or {}).get("priority") == 2 and on27
          and off26, "preempt at %s, cool on arm-27 %d, arm-26 cooling off %d%s" % (
              mmss(t_p), len(on27), len(off26), " | " + e_p["detail"] if e_p else ""))
    check("env-only pre-emption: the pre-empted worker keeps its heat_advisory and gets no cooldown",
          "arm-26" in adv and "waiting" in adv["arm-26"]["detail"] and "arm-26" not in st["cooldown"],
          "advisory %s, cooldown %s" % ((adv.get("arm-26") or {}).get("detail", "-")[-120:], st["cooldown"]))
    w.run_to(25, synth_c)
    pre = w.evs("preempt")
    t_r27, e_r27 = first([(t, e) for t, e in w.evs("release") if e.get("target") == "arm-27"])
    t_d26, _ = first([(t, e) for t, e in w.evs("dispatch") if e.get("target") == "arm-26" and t > 2 * 60000])
    check("env-only pre-emption: no ping-pong (1 pre-emption); arm-26 is served again as soon as the robot is back "
          "from arm-27", len(pre) == 1 and t_r27 is not None and t_d26 is not None and 0 <= t_d26 - t_r27 <= 75000,
          "%d pre-emptions, arm-27 released at %s, arm-26 dispatched at %s" % (len(pre), mmss(t_r27), mmss(t_d26)))
    # The same with a body job: a second worker at warning from core does not take the robot from it (only danger).
    def synth_c2(w):
        t = w.ms / 60000.0
        w.synth("arm-26", risk="warning", why=["psi"], **OWN_GLOBE)
        w.synth("arm-27", risk="warning" if t >= 2 else "ok", why=["core"] if t >= 2 else [], core=38.3,
                **dict(OWN_GLOBE, wbgt=29.0))

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-26", "synthetic", "", []), ("arm-27", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(6, synth_c2)
    d = w.h.dispatch.get("robot-01") or {}
    check("env-only pre-emption: a job with a body reason is not pre-empted by another body reason at warning",
          not w.evs("preempt") and d.get("target") == "arm-26", "pre-emptions %d, job %s" % (
              len(w.evs("preempt")), d.get("target")))
    # Band removed during an environment-only job, a second worker at warning from core: the robot goes to the
    # second worker at once (the finding: it never did in 55 min).
    def synth_d2(w):
        t = w.ms / 60000.0
        w.synth("arm-33", risk="warning", why=["wbgt"], state="removed" if 3 <= t < 63 else "working", **OWN_GLOBE)
        w.synth("arm-34", risk="warning" if t >= 5 else "ok", why=["core"] if t >= 5 else [], core=38.3,
                **dict(OWN_GLOBE, wbgt=29.0))

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-33", "synthetic", "", []), ("arm-34", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(7, synth_d2)
    t_p, e_p = first(w.evs("preempt"))
    check("env-only pre-emption: band removed during an environment-only job, a worker at warning from core gets the "
          "robot at once", t_p is not None and 5 * 60000 <= t_p <= 5 * 60000 + 4000 and (e_p or {}).get("target")
          == "arm-34" and not w.evs("release_held"),
          "preempt at %s -> %s, release_held %d" % (mmss(t_p), (e_p or {}).get("target"), len(w.evs("release_held"))))


class SynthRobot:
    """A robot whose telemetry the test writes (FakeWorld spec role "synthetic"): 60 s of travel both ways, but until
    stuck_ms (world ms) a "cool on" leaves it "going" for ever (never arrives, ignores "cool off"); at stuck_ms a stuck
    robot drives back (returning, then idle)."""

    def __init__(self, w, dev, stuck_ms):
        self.w, self.dev, self.stuck_ms = w, dev, stuck_ms
        self.mode, self.target, self.until, self.seen, self.seq = "idle", None, None, 0, 0

    def step(self):
        w = self.w
        stuck = w.ms < self.stuck_ms
        for _, dev, c in w.src.cmds[self.seen:]:
            if dev != self.dev or c.get("cmd") != "cool":
                continue
            if c.get("on"):
                if self.mode in ("idle", "returning") or c.get("target") != self.target:
                    self.mode, self.target, self.until = "going", c["target"], None if stuck else w.ms + 60000
            elif not stuck and self.mode in ("going", "cooling"):
                self.mode, self.until = "returning", w.ms + 60000
        self.seen = len(w.src.cmds)
        if not stuck and self.mode == "going" and self.until is None:
            self.mode, self.until = "returning", w.ms + 60000
        if self.until is not None and w.ms >= self.until:
            if self.mode == "going":
                self.mode, self.until = "cooling", None
            elif self.mode == "returning":
                self.mode, self.target, self.until = "idle", None, None
        self.seq += 1
        w.h.ingest(json.dumps({"v": 1, "type": "telemetry", "dev": self.dev, "role": "robot", "seq": self.seq,
                               "ts": T_SIM + w.ms, "tsync": True, "mode": self.mode, "target": self.target,
                               "fan": 100 if self.mode == "cooling" else 0}, separators=(",", ":")), w.src)


def env_only_cap_checks(m, fd, store, worlds):
    """Rule 3b cap and bounded release_held: missing data or a robot that never arrives cannot keep the robot on an
    environment-only job; a job with a body reason waits for missing data at most RELEASE_HOLD_MAX_MS."""
    mn, cap, hmax = m.MIN_COOL_MS, m.ENV_JOB_MAX_MS, m.RELEASE_HOLD_MAX_MS

    # (1) arm-35: own-globe WBGT only from 0:00; band removed 3:00-63:00 (still warning [wbgt], src local, as the
    #     firmware sends). Missing data must not hold the environment-only job: it ends at its 10 min of cooling.
    def synth_35(w):
        t = w.ms / 60000.0
        w.synth("arm-35", risk="warning", why=["wbgt"], state="removed" if 3 <= t < 63 else "working", **OWN_GLOBE)

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-35", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(60, synth_35)
    rel = w.evs("release")
    cs = first(w.cmds("arm-35", "cooling", on=True))[0]
    st = w.h.state()
    check("env-only cap: band removed during an environment-only job -> no release_held, the job ends at its %d min "
          "of cooling, no re-dispatch while removed (60 min)" % (mn // 60000),
          not w.evs("release_held") and len(rel) == 1 and cs is not None and mn <= rel[0][0] - cs <= mn + 4000
          and len(w.evs("dispatch")) == 1 and not w.h.dispatch,
          "release_held %d, cooling on at %s, releases %s, dispatches %d, job at 60:00 %s%s" % (
              len(w.evs("release_held")), mmss(cs), [mmss(t) for t, _ in rel], len(w.evs("dispatch")),
              sorted(w.h.dispatch), " | " + rel[0][1]["detail"][:120] if rel else ""))

    # (2) arm-78: own-globe WBGT warning; its globe fails at 5:00 (wbgt null, src none, risk caution).
    def synth_78(w):
        if w.ms < 5 * 60000:
            w.synth("arm-78", risk="warning", why=["wbgt"], **OWN_GLOBE)
        else:
            w.synth("arm-78", risk="caution", why=[], wbgt=None, wbgt_src="none", wbgt_lim=32.0, act_lvl="moderate")

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-78", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(30, synth_78)
    rel = w.evs("release")
    cs = first(w.cmds("arm-78", "cooling", on=True))[0]
    check("env-only cap: globe fails during an environment-only job -> no release_held, the job ends at its %d min of "
          "cooling" % (mn // 60000), not w.evs("release_held") and rel and cs is not None
          and mn <= rel[0][0] - cs <= mn + 4000 and not w.h.dispatch,
          "release_held %d, cooling on at %s, release at %s" % (len(w.evs("release_held")), mmss(cs),
                                                                mmss(rel[0][0] if rel else None)))

    # (3) robot-07 never arrives (stays "going", ignores cool off) until 40:00, then drives back; arm-77: own-globe
    #     WBGT warning all the time.
    w = FakeWorld(m, fd, store, [("robot-07", "synthetic", "", []), ("arm-77", "synthetic", "", [])])
    worlds.append(w)
    bot = SynthRobot(w, "robot-07", 40 * 60000)

    def synth_77(w):
        bot.step()
        w.synth("arm-77", risk="warning", why=["wbgt"], **OWN_GLOBE)

    w.run_to(14.5, synth_77)
    d = w.h.dispatch.get("robot-07") or {}
    t_d, _ = first(w.evs("dispatch"))
    check("env-only cap: precondition robot-07 stuck going to arm-77 (environment-only job, cooling never started)",
          d.get("target") == "arm-77" and d.get("cool_start") is None and bot.mode == "going",
          "job %s cool_start %s, robot %s %s, dispatch at %s" % (d.get("target"), d.get("cool_start"), bot.mode,
                                                                bot.target, mmss(t_d)))
    w.run_to(16, synth_77)
    t_r, e_r = first(w.evs("release"))
    t_al, e_al = first(w.evs("robot_not_arrived"))
    check("env-only cap: robot never arrives -> the environment-only job ends %d min after the dispatch, alert "
          "robot_not_arrived" % (cap // 60000), t_d is not None and t_r is not None and cap <= t_r - t_d <= cap + 4000
          and t_al is not None and abs(t_al - t_r) <= 2000 and "robot-07" not in w.h.dispatch
          and w.cmds("robot-07", "cool", since=t_r, until=t_r + 1000, on=False),
          "dispatch %s, release %s, alert %s%s" % (mmss(t_d), mmss(t_r), mmss(t_al),
                                                   " | " + e_al["detail"][:140] if e_al else ""))
    w.run_to(39.5, synth_77)
    st = w.h.state()
    check("env-only cap: the stuck robot (still going to arm-77) is not adopted again; alert stays; advisory shown",
          not w.evs("dispatch_adopt") and "robot-07" not in w.h.dispatch and bot.mode == "going"
          and any(a["alert"] == "robot_not_arrived" for a in st["alerts"])
          and "arm-77" in {a["dev"] for a in st["advisories"]},
          "adopted %d, job %s, robot %s, alerts %s" % (len(w.evs("dispatch_adopt")), sorted(w.h.dispatch), bot.mode,
                                                        [a["alert"] for a in st["alerts"]]))
    w.run_to(44, synth_77)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "robot_not_arrived"])
    t_d2, _ = first(w.evs("dispatch", since=16 * 60000))
    check("env-only cap: robot back idle (41:00) -> robot_not_arrived clears, arm-77 dispatched again and cooled",
          t_cl is not None and 41 * 60000 <= t_cl <= 41 * 60000 + 4000 and t_d2 is not None
          and 0 <= t_d2 - t_cl <= 4000 and bot.mode == "cooling" and not w.h.alerts,
          "alert cleared at %s, dispatch at %s, robot %s" % (mmss(t_cl), mmss(t_d2), bot.mode))

    # (4) A job with a body reason: arm-79 warning from core 0-3:00, band removed 3:00-30:00, worn again with core
    #     at 30:00. The release is held (missing data), but only for RELEASE_HOLD_MAX_MS: then released with the alert
    #     data_missing and no cooldown.
    def synth_79(w):
        t = w.ms / 60000.0
        if 3 <= t < 30:
            w.synth("arm-79", risk="caution", why=[], state="removed")
        else:
            w.synth("arm-79", risk="warning", why=["core"], core=38.3)

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-79", "synthetic", "", [])])
    worlds.append(w)
    w.run_to(29.5, synth_79)
    t_h, _ = first(w.evs("release_held"))
    t_r, e_r = first(w.evs("release"))
    t_al, e_al = first(w.evs("data_missing"))
    st = w.h.state()
    check("bounded hold: a body job's release is held while the band is removed, for %d min, then released with the "
          "alert data_missing (no cooldown)" % (hmax // 60000),
          t_h is not None and 3 * 60000 <= t_h <= 3 * 60000 + 4000 and t_r is not None
          and hmax <= t_r - t_h <= hmax + 4000 and t_al is not None and abs(t_al - t_r) <= 2000
          and "arm-79" not in st["cooldown"] and any(a["alert"] == "data_missing" for a in st["alerts"]),
          "held at %s, release at %s, alert at %s, cooldown %s%s" % (
              mmss(t_h), mmss(t_r), mmss(t_al), st["cooldown"], " | " + e_al["detail"][:140] if e_al else ""))
    w.run_to(31, synth_79)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "data_missing"])
    t_d2, e_d2 = first(w.evs("dispatch", since=29 * 60000))
    check("bounded hold: band worn again with a body reason -> dispatched at once, data_missing clears",
          t_d2 is not None and 30 * 60000 <= t_d2 <= 30 * 60000 + 4000 and t_cl is not None
          and 30 * 60000 <= t_cl <= 30 * 60000 + 4000 and not w.h.alerts,
          "dispatch at %s priority %s, alert cleared at %s" % (mmss(t_d2), (e_d2 or {}).get("priority"), mmss(t_cl)))


def env_stale_checks(m, fd, store, worlds):
    # robot-02 cools (air sensor only, no globe); robot-09 is the only globe source. robot-02 comes first, so it
    # takes the job; robot-09 only feeds the site env.
    specs = [ARM02, ("robot-02", "robot", "full_shift", ["--sensors", "amb"]), ("robot-09", "robot", "full_shift", [])]
    ctl = FakeWorld(m, fd, store, specs)
    worlds.append(ctl)
    ctl.run_to(120)
    t_rel, _ = first(ctl.evs("release"))
    disp = ctl.evs("dispatch")
    check("env_stale (fake devices): precondition control run - robot-02 cools arm-02 and releases it",
          t_rel is not None and disp and disp[0][1].get("robot") == "robot-02" and not ctl.evs("env_stale"),
          "dispatch %s by %s, release at %s, env_stale alerts %d" % (
              mmss(disp[0][0]) if disp else "-", disp[0][1].get("robot") if disp else "-", mmss(t_rel),
              len(ctl.evs("env_stale"))))
    if t_rel is None:
        return
    s0, s1 = t_rel - 3 * 60000, t_rel + 5 * 60000  # robot-09 silent around the control run's release
    specs[2] = ("robot-09", "robot", "full_shift", ["--silent", "%.4f-%.4f" % (s0 / 60000.0, s1 / 60000.0)])
    w = FakeWorld(m, fd, store, specs)
    worlds.append(w)
    w.run_to((t_rel + 4 * 60000) / 60000.0)
    t_al, e_al = first(w.evs("env_stale"))
    at = w.h.devices["arm-02"]["telemetry"] or {}
    check("env_stale: only globe source silent -> env_stale alert, /api/state shows it",
          t_al is not None and s0 + m.ENV_STALE_MS <= t_al <= s0 + m.ENV_STALE_MS + 5000
          and w.h.state()["env_stale"], "alert at %s (source silent from %s)%s" % (
              mmss(t_al), mmss(s0), " | " + e_al["detail"] if e_al else ""))
    check("env_stale: arm-02 really lost WBGT during the gap (the bug's trigger)",
          at.get("wbgt") is None and at.get("wbgt_src") == "none", "arm-02 wbgt %s, src %s, risk %s %s" % (
              at.get("wbgt"), at.get("wbgt_src"), at.get("risk"), at.get("why")))
    w.run_to((s1 + 6 * 60000) / 60000.0)
    rel = w.evs("release")
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "env_stale"])
    in_gap = [t for t, _ in rel if s0 <= t <= s1]
    check("env_stale: no auto release while WBGT is unknown (control run released at %s)" % mmss(t_rel),
          not in_gap and w.evs("release_held"), "releases in the gap %d, release_held events %d" % (
              len(in_gap), len(w.evs("release_held"))))
    t_r2 = next((t for t, _ in rel if t > s1), None)
    check("env_stale: alert clears when the globe source is back; release only after %d s of calm with data"
          % (m.CALM_HOLD_MS // 1000), t_cl is not None and s1 <= t_cl <= s1 + 5000 and t_r2 is not None
          and t_r2 - t_cl >= m.CALM_HOLD_MS, "cleared at %s, release at %s" % (mmss(t_cl), mmss(t_r2)))


def demo_fall_checks(m, fd, store, worlds):
    """Demo mode + fall flow (docs/HUB.md section 8): the hub validates demo / scn / fall like the firmware,
    normalize() type-checks demo, fall_st, fall_left_s and status io, and the band's "help" event raises the hub alert
    fall_help until help_clear / fall_cancel or fall_st back to none."""
    base = {"v": 1, "type": "cmd"}
    cases = [("demo", {"on": True}, True), ("demo", {"on": True, "ttl_s": 900}, True), ("demo", {"on": False}, True),
             ("demo", {"on": True, "ttl_s": None}, True), ("demo", {"on": True, "ttl_s": 60}, True),
             ("demo", {"on": True, "ttl_s": 7200}, True), ("demo", {}, False), ("demo", {"on": "yes"}, False),
             ("demo", {"on": True, "ttl_s": 59}, False), ("demo", {"on": True, "ttl_s": 7201}, False),
             ("demo", {"on": True, "ttl_s": 900.0}, False), ("demo", {"on": True, "ttl_s": True}, False),
             ("demo", {"on": True, "ttl_s": "900"}, False)]
    cases += [("scn", {"name": n}, True) for n in ("fever", "dehydrated", "heatstroke", "clear")]
    cases += [("scn", {}, False), ("scn", {"name": "flu"}, False), ("scn", {"name": ["fever"]}, False),
              ("fall", {"action": "test"}, True), ("fall", {"action": "cancel"}, True), ("fall", {}, False),
              ("fall", {"action": "go"}, False)]
    wrong = [(n, c) for n, c, ok in cases if (m.check_cmd(n, dict(base, cmd=n, **c)) is None) != ok]
    check("demo: check_cmd takes demo / scn / fall exactly as the contract says (%d cases)" % len(cases),
          not wrong and all(n in m.KNOWN_CMDS for n in ("demo", "scn", "fall")), "wrong: %s" % wrong[:3])

    msgs = [({"demo": "on"}, "demo", None),
            ({"demo": {"left_s": "5", "sim": ["hr", 3], "scn": "fever"}}, "demo", {"left_s": None, "sim": ["hr"],
                                                                                   "scn": []}),
            ({"demo": {"left_s": 120, "sim": ["hr", "skin"], "scn": ["fever", "heatstroke"]}}, "demo",
             {"left_s": 120, "sim": ["hr", "skin"], "scn": ["fever", "heatstroke"]}),
            ({"demo": None}, "demo", None), ({"fall_st": "fallen"}, "fall_st", None),
            ({"fall_st": "countdown"}, "fall_st", "countdown"), ({"fall_left_s": "3"}, "fall_left_s", None),
            ({"fall_left_s": -1}, "fall_left_s", None), ({"fall_left_s": 7}, "fall_left_s", 7),
            ({"io": [1]}, "io", None), ({"io": {"vib": "yes", "oled": True}}, "io", {"vib": None, "oled": True}),
            ({"x_new": {"a": 1}}, "x_new", {"a": 1})]
    bad = []
    for msg, k, want in msgs:
        got = m.normalize(json.loads(json.dumps(msg)))[k]
        if got != want:
            bad.append("%s -> %r" % (json.dumps(msg), got))
    check("demo: normalize() type-checks demo, fall_st, fall_left_s, status io; unknown fields kept", not bad,
          "; ".join(bad[:3]))

    # The hub alert from the band's events / telemetry (synthetic lines).
    h, src = new_hub(m, store)
    seq = [0]
    stored = {}
    orig = h._hub_event

    def record(ev, *args, **kw):  # count the hub events (stored in the events table as dev='hub')
        stored[ev] = stored.get(ev, 0) + 1
        return orig(ev, *args, **kw)

    h._hub_event = record

    def send(typ, **kw):
        seq[0] += 1
        msg = {"v": 1, "type": typ, "dev": "arm-50", "seq": seq[0], "ts": T_SIM + seq[0] * 2000, "tsync": True}
        if typ == "telemetry":
            msg.update(role="armband", risk="ok", why=[], state="working")
        msg.update(kw)
        h.ingest(json.dumps(msg), src)
        return [a for a in h.state()["alerts"] if a["alert"] == "fall_help" and a["dev"] == "arm-50"]

    steps = [("telemetry", {"fall_st": "countdown", "fall_left_s": 3}, False),
             ("event", {"ev": "help", "detail": "tree"}, True), ("event", {"ev": "help", "detail": "tree"}, True),
             ("telemetry", {"fall_st": "help", "fall_left_s": None}, True),
             ("event", {"ev": "help_clear", "detail": "button"}, False),
             ("event", {"ev": "help", "detail": "rule"}, True), ("telemetry", {"fall_st": "none"}, False),
             ("telemetry", {"fall_st": "help"}, True), ("telemetry", {}, True),
             ("event", {"ev": "fall_cancel", "detail": "hub"}, False)]
    got = [bool(send(typ, **kw)) for typ, kw, _ in steps]
    want = [w for _, _, w in steps]
    check("demo: band event help -> hub alert fall_help (once); cleared by help_clear, fall_st none, fall_cancel; "
          "raised from fall_st help when the event is lost; old firmware (no fall_st) changes nothing",
          got == want and stored.get("fall_help") == 3 and stored.get("alert_clear") == 3,
          "alert after each step %s (want %s), hub events %s" % (got, want, stored))

    # End to end with tools/fake_device.py: POST /api/cmd -> device -> telemetry / events -> hub alert.
    w = FakeWorld(m, fd, store, [("arm-02", "armband", "full_shift", ["--sensors", "imu,amb"])])
    worlds.append(w)
    stored_rows = []  # arm-02 telemetry rows as the hub stores them (column -> value)
    orig_insert = store.insert

    def capture(table, cols, vals):
        if table == "telemetry" and vals and vals[0] == "arm-02":
            stored_rows.append(dict(zip(cols, vals)))
        return orig_insert(table, cols, vals)

    store.insert = capture
    w.run_to(0.1)
    res = [w.h.manual_cmd(b) for b in ({"dev": "arm-02", "cmd": "demo", "on": True, "ttl_s": 300},
                                       {"dev": "arm-02", "cmd": "scn", "name": "fever"},
                                       {"dev": "arm-02", "cmd": "scn", "name": "heatstroke"},
                                       {"dev": "arm-02", "cmd": "profile", "work": "heavy"},
                                       {"dev": "arm-02", "cmd": "demo", "on": True, "ttl_s": 30},
                                       {"dev": "arm-02", "cmd": "scn", "name": "flu"})]
    w.run_to(0.2)
    t2 = w.h.devices["arm-02"]["telemetry"] or {}
    demo = t2.get("demo") or {}
    st2 = (w.h.devices["arm-02"]["status"] or {})
    check("demo: POST /api/cmd demo / scn / profile work reach the band (fake): demo.scn in order, demo.sim = hr, "
          "skin, core (no PPG / skin sensor), act_lvl heavy; ttl_s 30 and scn flu -> 400, nothing sent",
          [r[0] for r in res] == [200, 200, 200, 200, 400, 400]
          and demo.get("scn") == ["fever", "heatstroke"] and demo.get("sim") == ["hr", "skin", "core"]
          and 0 < (demo.get("left_s") or 0) <= 300 and t2.get("act_lvl") == "heavy" and w.bad_cmds() == 0
          and isinstance(st2.get("io"), dict), "codes %s, demo %s, act_lvl %s, io %s" % (
              [r[0] for r in res], demo, t2.get("act_lvl"), st2.get("io")))
    t0 = w.ms
    w.h.manual_cmd({"dev": "arm-02", "cmd": "fall", "action": "test"})
    w.run_to(t0 / 60000.0 + 0.5)
    t_help, e_help = first(w.evs("fall_help", since=t0))
    check("demo: fall test with demo on -> check 5 s + countdown 10 s -> band event help -> hub alert fall_help",
          t_help is not None and 14000 <= t_help - t0 <= 18000 and any(
              a["alert"] == "fall_help" for a in w.h.state()["alerts"]),
          "help alert %s s after the command%s" % (None if t_help is None else (t_help - t0) / 1000.0,
                                                    " | " + e_help["detail"] if e_help else ""))
    t1 = w.ms
    w.h.manual_cmd({"dev": "arm-02", "cmd": "fall", "action": "cancel"})
    w.run_to(t1 / 60000.0 + 0.1)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear", since=t1) if e.get("alert") == "fall_help"])
    t3 = w.h.devices["arm-02"]["telemetry"] or {}
    check("demo: fall cancel from the hub -> help_clear -> alert cleared, fall_st none",
          t_cl is not None and not any(a["alert"] == "fall_help" for a in w.h.state()["alerts"])
          and t3.get("fall_st") == "none" and t3.get("fall_left_s") is None, "cleared at +%s s, fall_st %s" % (
              None if t_cl is None else (t_cl - t1) / 1000.0, t3.get("fall_st")))
    # Contract: core is always the virtual worker's while demo is on, also with no scenario active.
    code_clear = w.h.manual_cmd({"dev": "arm-02", "cmd": "scn", "name": "clear"})[0]
    w.run_to(w.ms / 60000.0 + 0.1)
    d5 = (w.h.devices["arm-02"]["telemetry"] or {}).get("demo") or {}
    check("demo: scn clear -> demo still on, no scenario, demo.sim still hr, skin, core",
          code_clear == 200 and d5.get("scn") == [] and d5.get("sim") == ["hr", "skin", "core"],
          "HTTP %s, demo %s" % (code_clear, d5))
    w.h.manual_cmd({"dev": "arm-02", "cmd": "demo", "on": False})
    w.run_to(w.ms / 60000.0 + 0.1)
    t4 = w.h.devices["arm-02"]["telemetry"] or {}
    check("demo: demo off -> demo null, simulated hr / skin back to null (no PPG / skin sensor on this band)",
          t4.get("demo") is None and t4.get("hr") is None and t4.get("skin") is None,
          "demo %s, hr %s, skin %s" % (t4.get("demo"), t4.get("hr"), t4.get("skin")))
    store.insert = orig_insert
    marks = [r.get("demo_sim") for r in stored_rows]
    on = [x for x in marks if x is not None]
    check("demo: stored telemetry marks demo rows: column demo_sim 'hr,skin,core' while demo is on, NULL before and "
          "after (in /api/history and the CSV export)", marks and marks[0] is None and marks[-1] is None and on
          and set(on) == {"hr,skin,core"} and "demo_sim" in m.HISTORY_COLS,
          "%d rows, %d marked %s, first %r, last %r" % (len(marks), len(on), sorted(set(on)), marks[:1], marks[-1:]))


def contract_checks(m, fd, store, worlds):
    sent = [c for w in worlds for _, _, c in w.src.cmds]
    bad = [c for c in sent if m.check_cmd(c.get("cmd"), c)]
    check("contract: every command the hub sent in the fake worlds passes the firmware's strict rules",
          sent and not bad, "%d commands, %d bad%s" % (len(sent), len(bad), (": %s" % bad[:2]) if bad else ""))
    nbad = sum(w.bad_cmds() for w in worlds)
    check("contract: the fake devices (strict parser, env included) refused none of them", nbad == 0,
          "%d refused" % nbad)
    w = FakeWorld(m, fd, store, [ARM02, ROBOT01])
    w.run_to(0.2)
    cases = [({"dev": "robot-01", "cmd": "cool", "target": "arm-02", "on": "yes"}, 400),
             ({"dev": "robot-01", "cmd": "cool", "on": True}, 400),
             ({"dev": "robot-01", "cmd": "cool", "target": 5, "on": True}, 400),
             ({"dev": "arm-02", "cmd": "cooling", "on": 1}, 400),
             ({"dev": "arm-02", "cmd": "vibrate"}, 400),
             ({"dev": "arm-02", "cmd": "vibrate", "pattern": "loud"}, 400),
             ({"dev": "arm-02", "cmd": "profile", "hr_rest": "70"}, 400),
             # cool target: 1-23 bytes (firmware Command::target is char[24]); UTF-8 bytes count, not characters
             ({"dev": "robot-01", "cmd": "cool", "target": "arm-" + "x" * 26, "on": True}, 400),
             ({"dev": "robot-01", "cmd": "cool", "target": "arm-" + "x" * 20, "on": True}, 400),
             ({"dev": "robot-01", "cmd": "cool", "target": "arm-" + u"é" * 10, "on": True}, 400),
             ({"dev": "arm-02", "cmd": "vibrate", "pattern": "test"}, 200),
             ({"dev": "robot-01", "cmd": "cool", "target": "arm-" + "x" * 19, "on": True}, 200),
             ({"dev": "robot-01", "cmd": "cool", "on": False}, 200)]
    got = [(w.h.manual_cmd(dict(b)), want) for b, want in cases]
    w.run_to(0.3)
    check("contract: POST /api/cmd answers 400 for commands the firmware would refuse, 200 for good ones",
          all(g[0] == want for g, want in got) and w.bad_cmds() == 0,
          "codes %s, refused by devices %d" % ([g[0] for g, _ in got], w.bad_cmds()))
    # The last Stop ends the manual job to "arm-xxx...x" (23 bytes, no such armband): the robot got its cool off, the
    # armband's "cooling off" could not be delivered -> 200 with a warning, not 502.
    res = got[-1][0][1]
    check("contract: manual Stop with an undeliverable armband -> 200 + warning (robot cool off sent)",
          got[-1][0][0] == 200 and any("arm-" + "x" * 19 in x for x in res.get("warnings", []))
          and w.cmds("robot-01", "cool", on=False), json.dumps(res)[:200])
    w.h.routes["robot-99"] = w.src  # a route that cannot deliver (no such device in the world)
    code, res = w.h.manual_cmd({"dev": "robot-99", "cmd": "cool", "on": False})
    check("contract: 502 when the command to the addressed device itself is not delivered", code == 502,
          "HTTP %s %s" % (code, json.dumps(res)[:120]))


def refusal_checks(m, fd, store):
    """A robot that refuses "cool" for its job: the hub stops re-sending after CMD_REFUSE_MAX refusals, raises
    cmd_refused, ends the job (other workers get the robot), and holds only that robot/worker pair."""
    n, hold = m.CMD_REFUSE_MAX, m.REFUSE_HOLD_MS
    ghost = "arm-" + "x" * 26  # what the hub accepted before check_cmd knew the 23-byte rule

    def synth(w):  # arm-13 needs the robot from 0:15, while the robot is stuck on the ghost job
        w.synth("arm-13", risk="ok" if w.ms < 15000 else "warning", why=[] if w.ms < 15000 else ["psi"])

    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-13", "synthetic", "", [])])
    w.run_to(10 / 60.0, synth)
    # The pre-fix state: a manual job for a target the firmware refuses, and its first "cool on" sent.
    rnow = w.h._clock("robot-01")
    d = w.h.dispatch["robot-01"] = w.h._new_dispatch("robot-01", ghost, rnow, None, manual=True)
    d["since"] = rnow
    w.h.send_cmd("robot-01", {"v": 1, "type": "cmd", "cmd": "cool", "target": ghost, "on": True}, "manual")
    w.run_to(3, synth)
    sends = w.cmds("robot-01", "cool", target=ghost, on=True)
    t_al, e_al = first(w.evs("cmd_refused"))
    robot = w.devs["robot-01"]
    check("refusal: robot refuses the ghost target %d times, then the hub stops re-sending" % n,
          len(sends) == n and robot.bad_cmds == n and w.h.counts["cmd_rejected"] == n,
          "%d cool-on sent, robot refused %d, cmd_rejected %d" % (len(sends), robot.bad_cmds,
                                                                 w.h.counts["cmd_rejected"]))
    st = w.h.state()
    check("refusal: cmd_refused alert raised and the job ended (/api/state)",
          t_al is not None and any(a["alert"] == "cmd_refused" for a in st["alerts"])
          and (st["dispatch"].get("robot-01") or {}).get("target") != ghost,
          "alert at %s%s" % (mmss(t_al), " | " + e_al["detail"] if e_al else ""))
    t_d, _ = first([(t, e) for t, e in w.evs("dispatch") if e.get("target") == "arm-13"])
    rt = w.h.devices["robot-01"]["telemetry"] or {}
    check("refusal: the worker who needs the robot (arm-13) is dispatched once the ghost job is gone",
          t_d is not None and t_al is not None and 0 <= t_d - t_al <= 2000 and rt.get("target") == "arm-13",
          "dispatch at %s (alert %s), robot %s %s" % (mmss(t_d), mmss(t_al), rt.get("mode"), rt.get("target")))
    w.run_to(1 + (hold + 60000) / 60000.0, synth)
    t_cl, _ = first([(t, e) for t, e in w.evs("alert_clear") if e.get("alert") == "cmd_refused"])
    check("refusal: the alert clears when the %d min hold is over; the ghost is never sent again" % (hold // 60000),
          t_cl is not None and t_al is not None and hold <= t_cl - t_al <= hold + 2000 and not w.h.alerts
          and len(w.cmds("robot-01", "cool", target=ghost)) == n,
          "cleared at %s" % mmss(t_cl))

    # An auto job refused by the robot (e.g. other firmware): the pair is held, no re-dispatch loop.
    w = FakeWorld(m, fd, store, [ROBOT01, ("arm-14", "synthetic", "", [])])
    robot = w.devs["robot-01"]
    plain = robot.command

    def refusing(line):
        c = json.loads(line)
        if c.get("cmd") == "cool" and c.get("on") is True and c.get("target") == "arm-14":
            robot.reject("cool", "simulated firmware that refuses this target")
        else:
            plain(line)

    robot.command = refusing
    w.run_to(1 + hold / 60000.0 + 1, lambda w: w.synth("arm-14", risk="warning", why=["psi"]))
    t_al, _ = first(w.evs("cmd_refused"))
    sends = [t for t, _ in w.cmds("robot-01", "cool", target="arm-14", on=True)]
    in_hold = [t for t in sends if t_al is not None and t_al < t < t_al + hold]
    after = [t for t in sends if t_al is not None and t >= t_al + hold]
    check("refusal: refused auto job -> no auto dispatch of that robot to that worker during the hold, then retried",
          t_al is not None and len([t for t in sends if t <= t_al]) == n and not in_hold and after,
          "%d sent before the alert at %s, %d during the %d min hold, %d after" % (
              len([t for t in sends if t_al is not None and t <= t_al]), mmss(t_al), len(in_hold), hold // 60000,
              len(after)))


def hm(t):
    return "-" if t is None else time.strftime("%H:%M:%S", time.localtime(t / 1000.0))


def finish(a, work, hub, logf):
    if hub is not None:
        stop_hub(hub)
    logf.close()
    failed = [r for r in results if not r[1]]
    print("SELFTEST %s: %d checks, %d failed" % ("PASS" if not failed else "FAIL", len(results), len(failed)))
    if failed or a.keep:
        print("hub log: %s" % os.path.join(work, "hub.log"))
    if a.keep or failed:
        print("kept: %s" % work)
    else:
        shutil.rmtree(work, ignore_errors=True)
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
