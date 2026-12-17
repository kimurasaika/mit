#!/usr/bin/env python3
"""Run simulator processes as fake Wi-Fi devices on an MQTT broker (tests the hub's --mqtt path).

Each simulated device behaves like a real board (docs/DATA-CONTRACT.md):
  stdout JSON line          -> publish safedor/v1/<dev>/<type>   (status retained)
  Last Will                 =  retained {"online":false} status
  safedor/v1/<dev>/cmd      -> written to the process stdin
  safedor/v1/site/env       -> written to the armband stdin as an "env" command

  python tools/sim_to_mqtt.py --broker 127.0.0.1:1883 --speed 60
  python tools/sim_to_mqtt.py --broker 127.0.0.1:18830 --sim-exe tools/fake_device.py --duration-min 30
  python tools/sim_to_mqtt.py --start now     # simulated clock = PC clock (next to a real NTP board)
  python tools/sim_to_mqtt.py --body simple   # armband body model, passed only if the simulator has --body
  python tools/sim_to_mqtt.py --arm-no-globe  # armbands without their globe: they run on the site WBGT

Needs paho-mqtt >= 2 (pip install -r requirements.txt).
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

HUB_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REAL = os.path.normpath(os.path.join(HUB_DIR, "..", "firmware", ".pio", "build", "native", "program.exe"))
FAKE = os.path.join(HUB_DIR, "tools", "fake_device.py")
ROOT = "safedor/v1"
DEFAULT_DEVICES = "arm-02:armband:full_shift,arm-03:armband:shade_light,robot-01:robot:full_shift"
# Same as hub.py DEFAULT_ARM_SENSORS / ARM_SENSORS_NO_GLOBE: the armband has its own globe (DS18B20 in a 40 mm black
# ball) unless --arm-no-globe.
ARM_SENSORS = "ppg,skin,imu,amb,globe"
ARM_SENSORS_NO_GLOBE = "ppg,skin,imu,amb"


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def sim_has_option(exe, opt):
    """True if the simulator's --help mentions opt (unknown options make it exit with code 2)."""
    cmd = [sys.executable, "-I", exe, "--help"] if exe.lower().endswith(".py") else [exe, "--help"]
    try:
        p = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return False
    return opt.encode("ascii") in (p.stdout or b"") + (p.stderr or b"")


class FakeBoard:
    def __init__(self, a, dev, role, scenario, exe):
        import paho.mqtt.client as mqtt
        self.mqtt = mqtt
        self.a, self.dev, self.role = a, dev, role
        cmd = [sys.executable, "-u", exe] if exe.lower().endswith(".py") else [exe]
        cmd += ["--role", role, "--dev", dev, "--scenario", scenario, "--speed", str(a.speed)]
        if a.start:
            cmd += ["--start", a.start]
        if a.duration_min is not None:
            cmd += ["--duration-min", str(a.duration_min)]
        if role == "armband" and a.arm_sensors and a.arm_sensors != "default":
            cmd += ["--sensors", a.arm_sensors]
        if role == "armband" and a.body_pass:
            cmd += ["--body", a.body]
        if a.seed is not None:
            cmd += ["--seed", str(a.seed)]
        if a.truth:
            cmd += ["--truth"]
        self.cmdline = cmd
        self.proc = None
        self.wlock = threading.Lock()
        self.published = 0
        self.cmds_in = 0
        host, _, port = a.broker.rpartition(":")
        self.host, self.port = (host or a.broker), int(port or 1883)
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="safedor-sim-%s-%d" % (dev, os.getpid()))
        offline = json.dumps({"v": 1, "type": "status", "dev": dev, "online": False}, separators=(",", ":"))
        c.will_set("%s/%s/status" % (ROOT, dev), offline, qos=1, retain=True)
        c.on_connect = self.on_connect
        c.on_message = self.on_message
        c.reconnect_delay_set(1, 10)
        self.client = c

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        if getattr(reason_code, "is_failure", False):
            log("%s: connect failed %s" % (self.dev, reason_code))
            return
        subs = [("%s/%s/cmd" % (ROOT, self.dev), 1)]
        if self.role == "armband":
            subs.append((ROOT + "/site/env", 1))
        client.subscribe(subs)

    def on_message(self, client, userdata, msg):
        text = msg.payload.decode("utf-8", "replace").strip()
        if msg.topic.endswith("/site/env"):
            try:
                env = json.loads(text)
            except ValueError:
                return
            if not isinstance(env, dict):
                return
            env["type"], env["cmd"] = "cmd", "env"
            env.setdefault("v", 1)  # the firmware's strict parser needs "v":1
            text = json.dumps(env, separators=(",", ":"))
        self.cmds_in += 1
        self.write(text)

    def write(self, line):
        if self.proc is None or self.proc.poll() is not None:
            return
        with self.wlock:
            try:
                self.proc.stdin.write((line + "\n").encode("utf-8"))
                self.proc.stdin.flush()
            except (OSError, ValueError):
                pass

    def start(self):
        self.client.connect(self.host, self.port, keepalive=30)
        self.client.loop_start()
        self.proc = subprocess.Popen(self.cmdline, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, bufsize=0)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()

    def read_loop(self):
        for raw in iter(self.proc.stdout.readline, b""):
            line = raw.decode("utf-8", "replace").strip()
            if not line:
                continue
            if line.startswith("#"):
                if self.a.verbose:
                    log("[%s] %s" % (self.dev, line))
                continue
            try:
                typ = json.loads(line).get("type")
            except (ValueError, AttributeError):
                continue
            if typ not in ("telemetry", "event", "status"):
                continue
            self.client.publish("%s/%s/%s" % (ROOT, self.dev, typ), line, qos=0 if typ == "telemetry" else 1,
                                retain=(typ == "status"))
            self.published += 1
        self.proc.wait()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        # a clean disconnect does not fire the Last Will, so say "offline" ourselves
        offline = json.dumps({"v": 1, "type": "status", "dev": self.dev, "online": False}, separators=(",", ":"))
        info = self.client.publish("%s/%s/status" % (ROOT, self.dev), offline, qos=1, retain=True)
        try:
            info.wait_for_publish(2)
        except (RuntimeError, ValueError):
            pass
        self.client.disconnect()
        self.client.loop_stop()


def main():
    p = argparse.ArgumentParser(description="simulated boards over MQTT")
    p.add_argument("--broker", default="127.0.0.1:1883", help="host:port")
    p.add_argument("--devices", default=DEFAULT_DEVICES, help="dev:role:scenario,... (default: %(default)s)")
    p.add_argument("--speed", type=float, default=60)
    p.add_argument("--start", help="simulated start, e.g. 2026-12-16T08:00:00+07:00 (default: the simulator's own); "
                                    "'now' = the PC's local time (the weather follows the time of day)")
    p.add_argument("--duration-min", type=float, default=None)
    p.add_argument("--sim-exe", default=REAL if os.path.isfile(REAL) else FAKE)
    p.add_argument("--arm-sensors", default=ARM_SENSORS,
                   help="--sensors for the armbands (default %(default)s: own globe, same as hub.py --sim; "
                        "'default' = sim's own)")
    p.add_argument("--arm-no-globe", action="store_true",
                   help="armbands without a globe (--arm-sensors %s): they run on the site WBGT from the hub's "
                        "safedor/v1/site/env" % ARM_SENSORS_NO_GLOBE)
    p.add_argument("--no-truth", dest="truth", action="store_false")
    p.add_argument("--seed", type=int, default=None, help="random seed passed to the simulator")
    p.add_argument("--body", default=None, help="armband body model (e.g. jos3, simple), passed as --body only if "
                                                "the simulator has that option")
    p.add_argument("--verbose", action="store_true")
    a = p.parse_args()
    if a.arm_no_globe:
        if a.arm_sensors not in (ARM_SENSORS, ARM_SENSORS_NO_GLOBE):
            p.error("--arm-no-globe and --arm-sensors %s: choose one" % a.arm_sensors)
        a.arm_sensors = ARM_SENSORS_NO_GLOBE
    try:
        import paho.mqtt.client  # noqa: F401
    except ImportError:
        print("needs paho-mqtt>=2: pip install -r requirements.txt", file=sys.stderr)
        return 2
    if a.start and a.start.lower() == "now":
        a.start = datetime.now().astimezone().isoformat(timespec="seconds")
    exe = os.path.abspath(a.sim_exe)
    if not os.path.isfile(exe):
        print("simulator not found: %s" % exe, file=sys.stderr)
        return 2
    a.body_pass = bool(a.body) and sim_has_option(exe, "--body")
    if a.body and not a.body_pass:
        log("this simulator build has no --body option; armbands use its built-in body model")
    boards = []
    for spec in a.devices.split(","):
        dev, role, scen = spec.split(":")
        boards.append(FakeBoard(a, dev, role, scen, exe))
    log("simulator %s, broker %s, devices %s" % (os.path.basename(exe), a.broker, ", ".join(b.dev for b in boards)))
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *x: stop.set())
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, lambda *x: stop.set())
    for b in boards:
        b.start()
    last = time.time()
    try:
        while not stop.is_set() and any(b.running() for b in boards):
            time.sleep(0.3)
            if time.time() - last > 15:
                last = time.time()
                log(" | ".join("%s out %d in %d" % (b.dev, b.published, b.cmds_in) for b in boards))
    except KeyboardInterrupt:
        pass
    for b in boards:
        b.stop()
    log("stopped: " + " | ".join("%s out %d in %d" % (b.dev, b.published, b.cmds_in) for b in boards))
    return 0


if __name__ == "__main__":
    sys.exit(main())
