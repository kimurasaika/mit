"""fakehub_cli.py - test only: run tools/test_server.py's FakeHub as a process (for the e2e test
tools/test_mode_e2e.mjs). Never a real hub, never a serial port.

    python -B tools/fakehub_cli.py [--devs arm-fab0,arm-02] [--sim arm-02] [--period 0.1] [--port 0]

Binds 127.0.0.1 only, on a free port (default) or the given one; 8080 / 8081 (the real hubs) and
8765 (the owner's sandbox server) are refused. Prints 'FAKEHUB <url>' once it listens, then reads
stdin until EOF or a 'quit' line, prints 'REQUESTS <json>' (the sorted unique [method, path] pairs
the hub received), closes the hub and exits 0. --sim: the devices whose status says "sim": true
(simulated armbands); the others are real boards ("sim": false).

While it runs, a stdin line 'set <dev> <key> <json value>' overrides one telemetry key of that
armband from now on (FakeHub.set_tel; e.g. 'set arm-fab0 act 0.0' makes the band still, 'set
arm-fab0 act 0.1' walking again; the value null deletes the key) and prints 'SET <dev> <key>'.
A bad line prints 'ERROR <reason>' and changes nothing.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.dont_write_bytecode = True                       # no __pycache__ in the project
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_server import FakeHub  # noqa: E402

REFUSED_PORTS = (8080, 8081, 8765)


def _names(text: str) -> list:
    return [x.strip() for x in (text or "").split(",") if x.strip()]


def _set(hub, cmd: str) -> str:
    """'set <dev> <key> <json value>' -> FakeHub.set_tel(dev, key=value); the reply line"""
    parts = cmd.split(None, 3)
    if len(parts) != 4:
        return "ERROR usage: set <dev> <key> <json value>"
    _, dev, key, raw = parts
    if dev not in hub.devs:
        return f"ERROR unknown armband {dev}"
    if not key.isidentifier():
        return f"ERROR bad key {key}"
    try:
        value = json.loads(raw)
    except ValueError:
        return f"ERROR bad JSON value {raw}"
    hub.set_tel(dev, **{key: value})
    return f"SET {dev} {key}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Run the test FakeHub (127.0.0.1 only).")
    ap.add_argument("--devs", default="arm-fab0", help="comma list of armbands (default arm-fab0)")
    ap.add_argument("--sim", default="", help="comma list of simulated armbands (status sim true)")
    ap.add_argument("--period", type=float, default=0.1, help="telemetry period in s (default 0.1)")
    ap.add_argument("--port", type=int, default=0, help="0 = a free port (default)")
    a = ap.parse_args(argv)
    devs, sim = _names(a.devs), _names(a.sim)
    if not devs:
        ap.error("--devs: at least one armband")
    if any(d not in devs for d in sim):
        ap.error("--sim: every simulated armband must be in --devs")
    if not 0.02 <= a.period <= 5.0:
        ap.error("--period: 0.02-5 s")
    if a.port in REFUSED_PORTS or not 0 <= a.port <= 65535:
        ap.error(f"--port {a.port} is refused (8080 / 8081 are real hubs, 8765 the sandbox)")
    hub = FakeHub(devs=tuple(devs), sim_devs=tuple(sim), period=a.period, port=a.port)
    try:
        if hub.port in REFUSED_PORTS:
            print(f"ERROR bound a refused port {hub.port}", flush=True)
            return 2
        print(f"FAKEHUB {hub.url}", flush=True)
        try:
            for line in sys.stdin:
                cmd = line.strip()
                if cmd.lower() == "quit":
                    break
                if cmd.startswith("set "):
                    print(_set(hub, cmd), flush=True)
        except KeyboardInterrupt:
            pass
        with hub.lock:
            reqs = sorted({(m, p) for m, p in hub.requests})
        print("REQUESTS " + json.dumps([list(r) for r in reqs]), flush=True)
    finally:
        hub.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
