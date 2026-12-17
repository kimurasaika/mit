#!/usr/bin/env python3
"""snapshot_reference.py - copy the firmware/hub files this package was checked against into reference/.

Reads ../armband-system (never writes there) and rewrites reference/ plus reference/SNAPSHOT.md (file list, size,
modified time, sha256). Run it again when the firmware changes, then re-run the checks in README section 9.

  python tools/snapshot_reference.py            # copy + write SNAPSHOT.md
  python tools/snapshot_reference.py --check    # only compare reference/ with ../armband-system (exit 1 if different)
"""
import argparse
import datetime
import hashlib
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent          # armband-data-api/
SRC = ROOT.parent / "armband-system"
DST = ROOT / "reference"
# (source glob relative to armband-system, why it is here)
FILES = [
    ("firmware/lib/hal/hal.h", "the hardware interface a port implements"),
    ("firmware/lib/core/*.h", "device logic (portable C++14, needs ArduinoJson 7)"),
    ("firmware/lib/core/*.cpp", "device logic"),
    ("firmware/include/config.h", "every constant (periods, limits, pins, addresses)"),
    ("firmware/include/secrets.example.h", "Wi-Fi / MQTT settings template"),
    ("firmware/platformio.ini", "build envs and pinned library versions"),
    ("firmware/src/armband_main.cpp", "ESP32 armband entry: how the drivers are wired into hal.h"),
    ("firmware/src/drivers/*", "ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP"),
    ("firmware/lib/netcfg/*", "network settings: Serial-only netcfg commands, hub beacon parser, held events"),
    ("hub/hub.py", "the hub (cited for the MUST rules)"),
    ("hub/tools/hub_beacon.py", "UDP beacon that tells boards the MQTT broker address (Wi-Fi run)"),
    ("hub/tools/band_netcfg.py", "host tool for the Serial-only netcfg commands"),
    ("hub/run-wifi.ps1", "Wi-Fi run script: broker, hub, beacon, ports"),
    ("docs/DATA-CONTRACT.md", "contract v1"),
    ("docs/ALGORITHMS.md", "every formula and threshold"),
    ("docs/ARCHITECTURE.md", "core API"),
    ("docs/WIRING.md", "wiring, addresses, motor driver"),
    ("docs/HUB.md", "hub CLI, broker setup, HTTP API"),
    ("docs/WIFI-RUN.md", "venue Wi-Fi run: MQTT, beacon, held and repeated events"),
]


def sha256(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def sources():
    out = []
    for pattern, why in FILES:
        hits = sorted(p for p in SRC.glob(pattern) if p.is_file())
        if not hits:
            raise SystemExit("missing in armband-system: %s" % pattern)
        out += [(p, why) for p in hits]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="compare only, copy nothing")
    a = ap.parse_args()
    files = sources()
    if a.check:
        diff = []
        for p, _ in files:
            rel = p.relative_to(SRC)
            q = DST / rel
            if not q.exists() or sha256(q) != sha256(p):
                diff.append(str(rel).replace("\\", "/"))
        print("\n".join("changed: " + d for d in diff) or "reference/ matches armband-system")
        return 1 if diff else 0
    if DST.exists():
        shutil.rmtree(DST)
    rows = []
    for p, why in files:
        rel = p.relative_to(SRC)
        q = DST / rel
        q.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(p, q)
        mt = datetime.datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M")
        rows.append("| `%s` | %d | %s | `%s` | %s |" % (str(rel).replace("\\", "/"), p.stat().st_size, mt,
                                                      sha256(p)[:16], why))
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    text = [
        "# Reference snapshot",
        "",
        "Copied from `../armband-system/` on %s by `tools/snapshot_reference.py`. Read only: do not edit here." % now,
        "Every `reference/...:line` citation in this package points into these copies, so the line numbers stay",
        "valid when the live firmware changes. Check for drift: `python tools/snapshot_reference.py --check`.",
        "",
        "| File | Bytes | Modified | sha256 (first 16) | Why it is here |",
        "|---|---|---|---|---|",
    ] + rows
    (DST / "SNAPSHOT.md").write_text("\n".join(text) + "\n", encoding="utf-8")
    print("copied %d files to %s" % (len(rows), DST))
    return 0


if __name__ == "__main__":
    sys.exit(main())
