# SafeFlow dashboards

**[Download SafeFlow Pole for Mac or Windows](https://github.com/kimurasaika/mit/releases/tag/pole-v1.0.0)** · Double-click, choose a pole and join the map.

**[Join the BLE live map](armband-system/docs/LIVE-MAP.md)** with a laptop or Android phone. Includes the three-receiver setup and simulation.

**New here? Read [`docs/HOW-IT-WORKS.md`](docs/HOW-IT-WORKS.md)**: how the armband hardware, firmware, hub and dashboards (owner, worker, Grafana) work end to end, and how to run them.

Prototype dashboards for the SafeFlow heat-safety armband (API v1).

- `dashboard/index.html` — owner / site supervisor view (desktop). Built-in simulator; `Connect` reads live MQTT over WebSocket (`safedor/v1/<dev>/<type>`).
- `dashboard/worker.html?dev=arm-02` — worker view (phone). Add `&mqtt=ws://hub:9001` for live data, `&demo` to simulate a fall.
- `refs/NOTES.md` — notes on papers used as references (fatigue, heatmaps, heat stress).

Notes
- Owner sees band tag ids only (no worker names).
- The "Crowding by floor" heatmap is a MOCK: fields `floor` / `nbr` / `pos` are not in API v1 (no UWB hardware yet).
- Work hours, fatigue and anomaly flags are derived on the page, not API fields.

## Armband hardware + simulation

Added from the SafeFlow hackathon working repo (snapshot `ce201a6`, 2026-12-17). Start at `HANDOVER.md`.

- `armband-system/` — armband firmware (PlatformIO, XIAO ESP32-S3: LIS3DH, DHT20, PPG, skin temp) and the data hub (MQTT broker, `hub.py`, Wi-Fi run scripts). Copy `firmware/include/secrets.example.h` to `secrets.h` for Wi-Fi.
- `armband-data-api/` — API v1 spec (MQTT topics, telemetry / event / cmd messages), validator, example captures from the board and the sim.
- `proximity-sim/` — `proxsim`: worker / machine proximity and heat simulation (JOS-3 thermal plug-in), UWB crowd mapping.
- `proximity-3d/` — three.js 3D view of proxsim: construction site scene, LIVE DATA / SIMULATION modes, presentation film (`?present=story`). Build with `node tools/build.mjs`.

Simulation only. Not safety-certified.
