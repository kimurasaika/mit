# SafeFlow dashboards

Prototype dashboards for the SafeFlow heat-safety armband (API v1).

- `dashboard/index.html` — owner / site supervisor view (desktop). Built-in simulator; `Connect` reads live MQTT over WebSocket (`safedor/v1/<dev>/<type>`).
- `dashboard/worker.html?dev=arm-02` — worker view (phone). Add `&mqtt=ws://hub:9001` for live data, `&demo` to simulate a fall.
- `refs/NOTES.md` — notes on papers used as references (fatigue, heatmaps, heat stress).

Notes
- Owner sees band tag ids only (no worker names).
- The "Crowding by floor" heatmap is a MOCK: fields `floor` / `nbr` / `pos` are not in API v1 (no UWB hardware yet).
- Work hours, fatigue and anomaly flags are derived on the page, not API fields.
