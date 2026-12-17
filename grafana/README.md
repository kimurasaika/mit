# SafeFlow Grafana Dashboard

Near-real-time Grafana dashboard for SafeFlow armband telemetry and events stored in the hub's SQLite database (`../armband-system/hub/data/safedor.db`).

## How to run

1. Start the SafeFlow hub (adjust the serial port if needed):
   ```sh
   python hub.py --serial COM3
   ```
2. From this folder, start Grafana:
   ```sh
   docker compose up -d
   ```
3. Open [http://localhost:3000](http://localhost:3000) in your browser and select the **SafeFlow armband (live)** dashboard. Anonymous view access is enabled (admin password: `safeflow`).

## Note on simulated data

Any values or statuses marked `SIM` come from demo mode rather than live sensor readings.
