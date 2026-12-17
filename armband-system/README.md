# Heat-strain armband + cooling robot: firmware, PC simulator, hub

One code base for the worker armband (XIAO ESP32-C3 on the upper arm) and the cooling robot.
The same C++ logic runs on the real board and on the PC with virtual sensors, so the firmware and the
dashboard are tested before the parts arrive. Everything is open source.

## Status (16 Dec 2026)

| Part | State |
|---|---|
| Firmware logic (`firmware/lib/core`) | Done. 62 unit tests pass on the PC. Heart rate from raw PPG, signal-trust score, estimated core temp (heat-balance Kalman filter: work level + WBGT drive it, trusted HR corrects it), PSI, heat index, WBGT estimate vs Thai limits, 4 risk levels, vibration patterns, removed / rest / fall detection. |
| PC simulator (`firmware/lib/sim`, `src/sim_main.cpp`) | Done. Raw virtual sensors (MAX30102 PPG 25 Hz, MPU6050, MAX30205, SHT31, DS18B20 globe) driven by a body model and a hot Bangkok day. Body model: JOS-3 human thermoregulation model (C++ port, matches pythermalcomfort to ~1e-11 C), with HR from cardiac output, dehydration and an HR cap; robot cooling = its fan. The older simple model stays as `--body simple`. |
| ESP32 firmware (`firmware/src`) | Compiles for XIAO ESP32-C3 and ESP32-S3 (envs `armband`, `robot`, `bringup` + `_s3`). Not yet run on hardware: parts not arrived. |
| Hub + dashboard (`hub/`) | Done. Sim, USB serial and MQTT paths tested on the PC; selftest passes (109 checks). Robot dispatch: safety queue, minimum cooling time, pre-emption, liveness and missing-data rules (`docs/HUB.md` section 5). |
| Core-temp warning, simulated | On JOS-3 workers the estimate is within ~0.2 C (mean abs error). On two held-out sets every warning event came within 5 min (40/40, 72/72); every danger episode was flagged, but some up to ~70 min late; false danger ~2 min per shift. Limits: a body that is not JOS-3 reads ~0.3 C high (false danger ~1 h per shift); a wrong resting HR in the profile can make danger up to ~3 h late. Details: `docs/ALGORITHMS.md` section 13. |

## Stack (all open source)

| Layer | Tool | Licence |
|---|---|---|
| Build + flash | PlatformIO Core | Apache-2.0 |
| Board framework | Arduino-ESP32 | LGPL-2.1 |
| Sensor drivers | SparkFun MAX3010x, Adafruit SHT31 / MPU6050, OneWire, DallasTemperature | MIT / BSD / LGPL |
| JSON, MQTT client | ArduinoJson, PubSubClient | MIT |
| Body model (sim) | JOS-3, C++ port of pythermalcomfort 4.8.1 | MIT |
| Hub | Python 3.12 standard library (+ paho-mqtt, pyserial only for real boards) | PSF / EPL / BSD |
| Broker | Mosquitto or amqtt | EPL-2.0 / MIT |

Wokwi is not used: its simulator is closed source.

## Folder map

```
README.md                 this file: the way
docs/ARCHITECTURE.md      data flow, layout, simulator + hub CLI
docs/DATA-CONTRACT.md     the JSON messages and MQTT topics (fixed)
docs/ALGORITHMS.md        every formula, constant, source, limit, validation numbers
docs/SIMULATOR.md         body model + virtual sensors, assumptions
docs/WIRING.md            pins, addresses, motor driver, battery divider, flashing, first power-on
docs/HUB.md               hub usage, API, dispatch policy, MQTT test path
firmware/                 PlatformIO project (lib/hal = the seam, lib/core = logic, lib/sim = virtual sensors)
hub/                      hub.py, dashboard (web/), tools/ (selftest, sim_to_mqtt, export_csv, fake_device)
```

## 1. Run the whole system on the PC (no hardware)

```powershell
powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1
```

It builds the simulator if needed, starts 2 virtual workers (`arm-02` moderate work in sun and shade with heavy
bursts, `arm-03` light work in the shade) + `robot-01`, and opens the dashboard at http://localhost:8080. Default speed 60 = one
simulated hour per real minute. Stop with Ctrl+C.

Other useful commands (run in `hub\`):

```powershell
python tools\selftest.py
```

```powershell
python tools\export_csv.py --dev arm-02 --out arm-02.csv
```

Run one virtual armband by itself (prints JSON lines; `--truth` adds the simulated true values):

```powershell
firmware\.pio\build\native\program.exe --role armband --dev arm-02 --scenario full_shift --speed 0 --duration-min 60 --truth
```

Scenarios: `full_shift`, `shade_light`, `rest`, `artifact`, `removed`, `loose_band`. Robot: `--role robot`.
Body model: `--body jos3` (default) or `--body simple`. All options: `program.exe --help` and `docs/SIMULATOR.md`.

## 2. When the parts arrive (in this order)

PlatformIO is not on PATH on this PC. Set it once per terminal:

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
```

1. **Board alone.** Plug the XIAO by USB, in `firmware\`: flash the bring-up program and open the monitor.

   ```powershell
   & $pio run -e bringup -t upload
   ```

   ```powershell
   & $pio device monitor
   ```

2. **One sensor at a time** (power off while wiring). Wire per `docs/WIRING.md`: SHT31, MAX30205,
   MPU6050, MAX30102 on I2C (D4/D5), DS18B20 on D3 with the 4.7 kOhm pull-up, motor on D2 **through a
   transistor + diode, never straight to the pin**. After each one, the bring-up scan must show its address
   and live readings. Checklist: `docs/WIRING.md` section 9.
3. **Armband firmware over USB.** Flash `armband`, close the monitor, then in `hub\`:

   ```powershell
   & $pio run -e armband -t upload
   ```

   ```powershell
   python hub.py --serial COM5
   ```

   (Use the COM port Windows shows. Needs `pyserial`, already installed.)
4. **Wi-Fi.** Use a phone hotspot on 2.4 GHz (venue Wi-Fi often blocks devices from talking to each other).
   Copy `firmware/include/secrets.example.h` to `secrets.h`, fill in Wi-Fi + the laptop IP, re-flash, run a
   broker on the laptop and `python hub.py --mqtt 127.0.0.1:1883`. Steps: `docs/HUB.md` section 10.
5. **Robot.** Flash `robot` on the second board (SHT31 + globe ball + fan driver). The hub dispatches it
   when a worker needs it: danger, or warning with a body reason, or a WBGT warning from the worker's own globe
   (`docs/HUB.md` section 5).
6. **Before the demo.** Give each wearer a profile first: resting HR (5 min seated, measured) and age, sent with
   the `profile` command (dashboard or `POST /api/cmd`). A wrong resting HR is the largest error source of the
   core estimate. Then team members wear the band: walk, carry, hammer, rest. Compare with the simulator, tune
   thresholds in `firmware/include/config.h`, and show real accuracy numbers, not simulator ones.

Do not fit the battery divider on A0 of the C3 (strapping pin: the board may not boot). Use D1.

## 3. What the numbers mean (say this to judges)

- Heart rate is measured. Core temperature and WBGT are **estimates**, labelled ESTIMATED everywhere.
- Upper-arm PPG is weaker than finger or wrist, and work motion corrupts it. The firmware scores every
  heart-rate value and only trusts clean ones; during heavy work most values are untrusted.
- Simulator accuracy is not real-world accuracy. Real numbers come from step 6 above.
- Privacy: the raw PPG/IMU sample streams stay on the armband (only summaries such as `act` and the 2 s mean `acc` leave it), no location, no productivity score, no ranking of workers.

## 4. Known gaps

- Not run on real hardware yet (drivers, pins and current draw need checking on the bench).
- The core estimate is tuned and tested on JOS-3 only. On a different body (the simple model) it reads ~0.3 C
  high, and a wrong resting HR delays danger. Only real core data (ingestible pill or rectal probe) can settle it.
- A steady PPG artifact inside the plausibility bound (e.g. a cadence lock at 1.5x the true HR) can still move
  the core estimate.
- `docs/ALGORITHMS.md` (limits, section 14) and `docs/SIMULATOR.md` list the other open questions (globe size,
  no wind sensor, metabolic rate from the IMU).
