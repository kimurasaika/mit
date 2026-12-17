# Armband system architecture (build spec)

Goal: one code base for the heat-strain armband + cooling robot that runs **on the real XIAO ESP32-C3** and **on the PC with virtual sensors**, so firmware and dashboard are tested before the parts arrive.

Everything is open source: PlatformIO Core (Apache-2.0), Arduino-ESP32 core (LGPL-2.1), sensor libraries (MIT/BSD/LGPL), ArduinoJson (MIT), PubSubClient (MIT), Python stdlib + paho-mqtt (EPL-2.0/EDL-1.0) + pyserial (BSD) + amqtt broker (MIT) or Mosquitto (EPL-2.0). Wokwi is NOT used (its simulator is closed source).

## Data flow

```
 armband (XIAO C3)                          PC hub (Python)                     browser
 MAX30102 PPG 25 Hz ─┐                       hub.py                              dashboard
 MPU6050 IMU 25 Hz ──┤  ArmbandApp           ├─ ingest: --sim | --serial | --mqtt
 MAX30205 skin 1 Hz ─┼─ (lib/core) ─ JSON ──>├─ SQLite history (hub/data/*.db)   <── SSE /api/stream
 SHT31 air 1 Hz ─────┤  HR, core temp, PSI,  ├─ site env -> armbands             ──> POST /api/cmd
 DS18B20 globe ──────┘  WBGT, risk, vibrate  ├─ robot dispatch policy
                                             └─ CSV export
 robot (XIAO C3): SHT31 + globe + fan  <── cmd "cool" ──┘
```

Same JSON on every path: see `DATA-CONTRACT.md`. The seam between logic and hardware: `firmware/lib/hal/hal.h` (do not change its interfaces without updating every implementer).

## Folder layout and owner

```
armband-system/
  README.md                      the way: stack, run sim, flash, roadmap        (lead)
  docs/DATA-CONTRACT.md          message contract                               (lead, fixed)
  docs/ARCHITECTURE.md           this file                                      (lead, fixed)
  docs/ALGORITHMS.md             every formula + constant + source + validation (firmware-core)
  docs/SIMULATOR.md              JOS-3 body + virtual sensors, assumptions      (firmware-core)
  docs/WIRING.md                 pins, addresses, motor driver, battery divider (esp32)
  docs/HUB.md                    hub usage, API, MQTT test path                 (hub)
  firmware/
    platformio.ini               envs: native (core/sim/tests), armband, robot, bringup (+ _s3 for XIAO ESP32-S3)
    include/config.h             pins, periods, thresholds (shared by all envs; no Arduino includes)
    include/secrets.example.h    Wi-Fi + MQTT placeholders; real secrets.h is gitignored
    lib/hal/hal.h                interfaces (fixed)
    lib/core/                    portable C++14 logic: ArmbandApp, RobotApp, ppg_hr, motion, physio, core_est (core-temp Kalman), heat (HI/WBGT), risk, wear_state, json_io   (firmware-core)
    lib/sim/                     virtual sensors + JOS-3 body (lib/sim/jos3, C++ port) + weather + scenarios (native only)        (firmware-core)
    src/sim_main.cpp             PC simulator entry (native env only)                                                            (firmware-core)
    src/armband_main.cpp         ESP32 armband entry                                                                             (esp32)
    src/robot_main.cpp           ESP32 robot entry                                                                               (esp32)
    src/drivers/                 real drivers implementing hal.h + Wi-Fi/MQTT/Serial output                                       (esp32)
    test/test_core/, test_sim/   Unity tests (62), run with: pio test -e native                                                  (firmware-core)
    tools/eval/                  core_eval.py (estimator evaluation: calib / test / test2 / test3 sets), tune_core.py            (firmware-core)
  hub/
    hub.py                       ingest + store + web + dispatch                                                                  (hub)
    web/                         dashboard (vanilla HTML/CSS/JS, no CDN)                                                         (hub)
    tools/                       sim_to_mqtt.py (fake devices over MQTT), export_csv.py, selftest.py                              (hub)
    requirements.txt             only for --mqtt/--serial; --sim mode is pure stdlib                                              (hub)
    run-sim.ps1                  one command: build sim exe + start hub in sim mode                                              (hub)
```

## Core API (lib/core, used by sim_main.cpp and armband_main.cpp / robot_main.cpp)

```cpp
namespace core {
struct AppConfig {
  const char* devId;            // "arm-02"
  const char* fw;               // "0.1.0"
  bool isSim;                   // status.sim
  uint32_t telemetryPeriodMs;   // default 2000
  uint32_t statusPeriodMs;      // default 30000
};
class ArmbandApp {
 public:
  ArmbandApp(const hal::ArmbandHal& hal, const AppConfig& cfg);
  void begin();                         // probe sensors (begin() each), send boot event + status
  void loop();                          // call often; schedules itself from hal.clock->millis()
  void onCommand(const char* jsonLine); // one command (MQTT payload or Serial/stdin line)
  bool cooling() const;                 // last "cooling" command state
};
class RobotApp {
 public:
  RobotApp(const hal::RobotHal& hal, const AppConfig& cfg);
  void begin();
  void loop();
  void onCommand(const char* jsonLine);
};
}
```

Main loops call `loop()` at >= 25 Hz (ESP32: every pass of `loop()`; sim: every 40 ms of simulated time).

## PC simulator CLI (native env output: `firmware/.pio/build/native/program.exe`)

```
program.exe --role armband --dev arm-02 --scenario full_shift --speed 60
            [--start 2026-12-16T08:00:00+07:00] [--duration-min 240] [--seed 1]
            [--sensors ppg,skin,imu,amb,globe] [--hr-rest 68] [--age 32] [--truth]
            [--body jos3|simple] [--sex m|f] [--height 1.70] [--weight 65] [--fat 18] [--person reference|random]
            [--wind 0.5] [--clo 0.6] [--fan-speed 2.5] [--mist] [--robot-shade] [--cooling-window HH:MM-HH:MM]
            [--met-scale 1.0] [--met-shift 0] [--hr-offset 0] [--profile-hr-rest N]
            [--site-env robot] [--env-period-s 10]
program.exe --role robot --dev robot-01 --scenario full_shift --speed 60
```

`program.exe --help` prints the full list (also sensor-fault options). Every option, default and source: `SIMULATOR.md`. Bad values exit with code 2.

- stdout: JSON lines per DATA-CONTRACT + `# ...` log lines; flush every line.
- stdin: JSON command lines, read without blocking (Windows: PeekNamedPipe on a pipe; ignore a console stdin). EOF on stdin is not an error.
- `--speed N`: N simulated seconds per real second (sleep to pace). `--speed 0`: as fast as possible.
- Exits after `--duration-min` simulated minutes (default 240) with exit code 0.
- Scenarios: `full_shift` (moderate work alternating sun and shade, heavy bursts 10:00-10:20 and 13:00-13:30, breaks; reaches danger before noon unless cooled), `shade_light` (light work in shade, one fall at 10:15), `rest` (sitting in shade), `artifact` (heavy arm motion bursts corrupt PPG), `removed` (armband off), `loose_band` (= full_shift with a loose band 13:00-13:10). Schedules: `SIMULATOR.md` section 8. Robot role follows the same weather timeline for its SHT31 + globe.
- Body model: `--body jos3` (default; JOS-3 human thermoregulation model, 17 segments; the C++ port matches pythermalcomfort 4.8.1 to ~1e-11 C) or `--body simple` (old first-order model, the estimator's out-of-family check). `--truth` adds `_truth` (DATA-CONTRACT).
- The `cooling` command (hub -> armband) cools the virtual body: JOS-3 gets the robot's fan (2.5 m/s; `--robot-shade` / `--mist` add shade / mist), with no hand-tuned core offset.

## Hub CLI

```
python hub.py --sim [--speed 60] [--port 8080]          # spawns arm-02 (full_shift), arm-03 (shade_light), robot-01; armbands have their own globe ([--arm-no-globe] to use the robot's site WBGT)
python hub.py --mqtt 192.168.1.10:1883 [--port 8080]    # real boards on Wi-Fi
python hub.py --serial COM5 [--serial COM6]             # real boards on USB
```

Dispatch policy (hub), in short; the full rules are `HUB.md` section 5:
- A safety queue, not a ranking: priority 3 = danger, 2 = warning with a body reason (`psi`, `core`, `hr`, `skin`), 1 = WBGT warning measured by the worker's own globe, 0 = no robot (caution or lower; a WBGT warning from the robot's site globe or heat index alone only raises a `heat_advisory`).
- Dispatch the highest priority first (then the longest waiting): robot `cool {target, on:true}`; while the robot reports `cooling` that target, the armband gets `cooling {on:true}`.
- Release after 120 s with no body-level need AND at least 10 min of real cooling; then a 10-min re-dispatch cooldown (danger always goes). An environment-only job (priority 1) ends after its 10 min of cooling, at most 15 min after dispatch, so the robot never stays on one worker all shift without a body reason.
- Pre-emption: danger takes the robot from any lower auto job; a body reason at warning takes it from a pure environment-only job.
- Missing data is not calm: removed band, lost WBGT or stale site env hold the release (max 15 min, then `data_missing`). Liveness: a silent armband or robot for 30 s ends the job (`target_offline` / `robot_offline`). Commands the robot refuses 3 times end the job (`cmd_refused`).
- The dashboard can also dispatch / stop by hand (manual jobs are never pre-empted).

Site env (hub): latest robot (or any device with a globe) telemetry -> `env` message to every armband: MQTT retained `safedor/v1/site/env`, or an `env` command line on Serial/stdin.

## Rules for all code

- Firmware C++14 (the PC compiler is MinGW.org GCC 6.3, 32-bit): no `std::optional`, no `std::thread`, no `std::to_string`; use `snprintf`. No exceptions. No heap use in loops on device.
- Missing data is `NAN` in C++ and `null` in JSON.
- Hub: Python 3.12, `--sim` mode uses only the standard library. Dashboard works offline (no CDN).
- Nothing generated (builds, DBs, venvs, logs) is left inside this folder at the end except `firmware/.pio/libdeps` cache. Python venvs live outside the project: `C:\Users\User\.venvs\safedor-hub` (MQTT tools) and `C:\Users\User\.venvs\jos3-ref` (pythermalcomfort reference for the JOS-3 tests and `tune_core.py`).
