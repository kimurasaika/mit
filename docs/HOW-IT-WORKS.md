# SafeFlow Armband: How It Works

Technical handover for new team members continuing the SafeFlow heat-safety armband project. Covers the hardware kit, ESP32-S3 firmware, PC hub, and dashboards end to end. Core temperature and WBGT are **estimates** (not measured); SafeFlow is a prototype and is not safety-certified or a medical device (`README.md`, `HANDOVER.md`).

---

## 1. System at a Glance

```mermaid
flowchart LR
    subgraph Band["Armband (XIAO ESP32-S3 Sense + Expansion Board)"]
        S["Sensors & UI (MAX30102, NTC, DHT20, LIS3DHTR, Light, Button, Motor, Buzzer, OLED)"]
        FW["Firmware (armband_main.cpp + drivers/ -> hal.h -> core::ArmbandApp)"]
        S --> FW
    end

    FW -->|"USB Serial (115200 JSON lines)"| HUB["PC Hub (armband-system/hub/hub.py)"]
    FW -->|"Wi-Fi 2.4 GHz MQTT (safedor/v1/dev/type)"| BROKER["MQTT Broker (TCP 1883 / WS 9001)"]
    BROKER --> HUB

    HUB --> DB[("SQLite WAL (armband-system/hub/data/safedor.db)")]
    HUB -->|"HTTP + SSE /api/stream, POST /api/cmd"| HUBWEB["Hub Web Dashboard (armband-system/hub/web/)"]
    BROKER -->|"MQTT over WebSocket"| OWNDASH["dashboard/index.html + dashboard/worker.html"]
    DB -->|"2 s copy via grafana/snapshot.py"| SNAP[("grafana/data/snapshot.db")]
    SNAP -->|"frser-sqlite-datasource"| GRAF["Grafana (grafana/dashboards/safeflow.json, :3000/d/safeflow)"]
```

- **Hardware/logic seam**: `armband-system/firmware/lib/hal/hal.h` defines sensor, actuator, clock, and output interfaces. The same portable C++14 `core::ArmbandApp` (`armband-system/firmware/lib/core/armband_app.cpp`) runs on the ESP32 and in the native PC simulator (`src/sim_main.cpp`).
- **Message contract**: API v1 JSON lines (`v: 1`) on both USB Serial and MQTT (`safedor/v1/<dev>/<type>`). Field definitions and validation rules live in `armband-data-api/docs/MESSAGES.md`.

---

## 2. Hardware Kit as Wired Today (18 Dec 2026)

Board: **Seeed Studio XIAO ESP32-S3 Sense** seated on the **Seeed Studio Expansion Board Base for XIAO** (`seeed_xiao_esp32s3`, `-DSAFEDOR_BOARD_XIAO_S3=1`, `-DSAFEDOR_EXPANSION_UI=1`). All sensors run on `3V3` with a common `GND`. Attach the U.FL antenna before using Wi-Fi (`armband-system/docs/WIRING.md`, `armband-system/docs/hw-setup.html`, `armband-system/firmware/platformio.ini`, `armband-system/firmware/include/config.h`).

| Part | Pin / GPIO or I2C Address | Firmware Flag / Driver |
|---|---|---|
| MH-ET LIVE MAX30102 (heart rate, PPG) | I2C `0x57` on `D4` SDA (`GPIO5`) / `D5` SCL (`GPIO6`), `VIN` -> `3V3`, `INT` unconnected | `I2C_ADDR_MAX30102=0x57`, `PPG_LED_AMPLITUDE=0x3F` (IR, invisible), `PPG_LED_RED_AMPLITUDE=0` (red LED off by design); `drv::Max30102Ppg` (`src/drivers/max30102_ppg.cpp`). Pull-up jumper must be `3V3` (not `1.8 V`). |
| 100k NTC thermistor (skin temp) | Header `D8 = GPIO7`; NTC to `3V3`, fixed `100 kOhm` to `GND` | `-DPIN_THERM_ADC=7` (`THERM_B=4275.0f`); `drv::AdcThermistor` (`src/drivers/therm_adc.cpp`). Replaces MAX30205. |
| Grove DHT20 (air temp & RH) | Grove IIC port, I2C `0x38` | `I2C_ADDR_DHT20=0x38`; `drv::Dht20Ambient` (`src/drivers/dht20_ambient.h`) via `core::PickAmbient`. |
| Grove LIS3DHTR (3-axis accel) | Grove IIC port, I2C `0x19` | `I2C_ADDR_LIS3DH=0x19`, `LIS3DH_CTRL_REG1=0x57` (100 Hz, +-8 g, no gyro); `drv::Lis3dhImu` (`src/drivers/lis3dh_imu.h`) via `core::PickImu`. |
| Grove Light Sensor v1.2 (sun timer) | Grove `A0/D0 = GPIO1` (ADC1) | `-DPIN_LIGHT_ADC=1`; `drv::AdcLight` (`src/drivers/light_adc.h`). Relative mV, not lux. |
| Coin vibration motor (3 V) | UART `RX7 = D7 = GPIO44` via NPN transistor driver (S8050/2N2222 + 1 kOhm base + 100 kOhm pull-down + 1N4148 flyback + 100 uF/100 nF) | `-DPIN_VIBRATOR=44`, `-DPIN_FAN_PWM=44`, `VIB_ACTIVE_HIGH=1`; `drv::GpioVibrator` (`src/drivers/actuators.h`). **Never use `TX6/D6 = GPIO43`** (ROM boot log twitches it). |
| External push button | Header `D9 = GPIO8` to `GND` (microSD pull-up holds `D9` high; replaces board button `D1 = GPIO2`) | `-DPIN_BUTTON=8`, `BUTTON_DEBOUNCE_MS=30`; `drv::GpioButton` (`src/drivers/button_gpio.cpp`). |
| Passive buzzer (expansion board) | `A3 = D3 = GPIO4` | `PIN_BUZZER=4` (auto via `SAFEDOR_EXPANSION_UI`), `BUZZER_LEDC_CHANNEL=2`, `PIN_ONEWIRE=-1`; `drv::LedcBuzzer` (`src/drivers/buzzer_ledc.h`). |
| SSD1306 OLED 128x64 (expansion board) | Shared I2C bus, `0x3C` | `I2C_ADDR_OLED=0x3C` (probed at boot); `drv::OledSsd1306` (`src/drivers/oled_ssd1306.h`). Board PCF8563 clock at `0x51` is unused. |
| Battery ADC pin (not wired) | `D2 = GPIO3` (kept off `D0`) | `-DPIN_BAT_ADC=3`, `BAT_ADC_ENABLED=0` (`bat_v` is `null`); `drv::EspPower` (`src/drivers/esp_power.h`). |

- **No MAX30205 in the kit**: skin temperature uses the `D8` NTC divider (`PIN_THERM_ADC=7`), not `drv::Max30205Temp`.
- **No DS18B20 globe on the band**: `A3/D3 = GPIO4` is occupied by the expansion-board buzzer (`PIN_ONEWIRE=-1` in `config.h`), so WBGT requires site environment data from a robot/hub.

---

## 3. Firmware (`armband-system/firmware/`)

### PlatformIO Environments (`platformio.ini`)
- **`armband_kit`** / **`bringup_kit`**: extend `armband_s3` / `bringup_s3` and pull in `[kit_pins]`, which bakes in all six kit overrides: `-DPIN_VIBRATOR=44`, `-DPIN_FAN_PWM=44`, `-DPIN_BAT_ADC=3`, `-DPIN_LIGHT_ADC=1`, `-DPIN_THERM_ADC=7`, `-DPIN_BUTTON=8`. `include/config.h` enforces compile-time `#error` checks against pin clashes and non-ADC1 analog pins.
- **`native`**: PC build (`src/sim_main.cpp` + `lib/sim` virtual sensors with JOS-3 body model) and Unity tests (`test/test_core`, `test_sim`, `test_fall`, `test_pins`, `test_safeflow`, `test_netcfg`).
- **Other envs**: `armband`, `robot`, `bringup` (XIAO ESP32-C3); `armband_s3`, `robot_s3`, `bringup_s3` (XIAO ESP32-S3 without `[kit_pins]`). ESP32 builds run at 80 MHz (`board_build.f_cpu = 80000000L`) with USB Serial/JTAG CDC (`ARDUINO_USB_MODE=1`, `ARDUINO_USB_CDC_ON_BOOT=1`).

### Boot Sequence & Main Loop (`src/armband_main.cpp`)
1. **`setup()`**: turns motor off first (`g_vib.begin()`), opens USB Serial (`drv::serialBegin(1500, 10)`), builds `g_devId` (`drv::makeDeviceId("arm", ...)` -> `arm-` + last 2 MAC bytes unless `-DDEVICE_ID`), starts I2C at 400 kHz (`drv::i2cBegin()`), initializes buzzer, button, OLED (`"SafeFlow"` + device id), power, and `g_net.begin()`, prints the `#` banner, wires `hal::ArmbandHal`, and runs `core::ArmbandApp::begin()` (probes sensors once at boot, resets algorithms, emits `boot` event + initial `status`).
2. **`loop()`**: polls USB Serial (`g_serialRx.poll(Serial, onSerialLine)`, intercepting USB-only `drv::netConfigCommand()` before `ArmbandApp::onCommand()`), polls inbound MQTT (`g_net.pollInbound(onLine)`), sends `ping` on MQTT reconnect (`g_net.takeConnected()`), prints up to 2 network logs, calls `g_app->loop()`, then `delay(1)`.
3. **`ArmbandApp::loop()`** (`lib/core/armband_app.cpp`):
   - **Fast sensors**: reads IMU every `40 ms` (25 Hz, `IMU_PERIOD_MS`) and drains the MAX30102 FIFO every loop (`Max30102Ppg::read()` polls every `20 ms`, 32-sample chip FIFO = 1.28 s). `watchFastSensors()` nulls HR/activity if PPG is silent `> 2 s` or IMU `> 1 s`, retrying `begin()` every `5 s`.
   - **Slow sensors**: skin (`1 s`), air (`2 s`), optional globe (`2 s`); readings older than `SENSOR_STALE_MS` (`10 s`) become `null`.
   - **Button, fall, 1 s logic & outputs**: polls `fall_.button()` every pass, runs `tick()` every `1 s`, updates motor/buzzer (`driveOutputs()`), refreshes OLED (`composePage()` every `250 ms`, `flushDisplay()` writes at most 1 changed row per pass so I2C never stalls 25 Hz sampling), emits telemetry every `2 s` (`TELEMETRY_PERIOD_MS`) and status every `30 s` (`STATUS_PERIOD_MS`).

### Drivers (`src/drivers/`)
- Sensors: `Max30102Ppg` (`max30102_ppg.*`), `AdcThermistor` (`therm_adc.*`), `Max30205Temp` (`max30205_temp.*`), `Lis3dhImu` / `Mpu6050Imu` (`lis3dh_imu.*`, `mpu6050_imu.*` via `core::PickImu`), `Dht20Ambient` / `Sht31Ambient` (`dht20_ambient.*`, `sht31_ambient.*` via `core::PickAmbient`), `Ds18b20Globe` (`ds18b20_globe.*`), `AdcLight` (`light_adc.*`).
- UI & actuators: `GpioVibrator` / `LedcFan` (`actuators.*`), `LedcBuzzer` (`buzzer_ledc.*`), `GpioButton` (`button_gpio.*`), `OledSsd1306` (`oled_ssd1306.*`).
- Platform & transport: `EspClock` (`esp_clock.*`), `EspPower` (`esp_power.*`), `EspOutput` (`esp_output.*`), `NetLink` (`net_link.*`), `netConfigCommand` (`net_config.*`), `SerialLines` (`serial_lines.*`), `board.*`, `device_id.*`, `i2c_util.*`.

### Core Logic (`lib/core/`)
- **PPG HR** (`PpgHr`, `ppg_hr.cpp`): 25 Hz IR, off-skin if DC `< 20000` (`PPG_OFFSKIN_IR`), 0.5–4 Hz Butterworth band-pass, adaptive peak + secondary-peak guard, median of last 8 IBIs. Quality `hr_q = qc * qn * qp * qm`; `hr_ok` requires `hr_q >= 0.6` (`HR_Q_MIN`) and low motion (`< 0.25 g` RMS, gate `< 0.30 g`).
- **Motion & wear** (`Motion`, `motion.cpp`; `WearTracker`, `wear_state.cpp`): ENMO (`act` 10 s mean; `act_lvl` 60 s mean: `rest < 0.02`, `light < 0.07`, `moderate < 0.20`, `heavy >= 0.20 g`); `removed` needs PPG off-skin 10 s + IMU still 10 s + skin cooling cue.
- **Core temp & PSI** (`CoreKalman`, `core_est.cpp`; `psiMoran`, `physio.cpp`): 1-min step (`ECTEMP_STEP_MS`). Heat-balance Kalman (`CORE_EST_MODE=1`) predicts core from metabolic class (`act_lvl`) and WBGT above NIOSH REL, corrected by trusted HR (with a `g >= 1` safety twin for danger). Stays `null` after boot until the first trusted-HR minute (or 10 work-level minutes).
- **Risk & alerts** (`RiskEngine`, `AlertPolicy`, `VibeRunner` in `risk.h`/`.cpp`; `AlarmAck` in `alarm_ack.h`/`.cpp`): evaluates `psi`, `core`, `hr`, `wbgt`, `hi`, `skin`, `sun` into `ok`/`caution`/`warning`/`danger` (30 s rise, 120 s fall). Drives motor and buzzer (`BUZZER_RISK_ALERTS=1`): `caution` 1x200 ms, `warning` 2x300 ms (5 min repeat), `danger` 3x600 ms (60 s repeat; 180 s while cooling/resting).
- **Button** (`FallFlow::button` in `fall_flow.cpp`, `ArmbandApp::onClick`, `AlarmAck`):
  - **Short press**: in `FallState::None`, silences an active/recent alarm (within pattern + 3 s) and sends `alarm_ack` (mutes same/lower risk alert 5 min, hub `vibrate` 30 s, danger 5 s); in fall `check`/`countdown`, cancels (`fall_cancel` `"button"`).
  - **Double click** (two releases `<= 600 ms` apart, `FALL_FLOW_DOUBLE_CLICK_MS`): manual SOS -> enters `FallState::Help` immediately, emits `help` with detail `"button"`, OLED shows `"SOS: 2 clicks"`.
  - **Hold (`>= 3 s`, `FALL_FLOW_LONG_PRESS_MS`)**: clears `help` (`help_clear` `"button"`) or cancels `check`/`countdown`. In `FallFlow::onShortPress()`, a fresh short press after `FALL_FLOW_HELP_GRACE_MS` (`1.5 s`) also clears `help`.
- **Fall check** (`FallFlow`, `fall_flow.cpp`; `FallTree`, `fall_tree.h`; `Motion::takeFall()`): dual candidate (`tree` decision tree + `rule` free-fall `< 0.35 g` -> impact `> 2.5 g` -> 2 s still), gated 30 s after boot and 20 s after `worn`. Stages: `check` (15 s field / 5 s demo; moving SD `> 0.30 g` for 2 s cancels `"moved"`) -> `countdown` (30 s / 10 s; 2.2 kHz beep + vibrate every 1 s) -> `help` (3 kHz beep + vibrate every 3 s).
- **Sun timer** (`SunExposure`, `sun_exposure.h`/`.cpp`): 9 s median light mV (`SUN_MV_ON=1900`, `SUN_MV_OFF=1700`), increments `sun_min` on minutes with `>= 50%` bright seconds and `hi >= 33 C` (or unknown `hi`). Caution/warning limits: light 45/60, moderate 30/45, heavy 15/30, heavy at `hi >= 42 C` 10/20 min. Emits `sun_break` at warning (`sun_lim`); 15 consecutive shade minutes reset `sun_min` to 0 (`sun_reset`).

### Messages, Transport & Wi-Fi Selection
- **Periods** (`config.h`, `armband-data-api/docs/MESSAGES.md`): `telemetry` every `2 s`, `status` every `30 s` (plus boot, `ping`, and MQTT reconnect; retained on MQTT with `online:false` Last Will), `event` on transitions (`boot`, `risk_change`, `removed`/`worn`, `rest_start`/`rest_end`, `sun_break`/`sun_reset`, `vibrate`, `alarm_ack`, `fall`, `fall_cancel`, `help`, `help_clear`, `demo`, `scn`).
- **Serial-only vs Wi-Fi/MQTT** (`EspOutput`, `NetLink`, `net_config.h`, `lib/netcfg/netcfg.h`): every message is always written to USB Serial. `NetLink::begin()` starts its FreeRTOS network task only if credentials exist in NVS (`Preferences` namespace `"safeflow_net"`, up to 3 networks set over USB via `hub/tools/band_netcfg.py`) or compiled `include/secrets.h` (`WIFI_SSID`); otherwise it runs Serial-only. Wi-Fi tries NVS networks newest-first, then `WIFI_SSID`. MQTT broker host order (`netcfg::HostChooser`): fixed NVS host -> compiled `MQTT_HOST` -> UDP discovery beacon on port `47883` (`NET_BEACON_PORT`, `"SAFEFLOW-HUB 1 mqtt=<port> root=safedor/v1"`, broadcast by `hub/tools/hub_beacon.py`, auto mode). While MQTT is down, telemetry/status drop, while up to 8 `event` messages (`NET_HOLD_EVENTS`, max 10 min) are held and replayed in order with broker-echo confirmation.

### Hardware Bring-Up Tool (`bringup_kit`, `src/bringup_main.cpp`)
- Boot runs `scanI2c()` (0x08–0x77 with names + checklist), `scanOneWire()` (off when `PIN_ONEWIRE=-1`), `startDrivers()`, 3 motor pulses, 2 buzzer beeps, and 4 OLED test lines.
- Every `1 s`, `printReadings()` prints PPG sps/IR/red/PI + live `core::PpgHr` HR/quality, NTC C, LIS3DH `|a|`, DHT20 C/%RH, LIGHT mV, BTN state, and BAT V.
- Serial keys (`handleKey()`): `v` vibrate 500 ms, `b` beep 200 ms, `s` rescan + restart drivers, `h`/`?` help (plus `f` fan ramp, `w` Wi-Fi/MQTT test, `p` pause).
- Pressing `PIN_BUTTON` immediately pulses the motor for `200 ms`.
- **Pin finder** (`SAFEDOR_BOARD_XIAO_S3`): polls unused candidate GPIOs (`D1/D2/D9/D10/D6`) every `20 ms` and prints `PINFIND GPIOx (Dy) LOW = pressed / HIGH = released`.

---

## 4. Hub (`armband-system/hub/hub.py`)

- **Inputs** (`parse_args()`, `main()`, combinable):
  - `--serial COMx` (`SerialLink`, repeatable, `--baud 115200`, opens port with DTR/RTS low so ESP32 does not reset; needs `pyserial`).
  - `--mqtt HOST:PORT` (`MqttLink`, subscribes `safedor/v1/+/{telemetry,event,status}`; needs `paho-mqtt>=2`).
  - `--sim` (`SimProcess`, spawns `arm-02`, `arm-03`, `robot-01` using `firmware/.pio/build/native/program.exe` or `--sim-exe`; stdlib only).
- **SQLite storage** (`Store`): default path `armband-system/hub/data/safedor.db` (`--db`), opened in `PRAGMA journal_mode=WAL` with a batched background writer thread (`_run()`). Four tables (every row tagged with `run`, the hub start epoch ms):
  - `telemetry`: contract columns + `demo_sim`, simulator `truth_*`, and `raw` JSON.
  - `events`: device events and hub policy decisions (`dev='hub'`).
  - `status`: device status snapshots (`io` kept in `raw` and `/api/state`).
  - `cmds`: outgoing commands with `origin` (`auto`/`manual`/`env`) and `sent` flag.
- **Web server & built-in dashboard** (`make_handler()`, `ThreadingHTTPServer`, static files in `armband-system/hub/web/`):
  - `--port` defaults to `8080`; `--bind` defaults to `127.0.0.1` (pass `--bind 0.0.0.0` for LAN access).
  - Endpoints: `GET /`, `GET /api/state`, `GET /api/history`, `GET /api/events`, `GET /api/stream` (SSE), `GET /api/export.csv`, `POST /api/cmd`.
- **Commands back to the band** (`Hub.manual_cmd()`, `Hub.send_cmd()`, `Hub._send_env()`): validated by `check_cmd()` and routed over the device's `SerialLink`/`SimProcess` or MQTT `safedor/v1/<dev>/cmd`. Supported `KNOWN_CMDS`: `vibrate` (`pattern`), `profile` (`hr_rest`, `age`, `work`), `cooling` (`on`), `cool` (robot), `env` (site environment broadcast on `safedor/v1/site/env` or Serial), `ping`, `demo` (`on`, `ttl_s`), `scn` (`fever`/`dehydrated`/`heatstroke`/`clear`), `fall` (`test`/`cancel`).

---

## 5. Dashboards

### Supervisor & Worker Pages (`dashboard/`)
- **Owner / supervisor view (`dashboard/index.html`)**: desktop site overview showing KPI counts, site heat summary, a **MOCK** "Crowding by floor" UWB heatmap (`floor`/`nbr`/`pos` are not in API v1), a sortable/filterable worker card grid (tag IDs only, derived work hours, REC body-battery fatigue, rule-based anomaly flags), an alert feed, and a worker detail drawer with sparklines and command buttons. Starts with a built-in 8-band simulator (`arm-01`–`arm-08`); clicking **Connect** with a WebSocket broker URL (`ws://<hub-ip>:9001`) loads `mqtt.min.js`, subscribes `safedor/v1/#`, and publishes commands to `safedor/v1/<dev>/cmd`.
- **Worker phone view (`dashboard/worker.html`)**: single-band mobile UI (`?dev=arm-02`). Shows an estimated body-temp ring + skin temp, Heart / Env (WBGT) / Work tiles, status & advice card, latest 5 alerts, **Request break** / **Get help** buttons, active-feature pills, and a 15 s fall-check alarm overlay (`&demo` triggers a simulated fall). Uses a 1-band simulator by default; add `&mqtt=ws://<hub-ip>:9001` for live data (subscribes `safedor/v1/<dev>/#` and `safedor/v1/site/env`, publishes phone events to `.../event` and `fall cancel` to `.../cmd`).

### Grafana (`grafana/`)
- **`grafana/docker-compose.yml`**: runs `grafana/grafana-oss:11.3.0` on port `3000` with `frser-sqlite-datasource`, anonymous `Viewer` enabled (admin password `safeflow`), 1 s min refresh, mounting `./provisioning`, `./dashboards`, and `./data:/var/lib/safeflow`. Datasource `grafana/provisioning/datasources/sqlite.yml` points to `/var/lib/safeflow/snapshot.db`.
- **`grafana/snapshot.py`**: every 2 s opens `armband-system/hub/data/safedor.db` read-only and copies it via `sqlite3.Connection.backup()` into `grafana/data/snapshot.db` with `PRAGMA journal_mode=DELETE`. **Why a copy**: Grafana runs inside a Linux container where reading a SQLite WAL database directly over a Windows Docker bind mount fails with `"disk I/O error"`.
- **Dashboard (`grafana/dashboards/safeflow.json`)**: title `"SafeFlow armband (live)"`, UID `safeflow`, 2 s refresh, `$dev` dropdown (`dev LIKE 'arm-%'`), 12 panels:
  - Stats: `Risk`, `Room °C`, `Humidity %`, `Activity level`, `Wi-Fi RSSI`, `Heart rate (bpm)` (latest non-null within 30 s).
  - Time series: `Room air (DHT20)`, `Heat index`, `Skin / core temperature`, `Activity`, `Heart rate (MH-ET LIVE)`.
  - Table: `Events (fall / SOS / help / cancel)` (latest 50 rows).
- **URL pattern**: `http://<PC-IP>:3000/d/safeflow` (locally `http://localhost:3000/d/safeflow`).

---

## 6. How to Run It (PowerShell, Step by Step)

**Rule: one program per COM port.** Close `pio device monitor` before starting `hub.py --serial`, and stop `hub.py` before flashing. (`HANDOVER.md` recommends copying `armband-system\firmware` to a temporary scratch folder before building if sharing the repo checkout.)

1. **Find the board's COM port and clear stale build flags:**
   ```powershell
   $pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
   Remove-Item Env:PLATFORMIO_BUILD_FLAGS -ErrorAction SilentlyContinue
   & $pio device list
   ```
   Note the port for `USB JTAG/serial` (`303A:1001`), e.g. `COM8`.

2. **Build, flash, and verify `bringup_kit`** (from `armband-system\firmware`, or a scratch copy of it):
   ```powershell
   & $pio run -e bringup_kit -t upload --upload-port COM8
   & $pio device monitor --port COM8
   ```
   Check: I2C scan lists `0x19` (LIS3DH), `0x38` (DHT20), `0x3C` (OLED), `0x51` (clock), `0x57` (MAX30102); 1 s readings show NTC, DHT20, LIS3DH `|a| ~ 1.00 g`, LIGHT mV, and PPG IR; keys `v`/`b`/`s`/`h` work; pressing the `D9` button vibrates 200 ms. Press `Ctrl+C` to close the monitor.

3. **Build and flash `armband_kit`:**
   ```powershell
   & $pio run -e armband_kit -t upload --upload-port COM8
   ```

4. **Start the hub on `COMx`** (Terminal 1, from `armband-system\hub`; install `pip install pyserial` once):
   ```powershell
   python hub.py --serial COM8 --open
   ```
   Opens `http://localhost:8080/` and writes `armband-system\hub\data\safedor.db`. Add `--bind 0.0.0.0` if other devices on the LAN need access. (For Wi-Fi/MQTT mode instead of USB, see `HANDOVER.md` section 4 and `armband-system\hub\run-wifi.ps1`.)

5. **Start `snapshot.py` and Grafana** (Terminal 2, from `grafana`):
   ```powershell
   docker compose up -d
   python snapshot.py
   ```
   Open `http://<PC-IP>:3000/d/safeflow` (or `http://localhost:3000/d/safeflow`). Stop `snapshot.py` and `hub.py` with `Ctrl+C`.

---

## 7. Status Today (18 Dec 2026) and Known Gaps

### Verified on Hardware (`arm-fab0`, 18 Dec 2026)
- **Heart rate (MH-ET LIVE MAX30102, `0x57`)**: `91.8 bpm` trusted reading observed in `bringup_kit`.
- **Skin temp (100k NTC on `D8`)**: `~24.5 °C` in room air (`armband-system/docs/hw-setup.html`).
- **Actuators & sensors**: external button on `D9` (`GPIO8`), coin vibration motor on `D7` (`GPIO44`), DHT20 (`0x38`), LIS3DHTR (`0x19`), and Grove light sensor (`A0/D0`) all working.

### Known Gaps & Open Items
- **Low `hr_q` when worn**: upper-arm PPG signal quality (`hr_q`) is low during normal wear; motion, skin contact/shading, and `PPG_LED_AMPLITUDE` tuning are still needed so `hr_ok` (`hr_q >= 0.6`) stays reliable on the arm.
- **Unidentified I2C device at `0x6B`**: appears on the bus; not yet identified (`HANDOVER.md`).
- **Docs lag**: `armband-system/docs/WIRING.md` has not yet been updated for the external `D9` button (`-DPIN_BUTTON=8`); it still lists the expansion-board button `D1 = GPIO2` (whereas `platformio.ini` `[kit_pins]` and `hw-setup.html` reflect `D9`).
- **Native unit tests need `gcc`**: running `pio test -e native` requires a local `gcc`/`g++` toolchain (MinGW GCC) on the PC.
- **Modeling & scope limits** (`HANDOVER.md`, `README.md`): no MAX30205 or DS18B20 globe on the kit band; core temp and WBGT are model estimates (tuned on JOS-3 only); no UWB hardware (`dashboard/index.html` floor crowding is mock); `FallFlow` still has known false-alarm/edge cases documented in `HANDOVER.md` section 6.
