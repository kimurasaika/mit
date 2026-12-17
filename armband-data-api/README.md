# SafeFlow armband data API (contract v1)

What an armband board sends to the hub, and the commands it must accept. Build your board against this page,
check it with `tools/validate.py`, then connect it to the hub. The robot board is out of scope.

This package describes firmware 0.1.0 as copied into [`reference/`](reference/SNAPSHOT.md) on 2026-12-16 22:24 (with
`task`, `check`, `acc`, demo mode, the fall flow, status `io`, the light sensor and the alarm OK). Follow this package where the examples in
[DATA-CONTRACT.md](reference/docs/DATA-CONTRACT.md) differ (section 10). Every field, with units and null rules:
[docs/MESSAGES.md](docs/MESSAGES.md).

> **`core`, `core_var`, `psi` and `wbgt` are estimates, not measurements. SafeFlow is not a medical device and is
> not safety-certified.** In demo mode some values are **virtual** (section 5): never treat them as health data.
> `task` is experimental and for display only. Privacy: no location, no productivity score; the raw PPG and raw IMU
> sample streams never leave the board in normal mode. From the PPG only `hr`; from the IMU only `act`, `act_lvl`,
> the 2 s mean `acc` and the `task` label (computed on the board); `check` holds flag names only, no values.

### What changed in the 22:24 snapshot (light sensor, alarm OK, Wi-Fi run)

- Telemetry: `light` (relative mV, not lux), `sun` (bright now), `sun_min` (hot-sun minutes since the last break),
  `sun_lim` (the `sun_min` at which to go to the shade), `sensors.light`; status `sensors.light`. All **optional**
  in the schema (older builds lack them; arm-fab0 sends no `sun_lim`); the reference firmware always sends them,
  `null` without a sensor (json_io.cpp:191-206, 221, 302). Rules: `light` null => `sun` null, `removed` => `light`,
  `sun` null (MUST); the rest SHOULD (section 6; MESSAGES.md section 1.3).
- Risk reason `sun` (environment, caution then warning, never danger; the hub never sends the robot for it), last in
  the `why` order `psi, core, hr, wbgt, hi, skin, sun` (core_types.cpp:58-59; risk.cpp:143; hub.py:55).
- Events `sun_break` (`sun <min> min hi <x.x|null> <level>`), `sun_reset` (`shade 15 min after sun <min> min`) and
  `alarm_ack` (the wearer clicked OK on a sounding `vibrate` alarm; `detail` = the pattern) (armband_app.cpp:781-816).
  Boot detail may end in ` light`. No new hub -> board command.
- Wi-Fi: the board finds the hub PC by a UDP beacon, holds events while MQTT is down and may send one twice
  (section 3). New stream checks and notes in `validate.py` (section 9).
- Examples: native simulator runs with a light sensor, a port run with a scripted button (alarm OK) and a 2-message
  read-only capture of arm-fab0 on venue Wi-Fi ([examples/README.md](examples/README.md)). No example moved to a
  `before-*` folder: the new keys are optional, so older captures keep their result.
- Contract gaps: rows 40-52 and owner questions in [docs/CONTRACT-GAPS.md](docs/CONTRACT-GAPS.md).

## 1. Two ways to build a board

**A. Run our logic (recommended).** Copy [`lib/core/`](reference/firmware/lib/core), [`lib/hal/hal.h`](reference/firmware/lib/hal/hal.h)
and [`include/config.h`](reference/firmware/include/config.h) from `reference/firmware/` and add ArduinoJson 7.4.3.

1. Implement the `hal.h` interfaces your board has. `IClock` and `IOutput` are required. `IPpgSensor`,
   `ITempSensor`, `IImu`, `IAmbientSensor`, `IGlobeSensor`, `IVibrator`, `IPower`, `IBuzzer`, `IButton`,
   `IDisplay` and `ILightSensor` are optional: pass `nullptr` (hal.h:82-90, 162-179).
2. Call `ArmbandApp::begin()` once, `loop()` 25 times a second or more, and `onCommand(line)` for every command.
3. `IOutput::publish()` sends the JSON plus `\n` on Serial and/or MQTT. `log()` prints `# text` on Serial only.

The JSON, `risk`, `why`, the fall flow, demo mode and the timing are then right by construction.
[`port-example/host_port.cpp`](port-example/host_port.cpp) is a 100-line port for a PC with no sensors (build line
inside). On a XIAO ESP32-C3, flash `armband-system/firmware` as it is (`pio run -e armband -t upload`). On the team's
standard S3 armband (motor on D0, section 2), set the flags first, in PowerShell:
`$env:PLATFORMIO_BUILD_FLAGS='-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1 -DPIN_BAT_ADC=3'; pio run -e armband_s3 -t upload`.
With the Grove light sensor too, the kit build is `-DPIN_VIBRATOR=44 -DPIN_FAN_PWM=44 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1`:
light on A0/D0 (GPIO1), motor on the UART Grove port D7 (GPIO44) (WIRING.md:45-62; platformio.ini:139-141).
With those flags `armband_s3` also turns on the expansion board's buzzer (A3) and button (D1) and turns off the
DS18B20 globe pin (config.h:821-840, platformio.ini:142-153). Without them the S3 drives the motor on D1 (GPIO2).

**B. Your own code.** You must then reproduce [ALGORITHMS.md](reference/docs/ALGORITHMS.md) sections 2-9: HR and
its quality, activity level, the core estimate, PSI, heat index, WBGT, the risk table (section 8: a level rises
after its condition holds 30 s and falls after 120 s; when the band becomes `removed` it falls at once to the
environment-only level) and the wear state (section 9). Plus the fall flow and demo mode (section 5 here) and
the `task` / `check` fields (MESSAGES.md). The hub decides from your fields: `risk`, `why`, `wbgt_src` and
`state` send the robot; `fall_st` and the `help` event raise its `fall_help` alert; `amb`, `rh`, `globe`, `wbgt`,
`hi` become the site environment for other bands; `wbgt_lim`, `act_lvl` and `cooling` drive advice and jobs; `role`,
`ts`, `tsync` and `seq` drive time and liveness. A wrong `risk` or `why` sends the robot to the wrong worker, or never.

## 2. Minimum board

| Part (I2C address) | Needed? | What is lost without it |
|---|---|---|
| Clock + Serial or MQTT output | required | everything |
| PPG MAX30102 (0x57) | strongly recommended | `hr`; `psi` is always null; no `hr`/`psi` reasons; `core` only from a work level; never `removed` |
| Skin MAX30205 (0x48) | recommended | `skin` and the `skin` reason; never `removed` |
| IMU MPU6050 (0x68/0x69) or LIS3DH (0x19/0x18) | recommended | `act`, `act_lvl` (so `wbgt_lim` 32), `task`, `acc`, automatic `fall` candidates, rest events, `resting`; never `removed` |
| Air SHT31 (0x44/0x45) or DHT20 (0x38) | optional | `amb`, `rh`, `hi` come from the hub's site env, else null |
| Globe DS18B20 in a 40 mm black ball | optional | `globe`, `wbgt` come from site env (`wbgt_src` `site`): the hub then never sends the robot for a WBGT-only warning |
| Vibration motor (through a transistor) | recommended | alert vibration; `vibrate` events too unless a buzzer is fitted |
| Passive buzzer (`PIN_BUZZER`) | optional | fall-flow beeps; risk alerts on the buzzer (`BUZZER_RISK_ALERTS` 1) |
| Button (`PIN_BUTTON`, active low) | recommended with the fall flow | cancelling a fall check / countdown and clearing `help` on the band (then only by moving during the check, or the hub's `fall` `cancel`) |
| OLED SSD1306 (0x3C) | optional | the band's own screen (no JSON field depends on it) |
| Grove Light Sensor v1.2 (analog, ADC1 pin `PIN_LIGHT_ADC`) | optional | `light`, `sun`, `sun_min`, `sun_lim` (null), `sun_break` / `sun_reset` events and the reason `sun`: the band cannot tell sun from shade (it has no globe on the kit) |
| Battery divider, Wi-Fi | optional | `bat_v`; `rssi`, `ip`, MQTT, NTP time |

`core` needs trusted HR, or a work level (IMU or the hub's `profile.work`) for 10 minutes. `removed` needs PPG,
IMU and skin together. Status `io` reports the motor, buzzer, button and OLED (section 5). The smallest board's
output: [capture-port-no-sensors-no-ntp.jsonl](examples/from-board/capture-port-no-sensors-no-ntp.jsonl).

XIAO pins (reference firmware, [WIRING.md](reference/docs/WIRING.md), config.h:802-863): I2C SDA/SCL = C3 GPIO6/7,
S3 GPIO5/6; DS18B20 = C3 GPIO5, S3 GPIO4; motor = C3 GPIO4, S3 GPIO2; battery ADC = C3 GPIO3, S3 GPIO1. Buzzer and
button are off (-1) by default (config.h:940-945); the S3 kit build above uses buzzer A3 (GPIO4) and button D1
(GPIO2) (config.h:826-833). A build with `-DPIN_LIGHT_ADC` equal to the motor pin runs without the motor
(`io.vib` false; `vibrate` events only if a buzzer is fitted); that build puts a light sensor on D0
(src/armband_main.cpp:70-73, 118). The real board arm-fab0 ran that build earlier on 2026-12-16 (`-DPIN_VIBRATOR=1
-DPIN_LIGHT_ADC=1`, owner-confirmed), so its `io.vib` was false by design. The current kit wiring puts the light
sensor on A0 (GPIO1) and the motor on D7 (GPIO44), so a band can have both (WIRING.md:45-62). Which build arm-fab0
runs now is not verified (no live status was captured, CONTRACT-GAPS row 39).

## 3. Transport

**USB Serial.** 115200 baud, 8N1. One compact JSON object per line, ended by `\n` (the hub also accepts `\r\n`),
at most 1022 bytes. Lines starting with `#` are human logs, Serial only. Commands arrive the same way: one JSON
line of at most 511 bytes, ended by `\n` or `\r`. The hub and `validate.py` hold DTR and RTS low so an ESP32 is not
reset. So the board must send while DTR is low and must not wait forever for `Serial` (the reference waits 1.5 s
at most). Native-USB boards (TinyUSB, SAMD) may drop output while DTR is low [not verified]: use MQTT, or check
with `validate.py --dtr`.

**MQTT over Wi-Fi.** The same JSON, no newline, no `#` logs. Client id = device id, clean session, keepalive 15 s.
The topic root `safedor/v1` comes from the firmware (`TOPIC_ROOT`, the project's earlier name); keep it as is.

| Topic | Direction | QoS | Retained |
|---|---|---|---|
| `safedor/v1/<dev>/telemetry`, `.../event` | board -> hub | 0 (PubSubClient) | no |
| `safedor/v1/<dev>/status` | board -> hub | 0 (PubSubClient) | yes |
| `safedor/v1/<dev>/status` Last Will `{"v":1,"type":"status","dev":"<dev>","online":false}` | broker -> hub | 1 | yes |
| `safedor/v1/<dev>/cmd` | hub -> board | 1 | no |
| `safedor/v1/site/env` | hub -> all boards | 1 | yes |

While MQTT is down (also at boot, before the first connect) telemetry and status are dropped; **events are held**
(up to 8, none older than 10 min) and published in order after the reconnect with their own `seq` and `ts`. The
board subscribes to its `cmd` topic, `site/env` and its own `.../event` topic: an event counts as delivered when the
broker echoes it back; one not echoed when the link dies is sent again, so **the same event can arrive twice** (same
`dev`, `seq`, `ev`, `ts`). Read MQTT data like the hub: drop a repeated event, and do not move your `seq` back for a
late one (hub.py:966-997; src/drivers/net_link.h:16-28, net_link.cpp:550-556; lib/netcfg/netcfg.h:14-17, 35-40;
WIFI-RUN.md:95-102, 119).

**Wi-Fi run (venue / hotspot, 2026-12-16).** `hub/run-wifi.ps1` starts the broker (TCP 1883), the hub (HTTP 8081),
a UDP beacon (47883, `SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1` every 2 s) and optionally the Sandbox (8765)
(WIFI-RUN.md:1-9, 66-79; hub/run-wifi.ps1:1-5, 24-27). With MQTT host `auto` (the default) the band takes the broker address from the beacon,
so a new venue needs only its Wi-Fi name and password, set once over USB with `hub/tools/band_netcfg.py`. The
network settings commands (`net_show`, `wifi_add`, `wifi_del`, `wifi_clear`, `mqtt_set`, `net_reset`) are accepted
on USB Serial only, never over MQTT, and reply with `# netcfg ...` logs; they are not hub commands and not part of
the contract (src/drivers/net_config.h:5-16; src/armband_main.cpp:78-83). The broker is anonymous and has no TLS:
use your own hotspot (WIFI-RUN.md:121-123). A hotspot without internet gives `tsync:false`; the hub then stamps
held events with their arrival time (WIFI-RUN.md:97).

## 4. Network setup

1. 2.4 GHz Wi-Fi only (XIAO). Use a phone hotspot: venue Wi-Fi with client isolation or a captive portal blocks it.
2. `MQTT_HOST` = the hub PC's IP on that hotspot (`ipconfig`). Reference firmware: copy `include/secrets.example.h`
   to `include/secrets.h` and fill in Wi-Fi name, password and `MQTT_HOST`; or leave `MQTT_HOST` empty and use the
   beacon (`auto`) and `band_netcfg.py` (section 3; WIFI-RUN.md:25-64).
3. Broker on the hub PC: Mosquitto 2.x with a config file that has `listener 1883 0.0.0.0` and
   `allow_anonymous true`, or `python tools\local_broker.py` (amqtt) run in `armband-system/hub/`. Allow inbound TCP 1883 in the firewall.
4. Hub: `python hub.py --mqtt 127.0.0.1:1883` (USB instead: `python hub.py --serial COM5`).
5. Reconnect: Wi-Fi retries after 15 s, doubling to 120 s; MQTT after 1 s, doubling to 60 s. Every (re)connect
   sends a fresh status.
6. Time: NTP from `pool.ntp.org` and `time.google.com` (UTC) once Wi-Fi is up. A hotspot without internet means
   `tsync:false` for ever; that is fine, the hub then uses its receive time.
7. Every board needs its own id: two boards with one client id keep kicking each other off the broker [MQTT
   broker behaviour, not tested here].

More: [HUB.md section 10](reference/docs/HUB.md).

## 5. Messages

| `type` | When | Example |
|---|---|---|
| `telemetry` | every 2 s, first one 2 s after boot | [telemetry-warning.json](examples/from-board/telemetry-warning.json) |
| `event` | once per change: `boot`, `risk_change`, `removed`, `worn`, `rest_start`, `rest_end`, `vibrate`, `alarm_ack`; light sensor `sun_break`, `sun_reset`; fall flow `fall`, `fall_cancel`, `help`, `help_clear`; demo mode `demo`, `scn` | [event-risk_change.json](examples/from-board/event-risk_change.json) |
| `status` | at boot, every 30 s, on `ping`, on every MQTT (re)connect; with `io` | [status.json](examples/from-board/status.json) |

Boot order on USB Serial: event `boot` (seq 1), `status` (seq 2), then telemetry (seq 3). On a Wi-Fi build the
status sent on each MQTT connect can come before the first telemetry. Over MQTT the boot status is lost when MQTT
is not up yet (the usual case), but the boot event is held and published first after the connect, with its own
`seq` 1 and `ts`; then come the status sent on connect and telemetry, after a `seq` gap (src/drivers/net_link.h:19-25;
net_link.cpp:550-556). Sample:
[capture-sim-boot.jsonl](examples/from-board/capture-sim-boot.jsonl).

```json
{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":1613,"ts":1797385814000,"tsync":true,"hr":114.3,"hr_q":0.95,"hr_ok":true,"skin":35.95,"core":37.98,"core_var":0.0582,"psi":3.9,"act":0.075,"act_lvl":"moderate","task":"walking","check":[],"acc":[1,0.004,0],"amb":31.49,"rh":63.7,"hi":37,"globe":37.68,"wbgt":31,"wbgt_src":"local","wbgt_lim":32,"risk":"warning","why":["core"],"state":"working","cooling":false,"bat_v":4.09,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}
```

```json
{"v":1,"type":"status","dev":"arm-02","role":"armband","seq":1012,"ts":1797384690000,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":1890,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"bat_v":4.11,"rssi":null,"ip":null,"sim":true,"io":{"vib":true,"buzzer":true,"button":true,"oled":false}}
```

Status `io` (always sent by a running armband, armband_app.cpp:1297-1301, json_io.cpp:307-313): `vib` = a motor
driver was passed (false only with `PIN_LIGHT_ADC` on the motor pin, src/armband_main.cpp:73, 118), `buzzer` =
`PIN_BUZZER` >= 0, `button` = `PIN_BUTTON` >= 0 (src/armband_main.cpp:62-67, 121-126), `oled` = an SSD1306 answered
on 0x3C at boot (src/armband_main.cpp:98, 127). They say what the build has, not that the part works.

**JSON format.** One compact object per line. Keys in any order. Numbers: round to the decimals in MESSAGES.md
(more decimals print a `note:` line and fail `validate.py --strict`); whole numbers may come without `.0`, so read
every number field as a float. `v`, `seq`, `ts`, `uptime_s`, `rssi`, `demo.left_s` and `fall_left_s` must be
integer tokens (`2000`, not `2000.0` or `2e3`). No `NaN` or `Infinity`. No value nested deeper than 8 levels (the
hub drops the line).

### Demo mode: virtual values

> **Demo values are virtual. They are never health data.** While `demo` is not null, the fields listed in
> `demo.sim` come from the band's built-in virtual worker, not from a sensor: `core` always, `hr` only on a band
> without PPG, `skin` only on a band without skin sensor (armband_app.cpp:878-884, 1218-1222, 318-321, 604).
> `core_var` is then a fixed 0.01 (virtual_worker.h:69), and `psi`, `risk`, `why`, `risk_change` and the alerts are
> built on those values. Store, show or export demo telemetry only marked as demo (the hub keeps the
> `demo_sim` column, HUB.md:319), and never mix it into real-worker data.

- Purpose: show the band -> hub -> robot chain on stage with a band that lacks PPG or skin sensor
  (DATA-CONTRACT.md:171-180). `sensors.*` keep meaning "hardware present".
- On: `demo` `on`, or any `scn` while off. Off: `demo` `on:false` (`off hub`), or the timer (`off timeout`;
  `demo.left_s` counts down in whole seconds, rounded up, armband_app.cpp:886-890, 245).
- Off resets the risk engine and alerts to the real data: a `risk_change` to `ok` with `detail` `demo off` if the
  level was above `ok` (armband_app.cpp:929-953). A `profile` `work` override stays until `work` `auto`
  (HUB.md:408-411).
- Scenarios (virtual_worker.h:7-14): `fever` +1.0 °C core; `dehydrated` +0.3 °C core and HR +20 bpm; `heatstroke`
  core toward 40.5 °C within about a minute. Several may be active.
- `task` and `check` never use virtual values (armband_app.cpp:1273-1276).
- `validate.py` prints `note: N telemetry messages in demo mode` for a capture with demo telemetry.

### Fall flow

```
none -> check (fall candidate) -> countdown -> help
```

| Stage | Demo on | Demo off | Ends early by |
|---|---|---|---|
| `check` (no alarm yet) | 5 s | 15 s | moving: 1-s SD of \|a\| > 0.30 g for 2 s -> `fall_cancel` `moved`; button press -> `fall_cancel` `button`; hub `fall` `cancel` -> `fall_cancel` `hub` |
| `countdown` (beep 2200 Hz 200 ms every 1 s + motor) | 10 s | 30 s | button press -> `fall_cancel` `button`; hub -> `fall_cancel` `hub` |
| `help` (beep 3000 Hz 600 ms every 3 s + motor) | until cleared | until cleared | button held 3 s -> `help_clear` `button`; hub -> `help_clear` `hub` |

Sources: fall_flow.h:9-22 (states), 78-101 (timers, movement, long press); fall_flow.cpp:6-11 (beeps), 88-92 and
214-215 (the stage length follows demo mode at every loop, armband_app.cpp:240-245), 231-236 (`fall_left_s`, whole
seconds rounded up). Candidates: the fall tree on the 25 Hz IMU window (`tree`), the free-fall + impact + stillness rule (`rule`),
both (`tree+rule`), or the `fall` `test` command (`demo`). IMU candidates are ignored 30 s after boot, 20 s after
`worn` and while `removed` (config.h:247-251, armband_app.cpp:818-826); `fall` `test` is not (fall_flow.h:45-46).
A new candidate while a flow runs is ignored. Event `fall` when `check` starts, `help` when the countdown runs out
(same source as `fall`). Without a button, only moving (during `check`) or the hub ends a flow, and only the hub
clears `help`. The hub raises its alert `fall_help`
on `help` or telemetry `fall_st` `help`, and clears it on `help_clear`, `fall_cancel` or another `fall_st`
(hub.py:1103-1123). Timers measured on the real board with demo off: `help` 45.0 s after `fall` (15 s + 30 s).
The demo-on 5 s + 10 s were seen in the simulator only.

## 6. MUST and SHOULD

**MUST** (`validate.py` prints FAIL; the hub or contract v1 needs it):
- Telemetry or an event at least every 5 s (2 s recommended). A capture over MQTT that spans an outage fails here:
  the board drops telemetry while MQTT is down (section 3), so read such a failure as a transport fault. After 10 s without one the hub shows the board
  offline and does not dispatch for it. Status messages do not count.
- Every telemetry key in the schema's `required` list every time, including `task`, `check`, `demo`, `fall_st` and
  `fall_left_s`; `acc`, `light`, `sun`, `sun_min`, `sun_lim` and `sensors.light` are optional (the firmware always
  sends them, json_io.cpp:178-183, 191-206, 221). A capture from a build
  without the new keys FAILS. A missing or untrusted value = `null`, never a fake number (0, -1, 999).
- Never null: `hr_q` (0 when `hr` is null), `hr_ok` (false), `wbgt_src` (`none`), `wbgt_lim` (32 when the level is
  unknown), `risk`, `why` (`[]`), `state`, `cooling`, `sensors`, `check` (`[]`), `fall_st` (`none`).
- `v` = 1, `type`, `dev` (`arm-` + letters, digits, `-`, `_`, at most 23 chars, unique), `role` `"armband"` in
  telemetry and status, integer `seq` (+1 per message of any type, from 1 at boot), integer `ts` with `tsync`.
- `tsync:true` only with real epoch ms. Before NTP: `tsync:false` and `ts` = uptime ms.
- Types, enums and ranges as in the schemas. `core` null => `core_var`, `psi` null. `removed` => `core`,
  `core_var`, `psi`, `light`, `sun` null. `light` null => `sun` null. `light` a number >= 0, `sun` bool,
  `sun_min` an integer >= 0, `sun_lim` an integer >= 1, each or null. `risk` `ok` => `why` `[]`. `wbgt` null <=> `wbgt_src` `none`. `hr_ok` true => `hr` set.
- `task`: `still`, `walking`, `fast` or null. `check`: unique names from `hr_range, hr_spike, hr_stuck, skin_range,
  skin_spike, skin_stuck, air_range, air_spike, imu_stuck` (safeflow_monitor.cpp:34-38, sensor_check.h:23-33).
- `fall_st` `check`/`countdown` => `fall_left_s` an integer >= 0; `none`/`help` => `fall_left_s` null
  (fall_flow.cpp:231-236).
- `demo`: null, or `{"left_s": int >= 0, "sim": [...], "scn": [...]}`. `sim` is an ordered subset of `hr, skin,
  core` and always holds `core`; it lists `hr` only if `sensors.ppg` is false and `skin` only if `sensors.skin` is
  false (a real sensor is never replaced, armband_app.cpp:878-884). `scn`: up to 3 unique names from `fever,
  dehydrated, heatstroke` (core_types.h:16).
- Status from a running board (`online:true`): every status field, `io` with 4 bools included.
- Event details: `risk_change` has `risk` and `prev`; `vibrate` = the pattern played (`caution`, `warning`,
  `danger`, `test`); `fall` and `help` = `tree`, `rule`, `tree+rule` or `demo`; `fall_cancel` = `moved`, `button` or
  `hub`; `help_clear` = `button` or `hub`; `demo` = `on <60-7200> s`, `off hub` or `off timeout`; `scn` = `fever`,
  `dehydrated`, `heatstroke` or `clear`; `sun_break` and `sun_reset` have a `detail`; `alarm_ack` = `caution`,
  `warning`, `danger` or `test`.
- Accept the commands in section 7.

**SHOULD** (WARN or `note:`; FAIL only with `--strict`; the reference firmware does it): no keys the schemas do not
name (`note: unknown key`); no more decimals than MESSAGES.md; `seq`, `ts`, `tsync` in status;
`detail` texts as the firmware writes them (`fw 0.1.0 sensors ppg skin ...`, `psi 5.6 core 38.45 why core`, or
`demo off` with `risk` `ok`); `hr` null => `hr_q` 0; `hr_ok` => `hr_q` >= 0.6; `removed` => `hr`, `skin`, `act`,
`act_lvl`, `task` null; `sensors.imu` false => `act`, `task` null; `sensors.ppg`/`skin` false => `hr`/`skin` null
unless `demo.sim` lists it, and in demo mode `demo.sim` lists it; demo on and worn => `core`, `core_var` set;
`check` flags only for fitted sensors (no `hr_*` without PPG, `skin_*` without skin sensor, `air_*` without air
sensor, `imu_stuck` without IMU); `fall_left_s` <= 15 in `check` and <= 30 in `countdown`, and <= 5 / <= 10 while
`demo` is on (fall_flow.h:78-89); `why` in the order `psi, core, hr, wbgt, hi, skin, sun` and `check` in the order
above; no `seq` gaps. Light sensor (MESSAGES.md section 1.3): `sensors.light` false => the four light keys null;
`sensors.light` true => `sun_min`, `sun_lim` integers; `light` a number => `sun` a bool; `sun_min` null => `light`,
`sun` null; `sun` true => `light` >= 1700, false => <= 1900; `sun_lim` in 20, 30, 45, 60; `why` lists `sun` =>
`sensors.light` true; boot detail may end in ` light`; `sun_break` detail `sun <m> min hi <x.x|null>
<rest|light|moderate|heavy|unknown>`; `sun_reset` detail `shade <n> min after sun <m> min`. Stream checks (WARN, only
between messages with no `seq` gap): one `sun_break` per sun streak; `sun_min` only grows or goes to 0 with a `sun_reset`; the minutes in `sun_break` /
`sun_reset` match the telemetry next to them (after `sun_break`: the same or + 1); an `alarm_ack` names the last `vibrate` pattern, within its click
window (pattern + 3 s), once per `vibrate`. The 1700 / 1900 mV and minute limits are [est] / site-tuned build flags,
so they are SHOULD only.

## 7. Commands the board must accept

| Command | Board does | Board answers |
|---|---|---|
| `{"v":1,"type":"cmd","cmd":"ping"}` | | one `status` |
| `{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}` (`caution`, `warning`, `danger`, `test`) | plays the pattern on the motor, and on the buzzer when `BUZZER_RISK_ALERTS` is 1 | event `vibrate` if the build has a motor or a buzzer (armband_app.cpp:798-805); it does not prove a part ran |
| `{"v":1,"type":"cmd","cmd":"profile","hr_rest":70,"age":40,"work":"moderate"}` (all optional) | sets the baseline; `work` overrides the IMU | `# profile ...` |
| `{"v":1,"type":"cmd","cmd":"cooling","on":true}` | sets `cooling` in telemetry | `# cooling on` |
| `{"v":1,"type":"env","amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}` (or `cmd` `env`) | uses site values for 120 s, only for sensors it lacks | nothing |
| `{"v":1,"type":"cmd","cmd":"demo","on":true,"ttl_s":120}` (`ttl_s` optional, whole number 60-7200, default 900) | demo mode on for `ttl_s` s; again while on = new time, scenarios kept; `on:false` = off and scenarios cleared | event `demo` `on 120 s` / `off hub`; `off timeout` when the time runs out; `# demo already off` if it was off |
| `{"v":1,"type":"cmd","cmd":"scn","name":"fever"}` (`fever`, `dehydrated`, `heatstroke`, `clear`) | adds a scenario (at most 3; `clear` removes all); turns demo on for 900 s first if it is off | event `scn` with the name (also when it was already active) |
| `{"v":1,"type":"cmd","cmd":"fall","action":"test"}` (`test`, `cancel`) | `test` starts the fall flow (source `demo`); `cancel` ends a check / countdown or clears `help` | event `fall` `demo`, or `fall_cancel` / `help_clear` `hub`; else a `#` log |

Sources: json_io.cpp:318-436 (parser), armband_app.cpp:1096-1176 (handler), 913-962 (demo, scn). A refused
command gives a `#` log only, so over MQTT a refusal is invisible. Rules and every refusal text:
[MESSAGES.md section 4](docs/MESSAGES.md#4-commands). Never send the robot command `cool` to a band.

**Send a command by hand.** With the validator, which also prints the board's `#` replies:
`python tools/validate.py --serial COM5 --seconds 60 --send ping --send vibrate-test --send ping-without-v --send cooling-on`.
Shortcuts: `ping`, `vibrate-test`, `cooling-on`, `cooling-off`, `ping-without-v`, `demo-on` (`ttl_s` 120),
`demo-off`, `scn-fever`, `scn-clear`, `fall-test`, `fall-cancel`. `--send` also takes JSON or a file such as
`examples/to-board/cmd-profile.json`. With a terminal: `python -m serial.tools.miniterm COM5 115200 --eol LF`, then
paste the JSON line. Through the hub (`hub.py --serial COM5` or `--mqtt ...`): `curl.exe -s -X POST -H
"Content-Type: application/json" -d "{\"dev\":\"arm-02\",\"cmd\":\"ping\"}" http://localhost:8080/api/cmd` (the hub
adds `v` and `type` and refuses bad `demo`, `scn`, `fall` fields with HTTP 400, hub.py:255-296).

## 8. New-board checklist

- [ ] Unique device id, e.g. `-DDEVICE_ID=\"arm-07\"` in the PlatformIO env.
- [ ] Boot sends event `boot`, then `status`, then telemetry every 2 s.
- [ ] `sensors` in status and telemetry match what is really fitted; `io` matches the motor, buzzer, button, OLED.
- [ ] `--send ping` gives one `status`; `--send vibrate-test` buzzes and gives a `vibrate` event.
- [ ] `--send ping-without-v` gives `# bad cmd ping: v must be 1`.
- [ ] `--send cooling-on`: the next telemetry has `"cooling":true`.
- [ ] `--send fall-test`: event `fall` `demo`, telemetry `fall_st` `check` then `countdown` then `help`;
      `--send fall-cancel` gives `help_clear` `hub`, and `fall_st` goes back to `none`.
- [ ] `--send demo-on --send scn-fever`: events `demo` `on 120 s` and `scn` `fever`, telemetry `demo` not null
      with `sim` containing `core`; `--send demo-off`: event `demo` `off hub`, `demo` null.
- [ ] Band off the arm (needs PPG, IMU and skin sensor): PPG off skin 10 s, band still 10 s, and the skin falls
      0.5 °C/min or more, or reads close to air that is at least 2 °C cooler than the worn skin. Then `state`
      `removed` and a `removed` event; on skin 5 s again: `worn`. In hot air the skin may not cool, so the band
      can stay `worn` (fail safe).
- [ ] Light sensor fitted: `sensors.light` true; `light` rises under a lamp or in the sun and `sun` follows (set
      `SUN_MV_ON` / `SUN_MV_OFF` on site, ALGORITHMS.md section 16). Without one: the four light keys `null`.
- [ ] Button and motor or buzzer: `--send vibrate-test`, click the button within 3 s: event `alarm_ack` `test`.
- [ ] MQTT: status is retained; unplug the board and the broker publishes the retained Last Will `online:false`
      after about 1.5 x keepalive = 23 s [MQTT broker behaviour, not tested here].
- [ ] `python tools/validate.py --strict --serial COM5 --seconds 120` prints `PASS`.

## 9. Validate

Python 3.9+, standard library only; `--serial` needs pyserial (`python -m pip install pyserial`).

```powershell
python tools/validate.py capture.jsonl examples/from-board/telemetry-warning.json   # files
python tools/validate.py --serial COM5 --seconds 120                              # a board on USB; close hub.py first
python tools/validate.py --schema cmd "examples/to-board/*.json"                  # hub -> board commands
```

Patterns are expanded by the tool, so they work in PowerShell and cmd.exe. A capture saved with Windows PowerShell
5.1 `>` is UTF-16; the tool reads it and says so. Output: a `FAIL file:line type seq=N: reason` line per bad
message, `WARN` lines (SHOULD rules, seq gaps, `ts` going back, port lost and back), then a summary (messages per
type, events per `ev`, telemetry per `fall_st`, the demo note, notes for repeated and late events and for telemetry
with `sun_min` but no `sun_lim`) and `PASS`/`FAIL`. These notes never fail, also not with `--strict`; the
`note: unknown key` and too-many-decimals notes fail only with `--strict` (section 6). It also fails with no message at
all, on `--serial` or stdin without at least one telemetry and one status (`--require` changes that), and when a
`--serial` board is silent for more than 10 s. Exit code 0 = pass, 1 = fail, 2 = usage or I/O error (missing file or
port, busy port, no pyserial). `--help` lists every option (`--send`, `--dtr`, `--strict`, `--json`, `--quiet`,
`--show-logs`). On `--serial` the first line is skipped if it is not JSON (the tail of a line cut by opening the
port); every later non-JSON line, such as ESP32 boot ROM text after a reset, is a failure, as in the hub. USB
boards that re-appear after a reset are reopened. MQTT (Mosquitto tools, not run here):
`mosquitto_sub -h <hub-ip> -t safedor/v1/arm-02/telemetry -t safedor/v1/arm-02/event -t safedor/v1/arm-02/status | python tools/validate.py -`
(not `.../arm-02/#`: that also gets the hub's commands).

Schemas ([`schema/`](schema/), JSON Schema 2020-12, any validator): `allOf` = MUST rules; the extra keyword
`x-should` holds the SHOULD rules, which generic validators ignore. One difference: this tool treats `1.0` as not
an integer (the firmware refuses `"v":1.0`). The depth rule is checked by the tool only. Tests:
`python tools/test_validate.py`.

## 10. Known differences (contract vs firmware)

Follow the firmware column. Full table for the contract owner: [docs/CONTRACT-GAPS.md](docs/CONTRACT-GAPS.md).

- Status also carries `seq`, `ts`, `tsync` (the contract example has none).
- `risk_change` detail adds ` why <list>` and prints `null` for missing numbers; `demo off` when demo mode ends.
- Numbers print without `.0` (`"wbgt_lim":32`); `wbgt_lim` is never null (32 when the level is unknown).
- `psi` is also null while removed and with no trusted HR in the last 60 s.
- `amb`/`rh` come from site env only when no air sensor answered at boot; a fitted sensor that goes stale sends null.
- `wbgt_src` is `local` only when every input is the band's own.
- `why` can hold latched or lower-level reasons for up to 120 s while a level waits to fall.
- `profile`/`env` with wrong types or ranges are ignored silently; refused are `v`, `cmd`, `vibrate.pattern`,
  `cooling.on`, `demo.on`, `demo.ttl_s` (also with `on:false`), `scn.name` and `fall.action`.
- Unknown command: `# unknown cmd <name>` (name cut to 15 chars).
- A repeated `scn` sends its event again (the contract calls it a no-op); `fall` `test` also runs while `removed`.
- `task` is also null while the IMU is stale, and for 4 s after `worn` or after a stale IMU comes back.
- Status `io.vib` is false only with `PIN_LIGHT_ADC` on the motor pin (the contract says "motor pin set").
- `sun_break` can name the work level `unknown` (no level yet); the `sun_reset` shade minutes come from a build flag.
- Over MQTT an event can be held (late) or sent twice; telemetry and status are dropped while MQTT is down. The
  contract's transport section does not say so (CONTRACT-GAPS rows 13, 26, 51).
- After an alarm OK a muted hub `vibrate` sends no event (a `#` log only), so the hub cannot tell it from a lost
  command (row 48).

A breaking change needs `"v":2` and new schemas. To refresh `reference/`: `python tools/snapshot_reference.py`
(`--check` shows drift), then run the tests and re-validate a fresh simulator capture.

## Files

| Path | What |
|---|---|
| `docs/MESSAGES.md` | every field, event, status field and command rule |
| `docs/CONTRACT-GAPS.md` | contract vs code, for the contract owner |
| `schema/` | JSON Schemas: message (dispatch), telemetry, event, status, cmd |
| `examples/from-board/`, `examples/to-board/` | real messages and commands ([provenance](examples/README.md)) |
| `tools/validate.py`, `tools/test_validate.py` | validator and its tests |
| `port-example/host_port.cpp` | route A in 100 lines |
| `reference/` | pinned copy of the firmware core, hub and docs this package was checked against |
