# SafeFlow armband: example messages (API v1)

What the armband sends out and what it receives, for firmware 0.1.0 of 2026-12-16 (the build with the fall flow,
demo mode, `task`, `check`, `io`, and since 22:24 the light sensor and the alarm OK: section 7). Every JSON line here is real firmware output copied from
[examples/](examples/README.md), except the commands in section 4 (written by hand; section 4 says which were also
sent to the real board) and the MQTT Last Will in section 3 (the text the firmware registers; the broker sends it).
Sections 1-3 and 5 come from the PC simulator unless a line says "real board"; section 6 comes from a real XIAO
ESP32-S3 board; section 7 comes from the simulator with a light sensor, a port with a scripted button, and one real
telemetry line read from the hub. Full spec: [README.md](README.md) and [docs/MESSAGES.md](docs/MESSAGES.md).

**How it travels**

- **USB Serial:** 115200 baud. One JSON object per line, ended by `\n`. Lines that start with `#` are human logs.
- **Wi-Fi MQTT:** the same JSON on topic `safedor/v1/<dev>/<type>`, for example `safedor/v1/arm-02/telemetry`.
  The topic root `safedor/v1` is the firmware's (`TOPIC_ROOT`, from the project's earlier name); use it as is.
  The band finds the broker by the hub's UDP beacon (port 47883); events made while MQTT is down arrive late, and an
  event can arrive twice (same `seq`, `ev`, `ts`): keep it once (README section 3).
- New keys can be added: ignore keys you do not know.

## 1. Telemetry: every 2 seconds

```json
{
  "v": 1, "type": "telemetry", "dev": "arm-02", "role": "armband",
  "seq": 1613, "ts": 1797385814000, "tsync": true,

  "hr": 114.3, "hr_q": 0.95, "hr_ok": true,
  "skin": 35.95,
  "core": 37.98, "core_var": 0.0582,
  "psi": 3.9,
  "act": 0.075, "act_lvl": "moderate", "task": "walking", "check": [], "acc": [1, 0.004, 0],

  "amb": 31.49, "rh": 63.7, "hi": 37,
  "globe": 37.68, "wbgt": 31, "wbgt_src": "local", "wbgt_lim": 32,

  "risk": "warning", "why": ["core"],
  "state": "working", "cooling": false,

  "bat_v": 4.09, "rssi": null,
  "sensors": { "ppg": true, "skin": true, "imu": true, "amb": true, "globe": true },

  "demo": null, "fall_st": "none", "fall_left_s": null
}
```

On the wire it is one compact line:

```json
{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":1613,"ts":1797385814000,"tsync":true,"hr":114.3,"hr_q":0.95,"hr_ok":true,"skin":35.95,"core":37.98,"core_var":0.0582,"psi":3.9,"act":0.075,"act_lvl":"moderate","task":"walking","check":[],"acc":[1,0.004,0],"amb":31.49,"rh":63.7,"hi":37,"globe":37.68,"wbgt":31,"wbgt_src":"local","wbgt_lim":32,"risk":"warning","why":["core"],"state":"working","cooling":false,"bat_v":4.09,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}
```

| Field | Meaning | Unit | From |
|---|---|---|---|
| `v` | API version, always 1 | | |
| `dev` | device id, unique per band | | config |
| `seq` | message counter, +1 per message, 1 at boot | | |
| `ts` | time; `tsync` true = epoch ms, false = ms since boot (no internet time yet) | ms | clock / NTP |
| `hr` | heart rate | bpm | MAX30102 (PPG) |
| `hr_q`, `hr_ok` | signal quality 0..1; true = HR is trusted | | PPG + IMU |
| `skin` | skin temperature | °C | MAX30205 |
| `core` | core body temperature, **estimated** | °C | computed |
| `core_var` | uncertainty of `core` | °C² | computed |
| `psi` | heat strain index 0..10, **estimated** | | computed from `core` + `hr` |
| `act`, `act_lvl` | movement; `rest` / `light` / `moderate` / `heavy` | g | MPU6050 or LIS3DH |
| `task` | experimental task label: `still`, `walking`, `fast`, or `null` (unknown, band off, no IMU, first 4 s, arm overhead). Display only: never used for `risk` | | IMU (teammate's model) |
| `check` | sensor sanity flags, `[]` = all fine: `hr_range`, `hr_spike`, `hr_stuck`, `skin_range`, `skin_spike`, `skin_stuck`, `air_range`, `air_spike`, `imu_stuck`. Report only: never changes values or `risk` | | computed |
| `acc` | accelerometer `[x, y, z]`, mean of the samples since the last telemetry; `null` when no IMU sample came in | g | MPU6050 or LIS3DH |
| `amb`, `rh` | air temperature, humidity | °C, % | SHT31 or DHT20 |
| `hi` | heat index | °C | computed |
| `globe` | black-globe temperature (sun heat) | °C | DS18B20 in a black ball |
| `wbgt` | heat stress index, **estimated** | °C | computed |
| `wbgt_src` | `local` = own sensors, `site` = from the hub, `none` | | |
| `wbgt_lim` | Thai WBGT limit for this work level (34 / 32 / 30) | °C | |
| `risk` | `ok`, `caution`, `warning`, `danger` | | computed |
| `light` | light level, **relative** mV (brighter = higher; not lux); `null` without a light sensor or while off the arm | mV | Grove light sensor |
| `sun` | true = in the sun now, false = shade; `null` when `light` is `null` | | light sensor |
| `sun_min` | minutes in hot sun since the last 15-minute shade break | min | light sensor + `hi` |
| `sun_lim` | `sun_min` at which to go to the shade (60 / 45 / 30 / 20 by work level and heat); `sun_lim - sun_min` = minutes left | min | |
| `why` | reasons for `risk`: `psi`, `core`, `hr`, `wbgt`, `hi`, `skin`, `sun` (empty when `ok`) | | |
| `state` | `worn`, `working`, `resting`, `removed` | | PPG + IMU + skin |
| `cooling` | true while the robot is cooling this worker | | from the hub |
| `bat_v`, `rssi` | battery voltage, Wi-Fi signal | V, dBm | ADC, Wi-Fi |
| `sensors` | which sensors answered at boot (real hardware; demo mode never changes it); `light` = a light sensor pin is set | | |
| `demo` | `null` = demo mode off; else `{"left_s", "sim", "scn"}`, see below | | from the hub |
| `fall_st` | fall flow: `none`, `check`, `countdown`, `help` (section 2) | | IMU, button, hub |
| `fall_left_s` | seconds left in `check` or `countdown`; `null` in `none` and `help` | s | |

**Rule:** a value that is missing or not trusted is `null`, never a fake number. Never null: `hr_q` (0), `hr_ok`
(false), `check` (`[]`), `wbgt_src` (`none`), `wbgt_lim`, `risk`, `why` (`[]`), `state`, `cooling`, `sensors`,
`fall_st` (`none`). A whole number is sent without a decimal point (`"hr_q":1`, `"wbgt_lim":34`), so read every
number field as a number, int or float. Example, band taken off the arm:

```json
{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":3378,"ts":1797389100000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":[0,0,1],"amb":32.64,"rh":61.4,"hi":39.1,"globe":34.31,"wbgt":29.1,"wbgt_src":"local","wbgt_lim":32,"risk":"warning","why":["wbgt"],"state":"removed","cooling":false,"bat_v":4.03,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}
```

**Demo mode** (`demo` not null): for demos on a band without a heart-rate or skin sensor. The hub switches it on
(section 4); a virtual worker inside the band then fills the fields the band cannot measure, and they go through the
normal risk engine and alerts. `demo.sim` lists the virtual fields (`hr` only without PPG, `skin` only without skin
sensor, `core` always), `demo.scn` the active scenarios in the order they were added, `demo.left_s` the seconds until
demo mode turns itself off (default 900 s). Fields listed in `demo.sim` are simulated, never measurements. Real board
(LIS3DH + DHT20 only), all three scenarios on:

```json
{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":484,"ts":1797411490147,"tsync":true,"hr":183.5,"hr_q":1,"hr_ok":true,"skin":34.22,"core":39.61,"core_var":0.01,"psi":10,"act":0.005,"act_lvl":"heavy","task":"still","check":[],"acc":[-0.147,-0.347,0.954],"amb":33.17,"rh":33.7,"hi":32.8,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":30,"risk":"caution","why":["psi","core"],"state":"working","cooling":false,"bat_v":null,"rssi":-77,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":{"left_s":80,"sim":["hr","skin","core"],"scn":["fever","dehydrated","heatstroke"]},"fall_st":"none","fall_left_s":null}
```

`risk` is still `caution` in this line: a level rises only after its condition has held for 30 s, and demo mode was
switched off 28 s after the first telemetry with `psi` at or above 5 (the warning level). In the simulator, which
kept them on longer, the same scenarios reach `danger` ([capture-sim-demo.jsonl](examples/from-board/capture-sim-demo.jsonl)).

## 2. Events: sent once, when something happens

```json
{"v":1,"type":"event","dev":"arm-02","seq":1,"ts":1797382800000,"tsync":true,"ev":"boot","detail":"fw 0.1.0 sensors ppg skin imu amb globe"}
{"v":1,"type":"event","dev":"arm-02","seq":3717,"ts":1797389730000,"tsync":true,"ev":"risk_change","risk":"danger","prev":"warning","detail":"psi 5.6 core 38.45 why core"}
{"v":1,"type":"event","dev":"arm-02","seq":3718,"ts":1797389730000,"tsync":true,"ev":"vibrate","detail":"danger"}
{"v":1,"type":"event","dev":"arm-02","seq":3225,"ts":1797388813000,"tsync":true,"ev":"removed"}
{"v":1,"type":"event","dev":"arm-02","seq":1447,"ts":1797390904400,"tsync":true,"ev":"fall","detail":"tree+rule"}
{"v":1,"type":"event","dev":"arm-02","seq":1471,"ts":1797390949400,"tsync":true,"ev":"help","detail":"tree+rule"}
{"v":1,"type":"event","dev":"arm-02","seq":1475,"ts":1797390954440,"tsync":true,"ev":"help_clear","detail":"button"}
{"v":1,"type":"event","dev":"arm-02","seq":3943,"ts":1797390135280,"tsync":true,"ev":"fall_cancel","detail":"moved"}
{"v":1,"type":"event","dev":"arm-03","seq":26,"ts":1797382840160,"tsync":true,"ev":"demo","detail":"on 900 s"}
{"v":1,"type":"event","dev":"arm-03","seq":32,"ts":1797382850040,"tsync":true,"ev":"scn","detail":"fever"}
```

| `ev` | When | `detail` |
|---|---|---|
| `boot` | band started | firmware version + sensors |
| `risk_change` | `risk` changed (has `risk`, `prev`) | `psi <x> core <x> why <...>`, or `demo off` |
| `removed`, `worn` | band taken off / put back on | |
| `rest_start`, `rest_end` | rest started / ended | |
| `fall` | fall candidate: the fall flow starts | source: `tree`, `rule`, `tree+rule` (IMU), `demo` (hub `fall` `test`) |
| `fall_cancel` | fall candidate cancelled | `moved`, `button` (short press), `hub` |
| `help` | countdown ran out, or the wearer double-clicked the band button (SOS): the worker needs help | the fall's source, or `button` (double click, no fall) |
| `help_clear` | help cleared | `button` (press of 3 s or more), `hub` |
| `demo` | demo mode changed | `on <ttl> s` (also when renewed), `off hub`, `off timeout` |
| `scn` | demo scenario added / all removed | `fever`, `dehydrated`, `heatstroke`, `clear` |
| `vibrate` | band alerted (motor and/or buzzer) | pattern |
| `alarm_ack` | the wearer clicked OK on the band button while the alarm sounded (or up to 3 s after): it stops | pattern |
| `sun_break` | hot-sun minutes reached `sun_lim`: go to the shade | `sun <min> min hi <heat index> <work level>` |
| `sun_reset` | 15 shade minutes in a row: `sun_min` back to 0 | `shade 15 min after sun <min> min` |

**Fall flow.** A fall candidate starts `check` (moving cancels it: `fall_cancel` `moved`; so does a button press),
then `countdown` (beeps and vibrates; a short press cancels), then `help` (help alert, repeating alarm) until a long
press (3 s) or the hub clears it. With no fall running, a double click (two short presses, releases within 600 ms)
starts `help` at once with detail `button` (manual SOS); the first click is still an alarm OK.
**Band button:** short press = cancel a fall / OK an alarm; double click = ask for help; hold 3 s = clear help.
The OLED shows each action for 3 s (`ALARM OK`, `I'M OK`, `CLEARED`; `HELP!` + `SOS: 2 clicks`). Telemetry carries `fall_st` and `fall_left_s`. Timers: 15 s check + 30 s
countdown; 5 s + 10 s while demo mode is on (seen in the simulator only). Real board, hub `fall` `test` with demo
mode off, 2026-12-16
([capture-esp32s3-falltest.jsonl](examples/from-board/capture-esp32s3-falltest.jsonl)):

| Time after `fall` | Board sends |
|---|---|
| 0 s | event `fall`, `detail` `demo` |
| 1.2 s to 13.2 s | telemetry `"fall_st":"check"`, `fall_left_s` 14, 12, ... 2 |
| 15.2 s to 43.2 s | telemetry `"fall_st":"countdown"`, `fall_left_s` 30, 28, ... 2 |
| 45.0 s | event `help`, `detail` `demo`; telemetry `"fall_st":"help"`, `"fall_left_s":null` |
| 51.4 s | event `help_clear`, `detail` `hub` (the hub had sent `fall` `cancel`); next telemetry `"fall_st":"none"` |

```json
{"v":1,"type":"event","dev":"arm-fab0","seq":376,"ts":1797411338916,"tsync":true,"ev":"fall","detail":"demo"}
{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":384,"ts":1797411354160,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.23,"core_var":0.5468,"psi":null,"act":0.004,"act_lvl":"rest","task":"still","check":[],"acc":[-0.421,-0.191,0.912],"amb":30.19,"rh":37.6,"hi":29.6,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"risk":"caution","why":["core"],"state":"resting","cooling":false,"bat_v":null,"rssi":-81,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":null,"fall_st":"countdown","fall_left_s":30}
{"v":1,"type":"event","dev":"arm-fab0","seq":400,"ts":1797411383915,"tsync":true,"ev":"help","detail":"demo"}
{"v":1,"type":"event","dev":"arm-fab0","seq":405,"ts":1797411390311,"tsync":true,"ev":"help_clear","detail":"hub"}
```

## 3. Status: at boot, every 30 s, and on `ping`

```json
{"v":1,"type":"status","dev":"arm-02","role":"armband","seq":1012,"ts":1797384690000,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":1890,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"bat_v":4.11,"rssi":null,"ip":null,"sim":true,"io":{"vib":true,"buzzer":true,"button":true,"oled":false}}
```

`io` (armband only): user-interface parts fitted: `vib` motor, `buzzer`, `button`, `oled` panel. A real board sends
`"sim":false`, and over Wi-Fi also `ip` and `rssi` (section 6). On MQTT, the broker publishes this when the board
drops off (Last Will):

```json
{"v":1,"type":"status","dev":"arm-02","online":false}
```

## 4. Commands the armband receives (hub -> armband)

```json
{"v":1,"type":"cmd","cmd":"vibrate","pattern":"danger"}
{"v":1,"type":"cmd","cmd":"ping"}
{"v":1,"type":"cmd","cmd":"profile","hr_rest":70,"age":40,"work":"moderate"}
{"v":1,"type":"cmd","cmd":"cooling","on":true}
{"v":1,"type":"env","src":"robot-01","amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}
{"v":1,"type":"cmd","cmd":"demo","on":true,"ttl_s":120}
{"v":1,"type":"cmd","cmd":"scn","name":"fever"}
{"v":1,"type":"cmd","cmd":"fall","action":"test"}
{"v":1,"type":"cmd","cmd":"fall","action":"cancel"}
{"v":1,"type":"cmd","cmd":"demo","on":false}
```

| Command | What the band does | Reply |
|---|---|---|
| `vibrate` (`caution`, `warning`, `danger`, `test`) | plays the pattern on the motor and the buzzer, if fitted | event `vibrate` (none without motor and buzzer) |
| `ping` | | one `status` |
| `profile` | sets resting HR, age, work level (`work`: `auto`, `light`, `moderate`, `heavy`; for a heavy-work demo use `heavy`, not a scenario) | `# profile ...` log |
| `cooling` | sets `cooling` in telemetry | `# cooling on` log |
| `env` | uses site weather for sensors it does not have (120 s) | none |
| `demo` (`on`; optional `ttl_s` 60..7200, default 900) | `on:true` starts demo mode or renews its time (scenarios kept); `on:false` stops it and removes all scenarios | event `demo` |
| `scn` (`name`: `fever`, `dehydrated`, `heatstroke`, `clear`) | adds a scenario (several may be active; one already on is not added again) or removes all; turns demo mode on (900 s) if it is off | event `scn`, also for a scenario already on (after `demo` `on 900 s` if demo mode was off) |
| `fall` (`action`: `test`, `cancel`) | `test` starts the fall flow (ignored while one runs); `cancel` stops a `check` / `countdown` or clears `help` | event `fall` / `fall_cancel` / `help_clear` |

The `ping`, `demo`, `scn` and `fall` lines above were sent to the real board on 2026-12-16 and answered as listed
(section 6). Over USB the hub sends these as one JSON line; over MQTT on `safedor/v1/<dev>/cmd` (`env` on
`safedor/v1/site/env`). A command with a missing or wrong field does nothing and logs why, for example (simulator,
`demo` with `ttl_s` 30):

```
# bad cmd demo: demo ttl_s must be a whole number 60-7200
```

## 5. What a USB Serial stream looks like (first seconds after boot)

Simulator banner logs left out:

```
{"v":1,"type":"event","dev":"arm-11","seq":1,"ts":1797467400000,"tsync":true,"ev":"boot","detail":"fw 0.1.0 sensors ppg skin imu amb globe"}
{"v":1,"type":"status","dev":"arm-11","role":"armband","seq":2,"ts":1797467400000,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":0,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"bat_v":4.15,"rssi":null,"ip":null,"sim":true,"io":{"vib":true,"buzzer":true,"button":true,"oled":false}}
# core null: no work level or trusted HR yet (core, core_var, psi null)
# profile hr_rest=68 age=32 work=auto
# wbgt settling: globe warming up (15 min), wbgt may read low
{"v":1,"type":"telemetry","dev":"arm-11","role":"armband","seq":3,"ts":1797467402000,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":34.8,"core":null,"core_var":null,"psi":null,"act":null,"act_lvl":null,"task":null,"check":[],"acc":[1,0,-0.001],"amb":28.82,"rh":76.5,"hi":33.5,"globe":27.01,"wbgt":26,"wbgt_src":"local","wbgt_lim":32,"risk":"ok","why":[],"state":"worn","cooling":false,"bat_v":4.15,"rssi":null,"sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":true},"demo":null,"fall_st":"none","fall_left_s":null}
```

## 6. Real XIAO ESP32-S3 board (Wi-Fi build, 2026-12-16)

Board `arm-fab0` (id from the chip's MAC), firmware 0.1.0 of 2026-12-16 with the new fields (`fw` still says
`0.1.0`). Only the LIS3DH (IMU) and the DHT20 (air) are fitted, so `hr` and `skin` are `null` unless demo mode fills
them. Wi-Fi is on: `tsync` is true, `ts` is epoch ms from NTP, and `status` carries `ip` and `rssi`. The MQTT broker
was off, so every 60 s the board logs the line below and its data went over USB to the hub:

```
# mqtt 172.20.10.11:1883 connect failed (state -2), retry in 60 s
```

`io` says `"vib":false`: this build runs without the vibration motor; the buzzer, button and OLED are fitted. The risk
patterns then sound on the buzzer, and the band still sends `vibrate` events. These lines were read from the hub's
live stream (`/api/stream`): the hub parses each board line and writes it out again, adding two keys of its own
(`_t`, `_rx`); those were removed here. Values and key order are the board's.

```json
{"v":1,"type":"status","dev":"arm-fab0","role":"armband","seq":373,"ts":1797411335708,"tsync":true,"fw":"0.1.0","online":true,"uptime_s":661,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"bat_v":null,"rssi":-83,"ip":"172.20.10.2","sim":false,"io":{"vib":false,"buzzer":true,"button":true,"oled":true}}
{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":375,"ts":1797411338132,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.23,"core_var":0.5468,"psi":null,"act":0.003,"act_lvl":"rest","task":"still","check":[],"acc":[-0.421,-0.191,0.911],"amb":30.15,"rh":37.6,"hi":29.6,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"risk":"caution","why":["core"],"state":"resting","cooling":false,"bat_v":null,"rssi":-84,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},"demo":null,"fall_st":"none","fall_left_s":null}
{"v":1,"type":"event","dev":"arm-fab0","seq":454,"ts":1797411450054,"tsync":true,"ev":"demo","detail":"on 120 s"}
{"v":1,"type":"event","dev":"arm-fab0","seq":457,"ts":1797411452860,"tsync":true,"ev":"scn","detail":"fever"}
{"v":1,"type":"event","dev":"arm-fab0","seq":490,"ts":1797411498322,"tsync":true,"ev":"demo","detail":"off hub"}
{"v":1,"type":"event","dev":"arm-fab0","seq":491,"ts":1797411498322,"tsync":true,"ev":"risk_change","risk":"ok","prev":"caution","detail":"demo off"}
{"v":1,"type":"event","dev":"arm-fab0","seq":508,"ts":1797411529131,"tsync":true,"ev":"risk_change","risk":"caution","prev":"ok","detail":"psi null core 37.26 why core"}
{"v":1,"type":"event","dev":"arm-fab0","seq":509,"ts":1797411529132,"tsync":true,"ev":"vibrate","detail":"caution"}
```

Commands sent through the hub, and what the board sent back:

| Sent | Board answered |
|---|---|
| `ping` | the `status` line above (seq 373) |
| `fall` `test` (demo mode off) | `fall` `demo`, then `check` 15 s, `countdown` 30 s, `help` `demo` (section 2) |
| `fall` `cancel` in `help` / in `countdown` / in `check` | `help_clear` `hub` / `fall_cancel` `hub` / `fall_cancel` `hub` |
| `demo` `on:true`, `ttl_s` 120 | `demo` `on 120 s`; telemetry `demo.left_s` 120, then 2 less per telemetry |
| `scn` `fever`, `dehydrated`, `heatstroke` | one `scn` event each; `demo.scn` lists them in that order |
| `scn` `clear` | `scn` `clear`; `demo.scn` `[]` |
| `demo` `on:false` | `demo` `off hub`, then `risk_change` to `ok` with `detail` `demo off` (risk was `caution`) |

Other events seen on the board: `fall` `tree` (a real IMU fall candidate while a person handled the band) and
`fall_cancel` `moved` (the band moved during a `check`). `task` is experimental: during the fall test it read
`walking` and `fast` while `act_lvl` stayed `rest` (`act` 0.005-0.043 g) and the mean `acc` showed the band being
turned. Its tree (trained on chest data) says `still` only when |a| varies by at most 0.019 g (standard deviation)
over the last 4 s; above that it says `walking`, `fast` or `null`, never `still` (task_model.h:14-81 in
`reference/firmware/lib/core/`). A small bump of a band lying still therefore reads `walking` for up to 4 s. Do not
use `task` for decisions.

Bad commands (`demo` without `on`, `ttl_s` 30, `scn` `cold`, `fall` `drop`) were refused by the hub with HTTP 400
and never reached the board. An earlier build of this
board answered bad commands on the cable with `# bad cmd ping: v must be 1`, `# unknown cmd foo` and
`# bad vibrate pattern` ([examples/before-new-fields/](examples/before-new-fields/capture-esp32s3-desktest.jsonl)).
Bands on such earlier 0.1.0 builds leave out `task`, `check`, `demo`, `fall_st`, `fall_left_s` and `io`, and the
oldest also `acc`: treat a missing key as unknown. `tools/validate.py` checks the current build and fails such lines.
## 7. Light sensor and alarm OK (added 2026-12-16 22:24)

The four light keys and `sensors.light` are new; bands on older builds leave them out (treat a missing key as
`null`). `light` is relative, not lux, and the sun limits are estimates tuned on site: this is a prompt to take a
shade break, not a heat-stress measurement. Simulator band `arm-07` (IMU, air and light sensor only), heavy work in
the sun ([capture-native-sun-break.jsonl](examples/from-board/capture-native-sun-break.jsonl)):

```json
{
  "v": 1, "type": "telemetry", "dev": "arm-07", "role": "armband",
  "seq": 2513, "ts": 1797391052000, "tsync": true,
  "...": "...",
  "light": 2186, "sun": true, "sun_min": 30, "sun_lim": 30,
  "risk": "warning", "why": ["sun"],
  "sensors": { "ppg": false, "skin": false, "imu": true, "amb": true, "globe": false, "light": true },
  "...": "..."
}
```

Events of that run, in order (`sun_break` at 30 minutes because the work is heavy; the risk rises to `warning` with
the reason `sun` 30 s later; after 15 shade minutes in a row, `sun_reset` with the count it cleared, 33):

```json
{"v":1,"type":"event","dev":"arm-07","seq":2494,"ts":1797391021000,"tsync":true,"ev":"sun_break","detail":"sun 30 min hi 40.6 heavy"}
{"v":1,"type":"event","dev":"arm-07","seq":2511,"ts":1797391051000,"tsync":true,"ev":"risk_change","risk":"warning","prev":"caution","detail":"psi null core 37.70 why sun"}
{"v":1,"type":"event","dev":"arm-07","seq":3075,"ts":1797392101000,"tsync":true,"ev":"sun_reset","detail":"shade 15 min after sun 33 min"}
```

The boot event names the light sensor: `detail` `fw 0.1.0 sensors imu amb light`.

**Alarm OK.** A short click of the band button while a `vibrate` pattern sounds (or up to 3 s after) stops it and
sends `alarm_ack` with the pattern. After an OK, the same or a lower risk alert stays quiet 5 minutes, and a hub
`vibrate` of the same or a lower level is muted 30 s (5 s after a `danger` OK); a muted command sends no event, only
a `#` log. A port of the firmware core with a scripted button
([capture-native-alarm-ack-port.jsonl](examples/from-board/capture-native-alarm-ack-port.jsonl)):

```
{"v":1,"type":"event","dev":"arm-91","seq":5,"ts":1797390005000,"tsync":true,"ev":"vibrate","detail":"warning"}
{"v":1,"type":"event","dev":"arm-91","seq":7,"ts":1797390006760,"tsync":true,"ev":"alarm_ack","detail":"warning"}
# vibrate warning muted: wearer OK'd warning
# vibrate caution muted: wearer OK'd warning
{"v":1,"type":"event","dev":"arm-91","seq":10,"ts":1797390012000,"tsync":true,"ev":"vibrate","detail":"danger"}
{"v":1,"type":"event","dev":"arm-91","seq":12,"ts":1797390013240,"tsync":true,"ev":"alarm_ack","detail":"danger"}
```

**Real board, Wi-Fi (2026-12-16 21:32).** `arm-fab0` now has the light sensor. Its last telemetry, read from the
hub's `GET /api/state` (the hub returns the parsed message; written here as one compact line; values and key order
are the board's). It has no `sun_lim` yet: an older build than the one this package describes. Indoors under a lamp it
reads `sun:true`, but `sun_min` stays 0 because the heat index (22.5) is below 33:

```json
{"v":1,"type":"telemetry","dev":"arm-fab0","role":"armband","seq":445,"ts":1797431540208,"tsync":true,"hr":null,"hr_q":0,"hr_ok":false,"skin":null,"core":37.24,"core_var":0.0579,"psi":null,"act":0.007,"act_lvl":"light","task":"walking","check":[],"acc":[-0.508,0.181,0.846],"amb":22.79,"rh":51.3,"hi":22.5,"globe":null,"wbgt":null,"wbgt_src":"none","wbgt_lim":34,"light":2099,"sun":true,"sun_min":0,"risk":"ok","why":[],"state":"working","cooling":false,"bat_v":null,"rssi":-59,"sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false,"light":true},"demo":null,"fall_st":"none","fall_left_s":null}
```

Check a board's output: `python tools/validate.py --serial COM5 --seconds 120`.

`core`, `psi` and `wbgt` are estimates, not measurements; fields listed in `demo.sim` are simulated. SafeFlow is not a
medical device and is not safety-certified; neither is the sun-exposure prompt. Privacy: no location is sent. Raw PPG never leaves the band; from the IMU
only `act`, `act_lvl`, `task`, the fall events and state, and the 2-second mean `acc` leave it, never the raw samples.
