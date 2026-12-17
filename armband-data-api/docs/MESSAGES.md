# Messages, field by field (contract v1, firmware 0.1.0)

`reference/` below is the pinned copy in this package ([SNAPSHOT.md](../reference/SNAPSHOT.md)); line numbers point
into it (firmware files under `reference/firmware/lib/core/` unless a path says otherwise; `hub.py` =
`reference/hub/hub.py`). Per-field sources are also in the schema descriptions. **ESTIMATE** = computed, not
measured. **VIRTUAL** = demo mode: made up by the band's virtual worker, never health data (section 1.2).

## 1. Telemetry (every 2 s)

Builder `buildArmTelemetry` (json_io.cpp:158-240), filled by `ArmbandApp::sendTelemetry` (armband_app.cpp:1211-1279).
Every key is sent every time (`acc` and the light keys `light`, `sun`, `sun_min`, `sun_lim` too, json_io.cpp:178-183,
191-206; the schema keeps these five optional because older builds lack them, README section 6).

| Field | JSON type | Unit | Decimals | `null` when | Range / values |
|---|---|---|---|---|---|
| `v` | int | | | never | `1` |
| `type` | string | | | never | `"telemetry"` |
| `dev` | string | | | never | `arm-<suffix>`, 5-23 chars, `[A-Za-z0-9_-]` |
| `role` | string | | | never | `"armband"` |
| `seq` | int | | | never | 1..2^32-1, +1 per message of any type, 1 at boot |
| `ts` | int | ms | | never | epoch ms if `tsync`, else uptime ms |
| `tsync` | bool | | | never | true after NTP (wall clock after 2024-01-01) |
| `hr` | number | bpm | 1 | no PPG (unless demo, below); removed; PPG stale > 2 s; off skin; < 3 beat intervals in 12 s | 30..200. **VIRTUAL** when `demo.sim` lists `hr` (then `hr_q` 1, `hr_ok` true, armband_app.cpp:1218-1221) |
| `hr_q` | number | 0..1 | 2 | never (0 when `hr` is null) | 0..1 |
| `hr_ok` | bool | | | never | true only if `hr_q` >= 0.6 and motion not heavy (ppg_hr.cpp:313), or virtual `hr` |
| `skin` | number | °C | 2 | no sensor (unless demo); removed; no valid read for 10 s | -20..60. **VIRTUAL** when `demo.sim` lists `skin` (armband_app.cpp:318-321) |
| `core` | number | °C | 2 | boot until the first trusted-HR minute (or 10 work-level minutes); removed; 10 min with neither trusted HR nor a work level | 34..43, **ESTIMATE**; **VIRTUAL** whenever `demo` is not null (armband_app.cpp:602-610) |
| `core_var` | number | °C² | 4 | when `core` is null | >= 0, **ESTIMATE** variance; fixed 0.01 in demo mode (armband_app.cpp:612-615, virtual_worker.h:69) |
| `psi` | number | 0..10 | 1 | `core` null; removed; no trusted HR in the last 60 s | 0..10, **ESTIMATE** (Moran 1998); built on virtual `core` / `hr` in demo mode (armband_app.cpp:477-487) |
| `act` | number | g | 3 | no IMU; IMU stale > 1 s; < 3 s of data; removed | >= 0, mean ENMO over 10 s |
| `act_lvl` | string | | | level unknown; removed | `rest`, `light`, `moderate`, `heavy` (60 s mean of `act`, or hub `profile.work`) |
| `task` | string | | | no IMU; IMU stale; removed; the first 4 s after boot, `worn` or a stale IMU coming back; the model says `bending` (on the upper arm: arm raised) | `still`, `walking`, `fast`. **Experimental, display only**: never used by `risk`. Decision tree trained on chest data, run every 2 s on the last 4 s of 25 Hz IMU samples (task_core.h:3-7, 30-45; safeflow_monitor.h:9-19, safeflow_monitor.cpp:34-38; armband_app.cpp:116, 300, 449, 1274). Arm work can read as `walking` (safeflow_monitor.h:15-18), and so can a small bump of a band lying still: a window whose \|a\| standard deviation is above 0.019 g is never `still` (task_model.h:14-81) |
| `check` | array of string | | | never (`[]` = no flag) | unique names in this order: `hr_range`, `hr_spike`, `hr_stuck`, `skin_range`, `skin_spike`, `skin_stuck`, `air_range`, `air_spike`, `imu_stuck` (sensor_check.h:23-33; json_io.cpp:175-177). See section 1.1 |
| `acc` | array of 3 numbers | g | 3 | no IMU sample since the last telemetry (no IMU, IMU not answering) | `[x, y, z]`, raw mean of the 25 Hz IMU samples since the last telemetry, sensor axes, not calibrated (about 1 g in total at rest) (armband_app.cpp:175-188, 1230-1236; json_io.cpp:178-183). Sent while `removed` too. Schema: optional (older builds lack it). The hub keeps it only in its raw JSON (HUB.md:319) |
| `amb` | number | °C | 2 | own air sensor with no read for 10 s; no air sensor and no fresh site env | -40..125 (DHT20: -40..85) |
| `rh` | number | %RH | 1 | same as `amb` | 0..100 |
| `hi` | number | °C | 1 | `amb` or `rh` null (site `hi` only without own air sensor) | NWS Rothfusz heat index |
| `globe` | number | °C | 2 | own DS18B20 with no value for 10 s; no DS18B20 and no fresh site env | -40..125, never exactly 85.0, raw 40 mm ball |
| `wbgt` | number | °C | 1 | cannot compute and no usable site `wbgt` | **ESTIMATE**: 0.7 Tnwb + 0.2 Tg150 + 0.1 Ta |
| `wbgt_src` | string | | | never | `local` (every input own), `site` (any input from site env), `none` |
| `wbgt_lim` | number | °C | 1 | never | `34` rest/light, `32` moderate or unknown, `30` heavy |
| `light` | int | mV (relative) | 0 | no light sensor; before the first reading; removed (armband_app.cpp:1244-1250) | median of the last 9 one-second readings at the ADC pin (sun_exposure.cpp:62-70; config.h:638-640). **Relative**: brighter = higher, not lux, not calibrated; saturates near 2,200 mV in direct sun (ALGORITHMS.md section 16). Optional key, added 2026-12-16 (DATA-CONTRACT.md:81) |
| `sun` | bool | | | when `light` is null | `true` = bright: median >= `SUN_MV_ON` 1900 mV, stays bright down to `SUN_MV_OFF` 1700 mV (sun_exposure.cpp:70; config.h:632-637, [tune on site]). Indoors a bright lamp can read as sun. Optional key (DATA-CONTRACT.md:82) |
| `sun_min` | int | min | | no light sensor (kept while removed) | minutes in hot sun since the last break: +1 per minute with >= 50 % bright seconds and mean `hi` >= 33 °C (or no `hi`); 15 shade minutes in a row -> 0 with event `sun_reset`; a minute with < 30 read seconds is skipped (sun_exposure.cpp:81-107; config.h:641-658). Optional key (DATA-CONTRACT.md:83) |
| `sun_lim` | int | min | | no light sensor | the `sun_min` at which reason `sun` reaches warning: 60 rest/light, 45 moderate or unknown, 30 heavy, one row stricter at `hi` >= 42 °C (heavy: 20) (sun_exposure.cpp:25-34; config.h:659-683, [est]). `sun_lim - sun_min` = minutes left. Optional key (DATA-CONTRACT.md:84); **not sent by arm-fab0's build of 2026-12-16** (CONTRACT-GAPS row 41) |
| `risk` | string | | | never | `ok`, `caution`, `warning`, `danger` |
| `why` | array of string | | | never (`[]` when `ok`) | subset of `psi, core, hr, wbgt, hi, skin, sun`, in this order (core_types.cpp:58-59; see below). `sun` added 2026-12-16 (DATA-CONTRACT.md:86) |
| `state` | string | | | never | `worn`, `working`, `resting`, `removed` |
| `cooling` | bool | | | never | last `cooling` command; false at boot; no timeout |
| `bat_v` | number | V | 2 | no divider (`BAT_ADC_ENABLED` 0, the default); reading outside 2.5-4.5 V | 2.5..4.5 |
| `rssi` | int | dBm | | Wi-Fi off or down (always null in the simulator) | [range not verified on hardware] |
| `sensors` | object of 5 (6) bools | | | never | `ppg, skin, imu, amb, globe`: which sensor answered **at boot** (hardware present); not updated later; demo mode never changes them (armband_app.cpp:1263). Optional 6th `light` (2026-12-16): a light pin is configured (`PIN_LIGHT_ADC`), not proof that a sensor is plugged in (DATA-CONTRACT.md:91; armband_app.cpp:112; json_io.cpp:221) |
| `demo` | object | | | demo mode off | `{"left_s": int, "sim": [...], "scn": [...]}` (json_io.cpp:222-233; armband_app.cpp:1264-1270). `left_s` = whole seconds until demo mode turns itself off, rounded up, >= 0 (armband_app.cpp:886-890). `sim` = the **VIRTUAL** fields, in the order `hr`, `skin`, `core`: `core` always, `hr` only if `sensors.ppg` is false, `skin` only if `sensors.skin` is false (armband_app.cpp:878-884). `scn` = active scenarios in the order added, at most 3, from `fever`, `dehydrated`, `heatstroke` (core_types.h:16; armband_app.cpp:955-962) |
| `fall_st` | string | | | never | `none`, `check`, `countdown`, `help` (fall_flow.cpp:14-22; json_io.cpp:234). README section 5, Fall flow |
| `fall_left_s` | int | s | | `fall_st` `none` or `help` | whole seconds left in `check` / `countdown`, rounded up, >= 0 (fall_flow.cpp:231-236; json_io.cpp:235-238). At most 15 / 30, or 5 / 10 while demo mode is on (fall_flow.h:78-89) |

- Numbers are rounded to the decimals above and printed in the shortest form, so whole numbers have no `.0`
  (`"wbgt_lim":32`, `"hr_q":1`). Read every number field as a float. (json_io.cpp:77-88)
- `why` lists the reasons at the current level. While a level waits out its 120 s before falling, `why` lists the
  latched reasons plus the caution-level ones instead; by the code it could even be empty [not seen in any run]
  (risk.cpp:52-57). A simulator run with only an air sensor (`full_shift`, seed 99, `--sensors amb`) sent 125
  telemetry lines with `risk:"warning", why:["hi"]` and `hi` 41.9, below the 42 warning limit (config.h:605).
- `state` `removed` needs all three: PPG off skin for 10 s, the IMU still for 10 s, and a skin cue (skin falls
  >= 0.5 °C/min, or skin is within 2 °C of air that is >= 2 °C cooler than the worn skin). A band without PPG, IMU
  or skin sensor never reports `removed` (wear_state.cpp:16-62, config.h:215, 744-750; ALGORITHMS.md section 9).
- Sensors: imu = MPU6050 (0x68, 0x69) or LIS3DH (0x19, 0x18); amb = SHT31 (0x44, 0x45) or DHT20 (0x38); whichever
  answers first (sensor_pick.h, config.h:875-885).
- Simulator only: `--truth` adds `_truth`. A real board never sends it.

### 1.1 `check` (sensor sanity flags)

Computed on the band once per telemetry message from **real** values only: trusted HR (`hr_ok`), the skin sensor,
the band's own air sensor; never site env, never the demo virtual worker (armband_app.cpp:1273-1276;
safeflow_monitor.h:20-28). It only reports: it changes no `hr`, `skin` or `risk` (sensor_check.h:15).

| Flag | Meaning (sensor_check.h:4-14, 70-74; safeflow_monitor.cpp:40-45) |
|---|---|
| `hr_range`, `skin_range`, `air_range` | outside 35-220 bpm, 25-42 °C, -10..60 °C |
| `hr_spike`, `skin_spike`, `air_spike` | one reading jumps by more than 25 bpm, 1 °C, 3 °C and the next comes back (flag 2 s late) |
| `hr_stuck`, `skin_stuck` | the value unchanged for 30 messages (60 s); air has no stuck test |
| `imu_stuck` | every raw 25 Hz IMU sample bit-identical on all three axes for `SF_IMU_FROZEN_S` (60 s) (safeflow_monitor.h:38-40) |

A flag needs the sensor: no `hr_*` without PPG or while `hr_ok` is false, no `skin_*` without a skin sensor or
while removed, no `air_*` without an own air sensor, no `imu_stuck` without IMU. A skin sensor that reads below
25 °C (band on a cold table before `removed`) gives `skin_range`. The only `check` flag in a capture here is
`air_range`, from an injected fault (simulator `--amb-bias 30`).

**Privacy.** `task` is computed on the band from the IMU; only the label leaves the band, never the samples. `check`
holds flag names only, no values. Neither is a productivity score: `task` is not used by `risk` and is marked
experimental.

### 1.2 Demo mode (VIRTUAL values)

While `demo` is not null the fields in `demo.sim` are **not measured**: they come from the virtual worker
(virtual_worker.h:1-23), driven by the real work level, air and the scenarios. `psi`, `risk`, `why`, `risk_change`,
`vibrate` and the alerts then run on those values like on real ones (DATA-CONTRACT.md:178). Store, show and export
them only marked as demo; never use them as a worker's health data. The hub stores `demo.sim` in its `demo_sim`
column (HUB.md:319) and adds `DEMO` to its `dispatch` detail (HUB.md:445-449).

### 1.3 Light sensor: `light`, `sun`, `sun_min`, `sun_lim`, reason `sun` (added 2026-12-16)

Grove Light Sensor v1.2 on an analog pin (`PIN_LIGHT_ADC`, config.h:913-924; kit: A0 = GPIO1, WIRING.md:54-59).
`SunExposure::update` runs once a second (armband_app.cpp:529-530; sun_exposure.cpp:51-79). All limits are [est] and
build flags (config.h:627-683); the light value is relative and must be calibrated on site (ALGORITHMS.md section
16). It is a prompt to take a shade break, not a measurement of radiant heat and not a safety certification.

| Rule | Source |
|---|---|
| `light` / `sun` null without a sensor, before the first reading and while `removed`; `sun_min` / `sun_lim` null only without a sensor | armband_app.cpp:1244-1251 |
| `light` null => `sun` null (MUST in the schema) | json_io.cpp:191-198; DATA-CONTRACT.md:82 |
| `sun` true => `light` >= 1700; `sun` false => `light` <= 1900 (SHOULD; build flags `SUN_MV_ON` / `SUN_MV_OFF`) | sun_exposure.cpp:70; config.h:632-637 |
| `sun_min` only grows (by 1 a minute) and goes back to 0 only with `sun_reset` (stream check, WARN on a drop) | sun_exposure.cpp:89-103 |
| reason `sun`: caution at the caution limit (45 / 30 / 15 / 10 min), warning at `sun_lim`; never danger; needs `sensors.light` | risk.cpp:143; armband_app.cpp:556; config.h:661-683 |
| the hub never sends the robot for `sun`; it shows a shade / rest / water advisory | hub.py:55, 1642-1645 |
| the median ring is not cleared while `removed`: the first `light` values after `worn` can include readings from before | sun_exposure.cpp:62-68 (from the code; not seen on hardware) |

The DHT20 on the band already reads high in the sun, so the firmware does not add the NWS "+8 °C in full sun" to
`hi` (ALGORITHMS.md section 16).

## 2. Events

Builder `buildEvent` (json_io.cpp:265-282). Keys: `v, type, dev, seq, ts, tsync, ev`, then `risk, prev`
(risk_change only), then `detail`. No `role`. An event without detail leaves the key out (not `null`).

| `ev` | When | Extra fields |
|---|---|---|
| `boot` | `begin()` finished (armband_app.cpp:159-163) | `detail` = `fw <ver> sensors` + ` <name>` per sensor that answered, in the order `ppg skin imu amb globe light` (`light` added 2026-12-16) |
| `risk_change` | `risk` changed (rises after 30 s, falls after 120 s; when the band becomes `removed` it falls at once to the environment-only level, risk.cpp:153-169) (armband_app.cpp:568-582); demo mode ended while above `ok` (armband_app.cpp:944-952) | `risk`, `prev`, `detail` = `psi <x.x\|null> core <x.xx\|null> why <a,b\|->`, or `demo off` (then `risk` `ok`) |
| `removed` / `worn` | band taken off (see above) / on skin again for 5 s (armband_app.cpp:440-452) | none |
| `rest_start` / `rest_end` | `act` < 0.02 g for 120 s / `act` > 0.03 g for 10 s; not while removed (armband_app.cpp:467-475) | none |
| `sun_break` | `sun_min` reached `sun_lim`: go to the shade. Once per sun streak; a work level going up and down does not repeat it (armband_app.cpp:781-790; sun_exposure.cpp:109-119) | `detail` = `sun <min> min hi <x.x or null> <level>`, level `rest`, `light`, `moderate`, `heavy` or `unknown` (no work level yet: not in DATA-CONTRACT.md:125). `hi` = the mean of the last counted sun minute |
| `sun_reset` | 15 shade minutes in a row after at least 1 hot-sun minute: `sun_min` back to 0 (armband_app.cpp:791-795; sun_exposure.cpp:96-103) | `detail` = `shade <SUN_RESET_SHADE_MIN> min after sun <min> min` (15 by default, config.h:656-658); `<min>` = the `sun_min` before the reset |
| `vibrate` | a pattern started (risk alert or `vibrate` command), on a build with a motor or a buzzer (armband_app.cpp:798-805) | `detail` = `caution`, `warning`, `danger` or `test` |
| `alarm_ack` | the wearer's OK: a short click of the band button (fall state `none`) while the last pattern sounds or up to 3 s after (armband_app.cpp:242, 811-816; alarm_ack.cpp:48-71) | `detail` = the pattern OK'd: `caution`, `warning`, `danger`, `test`. Added 2026-12-16 (DATA-CONTRACT.md:134) |
| `fall` | a fall candidate started the `check` stage (armband_app.cpp:841) | `detail` = `tree`, `rule`, `tree+rule` or `demo` (`fall` `test`) |
| `fall_cancel` | `check` / `countdown` ended without alarm (armband_app.cpp:846-849) | `detail` = `moved` (check only), `button`, `hub` |
| `help` | the countdown ran out: the worker may be down (armband_app.cpp:850) | `detail` = the source of its `fall` |
| `help_clear` | `help` cleared (armband_app.cpp:851-854) | `detail` = `button` (held 3 s) or `hub` |
| `demo` | demo mode on, renewed, or off (armband_app.cpp:913-924, 929-937, 245) | `detail` = `on <ttl> s` (60-7200), `off hub`, `off timeout` |
| `scn` | a `scn` command was taken, also for a scenario already active (armband_app.cpp:955-962) | `detail` = `fever`, `dehydrated`, `heatstroke` or `clear` |

`vibrate` is sent when `hal.vibrator` is set or a buzzer is fitted with `BUZZER_RISK_ALERTS` 1 (the default,
armband_app.cpp:13-17). It does not prove that a motor or buzzer ran. The fall flow's own beeps and motor pulses
send no `vibrate` event (armband_app.cpp:857-875). Constants: config.h:176, 218-224, 247-251, 559-563;
fall flow: fall_flow.h:9-22, 78-101.


Alarm OK (`alarm_ack`, alarm_ack.h, alarm_ack.cpp; config.h:725-738):
- Only a pattern that sent a `vibrate` event can be OK'd: `ack_.played()` is called inside the `vibrate` branch
  (armband_app.cpp:798-805). The click window = pattern length + `ACK_CLICK_WINDOW_MS` 3000 ms: caution 450 ms,
  warning 1100, danger 2550, test 750 (n x (on + 250 ms gap), alarm_ack.cpp:25-30, 48-50; config.h:689-723).
- One OK per pattern: a second click does nothing (alarm_ack.cpp:69). `removed`, `worn` and demo off drop a pending
  OK (armband_app.cpp:442, 446, 942).
- After an OK: risk alerts of the same or a lower level stay quiet 5 min (`ACK_REALERT_MS`), hub `vibrate` commands
  30 s after a caution / warning OK and 5 s after a danger OK; `test` mutes nothing (alarm_ack.cpp:59-68;
  config.h:727-735). A muted command plays nothing and sends **no event**, only the log
  `# vibrate <pattern> muted: wearer OK'd <pattern>` (armband_app.cpp:1112-1121; seen in the port capture).
- A click in `check` / `countdown` cancels the fall flow (`fall_cancel` `button`); in `help` a short click does
  nothing: help is cleared only by the 3 s hold (fall_flow.cpp:168-189). So `alarm_ack` never clears `help`.
- `validate.py` checks across messages (WARN): an `alarm_ack` names the last `vibrate` pattern, comes within its
  window (+1 s slack), once per `vibrate`, and not after `removed` / `worn` / demo off without a new `vibrate`.
  After a `seq` gap these checks start over (the lost message may have been a `vibrate` or a `removed`).

Alert vibration (risk.cpp:225-252, config.h:690-717): one pattern on each rise (caution 1 x 200 ms, warning
2 x 300 ms, danger 3 x 600 ms, 250 ms gaps); repeat every 5 min at warning; every 60 s at danger (180 s while
`cooling` or resting); never while removed. The buzzer sounds the same pattern at `BUZZER_FREQ_HZ` when no fall
flow beep is due (armband_app.cpp:866-874).

## 3. Status

Builder `buildStatus` (json_io.cpp:284-315), filled by `ArmbandApp::sendStatus` (armband_app.cpp:1281-1304). Sent at
boot (armband_app.cpp:164), every 30 s (armband_app.cpp:268-271, config.h:30), on every `ping`
(armband_app.cpp:1151-1153) and every MQTT (re)connect (reference/firmware/src/armband_main.cpp:152). Retained on MQTT.
It does not keep the board "online" at the hub: only telemetry and events do (hub.py:1004-1006).

| Field | Type | Notes |
|---|---|---|
| `v, type, dev, role, seq, ts, tsync` | as telemetry | `seq`, `ts`, `tsync` are SHOULD (the contract example lacks them; the hub ignores status `ts`, hub.py:981-989) |
| `fw` | string | `"0.1.0"` (config.h:14) |
| `online` | bool | always `true` from a running board |
| `uptime_s` | int | whole seconds since boot |
| `sensors` | object | same bools as telemetry: 5, plus the optional `light` on an armband (json_io.cpp:294-302) |
| `bat_v`, `rssi` | number / int or null | as telemetry |
| `ip` | string or null | Wi-Fi IPv4 when Wi-Fi is up, else null (reference/firmware/src/drivers/esp_output.cpp:10-35) |
| `sim` | bool | `true` only from the PC simulator |
| `io` | object of 4 bools | always sent by a running armband (armband_app.cpp:1297-1301; json_io.cpp:307-313). `vib` = a motor driver was passed (false only with `PIN_LIGHT_ADC` on the motor pin), `buzzer` = `PIN_BUZZER` >= 0, `button` = `PIN_BUTTON` >= 0, `oled` = an SSD1306 answered on 0x3C at boot (reference/firmware/src/armband_main.cpp:62-73, 98, 118-127). What the build has, not proof that the part works. The hub keeps `io` only in raw JSON and `/api/state` (HUB.md:321) |

Last Will (MQTT only, retained, QoS 1; reference/firmware/src/drivers/net_link.cpp:129-131, 464):
`{"v":1,"type":"status","dev":"arm-02","online":false}`. No `role`, `seq`, `ts` or `io`. The hub marks the board
offline at once (hub.py:1036-1037).

## 4. Commands

Form `{"v":1,"type":"cmd","cmd":"<name>", ...}`. Parser `parseCommand` (json_io.cpp:318-436), handler
`ArmbandApp::onCommand` (armband_app.cpp:1096-1176). A raw `{"v":1,"type":"env",...}` line (the MQTT `site/env`
payload) is handled as `cmd` `env`.

| `cmd` | Fields | Board does | Board answers |
|---|---|---|---|
| `vibrate` | `pattern`: `caution`, `warning`, `danger`, `test` | plays it (works while removed) | event `vibrate`, if the build has a motor or a buzzer |
| `profile` | `hr_rest` 30-120 bpm, `age` 10-100 y, `work` `auto`/`light`/`moderate`/`heavy`; all optional, null allowed | sets the baseline; `work` overrides the IMU work level | log `# profile hr_rest=70 age=40 work=moderate` |
| `cooling` | `on`: bool | sets `cooling`; slows danger repeats to 180 s; changes the core filter | log `# cooling on` / `# cooling off` |
| `env` | `src`, `ts`, `amb`, `rh`, `globe`, `wbgt`, `hi` (numbers or null) | stores site env; used only for sensors the band lacks, for 120 s | nothing |
| `ping` | none | | one `status` |
| `demo` | `on`: bool (required); `ttl_s`: whole number 60-7200 or null, optional (default 900, virtual_worker.h:29-37) | `on:true`: demo mode on for `ttl_s` s (while on: new time, scenarios kept); `on:false`: off, scenarios cleared, risk restarts from real data (armband_app.cpp:913-953) | event `demo` `on <ttl> s` / `off hub` (+ `risk_change` `demo off` if risk was above `ok`); `on:false` while off: log `# demo already off`, no event |
| `scn` | `name`: `fever`, `dehydrated`, `heatstroke`, `clear` | adds the scenario (at most 3, no duplicates) or clears all; if demo mode is off it first turns on for 900 s (armband_app.cpp:955-962) | event `scn` with the name, every time (after event `demo` `on 900 s` when demo was off) |
| `fall` | `action`: `test`, `cancel` | `test`: starts the fall flow with source `demo`, also while removed or in the fall gate (fall_flow.h:45-46); `cancel`: ends `check` / `countdown`, or clears `help` (fall_flow.cpp:152-166) | `test`: event `fall` `demo`, or log `# fall test ignored: a fall check is already running`; `cancel`: event `fall_cancel` `hub` or `help_clear` `hub`, or log `# fall cancel: nothing to cancel` (armband_app.cpp:1163-1170) |

Parsing rules (each checked on the simulator; the `demo`, `scn`, `fall` refusals from the code, json_io.cpp:400-431):
- `v` must be the integer `1`. Missing, `"1"`, `1.0` or `2` -> `# bad cmd <name>: v must be 1` (json_io.cpp:338-341).
- Not JSON, not an object, `type` not `cmd`/`env`, `cmd` missing or not a string, or more than 10 nested
  objects/arrays (ArduinoJson limit) -> `# bad cmd: not a JSON command` (json_io.cpp:323-336).
- `vibrate` without a string `pattern` -> `# bad cmd vibrate: vibrate needs a string "pattern"`; an unknown
  pattern -> `# bad vibrate pattern` (json_io.cpp:344-350, armband_app.cpp:1107-1121).
- `cooling` without a bool `on` -> `# bad cmd cooling: on must be true or false`.
- `demo` without a bool `on` -> `# bad cmd demo: demo needs "on": true or false`. A `ttl_s` that is not null and
  not a whole number 60-7200 (`900.0`, `"900"`, `59`) -> `# bad cmd demo: demo ttl_s must be a whole number 60-7200`,
  also with `on:false`.
- `scn` without one of the 4 names -> `# bad cmd scn: scn needs "name": fever, dehydrated, heatstroke or clear`.
- `fall` without `test` / `cancel` -> `# bad cmd fall: fall needs "action": test or cancel`.
- `profile` and `env`: null, wrong types and out-of-range values are ignored silently.
- Unknown command -> `# unknown cmd <name>` (name cut to 15 chars, json_io.h:120).
- `cool` is the robot's command; never send it to a band. Without a bool `on`: `# bad cmd cool: on must be true or
  false`. With `on:true` and no 1-23 char `target`: `# bad cmd cool: cool on:true needs a string "target" of 1-23
  chars`. The hub reads both `# bad cmd cool:` lines as a robot refusing `cool` (hub.py:67, 935-936). Otherwise
  `# unknown cmd cool`.
- `env` counts only if received less than 120 s ago and, on a board with NTP time, only if its `ts` is less than
  120 s from the board's clock (armband_app.cpp:323-332). An old or future `ts` is dropped without a log, so leave
  `ts` out when you test by hand, or use the current epoch ms.
- Extra keys are ignored.

Refusals exist only as `#` logs, so over MQTT a refusal is invisible. The hub counts log lines starting
`# bad cmd`, `# unknown cmd`, `# bad vibrate`, `# cool needs` as refused (hub.py:65, 932-934); `# demo already off`,
`# fall test ignored ...` and `# fall cancel: nothing to cancel` are not refusals. The hub's `POST /api/cmd` refuses
a bad `demo`, `scn` or `fall` itself with HTTP 400 and its own wording (hub.py:283-295, 1806-1808).

## 5. Limits

| Item | Value | Source |
|---|---|---|
| Out line | 1022 bytes of JSON + `\n`; longer is not sent, the board logs `# json overflow` | config.h:776, json_io.cpp:116-127, armband_app.cpp:1187-1193 |
| In line (Serial) | 511 bytes; longer is dropped up to the next newline | config.h:1064, reference/firmware/src/drivers/serial_lines.h:18-35 |
| In payload (MQTT) | under 512 bytes; longer is dropped with a log line | reference/firmware/src/drivers/net_link.cpp:535-538 |
| Nesting | the hub drops a device line with a value deeper than 8 levels | hub.py:118, 319-333 |
| Real sizes | telemetry 522-593 bytes (median 569); in demo mode 597-660; status 308-328; event 92-174; about 300 B/s per band. A `check` with all 9 flags would add about 100 bytes | simulator, port and real-board captures of 2026-12-16 (295 + 158 telemetry, 34 status, 99 events) |
| Real sizes with the light keys | telemetry 587-672 bytes (median 636: +about 60 bytes for `light`, `sun`, `sun_min`, `sun_lim`, `sensors.light`); status 324-333; event 92-183 | 22:27 simulator runs (arm-07, arm-09; 9,000 telemetry each) and the alarm OK port run, 2026-12-16 |

## 6. Delivery over Wi-Fi / MQTT (2026-12-16)

The band publishes to `safedor/v1/<dev>/<type>` on a broker on the hub PC (DATA-CONTRACT.md:5-15; WIFI-RUN.md:1-9).
These are transport rules, not message format, but a reader of MQTT data sees them:

| What | Rule | Source |
|---|---|---|
| Finding the broker | MQTT host `auto`: the band takes the address from a UDP beacon on port 47883, `SAFEFLOW-HUB 1 mqtt=<port> root=safedor/v1`, every 2 s | WIFI-RUN.md:3-9; lib/netcfg/netcfg.h:12-13, 41-43; hub/tools/hub_beacon.py |
| MQTT down | telemetry and status made while MQTT is down are **dropped** (`seq` jumps); events are **held** (up to 8, none older than 10 min) and sent in order after the reconnect with their own `seq` and `ts` | WIFI-RUN.md:95-97; lib/netcfg/netcfg.h:14-17, 35-40; src/drivers/net_link.h:19-29 |
| Repeated events | the band confirms an event by its broker echo (it subscribes to its own `.../event`); an event without echo is sent again, so the same event (same `dev`, `seq`, `ev`, `ts`) can arrive twice. The hub keeps it once (`counts.dup_events`) | WIFI-RUN.md:96-102, 119; src/drivers/net_link.h:16-17, 25-28; hub.py:966-978 |
| Late events | held events are published right after the reconnect, before anything newer; but an event sent again for lack of an echo can come after newer messages, with its older `seq` and `ts` (its first copy was lost). The hub does not move the device's `seq` back for it | src/drivers/net_link.h:22-28; WIFI-RUN.md:96; hub.py:990-997 |
| No NTP on the hotspot | `tsync:false`; the hub stamps held events with their arrival time, so they show up late by the outage length | WIFI-RUN.md:97; hub.py:981-982 |
| Network settings | `net_show`, `wifi_add`, `wifi_del`, `wifi_clear`, `mqtt_set`, `net_reset` are **USB Serial only** (not over MQTT, not hub commands, not in DATA-CONTRACT.md); answers are `# netcfg ...` logs | src/drivers/net_config.h:5-16; lib/netcfg/netcfg.h:10-11, 19-29; src/armband_main.cpp:78-83; WIFI-RUN.md:122 |

`validate.py` reports repeated and late events as notes (never a failure) and does not let them move its `seq` / `ts`
checks back. A capture across an MQTT outage still shows the `seq` gap of the dropped telemetry (WARN) and, if the
outage is longer than 5 s, the 5 s data-gap failure: that is the transport, not the message format.
