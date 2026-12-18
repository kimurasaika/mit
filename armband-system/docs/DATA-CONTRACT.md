# Data contract v1 (firmware <-> hub)

Every device (real ESP32 or PC simulator) speaks the SAME messages. Only the transport differs.

## Transport

| Path | How a message travels | Used for |
|---|---|---|
| Serial / stdout | One JSON object per line (`\n`). Lines starting with `#` are human logs; the hub ignores them. Commands go back as one JSON line on the device's Serial RX / stdin. | USB cable to the PC; the PC simulator (`sim.exe`) |
| MQTT (Wi-Fi) | Same JSON, published to `<root>/<dev>/<type>` | Real boards on Wi-Fi |

- MQTT topic root: `safedor/v1` (config `TOPIC_ROOT`).
- Device -> hub topics: `safedor/v1/<dev>/telemetry`, `safedor/v1/<dev>/motion`, `safedor/v1/<dev>/event`, `safedor/v1/<dev>/status` (status is retained; Last Will = `{"v":1,"type":"status","dev":"<dev>","online":false}` retained).
- Hub -> device topic: `safedor/v1/<dev>/cmd`.
- Hub -> all devices (retained): `safedor/v1/site/env` (site environment, for armbands that have no SHT31 / globe of their own).
- On Serial/stdout a line carries its own `type`, so the hub knows which topic it would have been.

## Common fields

| Field | Type | Meaning |
|---|---|---|
| `v` | int | Contract version, always `1` |
| `type` | string | `telemetry`, `motion`, `event`, `status`, `env`, `cmd` |
| `dev` | string | Device id, e.g. `arm-02`, `arm-03`, `robot-01` |
| `role` | string | `armband` or `robot` (telemetry and status) |
| `seq` | int | Per-device counter for regular reports and events. Motion frames use a separate counter. |
| `ts` | int | Epoch milliseconds. Real board: from NTP when synced. Simulator: simulated clock. |
| `tsync` | bool | `true` if `ts` is real epoch time; `false` if it is uptime ms (no NTP yet). The hub then stamps its own receive time. |

Missing sensor or no trusted value = JSON `null`, never a fake number. Units are fixed: degrees C, %RH, bpm, g, volts, dBm.

## Armband telemetry (every `TELEMETRY_PERIOD_MS`, default 2000 ms)

```json
{"v":1,"type":"telemetry","dev":"arm-02","role":"armband","seq":812,"ts":1797487200000,"tsync":true,
 "hr":112.4,"hr_q":0.82,"hr_ok":true,
 "skin":35.21,
 "core":37.62,"core_var":0.031,
 "psi":4.1,
 "act":0.123,"act_lvl":"moderate","task":"walking","check":[],"acc":[-0.584,0.136,0.812],"pose":"stand","tilt":6,"work_task":null,"pos_moving":null,
 "amb":34.1,"rh":55.2,"hi":41.0,
 "globe":49.5,"wbgt":32.1,"wbgt_src":"local","wbgt_lim":32.0,
 "light":2150,"sun":true,"sun_min":32,"sun_lim":45,
 "risk":"warning","why":["psi","wbgt"],
 "state":"working",
 "cooling":false,
 "bat_v":3.92,"rssi":-61,
 "sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":false,"light":true},
 "demo":null,"fall_st":"none","fall_left_s":null}
```

Same band in demo mode (no PPG, no skin sensor; `fever` scenario; a fall countdown running):

```json
{..., "hr":131.0,"hr_q":1.0,"hr_ok":true,"skin":35.80,"core":38.41,"core_var":0.010,
 "sensors":{"ppg":false,"skin":false,"imu":true,"amb":true,"globe":false},
 "demo":{"left_s":742,"sim":["hr","skin","core"],"scn":["fever"]},
 "fall_st":"countdown","fall_left_s":7}
```

| Field | Meaning |
|---|---|
| `hr` | Heart rate, bpm, median of recent beat intervals. `null` if no pulse found. |
| `hr_q` | Signal quality 0..1 (beat-interval consistency, perfusion, motion). |
| `hr_ok` | `true` when `hr` is trusted (quality above `HR_Q_MIN` and motion low enough). Untrusted HR is still sent but NOT fed to the core-temperature filter. |
| `skin` | Skin temperature from MAX30205. |
| `core` | ESTIMATED core temperature. Not a measurement. Default estimator: heat-balance Kalman filter (work level + WBGT drive the model, trusted HR corrects it; Buller 2013 ECTemp is the fallback when the work level is unknown). See ALGORITHMS.md 4.1. `null` from boot until the first accepted trusted-HR minute (or 10 work minutes with no trusted HR), while the armband is `removed`, and after 10 min with neither trusted HR nor a work level. |
| `core_var` | Kalman variance of `core` (C^2). Grows while HR is untrusted. `null` whenever `core` is `null`. |
| `psi` | Physiological Strain Index 0..10 (Moran 1998) from `core` and `hr` vs the worker's resting baseline. `null` whenever `core` is `null`. |
| `act` | Activity, mean ENMO in g over the last 10 s (from the IMU: MPU6050 or LIS3DH). |
| `arm_motion` | Optional display estimate for Live band. Values are `walking`, `still`, `sit`, `lie`, `moving` (no clear gait), `unknown`, `impact` (checking a shock with little change of arm orientation), or `possible_fall` (advisory only). Null when unavailable. Never used for dispatch. |
| `fall_src` | Optional during a fall flow. One of `tree`, `rule`, `tree+rule`, `demo`, `button`. The authoritative state remains `fall_st`. |
| `act_lvl` | `rest`, `light`, `moderate`, `heavy`. Picks the Thai WBGT limit. |
| `task` | Experimental task label from the SafeFlow task model (teammate's tree, trained on chest data): `still`, `walking`, `fast`, or `null` (unknown, band removed, no IMU, first 4 s, or arm raised overhead, where the model is not trusted on the upper arm). Display only: never used by `risk`. Added 2026-12-16. |
| `check` | Sensor sanity flags from the SafeFlow sensor check, as an array of names (`[]` = all fine): `hr_range`, `hr_spike`, `hr_stuck`, `skin_range`, `skin_spike`, `skin_stuck`, `air_range`, `air_spike`, `imu_stuck` (raw IMU samples identical for 60 s). Real sensor values only, never the demo virtual worker. Report only: never changes `hr`, `skin` or `risk`. Added 2026-12-16. |
| `acc` | Accelerometer `[x, y, z]` in g, 3 decimals: the mean of the IMU samples since the last telemetry (about 2 s; sensor axes, not calibrated). A summary, not the raw sample stream. For a live check of the IMU and the band's orientation; still sent while `removed`. `null` when no IMU sample arrived in that period. Added 2026-12-16; receivers that do not know it ignore it. |
| `pose` | Body posture from the upper-arm gravity direction, matched to the wearer's own calibrated references (`calib` command, ALGORITHMS.md section 17): `stand`, `sit`, `lie`, or `unknown` (the arm points far from every stored reference, e.g. raised overhead, or the filter has no samples yet). `null` while nothing is calibrated (kit band builds: the built-in references of the kit band instead, ALGORITHMS.md section 17), while `removed`, and without a working IMU. Uses only the references that were captured (stand alone gives `stand` / `unknown`). Changes only after the new posture held 2 s. Display and hint only: never used by `risk` or the fall flow. Added 2026-12-17. |
| `tilt` | Whole degrees between the arm's gravity direction now and the calibrated `stand` reference (0 = as when standing, ~90 = arm horizontal / lying). Moves in steps of more than 3 deg (no jitter). `null` without a `stand` calibration (kit band builds: the built-in stand reference while no pose is calibrated), while `removed`, and without a working IMU. Added 2026-12-17. |
| `work_task` | Rule-based site task from the upper-arm IMU (ALGORITHMS.md section 18): `hammer` (repeated strikes: a strong, fast 1.6-3.6 Hz arm rhythm) or `carry` (walking with the upper arm held forward 15-75 deg from the calibrated `stand` reference and little arm swing; needs that calibration, or on the kit band the built-in stand reference while no pose is calibrated). `null` = neither, or while `removed`, without a working IMU, in the first 4 s. Reported after 2 s, dropped 3 s after it stops. While `carry`, `pose` says `stand` (walking with a box holds the arm like sitting). Estimates: tune with `imu_rec` recordings. Display only: never used by `risk`. Added 2026-12-17. |
| `pos_moving` | `true` = the tag position (`pos` from one pole or the map) says the wearer walked somewhere in the last 10 s (median position spread >= 1.5 m), `false` = stayed, `null` = no `pos` for 4 s (or never). While `true`, `work_task` is never `hammer` (ALGORITHMS.md section 18). Coordinates and distance never appear in telemetry. Added 2026-12-17. |
| `amb`, `rh` | Air temperature and humidity (SHT31 or DHT20). Own sensor, else site env, else `null`. |
| `hi` | Heat index (NWS Rothfusz), degrees C. |
| `globe` | Black-globe temperature (DS18B20 in the black ball). |
| `wbgt` | ESTIMATED outdoor WBGT = 0.7 Tnwb + 0.2 Tg + 0.1 Ta (no wind sensor; see ALGORITHMS.md). |
| `wbgt_src` | `local` (own sensors), `site` (from `safedor/v1/site/env`), `none`. |
| `wbgt_lim` | Thai limit for the current work level: light 34, moderate 32, heavy 30 (rest uses 34). |
| `light` | Grove light sensor: median of the last 9 one-second readings, **relative** mV at the ADC pin (brighter = higher; not lux; saturates near 2,200 mV in direct sun). `null` without a light sensor, before the first reading and while `removed`. Added 2026-12-16. |
| `sun` | `true` = the light sensor sees sun now (`light` >= `SUN_MV_ON`, stays true down to `SUN_MV_OFF`), `false` = shade. `null` when `light` is `null`. Added 2026-12-16. |
| `sun_min` | Minutes in hot sun since the last break: counts a minute with >= 50 % sun seconds and heat index >= 33 C (or no heat index); 15 shade minutes in a row reset it to 0. `null` without a light sensor. Drives the reason `sun` (ALGORITHMS.md section 16). Added 2026-12-16. |
| `sun_lim` | The `sun_min` value at which the worker must go to the shade (warning), for the current work level and heat index: 60 / 45 / 30 / 20 min (ALGORITHMS.md section 16). `sun_lim - sun_min` = minutes left. `null` without a light sensor. Added 2026-12-16. |
| `risk` | `ok`, `caution`, `warning`, `danger`. |
| `why` | Reasons for the current risk level, from: `psi`, `core`, `hr`, `wbgt`, `hi`, `skin`, `sun`. Empty array when `ok`. Body reasons = `psi`, `core`, `hr`, `skin`; they are dropped at once when the armband is removed. `wbgt` also covers the firmware's 1-h workload rule. `sun` = too long in hot sun without a shade break (light sensor; caution, then warning = "go to the shade"; added 2026-12-16). Only body reasons reach `danger`. |
| `state` | `worn` (just put on / not enough data), `working`, `resting`, `removed`. |
| `cooling` | `true` while the hub says the robot is cooling this worker. |
| `bat_v` | Battery voltage (needs the battery divider: XIAO C3 on D1/A1 = GPIO3, never A0; S3 on A0), else `null`. |
| `rssi` | Wi-Fi RSSI dBm, else `null` (simulator: `null`). |
| `sensors` | Which sensors answered at boot = hardware present. Demo mode never changes them: simulated values are listed in `demo.sim`. `light` (armband, added 2026-12-16) = a light sensor pin is configured (`PIN_LIGHT_ADC`): an analog input cannot tell whether a sensor is plugged in. |
| `demo` | `null` when demo mode is off. Else `{"left_s": int, "sim": [...], "scn": [...]}`: `left_s` = seconds until demo mode turns itself off; `sim` = which fields come from the virtual worker, a subset of `"hr"`, `"skin"`, `"core"` in that order (`hr` only without a PPG, `skin` only without a skin sensor, `core` always: the estimator steps once a minute and cannot follow a 1-min demo); `scn` = active scenarios in the order they were added (`fever`, `dehydrated`, `heatstroke`). Added 2026-12-16. |
| `fall_st` | Fall flow state: `none`, `check` (fall candidate, waiting to see if the worker moves), `countdown` (beeping + vibrating, button cancels), `help` (help alert raised, repeating alarm). Always present. Added 2026-12-16. |
| `fall_left_s` | Seconds left in `check` or `countdown`; `null` in `none` and `help`. |

BLE beacon (kit band `armband_kit`, experiment, added 2026-12-17): non-connectable BLE advertising every 100 ms, name `SF-<dev>`, manufacturer data `FF FF 53 46 01 <tx dBm int8>` (company 0xFFFF, "SF", version 1). It carries no sensor data; a scanner uses only its RSSI for distance (`hub/tools/ble_range.py`).

Privacy rule: the raw PPG and raw IMU sample streams never leave the device in normal mode; from the IMU only `act`, `act_lvl`, the 2 s and optional 250 ms means `acc` and the labels `arm_motion`, `task`, `pose`, `tilt`, `work_task` are sent. The one exception is the `imu_rec` command (tuning only): it writes the raw IMU samples as USB Serial log lines, never to MQTT, and stops by itself. The band keeps incoming `pos` coordinates or distance in RAM for 10 s for the hammer check. Only `pos_moving` appears in telemetry. The optional BLE map runs separately from the hub. Location, trail and dwell live in session memory. Only explicit `--publish` writes a current snapshot, without trail or dwell. No productivity score.

## Optional Live band motion stream

The kit sends a non-retained `motion` frame every 250 ms after the first full report when the IMU is fitted.
The frame includes `dev`, a separate `seq`, `ts`, `tsync` and `base_seq` (the latest telemetry sequence),
plus the short-window mean `acc`, `arm_motion`, `pose`, `tilt`, `task`, `work_task`, `pos_moving`,
`state`, `fall_st`, `fall_src` and optional `fall_left_s`. With demo mode off, newer firmware can
include `vitals` (`hr`, `hr_ok`, `hr_q`, `skin`) once between full reports, about one second after the last report.
A missing reading stays null. Firmware without this extension still works.

Only clients opting in via `/api/stream?motion=1` receive these frames. The hub drops duplicate and
outdated frames. It never stores them, refreshes the full report age, or uses them for dispatch.
If motion stops, the Live band page falls back to full reports. See [motion tests](../../judge-view/tests/MOTION.md).

## Robot telemetry (every 2000 ms)

```json
{"v":1,"type":"telemetry","dev":"robot-01","role":"robot","seq":40,"ts":1797487200000,"tsync":true,
 "amb":34.0,"rh":56.0,"hi":41.2,"globe":50.1,"wbgt":32.3,
 "mode":"cooling","target":"arm-02","fan":100,
 "bat_v":null,"rssi":-58,
 "sensors":{"amb":true,"globe":true}}
```

`mode`: `idle`, `going`, `cooling`, `returning`. `target`: armband id or `null`. `fan`: 0..100 %.

## Event (sent once, when something changes)

```json
{"v":1,"type":"event","dev":"arm-02","seq":813,"ts":1797487202000,"tsync":true,
 "ev":"risk_change","risk":"danger","prev":"warning","detail":"psi 7.2 core 38.6"}
```

`ev` values:

| `ev` | When |
|---|---|
| `boot` | Device started (`detail` = firmware version + sensors) |
| `risk_change` | `risk` changed (has `risk`, `prev`) |
| `removed` / `worn` | Armband taken off / put back on |
| `rest_start` / `rest_end` | Worker started / ended a rest (low motion >= 2 min) |
| `sun_break` | Hot-sun minutes reached the warning limit for the work level: the worker should go to the shade. `detail` = `sun <min> min hi <heat index or null> <work level>` (e.g. `sun 45 min hi 38.2 moderate`). Once per sun streak. Light sensor only. Added 2026-12-16. |
| `sun_reset` | 15 shade minutes in a row cleared the hot-sun minutes (a break). `detail` = `shade 15 min after sun <min> min`. Added 2026-12-16. |
| `fall` | Fall candidate: the fall flow starts its still check. `detail` = source: `tree` (Korn's decision tree on the 25 Hz IMU window), `rule` (free fall, then impact, then stillness), `tree+rule` (both saw the same impact), `demo` (`fall` `test` command). Not sent for `FALL_GATE_AFTER_BOOT_MS` after boot, `FALL_GATE_AFTER_WORN_MS` after `worn`, or while `removed`. |
| `fall_cancel` | Fall candidate cancelled. `detail` = `moved` (worker moved: 1-s SD of \|a\| > 0.30 g for >= 2 s during the check), `button` (short press during check or countdown), `hub` (`fall` `cancel` command) |
| `help` | Countdown ran out without a cancel: the worker needs help. `detail` = the fall's source (`tree`, `rule`, `tree+rule`, `demo`) |
| `help_clear` | Help cleared. `detail` = `button` (long press >= 3 s) or `hub` (`fall` `cancel` command) |
| `demo` | Demo mode changed. `detail` = `on <ttl> s` (e.g. `on 900 s`; also sent when `on` renews the time), `off hub`, `off timeout` |
| `scn` | Demo scenario added (`detail` = `fever`, `dehydrated`, `heatstroke`) or all removed (`detail` = `clear`) |
| `vibrate` | Device alerted (`detail` = pattern). Sent when the band has a vibration motor or a buzzer: risk patterns also sound on the buzzer (`BUZZER_RISK_ALERTS`). |
| `alarm_ack` | The wearer pressed OK (short click on the band button, no fall flow running) on a `vibrate` alarm (risk alert or hub `vibrate` command) while it sounded or up to 3 s after: the pattern stopped. `detail` = pattern (`caution`, `warning`, `danger`, `test`). Risk alerts of the same or a lower level stay quiet 5 min (then a muted `warning` / `danger` repeat sounds again if the risk is still there; `caution` never repeats). Hub `vibrate` commands of the same or a lower level stay quiet 30 s after a `caution` / `warning` OK and 5 s after a `danger` OK (proximity STOP: silent at most ~9 s with its ~4 s re-send) (not played, no `vibrate` event: logged `# vibrate <pattern> muted`); a higher level sounds at once. An OK ends when the band is removed. Fall `help` is not cleared by it (only the >= 3 s hold). Added 2026-12-16. |
| `calib` | Calibration answer (armband; `calib` command or the button wizard). `detail` = `<item> <result>`: `stand start 5 s` (capture running, N = its length), `stand ok 5.0 s`, `sit ok 5.0 s 34 deg from stand` (+ ` close to <pose> N deg` when two poses are within 12 deg), `rest_hr ok 64 bpm 52/60 s` (median trusted HR, trusted seconds / seconds), `shade ok 600 mV`, `sun ok 2000 mV on 1440 off 1160` (+ the new sun thresholds once both are stored), `<item> fail <reason>`, `clear ok`, `show stand sit lie` / `show none`, `wizard start`, `wizard done`, `wizard abort <button / hub / fall / removed>`, `wizard fail <item> <reason>` (a step failed 3 times) or `wizard fail <reason>` (did not start). Reasons: `moving` (not still: \|a\| SD over 0.05 g or the direction drifted over 10 deg), `bad g` (\|a\| outside 0.75..1.25 g), `no imu`, `busy` (a capture or the wizard runs), `fall` (fall flow running), `removed`, `cancel`, `no light`, `close to shade N mV` / `close to sun N mV` (less than 200 mV apart), `no ppg`, `no hr n/N s` (under 15 trusted seconds), `hr range N bpm` (outside 30..120). ` unsaved` at the end = not written to flash (kept until reboot). Added 2026-12-17. |
| `imu_rec` | Raw IMU recording changed (`imu_rec` command). `detail` = `on <ttl> s`, `off hub`, `off timeout`. Added 2026-12-17. |
| `robot_mode` | Robot mode changed (has `mode`, `target`) |

## Status (at boot, then every 30 s; retained on MQTT)

```json
{"v":1,"type":"status","dev":"arm-02","role":"armband","fw":"0.1.0","online":true,"uptime_s":3600,
 "sensors":{"ppg":true,"skin":true,"imu":true,"amb":true,"globe":false,"light":true},"bat_v":3.92,"rssi":-61,"ip":"192.168.1.23","sim":false,
 "io":{"vib":true,"buzzer":true,"button":true,"oled":true},"calib":["stand","sit","lie"]}
```

`calib` (armband only, added 2026-12-17): the calibration items stored on the band, in this order: `stand`, `sit`, `lie`, `rest_hr`, `shade`, `sun`. `[]` = nothing stored (telemetry `pose` is `null`). Also sent at once after every capture, `clear` and `show`. Kept in flash (ESP32 `Preferences` namespace `safeflow_cal`), so it survives a reboot and a re-flash of the same partition layout.

`io` (armband only, added 2026-12-16): user-interface parts, `true` = fitted / found. `vib` = vibration motor pin set; `buzzer` = passive buzzer pin set (`PIN_BUZZER`); `button` = button pin set (`PIN_BUTTON`); `oled` = SSD1306 answered on I2C 0x3C at boot. Simulator: `buzzer` and `button` true (virtual; the simulated worker presses the button, ALGORITHMS.md 15), `oled` false.

## Site environment (hub -> all, retained)

```json
{"v":1,"type":"env","src":"robot-01","ts":1797487200000,"amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}
```

An armband uses site env only for fields its own sensors do not have, and only if `ts` is less than 120 s old.

## Commands (hub -> device)

All commands: `{"v":1,"type":"cmd","cmd":"<name>", ...}`. Parsing is strict: a command without `"v":1` or with a wrong field type is refused and the device logs `# bad cmd <name>: <reason>`. Unknown commands are ignored with `# unknown cmd`.

| `cmd` | Extra fields | Target | Effect |
|---|---|---|---|
| `vibrate` | `pattern`: `caution`, `warning`, `danger`, `test` | armband | Play the pattern now |
| `profile` | `hr_rest` (bpm), `age` (years), `work` (`auto`, `light`, `moderate`, `heavy`) | armband | Personal baseline; `work` overrides the IMU work level |
| `cooling` | `on` (bool) | armband | Hub tells the armband the robot is cooling it. Real board: only sets the `cooling` flag. Simulator: also cools the virtual body. |
| `cool` | `target` (dev id, string of 1-23 bytes), `on` (bool) | robot | Go to the worker and cool (`on:true`, `target` required) or stop and return (`on:false`). A new `target` while cooling re-targets the robot (no stop in between). |
| `env` | same fields as Site environment | armband | Same as the retained `site/env` message (used on Serial/stdin, where there is no MQTT) |
| `ping` | — | any | Device answers with a `status` message |
| `demo` | `on` (bool, required), `ttl_s` (optional whole number 60..7200, default 900) | armband | `on:true` starts demo mode (or renews its time; scenarios are kept): the virtual worker fills the fields the band cannot measure (see `demo` in telemetry). `on:false` turns it off and removes all scenarios. Demo mode also ends by itself after `ttl_s`. |
| `scn` | `name`: `fever`, `dehydrated`, `heatstroke`, `clear` | armband | Add a scenario to the virtual worker (several may be active; adding one twice is a no-op); `clear` removes all. Turns demo mode on (default `ttl_s`) if it is off. Heavy work = `profile` `work:"heavy"`, not a scenario. |
| `fall` | `action`: `test`, `cancel` | armband | `test` starts the fall flow now with source `demo` (ignored while a flow is running). `cancel` cancels a `check` / `countdown` (`fall_cancel` `hub`) or clears `help` (`help_clear` `hub`). |
| `calib` | `pose` (required): `stand`, `sit`, `lie`, `rest_hr`, `shade`, `sun`, `clear`, `show`, `wizard`, `cancel` | armband | Calibration (docs/CALIBRATION.md, ALGORITHMS.md section 17). `stand` / `sit` / `lie`: hold the posture still, the band averages the gravity vector for 5 s and stores it as that posture's reference. `rest_hr`: sit still 60 s, the median trusted HR becomes the resting HR (like `profile` `hr_rest`; a later `profile` `hr_rest` wins). `shade` / `sun`: 5 s median of the light sensor; with both stored the sun thresholds become shade + 60 % / 40 % of the gap. `clear` erases all (back to compiled defaults, `pose` null). `show` answers `show <items>` and logs the stored values. `wizard` runs stand, sit, lie in a row on the band (OLED prompts, 6 s to get ready, 2 retries per step; same as a 6 s button hold). `cancel` stops a capture or the wizard. Answer: `calib` events; refused when a capture runs, during a fall flow, while `removed`, or without the sensor. Added 2026-12-17. |
| `imu_rec` | `on` (bool, required), `ttl_s` (optional whole number 10..3600, default 600) | armband | Tuning the work-task rules: `on:true` writes every calibrated 25 Hz IMU sample as a USB Serial log line `# imu <ms> <x> <y> <z>` (mg) and one `# wt <ms> <raw task> <held task> r <range g> j <jerk g> d <dyn g> s <step ac> <step Hz> a <arm ac> <arm Hz> w <swing deg> t <tilt deg or -> g <gait index> m <tag moving 1/0/-1>` line per judged window. Log lines never go to MQTT. `on:true` again renews `ttl_s`; it stops by itself after `ttl_s` or with `on:false`. `hub/tools/imu_record.py` records and labels it (the hub must not hold the port; a hub that does reads the lines but does not keep them). Refused without an IMU (`# imu_rec: no IMU on this band`). Added 2026-12-17. |
| `pos` | `d` (0..200 m) or both `x` and `y` (-500..500 m each) | armband | A complete coordinate pair takes precedence. A malformed or partial pair is refused. The map includes `d` for older firmware. A single pole sends just `d`. Sent directly over MQTT at 1 Hz, QoS 0. The band logs only changes between moving, staying and unknown. |

### Demo mode (virtual worker)

For demos and tests on a band without PPG or skin sensor. Only the armband firmware runs it; the hub only sends the commands.

- The virtual worker is the simulator's simple body (`lib/core/simple_body.h`, the same constants as `--body simple`): core temperature follows a steady state set by the work level and WBGT; HR = resting HR + a work term + the ECTemp HR(core) slope; skin from air, globe and core.
- Inputs: the band's real work level (`act_lvl`, or the `profile` `work` override), real `amb` / `rh` (else 30 C / 60 %), `cooling`, `hr_rest` and `age` from `profile`.
- Scenarios: `fever` = +1.0 C core, HR follows; `dehydrated` = HR +20 bpm and +0.3 C core; `heatstroke` = core toward 40.5 C within about a minute.
- Simulated values go through the normal risk engine and alert policy: the same `risk_change`, `vibrate` events, motor and buzzer patterns as real data. A real sensor is never replaced (`hr` is simulated only without a PPG, `skin` only without a skin sensor). Virtual HR is not fed to the core estimator.
- Demo off (`demo` `on:false` or the `ttl_s` timeout): every field goes back to real data or `null`, and the risk engine restarts from real data (a `risk_change` to `ok` with `detail` `demo off` if the level was above `ok`).
- Fall flow timers: demo on = 5 s check + 10 s countdown; demo off = 15 s check + 30 s countdown.

## Simulator only: `_truth`

With `--truth`, the PC simulator adds the simulated true values to each armband telemetry line. They are for
validation only (accuracy numbers, the hub's cooling check). Real boards never send them; the dashboard never
shows them as measurements.

```json
"_truth":{"hr":131.2,"core":38.21,"skin":36.40,"water_loss_pct":1.35,"co_lmin":12.80,"hr_capped":false}
```

`water_loss_pct` (body water deficit, % of body mass), `co_lmin` (cardiac output, L/min) and `hr_capped` (HR demand
above 208 - 0.7 x age) come from the JOS-3 body; with `--body simple` they are `null`, `null`, `false`.

## Hub events (hub -> dashboard and database)

The hub stores its own decisions as `event` messages with `"dev":"hub"`: `dispatch`, `release`, `release_held`,
`preempt`, `manual_dispatch`, `manual_stop`, `dispatch_adopt`, the alerts `target_offline`, `robot_offline`,
`env_stale`, `cmd_refused`, `robot_not_arrived`, `data_missing` (with `alert_clear`), and the advisory
`heat_advisory` (with `advisory_clear`). They never go to devices. Fields and rules: HUB.md section 5.
