# Contract vs code (for the DATA-CONTRACT owner)

`DC` = [reference/docs/DATA-CONTRACT.md](../reference/docs/DATA-CONTRACT.md) (v1, the copy with `task`, `check`,
`acc`, demo mode, the fall flow, status `io`, and since the 22:24 snapshot the light sensor fields and `alarm_ack`). Code paths are under `reference/` (pinned copy,
[SNAPSHOT.md](../reference/SNAPSHOT.md)): firmware files under `reference/firmware/lib/core/` unless a path says
otherwise, `hub.py` = `reference/hub/hub.py`. Nothing here is fixed in `armband-system/`; this package follows the
code column and marks DC-only shapes as SHOULD or MUST as listed in README section 6. Rows 17-28, 37 and 38 are hub
behaviour: a board builder cannot act on them. Re-compared on 2026-12-16 after the new firmware fields.

**Owner's answer (armband-system session, 2026-12-16):** the code is right in every row; DATA-CONTRACT.md is behind.
Rows 1-16 and 30: follow the firmware. Rows 17-28: follow hub.py as it behaves now. Rows 7 (a fitted sensor that goes
stale sends null, never site values) and 21 (liveness counts only telemetry and events) are intended. The three
`fake_device.py` differences (status without `ts`/`tsync`, risk_change detail without `why`, boot detail with commas)
are not intended: it is an older simulator; follow the firmware (the hub accepts both). DATA-CONTRACT.md and
fake_device.py stay as they are until the owner changes them.
Rows 31-39 are new (fields added 2026-12-16) and have no owner answer yet; this package follows the code there too.
Rows 40-52 are new with the 22:24 snapshot (light sensor, alarm OK, Wi-Fi run); no owner answer yet. Rows 13, 26
and 39 were rewritten for the same snapshot (the old text is in the previous zip).

| # | DC says | Code does | Where |
|---|---|---|---|
| 1 | Status example has no `seq`, `ts`, `tsync` (DC:139-143) | Firmware sends them after `role`. Hub ignores status `ts`; `HUB.md:95` and `fake_device.py` follow the old example. Package: SHOULD. | `json_io.cpp:288-290`, `hub.py:981-989` |
| 2 | `risk_change` detail `"psi 7.2 core 38.6"` (DC:113-114) | adds ` why <list\|->`; prints `null` for missing numbers; `demo off` when demo mode ends (row 36). Nothing in the hub parses `detail`. Package: SHOULD. | `armband_app.cpp:568-582, 944-952` |
| 3 | `# unknown cmd` (DC:157) | `# unknown cmd <name>`, name cut to 15 chars | `armband_app.cpp:1171-1173`, `json_io.h:120` |
| 4 | Wrong field type is refused (DC:157) | Refused: `v`, `cmd`, `vibrate.pattern`, `cooling.on` (robot `cool.on`/`target`), `demo.on`, `demo.ttl_s`, `scn.name`, `fall.action`. `profile`/`env` null, wrong types or ranges are ignored silently; unknown pattern gives `# bad vibrate pattern`; bad JSON or more than 10 nested containers gives `# bad cmd: not a JSON command` | `json_io.cpp:318-436`, `armband_app.cpp:1101-1125` |
| 5 | `cooling` on a real board only sets the flag (DC:163) | also slows danger repeats to 180 s and changes the core filter; never times out | `armband_app.cpp:501, 584`, `config.h:717` |
| 6 | `psi` null whenever `core` is null (DC:69) | also null when removed or no trusted HR in the last 60 s | `armband_app.cpp:480-487`, `config.h:163` |
| 7 | `amb`/`rh`: own sensor, else site (DC:75) | decided by what answered at boot: a fitted sensor that goes stale sends null, never site; site `hi` only without own air sensor | `armband_app.cpp:334-355` |
| 8 | `wbgt_src` `local` = own sensors (DC:79) | `local` only if every input is own; any site input gives `site` | `armband_app.cpp:339-353, 371-379` |
| 9 | `wbgt` formula with Tg (DC:78) | uses the ball reading converted to a 150 mm globe; `globe` stays the raw ball. With site amb/rh/globe the band recomputes `wbgt`/`hi` (site 32.3 -> band 37.7 in a simulator run). Globe warm-up only logged. | `armband_app.cpp:354-370` |
| 10 | `wbgt_lim` per work level (DC:80) | 32 when the level is unknown, never null; keeps the last worn level while removed | `armband_app.cpp:424-428, 488` |
| 11 | Examples show `32.0`, `41.0`, `1.0`, `0.010` (DC:41-42, 55) | prints `32`, `41`, `1`, `0.01` | `json_io.cpp:77-88` |
| 12 | Status at boot, then every 30 s (DC:137) | also on every `ping` and MQTT reconnect | `armband_app.cpp:1151-1153`, `src/armband_main.cpp:152` |
| 13 | Same messages on every transport (DC:3) | MQTT down (also at boot, before the first connect): telemetry and status are **dropped**; events are **held** (up to 8, none older than 10 min) and published in order after the reconnect with their own `seq` / `ts`; an event the broker did not echo back is sent again (a possible duplicate). So an MQTT stream has `seq` gaps and late or repeated events that a Serial stream never has. Not in DC. [from the code and WIFI-RUN.md; not observed in a capture here] | `armband_app.cpp:163-164`, `src/drivers/net_link.cpp:52-64, 162-195, 226-257, 550-556`, `lib/netcfg/netcfg.h:14-17, 35-40`, `WIFI-RUN.md:95-102` |
| 14 | Site env used if `ts` < 120 s old (DC:153) | also needs receipt < 120 s ago; checks `ts` only with NTP; rejects `ts` >= 120 s in the future; needs `"v":1`; drops silently | `armband_app.cpp:323-332`, `json_io.cpp:338-341` |
| 15 | `hr` null if no pulse (DC:63); `hr_ok` above `HR_Q_MIN` (DC:65) | null in 5 cases (MESSAGES.md); `hr_q` never null; `hr_ok` uses `>= 0.6` | `ppg_hr.cpp:193-204, 290-313` |
| 16 | `act_lvl` from activity (DC:71) | 60 s mean; follows the hub `profile.work` override | `config.h:173`, `armband_app.cpp:424-433` |
| 17 | `type` list includes `env`, `cmd` (DC:23) | a device line with these types is counted bad by the hub | `hub.py:951-955` |
| 18 | `#` lines: the hub ignores them (DC:9) | hub counts them, keeps the last 20 per device (5 in `/api/state`), and refusal prefixes feed `cmd_rejected` and end a robot job after 3 | `hub.py:65, 100, 923-937, 1899` |
| 19 | `v` always 1 (DC:22) | hub accepts `1.0`; firmware command parser refuses it | `hub.py:945-949`, `json_io.cpp:338-341` |
| 20 | `tsync` defined (DC:28), missing case not | hub treats missing or non-bool `tsync` as synced | `hub.py:981-984` |
| 21 | Status = alive (DC:137, 13) | hub liveness uses only telemetry and events; a board sending only status shows offline after 10 s | `hub.py:87, 1004-1006, 1894` |
| 22 | `role` "telemetry and status" (DC:25) | effectively required: without it no policy, no site env, no dashboard card | `hub.py:905, 979-980, 1018, 1130` |
| 23 | Enum lists (DC:61-135) | hub enforces only `risk`, `prev`, `mode`, `role`, `fall_st`; any string passes for `act_lvl`, `wbgt_src`, `state`, `ev`, `why`, `detail`; `task` and `check` are not checked at all (row 37) | `hub.py:363-414` |
| 24 | Device id examples (DC:24) | hub accepts any non-empty `dev`, even `"hub"` or > 23 bytes; firmware needs the `arm-` prefix | `hub.py:952-955`, `src/drivers/device_id.cpp:15-29` |
| 25 | Missing = null, never a fake number (DC:30) | hub accepts `NaN`/`Infinity`/`1e999` tokens and turns them into null | `hub.py:319-355` |
| 26 | `seq` +1 per message (DC:26) | the hub now drops a repeated event (same `dev` + `seq` + `ev` + `ts`, last 256 per device, `counts.dup_events`) and does not let a late event (older `seq`) move the device's `seq` back; telemetry / status duplicates are kept, and a reboot (lower `seq`) is not detected. Not in DC | `hub.py:966-978, 990-997`; `WIFI-RUN.md:119` |
| 27 | Parsing is strict (DC:157) | hub `/api/cmd` does not check `env`/`ping` fields or the 511-byte device limit (accepts up to 16 KB) and forwards unknown keys; it refuses bad `demo`/`scn`/`fall` with its own wording, not the firmware's (e.g. `demo ttl_s must be a whole number of seconds, 60-7200` vs `demo ttl_s must be a whole number 60-7200`) | `hub.py:255-296, 1792-1808, 2013`; `json_io.cpp:400-431` |
| 28 | `prev` is a risk level (DC:114) | hub event `preempt` puts a device id in `prev` (hub internal) | `hub.py:1712` |
| 29 | Not stated in DC | QoS, line limits, nesting limits (device line 8 levels at the hub, command 10 containers in the firmware), `detail` omitted (not null), `why` may hold latched or caution-level reasons during the 120 s fall hold, fall gating, Serial-only `tsync:false`, `seq` restart at boot, device id rules, 10 s offline rule; `demo` `on:false` while off logs `# demo already off` and sends no event; `fall` `test` during a flow and `fall` `cancel` with no flow only log | README, MESSAGES.md; `armband_app.cpp:932-934, 1163-1170` |
| 30 | Sensors: "MPU6050 or LIS3DH", "SHT31 or DHT20" (DC:70, 75; this part is now in DC) | whichever answers first, also at the fallback addresses (MPU6050 0x69, LIS3DH 0x18, SHT31 0x45); DHT20 range -40..85 °C. Not in DC: `PIN_LIGHT_ADC` on the motor pin runs without a vibrator (`io.vib` false; `vibrate` events only from a buzzer) | `sensor_pick.h`, `config.h:875-885, 922-923`, `src/armband_main.cpp:70-73, 88, 118` |
| 31 | `scn`: "adding one twice is a no-op" (DC:168) | the list is unchanged, but the `scn` event is sent again | `armband_app.cpp:955-962` |
| 32 | `fall` "Not sent ... while `removed`" or in the gate (DC:127) | true for IMU candidates; `fall` `test` (`demo`) starts the flow also while removed or in the gate | `fall_flow.h:45-46`, `armband_app.cpp:1163-1165` |
| 33 | `task` `null` cases (DC:72) | also null while the IMU is stale, and for 4 s after `worn` or after a stale IMU comes back (window restarted) | `armband_app.cpp:116, 300, 449, 1274` |
| 34 | `demo` `ttl_s` optional (DC:167) | a `ttl_s` that is not null is checked with `on:false` too: `{"on":false,"ttl_s":30}` is refused | `json_io.cpp:405-411` |
| 35 | `acc` "Added 2026-12-16; receivers that do not know it ignore it" (DC:74) | always sent by this firmware (`null` without IMU samples). Package: kept optional, so the earlier `acc`-less builds keep their own result; open question for the owner whether to make it MUST | `json_io.cpp:178-183` |
| 36 | Demo off: `risk_change` to `ok` `demo off` (DC:179) | as stated; also `psi` null until the next tick and alerts reset. `core_var` in demo mode is a fixed 0.01 (DC:55 shows `0.010`) | `armband_app.cpp:929-953, 612-615`, `virtual_worker.h:69` |
| 37 | `task`, `check` are telemetry fields (DC:72-73) | hub: not normalized, not SQLite columns, not shown on the dashboard; kept only in `raw` and `/api/state`. `HUB.md:319` lists `acc`, `demo`, `fall_st`, `fall_left_s` as the fields without a column but not `task`, `check`. **Owner's answer (2026-12-16): by design**, same as `acc` | `hub.py:128-144, 363-414` |
| 38 | Hub events list (DC:197-200) | hub also raises the alert `fall_help` (on `help` or `fall_st` `help`; cleared by `help_clear`, `fall_cancel` or another `fall_st`); HUB.md:440-443 has it, DC does not | `hub.py:1103-1123` |
| 39 | `io.vib` = "vibration motor pin set" (DC:145) | `true` whenever a motor driver is passed; on ESP32 false only with `PIN_LIGHT_ADC` on the motor pin. The real board (arm-fab0) reported `vib:false` with `buzzer`, `button`, `oled` true; **Owner's answer (2026-12-16): by design**: arm-fab0 is built with `-DPIN_VIBRATOR=1 -DPIN_LIGHT_ADC=1` (light sensor on D0), so the motor is off; flags verified by the owner. **Update (22:24 snapshot):** WIRING.md now puts the light sensor on A0 (GPIO1) and the motor on D7 (GPIO44), `-DPIN_VIBRATOR=44 -DPIN_FAN_PWM=44 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1`, so a kit band can have both. Which wiring arm-fab0 runs now is **not verified**: the read-only window of 22:26-22:28 saw it offline, so no live status (`io`) was captured | `armband_app.cpp:1298`, `src/armband_main.cpp:70-73, 118`, `WIRING.md:54-59`, `config.h:913-924` |
| 40 | `light`, `sun`, `sun_min`, `sun_lim`, `sensors.light` (DC:81-84, 91): no word on whether the keys are always present | the reference firmware always sends all five (null without a sensor). Package: **optional**, like `acc` (row 35): the earlier builds and the arm-fab0 capture lack some of them, the hub stores a missing key as null. Open question: make them MUST? | `json_io.cpp:191-206, 221`; `hub.py:135-136` |
| 41 | `sun_lim` is a telemetry field (DC:84) | arm-fab0 at 21:32 sent `light`, `sun`, `sun_min`, `sensors.light` but **no `sun_lim`**: its build is older than the 22:24 reference. The validator prints a note, never a failure | `examples/from-board/capture-esp32s3-wifi.jsonl`; `json_io.cpp:203-206` |
| 42 | `light` / `sun` null "while `removed`" (DC:81-82) | as stated; but `sun_min` and `sun_lim` stay numbers while removed (DC:83-84 say only "null without a light sensor", consistent), and the 9-second median ring is not cleared, so the first `light` values after `worn` may still include readings from before removal [from the code] | `armband_app.cpp:1244-1251`; `sun_exposure.cpp:62-68` |
| 43 | `sun_break` detail `... <work level>` (DC:125) | prints `unknown` when no work level is known yet (no IMU minute, no `profile.work`); `rest` can appear too (DC's table lists rest with light). `hi` is the mean heat index of the last counted sun minute, `null` when that minute had none | `armband_app.cpp:781-790`; `sun_exposure.cpp:91-95` |
| 44 | `sun_reset` detail `shade 15 min after sun <min> min` (DC:126) | prints `SUN_RESET_SHADE_MIN` (15 by default, a build flag); sent only when `sun_min` was > 0. Package: SHOULD pattern `shade <n> min after sun <m> min`, m >= 1 | `armband_app.cpp:791-795`; `sun_exposure.cpp:96-103`; `config.h:656-658` |
| 45 | `sun_break` "once per sun streak" (DC:125) | as stated: the edge is kept until `sun_min` goes back to 0; a work level going up and down does not repeat it. A break that happens before the edge is read cancels the edge (no `sun_break` for that streak) | `sun_exposure.cpp:98-103, 109-119` |
| 46 | `sun` = light >= `SUN_MV_ON` (DC:82) | hysteresis: once bright, stays bright down to `SUN_MV_OFF` 1700; both are site-tuned build flags, and the value is relative mV (not lux). A bright lamp indoors reads as sun (arm-fab0 at 21:32: `light` 2099, `sun` true, `hi` 22.5 indoors; `sun_min` stays 0 because `hi` < 33) | `sun_exposure.cpp:70`; `config.h:632-637`; ALGORITHMS.md section 16 |
| 47 | `alarm_ack` on "a `vibrate` alarm" (DC:134) | only a pattern that sent a `vibrate` event can be OK'd (motor or buzzer fitted); a click up to pattern length + 3 s; one OK per pattern; `removed`, `worn` and demo off drop a pending OK; `test` mutes nothing | `armband_app.cpp:442, 446, 798-816, 942`; `alarm_ack.cpp:25-71` |
| 48 | muted hub `vibrate`: "logged `# vibrate <pattern> muted`" (DC:134) | the log is `# vibrate <pattern> muted: wearer OK'd <pattern of the OK>` (seen in the port capture). Over MQTT the hub cannot see it: a muted command looks like a lost one (no `vibrate` event). The `vibrate` row (DC:133) does not say that a muted command sends no event | `armband_app.cpp:1112-1121`; `examples/from-board/capture-native-alarm-ack-port.jsonl` |
| 49 | "`caution` never repeats" after an OK (DC:134) | the alert policy itself never repeats caution, but after the 5-min quiet time the OK code plays the pattern of the risk level *now* if a pattern was muted in between: OK a warning, warning again (muted), risk back to caution when the 5 min end -> one `caution` pattern sounds (and a `vibrate` `caution` event) [inferred from the code; not tested here] | `alarm_ack.cpp:85-90`; `risk.cpp:225-252` |
| 50 | Hub events list (DC:197-200) | the hub does nothing special with `alarm_ack`, `sun_break`, `sun_reset`: stored and shown like any event; reason `sun` is advisory only (shade, rest, water), never the robot | `hub.py:55, 1642-1645` |
| 51 | Transport (DC:5-16) | the Wi-Fi run adds a UDP beacon on 47883 (`SAFEFLOW-HUB 1 mqtt=<port> root=safedor/v1`) and an MQTT host `auto`; broker 1883, hub 8081, Sandbox 8765 by default. Not in DC | `WIFI-RUN.md:1-9, 72-79`; `lib/netcfg/netcfg.h:7-13, 41-43`; `hub/run-wifi.ps1:1-5, 24-27` |
| 52 | Commands (DC:157-170) | USB-Serial-only network commands `net_show`, `wifi_add`, `wifi_del`, `wifi_clear`, `mqtt_set`, `net_reset` (no `v`/`type` needed; replies `# netcfg ...`), never accepted over MQTT. Not in DC; the package lists them (MESSAGES.md section 6) but has no schema or `to-board/` example for them, because they are not hub commands | `src/drivers/net_config.h:5-16`; `lib/netcfg/netcfg.h:10-11, 19-29`; `src/armband_main.cpp:78-83` |

Other docs: `HUB.md:81` says `/api/state` holds 20 logs (it shows 5, `hub.py:1899`). `HUB.md:95` says status messages
have no `ts` (the firmware sends one; the hub ignores it).

`armband-system/hub/tools/fake_device.py` (live file, not in `reference/`) is not a reference board. The owner
fixed it on 2026-12-16: its telemetry now has `task` (null while removed; rest -> still, heavy -> fast, else walking),
`check` `[]` and `acc`. Re-checked here: a 34-minute run (`full_shift`, seed 1, 1132 messages) gives 0 MUST failures
and 101 SHOULD warnings, all old differences (68 status without `ts`/`tsync`, 32 `risk_change` detail without `why`,
1 boot detail with commas). Still different from the firmware: `demo.left_s` rounds down (the firmware rounds up,
`armband_app.cpp:886-890`), its `fall` test is refused while removed (the firmware runs it, row 32), it prints
`wbgt_lim` as `30.0`, sends status before boot, and never has null `core`.

## Questions for the owner (22:24 snapshot)

1. Rows 40-41: should `light`, `sun`, `sun_min`, `sun_lim` and `sensors.light` become MUST (every build sends them),
   or stay optional? arm-fab0's build of 21:32 has no `sun_lim`: will it be reflashed with the current firmware?
2. Row 43: add `unknown` (and `rest`) to the `sun_break` work level in DATA-CONTRACT.md?
3. Row 44: is the `15` in the `sun_reset` detail fixed, or may a site build change `SUN_RESET_SHADE_MIN`?
4. Row 48: should a muted hub `vibrate` send something the hub can see (e.g. an event), so a muted STOP is not read
   as a lost command?
5. Rows 13, 51, 52: add the Wi-Fi transport (held / repeated events, beacon, Serial-only netcfg) to DATA-CONTRACT.md?
6. Row 39: which pins does arm-fab0 run now (light on A0 + motor on D7, or light on the motor pin)? A live status
   (`io.vib`) would answer it.
7. Are the sun limits (60 / 45 / 30 / 20 min) and `SUN_MV_ON` / `SUN_MV_OFF` final for the demo site, or still
   [est] / [tune on site]? This package checks them only as SHOULD rules.
