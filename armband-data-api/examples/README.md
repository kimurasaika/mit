# Examples: where each file comes from

Every file in `from-board/` is a message (or a stream of messages) from armband firmware 0.1.0 with the fields
added on 2026-12-16: `task`, `check`, `demo`, `fall_st`, `fall_left_s` (telemetry), `io` (status) and the
`fall_cancel`, `help`, `help_clear`, `demo`, `scn` events; the newest also have the light sensor fields (`light`,
`sun`, `sun_min`, `sun_lim`, `sensors.light`) and the `sun_break`, `sun_reset`, `alarm_ack` events (section
[Light sensor and alarm OK](#light-sensor-and-alarm-ok-2224-snapshot)). They come from these sources:

- `sim` = the PC simulator, `pio run -e native` on a temp copy of `armband-system/firmware` (the firmware's own
  `lib/core` code with simulated sensors and a simulated worker; ArduinoJson 7.4.3, MinGW g++ 6.3.0). Output copied
  byte for byte. With `--speed 0` a run is deterministic. `ts` values are from the simulated day.
- `port` = `port-example/host_port.cpp`, compiled unchanged against the same `lib/core` (the real `lib/core` on a PC
  with no sensors and no NTP). Output copied byte for byte, except that the Windows CRLF line ends were changed to LF.
- **real board** (`*-esp32s3-real*`, `capture-esp32s3-*`) = the XIAO ESP32-S3 armband `arm-fab0` on 2026-12-16, 15:55-15:58 (UTC+7), read
  from the team hub's live stream (see [Real board](#real-board-xiao-esp32-s3-arm-fab0)); and its light-sensor build
  on venue Wi-Fi at 21:32, read from the Wi-Fi hub's state (`capture-esp32s3-wifi.jsonl`,
  `telemetry-light-esp32s3-wifi-real.json`).
- `native` (`capture-native-*`) = new runs of 2026-12-16 22:27: the simulator built with `pio run -e native` in a
  temp copy of the 22:24 `armband-system/firmware` (identical to `reference/` of that time), and a scratch port of
  the same `lib/core` with a scripted button (`capture-native-alarm-ack-port.jsonl`).

Three files are not plain output: `status-last-will.json` (the text the firmware registers with the MQTT broker),
`status-esp32-wifi-handmade.json` (**HAND-MADE**) and `telemetry-check-air_range-injected.json` (real simulator
output, but of a sensor fault forced on purpose). Code citations below point into `reference/` (the package's
snapshot of `armband-system/`, refreshed 2026-12-16 22:24 (`reference/SNAPSHOT.md`)). The `capture-native-*` files
and the files named in the light-sensor section were made from exactly that code. **The older `sim` and `port`
files above were made at 16:15 from the 16:45-era code, before the light sensor**, and were not regenerated: they
have no `light`, `sun`, `sun_min`, `sun_lim` and no `sensors.light` (a current build sends those as `null` / `false`
without a light sensor, json_io.cpp:191-206, 221), and a re-run may differ in other values too [not checked]. They
still pass, because the light keys are optional. The simulator's own code (`armband-system/firmware/lib/sim/`) is not in the snapshot and is cited
under `armband-system/`.

Check the files: `python -I -B tools/validate.py --strict "examples/from-board/*.json" "examples/from-board/*.jsonl"`
and `python -I -B tools/validate.py --schema cmd "examples/to-board/*.json"`.

## Light sensor and alarm OK (22:24 snapshot)

Made on 2026-12-16 22:27-22:40 from the 22:24 snapshot. Simulator runs: `sim.exe` = a copy of the temp build's
`program.exe`, run as `--role armband --dev <dev> --scenario <s> --start 2026-12-16T09:00:00+07:00 --duration-min 300
--seed <n> --speed 0 --sensors <list>` (deterministic: the arm-07 run was repeated and matched byte for byte). The
simulator's light sensor (`SimLight`) is a model, not a measurement (ALGORITHMS.md section 16).

| File | Source |
|---|---|
| `capture-native-boot-light.jsonl` | sim `--dev arm-07 --scenario full_shift --seed 1 --sensors imu,amb,light` (like the real kit band: IMU, air, light), first 30 s: banner logs, `boot` `fw 0.1.0 sensors imu amb light`, `status` with `sensors.light` true, telemetry with `light` 869, `sun` false, `sun_min` 0, `sun_lim` 45 then 60 |
| `capture-native-sun-break.jsonl` | the same run, seq 2484-2516 (33 messages + 14 `#` logs): heavy work in the sun, `sun_min` 29 -> 30 = `sun_lim` 30, `sun_break` `sun 30 min hi 40.6 heavy` (seq 2494), 30 s later `risk_change` `caution` -> `warning` `why sun` (seq 2511), `vibrate` `warning`, telemetry `why` `["sun"]` |
| `capture-native-sun-reset.jsonl` | the same run, seq 3066-3080: after 15 shade minutes in a row, `sun_reset` `shade 15 min after sun 33 min` (seq 3075); `sun_min` 33 -> 0, `sun` reason gone from `why` |
| `capture-native-alarm-ack-port.jsonl` | **port, scripted button** (not the simulator: its virtual worker presses the button only in the fall flow, `armband-system/firmware/lib/sim/sim_world.cpp:543-578`). A 100-line scratch program on the same `lib/core`: epoch clock from boot (`tsync` true), air sensor fixed at 31 °C / 60 %, light sensor fixed at 2150 mV, a motor and a buzzer that do nothing, and a button pressed for 200 ms at t = 2.5, 6.5, 13, 15, 26, 31.5 s; `vibrate` commands at t = 5 `warning`, 9 `warning`, 10 `caution`, 12 `danger`, 16 `danger`, 19 `danger`, 25 `test`, 27 `test`. Result (36 lines, CRLF changed to LF): the click with no alarm does nothing; `alarm_ack` `warning` (seq 7); the next `warning` and the `caution` command are muted (`# vibrate warning muted: wearer OK'd warning`, no event); `alarm_ack` `danger` (seq 12); the click at 15 s, after the danger window, does nothing; the `danger` at 16 s sounds again (5 s hub hold-off over); `alarm_ack` `test` (seq 22); then the band's own `risk_change` (`why hi`), `vibrate` `caution` and `alarm_ack` `caution` (seq 29). Built with MinGW g++ 6.3.0 `-std=gnu++14 -O1` against `reference/firmware/lib/core` and ArduinoJson 7.4.3; the program is not part of this package |
| `event-boot-light.json`, `status-light.json` | seq 1, 2 of the arm-07 run |
| `event-sun_break.json`, `event-risk_change-sun.json`, `telemetry-sun-warning.json` | seq 2494, 2511, 2513 of the arm-07 run |
| `event-sun_reset.json`, `telemetry-shade-after-sun_reset.json` | seq 3075, 3076 of the arm-07 run |
| `telemetry-removed-light.json` | sim `--dev arm-09 --scenario full_shift --seed 1 --sensors ppg,skin,imu,amb,light`, seq 1295: band off the arm, `light` and `sun` null, `sun_min` 3 and `sun_lim` 45 kept |
| `event-alarm_ack.json`, `event-alarm_ack-danger.json` | seq 7, 12 of `capture-native-alarm-ack-port.jsonl` |

Other runs checked but not kept (all PASS `--strict`): seed 2 of arm-07 (2 `sun_break`, 4 `sun_reset`), arm-08
with a globe (`imu,amb,globe,light`), arm-09 (`ppg,skin,imu,amb,light`, also `removed` / `worn`), arm-10
`shade_light` (no sun events).

## Simulator and port files

| File | Source |
|---|---|
| `capture-sim.jsonl` | sim `--dev arm-02 --scenario full_shift --start 2026-12-16T08:00:00+07:00 --duration-min 150 --seed 1 --speed 0`, seq 3524-3599 (76 messages + 4 `#` logs): band taken off and put back on (`removed` -> `worn`) |
| `capture-sim-boot.jsonl` | sim `--dev arm-11 --scenario full_shift --start 2026-12-17T07:30:00+07:00 --duration-min 240 --seed 123 --speed 0`, first 30 s (25 lines: banner logs, `boot`, `status`, telemetry from seq 3) |
| `capture-sim-fall.jsonl` | sim `--scenario shade_light --seed 2 --start 2026-12-16T09:30:00+07:00 --speed 0` (dev `arm-02`, 240 min), seq 1445-1478: a simulated fall with the field timers. `# fall tree: FALL ...` log, `fall` `tree+rule`, `check` 15 s (`fall_left_s` 14..2), `countdown` 30 s (30..2), `help` `tree+rule` 45.0 s after the fall, `help_clear` `button` 5.0 s later (the simulated worker's long press) |
| `capture-sim-demo.jsonl` | sim `--dev arm-03 --sensors imu,amb --scenario full_shift --start 2026-12-16T08:00:00+07:00 --seed 1 --speed 10 --duration-min 4` (only IMU and air sensor, like the real board), seq 24-143. Commands written to stdin right after the first telemetry at or after these simulated times: `demo` on, no `ttl_s` (t+40 s), `scn` fever (50), dehydrated (80), heatstroke (110), `demo` on `ttl_s` 600 (150), `fall` test (180), `fall` cancel (205; sent at 206), `scn` clear (215; sent at 216), `demo` off (225; sent at 226). Shows `demo.sim` `["hr","skin","core"]`, risk going `caution` -> `warning` -> `danger` on virtual values, the demo fall timers (`check` 5 s, `countdown` 10 s, `help` 15.0 s after the test), `help_clear` `hub`, `demo` `off hub` + `risk_change` `demo off` |
| `capture-sim-commands.jsonl` | sim `--dev arm-02 --scenario full_shift --start 2026-12-16T08:00:00+07:00 --seed 1 --speed 10 --duration-min 3.5`, seq 25-125 (101 messages + 18 `#` logs). 29 commands on stdin: the exact lines of every `to-board/` file except `cmd-demo.json` (`ping`, `vibrate` `test`, `cooling` on, `profile`, `env` as a command, the `site/env` payload, `fall` test, `fall` cancel, `scn` fever, `demo` off), `fall` test/cancel in each state, `demo` `ttl_s` 60 (ends with `demo` `off timeout`), the same `scn` twice (two `scn` events, seq 60 and 62), refused commands (`ttl_s` 30, `900.0`, `"900"`, no `on`, `scn` `heat`, no `name`, `fall` `drop`, no `v`), the unknown `selftest`, `demo` off while off, `scn` while demo is off, then `cooling` off and `profile` `work` `auto` |
| `capture-port-no-sensors-no-ntp.jsonl` | port `--seconds 40 --cmd '{"v":1,"type":"cmd","cmd":"ping"}' --cmd '{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}' --cmd '{"type":"cmd","cmd":"ping"}'` (26 lines: 24 messages + 2 `#` logs). No vibrator and no buzzer, so `vibrate` gives no event; the ping without `v` is refused |
| `event-boot.json`, `event-removed.json`, `event-worn.json`, `event-rest_start.json`, `event-rest_end.json`, `event-risk_change.json`, `event-risk_change-early-nulls.json`, `event-vibrate.json`, `event-fall_cancel.json` (`button`), `event-fall_cancel-moved.json`, `status.json`, `telemetry-boot-nulls.json`, `telemetry-working-caution.json`, `telemetry-warning.json`, `telemetry-danger.json`, `telemetry-resting.json`, `telemetry-removed.json`, `telemetry-worn-after-rewear.json` | sim, the `full_shift` seed 1 run of `capture-sim.jsonl` (150 min). The two `fall_cancel` files end `fall` `tree` candidates that the new fall tree raised in this scenario, which has no scripted fall (only `shade_light` has one:
`armband-system/firmware/lib/sim/sim_scenario.cpp:110`, `armband-system/docs/SIMULATOR.md:360-361`): seq 3943 `moved`, seq 4032 `button` (5 such pairs in 150 min). Because of such pairs, `telemetry-danger.json` is now seq 3989 (was 3987; same `ts` and values) |
| `event-fall.json`, `event-help.json`, `event-help_clear.json` (`button`), `telemetry-fall-check.json`, `telemetry-fall-countdown.json`, `telemetry-fall-help.json` | sim, the `shade_light` seed 2 run of `capture-sim-fall.jsonl` (seq 1447, 1471, 1475, 1450, 1460, 1472). `event-fall.json` is now seq 1447, `detail` `tree+rule` (was seq 1446, no `detail`) |
| `event-demo.json` (`on 900 s`), `event-scn.json` (`fever`), `event-fall-demo.json`, `event-help_clear-hub.json`, `event-scn-clear.json`, `event-demo-off-hub.json`, `event-risk_change-demo-off.json`, `telemetry-demo.json`, `telemetry-demo-fall-countdown.json` | sim, the run of `capture-sim-demo.jsonl` (seq 26, 32, 110, 126, 133, 139, 140, 87, 114) |
| `event-fall_cancel-hub.json`, `event-demo-off-timeout.json` | sim, the run of `capture-sim-commands.jsonl` (seq 47: `fall` cancel during the countdown; seq 96: the 60 s demo ran out) |
| `telemetry-no-imu-no-globe.json` | sim `--dev arm-06 --sensors ppg,skin,amb --seed 6 --speed 0` (default start 2026-12-16T08:00:00+07:00), seq 323 |
| `telemetry-site-env-no-own-globe.json` | sim `--dev arm-05 --sensors ppg,skin,imu,amb --seed 5 --site-env robot --start 2026-12-16T11:00:00+07:00 --speed 0`, seq 655 (a virtual robot sends `env` every 10 s, as the hub does) |
| `telemetry-check-air_range-injected.json` | **injected fault**: sim `--dev arm-04 --scenario full_shift --seed 1 --speed 0 --duration-min 240 --amb-bias 30` (+30 C error forced on the band's air sensor), seq 965: `amb` 60.53 is above the air range -10..60 C (`reference/firmware/lib/core/sensor_check.h:73`), so `check` is `["air_range"]`. In every other simulator run behind these files `check` is always `[]` (the simulated IMU always has 0.004 g of noise, so `imu_stuck` never fires: `armband-system/firmware/lib/sim/sim_world.cpp:20,797-799`) |
| `event-boot-no-ntp.json`, `status-no-ntp.json`, `telemetry-no-sensors-no-ntp.json` | port, seq 1, 2, 3 of `capture-port-no-sensors-no-ntp.jsonl` (`tsync:false`, `ts` = uptime ms; `io` all false) |
| `status-last-will.json` | the MQTT Last Will the firmware registers (`reference/firmware/src/drivers/net_link.cpp:130-131`; retained, QoS 1: `net_link.cpp:464`); the broker publishes it when the board drops off, the board never prints it. Re-checked against the 2026-12-16 firmware: same text |
| `status-esp32-wifi-handmade.json` | **HAND-MADE, not from hardware**: a live `status` shaped like `status.json` (seq 46, uptime 330 s, `bat_v` null) with `sim:false`, an `ip`, an `rssi` and `io` all true (a band with motor, buzzer, button and OLED), to show every Wi-Fi and `io` field at once. For real Wi-Fi output see `status-io-esp32s3-real.json` |

Simulator `io` is `{"vib":true,"buzzer":true,"button":true,"oled":false}` (virtual motor, buzzer and button; no
panel: `armband-system/firmware/lib/sim/sim_world.cpp:412-417`). The `--speed 10` runs get their commands through a pipe from a pacing script, so a re-run can move an event
`ts` by up to about 40 ms and shift `seq` a little; the `--speed 0` runs repeat exactly. Event `ts` values with odd
milliseconds (e.g. `1797382840160`) mark the moment the simulator polled the command.

## Real board: XIAO ESP32-S3 `arm-fab0`

- Firmware 0.1.0 of 2026-12-16 with the new fields (the `fw` string did not change, so `fw` cannot tell this build
  from the earlier ones in `before-new-fields/`). Id `arm-fab0` from the chip's MAC.
- Sensors: `sensors` says only `imu` and `amb`, so `hr` and `skin` are `null` outside demo mode. The chips are an
  LIS3DH and a DHT20 (from the earlier desk test; this session did not capture the boot log that names them).
- Wi-Fi on: NTP time (`tsync:true`, `ts` = epoch ms), `ip` `172.20.10.2`, `rssi` set. The MQTT broker at
  `172.20.10.11:1883` was off, so the board logged `# mqtt 172.20.10.11:1883 connect failed (state -2), retry in 60 s`
  every 60 s (`reference/firmware/src/drivers/net_link.cpp:467-468`) and the data went over USB to the hub.
- `io` `{"vib":false,"buzzer":true,"button":true,"oled":true}`. `vib` is false because this build runs without the
  motor; in the code that happens only when the light-sensor pin is the motor pin
  (`reference/firmware/src/armband_main.cpp:73,118`). The build flags were not read from the board. The board
  still sends `vibrate` events: the buzzer plays the risk patterns
  (`reference/firmware/lib/core/armband_app.cpp:15-16,801-802`).
- How the lines were read: `GET /api/stream` on the team hub (`reference/hub/hub.py`), which held the serial
  port. The hub parses each board line and writes it out again as compact JSON with two keys of its own, `_t` and
  `_rx` (`hub.py:1038-1041,1878`). Those two keys were removed; nothing else was changed. Key order and values are
  the board's, but the raw serial bytes were not compared. `#` log lines do not reach the stream
  (`hub.py:923-937`); the `# mqtt` and `# fall tree` logs were read from the hub's `/api/state` (`hub.py:1899`).
- Commands went through the hub's `POST /api/cmd` (the hub adds `"v":1,"type":"cmd"`).
- Not only this session used the board: another hub client sent 14 `vibrate` commands (`warning`, `danger`) and a
  person moved the board during the fall and demo tests (seq 410 to about 475). The `vibrate` events seq 422-469
  answer those commands; the `fall` `tree` (seq 424), the `fall_cancel` `moved` (seq 414), `act_lvl` `heavy` and
  `task` `fast` come from the handling. The mean `acc` also changed at seq 395-397 and 402-406 (during the first fall
  test), while `act` stayed at 0.003-0.043 g and `act_lvl` at `rest`: there `task` read `walking` (seq 396, 397,
  403) and `fast` (seq 404, 406). `task` is experimental: its model was trained on chest data, and arm work can read
  as `walking` (`reference/firmware/lib/core/safeflow_monitor.h:4-18`, `task_core.h:4-6,71-84`). The tree's first
  test is the standard deviation of |a| over the 4 s window: at or below 0.019 g the answer is `still` (`null` for
  some tilt changes of 20-48°), above it the answer is never `still`, only `walking`, `fast` or `null`
  (`reference/firmware/lib/core/task_model.h:14-81`). The label is redone every 2 s on the last 4 s, so a small bump
  or turn of a band that then lies still can read `walking` until no 4 s window holds the bump, as at seq 396-397
  (`still` again at seq 398).

| File | Board output |
|---|---|
| `capture-esp32s3-falltest.jsonl` | seq 373-406 (34 lines): `status` answering `ping`, then `fall` `test` with demo mode off: `fall` `demo` (seq 376), `check` 15 s (`fall_left_s` 14..2), `countdown` 30 s (30..2), `help` `demo` 44.999 s after the `fall` (seq 400), `fall` `cancel` 6 s later: `help_clear` `hub` (seq 405), `fall_st` `none` (seq 406) |
| `capture-esp32s3-demo.jsonl` | seq 454-493 (40 lines): `demo` on `ttl_s` 120 (`demo` `on 120 s`, `demo.left_s` 120 then -2 per telemetry), `scn` fever, dehydrated, heatstroke (`demo.scn` in that order), `scn` clear, `demo` off (`demo` `off hub` + `risk_change` to `ok`, `detail` `demo off`, seq 490-491), then real values again. The `vibrate` events seq 458, 462, 465, 469 answer the other client, not the demo. Risk stayed `caution` although virtual `psi` reached 10: a level rises only when its condition has held 30 s (`RISK_ESCALATE_MS`, `reference/firmware/include/config.h:559-560`; `reference/firmware/lib/core/risk.h:20-21`), and demo mode was switched off 28 s after the first telemetry with virtual `psi` at or above the warning level 5 (seq 473; `RISK_PSI_WARNING`, `config.h:568-569`) |
| `telemetry-esp32s3-real.json` | seq 375: just before the fall test (`demo` null, `fall_st` `none`, `task` `still`, `check` `[]`) |
| `telemetry-fall-check-esp32s3-real.json`, `telemetry-fall-countdown-esp32s3-real.json`, `telemetry-fall-help-esp32s3-real.json` | seq 377 (`check`, 14 s left), 384 (`countdown`, 30 s left), 401 (`help`, `fall_left_s` null) of `capture-esp32s3-falltest.jsonl` |
| `telemetry-task-walking-esp32s3-real.json`, `telemetry-task-fast-esp32s3-real.json`, `telemetry-task-null-esp32s3-real.json` | seq 413 (`walking`, during the `check` of the flow that was then cancelled `moved`), 415 (`fast`), 421 (`null` while `working`; the contract allows `null`, e.g. in the first 4 s or with the arm raised, where the model says `bending` (`reference/firmware/lib/core/safeflow_monitor.h:16-17`), but the cause here is not known) |
| `telemetry-demo-on-esp32s3-real.json`, `telemetry-demo-heatstroke-esp32s3-real.json` | seq 455 (`demo` on, `scn` `[]`, virtual `hr` 112 with `hr_q` 1) and seq 484 (`scn` `["fever","dehydrated","heatstroke"]`, virtual `hr` 183.5, `core` 39.61, `psi` 10, `risk` still `caution`, see above) of `capture-esp32s3-demo.jsonl`. `sensors.ppg` and `sensors.skin` stay false: `demo.sim` says which fields are virtual |
| `status-io-esp32s3-real.json` | seq 373: the answer to `ping`, with `io`, `ip` and `rssi` |
| `event-fall-demo-esp32s3-real.json`, `event-help-esp32s3-real.json`, `event-help_clear-hub-esp32s3-real.json` | seq 376, 400, 405 of `capture-esp32s3-falltest.jsonl` |
| `event-fall-tree-esp32s3-real.json` | seq 424: a real IMU fall candidate (Korn's tree) while a person handled the board |
| `event-fall_cancel-moved-esp32s3-real.json` | seq 414: the band moved during the `check` of a `fall` `test` (seq 410) |
| `event-fall_cancel-hub-esp32s3-real.json` | seq 440: `fall` `cancel` sent during the `countdown` of the `tree` flow (seq 424). A cancel during the `check` of a `fall` `test` (seq 445) gave the same `fall_cancel` `hub` event (seq 448) |
| `event-demo-on-esp32s3-real.json`, `event-scn-fever-esp32s3-real.json`, `event-scn-clear-esp32s3-real.json`, `event-demo-off-hub-esp32s3-real.json`, `event-risk_change-demo-off-esp32s3-real.json` | seq 454, 457, 485, 490, 491 of `capture-esp32s3-demo.jsonl` |
| `event-risk_change-esp32s3-real.json`, `event-vibrate-caution-esp32s3-real.json` | seq 508-509, after the session: the board's own alert on real data (`risk` `caution`, `why` core), with a `vibrate` event although `io.vib` is false (buzzer) |

Commands the hub refused with HTTP 400 never reached the board (`reference/hub/hub.py:255`, called from
`hub.py:1806`): `demo` without `on`, `demo` `ttl_s` 30, `scn` `cold`, `fall` `drop`. The firmware's own refusals
(`# bad cmd ...`) are in `capture-sim-commands.jsonl` and, for older commands, in
`before-new-fields/capture-esp32s3-desktest.jsonl`.

Not seen on the real board: `fall` `rule` / `tree+rule`, `fall_cancel` `button`, `help_clear` `button`, `demo`
`off timeout`, a non-empty `check`, and the fall timers with demo mode on (5 s + 10 s,
`reference/firmware/lib/core/fall_flow.h:78-83`; seen in `capture-sim-demo.jsonl` only).

### arm-fab0 on venue Wi-Fi with the light sensor (read-only, 2026-12-16 22:26-22:28)

- Hub: the team's Wi-Fi run on `127.0.0.1:8081` (`armband-system/hub/run-wifi.ps1`), source
  `mqtt:127.0.0.1:1883`, database `hub/data/wifi-band.db`. Read only: `GET /api/state` at 22:26:10, `GET /api/stream`
  (SSE) for 125 s (22:26:13-22:28:18), `GET /api/state` again at 22:28:18. No `POST`, no command, no serial port, no
  MQTT client.
- The board was **offline** the whole time: its last telemetry has `ts` 21:32:20 (seq 445); the hub's last receipt
  from it was at 22:16:47 (the offline status). The stream carried only `: hello` / `: ping` comments, **0 board
  messages**. The hub had 1309 messages from it in this run (since 20:33), 5 counted lost, 0 repeated events. Why
  it stopped at 21:32 is not known here.
- `capture-esp32s3-wifi.jsonl` therefore holds the 2 messages `/api/state` kept: the last telemetry (seq 445) and
  the stored status `{"v":1,"type":"status","dev":"arm-fab0","online":false}` (the Last Will form; whether the
  broker sent it at 22:16:47 or the hub kept a retained copy is not known). The hub stores the parsed message
  (`hub.py:950, 1017, 1035`), so the lines are written here as compact JSON from it: values and key order are the
  board's, the bytes may differ. `raw` (the exact line) is kept only in the hub's SQLite database
  (`hub.py:1060-1071`), which was not read. `telemetry-light-esp32s3-wifi-real.json` = the telemetry line.
- What it shows: this build sends `light` 2099, `sun` true, `sun_min` 0 and `sensors.light` true, but **no `sun_lim`**
  (`validate.py` prints a note), so it is older than the 22:24 reference (CONTRACT-GAPS row 41). It was indoors
  (`amb` 22.79, `hi` 22.5): the light sensor read a lamp as sun, and `sun_min` stayed 0 because `hi` < 33. `rssi`
  -59 dBm. Its `io` (motor or not) was not captured.

## `before-new-fields/`: earlier 0.1.0 builds of 2026-12-16

Real output of the same board **before the new fields** (firmware 0.1.0 of 2026-12-16, earlier builds; the exact
build times were not recorded, the three desk-test files are dated 13:20 local time). Kept because a receiver may still meet a band on such a build (it also
says `fw` `0.1.0`), and for the board's own replies to bad commands. Their telemetry has no `task`, `check`, `demo`,
`fall_st`, `fall_left_s`; their status has no `io`. `tools/validate.py` checks the current build and fails them for
those missing keys, so they live outside `from-board/` on purpose. The light-sensor update (22:24) moved nothing
here: its keys are optional, so no older file fails because of them.

| File | Source |
|---|---|
| `capture-esp32s3-desktest.jsonl`, `telemetry-esp32s3-desktest.json`, `status-esp32s3-desktest.json` | XIAO ESP32-S3 on USB, read directly with DTR/RTS low. Build `armband_s3` with the temporary desk-test flag `-DPIN_LIGHT_ADC=1` (light pin = motor pin D0, so no motor), before the `acc` update (no `acc` key), LIS3DH + DHT20, no Wi-Fi (`tsync:false`, `ts` = uptime ms). The capture (24 lines) holds the board's replies to `ping`, a ping without `v` (`# bad cmd ping: v must be 1`), `cooling` on/off, an unknown command (`# unknown cmd foo`) and a bad vibrate pattern (`# bad vibrate pattern`); the commands themselves are not in the file. `vibrate` `test` was accepted and gave no `vibrate` event (no motor in that build) |
| `telemetry-acc-esp32s3-real.json` | the same board after the `acc` update, still without Wi-Fi (`tsync:false`), read from the hub's `/api/stream`, `_t`/`_rx` removed; the line end was changed from CRLF to LF on 2026-12-16, nothing else |

## `to-board/`: commands (hub -> board)

Written by hand from `reference/docs/DATA-CONTRACT.md:155-169`. None carries `ts` (an old `ts` makes a board
with NTP drop `env` without a log).

| File | Sent to | What happened |
|---|---|---|
| `cmd-ping.json` | simulator; real board (hub) | `status` with `io` (sim seq 26; board seq 373) |
| `cmd-vibrate.json` | simulator | event `vibrate` `test` (seq 28) |
| `cmd-cooling.json` | simulator | `# cooling on` |
| `cmd-profile.json` | simulator | `# profile hr_rest=70 age=40 work=moderate` |
| `cmd-env.json` | simulator | no reply, by design; the same values as `env-site.json`, as a command |
| `env-site.json` | simulator | no reply, by design; the retained MQTT `site/env` payload |
| `cmd-demo.json` (`on`, `ttl_s` 120) | real board (hub) | event `demo` `on 120 s` (seq 454). The simulator got the same command with `ttl_s` 60, 600 and none: `on 60 s`, `on 600 s`, `on 900 s` |
| `cmd-demo-off.json` | simulator; real board (hub) | `demo` `off hub` + `risk_change` to `ok` `demo off` when risk was above `ok` (board seq 490-491); `# demo already off` and no event when demo mode is already off |
| `cmd-scn.json` (`fever`) | simulator; real board (hub) | event `scn` `fever` (board seq 457). With demo mode off, `demo` `on 900 s` comes first (sim seq 107-108). A scenario that is already on is not added twice, but the `scn` event is sent again (sim seq 60, 62; `reference/firmware/lib/core/armband_app.cpp:955-962`); `DATA-CONTRACT.md:168` only calls it a no-op |
| `cmd-fall-test.json` | simulator; real board (hub, 3 times) | event `fall` `demo` (board seq 376, 410, 445); `# fall test ignored: a fall check is already running` while a flow runs |
| `cmd-fall-cancel.json` | simulator; real board (hub, 3 times) | in `help`: `help_clear` `hub` (board seq 405); in `check` or `countdown`: `fall_cancel` `hub` (board seq 448, 440); with nothing running: `# fall cancel: nothing to cancel` |

The new commands follow `DATA-CONTRACT.md:167-169`; the firmware parses them in
`reference/firmware/lib/core/json_io.cpp:400-431` and acts in `reference/firmware/lib/core/armband_app.cpp:1154-1170`.
