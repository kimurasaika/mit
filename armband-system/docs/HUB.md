# PC hub and dashboard (`hub/`)

The hub is one Python program (`hub/hub.py`). It reads the JSON lines that every device sends
(`DATA-CONTRACT.md`), stores them in SQLite, sends the site environment to the armbands, runs the
cooling-robot dispatch policy, and serves the live dashboard. The same hub works with the PC
simulator, with boards on USB, and with boards on Wi-Fi (MQTT).

```
hub/
  hub.py              ingest + SQLite + site env + dispatch + web server (stdlib only in --sim mode)
  web/                dashboard: index.html, app.js, style.css (vanilla, no CDN, works offline)
  tools/selftest.py   end-to-end test of --sim mode + policy checks (PASS/FAIL per check)
  tools/fake_device.py  tiny Python stand-in for the C++ simulator (tests only; strict command parser, drop-outs,
                        demo / scn / fall commands with the contract's demo and fall-flow fields)
  tools/sim_to_mqtt.py  simulator processes acting as Wi-Fi boards on an MQTT broker
  tools/local_broker.py local MQTT broker (amqtt) for tests
  tools/export_csv.py   SQLite -> CSV
  tools/band_calibrate.py  guided band calibration (stand / sit / lie, rest_hr, shade / sun) via the hub or USB
  tools/imu_record.py      labelled raw IMU recording over USB (cmd imu_rec) to tune the hammer / carry rules
  tools/ble_map.py         local room map, optional LAN receivers (port 8098)
  tools/ble_map_pole.html  Android Chrome receiver served at /pole
  tools/room.example.json  sample room in metres
  tools/ble_range.py       laptop as a ranging pole: distance to SF-* bands from BLE RSSI (experiment)
  requirements.txt    only for --mqtt / --serial / the MQTT tools
  run-sim.ps1         build the simulator if needed + start the hub in sim mode + open the dashboard
```

## 1. Quick start (simulation, no hardware)

```powershell
cd "C:\Users\User\Desktop\My Project\05-Hackathons\2026-12-MIT-BBL-AI-Robotics\armband-system"
powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1            # builds firmware\.pio\build\native\program.exe if missing
```

The browser opens `http://localhost:8080/`. A 4-hour shift runs in 4 minutes (`-Speed 60`).
Without the C++ build you can still see the dashboard with the Python fake devices:
`hub\run-sim.ps1 -Fake` (simple model, not the firmware algorithms).

By hand:

```powershell
cd hub
python hub.py --sim --speed 60                        # spawns arm-02 (full_shift), arm-03 (shade_light), robot-01
python hub.py --sim --speed 120 --start 2026-12-16T10:00:00+07:00 --duration-min 120
python tools\selftest.py                              # headless end-to-end test, prints PASS/FAIL
```

**Fall HELP in the simulation.** The PC simulator has a simulated band button (`sim::SimButton`): the virtual worker
presses it 2 s after a fall stage starts when the band is worn and the worker is not lying after a fall (short press in
check/countdown, 3.5 s hold in help). So arm-03's scheduled fall (shade_light, 10:15) shows check, countdown and the red
`HELP: worker may be down` banner with the `fall_help` alert, then `help_clear` by button about 5 s later. arm-02
(full_shift has no fall) shows false fall candidates while hammering (seed 1: about 5 between 10:02 and 10:16; known fall
tree false alarm), each ended by `fall_cancel` `button`. A flow started with **Fall test** (src `demo`) is never pressed by
the simulator: clear it with **Cancel alert** (`fall` `cancel`). The `-Fake` device has no button: its scheduled fall
stays in help until **Cancel alert**.

## 2. Command line

| Option | Default | Meaning |
|---|---|---|
| `--sim` | | Spawn 3 simulator processes (stdout -> hub, hub commands -> stdin). Standard library only. |
| `--serial COM5` | | Board on a USB serial port. Repeat for more boards. pyserial URLs also work (`socket://192.168.1.23:7000`). |
| `--baud` | 115200 | Serial speed. |
| `--mqtt host:port` | | Boards on Wi-Fi through an MQTT broker. `--mqtt-user/--mqtt-pass` or env `SAFEDOR_MQTT_USER/PASS`. |
| `--speed` | 60 | Sim: simulated seconds per real second (0 = as fast as possible). Passed to the simulator. |
| `--start`, `--duration-min`, `--seed` | sim defaults | Passed to the simulator. |
| `--body` | sim default | Sim: armband body model, e.g. `jos3` or `simple`, passed as `--body` to the armband processes only if the simulator build has that option (the hub checks `program.exe --help`; an unknown option would make the simulator exit). Otherwise the hub logs that the built-in model runs. `/api/state` `sim` shows what was passed. |
| `--arm-sensors` | `ppg,skin,imu,amb,globe` | Sim: `--sensors` for the armbands. Like the real armband (DS18B20 in a 40 mm black ball), each simulated armband has its own globe: its WBGT is its own, in the sun or in the shade where the worker is (`wbgt_src: "local"`). `default` = the simulator's own default (also all sensors). |
| `--arm-no-globe` | off | Sim: armbands without a globe (`--arm-sensors ppg,skin,imu,amb`). The robot's globe, in the sun, reaches them as site env (`wbgt_src: "site"`); a worker in the shade then reads too hot, and environment-only warnings only raise advisories (section 5, rule 3b). |
| `--sim-exe` | `../firmware/.pio/build/native/program.exe` | Simulator path. A `.py` path runs with Python (e.g. `tools\fake_device.py`). |
| `--no-truth` | truth on | Sim: do not ask the simulator for `_truth` values. |
| `--db` | `hub/data/safedor.db` | SQLite file. |
| `--port` / `--bind` | 8080 / 127.0.0.1 | Web server. `--bind 0.0.0.0` lets phones and other laptops open the dashboard (and send commands: trusted network only). |
| `--env-period-s` | 10 | Site env to the armbands at most this often (device time). |
| `--open` | | Open the dashboard in the default browser. |
| `--exit-when-done` | | Sim: exit when all simulator processes have ended. |
| `--verbose` | | Log every command, HTTP request and simulator stderr line. |

Sources can be combined, e.g. `--serial COM5 --mqtt 127.0.0.1:1883`.
If the simulator exe is missing, `--sim` prints the build command and exits with code 2.
Ctrl+C (or Ctrl+Break) stops the hub cleanly: it stops the simulator processes, closes the web server and
flushes the database.

## 3. Ingest rules (all sources)

- One function (`Hub.ingest`) for every source: one JSON object per line.
- Lines starting with `#` are device logs: counted, the last 20 per device are kept in memory (`/api/state`).
- Not JSON, not an object, `v != 1`, missing `dev`, or `type` not `telemetry|event|status`: counted as bad and ignored.
  So is a line nested deeper than 8 levels (the contract nests 2).
- On MQTT, a missing `dev`/`type` is taken from the topic `safedor/v1/<dev>/<type>`.
- A contract field with the wrong JSON type becomes `null` (e.g. `risk` not one of `ok|caution|warning|danger`,
  `mode` not a robot mode, `target` not a string, a number field holding text; `demo` not an object or `null`,
  `fall_st` not one of `none|check|countdown|help`, `fall_left_s` not a number >= 0, status `io` not an object).
  Inside `demo`, a `left_s` that is not a number >= 0 becomes `null` and `sim` / `scn` keep only their strings; inside
  `io`, a value that is not a bool becomes `null`. Unknown fields are kept as they are. `NaN` / `Infinity` / `1e999`
  become `null` too (counter `nonfinite`), so `/api/state` and the live stream are always strict JSON.
  Integers outside the SQLite range become `null`; lone UTF-16 surrogates in strings are replaced.
- A bad line never stops a source: the simulator reader, the serial reader and the MQTT network loop all go on
  with the next line (errors are logged at most once per 10 s). One bad row never stops the SQLite writer.
- Time: `t` = device `ts` when `tsync` is true; the hub receive time (`ts_rx`) when `tsync` is false. A missing or
  impossible `ts` (negative, after 2100) continues the device's own clock. Status messages have no `ts`.
- Lost messages are counted from `seq` gaps per device.
- A device is offline after 10 s of device time without a telemetry/event message, or after a retained
  `online:false` status (MQTT Last Will). The 10 s are measured per device with the hub's own receive clock,
  times the simulator speed for simulator processes (`pace` in `/api/state`). So devices on different clocks
  (simulated time and a real board with NTP or without it) can share one hub; no device's clock is compared
  with another's. The dispatch policy acts on a silent robot or target only after 30 s (section 5, rules 6-7).
- `#` lines that start with `# bad cmd`, `# unknown cmd`, `# bad vibrate` or `# cool needs` mean a device refused a
  command: counted as `cmd_rejected` (should stay 0).

## 4. Site environment

The robot carries SHT31 + DS18B20 in a black ball. An armband with its own globe (the default armband) computes its
WBGT itself (`wbgt_src: "local"`) and takes nothing from the site env but `amb`/`rh` if it has no SHT31; an armband
without a globe (`--arm-no-globe`, or a globe that failed) runs on the site WBGT (`wbgt_src: "site"`).
The hub builds the site env from the best current source: a robot with a globe reading, else an armband with its
own globe (`wbgt_src: "local"`), else a robot with air only. The current source is kept while it reports (two
robots never make it flip every message); a better one (with a globe; a robot over an armband) takes over at once,
and a source that has not reported for 30 s (its device time) can be replaced by any other.

```json
{"v":1,"type":"env","src":"robot-01","ts":1797487200000,"amb":34.0,"rh":56.0,"globe":50.1,"wbgt":32.3,"hi":41.2}
```

It is sent at most every 10 s of device time: MQTT retained `safedor/v1/site/env`, and an
`{"v":1,"type":"cmd","cmd":"env",...}` line on Serial / simulator stdin for every armband reached that way.
`ts` is the source's device time, so the armband's 120 s freshness check works at any sim speed.

**Stale site env = UNKNOWN, not calm.** An armband without a globe drops the site env 120 s after its `ts`; its
WBGT becomes `null` (`wbgt_src: "none"`), the `wbgt` reason disappears and its risk can fall although nothing got
cooler. So the hub raises the alert **`env_stale`** as soon as the site env source has been silent for
`ENV_STALE_MS` = 30 s (its device time, same measure as the liveness checks in section 5), or a globe-less source
took over after the globe source went quiet, while an online armband depends on the site env (`wbgt_src` not
`local`). The dashboard shows it (alert banner, `WBGT UNKNOWN` badge on those workers, STALE in the site panel),
`/api/state` has `env_stale` (reason text or `null`), and no cooling job is auto-released while it lasts
(section 5, rule 3). The alert clears (`alert_clear` event) when a source with a globe reports again. A site that
never had a globe reading is not "stale": its armbands simply show "no globe data".

## 5. Robot dispatch policy

All timing uses device time, and every timer runs on the clock of the device it is about (robot timers on the
robot's clock, worker timers on that armband's clock). So the policy behaves the same at `--speed 1` and
`--speed 200`, and a real board can share the hub with simulated devices. The policy runs on every telemetry
message and on a hub tick every 0.3 s, so a device that goes silent never leaves it waiting.
Between messages the hub extrapolates a device's clock (last `ts` + receive age x sim speed), so at high sim speed a
decision can be stamped a few device seconds ahead of that device's next message. Timers that start at a decision
(adopt guard, re-dispatch cooldown, manual-stop hold, refusal hold, command re-send) accept a message up to
`CLOCK_SLACK_MS` = 30 s "older" than the decision; a larger step back is a clock jump and ends them. (Without it,
the 4-h self test at x200 once adopted the job it had just released: the robot's next report, sent before it took
the `cool off`, was 1.8 s older than the stop.)

**Needs the robot** = `risk` is `danger`, or `risk` is `warning` and `why` has a body reason (`psi`, `core`, `hr`,
`skin`: the firmware's body reasons), or `risk` is `warning` from `wbgt` (WBGT over the limit for the current work
level, or the firmware's 1-h workload rule) **measured by the worker's own globe** (`wbgt_src: "local"`).
Telemetry without `why` counts as needing the robot (safety first).

**Environment-only need** (`why` has only `wbgt` / `hi` / `sun`, no body reason; `ENV_REASONS`). The robot's fan
cools a worker, it cannot cool a hot site:
- With WBGT from the site env (`wbgt_src` `site`: the robot's globe, in the sun, so an upper bound for a worker in
  the shade), or no WBGT source (`none`), or heat index alone (`why: ["hi"]`), or time in hot sun (`sun`: the band's
  light sensor, ALGORITHMS.md section 16; the fan cannot shade anyone): **no auto dispatch**. The hub raises
  the advisory **`heat_advisory`** for that worker instead (rest in the shade, water, lighter work; Thai WBGT
  limits light 34, moderate 32, heavy 30 C). The armband still shows and vibrates its warning.
- With the worker's own globe (`wbgt_src: "local"`) on a worn armband: dispatch at the lowest priority (1), for a
  capped job (rule 3b) that any worker with a body reason can take over (rule 5). A removed armband
  (`state: "removed"`) keeps its environment warnings (the firmware's workload rule covers that time), but its globe
  is not on the worker: no dispatch, advisory only (and a running environment-only job is not held for it, rule 3b).
- A body reason always counts, whatever the WBGT source: e.g. `["psi","wbgt"]` with site WBGT is priority 2.
- `fall` is an event, not a `why` reason (DATA-CONTRACT v1); the hub does not dispatch the robot for a fall (a
  fallen worker needs a person; the dashboard shows the event).

**Heat advisory** (`heat_advisory`, advice, not a fault): raised while an online worker is at `warning` from
environment reasons only and no robot job is with that worker: site WBGT, heat index alone, too long in hot sun
(`sun`, the detail gives `sun_min`), an own-globe worker in
the re-dispatch cooldown after its capped job (rule 3b), or one waiting for a busy robot (also after a worker with a
body reason took the robot from it, rule 5). Cleared (`advisory_clear`)
when the robot is with the worker, the risk or the reasons change, or the armband goes offline. It is kept apart from
the hub alerts (`/api/state` `advisories`, not `alerts`); its `detail` says why no robot is there.

**Priority** (a safety queue, not a ranking of workers; the dashboard never ranks workers):

| Priority | Worker telemetry |
|---|---|
| 3 | `danger` with a body reason (or with no reasons known). The firmware only reaches danger through body reasons (WBGT and heat index stop at warning). |
| 2 | `warning` with a body reason, whatever the WBGT source (or `danger` from environment reasons only) |
| 1 | `warning` from WBGT only, by the worker's own globe (`wbgt_src: "local"`): capped job, rule 3b; priority 2 or 3 takes the robot from it (rule 5) |
| 0 | does not need the robot: `caution` or lower, `warning` from site WBGT or heat index only (advisory) |

1. **Dispatch.** When an armband needs the robot, it is online, and a robot is `idle`, available (rule 7) and
   reported in the last 30 s, with no job: send the robot `{"v":1,"type":"cmd","cmd":"cool","target":"<arm>","on":true}`.
   With several workers waiting, the highest priority goes first, then the one that has needed the robot longest.
2. **Cooling flag.** While the robot reports `mode: "cooling"` with that target: send the armband
   `{"v":1,"type":"cmd","cmd":"cooling","on":true}` (again every 10 s if its telemetry still says `cooling:false`).
   If the robot leaves `cooling` during the job: send `{"v":1,"type":"cmd","cmd":"cooling","on":false}`.
3. **Release (minimum cooling time).** When that armband has had no body-level need (priority below 2:
   `caution` or lower, or `warning` from environment reasons only) for `CALM_HOLD_MS` = 120 s of its own device
   time, AND the robot has cooled it for at least `MIN_COOL_MS` = 10 min (counted from the first `mode: "cooling"`
   report; no minimum if the robot never got there and the worker needs no robot at all): send the robot
   `{"v":1,"type":"cmd","cmd":"cool","target":"<arm>","on":false}` and the armband `cooling {on:false}`. The
   minimum cooling time stops the robot from driving back and forth (cooling bouts were ~5 min with a re-dispatch
   2.5 min later).

   **3b. Environment-only job (own globe).** A job dispatched for priority 1 (WBGT by the worker's own globe, no
   body reason; `env_job: true`) ends once the robot has cooled the worker for `MIN_COOL_MS` = 10 min of actual
   cooling (it is not released before the robot got there while the worker is still at the WBGT warning) and no
   body reason was seen for the last 120 s; then the re-dispatch cooldown (rule 4) applies and the hub shows
   `heat_advisory` while the worker stays at warning. If the worker drops to priority 0 meanwhile (caution, or its
   globe failed and the WBGT now comes from the site), the rule-3 release applies (120 s calm, and the 10 min of
   cooling if the robot started cooling). A body reason during the job makes it a normal job: it stays while the
   body reason does, and is released 120 s after the last body reason (and not before the 10 min of cooling).
   A **pure** environment-only job (`env_job` and no body reason seen during it, `body_seen: false`) never had body
   evidence to protect, so:
   - missing data does not hold it: a removed armband, a globe that fails (WBGT `null`) or a stale site env count
     as "no robot need" (no `release_held`);
   - it ends at the latest `ENV_JOB_MAX_MS` = 15 min after its dispatch (target's clock), whatever the robot did
     (e.g. a robot that never reports `cooling` because it is stuck or its path is blocked), then rule 4 as above;
   - a worker with a body reason at warning (priority 2) takes the robot from it (rule 5).

   So a robot never stays on one worker all shift unless that worker keeps a body reason: an own-globe worker at a
   WBGT warning all day gets about 10 min of cooling, then 10 min without the robot (about 33 of 60 min with the
   job, travel included, in the self test). Each job has `need` (the target's current need: `body` / `env` /
   `calm`), `env_job` and `body_seen` in `/api/state` `dispatch`.
   **Missing data is not calm** (every auto job except a pure environment-only one): the calm timer does
   not run (event `release_held`, shown on the dashboard) while the target's WBGT became `null` during the job,
   while the site env is stale (`env_stale`) for an armband without its own globe, or while the armband reports
   `state: "removed"` (the firmware zeroes the body reasons of a removed armband). The robot stays until the data is
   back and the worker is calm for 120 s with data, or a person stops it, but at most `RELEASE_HOLD_MAX_MS` = 15 min
   of continuous hold (target's clock): then the hub releases the job (no re-dispatch cooldown: this was not a calm
   release, a body reason with data gets the robot at once) and raises the alert **`data_missing`** for that worker
   (a person must check them). It clears (`alert_clear`) when the armband reports with data again (worn, WBGT known).

   **3c. Robot not arrived.** If the robot of an auto job has not reported `mode: "cooling"` `ARRIVE_MAX_MS` =
   15 min after the dispatch (target's clock), the hub raises the alert **`robot_not_arrived`** (stuck robot,
   blocked path, firmware). A pure environment-only job then ends (3b cap); a job with a body reason is kept. While
   the alert lasts, a robot still reporting `going` to that same worker is not adopted as a new job (rule 9). The
   alert clears when the robot reports `cooling` (it reached a worker) or is back `idle` after `returning` (it can
   move again; a robot that never left `idle` stays flagged).
4. **Re-dispatch cooldown.** After an auto release (rule 3, 3b or the 3b cap; not after a `data_missing` release),
   that worker is not auto-dispatched again for `REDISPATCH_COOLDOWN_MS` = 10 min of its device time by any robot,
   unless it reaches `danger` (danger always goes). After a pure environment-only job (dispatched at priority 1,
   `env_job`, no body reason during it) the cooldown blocks only another environment-only dispatch: a body reason
   gets the robot at once (`/api/state` `cooldown_env_only`). This follows how the job was dispatched, not the
   worker's priority at the release: a job that ends while the worker is at caution, or after its globe failed
   (site WBGT), still gets only the environment-only cooldown. After a job that had a body reason, the full
   cooldown applies (a body reason that flickers does not make the robot shuttle).
5. **Pre-emption.** While every robot is busy, a waiting worker with no robot takes a robot from an auto job:
   - at priority 3 (danger with a body reason): from the auto job with the lowest priority below 3;
   - at priority 2 (warning with a body reason): from a pure environment-only job (rule 3b: dispatched at
     priority 1, no body reason during it, its target now below priority 2). Otherwise the safety queue would run
     backwards: a worker whose core is rising would wait up to 10 min of cooling plus travel behind a worker who only
     stands near a hot globe. A job with a body reason is pre-empted only by danger (two body reasons at warning
     never make the robot shuttle).

   The highest priority waiting goes first, then the one that has needed the robot longest. The old worker gets
   `cooling {on:false}`, the robot gets `cool {target:"<new>", on:true}` (the robot firmware re-targets: it drives
   to the new worker; there is no `cool off` in between because that would only send it home first), and the hub
   logs the event `preempt` with the new worker's `priority` ("robot-01: arm-03 (priority 1, environment-only job,
   risk warning: wbgt) pre-empted by arm-02 (priority 2, warning: core)").
   No ping-pong: a job whose target was at danger keeps priority 3 until it has cooled `MIN_COOL_MS` (counted from
   the dispatch while the robot is still going), so two workers at danger never make the robot shuttle; after that
   the job has its target's current priority. A priority-2 job is not protected that way (danger takes it). The
   pre-empted worker gets no cooldown and is the next in the queue; an environment-only worker keeps its
   `heat_advisory` ("waiting for a free robot") meanwhile.
   Manual jobs are never pre-empted (a person chose them; the danger worker's card is red on the dashboard).
6. **Liveness: target offline.** If the target armband of a job sends no telemetry/event for `LIVENESS_MS` = 30 s
   of its device time (the hub's receive clock x the sim speed, and never less than `LIVENESS_REAL_MIN_MS` = 2 s of
   real time, so pipe or scheduler hiccups at high sim speed are not drop-outs; at sim speed x120 that floor is 240 s of
   device time, on real boards it never matters), or its MQTT Last Will
   (`online:false`) arrives: the hub raises the alert **`target_offline`**, sends the robot `cool {target, on:false}`
   and the armband `cooling {on:false}`, and ends the job (no cooldown: this was not a calm release). The worker is
   not dispatched while offline; the alert clears (`alert_clear`) when the armband reports again, and normal
   dispatch applies. A manual job is kept (e.g. a worker whose armband battery died can still be cooled by hand),
   but the alert is raised.
7. **Liveness: robot offline.** If a robot is silent for the same `LIVENESS_MS` (or its Last Will arrives): the hub
   raises **`robot_offline`**, marks the robot unavailable (`/api/state` `devices.<robot>.unavailable: true`,
   UNAVAILABLE on the dashboard), sends its target armband `cooling {on:false}` (the hub can no longer confirm any
   cooling) and the robot `cool {on:false}`, and ends the job. Nothing is dispatched to that robot until it reports
   again (alert cleared); then it is used like any other robot (a robot that comes back still cooling a worker is
   adopted, rule 9).
8. **Retry.** If the robot is still `idle`, or busy with another target after a pre-emption, 10 s after
   `cool on`, the command is sent again. **Refused:** if the robot logs that it refused `cool` for its job
   (`# bad cmd cool: ...` or `# cool needs ...`) `CMD_REFUSE_MAX` = 3 times without acting on the job in between,
   the hub stops re-sending: it ends the job (manual or auto; no `cool off`, the robot never left), sends the armband
   `cooling {on:false}` if it had sent `cooling on`, raises the alert **`cmd_refused`**, and does not auto-dispatch
   that robot to that worker for `REFUSE_HOLD_MS` = 5 min of the robot's clock (`/api/state` `refuse_hold`), so a
   refused job neither keeps the robot idle nor blocks dispatch for other workers. The alert clears when the hold
   is over (then auto dispatch may try that pair again) or when the robot goes to / cools that worker after all.
   Device logs travel on Serial and the simulator only (not on MQTT), so over MQTT the hub relies on sending only
   commands the firmware takes: it never dispatches to an armband whose id is not a valid target (1-23 bytes).
9. **Adopt.** If the hub starts while a robot is already `going`/`cooling` (or a robot comes back from offline that
   way), it adopts that job (not within 30 s after it told that robot to stop, not for a silent target, and not
   while `robot_not_arrived` says that robot never reached that worker and it still reports `going` to it). A job
   adopted while its target is at priority 1 counts as an environment-only job (`env_job`, rule 3b).
10. **Manual.** Dashboard / API `cool on` creates a manual job: rule 2 applies, rules 3-5 do not
    (it stays until Stop; rule 8's refusal limit does apply). Manual Stop releases the job and pauses auto dispatch
    to that worker for 5 min of device time, so the robot is not sent straight back (this hold applies even at
    `danger`).

The dashboard shows `OFFLINE` after 10 s without a message (`OFFLINE_MS`); the policy acts at 30 s, so a short
Wi-Fi drop-out only greys the card. Constants: `CALM_HOLD_MS`, `MIN_COOL_MS`, `REDISPATCH_COOLDOWN_MS`,
`LIVENESS_MS`, `LIVENESS_REAL_MIN_MS`, `ENV_STALE_MS`, `CMD_REFUSE_MAX`, `REFUSE_HOLD_MS`, `CLOCK_SLACK_MS`,
`ENV_JOB_MAX_MS`, `ARRIVE_MAX_MS`, `RELEASE_HOLD_MAX_MS`,
`BODY_REASONS`, `ROBOT_REASONS`, `ENV_REASONS`, `ENV_DISPATCH_SRC` at the top of `hub.py` (also in `/api/state` `policy`,
incl. `arrive_max_s` 900 and `release_hold_max_s` 900; rule 3b as `policy.env_only`: `dispatch_wbgt_src` `["local"]`,
`priority` 1, `max_cool_s` 600, `max_job_s` 900, `preempted_by_priority` 2, `site_wbgt_dispatch` false, `advisory`
`heat_advisory`).

Every decision is stored as an event with `dev: "hub"` (`dispatch` (with `priority`), `release`, `release_held`,
`preempt` (with the new worker's `priority`), `manual_dispatch`, `manual_stop`, `dispatch_adopt`, the alerts
`target_offline`, `robot_offline`, `env_stale`, `cmd_refused`, `robot_not_arrived`, `data_missing`, `fall_help`
(section 8) with `alert_clear` when one ends, and the advisory `heat_advisory` with `advisory_clear`;
alert and advisory events carry `alert` and `about`) and every command sent is stored in the `cmds` table. Active
alerts are in `/api/state` `alerts`, active advisories in `advisories`.

**Commands the hub sends** all follow the firmware's strict parser (`lib/core/json_io.cpp`): `"v":1` and
`"type":"cmd"` always, `cooling` / `cool` with a bool `on`, `cool` with `on:true` always with a string `target` of
1-23 bytes (UTF-8; the firmware's device ids are `char[DEV_ID_MAX]` with `DEV_ID_MAX` 24), `vibrate` with a string
`pattern`, the demo commands of section 8 (`demo`, `scn`, `fall`) as that section says, and `calib` with a
`pose` of `stand`/`sit`/`lie`/`rest_hr`/`shade`/`sun`/`clear`/`show`/`wizard`/`cancel` (section 7). A device that refuses a command logs `# bad cmd ...`; the hub counts those lines as
`counts.cmd_rejected` in `/api/state` and logs them (and a robot refusing `cool` for its job ends it, rule 8).

## 6. Storage (SQLite, `hub/data/safedor.db`, gitignored)

| Table | Content |
|---|---|
| `telemetry` | `run, dev, ts, t, ts_rx`, every contract field except `acc`, `demo`, `fall_st`, `fall_left_s` as a column (`why`, `sensors` as JSON text; `acc`, the `demo` object and the fall fields are kept only in `raw`; the latest values are in `/api/state` `devices.<dev>.telemetry`), `demo_sim` (demo marker computed by the hub: `NULL` = demo off; demo on = `demo.sim` joined with `,`, e.g. `hr,skin,core`, `""` = none: those values came from the band's virtual worker, they were not measured), `truth_hr, truth_core, truth_skin` (simulator only), `raw` JSON. `/api/history` and the CSV exports return every column except `raw`, so `demo_sim` too. |
| `events` | `run, dev, ts, t, ts_rx, seq, ev, risk, prev, mode, target, detail, raw` (hub decisions: `dev='hub'`) |
| `status` | `run, dev, ts_rx, role, fw, online, uptime_s, sim, ip, bat_v, rssi, sensors, raw` (`io` only in `raw`; latest in `/api/state` `devices.<dev>.status`) |
| `cmds` | `run, dev, t, ts_rx, origin (auto/manual/env), cmd, sent, raw` |

`run` = the hub start time (ms). The simulator always starts at the same simulated clock, so the
dashboard and the API show the current run only; add `all=1` for every run.

Export: dashboard API `GET /api/export.csv?dev=arm-02`, or offline:

```powershell
python tools\export_csv.py --runs                              # list runs
python tools\export_csv.py --dev arm-02 --out arm-02.csv       # latest run
python tools\export_csv.py --events --all-runs --out events.csv
```

## 7. HTTP API

| Method + path | Returns |
|---|---|
| `GET /` | Dashboard (also `/app.js`, `/style.css`) |
| `GET /api/state` | Latest state: per device latest telemetry + status, `age_ms` (device-time ms since its last message), `pace`, `online`, `unavailable` (robots: offline for the policy), `msgs`, `lost`, `warn_since`, `need_since`, `route`, recent `#` logs; `dispatch` jobs (with `calm_since` = since when the target has had no body-level need, `cool_start`, `hold` = why a release is held, `hold_since`, `danger_seen`, `need` = `body` / `env` / `calm` (the target's current need), `env_job` = dispatched for an environment-only need, `body_seen`, `refused` = refusals in a row), `hold` (manual stop) and `cooldown` (after auto release) as `{arm: until}` on that armband's clock, `cooldown_env_only` (the cooldowns that block only environment-only re-dispatch), `refuse_hold` (`{robot: {target, until}}` on the robot's clock, rule 8), `alerts` (active hub alerts: `alert`, `dev`, `since`, `detail`), `advisories` (active `heat_advisory` per worker, same fields), `env`, `env_stale` (reason or `null`), `counts` (incl. `bad`, `nonfinite`, `cmd_rejected`), `sources`, `sim` (exe, body model passed, `arm_sensors`), `policy` (incl. `env_only`, rule 3b), `speed`, `now_t` (newest device time, header clock only) |
| `GET /api/history?dev=arm-02&since=<t ms>&limit=2000[&all=1]` | `{"dev","rows":[...]}` telemetry rows (oldest first, the latest `limit` rows) |
| `GET /api/events?limit=100[&dev=arm-02][&all=1]` | `{"events":[...]}` newest first |
| `GET /api/stream` | Server-Sent Events: every ingested message (+ `_t`, `_rx`), hub decisions, and `{"type":"cmd",...}` for each command sent. Keep-alive comment every 15 s. |
| `POST /api/cmd` | Body `{"dev":"arm-02","cmd":"vibrate","pattern":"test"}` (any command from DATA-CONTRACT.md; `v` and `type` are added). 200 sent, 400 bad request (also a bad `Content-Length`, a body that is not strict JSON such as `NaN`, one nested too deep, or a command the firmware would refuse: `cooling`/`cool` without a bool `on`, `cool` `on:true` without a string `target`, `cool` with a `target` longer than 23 bytes (UTF-8; no device id is longer), `vibrate` without a `pattern` of `caution`/`warning`/`danger`/`test`, `profile` with a non-number `hr_rest`/`age` or an unknown `work`, `demo` without a bool `on` or with a `ttl_s` that
is not a whole number 60-7200, `scn` without a `name` of `fever`/`dehydrated`/`heatstroke`/`clear`, `fall` without an
`action` of `test`/`cancel`, `calib` without a `pose` of `stand`/`sit`/`lie`/`rest_hr`/`shade`/`sun`/`clear`/`show`/`wizard`/`cancel`), 404 unknown device, 502 the command to `dev` itself was not delivered. 200 / 502 depend on that command only: side commands the hub sends with it (the armband's `cooling off` on a robot Stop or re-target) that cannot be delivered, e.g. a manual job whose armband is dead, are listed in `warnings` (a 200 can carry them). |
| `GET /api/export.csv?dev=arm-02[&all=1]` | CSV download |

Examples:

```powershell
curl.exe -s http://localhost:8080/api/state
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"robot-01\",\"cmd\":\"cool\",\"target\":\"arm-03\",\"on\":true}" http://localhost:8080/api/cmd
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"robot-01\",\"cmd\":\"cool\",\"on\":false}" http://localhost:8080/api/cmd
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"arm-02\",\"cmd\":\"vibrate\",\"pattern\":\"test\"}" http://localhost:8080/api/cmd
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"arm-02\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":900}" http://localhost:8080/api/cmd
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"arm-02\",\"cmd\":\"scn\",\"name\":\"fever\"}" http://localhost:8080/api/cmd
curl.exe -s -X POST -H "Content-Type: application/json" -d "{\"dev\":\"arm-02\",\"cmd\":\"fall\",\"action\":\"test\"}" http://localhost:8080/api/cmd
```

The device receives e.g. `{"v":1,"type":"cmd","cmd":"cool","target":"arm-03","on":true}`.

**Band calibration (`calib`).** `{"dev":"arm-01","cmd":"calib","pose":"stand"}` makes the armband capture one item
(`stand`/`sit`/`lie` 5 s gravity vector, `rest_hr` 60 s resting HR, `shade`/`sun` 5 s light level) or run `clear`,
`show`, `wizard` (its own OLED wizard), `cancel`; it answers with `calib` events (`stand start 5 s`, `stand ok 5.0 s`,
`sit fail moving`, ...), telemetry gets `pose` / `tilt`, status gets the stored `calib` list. The hub only forwards
and stores them (events table; `pose` / `tilt` / `calib` stay in `raw`). Guided wizard for a demo:
`python tools\band_calibrate.py` (hub mode: POST `/api/cmd`, events + telemetry from `/api/stream`; `--dev arm-01`
when several armbands, `--serial COM8` without the hub, `--steps stand,sit,lie,shade,sun,rest_hr`, `--show`,
`--clear`, `--check-only`, `--band-wizard`; see `--help`).

**BLE distance (experiment, 2026-12-17).** The kit band (`armband_kit`, `BLE_BEACON=1`) also advertises
`SF-<dev>` over BLE every 100 ms (non-connectable; `firmware/src/drivers/ble_beacon.h`). `python
tools\ble_range.py` (hub venv, needs `bleak`) scans with the laptop's Bluetooth and turns the median RSSI of
the last 5 s into metres (`d = 10^((A - rssi) / (10 n))`), with zones NEAR < 1 m, MID 1-3 m, FAR. Calibrate
in the room: `--calibrate 1.0` (band 1.0 m away, 15 s) sets `A`, a second distance (`--calibrate 3.0`) fits
`n`; stored in `data\ble_cal.json`. `--truth 2.0` measures the error at a known distance. Not UWB: signal
strength only, so the body, the band's side and walls move it by a factor 2-3; Windows reports only ~1
advertisement per second per device, so a reading settles in a few seconds. `--web` also serves one big number
(distance, zone colour) at `http://127.0.0.1:8099/`, readable across the room (`--bind 0.0.0.0` to open it
on a phone on the same network); a running page picks up a `--calibrate` done in another window. `--mqtt`
(broker `127.0.0.1:1883` by default) sends each band its distance once a second as `cmd pos`: the band then
knows when the wearer walks somewhere and stops reading the steps as hammering (ALGORITHMS.md section 18). The hub
does not use it yet.

### Live map (multi-pole)

On Windows, double-click `hub/start-live-map.cmd` and choose local, LAN or simulation.
It reuses the running single-pole scanner on 8099 when available.

From the team worktree's `armband-system\hub` directory, use the hub Python:

    $py = "$HOME\.venvs\safedor-hub\Scripts\python.exe"
    & $py tools\ble_map.py --sim
    # Or, while the one-pole --web tool is already running on 8099:
    & $py tools\ble_map.py --reuse-range --dev arm-fab0 --lan
    # Or, with the laptop adapter free:
    & $py tools\ble_map.py --lan --dev arm-fab0

Run one map command at a time. Open http://127.0.0.1:8098/ for status or
http://localhost:8081/judge/views/live-map.html for the map. Leave the hub on 8081
running. Default access is local only. Add `--lan` only on a trusted network. All
POSTs and remote requests require the startup token. HTTP is unencrypted. Keep
the printed phone link private. Firewall decisions belong to the laptop owner.
If Wi-Fi isolates clients, use a private hotspot. Use `--no-scan` for remote poles only.

Put three receivers on separate tables in a wide triangle, above the table clutter.
Keep a clear path to the band. In Place poles, enter the printed token, drag each marker
to the correct table and save. Extra devices appear unplaced until added. A rough sketch
is enough to try proximity. For metric distances, measure the room and receiver positions
and use `data\room.json` (example in tools, top-left origin, metres, y down). Back up a
custom layout before editing. Saving resets the in-memory filter and history.

On each additional PC (change the ID for each pole):

    & $py tools\ble_range.py --calibrate 1.0
    & $py tools\ble_range.py --calibrate 3.0
    & $py tools\ble_range.py --pole pc-2 --label "PC 2" --report http://MAIN-IP:8098 --token TOKEN --dev arm-fab0

Calibrate the main PC too, then start the map. Skip calibration if no reference is
available and expect larger errors. On Android Chrome open the printed phone link,
tap Start, keep the page visible and calibrate at 1 m if possible. For a second
phone change the id to phone-2. Requires Bluetooth, Location, Nearby devices permission,
Web Bluetooth Scanning and a secure context. Experimental Chrome features may be
required. Prefer PCs when unavailable, including iPhones. The phone page lists details.

BLE signal strength typically gives only zone-level estimates (allow roughly 1–3 m
or worse, about 5 s to settle). Bodies and walls can shift RSSI 5–10 dB. A single
pole gives a ring, two allow mirrored solutions, three work best off a straight line.
The circle is model spread. An assumed room scale adds unknown error. Simulation only.
Not safety-certified.

By default the map reads selected activity fields from `/api/state` and never writes
locations to the hub. `--hub ""` disables polling. `--mqtt` is optional for direct
band motion feedback. Stop any other pos sender first. No flashing is required to
view the map. Never enable two senders. Older firmware reads only the distance.

Location is kept in session memory. Only explicit `--publish DIR` exports current
positions and an optional room image, without trail or dwell. Publishing under
`judge-view\live` exposes them to everyone with hub or tunnel access. Use a clean
directory and stop with Ctrl+C. After a forced exit check for leftover files.

**Work task and raw IMU recording.** Armband telemetry may carry `work_task` (`hammer` / `carry` / null, ALGORITHMS.md section 18); the hub stores it in `raw` like `pose`. To tune those rules, `python tools\imu_record.py --serial COM8 --plan still:20,walk:40,carry:40,hammer:60` records labelled samples straight from the band (stop `hub.py --serial` first: the tool needs the port). If a band records while the hub reads its port, the hub counts the `# imu` / `# wt` lines (`counts.imu_rec`) and does not keep them as the device's log lines.

## 8. Dashboard

- One card per worker, ordered by device id (no ranking). Band colour + big level = `risk`; "because ..." = `why`.
- Heart rate with **trusted / untrusted** (untrusted HR is not used for core) and signal quality.
- Core temperature labelled **ESTIMATED** with +-1 SD (`sqrt(core_var)`): it is computed from heart rate, not measured.
- PSI gauge 0-10, skin temperature, activity level, **WBGT (ESTIMATED)** against the Thai limit for the
  current work level (light/rest 34, moderate 32, heavy 30) with its source (`local` / `site`), heat index,
  air temperature and humidity (`amb`, `rh`: from the band when `sensors.amb`, else the site values),
  activity level with arm motion in g (`act_lvl`, `act`) and the accelerometer X/Y/Z (`acc`, 2 s mean),
  state (worn / working / resting / removed), ROBOT COOLING badge, battery / RSSI, last-seen age.
- Charts (hand-drawn canvas): HR, core with uncertainty band, WBGT vs limit. In simulation the true
  values (`_truth`) are drawn dashed, and the purple SIM TRUTH strip shows the current error and the
  mean error over the last 30 min: an honest view of how good the estimates are. Values from the demo virtual worker
  (`demo.sim` live, `demo_sim` in the history) are drawn as a teal `demo SIM` line: never as trusted HR or untrusted
  dots, no core uncertainty band, and they are left out of the SIM TRUTH errors (the strip says the shown value is
  the virtual worker's).
- Robot panel: mode, target, fan, its own weather sensors, current job and release countdown (or "release held"
  and why), UNAVAILABLE while the robot is offline, manual "Send robot" / "Stop / return" (a Stop whose armband
  `cooling off` could not be delivered says so as a warning).
- Amber **heat advisory** banner (under the alerts) for `heat_advisory`: the worker, the WBGT and its source, the Thai
  limit, why no robot is there and the advice (shade, rest, water, lighter work); the worker's card gets a
  `SHADE / REST` badge. The robot panel says when a job is environment-only and leaves after 10 min of cooling (at
  the latest 15 min after the dispatch), and how long a held release may last.
- Red alert banner at the top for the hub alerts `target_offline`, `robot_offline`, `env_stale`, `cmd_refused`,
  `robot_not_arrived`, `data_missing`, `fall_help` (with since when);
  workers whose WBGT depends on a stale site env get a `WBGT UNKNOWN` badge and "UNKNOWN" instead of the WBGT limit
  line: a missing WBGT reason does not mean calm.
- Site environment panel (STALE when `env_stale`), event feed (risk changes, removed/worn, fall, rest, robot mode,
  hub decisions; alerts in red, pre-emptions in orange).
- Controls per worker: vibrate test, profile (resting HR, age, work level).
- Avatar per worker (small inline SVG, outline = risk colour, the band highlighted on the upper arm): standing at
  rest, walking for `act_lvl` light / moderate (CSS leg swing, off under `prefers-reduced-motion`), arms up for heavy,
  lying down while `fall_st` is `check` / `countdown` / `help`, grey with the band on the ground when `removed`.
- Hardware row: chips PPG/HR, Skin, IMU, Air, Globe, Light (`sensors.*`), Vibrator, Buzzer, Button, OLED (status `io.*`):
  green = fitted (true), teal `SIM` = the field comes from the demo virtual worker (`demo.sim`: `hr` -> PPG/HR,
  `skin` -> Skin), struck through = not fitted (false), plain = not reported (older firmware, no status yet).
  Tooltips explain each chip.
- Demo: teal `DEMO m:ss · fever + heatstroke` badge in the band (time left counted down locally between messages,
  scenarios in the order added); a teal `SIM` tag on heart rate / core / skin when that field is in `demo.sim`.
- Fall banner under the band from `fall_st` / `fall_left_s` (counted down locally): check "Fall? checking movement
  N s", countdown "Fall detected: help in N s - press the band button to cancel", help (dark red, pulsing) "HELP:
  worker may be down". The hub alert `fall_help` is in the red alert banner too.
- Demo controls (collapsed "Demo (virtual worker, fall test)" per worker): Demo on (5 / 15 / 30 / 60 min) / off,
  Fever, Dehydrated, Heatstroke, Clear, Heavy work / Work auto (the existing `profile` `work` override, the Controls
  form follows), Fall test, Cancel alert. Each is one `POST /api/cmd`; the buttons are disabled while it is in
  flight and the answer (or the error) shows under them. After this panel's Heavy work, Demo off also sends
  `profile` `work` `auto` ("Demo off + Work auto"), else the band would keep the heavy override (heavy WBGT limit,
  heavy-work risk) on real data. If the demo ends by its timer instead, the card's activity line says the demo's
  heavy work override is still on until Work auto (this browser only: the band does not report the override).

### Demo mode and fall flow (contract, firmware + hub)

Commands (hub -> armband, `"v":1` required):

| `cmd` | Fields | Effect |
|---|---|---|
| `demo` | `on` (bool), `ttl_s` (optional int 60-7200, default 900) | Virtual worker on for `ttl_s` s; `on:false` = demo off + all scenarios cleared |
| `scn` | `name`: `fever`, `dehydrated`, `heatstroke`, `clear` | Add a scenario (several may be active; `clear` removes all); turns demo on with the default ttl if it is off |
| `fall` | `action`: `test`, `cancel` | `test` = start the fall flow as if a fall was detected (src `demo`); `cancel` = cancel a check / countdown or clear HELP (by `hub`) |

Heavy work is not a scenario: it is the existing `{"cmd":"profile","work":"heavy"}` work override.

Telemetry (armband), always present: `demo` = `null` or `{"left_s": int, "sim": [...], "scn": [...]}` (`left_s` =
seconds until demo turns itself off; `sim` = fields whose value comes from the virtual worker, a subset of `hr`,
`skin`, `core`; `scn` = active scenarios in the order added), `fall_st` = `none` | `check` | `countdown` | `help`,
`fall_left_s` = seconds left in check / countdown, else `null`. `sensors.*` keep meaning "hardware present": a
simulated sensor stays false and is listed in `demo.sim`. Status (armband): `io` = `{"vib", "buzzer", "button",
"oled"}` bools, true = fitted / found.

Events (`ev` + `detail`): `fall` (`tree` | `rule` | `tree+rule` | `demo`: a candidate started the flow),
`fall_cancel` (`moved` | `button` | `hub`), `help` (the fall's src: the countdown ran out, the worker may be down),
`help_clear` (`button` | `hub`), `demo` (`on 900 s` | `off hub` | `off timeout`), `scn` (the scenario name).

Fall flow: still-check 5 s then countdown 10 s with demo on (15 s and 30 s with demo off); moving (> 0.30 g for 2 s)
during the check cancels (`moved`); a short button press during check / countdown cancels (`button`); a long press
(>= 3 s) during help clears it. Countdown: buzzer beep each second + vibrate; help: repeating buzzer + vibrate.

**Hub alert `fall_help`.** The band's `help` event raises the hub alert `fall_help` for that worker (once; also from
telemetry `fall_st` `help` when the event was lost). It clears on the band's `help_clear` or `fall_cancel` event, or
when its telemetry reports another `fall_st` (back to `none`). Telemetry without `fall_st` (older firmware) changes
nothing. The hub stores the computed column `demo_sim` for the demo (section 6); the fall fields stay in `raw`.

**Demo risk and the robot (decided on purpose).** The hub treats a demo band's risk like any other: a demo fever or
heatstroke at warning / danger with a body reason dispatches the robot, because the stage demo is meant to show the
whole chain band -> hub -> robot. The `dispatch` event says so: its detail ends with `; DEMO: hr,skin,core from the
band's virtual worker`. Demo turns itself off after `ttl_s` (at most 2 h), and the normal release rules then apply
to the band's real data.
- Footer: "No location. No productivity score. Raw sensor streams stay on the armband."

## 9. MQTT test path on one PC (no boards)

```powershell
python -m venv C:\Users\User\.venvs\safedor-hub                    # outside the project folder
C:\Users\User\.venvs\safedor-hub\Scripts\python.exe -m pip install -r hub\requirements.txt
$py = "C:\Users\User\.venvs\safedor-hub\Scripts\python.exe"
cd hub
& $py tools\local_broker.py --bind 127.0.0.1 --port 18830          # terminal 1: broker
& $py hub.py --mqtt 127.0.0.1:18830 --port 8091                    # terminal 2: hub
& $py tools\sim_to_mqtt.py --broker 127.0.0.1:18830 --speed 30     # terminal 3: 3 simulated boards
```

Open `http://localhost:8091/`. `sim_to_mqtt.py` also takes `--seed N`, `--body jos3|simple` (passed only if the
simulator has `--body`) and `--arm-sensors` / `--arm-no-globe` (same defaults as `hub.py --sim`: the armbands have
their own globe). Add `--start now` to `sim_to_mqtt.py` to run the simulated clock on the PC's
local time (handy next to a real board; the weather follows the time of day, so at night nothing heats up).
Without it the simulator starts at 2026-12-16 08:00, which is fine too: the hub compares no clocks between devices.
`sim_to_mqtt.py` publishes exactly what a board publishes
(telemetry/event, retained status, retained `online:false` Last Will) and feeds `.../<dev>/cmd` and
`safedor/v1/site/env` back into the simulator's stdin, so dispatch, cooling, env and manual commands
all travel through the broker.

## 10. Real boards

### USB (simplest, one laptop)

1. Flash the board (see `WIRING.md` / README). Close the PlatformIO serial monitor (only one program can open a COM port).
2. Find the port: Device Manager > Ports, or `pio device list`.
3. `python hub.py --serial COM5 --serial COM6` (needs `pip install pyserial`, or use the venv above).
   The hub opens the port with DTR/RTS low so the ESP32 is not reset or put in boot mode.

### Wi-Fi + MQTT

1. **Network.** The XIAO ESP32-C3 / S3 only use **2.4 GHz** Wi-Fi. Put the laptop and the boards on the same
   2.4 GHz network. A phone hotspot works well at a hackathon (iPhone: turn on "Maximize Compatibility";
   Android: set the band to 2.4 GHz). Venue Wi-Fi with a captive portal or client isolation will not work.
2. **Laptop IP.** `ipconfig` -> "IPv4 Address" of the Wi-Fi adapter, e.g. `192.168.1.10` (phone hotspots often use `172.20.10.x`).
   Put it as the MQTT host in `firmware/include/secrets.h` (copy of `secrets.example.h`, gitignored), with the Wi-Fi name and password.
3. **Broker on the laptop** (pick one):
   - **Mosquitto** (EPL-2.0, recommended for long runs): install from mosquitto.org; Mosquitto 2.x only listens
     on localhost by default, so start it with a config file containing
     `listener 1883 0.0.0.0` and `allow_anonymous true`, e.g. `mosquitto -c mosquitto.conf -v`.
   - **amqtt** (MIT, pure Python, already in requirements.txt): `python tools\local_broker.py` (0.0.0.0:1883).
4. **Firewall.** Allow inbound TCP 1883 on the private network (Windows asks the first time; choose Private).
   Also 8080 if phones should open the dashboard (`--bind 0.0.0.0`).
5. **Hub.** `python hub.py --mqtt 127.0.0.1:1883` (the hub runs on the same laptop as the broker).
6. **Check.** The board's serial log should show Wi-Fi + MQTT connected; the dashboard shows the device within 2 s.
   Without NTP (`tsync:false`) the hub stamps its own receive time.

## 11. Self test

```powershell
python tools\selftest.py                     # real simulator if built, else fake device
python tools\selftest.py --fake              # force the Python fake device
python tools\selftest.py --speed 200 --duration-min 240 --tmp C:\some\scratch\folder
python tools\selftest.py --sim-exe C:\scratch\program.exe --body simple --seed 3
python tools\selftest.py --sim-exe C:\scratch\program.exe --arm-no-globe   # armbands on the site WBGT
```

`--body` (default `jos3`; `none` = do not ask) goes through `hub.py --sim --body` and reaches the simulator only if
it has that option; the self test prints which body model ran. `--seed` (default 1) is used for the hub run and
for the uncooled run below. `--arm-sensors` (default `hub.py` `DEFAULT_ARM_SENSORS`, with the globe) or
`--arm-no-globe` sets the armband sensors of the hub run and of the uncooled run. Use `--sim-exe` with a copy of
`program.exe` when another program may rebuild the simulator meanwhile (Windows locks a running exe).

It starts `hub.py --sim` on a free port with a throw-away DB, checks `/`, `/api/state`, `/api/stream`,
`/api/history`, `/api/events`, `/api/export.csv`, `POST /api/cmd`, waits for the shift to end, stops the hub
with Ctrl+Break, and checks the database: telemetry from all 3 devices; arm-02 reaches warning/danger;
robot dispatched to arm-02 and goes going -> cooling; arm-02 gets `cooling`; arm-02's `wbgt_src` is `local` with its
own globe (never `site`), or `site` with `--arm-no-globe`; no auto dispatch or pre-emption whose target had neither a
body reason nor WBGT by its own globe (the stored telemetry at that time is checked); no auto job with a body reason
keeps the robot more than `MIN_COOL_MS` + `CALM_HOLD_MS` + 3 min after its worker's last body reason (band-removed
time excluded, but only up to `RELEASE_HOLD_MAX_MS`); no pure environment-only job (dispatched at priority 1, no body
reason during it) lasts more than `ENV_JOB_MAX_MS` + 1 min (band-removed time counted). Every
dispatch and release is printed with the true core at that time, plus the count of dispatches, releases,
pre-emptions and advisories in the 4-h run;
the fall flow (arm-03's scheduled fall gives a `fall` event with a contract detail, `tree` / `rule` / `tree+rule` /
`demo`; arm-02, whose full_shift has no fall, never reaches `help`; every `help` ends with `help_clear`, every
`fall_help` alert is cleared and the last `fall_st` is `none`: the self test answers a `fall_help` alert that is
5 min old (device time) with `fall` `cancel`, like a supervisor pressing Cancel alert, since the simulator has no
button); `/api/history` rows and the CSV header carry `demo_sim`; vibrate round trip; no command refused by a device
(`cmd_rejected` = 0); bad
`Content-Length` / `since=inf` / `NaN` body / `cool` target over 23 bytes answered with 400; `/api/state` is strict
JSON. It also prints the
estimate-vs-truth errors.

**Cooling effect, measured honestly.** "Risk falls after cooling" proves nothing in `full_shift` (the scheduled
breaks lower the risk too), so the self test runs arm-02 a second time straight from the simulator: same scenario,
seed, sensors and body model, but no hub and no commands (no robot, no cooling). Separate checks: the hub dispatched
the robot; the run covers 30 min after the dispatch; arm-02 was really cooled in that window; the uncooled run
completed; both runs have the same true core at the dispatch (same seed: the comparison is fair); and the true core
(`_truth.core`) 30 min after the dispatch is **lower in the cooled run**. Only the direction is asserted; the
measured difference, the minutes of cooling in the window, the largest difference and the armband's estimated core
are printed (the size depends on the body model and the policy's release time).

Then in-process checks on `hub.py` (no web server):
- hostile lines (wrong types, deep nesting, NaN, huge numbers, lone surrogates) through direct ingest, the MQTT
  callback and the simulator reader thread, with valid lines still ingested and stored afterwards;
- the dispatch policy on synthetic timelines (10 min minimum cooling, 10 min re-dispatch cooldown, danger bypass,
  heat index alone, a real-clock armband next to a simulated robot);
- clock skew: after a release stamped 3 s ahead of the devices' next messages, a robot report still saying
  `cooling` is not adopted as a new job and the re-dispatch cooldown holds (this check fails on the hub before the
  `CLOCK_SLACK_MS` fix);
- environment-only need (rule 3b) in the fake world: site WBGT alone and heat index alone never dispatch in 30 min and
  raise `heat_advisory` at once; the same site WBGT with `psi` dispatches at once (priority 2) and clears the advisory;
  WBGT by the worker's own globe dispatches at priority 1, the job ends 10 min after cooling started, the next
  dispatch comes 10 min after the release (advisory meanwhile), and the robot is not on that worker all the time; a
  body reason during such a job keeps the robot until 120 s after it ends; a body reason right after a pure
  environment-only job gets the robot at once (no cooldown wait), also when that job ended while the worker was at
  caution or after its globe failed (site WBGT; the environment-only cooldown follows how the job was dispatched);
  a worker at warning from core takes the robot from an environment-only job at once (rule 5; the pre-empted worker
  keeps its advisory, gets no cooldown, is served next; no ping-pong), but not from a job with a body reason; an
  environment-only job whose armband is removed (60 min) or whose globe fails is not held (no `release_held`) and
  ends at its 10 min of cooling, and a worker at warning from core takes the robot from it at once; a synthetic robot
  stuck `going` (it ignores `cool off`): the environment-only job ends 15 min after the dispatch with
  `robot_not_arrived`, the stuck robot is not adopted again, the alert clears when it is back `idle` and the worker
  is served again; a job with a body reason whose armband is removed: `release_held`, released after 15 min with
  `data_missing` and no cooldown, dispatched at once when the band is worn again with a body reason (alert clears);
- a **fake world**: `tools/fake_device.py` devices stepped in-process on a test clock (`hub.clock`), so hours of
  policy run in seconds without waiting: target armband silent while cooled (`target_offline` after 30 s, cool off,
  no dispatch while silent, alert clears), robot silent (`robot_offline`, cooling off, unavailable, no dispatch,
  back to work), manual job kept with a silent target; pre-emption (WBGT-only job pre-empted by danger at once,
  robot re-targets, no ping-pong for 10 min, then the second pre-emption, manual jobs not pre-empted; the WBGT-only
  job is an own-globe one, since site WBGT alone no longer dispatches); stale site
  env (only globe source silent: `env_stale` alert, the armband really loses WBGT, no release in the gap where an
  identical control run released, release only after 120 s of calm with data); the command contract (every command
  sent passes the firmware rules and the fake devices' strict parser; `POST /api/cmd` answers 400 for bad ones,
  including `cool` targets over 23 bytes counted in UTF-8; a manual Stop whose armband cannot be reached answers 200
  with a warning, 502 only when the addressed device itself is not reached); a robot that refuses `cool` (a ghost
  job for a 30-char target, and an auto job refused by "other firmware"): 3 sends then no more, `cmd_refused` alert,
  the waiting worker dispatched at once, no auto re-dispatch of the pair during the 5 min hold, alert clears after it;
- demo mode and fall flow (section 8): `check_cmd` on 24 `demo` / `scn` / `fall` cases (`ttl_s` 59, 7201, 900.0,
  `"900"`, `true` refused); `normalize()` on wrong-typed `demo`, `fall_st`, `fall_left_s`, status `io` (unknown fields
  kept); the `fall_help` alert from synthetic lines (raised once on `help`, cleared by `help_clear`, `fall_st` `none`
  and `fall_cancel`, raised from `fall_st` `help` alone, unchanged by telemetry without `fall_st`); and end to end
  with the fake device: `POST /api/cmd` demo / scn / profile work reach the band (`demo.scn` in order, `demo.sim`
  exactly `hr`, `skin`, `core` on a band without PPG / skin sensor, `act_lvl` heavy, status `io`; bad ones 400 and
  not sent), fall test with demo on -> help after 5 + 10 s -> alert, fall cancel -> `help_clear` -> alert cleared,
  `scn` `clear` -> demo still on with no scenario and `demo.sim` still `hr`, `skin`, `core`, demo off -> `demo` null
  and the simulated `hr` / `skin` null again; the stored rows carry `demo_sim` `hr,skin,core` while demo is on and
  `NULL` before and after.

With `--fake` the live fake devices also send the hostile lines (`fake_device.py --poison`, or env
`SAFEDOR_FAKE_POISON=1`). For a drop-out by hand: `fake_device.py --silent 40-46` (minutes after start), or env
`SAFEDOR_FAKE_SILENT="robot-01@40-50"` with `hub.py --sim --sim-exe tools\fake_device.py`.
Exit code 0 = all PASS. The temp folder is deleted on success.

## 12. Troubleshooting

| Symptom | Fix |
|---|---|
| `Simulator not found` | Build: `cd firmware; & "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e native`, or use `-Fake`. |
| `cannot listen on 127.0.0.1:8080` | Another hub is running, or use `--port 8081`. |
| Dashboard "reconnecting ..." | The hub stopped; it reconnects by itself when the hub is back. |
| Worker card grey / OFFLINE | No message for 10 s of device time, or the board's MQTT Last Will fired. |
| Alert `target_offline` | The robot's target armband was silent 30 s: cooling stopped, robot sent back. Check the worker and the armband (battery, Wi-Fi). Clears when it reports again. |
| Alert `robot_offline` / robot UNAVAILABLE | Robot silent 30 s: no dispatch until it reports again. Check its battery / Wi-Fi. |
| Alert `env_stale`, badge `WBGT UNKNOWN` | The globe source (robot) stopped reporting: armbands without a globe lose WBGT after 120 s. Their risk may be too low; cooling jobs are not auto-released meanwhile. |
| Amber `heat_advisory`, badge `SHADE / REST` | A worker is at warning from the environment only (site WBGT, heat index, or an own-globe worker after its 10-min robot job). The robot cannot cool a hot site: move the worker to the shade, rest, water, lighter work. Clears when the warning or its reasons change. |
| `cmd_rejected` counter grows | A device refused a command (see its `# bad cmd ...` log in `/api/state`): hub and firmware disagree on the command format. |
| Alert `cmd_refused` | The robot refused `cool` for its job 3 times: job ended, not re-sent, that robot/worker pair not auto-dispatched for 5 min. Check the robot's `# bad cmd cool ...` log (firmware and hub versions). |
| Alert `robot_not_arrived` | The robot did not report `cooling` 15 min after a dispatch: check it (stuck, path blocked, battery). An environment-only job was ended; a job with a body reason is kept. Clears when the robot cools someone or is back idle. |
| Alert `data_missing` | A job with a body reason had its release held 15 min (armband removed, WBGT unknown): the robot was released. Check the worker in person. Clears when the armband reports with data again. |
| Alert `fall_help`, red `HELP: worker may be down` banner | The band's fall countdown ran out with no response. Go to the worker now. Clears when the worker long-presses the band button (help_clear), or with "Cancel alert" in the card's Demo controls (`fall` `cancel`). |
| `DEMO` badge, teal `SIM` tags | Demo mode: the band's virtual worker fills the values it cannot measure (`demo.sim`). It turns itself off after its time; "Demo off" ends it at once. |
| WBGT "--", source `none` | No globe data: the robot (or site env) is not reporting yet. |
| `bad lines` counter grows | A device prints non-JSON text without `#`, or lines with wrong types / too deep; see `bad_samples` in `/api/state`. |
| `nonfinite` counter grows | A device sends `NaN` / `Infinity` (not JSON). The hub stores `null`; fix the firmware to print `null`. |
| Serial port busy | Close the PlatformIO monitor / Arduino IDE. |

Privacy: no location, no productivity score, no worker ranking. Raw PPG / IMU sample streams stay on the armband; the
hub only receives the summary values in DATA-CONTRACT.md (`acc` is a 2 s mean).
