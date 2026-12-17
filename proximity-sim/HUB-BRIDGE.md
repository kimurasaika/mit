# Live hub bridge (`proxsim/hub_bridge.py`)

**Hackathon simulation and demo bridge. Not safety-certified. Not validated.** It shows how proxsim's
GO / SLOW / STOP decisions could use live armband health and warn the worker through the armband. It is
not a safety function and must not be used as one.

## What it does

proxsim runs the vehicles, the radio ranging and the safety controller. The SafeDor hub
(`armband-system/hub/hub.py`, another session's work, used read-only) collects the armband and robot
messages. The bridge connects the two, live:

1. **Health in.** `HubFeed` reads the hub's live stream (SSE `GET /api/stream`, or MQTT). `HubHealth`
   turns the latest armband telemetry into `types.HealthState` for proxsim. The protective distance
   `S_p` then grows when the worker's heat strain grows (the same `health.py` envelope as offline).
2. **Warnings out.** `HubWarner` turns proxsim decisions into one hub command: vibrate the worker's
   armband (`SLOW` -> pattern `warning`, `STOP` -> pattern `danger`).
3. **Record.** `HubRecorder` writes every device message to JSONL (plus `_bx`, the bridge receive time, and a
   `sim_start` marker). `replay_health(file)` replays it offline on the live run's time line (for example
   for the 3D app later). Plain `Jos3JsonlHealth(file)` also reads it, but on the device clock: that matches
   the live run only when the device clock ran at wall speed (real boards, hub `--speed 1`). With
   `--speed 60` a 32 s live run covers about 32 device-minutes, so the plain replay shows the wrong stretch.

```
 armband-system (read only)                          proximity-sim
 +-----------------------------+                     +----------------------------------------+
 | armbands arm-02, arm-03 ... |  telemetry/event    |  HubFeed (SSE reader / MQTT client)     |
 | robot-01                    |  ---------------->  |    |-> HubHealth -> HealthState ------+ |
 |   (program.exe copy, fake   |   hub.py            |    |-> HubRecorder -> live.jsonl      | |
 |    devices or real boards)  |   /api/stream (SSE) |    '-> HubWarner.on_feed (relay acks) | |
 |                             |   /api/state (seed) |                                       v |
 |                             |                     |  sim.run(on_tick, realtime, stop_event) |
 |                             |   POST /api/cmd     |    world -> radio -> trackers -> safety |
 |  armband vibrates  <------  |  <----------------  |    decisions {vehicle: Decision}        |
 |  (event "vibrate")          |  {dev,cmd,pattern}  |    '-> HubWarner.update (non-blocking)  |
 +-----------------------------+                     +----------------------------------------+
         map, positions, ranges, S_p: never leave proxsim
```

## Run the demo (3 commands)

From `proximity-sim/`, Git Bash, Python 3.12, no install. Use a free port (not 8080 if another hub runs)
and a throw-away database in the temp dir. **Never** run `firmware/.pio/build/native/program.exe` in place
(Windows locks a running exe and the armband session's relink fails): use the Python fake devices or a
temp copy.

Run the hub in its **own terminal** (no `&`), so Ctrl+C (or Ctrl+Break) reaches it and it stops its
simulator children. The sim devices end after `--duration-min` simulated minutes, that is
`duration-min / speed` wall minutes (the default 240 is only 4 wall minutes at `--speed 60`), so give a long
one: 1440 / 60 = 24 wall minutes.

With the Python fake devices (no C++):

```bash
# terminal 1: hub + fake armbands (leave it running)
PYTHONDONTWRITEBYTECODE=1 python ../armband-system/hub/hub.py --sim --sim-exe ../armband-system/hub/tools/fake_device.py \
  --speed 60 --duration-min 1440 --db "$TEMP/hub-demo.db" --port 8091 --bind 127.0.0.1
# terminal 2:
python -m proxsim.hub_bridge --hub http://127.0.0.1:8091 --probe 5           # look: health per armband
python -m proxsim.hub_bridge --hub http://127.0.0.1:8091 --realtime 1 --record "$TEMP/live.jsonl"   # live run
```

With the real JOS-3 armband simulator (a temp copy of program.exe):

```bash
# terminal 1
cp ../armband-system/firmware/.pio/build/native/program.exe "$TEMP/program-copy.exe"
PYTHONDONTWRITEBYTECODE=1 python ../armband-system/hub/hub.py --sim --sim-exe "$TEMP/program-copy.exe" \
  --speed 60 --duration-min 1440 --db "$TEMP/hub-demo.db" --port 8091 --bind 127.0.0.1
# terminal 2
python -m proxsim.hub_bridge --hub http://127.0.0.1:8091 --realtime 1
```

Stop: Ctrl+C (or Ctrl+Break) in terminal 1; the hub stops its simulator children. If the hub was started in
the background anyway, a plain `kill %1` in Git Bash does not run its signal handler and can leave
`fake_device.py` / `program-copy.exe` running: stop the whole tree with `taskkill /T /F /PID <hub pid>`.
Check that nothing is left (`tasklist | grep -i -e python -e program-copy`; `wmic`/`Get-CimInstance
Win32_Process` shows the command lines) before you delete `$TEMP/program-copy.exe` (a running copy stays
locked) and `$TEMP/hub-demo.db`. The bridge CLI stops cleanly on Ctrl+C (or Ctrl+Break) and prints its
summary for the ticks done.

CLI options: `--hub URL`, `--mqtt HOST:PORT` (read and send over MQTT instead), `--scenario crossing`,
`--realtime 1` (sim seconds per wall second; 0 = as fast as possible), `--duration S`, `--seed N`,
`--map worker=dev` (repeatable; default: worker id = hub device id, true for `arm-02`, `arm-03`),
`--dry-run` (record warnings, send nothing), `--no-warn`, `--record file.jsonl`, `--probe SECONDS` (no sim,
no commands), `--wait S`, `--json` (print all stats).

Python:

```python
from proxsim.hub_bridge import run_live
log, stats = run_live("crossing", hub="http://127.0.0.1:8091", realtime=1.0, record="live.jsonl")
print(stats["warner"]["n_sent"], stats["live"]["first_stop_t"], log.metrics().min_clearance)
```

## Data flow

| step | what | where |
|---|---|---|
| connect | `GET /api/stream` (HTTP/1.0, raw socket, 0.5 s read timeout) | `HubFeed._open_stream` |
| seed | `GET /api/state` after every (re)connect: each device's latest telemetry and status | `HubFeed._seed` |
| parse | WHATWG event-stream rules: `data:` lines (multi-line joined), `:` comments (hello, ping), several events per chunk, partial chunks, LF / CRLF / CR | `SSEParser` |
| health | role `armband` telemetry only, latest row per device, carry rules of `Jos3JsonlHealth` | `HubHealth` |
| sim | `sim.run(..., health=HubHealth, on_tick=..., realtime=r, stop_event=e)` | `run_live` |
| warn | per tick: worker level = max over vehicles; queue; sender thread POSTs | `HubWarner` |
| feedback | hub `{"type":"cmd", "sent": true}` echo and the armband's `event vibrate`, counted only when matched to one of OUR sends (time window, same dev + pattern) | `HubWarner.on_feed` |

Freshness. `stale_s` is the age of the latest telemetry on the **device clock**: wall seconds since the
bridge received it x the device's pace (from `/api/state`: the hub `--speed` for simulator processes, 1 for
real boards; never below 1). With `--speed 60` one wall second without data is one simulated minute, which
is what `STALE_MAX_S` (60 s, "telemetry every 2 s") means. While the feed is not connected, or after a status
`online: false` (MQTT Last Will) newer than the telemetry, `stale_s` is at least `UNTRUSTED_STALE_S`
(2 x `STALE_MAX_S`): proxsim uses the `unknown` floor at once, never a frozen healthy row.

Seeded rows. The hub's `age_ms` counts from the device's last telemetry **or event** (`data_rx` is set for
both), so the bridge adds `last_t - (row's _t)` (both device-clock ms) to get the age of the telemetry row
itself, and takes the larger reading. A row whose hub time is not in `/api/state` (a `tsync: false` board:
the hub stamps its own receive time only on the streamed copy) cannot be dated: it is stamped with `last_t`
(so seed and stream share one clock) and counts as stale (`UNTRUSTED_STALE_S`) until the next streamed row.
When the same row comes again (seed and stream), the older receive time is kept.

Clock resets. A hub restart starts its `--sim` devices again at the same `--start` time, and a `tsync:
false` board restarts its uptime clock on reboot. A row more than `STALE_MAX_S` behind the latest one, or
with a lower `seq` while `ts` went back, starts a new epoch for that device: its old rows and older band
events are dropped and the new row is the latest. On MQTT a `tsync: false` row is stamped with the bridge's
receive time (like `hub.py`), so a reboot does not send the clock back at all. A `removed` event received
after the latest telemetry counts whatever its `ts`.

Time bases. The fall hold runs on the bridge's wall clock. The carry rules (psi, core, core_var, trusted hr,
and a known `warning` / `danger` risk over a later `unknown` / null) run on the armband's own clock (device
`ts`, or the hub's `_t`), like the offline bridge. With `--speed 60` the `STALE_MAX_S` = 60 s carry window is
1 s of wall time.

## What is sent, and what is never sent

| sent | never sent |
|---|---|
| HTTP `POST /api/cmd` body, exactly `{"dev": "arm-02", "cmd": "vibrate", "pattern": "danger"}` | positions, tracks, ranges, range rates |
| MQTT `safedor/v1/<dev>/cmd` (qos 1), exactly `{"v":1,"type":"cmd","cmd":"vibrate","pattern":"danger"}` | `S_p`, TTC, vehicle ids, speeds, reasons |
| `GET /api/state`, `GET /api/stream` (read only) | the map, anchors, any location |

This keeps the armband-system privacy rule "No location. No productivity score." The tests check the
exact key sets (`tests/test_hub_bridge.py`, `test_post_and_privacy_keys`, `test_fake_client_feed_health_warner`).
The bridge reads `_truth` only into `HealthState.truth_core` (as offline); no decision uses it.
The vibrate POST follows no HTTP redirect and uses no proxy: a hub that answers with a 3xx counts as a
failed send, and the bridge never goes to the `Location` host (`test_redirect_refused`).

## Warning policy

- A decision with cmd `SLOW` or `STOP` and a `worst_worker` gives that worker level `SLOW` or `STOP`; a
  worker's level is the max over all vehicles. A decision without `worst_worker` (a pure fail-safe stop,
  for example a stale-data hold) sends nothing and is counted (`n_no_worker`).
- Send at once when the level rises. While it stays at `SLOW` or above, send again every `resend_s`
  (default 4 s wall). At most one command per device per `min_gap_s` (default 1 s). Nothing when the level
  drops: the armband has no "stop vibrating" command.
- The sim loop never waits: `update()` only queues; a sender thread does the I/O with a 1 s HTTP timeout.
  Measured: 300 updates against a hanging hub take about 2 ms.
- Coalescing: one pending command per device. It carries the **highest** level asked since the last send,
  so a `STOP` held back by `min_gap_s` is never turned into a `warning` by a later `SLOW`. If the worker's
  level is back to `GO` when the command is due, it is dropped (`n_dropped_go`): no `danger` buzz after the
  danger has cleared.
- Every error is counted (`codes`, `n_failed`) and the last 50 are kept (`errors`), never raised: HTTP
  404 / 502 / 400, a bad reply (`BadStatusLine` ...), refused, timeout, anything else. The sender thread
  cannot die (`n_send_errors` counts unexpected exceptions). After a failed send the next tick retries at
  once (`n_retries`, still at most one per `min_gap_s`) with the level still owed, instead of waiting for
  `resend_s`.
- Feedback counters are matched to our sends: `n_relayed` = hub `cmd` relays (`sent: true`) within
  `relay_window_s` (1 s) after one of our tries for the same dev + pattern, one per try (a try that was
  refused never matches, a timed-out one only while we waited); `n_acked` = armband `vibrate` events within
  `ack_window_s` (1 s) after such a relay (MQTT: after our publish), one per send. `n_vibrate_events`
  counts every vibrate event (including dashboard clicks and the armband's own heat alerts).
- `pattern_map` is a parameter (default `{"SLOW": "warning", "STOP": "danger"}`); only the patterns the
  firmware plays are accepted (`caution`, `warning`, `danger`, `test`), like hub `check_cmd`.

**Shared patterns.** The armband plays the same `warning` / `danger` patterns for its own heat alerts
(fake devices and the JOS-3 simulator send `event vibrate` with `detail` = risk on a risk rise). The worker
cannot tell "a tractor is close" from "you are overheating". Before the matching above, a manual run counted
16 armband `vibrate` events with our patterns for 6 commands: the extra ones were the armband's own heat
alerts. `tests/test_hub_live.py` therefore uses `caution` / `test` with the fake devices (patterns they
never play for themselves), so each matched answer is provably ours.

## Failure behaviour

| failure | what the bridge does | effect in proxsim |
|---|---|---|
| hub not running at start | connect fails, retry with backoff 0.5 s doubling to 5 s; `run_live` waits `wait_s` (5 s) then runs anyway | no telemetry: `risk unknown`, `stale_s` = 1e9 -> unknown floor (larger `S_p`) |
| hub stops / stream closes mid-run | reconnect with backoff, re-seed from `/api/state` | from the next tick `stale_s` >= `UNTRUSTED_STALE_S` (feed not connected) -> unknown floor; live health again after the reconnect |
| hub restarts (device clocks start again) | reconnect, re-seed; rows on the new clock start a new epoch per device | new values (and a `removed`) reach proxsim at once, not after the old clock is passed |
| armband / board silent, link up | nothing new arrives | `stale_s` grows on the device clock (wall x pace); > `STALE_MAX_S` -> unknown floor (at `--speed 60`: after 1 wall s) |
| status `online: false` (MQTT Last Will) | kept per device | `stale_s` >= `UNTRUSTED_STALE_S` until newer telemetry |
| sim devices end (`--duration-min` reached) | no more telemetry (hub marks them offline) | as "silent": unknown floor |
| half-open connection (no bytes, not even the 15 s keep-alive) | reconnect after `idle_timeout` 35 s | device-clock `stale_s` passes `STALE_MAX_S` long before that |
| `/api/state` fails or is very slow | overall deadline `http_timeout` (1.5 s), stop() aborts it; the stream is still used, error in `last_error` | first values come from the stream |
| bad JSON on the stream | counted (`n_bad`), skipped | none |
| a listener raises | counted (`n_listener_errors`), reader continues | none |
| `POST /api/cmd` 404 (hub has no route to the device yet) | counted (`codes["404"]`), retried on the next tick after `min_gap_s` while the level is up | no vibration; decisions unchanged |
| 502 (send to the device failed), 400 (bad body), a garbage reply | counted, retried the same way | same |
| connection refused / timeout (1 s) | counted (`"connection refused"` / `"timeout"`); on Windows a closed local port looks like a timeout (SYN retries) | same; the sim loop is never blocked |
| armband sends `fall` | `fall = True` for `fall_hold_s` (30 s) wall time | fallen envelope, cannot self-evade -> STOP rules |
| `removed` event or telemetry `state: removed` | `state = "removed"` until newer telemetry says otherwise | `tag_on_body = False` -> machines in that roster hold |
| paho-mqtt missing with `--mqtt` | clear error: `pip install paho-mqtt>=2` | bridge does not start |
| Ctrl+C / Ctrl+Break | `stop_event` set; the run returns a valid Log truncated to the ticks done | summary for those ticks; a 0-tick Log (stopped before the first tick) is metrics-only: `viz` refuses it, `export3d` needs at least 1 tick |

## Results (2026-12-16)

Tests: `tests/test_hub_bridge.py` (65 tests, fake in-process hub) and `tests/test_hub_live.py` (real hub,
fake devices; plus the program.exe-copy run with `PROXSIM_HUB_REAL=1`).

After the review fixes, `test_hub_live` (crossing, `--realtime 4`, hub `--speed 60`): arm-02 fresh on 640 of
640 ticks, max stale 1.9 to 2.8 device-s; 3 vibrate commands, all HTTP 200, 3 of ours relayed by the hub and 3
answered by the armband (fake devices and the program.exe copy). A real hub restart mid-session (kill the
tree, start again on the same port): while down `stale` 148 s and k_total 1.142 (unknown floor); 3 s after
the restart the new values (`risk ok`, psi 2.7, stale 0.9 s) were live again.

Manual run with a temp copy of program.exe (`hub.py --sim --speed 300`), `crossing` at `--realtime 2`:
(before the review fixes; stale was wall time then) 7 769 stream messages, 0 bad, 0 reconnects; arm-02
fresh on 640 of 640 ticks (max stale 0.0 s), risk
`warning` on 570 ticks and `caution` on 70, psi up to 4.5, core up to 38.02 C, k_total 1.14 at the end;
6 vibrate commands (sim t 7.10 `warning` rise, 7.15 `danger` rise, 13.40 `danger` rise, 21.40 `warning`
resend, 23.30 `danger` rise, 31.35 `warning` resend), all HTTP 200,
all 6 relayed by the hub (`sent: true`); first SLOW 7.10 s, first STOP 7.15 s, min `r - S_p` = -0.53 m.

## Limits

- Clocks: `stale_s` and the carry window are device time, the fall hold is wall time. With the hub's
  `--speed 60` the physiology runs 60x faster than the sim: one 32 s crossing sees 32 minutes of shift.
- Replay: `replay_health()` follows the live run's time line only for paced runs (`realtime` > 0); its
  `sim_start` marker is written a few ms before `sim.run` starts.
- Feedback matching is by time window: a dashboard click or a heat-alert buzz with the same pattern inside
  the 1 s window can still be counted. Use a pattern the armband never plays itself to be sure.
- One bridge process; the hub's SSE stream is not resumable (no `Last-Event-ID`), so messages during a
  disconnect are lost (the seed gives the latest row only, no events: a fall during the gap is missed).
- SSE transport: `http://` only (a local hub). MQTT reconnect delay is paho's (whole seconds, 1 to 5 s).
- MQTT warnings go straight to `safedor/v1/<dev>/cmd`: the hub does not log them (HTTP warnings are logged
  in the hub's `cmds` table).
- Worker id = device id by default (`arm-02` ...); other ids need `--map`.
- Vibration is a warning to the worker, not a stop of the machine. The machine stop stays in proxsim.

## Proposals for the armband-system owner (docs only, nothing implemented there)

1. A dedicated vibration pattern `proximity` (for example short-short-short, distinct from the heat
   patterns), accepted by the firmware parser, `hub.py` `VIBE_PATTERNS` / `check_cmd` and `fake_device.py`.
   Then `pattern_map={"SLOW": "proximity", "STOP": "proximity"}` (or two levels `proximity_near` /
   `proximity_stop`) and the worker can tell a machine warning from a heat warning.
2. A robot command `halt` (`{"v":1,"type":"cmd","cmd":"halt","on":true|false}`) so a proxsim STOP for the
   cooling robot can stop the real robot, with the robot's own watchdog (no `halt` refresh -> stop), like
   proxsim's GO heartbeat.
3. Optional `origin` tag in `POST /api/cmd` (for example `"origin":"proxsim"`) stored in the hub's `cmds`
   table, so the dashboard can show which vibrations came from the proximity layer.
