# SafeFlow judge view

One page for the judges, four displays, one data source (the SafeFlow hub), one look (the team's
site-lead / worker-app palette and Inter font, shared in `theme.css`):

| tab | file | what it shows |
|---|---|---|
| **Site lead** | `views/site-lead.html` = the team's UI, plugged in by `team-bridge.js`, with our judge-view additions; without it `views/site-2d.html` (built-in stand-in) | the dashboard a site supervisor watches. **Live**: the whole site, 50 workers, map layers (Heat, Incidents, Fatigue, Activity), KPIs, needs-you, machines, alerts, rescue walk. **Insights**: shift-to-date totals for the whole site, groups of 5+ people only. **Privacy** chip: what the lead sees and never sees |
| **3D site** | `proximity-3d` sandbox in a frame, opened in its **Site lead view** (`?lead=1`) | the same site in 3D, safety status only: a status ring per worker, summary strip, filters, hover card; press LIVE DATA in it for the real band |
| **Live band** | `views/live-band.html` | one real band, display filter **3D worker** (proximity-3d's animated site worker: walks with the band's motion, falls with the hard hat coming off, heat haze, SOS ripple; drag to turn) or **Skeleton**; what the band and the site do; demo buttons |
| **Worker app** | `views/worker-app.html` = the team's phone app, plugged in by `team-bridge.js`, with our phone mode | 4 phones; tap one to use it full size, like a real phone. "Now" shows the real band (core estimate, heat alert); the others are the team's scripted screens (Simulated) |

The **Data** filter on top: real band + simulated crew (default), simulated only, real bands only.
It reaches Site lead, Live band and Worker app. It does not reach the 3D tab: press LIVE DATA there.

Our views get their data from `safeflow-live.js`; the team's pages from `team-bridge.js` (one `<script>` line
each). The 3D worker (`band3d.js`) imports proximity-3d through the hub at `/p3d/`.

## Run it

```powershell
# band on USB (find the COM port in Device Manager)
& "$env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe" armband-system\hub\hub.py --serial COM8 --port 8081
# band on Wi-Fi (broker + beacon + hub on 8081); add -Sandbox for the 3D tab
powershell -ExecutionPolicy Bypass -File armband-system\hub\run-wifi.ps1 -Sandbox
# no band at all: the firmware simulator (arm-02, arm-03), real time
& "$env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe" armband-system\hub\hub.py --sim --speed 1 --port 8081
```

Then open **http://localhost:8081/judge/** (the hub serves this folder at `/judge/` and proximity-3d at `/p3d/`,
same origin, no CORS). Direct links: `/judge/#site`, `/judge/#3d`, `/judge/#band`, `/judge/#worker`;
Live band look: `views/live-band.html?look=3d` or `?look=skeleton`;
Site lead: `views/site-lead.html?view=insights`, `?layer=inc` / `fat` / `act` (Heat is the default);
one phone: `views/worker-app.html#now` (also `#heat`, `#fall`, `#record`).

- 3D tab: on the laptop it uses the sandbox on port 8765 (`run-wifi.ps1 -Sandbox` or `proximity-3d\start-demo.cmd`)
  when it answers, else the hub's copy at `/p3d/index.html?lead=1` (no build; simulated crew only, no LIVE DATA).
  Another address: `/judge/?view3d=<url>`. `proximity-3d/dist/` is not in git: on a new machine run
  `node tools/build.mjs` in `proximity-3d` first.
- Live band with no band on the hub: a scripted virtual band plays (marked PREVIEW), so the page can be shown anywhere.
- Hub with `--sim`: the Worker app's "Now" phone takes the simulator's band and labels it "Simulated band".
- Opened from another origin (a teammate's dev server, `file://`): start the hub with `--cors` and add `?hub=http://127.0.0.1:8081`.
  With `--cors` any web page open on that PC can read the data and send band commands: use it only on the demo laptop.

## Site lead: map layers, Insights, privacy

Top bar: **Live | Insights** (next to the SafeFlow logo), the Heat chip, the **Privacy** chip and the source chip.
The source chip says "Live band + simulated crew" only while a real band sent something in the last 30 s;
else "Simulated crew", "No band online" (real bands only) or "Hub offline".

### Map layers (Live, bottom left)

Smooth blobs per area or 8 m ground cell, never a dot per person. Hover an area for its numbers
(Heat, Incidents, Fatigue, Activity). The white close-call dots and their legend item show on Heat only.

| layer | what it shows | from |
|---|---|---|
| **Heat** | injuries and heat strain, shift to date, where they happened: falls (weight 3), SOS help calls (2), Needs a break (1). A fall test from the hub is a drill and is not recorded | the same alerts as the side panel. Real bands' entries are kept in the browser for the day (`localStorage` `safeflow.harm.v1`: when, where, what, source; never who), so a reload keeps them; the simulated crew's are made again on each load. Positions are simulated (no location tags) |
| **Incidents** | falls and close calls, shift to date, where they happened | the band's fall flow; close call = inside a machine's danger zone |
| **Fatigue** | average crew fatigue per crew area, now | REC model from movement and rest, estimated |
| **Activity** | work load, last hour, share of working time (rest / light / moderate / heavy) | band motion, estimated |

Every layer's hover text says how much of its numbers come from real bands and how much is simulated: Sun and
Activity give the share of the crew's time, Fatigue how many people are on a real band, Heat and Incidents counts.

The shift record is kept in the browser for today's shift, so a reload keeps the layers: the 10-minute blocks (totals
only, no ids or paths), the real bands' close calls and sun spells (when, where, how long; never who) and a real band's
last fatigue estimate (`localStorage` `safeflow.<slots|close|sun|rec>.v1.<mode>`, one record per data mode, so
Simulated only or Real bands only never overwrite the mixed record). A real band runs its own fatigue estimate in real
time from its own messages (or picks up its saved one), not the simulated worker's at the simulator's 6x.

### Insights (shift to date, whole site)

| part | what it shows |
|---|---|
| 6 KPIs | **Rest per hour** per worker vs the target for the heat (US Army TB MED 507 work/rest table, estimated WBGT x measured work load); **Breaks on time** (break started within 10 min of the band's advice); **Above heat limit** (crew-hours over 34 / 32 / 30 °C WBGT for light / moderate / heavy work, Thai Ministerial Regulation B.E. 2559, estimated); **Falls · close calls**; **Time to help** (median, fall to first helper; the rescue walk is simulated); **Fatigue now** (crew average) |
| 4 charts | Falls and close calls by area and hour; Rest vs target; Crew fatigue now (people per level); Activity mix |
| Where to improve | up to 5 cards: a place, the evidence from today's numbers, one action. The pin opens the Live map on the matching layer and outlines the area. "+N more" when cards do not fit |
| tags | the data source; "Earlier shifts: simulated" (there is no stored history in this demo) |

Hover a KPI tile for its method. A fall shows a red "Worker N fell · Show live map" button on Insights.

### Privacy rule

| the site lead sees | the site lead never sees |
|---|---|
| live safety status with the worker number (Needs you, map, alerts, worker drawer) | heart rate, core, body or skin temperature |
| totals by area and by hour, for groups of 5 or more people | names in Insights, rankings or leaderboards, productivity scores |
| estimates of fatigue and work load per crew | paths, GPS history, per-person history |

- Minimum group size: **5** (`K_MIN` in `site-lead.html`). An area, hour or 8 m cell with fewer than 5 people
  is hatched grey and its numbers are not shown.
- The fatigue chart hides the count of any level with fewer than 5 people. If only one level is hidden, the
  next smallest is hidden too, so nobody can work it out from the total by subtraction.
- Fewer than 5 people on site: Insights stay hidden, with a note. So with "Real bands only" and one band,
  Insights are empty. That is the rule working.
- What Insights keep: per 10-minute slot, by area and by 8 m cell, time totals and how many different people.
  Band ids live only while the slot is open (10 min); then only the number stays.
- The Heat layer's record keeps when, where, what (fall, SOS, heat strain) and the source, never who: no per-person history.

## 3D site: site lead view

The judge tab loads `http://127.0.0.1:8765/dist/proxsim-3d.html?lead=1&hub=...`.
Full description: `proximity-3d/SANDBOX.md`, section "Site lead view". In short:

| what | how |
|---|---|
| turn on / off | `?lead=1`; toolbar **Site lead view** / **Developer view**, or key **L** |
| status per worker | ground ring + pin: OK mint, Needs a break amber, Fell down red (pulses), Close call white |
| summary strip (top left) | On site / OK / Need a break / Fell down / Close calls, plus a headline with the worst thing now. Click a tile to filter; On site clears every filter |
| filters (right column) | Status, Activity, Zone chips with counts, then the machines (SLOW / STOP and for whom). Filtered-out workers dim; they never vanish. Clear resets |
| hover a worker | card: name, role, status, activity, zone, nearest machine |
| click a worker | the card docks under the summary strip with a dashed line to the worker; the camera follows. Esc, the card's x or empty ground lets go; **Whole site** (bottom right) returns to the overview |
| LIVE DATA | the band's worker is **Worker 26**, as on the site lead. Its status comes from the band; its position stays simulated. Stop or SIMULATION returns to the whole site |

No body data in this view. In SIMULATION the 3D crew is scripted and healthy, so Need a break and Fell down
stay at 0; they come with LIVE DATA. The frame reloads each time the tab opens: about 8 s of warm-up
("SafeFlow · 3D site / Preparing the site…").

## Worker app: phone mode

The wall shows 4 phones. Tap one to use it alone, full size, with a caption panel beside it.

| to | do |
|---|---|
| open a phone | click it, or keys **1**-**4** |
| use it | tap inside the phone as on a real phone: the Now / Shift / Record tabs, Start break, hold I'm fine, Hold to cancel, Check my record |
| change phone | **←** / **→**, the side arrows, the phone switcher in the panel, or swipe beside the phone |
| go back | **Esc** or **All phones**. If a sheet is open in the phone, the first Esc closes it |
| replay | Replay heat alert (Heat), Replay fall alert (Fall), Start over (Record) |

The caption panel says what the worker sees on this screen and why. It follows the tab inside the phone
(Now, Shift, Record), with a "Try it" hint. It always shows the source and the line
"Only you see your body data. Your site lead sees safety status only."

Source label of each phone:

| label | when |
|---|---|
| Live band | the real band (Worker 26) is sending |
| Live band, demo values | the band is in demo mode (Heat stroke scenario): heart rate, skin and core estimate come from its virtual worker |
| Simulated band | the hub's firmware simulator (`--sim`) |
| Band quiet, last reading | no message for 15 s, or the hub reports the band offline |
| Replay, not live | no band: the "Now" phone replays recorded minute data (core estimated from heart rate), in a loop |
| Simulated | the Heat alert, Fall alert and Record phones (the team's scripted screens) |

The replays loop: Now and Record go back to minute 52, Heat to its first warning with a fresh alert.
On the wall only the Heat phone shows the heat sheet. An opened "Now" phone starts clean; with no band
its heat sheet comes about 36 s later. In a narrow window the page is one phone.

## The data: `safeflow-live.js`

```html
<script src="../safeflow-live.js"></script>
<script>
  const live = SafeFlowLive.start({});        // hub = same origin; or {hub: "http://127.0.0.1:8081"}
  live.onSnapshot(snap => render(snap));       // twice a second, and at once on any change
  live.onEvent(ev => toast(ev.worker + ": " + ev.text));
  live.cmd("arm-fab0", {cmd: "fall", action: "test"});
</script>
```

It reads `GET /api/state` once, then the live stream `GET /api/stream`, maps every real band to a worker slot and
fills the rest of the site with a simulated crew. Options: `crew` (50), `sim`, `live`, `liveSlots`
(`{"arm-fab0": {num: 26, zone: "crane"}}` = the real band is Worker 26 in the crane yard), `heat: {cols, rows}`.
URL overrides: `?hub= ?crew= ?sim=0 ?live=0`.

### Snapshot (what a UI draws)

| field | type | meaning |
|---|---|---|
| `site.hi_c`, `site.air_c`, `site.rh` | number | heat index / air °C / %RH from the real band's DHT20 (simulated when no band) |
| `site.above_limit`, `site.limit_c` | bool, number | heat index ≥ 32 °C |
| `source` | `mixed` \| `live` \| `sim` | for the "Simulated" / "Live" badge |
| `headline` | string | "Worker 26 needs a break now · 49 others OK" |
| `counts` | `{on_site, ok, break, fell, close_call}` | KPI cards |
| `workers[].pos_moving` | boolean or null | Band motion from the position command. No coordinates. |
| `workers[]` | see below | every person on site |
| `needs_you[]` | workers | status not `ok`, worst first |
| `machines[]` | `{id, name, kind, zone, status}` | EX-03, TC-01, CP-02 (static for now) |
| `alerts[]` | `{t, worker, text, status}` | newest first, max 20 |
| `zones[]` | `{id, name, x, y, r}` | Excavation, Tower B slab, Crane yard, Pump area, Rest shed |
| `heat` | `{cols, rows, cells: Float32Array 0..1, max}` | heat-map grid over the site |
| `hub` | `{url, connected, bands}` | connection state |

Worker: `{id, num, label, live, dev, status, reason, urgent, risk, why[], zone, zoneName, x, y, hr, core, skin, psi,
amb, rh, hi, light, sun, act_lvl, task, pose, work_task, pos_moving, fall_st, fall_left_s, online, seen_s}`.
`x, y` are site coordinates 0..1 (x right, y down). `status` is one of:

| status | from the band | legend |
|---|---|---|
| `ok` | `risk` ok, no fall | OK |
| `break` | `risk` warning / danger (`urgent` = danger); caution stays `ok` (the band warns the worker), as in the team's site lead | Needs a break |
| `fell` | `fall_st` countdown or help, or the `help` event | Fell down |
| `close_call` | `fall_st` check (hard knock, waiting for movement) | Close call |

### Heat map

`snap.heat` = the site heat everywhere + a hot spot per worker (strongest for fell / needs a break).
Draw it with `SafeFlowLive.drawHeat(ctx, snap.heat, w, h, {x, y})`, or on a tilted / isometric site with
`{matrix: [a, b, c, d, e, f]}` (canvas pixels per grid cell, like `ctx.setTransform`); `views/site-2d.html` does that.
A DOM / SVG UI can skip the grid and put a glow on each worker by `status`.

## Team UI (plugged in 17 Dec): what the bridge does and what is still open

`views/site-lead.html`, `views/worker-app.html` and `views/TEAM-UI-README.md` came from the team's
`safeflow-upload.zip` (17 Dec). We added one line in `<head>`: `<script src="../team-bridge.js" defer></script>`.
On 17 Dec evening we also added the judge-view features: `site-lead.html` = map layers, Live | Insights,
Privacy chip; `worker-app.html` = phone mode, honest source labels, looping replay. `TEAM-UI-README.md` is still
the team's text and does not describe them. To take a newer team version: merge it into these files (a plain
copy over loses the judge-view features), and keep the bridge line.

`team-bridge.js` feeds the hub's live stream into their `ingest()` / `onBandMessage()` and sends their
commands (Send break, drawer button) to `POST /api/cmd`:
- real band `arm-fab0` takes over their Worker 26 (table `ALIAS`); the other 49 stay simulated; `?sim=0` real only,
  and it also clears the simulated shift history;
- "Fell down" from the band's fall flow at **countdown / help** (the `fall` event fires at the first knock,
  which the band may still cancel); a cancel or help cleared on the band ends it and sends their helpers back;
- `window.SFBridge` (`LIVE`, `SIM`, `hubUp`, `bands`) tells Insights where its data comes from; the real band
  counts in the site totals like everyone else (from page open; earlier in the shift is simulated);
- their MQTT connect box is replaced by the hub stream (no internet, no WebSocket broker needed).

Still open for the team's pages (their code; the bridge works around the first two):
1. **Fall timing**: they treat `event: fall` as "fell down"; our band sends it at the first knock. Use `fall_st`
   (`countdown` / `help`) and handle `fall_cancel` / `help_clear` natively.
2. **No cancel**: a fall stays 120 s / until their rescue ends; nothing clears it from the band.
3. **Heat header = median `wbgt`**: the real band has no globe (`wbgt` null), so only simulated workers set it.
   Use the hub's site WBGT or the band's heat index `hi` (labelled as such) when there is no globe.
   Insights use the area's estimated WBGT for the real band.
4. **Worker app core ring needs `core` / `hr`**: the real band has no PPG yet, so they are null; only the band's
   demo mode (Heat stroke scenario) gives a core value. Its "Hold to cancel" on the fall screen does not reach
   the band (no hub command); its fall screen opens at the first knock.
5. **Worker numbers**: a real roster (band id -> worker number, zone) is needed; now a table in the bridge
   (`ALIAS`), mirrored in `proximity-3d/src/lead/status.js` `BAND_WORKER`: change both together.
6. Positions, machines and the rescue walk are simulated (no location tags yet), as their README says.
   "Earlier shifts" in Insights are simulated too (no stored history).
7. Their firmware patch in the zip (`fall_flow` posture flags, `lying_rule.h`, `fall-posture/`) is for the team
   repo (kimurasaika/mit at 3bfd18b) and is NOT merged here: our `fall_flow` differs (no double-click SOS) and it
   needs `pio test -e native` + an owner decision.

## Plug a newer team UI in

- Same kind of page (takes data API v1 messages in a function): copy it to `views/`, add
  `<script src="../team-bridge.js" defer></script>` before `</head>`, and if its function names change
  (`ingest`, `send`, `window.__sf.onBandMessage`), change the two detectors at the end of `team-bridge.js`.
  The bridge clears `HIST`, `EVENTS`, `CLOSE` and calls `insReset()` on `?sim=0` when they exist.
- A page with no message input (only its own simulator): read the site snapshot instead, with
  `safeflow-live.js`:

  ```js
  const live = SafeFlowLive.start({});
  live.onSnapshot(snap => {   // counts, workers[{num, x, y, status, zoneName}], needs_you, alerts, site.hi_c, heat
    redraw(snap);             // their own render function, fed from the snapshot
  });
  ```

- Test: hub with `--sim --speed 1`, open `/judge/#site`, then the **Live band** tab: press Fall test and
  Heat stroke scenario; the same worker must turn red / orange on their map within 1-2 s (fall: after the band's
  check, at the countdown).

## Demo script (judges)

Before: hub running, band on, `/judge/` open on Site lead. The tabs follow the story: the lead's dashboard,
the same site in 3D, the real band, then the worker's own phone.

1. **Site lead, Live**: the whole site; Worker 26 = the real band, the other 49 are simulated (source chip).
   Switch the map layers: Heat, Incidents, Fatigue, Activity; hover an area for its numbers. A real fall:
   Worker 26 turns red, the 2 nearest workers walk over; a cancel on the band sends them back.
2. **Site lead, Insights**: the shift so far for the whole site: rest per hour vs the heat target, breaks on time,
   time above the heat limit, falls and close calls, time to help, crew fatigue. **Where to improve**: press a
   card's pin to see the place on the live map. Open **Privacy**: totals for groups of 5+, no body data,
   no names, no ranking. The organisation gets better KPIs; no one is watched.
3. **3D site**: the same site as the lead sees it, in 3D. Hover a worker: status, activity, zone, nearest
   machine. Click a tile or a chip (Close calls, Working, a zone): the others dim. Press **LIVE DATA**:
   Worker 26 is the real band and the camera follows him. Open this tab a few seconds early (warm-up about 8 s).
4. **Live band** (3D worker): wear the band and walk: he walks. Press **Fall test** (or drop it): he falls, the
   hard hat comes off, the band buzzes, countdown, then SOS and help sent; press the band's button once to cancel.
   **Heat stroke scenario**: the band's demo mode (virtual worker, marked DEMO) raises core / heart rate: orange,
   heat haze, vibration, "take a break". **Clear scenario** ends it. **Skeleton** = the simple look.
5. **Worker app**: tap **Now**: the worker's own screen (the real band, or the replay when it is quiet); tap Shift
   and Record inside the phone. Press **→**: Heat alert (Start break or hold I'm fine), Fall alert (Hold to cancel),
   Record (Check my record, then Change 13:14 in a copy: the signature breaks). Point at the panel line:
   "Only you see your body data. Your site lead sees safety status only."

If the band is offline: say so; the Site lead and Worker app run on the simulated crew and the replay,
the Live band tab plays its PREVIEW band, and the 3D tab stays on SIMULATION.

Simulation only. Not safety-certified.

## Live band and BLE room map

Open `/judge/#band` and select Activity or Map. The Now row shows posture, movement,
work and position. The view remembers `sf-band-mode`. Direct links accept
`views/live-band.html?mode=activity&look=skeleton` or `?mode=map&demo=1`.

Open `views/live-map.html?demo=1` for a scripted preview. The real page polls once a
second. On the hub laptop it reads http://127.0.0.1:8098/api/map then falls back
to `/judge/live/map.json`. Remote viewers only use that optional published file.
Use `?map=<encoded URL>` to override, `?dev=arm-fab0` to select a band, and
`?embed=1` to hide the header. A simulated band always has a visible label.

For a direct server, click Place poles and enter the startup token. Drag markers,
or choose a pole then tap its table. Save positions resets the filter and session
history. Optional triangle fitting uses the three distances in metres, with main to
the left of pc-2 and phone-1 below. `?token=` also unlocks the editor and is moved
to tab session storage. Prefer the form to avoid sharing tokens in links.

A ring is distance only. Two rings can give mirror positions. The shaded circle
shows model uncertainty, not a guaranteed error bound. Dwell counts seconds per
square metre only for estimates with radius up to 2.5 m. A sketch without a
measured scale is useful for comparing nearby tables only. The optional public
snapshot excludes trail and dwell. The hub never receives map coordinates.
