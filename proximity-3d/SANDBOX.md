# Sandbox mode ("What if"): change the setup, re-run proxsim, replay it

**Simulation only. Not safety-certified.**

The sandbox turns the 3D app into a simulation UI. You pick a base scenario, change the machine,
the worker, the health and the layout, and press **Run simulation**. The local server
`tools/server.py` runs the real Python simulator (`../proximity-sim`, imported, never edited) and
returns the run in the same format as `data/<key>.js`. The app replays it at once. The 3D layer
still only shows proxsim's result. The only numbers computed in the browser are the "preview" ring
(see below), and that ring is always labelled "preview".

Status (2026-12-16): wired into the app (`src/main.js`), with the always-visible **LIVE DATA /
SIMULATION** switch at the top centre (one click from the scripted scenes to the real armband, see
[Live data or simulation](#live-data-or-simulation-the-switch)), the live SafeDor hub (Health
source "Live hub", see [Live hub](#live-hub-safedor-armbands)), one worker driven live by the real
armband (see [Drive with band (live)](#drive-with-band-live)) on the farm scenes and on the
construction site, where the 2 nearest crew walk over when the driven worker falls (a simulated
help walk, ASSIST), and draggable trees and anchor poles (see
[Trees and anchor poles](#trees-and-anchor-poles)). The sandbox is hidden in captures
and presentations (`?sandbox=0`, `?play=0`, `?present=1`, and while the presentation runs).

## Files

| file | what |
|---|---|
| `tools/server.py` | stdlib server (ThreadingHTTPServer, 127.0.0.1 only): static app + JSON API + layout.json |
| `tools/test_server.py` | unittest: runs, edits, invalid input, path traversal, host/origin, busy 429, layout v2, anchors, live hub against an in-process fake hub (URL rules, status, snapshot / recording runs, live run with buzz and cancel, privacy of what reaches the hub, parallel connects, preview replay cache, redirects refused, leftover recordings purged, Ctrl+Break cleanup) and one integration test against the real `armband-system/hub/hub.py` with `fake_device.py`; drive with band: band speed / fall rules, the proxsim adapter, live frames equal to the final export, drive HTTP runs against a fake walking band; the per-armband `sim` flag; the construction drive (drive-only base rules, Fall (test) and the band's fall flow with the help walk, live frames equal to the final export, buzz only to the driven band, farm drives without `assist`; the band's machine decisions when a helper is the machine's worst worker) (61 tests) |
| `src/sandbox/index.js` | `installSandbox(app, opts)`: the single entry point. Panel, preview ring, drag handles (points, props, trees, anchor poles), run, live hub, layout |
| `src/sandbox/mode.js` | the LIVE DATA / SIMULATION switch: pure helpers (`cleanHubUrl`, `resolveHubUrl`, `hubStore`, `pickArmband`, `screenMode`, `startingText`, the card texts), `ModeBar` (the bar, badge and card; DOM only) and `LiveSwitch` (the state machine; no DOM, no fetch) |
| `src/sandbox/panel.js` | the "What if" panel (DOM, HUD look, own CSS), the Health source section (Preset / Custom / Live hub) and the result card |
| `src/sandbox/preview.js` | JS port of the health envelope and S_p (pure, node-tested) |
| `src/sandbox/drag.js` | ground-plane drag math (pure) and `DragController` (browser; three.js passed in) |
| `src/sandbox/drive.js` | Drive with band: keys / pad -> direction (pure, node-tested), camera ground basis, `KeyCapture` (capture-phase keys, only while driving) and the `DriveOverlay` card (on the construction site also the help line and the machine command on the driven worker, `machineCmd`) |
| `src/sandbox/assist.js` | the construction drive's help walk (ASSIST) in the browser: reads `frames[k].assist` (columns from `meta.assist`) and `drive.assist`; the helper labels, the fallen worker's label and the drive card's help line (pure, node-tested). Drawn by `src/fx.js` (help lines, stop ring) and `src/hud.js` (labels) |
| `src/sandbox/live.js` | `LiveView`: polls `POST /api/hub/live_frames`, builds the growing run dict, appends frames to the live `Timeline`, plays 0.4 s behind the edge; `buildLiveDict` / `nextCursor` (pure). A construction drive keeps the site on screen (`loadRun` `keepSiteLayout`) and turns the big site map off while live |
| `tools/site_assist.py` | the construction drive's help walk (ASSIST): walkable site plan, flood, helper selection, walk there and back (pure; imported by server.py) |
| `tools/test_assist.py` | unittest of site_assist (plan, selection, walk, return, frame block; machines: planned round, a machine driving into the way, wait / stop short; a real site run past the digging backhoe) (14 tests) |
| `src/sandbox/layout.js` | layout.json schema 2 (v1 migrated on load): validate, export, import, localStorage, server copy; settings mirror of the server |
| `tools/test_sandbox.mjs` | node: preview vs proxsim, settings tables vs the server, layout v2 + v1 migration, panel round trip and live hub states (DOM stub), dragging trees / anchor poles on a stub app, drag math, panel base follows the scene, edit-mask warm-up, `Timeline.append` and fall episodes, drive math / key capture / overlay (incl. the band's demo / task / check / fall lines), the panel's drive block and DEMO tag, live frames cursors and `LiveView` on a stub app, `driveRequest`, the mode bar (URL rules, auto-pick, badge, every card, the switch's states on a fake clock; no network, never 8080 / 8081), the LIVE DATA path through `installSandbox` with a routed fake `fetch` (re-attached drive paused at its end, connect to `?hub=`, auto-pick, drive payload, loop restored before the drive starts), SIMULATION while starting, a drive off screen; the construction drive (LIVE DATA on with `drive_bases` and off without, the exact request, the starting card, `keepSiteLayout`, the big map off while live and back after, SIMULATION back to the site) and the help walk texts (`assist.js` labels and card line, rounding, the drive card's help line from the frame on screen, the site path line, `machineCmd`, HUD labels kept off the drive card, a farm live run after a construction drive) (1747 checks) |
| `tools/fakehub_cli.py` | test only: `test_server.py`'s `FakeHub` as a process on a free 127.0.0.1 port (8080 / 8081 / 8765 refused), for the e2e test; stdin `set <dev> act 0.0` changes a band's telemetry live |
| `tools/test_mode_e2e.mjs` | e2e: the switch in headless Chrome against its own `tools/server.py` and FakeHubs on free ports, on `index.html` and `dist/proxsim-3d.html` (one-click LIVE with auto-pick of the real board, the worker walks / stands with the band's act, a scene picked during the drive and LIVE DATA back to it, Stop -> paused REPLAY, Start live again, Watch the replay, SIMULATION back / discarding a live run, remembered URL, hub down, the picker, offline `file://`, layout at 1536x639 / 1280x800 / 1920x1080 / 1240 / 1100: no overlap, no cut-off text, the worker on screen; LIVE DATA on the construction site with Fall (test): helper labels, help lines, the card's help line, Fall off, the replay at the fall, SIMULATION back to the site; 0 page / console errors). Every page that clicks LIVE DATA passes `?hub=<fake hub>` and the target URL is asserted before each click |
| `layouts/example-layout.json` | example layout (props, model variants, sandbox settings) |

## Run it

```
cd proximity-3d
python tools/server.py            # http://127.0.0.1:8765/   (--port N, --open, --quiet)
```

`start-demo.cmd` already starts `tools/server.py` when the file exists and opens
`http://127.0.0.1:8765/` (the dev entry `index.html`, no build needed). Without Python it opens
`dist/proxsim-3d.html` as before.

Tests:

```
python -B tools/test_server.py    # 60 tests, about 110 s, real proxsim runs, free ports, temp dirs;
                                  # RealHubTest starts armband-system/hub/hub.py --sim with
                                  # fake_device.py (temp db, free port) and stops its process tree
python -B -m unittest tools.test_assist   # 14 tests, about 35 s: the help walk (site plan, walks, machines)
node tools/test_sandbox.mjs       # calls: python tools/server.py --sp-vectors
node tools/build.mjs              # the e2e needs a dist newer than every src/ file
node tools/test_mode_e2e.mjs      # headless Chrome, about 3 min; own server + FakeHubs on free
                                  # ports, never 8080 / 8081 / 8765; PNGs in $TEMP/px3d/mode (--shots DIR)
```

## Wiring (done)

1. `src/main.js`, at the imports:
   ```js
   import { installSandbox } from './sandbox/index.js';
   ```
   In `boot()`, after `app.init(); px.ready = true;`, in its OWN try/catch (a sandbox error must
   never reach `fatal()`, which would cover a working app with "proximity-3d failed to start"):
   ```js
   try { px.sandbox = installSandbox(app); }    // null when not installed (see below)
   catch (e) { px.sandbox = null; console.warn('[sandbox]', e); }
   ```
   Required guard, built into `installSandbox` (returns `null`, adds nothing to the page):
   `?sandbox=0`, `?present=1`, or `?play=0` (the frozen mode every capture uses:
   `dist/proxsim-3d.html?play=0` + `__px.setPresentationTime(t)`). `?sandbox=1` forces it on.
   Also add `&sandbox=0` to the capture commands in README.md, so a capture never depends on the
   `play=0` rule. While the in-app presentation runs (`app.director.active`, P key / button), the
   sandbox hides its button and panel and takes off the saved props and model variants (the
   presentation shows the exported scenes); they come back when the presentation stops. The
   panel starts closed. Only the "What if…" button is visible: it sits in the HUD toolbar after
   **Compare heat** (it used to float over the **Scenarios** button). While the panel is open the
   top-left HUD cards (scenario title, worker health) are hidden: they would sit under the panel,
   and moved right of it they cover the machine. The run's health source is in the result card.
2. `src/hud.js`: nothing. `panel.mount()` puts the toggle into `#hud .toolbar` (before the first
   separator); without a toolbar it falls back to a floating button.
3. `index.html`: nothing. `data/params.js` (window.PX_PARAMS) is already loaded. The offline
   preview uses it.
4. `start-demo.cmd`: nothing. It already prefers `tools/server.py`.
5. `node tools/build.mjs`: nothing. esbuild bundles `src/sandbox/*` through the import in
   `main.js` (three.js stays one copy: same vendor file). In the `file://` build the panel works
   for preview and layout. **Run** is disabled with the hint "Live simulation needs the local server: start-demo.cmd (or python tools/server.py)."
6. Done: `src/env.js` sets `obj.userData.kind` in `_buildDressing` and calls
   `env.onLayout(layout, rebuilt)` at the end of every `setLayout`. The sandbox sets
   `env.onLayout`; it no longer wraps any Environment method. env.js also has the sandbox-only
   `treeList[k]` + `setTreePose(k, x, y, rot)` / `resetTrees()` and `rebuildGround(key)`; nothing
   calls them unless the sandbox does, so the exported scenes and the presentation render as before.

What `installSandbox` uses from `app` (all present today): `scene`, `camera`,
`renderer.domElement`, `env` (`dyn` groups `dressing` / `sheds` / `anchors`, `layout`, `onLayout`,
`treeList`, `setTreePose`, `rebuildGround`), `views[0].state`
(vehicle pose for the preview ring), `data`, `key`, `hasScenario`, `setScenario`, `loadRun`,
`playback`, `director`. It does not change `camera.js`. While "Edit in 3D" is on, a press on a
handle is caught in the capture phase on `window`, so it never starts an orbit. A press on empty
ground still orbits (tested).

## What works now

- **Panel**: base scenario (10 bases, with variants: shed on/off, anchored/relative map), ranging
  tech, safety on/off (baseline), seed, duration; machine speed (km/h), brake decel, receivers
  1-3, hanging load length (tractors); worker health (scenario / healthy / caution / warning /
  danger / impaired / custom core + PSI + alertness), armband arm, armband toward / away from the
  machine, walk speed, timing (meet the machine / leave at t = 0), sprint at t, fall at t (toward
  the lane or seeded random); tractor paint and worker model; layout Save / Load / Export /
  Import / Clear. Only the fields you touch are sent, so an untouched panel reproduces the base
  scenario exactly (tested: same events, metrics and shed as `data/crossing.js`). With the
  server, the input ranges come from `GET /api/scenarios` (`ranges`, `limits`; map runs stop at
  `max_map_duration` = 60 s), so the panel never sends a value the server rejects for range.
  **Load / Import** puts the file's `sandbox` settings back into the panel (base, every field,
  marked as touched), so **Run** simulates them; fields the panel has no control for (for
  example `brake_policy`, `sprint.speed`, a custom `hr`) are named in the status line.
- **Edit in 3D**: handles for worker start, crossing point, lane start, lane end (snap 0.5 m,
  hold Ctrl for no snap, bounds x -50..150, y -50..110 m, lane at least 5 m long). Props (pickup,
  water tank, straw, drums, the decorative shed) move by drag and rotate with Shift + drag (15
  degree snap). Trees and anchor poles move too (see below). Positions go into layout.json and
  localStorage per scene (`props[i].scenario`, because an id such as `pickup-0` names a different
  object in every scene; after a Run the scene is the base's replay, not `sandbox`) and are
  applied again when that scene is shown. After a drop the crop rows and the ground mask are
  re-planned around the new places. Radio-blocking sheds are simulator inputs and stay fixed. A
  dragged lane end stays at least 5 m from the other end and inside the bounds. While "Edit in
  3D" is on, every movable object has a flat ring (trees green, anchor poles violet, props white).
- **Preview**: the S_p ring (dashed white, plus the 1.5 S_p slow ring) around the machine's
  current receivers, labelled "preview S_p 16.2 m". It updates every frame while sliders move.
  With the server, `POST /api/facts` refines it with proxsim's own controller facts (needed for a
  hanging load and for turning paths: S_rot). Offline, a load case uses the last run's facts or
  is marked "approx.", and a machine on a multi-point path (three_tractors_map) is marked
  "approx." because the JS port leaves out S_rot.
- **Run**: `POST /api/run`, then `app.loadRun(d, 'sandbox')`. The result card shows the first STOP, min
  clearance, collisions, the S_p range (with the safety layer off it says "not used": proxsim
  does not use S_p then), the no-shield baseline (collides or not, when) and the proxsim time. Server warnings are listed (for example "the worker starts at (45.0, 19.6) to reach the
  crossing point when tractor-1 does").
- **Construction drive**: LIVE DATA on the construction site drives arm-09 with the band; on a
  fall the 2 nearest crew walk over (simulated help walk, labels, lines and the card's help line)
  and walk back when the worker stands up. See the switch section below.

## Live data or simulation (the switch)

An always-visible bar at the top centre (`src/sandbox/mode.js`, wired by `index.js`) answers the
two questions of a demo: what am I looking at, and how do I get to the real armband.

**Construction site** (`construction_site`, the default first view): LIVE DATA drives one crew
member with the band, arm-09 by default, in path mode (the scripted walk at the band's speed,
camera follows, buzz on). The rest of the crew and the machines run their scripts. It is on when
the server says it can (`GET /api/ping` `hub.drive_bases` has `construction_site`; the defaults
come from `GET /api/scenarios` `drive_bases`); the bar is refreshed once the server answered. The
starting card says "Starting: arm-fab0 walks arm-09 on the construction site (camera follows, buzz
on). On a fall the 2 nearest crew walk over to help (simulated)." The run request is
`{settings: {schema: 1, base: 'construction_site', seed: 0, safety: true, duration: 120, worker:
{index: 8}}, dev, warn: true, drive: {mode: 'path'}, follow: true}` (no anchors, no What-if
fields). The site on screen is kept (`app.loadRun(..., {keepSiteLayout: true})`, no 6-7 s
rebuild). The big site map is off while live (the live frames carry no map rows; the small map
stays) and comes back with the replay (the final export has the map).

When the driven worker falls (the band's fall, or **Fall (test)** on the drive card), the 2
nearest crew within 40 m walk over (simulated: they walk the site plan; `frames[k].assist`, drawn
by `src/sandbox/assist.js`, `src/fx.js`, `src/hud.js`):

- an amber dashed line from each helper to the fallen worker (green once the helper is there) and
  a dashed 1.2 m ring around the fallen worker;
- helper labels "arm-07 coming to help · 12 m · 8 s" (metres rounded, seconds rounded up, at least
  1 m and 1 s while on the way), then "arm-07 with you";
- the fallen worker's label "FALL: 2 coming", "HELP: arm-07 with you · 1 coming", "HELP: arm-07,
  arm-11 with you", "FALL: no one within 40 m" or "FALL: no walking route" (it goes before the
  helper labels, and in a close camera it stays just above the toolbar when the body lies behind
  it; a helper label with no room above or below moves beside the others, with a leader line);
- the drive card's help line "Help: arm-07 12 m (8 s), arm-11 18 m (12 s) · simulated" (amber;
  green once all helpers are there), from the frame on screen, so it matches the labels.

While live the card's path line reads "Following arm-09's scripted work walk (12 / 80 m)" (the
farm's "start -> crossing point -> beyond" only on farm drives), the health card shows the driven
worker, and the crowd-located anchors read "U3 · crowd anchor" (the live frames carry no site
map; the replay shows their located / rough / searching state again).

While the drive card is shown the 3D labels keep off it like off the HUD panels (`hud.extraAvoid`,
set by `src/sandbox/index.js`): a label under the card moves beside or below it, with a leader line.

When the worker stands up the helpers walk back to their scripted places with normal labels. The
drive card names the strictest machine command on the driven worker ("machine STOP (crane-1)",
"machine GO" when no machine acts on it). Stop shows the run as a REPLAY (labels and lines come
from the final export); SIMULATION after a construction drive or its replay goes back to the
construction site. A server that answers with hub drive support but without `drive_bases` (an
older server) keeps LIVE DATA off there (dimmed, `available()` returns `{ok: false, kind:
'construction'}`, "Live data runs on the farm scenes. The construction site is simulation only for
now.", no hub contacted). Without a usable server (opened as a file, no server, proxsim error, no
hub support) the card says that reason, as on the farm scenes. The What-if panel keeps its
farm base and its status line says "This scene is pre-computed. What-if runs use the farm scenes;
LIVE DATA drives a worker here." SIMULATION after a farm live run goes back to the last farm scene
(fallback: `app.defaultScenes` without the construction site, then `crossing`). Below 1400 px wide
the bar sits centred; the HUD bottom row height is published as the CSS variable `--hud-bottom-h`
so the bar, the big site map and the menus stay clear of it.

- **LIVE DATA** (red): one click. It connects the server to the hub, picks the armband and
  starts **Drive with band** in path mode (the worker follows the scenario walk, camera follows,
  buzz on). **Position is simulated; speed comes from the band.**
- **SIMULATION** (grey): the scripted scenes. During a live run it cancels the run and goes back
  to the scenes (no replay), also while the run is still starting once the server has it; on the
  replay of a live run it goes back to the last scene; when nothing is pending it opens the
  Scenarios list.
- A scene picked in the Scenarios menu (or Compare heat) during a drive is shown as it is: the
  badge says `SIMULATION (scripted)` and has no red frame, while the drive goes on in the
  background (■ Stop and the drive card stay). **LIVE DATA** then brings the live view back (no
  new connect, no new run).
- **■ Stop** (only while live): ends the run. The run is then shown as a **REPLAY**, paused at its
  last frame (the worker does not walk on by itself), with **▶ Start live again** and
  **▶ Watch the replay** (plays once from the start, then holds).
- The **badge** under the buttons always says what the 3D view shows: `SIMULATION (scripted)`,
  `LIVE - speed from arm-fab0` (`(simulated armband)` when the hub says so, `manual speed (test,
  not the band)` with Manual speed), `LIVE RUN - health from arm-02` (the panel's Live run) or
  `REPLAY of a live run (not live)`. The screen gets a red frame while live and an amber frame on
  the replay. The bar, badge and frames are hidden in presentations and captures.
- Every card of the switch shows "Position is simulated; speed comes from the band." and
  "Simulation only. Not safety-certified." (the panel's non-drive Live run moves the worker by the
  script, so its cards show only the second line).

Which hub: `?hub=http://<ip>:<port>` in the page link, else the last hub that connected in this
browser (localStorage `px3d.hub.url.v1`), else `http://127.0.0.1:8081` (the real hub's port).
The URL is never probed and nothing connects at page load: only a click does. **Change hub URL**
on the card types another address (stored once it connects). An invalid `?hub=` says so on the
card and connects nowhere.

Which armband: the single online real board (`sim: false` in `GET /api/hub/status`) wins over
simulated ones; else the single online band; two or more: the card asks (chips, real boards
first); none online: "Waiting for an armband to send data…", and after 10 s "Is the band switched
on and on the same Wi-Fi as the hub?". Online = not stale and telemetry at most 10 s old. An
older server without `sim` counts as unknown (never "real").

Errors in plain words, with the raw error under **Details** and **Connect / Change hub URL /
Cancel**: no hub running at that address (connection refused), the hub does not answer (timeout),
the address answers but is not a SafeDor hub, the address is not allowed (400), another run is in
progress (429). The error card keeps polling the same address once a second and goes on by itself
when the hub comes up. Live data is off (dimmed, with the reason as its tooltip and card) when the
page was opened as a file, without the local server, when proxsim failed to load, or on a server
without hub / drive support.

Nothing is lost: **Advanced (What if…)** on the card opens the panel's Health source (Live hub,
Live run, Drive with band in keys mode, the 8080 sim hub). A drive or Live run started from the
panel lights LIVE too, and its Stop is the bar's Stop.

## Live hub (SafeDor armbands)

The panel's **Health source** has three modes: **Preset** (the scenario's own health or a preset),
**Custom** (core, PSI, alertness) and **Live hub**. Live hub needs the local server; from
`file://` or with no server the button is disabled and the section says why (see the hint text
in `HUB_OFFLINE_HINT`, `src/sandbox/panel.js`).

1. Type the hub URL and press **Connect**. The field starts with the server's current session
   URL, else `?hub=`, else the last hub that connected in this browser, else
   `http://127.0.0.1:8081` (a `hub.py --sim` hub on 8080 is typed once, then remembered). The server
   (`POST /api/hub/connect`) opens one `proxsim.hub_bridge.HubFeed` (the hub's SSE stream), one
   `HubHealth` and one `HubRecorder`. A new Connect replaces the old session.
2. The readout lists every armband: risk pill (the HUD colours), PSI, core, HR, k (proxsim's own
   `health.envelope` k_total) and freshness. An armband with no fresh data (older than
   `STALE_MAX_S` = 60 s, or never seen) says **STALE** (tooltip and the line under the table:
   "unknown-health floor"): proxsim then uses its "unknown" floor, the max of that floor and the
   carried risk. This is a cautious radius, not the worst case (the danger preset is larger).
   An armband in demo mode (telemetry `demo` not null, firmware of 2026-12-16) gets a yellow
   **DEMO** tag, and when it is the picked one the line under the table says
   "arm-fab0: band DEMO mode: fever (sim hr, skin, core from the band's virtual worker, not
   measured), 742 s left. These values come from the band's virtual worker, not from a
   measurement; proxsim uses them like real ones." proxsim does use them like measured values
   (same HealthState, same S_p: tested), so the tag is the only difference.
   Pick the armband the worker wears.
3. The preview ring follows the armband's live state about once a second (JS port; with the server
   also `POST /api/facts` with the snapshot). Its label says `preview S_p 14.3 m · live arm-02`;
   the solid ring, the worker label and the HUD keep showing the replayed run until the next Run
   (the hint under the table says so). With *Run uses: recording*, `/api/facts` reuses one replay
   of the recording for 5 s (`HUB_PREVIEW_CACHE_S`): a replay of a 15 MB recording takes about
   0.9 s, and it is written to its own temp file outside the recording lock, so the feed thread
   never waits on it.
4. **Run simulation** uses, per **Run uses**: the *live snapshot* (`{"source": "hub_snapshot",
   "dev": "arm-02"}`, the state at the moment of the click, frozen as a `StaticHealth` for the whole
   run; `meta.workers[0].health_source` says "hub snapshot of arm-02 at HH:MM:SS, frozen for the
   whole run ...") or *the recording, last 30 s / 60 s / 2 min / 10 min*
   (`{"source": "hub_recording", "dev": "arm-02", "last_s": 60}`, `hub_bridge.replay_health` on the
   run's time line: sim t = 0 is `last_s` seconds ago).
5. **Live run (armband buzzes)** runs the edited scenario in real time (realtime 1, at most 90 s)
   with the armband's LIVE health (`POST /api/hub/live_run`). With **buzz** on, each new SLOW / STOP
   of a decision about that worker makes the armband vibrate (`HubWarner`: `warning` / `danger`
   pattern). The status line shows the progress, the machine command and the buzzes sent / failed;
   **Cancel** stops it. While it runs the 3D replay is paused, the old result card is cleared and
   the machine HUD is dimmed under a **LIVE RUN** badge (so the big STOP of the previous run is
   not read as live). At the end the run is replayed (`GET /api/hub/live_result`) once, with the
   timeline's loop off (restored when another scene or run is shown), so it never restarts by
   itself.
   One run at a time: a live run holds the same lock as `/api/run` (429), and Connect / Disconnect
   wait (409) until it ends.

Safety of the link: the hub URL must be `http://` with a loopback or private LAN IPv4 address
(127/8, 10/8, 172.16/12, 192.168/16), `localhost` or `[::1]`, port 1-65535, no user/password, no
path, query, fragment, `%` or `\`, and not this server's own port. The server never forwards
positions, ranges, S_p or map data: the only things sent to the hub are `GET /api/state`,
`GET /api/stream` and, for a live run with buzz, `POST /api/cmd {dev, cmd: "vibrate", pattern}`
(tested on the fake hub). Redirects are never followed: the server installs a urllib opener that
refuses 3xx, so a "hub" answering `POST /api/cmd` with a redirect cannot send the bridge to another
host, and that buzz counts as failed. Connect is one critical section (parallel Connects queue;
the panel also disables Connect / Disconnect while a request is in flight), so there is exactly
one feed and one recorder.

The recording is a fixed-name JSONL in the system temp dir (`%TEMP%\px3d-hub\px3d-hub-<port>-a/b.jsonl`):
two segments, each rotated after 15 min or 16 MB. The window it covers depends on the hub's
message rate: 15-30 min at hub speed 1, but only about **6-12 min** with `hub.py --sim --speed 60`
and 3 fake devices (about 98 messages/s, 45 KB/s: one 16 MB segment in about 6 min). A "last 10
min" Run can then come back shorter; its label says "the recording is shorter than asked". It is
deleted on Disconnect and when the server stops with Ctrl+C, Ctrl+Break or the console window's
close button (SIGBREAK handler). If the process is killed hard (Task Manager, `taskkill /F`), the
file stays until the next server start or Connect, which delete leftover `px3d-hub-*` recordings
(a recording another running server still has open cannot be deleted on Windows and is kept).
The buzz is a warning to the worker, not a machine stop.

## Drive with band (live)

One worker walks LIVE in the 3D sandbox. A person wears the real armband (for example `arm-fab0`,
XIAO ESP32-S3 + LIS3DH: an accelerometer only, no gyro, no compass).

**Position is simulated; speed comes from the band.**

| what | who drives it |
|---|---|
| speed | the band: its `act` telemetry (10 s mean activity, sent every 2 s), `act_lvl` as a fallback |
| direction | the browser: W A S D / arrow keys / the on-screen pad, relative to the camera (W = away from the camera on the ground), or **Follow the scenario walk** (start -> crossing point -> beyond) |
| position | proxsim moves the worker with that speed and direction (the band has no position) |
| SLOW / STOP, buzz | the normal proxsim decisions; with **buzz** the band vibrates through the same `HubWarner` as a Live run |
| fall | the band's fall detector (see below), or the **Fall (test)** button |

How to start: press **LIVE DATA** at the top centre (see [the switch](#live-data-or-simulation-the-switch):
path mode, camera follows, buzz on), or, for keys mode and the other options: Health source
**Live hub**, Connect, pick the armband, then in **Drive with band**
pick the worker (`<i>: <id>`) and the direction mode, tick **camera follows** if wanted, and press
**Drive with band (live)**. The panel block is shown only when the server says it can drive
(`GET /api/ping` -> `hub.drive: true`); an older server shows "This server has no drive support
(update tools/server.py)." The button is enabled under the same rule as **Live run** (connected,
an armband picked, no run in progress). The click sends the edited settings without the driven
worker's scripted health, sprint, fall and timing (and, for a worker other than worker 0, without
the start / crossing point / walk speed / facing / armband side edits, which belong to worker 0),
`dev`, `warn`, `realtime: 1` and `drive: {mode}` to `POST /api/hub/live_run`.

While it runs, a **LIVE DRIVE** card sits near the top, clear of the walking worker: the sentence above, the
speed (m/s) and where it comes from, the band line (act, trend estimate, act_lvl, state, age of the
newest row), the task / check line, the fall line, the run line (time, machine command, buzzes) and
the lag note "Speed lags the band: about 2-6 s to start or stop (10 s activity mean, sent every 2
s)." The band lines (firmware of 2026-12-16, `armband-system/docs/DATA-CONTRACT.md` lines 71-72 and
87-89; `src/sandbox/drive.js` `demoText` / `fallText` / `taskText` / `checkText`):

| line | example | shown |
|---|---|---|
| demo (yellow, under the sentence) | `band demo: fever, heatstroke (sim hr, skin, core) 742 s left` | while the band's `demo` is not null; `no scenario` when `scn` is empty. The listed fields come from the band's virtual worker: proxsim's S_p uses them like real values, so this label is what tells them apart |
| task | `task: walking (experimental, display only)` | always (`-` when the band sends null); the teammate's task model, never used for the speed or the risk |
| sensor check | `sensor check: hr_stuck, imu_stuck` | only when `check` is not `[]` |
| fall | `fall: countdown 7 s`, `FALLEN (band) · fall: countdown 7 s`, `fall: check 4 s (fall candidate: NOT fallen, the band waits to see if the worker moves)`, `fall: help (help alarm raised)` | always (`fall: -` from a band without `fall_st`); seconds left = the band's `fall_left_s` of the newest row (it steps every 2 s) |

The always-visible status line and the panel's live line add `band DEMO` while the band is in demo
mode, the run's `health_source` label ends with the demo label when demo mode was on at the start,
and the finished run gets the warning note "band demo mode: N telemetry row(s) of <dev> during the
run carried simulated values (demo.sim) from the band's virtual worker, not measurements" (normal
live runs too). It has the pad
(hidden in path mode: "Following the scenario walk: start -> crossing point -> beyond"), a
**Manual speed** check box with a slider (0-2.5 m/s, for tests without walking), **Fall (test)**
and **Stop** (= Cancel). The card and the key capture exist only while driving (body class
`sbx-drive`); they are hidden in captures and presentations like the rest of the sandbox. Starting
a presentation while driving cancels the drive.

Keys: the drive keys are taken in the capture phase, so the arrow keys do not seek the timeline
and W A S D do not reach other handlers. Keys typed into a text field or a select are left alone,
Ctrl / Alt / Cmd combinations and Space are never taken, and losing the window focus releases every
key (no stuck walk). The physical key (`e.code`) is read first, so a Thai keyboard layout works.
In keys mode the server stops the worker 1 s after the last direction (dead man). Diagonals are
normalised; half a pad tilt is half the speed.

The browser polls `POST /api/hub/live_frames` every 150 ms (the same request carries the
direction up and the new frames down) and plays 0.4 s behind the newest frame. When it falls more
than 2 s behind (a slow tab), it jumps to the edge. At the end the finished run is loaded
(`GET /api/hub/live_result`) PAUSED at its last frame, with the timeline's loop off (press play or
**▶ Watch the replay** to see it again); a cancelled run holds only the time that ran.
Reloading the page during a drive resumes it.

Speed from the band (server, `tools/server.py` `DRIVE_*`):

| rule | value |
|---|---|
| start walking | `act` >= 0.025 g |
| keep walking until | `act` < 0.015 g |
| speed curve (linear between, flat outside) | 0.025 g -> 0.8 m/s, 0.07 g -> 1.3 m/s, 0.20 g -> 1.9 m/s |
| trend estimate (first row after a change) | e = act + 4 x (act - previous act), when the 2 newest rows differ by >= 0.01 g and are 1-3.5 s apart; clamped to 0.5 g |
| `act_lvl` fallback (no `act`) | rest 0, light 0.8, moderate 1.3, heavy 1.9 m/s |
| ramp | +1.2 m/s² up, -3.0 m/s² down (sim time) |
| stale | no telemetry for > 6 s: speed 0 |
| manual speed (test) | 0..2.5 m/s, replaces the band speed |

The cut points match the firmware's `act_lvl` levels (rest < 0.02 <= light < 0.07 <= moderate <
0.20 <= heavy). They are wrist / hip values: tune them on the real band.

Lag (what the person sees after starting or stopping to walk):

| step | delay |
|---|---|
| band telemetry period | 2 s |
| `act` (10 s mean) + trend estimate | about 2-6 s to start or stop; small changes up to about 10 s |
| `act_lvl` only (60 s mean) | 10-60 s |
| speed ramp | about 1 s to 1.3 m/s, 0.4 s to stop |
| browser | 150 ms poll + 0.4 s playback lag |

Falls (`tools/server.py` `band_fallen`; the band's flow is `fall_flow.h` lines 9-21, contract
lines 88-89 and 120-123): the 2026-12-16 firmware always sends `fall_st`, and sends `ev: fall` when
the still CHECK starts (the band then waits to see if the worker moves). So:

| band says | drive | why |
|---|---|---|
| `fall_st` `none` | standing | |
| `fall_st` `check` (`fall_left_s` 5..1 with demo timers, 15..1 without) | **not fallen**, keeps walking | the worker may still move; a move cancels it (`fall_cancel` `moved`) |
| `fall_st` `countdown` (10..1 s / 30..1 s) | fallen | beeping, the button cancels |
| `fall_st` `help` (`fall_left_s` null) | fallen, stays down | help alarm raised |
| `ev: fall` (detail `tree`, `rule`, `tree+rule`, `demo`) | nothing by itself once `fall_st` was seen | the rows decide |
| `ev: help` (detail = the fall's source) | fallen | |
| `ev: fall_cancel` (`moved`, `button`, `hub`), `ev: help_clear` (`button`, `hub`) | stands up at once, before the next row | |

A newer row wins over an older event, a newer event over an older row. A band that never sent
`fall_st` in this hub connection (older firmware) keeps the old rule: an `ev: fall` means fallen for
30 s, `fall_cancel` / `help_clear` clear it, `help` means fallen. The same band rule sets the
armband fall flag of a normal **Live run**, of a **live snapshot** Run and of the `fall` / k column
of the hub readout (`HubSession.band_fall`); proxsim's own `HubHealth` would hold every `ev: fall`
for 30 s, check included. A **recording** Run still uses proxsim's replay (`ev: fall` held 30 s:
it does not read `fall_st`). The real `arm-fab0` on 2026-12-16 (fall test with demo mode off,
`armband-data-api/examples/from-board/capture-esp32s3-falltest.jsonl`): `ev: fall` `demo` -> check
15 s -> countdown 30 s -> help (45.0 s after the fall) -> hub cancel (`help_clear` `hub`) -> none.
The demo timers (check 5 s, countdown 10 s) were seen only in the firmware simulator, and this
server has not been run against the board yet. The drive then shows: standing, fallen at the countdown, down
through help, up at the cancel (tested on the fake hub with shorter timers,
`tools/test_server.py` `DriveHttpTest.test_4_final_firmware_fall_flow_and_demo`).
When fallen, the worker falls forward in 3D where it stands, speed 0, and stays down
until the band's fall clears (at least the fall animation time); then it stands up where it lies
(the get-up is an instant snap). Each episode is kept as `{t, duration, dir, dist, tag_down,
t_clear}` (`meta.workers[j].falls`); proxsim sees the armband fall flag while fallen.

Limits of a drive run: 120 s of sim time by default (shorter where the base's run budget is
smaller: map runs 60 s, three machines x four workers 50 s), at most 180 s of sim time and 190 s of wall time, realtime 1 (the band
runs on wall time). One run at a time, one driven worker, one armband. The crossing tractor drives
its lane once, in about 32 s at the default speed: walk to the lane early, or edit the lane / speed
/ duration. The driven worker can leave the scenario's area (the minimap window does not follow it).

Privacy: nothing about the drive goes to the hub. The direction, the positions and the frames stay
between the browser and the local server; the hub only gets the usual `GET /api/state`,
`GET /api/stream` and, with buzz, `POST /api/cmd vibrate`.

### On the construction site (drive + help)

`base: "construction_site"` with `drive` is a drive-only base (`DRIVE_BASES` in `tools/server.py`:
listed in `GET /api/ping` `hub.drive_bases` and `GET /api/scenarios` `drive_bases`; `/api/run`,
`/api/facts` and the panel's bases do not have it). The scene is the pre-computed site: 16 crew
(the walks of `proxsim/site_construction.py`, built with the run's duration so every walk
completes and each worker then holds at its last work spot), the 5 crowd-located anchors, UWB,
the backhoe and the crane on their own scripts, safety on. The band drives one crew member
(`settings.worker.index`, default 8 = arm-09, Labourer) in `path` mode (its scripted walk at the
band's speed) or `keys` mode. Only `seed`, `duration` (10-180 s, default 120) and `worker.index`
may be set; any other setting, `safety: false`, a run without `drive` or `realtime` above 2 is a
400. Only the driven worker's band gets `vibrate`.

The help walk (ASSIST, `tools/site_assist.py`; simulated: the crew walk the site plan, a real
system would use UWB positions):

- When the driven worker falls (the band's fall or Fall (test)), the target T is where it lies.
  The walk plan is a 0.5 m grid of the site: every blocking feature, the building's columns and
  west infill walls and the hoarding (gate open), each grown by 0.4 m.
- The 2 crew with the shortest WALKING distance to T (at most 40 m on the plan; ties by id) leave
  their script at once and hurry along the smoothed route at up to 1.6 m/s (1.2 m/s² up, braking
  to stop on the spot). They stop 1.2 m from T, at least 0.8 m apart. While the worker is down,
  a free place is refilled every 1 s (for example when a helper falls itself).
- When the band clears, each helper walks back (at its own walking speed, at least 1.3 m/s) to
  the point its script reaches when it gets there, and rejoins the script without a jump. A new
  fall starts a new episode; helpers on the way back can be picked again.
- Machines: every plan (the pick, the walk back, a re-route) also blocks each machine where it
  stands at that tick (its body's bounding box grown by 1 m, and the crane's hanging load), so a
  helper walks round a stopped, digging or parked machine. Every tick a walking helper checks the
  next 3 m of its path: when a machine has come within 0.15 m of clearance of it, the helper
  re-plans round it (at most every 0.5 s); with no way round it waits (speed 0), and with 3 m or
  less to go it stops there ("with you", short of 1.2 m).
- Nothing else changes: machines keep their scripts, and the safety layer treats a helper like
  any worker (it is never switched off for them). The band still buzzes only for the driven
  worker: a machine's SLOW / STOP reaches it when its worst worker is the driven worker, or when
  the decision lists the driven worker among the workers it acts on while a helper next to it is
  the worst (so the buzz does not flap between the two).

The live frames carry `frames[k].assist`, the 5 machine tool columns and no site map; the drive
block carries `drive.assist` for the card; the final export adds `meta.sitemap`,
`sandbox.live.assist` (one row per episode) and keeps every tick (frame k = live frame k) with
the pre-computed scene's size options (DATA-SCHEMA.md, "Construction drive and help"). Tested in
`tools/test_assist.py` and `tools/test_server.py` `SiteDriveHttpTest` (a FakeHub band walking,
Fall (test) and the band's countdown -> help -> help_clear, realtime 2).

## Site lead view (`?lead=1`, the judge page's 3D site tab)

The construction site as the site lead sees it: safety status only, readable on a projector.
Turn it on with `?lead=1` (the judge page's "3D site" tab loads
`dist/proxsim-3d.html?lead=1&hub=...`), with the **Site lead view** toolbar button or with key
**L**; **Developer view** (or L) goes back to the full sandbox. Code: `src/lead/` (`status.js` =
the pure status mapping, `lead.js` = the mode, `css.js` = its styles, `inter.js` = the embedded
Inter font, no CDN). Construction scene only; a presentation (`?present=1` / `story`) or compare
mode turns it off while it runs. Load time: with `?lead=1` the warm-up cover reads "SafeFlow · 3D
site" and only warms the site itself (a few frames), not the presentation shots (about 5 s
faster; `?warm=full` or `?present=` keep the full preroll).

- **Decluttered:** the top-left event card, the machine card, the UWB site-map panel, the
  toolbar, the timeline, the sandbox panel, the debug labels (arm ids, anchors, ranges) and the
  developer layers (site map, pulses, paths, estimates, range rings) are hidden. The camera is a
  3/4 whole-site view, centred in the space the panels leave. The LIVE DATA / SIMULATION bar
  stays (top right) but compact: its drive sentence, raw error details, disclaimer line and the
  "Change hub URL" / "Advanced (What if…)" links are hidden (the footer and the live drive card
  keep the honesty lines; the error card keeps its own Change hub URL button). The live drive
  card shrinks to speed, fall line and Fall (test) / Stop.
- **Status ring per worker** (ground ring + pin): OK mint `#2FE0B5`, Needs a break amber
  `#FF8A1F`, Fell down red `#FF3B4E` (pulses), Close call white `#E8EAEE`. Mapping (the
  `status.js` header): fell = fallen / falling or the help walk's fallen worker; break = band
  risk warning or danger (caution stays OK); close = a machine is at SLOW / STOP for this worker;
  priority fell > break > close > OK. Activity: down; walking (speed at least 0.35 m/s, also a
  helper walking to help); resting (in the workers' camp and not camp crew, or health state
  rest / break); else working. Zone = the site zones (camp shown as "Rest area (camp)"; outside
  every zone = "Open site").
- **Summary strip** (top left): On site / OK / Need a break / Fell down / Close calls, plus a
  headline with the worst thing on site now; the rest of the headline comes from the same counts
  as the tiles ("Worker 26 needs a break now · 14 OK · 1 close call"). A tile click filters by
  that status; the On site tile clears every filter.
- **Filters** (right column, under the mode bar): Status, Activity, Zone chips with counts, then
  the machines (SLOW / STOP and for whom). The column shrinks when the mode bar grows (waiting /
  replay cards): the machine list scrolls first (a fade at its foot). **Whole site** and
  **Developer view** sit at the bottom right, always on screen. Filtered-out workers dim (faint
  grey ring, small grey pin, see-through body); they never vanish. Clear resets.
- **Hover** a worker (body, pin or ring) for a card: name, role, status, activity, zone and the
  nearest machine: "Crane CR1 (STOP, 10 m)" when that machine slows / stops for this worker,
  else distance only ("Crane CR1, 17 m"). **Click** pins the card and follows the worker: the
  card docks under the summary strip with a dashed leader line to the worker, and the HUD labels
  (help walk, machine tags) keep off it. **Esc**, the card's x, a click on empty ground or a
  camera change (keys 1-7) lets go; **Whole site** returns to the overview.
- **Live data:** the band's worker (the crew's arm-09) is marked "live band" and takes the band's
  number on the team's site lead (`status.js` `BAND_WORKER`, the same table as
  `judge-view/team-bridge.js` `ALIAS`: arm-fab0 = **Worker 26**) in the card, the source chip,
  the headline and the help labels; a band without an alias keeps the crew name. Its status
  comes from the band (risk, fall), position stays simulated. The drive's follow camera becomes a
  pinned follow that lasts only while the screen is LIVE: Stop (REPLAY) or SIMULATION lets go
  and the camera goes back to the whole site. Help labels name the crew "Worker N". In
  SIMULATION with the local server up, the source chip says "Simulated crew · press LIVE DATA for
  the real band".
- **Privacy:** no body data (core, heart rate, skin, WBGT) anywhere in this view; that stays on
  the worker's own phone. Simulated data is labelled ("Simulated crew", the card footers) and the
  footer "Simulation only. Not safety-certified." stays.
- Page API: `__px.lead.on(v)`, `info()`, `pick(x, y)`, `pin(j)`, `unpin()`, `filter({status,
  activity, zone})`; `info()` also gives `byDrive` (the pin came from the live drive) and `screen`.
  Tested in `tools/test_lead.mjs` (status mapping on the 60 s run, headline vs tiles, the band's
  name, + the page at 1536x864 and 1280x720: docked pinned card, drive pin release, a tall mode
  bar, On site clears every filter).

## Trees and anchor poles

- **Trees**: every near tree inside the bounds is draggable (`tree-<k>` = `env.treeList[k]`, the
  same seeded tree in every scene). Shift + drag turns it. Trees stay instanced: a move rewrites
  only that tree's instance matrices (`env.setTreePose`). Trees are scenery only.
- **Anchor poles**: `anchor-<id>` (A1, A2, A3 in the map scenario). They move but do not turn.
  A Run of `three_tractors_map` (anchored variant) sends the moved poles as `settings.anchors`
  (`[{id, x, y}]`); the server applies them to the scenario's `AnchorSpec` list (unknown id,
  poles closer than 2 m, or three poles on one line: 400; relative map: 400) and adds a warning
  "anchor poles moved ...". The replay before that Run still shows the export's anchor ranges.
- After each drop `env.rebuildGround(key)` re-plans the crop field and the ground mask from the
  current places (dressing, decorative shed, anchor poles, moved trees). The mask of each edit
  state is cached under the layout signature + the edit key; with no edits (and always while
  the presentation runs) the layout's own plan and mask are used, so the presentation is
  unchanged (checked with `tools/snap.mjs` pixel compare). The mask cache has two budgets:
  plain masks (one per layout, 12) and edit masks (3), so edits never push a plain mask out.
  At load, the scenes the stored layout edited get their edit masks drawn before the first frame
  (`warmEditMasks`). Measured with 3 moved trees saved: 41 scene switches, worst frame 57 ms
  (before the fix: 467 ms and 117 ms).
- The panel's base scenario follows the scene picked in the Scenarios menu (or shown after a
  presentation) while the panel is untouched, so **Run** simulates the scene on screen and moved
  anchor poles go with it. An edited panel is left alone; if an anchor pole is then moved in the
  map while the panel's base is another scene, the status line says to pick the map as the base.
- layout.json **schema 2**: tree and anchor entries are props with ids `tree-<k>` /
  `anchor-<id>`. Schema 1 files (and the old localStorage copy) are migrated on load: a prop
  without a scenario gets the file's `scenario`, and v1 tree / anchor entries are dropped.

## API reference (`tools/server.py`)

All JSON. Requests must come from `Host: 127.0.0.1:<port>` or `localhost:<port>`. A browser
`Origin` must be the same. POST needs `Content-Type: application/json` and a body of at most 64 KB
(413 above). Errors: `{"ok": false, "error": "..."}` with 400 (invalid input, bad JSON including
huge numbers or deep nesting, or proxsim rejected the settings), 403, 404, 405, 413, 429 (a run is
in progress, or more than 2 `/api/facts` at once), 503 (proxsim not importable; the static app
still works). The server never sends a traceback. HEAD returns headers only (also on `/api/*`).
A client that stalls for 15 s (socket timeout) is dropped. Static paths with a trailing space or
dot in any part (Windows name aliases) are 404.

| endpoint | returns |
|---|---|
| `GET /api/ping` | `{ok, server, proxsim: {ok, path, export_schema, export_log, sim_dt, hub_recording}, scenarios, busy, disclaimer, hub: {session, connected, url, default_url, live_running, drive, drive_bases}}`. `hub.drive: true` = the server can drive a worker live (the panel shows its Drive block only then). `hub.drive_bases` = the drive-only bases this server can drive (`["construction_site"]`; `[]` when proxsim or `tools/site_assist.py` does not import). `scenarios` lists `BASES` only |
| `GET /api/scenarios` | `{bases: [{key, title, group, duration, tech, map_mode, variants, machines: [{id, kind, speed_kmh, brake_decel, receivers, lane_start, lane_end, path_points, load_length}], workers: [{id, start, cross, walk_speed, armband_side, fall_t, sprint_t, sprint_trigger, height}], health, shed, t_appear, obstacles, note}], drive_bases: [{key, title, group, duration, max_duration, realtime_max, default_worker, default_worker_index, workers: [{id, role}], assist: {radius_m, n, hurry_mps, stop_m}}], enums, ranges, bounds, limits}`. `drive_bases` (construction_site: 120 s, at most 180 s, realtime at most 2, arm-09 / 8, 16 workers, help within 40 m, 2 helpers, 1.6 m/s, stop 1.2 m) is for LIVE DATA only, never in `bases` |
| `GET /api/constants` | `export3d.build_params()` (constants, info, health, radio, world, vehicle_classes, envelope_vectors, sp_vectors) + `derived` (T_R_SENSE_BY_TECH, Z_NLOS_MARGIN_BY_TECH, SOURCE_TIMEOUT_BY_TECH, VEHICLE_CLASSES, APPEAR_FRAC) + `presets` (the 5 health states) |
| `POST /api/facts` | settings -> `{machine: {a, a_eff, T_r, C_static, body_reach, swing, v_cruise, receivers, ...}, worker: {state, envelope}, S_p, S_p_healthy, k, parts}` for the edited machine at cruise (no run) |
| `POST /api/run` | settings (not `construction_site`: 400, drive only) -> the run export (DATA-SCHEMA.md: meta, frames, health, events, actuator_events, reasons, metrics with `baseline`) + `sandbox: {settings, base, warnings, timing: {total_s, sim_s, sim_runtime_s}, result: {first_stop, min_clearance, collision, baseline, S_p_min, S_p_max}}`. `meta.key` = `sandbox` |
| `GET /api/layout` | the saved `layouts/layout.json` (404 if none). Props: `{id, kind, x, y, heading, scenario?}` |
| `POST /api/layout` | validates (schema 2, or 1 migrated) and saves `layouts/layout.json` (the only file name; no client paths) |
| `POST /api/hub/connect` | `{url, transport: "sse"}` -> the status below (409 while a live run is in progress) |
| `POST /api/hub/disconnect` | stops the feed, deletes the recording |
| `GET /api/hub/status` | `{session, connected, url, msgs, reconnects, last_error, recording, armbands: {dev: {risk, psi, core, hr, state, fall, stale_s, stale, k_total, can_self_evade, reasons, state_full, band: {demo, task, check, fall_st, fall_left_s}}}}`. `fall` follows the band's fall rule once it sent `fall_st`; `band` = the display-only values of its newest row (`demo` null or `{left_s, sim, scn}`, `task`, `check` list, all null before any row). `armbands[dev].sim`: `true` = a simulated armband (`fake_device.py`, `hub.py --sim`), `false` = a real board, `null` = unknown (LIVE DATA's auto-pick prefers `false`; a client treats a missing field as `null`). No session: `{ok, session: false, connected: false, url: null, default_url, armbands: {}}` |
| `POST /api/hub/live_run` | `{settings (no worker.health), dev, warn, realtime 0.5..4, drive?}` -> starts the background run (409 no hub, 429 busy). `drive: {mode: "keys" \| "path"}` makes it a drive run: the driven worker is `settings.worker.index`, which must have no `sprint` / `fall` (400); the duration defaults to 120 s (at most 180 s of sim time, 190 s of wall time); the panel sends `realtime: 1`. `settings.base: "construction_site"` needs `drive` (else 400 "base: construction_site is drive only (send drive)"), takes only `schema`, `base`, `seed`, `safety` (true), `duration` (10-180, default 120) and `worker: {index}` (default 8, arm-09), other keys 400 "settings.<key>: not editable on the construction site (drive only)", and `realtime` at most 2. Returns the live status |
| `POST /api/hub/live_frames` | the live poll (never contacts the hub, never takes the run lock). Body, strict, all optional: `{since, events_from, reasons_from, health_from (ints 0..1e6), meta: bool, ctrl: null \| {dir: null \| [dx, dy] (sim frame x east, y north; each part and the length at most 1.5, a length over 1 scaled to 1, under 1e-3 = none; the length scales the speed), mode: null \| "keys" \| "path", speed: null \| 0..2.5 (manual, null = the band), fall_test: bool}}`. `ctrl` on a run that is not a drive run: 409. No run: `{ok, none: true, running: false, done: false}`. Else `{ok, run_id, running, done, status (the live status), k0, n, t, frames (at most 400, from since), events_from, events, reasons_from, reasons, health_from, health: [[j, row]], falls: [{worker, t, duration, dir, dist, tag_down, t_clear, source}], drive}` plus, with `meta` or `since` 0, `meta`, `metrics: {min_pair}`, `health_cols`. `done` is true only once every frame was handed out. Frames, events and health rows have the run export's format (DATA-SCHEMA.md) |
| `GET /api/hub/live_status` | `{running, done, cancelled, error, t, duration, dev, cmds: {vehicle: GO/SLOW/STOP}, worst, first_slow, first_stop, health, warnings: {sent, failed, relayed, acked, pending, codes, last}, run_id, n_frames, drive}`. `drive` is null for a normal live run; for a drive run `{worker_index, worker, dev, mode, x, y, facing, speed, target, source, act, act_est, act_lvl, band_state, band_age_s, fall_st, fall_left_s, demo, task, check, band_fallen, fallen, fall_test, dir, ctrl_age_s, path_s, path_len, lag}` (`demo` / `task` / `check`: display only, from the band's newest row: `demo` null or `{left_s, sim, scn}`, `task` a name or null, `check` a list of flag names or null when not sent). `source` (why this speed): `fallen`, `deadman` (keys: no direction for 1 s), `no_dir`, `end_of_path`, `manual`, `no_band`, `stale`, `removed`, `band` (act), `band_lvl` (act_lvl fallback). On the construction site the drive block also has `assist`: null when no help episode is active, else `{ep, down, radius_m, why, target: {worker, x, y}, helpers: [{worker, index, state, rem_m, dist_m, eta_s}]}` (`state` going / arrived / returning; farm drives have no `assist` key) |
| `POST /api/hub/live_cancel` | stops the live run (its partial run is still exported) |
| `GET /api/hub/live_result` | the live run's export (same format as `/api/run`, title "Live hub run", `sandbox.live`); 409 while running. A drive run: title "Drive with band: ...", `metrics.baseline` null (a driven walk has no no-shield twin), the walked track as the worker's path, `meta.workers[j].falls`, `meta.drive` and `sandbox.live.drive` (DATA-SCHEMA.md). A construction drive also has `meta.assist`, `meta.sitemap`, `frames[k].assist` (equal to the live frames) and `sandbox.live.assist` (the episodes) |

Settings (schema 1). Every field except `base` is optional. An absent field keeps the base scenario's value:

```json
{"schema": 1, "base": "crossing", "seed": 0, "tech": "uwb_twr", "safety": true,
 "duration": 32, "brake_policy": "spec", "variant": {"occluded": true},
 "machine": {"index": 0, "speed_kmh": 12, "brake_decel": 2.5, "receivers": 3,
             "lane_start": [5, 30], "lane_end": [95, 30], "load_length": 0},
 "worker": {"index": 0, "health": "danger",
            "armband_side": "left", "facing": "toward", "walk_speed": 1.3,
            "start": [45, 14.4], "cross": [45, 30], "timing": "collide",
            "sprint": {"t": 8, "duration": 2, "speed": 3.5, "direction": "toward_machine"},
            "fall": {"t": 10, "dir": "toward_lane"}}}
```

- `base`: `crossing, crossing_heat, body_block_nlos, fall_in_path, panic_run, radio_dropout,
  pendulum_load, cooling_robot_approach, three_tractors_map, jos3_shift`; `construction_site` only
  for a drive run (`POST /api/hub/live_run` with `drive`, rules above). `variant`: `occluded`
  (crossing family), `mode` (`anchored` / `relative`, map), `t0_min` (jos3_shift).
- Ranges: seed 0..2^31-1, duration 1..180 s (map runs up to 60 s, and duration x machines x workers
  up to 600), speed 0.2..30 km/h, brake 0.3..10 m/s², receivers 1..3, load 0..5 m (tractor only),
  walk 0.3..3 m/s, sprint 0.2..10 s at 0.5..6 m/s (default `P.SPRINT_SPEED`), core 35..42.5 °C,
  PSI 0..10, alertness 0..1, HR 40..220, points inside the bounds, start and crossing point at
  least 1 m apart.
- `health`: a preset name (`scenario` keeps the scenario's own source; `healthy / danger / impaired`
  = `scenarios.HEALTH_PRESETS`; `caution / warning` = the example states exported by
  `export3d.build_params`), or `{"preset": "custom", "core", "psi", "alertness", "hr", "risk"}`
  (core_var and act_lvl from the healthy preset). It applies to `worker.index` only. The other workers keep
  the scenario's source.
- Live hub health (needs a connected hub, else 409): `{"source": "hub_snapshot", "dev": "arm-02"}`
  (the armband's state now, frozen for the run) or `{"source": "hub_recording", "dev": "arm-02",
  "last_s": 60}` (5..1800 s of the server's own recording, replayed by `hub_bridge.replay_health`).
  There is no client file name: the recording is the server's fixed temp file.
- `anchors` (map scenario, anchored variant only): `[{"id": "A1", "x": 26, "y": 8}]`, at most 16,
  ids from the scenario, inside the bounds.

How the edits map to proxsim (server-side adapters; proxsim itself is not changed):

| edit | how |
|---|---|
| speed, brake, receivers, load, lane | fields of the base `VehicleSpec` (receivers: 3 = `scenarios.tractor_receivers`, 2 = front pair, 1 = front centre; robot 2 = front + rear). A lane edit makes a straight lane |
| start / cross / walk speed / timing | the crossing worker is rebuilt like `scenarios.crossing_worker` (same `beyond`): start, crossing point, then `beyond` m further on the same line. Timing `collide` finds where that walk crosses the machine's lane and makes the worker be there when the machine's centre is (at cruise), so without the shield it still hits, as in proxsim's design, also when the crossing point is off the lane. If the walk never crosses the lane: 400 (use timing `keep`). If the machine gets there after 180 s: 400. If the start is too close, it moves back along the walk (warning) |
| facing toward / away | sets `tag_side` so the armband is on the machine's side (LOS) or the far side (body blocks, NLOS) |
| shed (crossing family, pendulum) | recomputed when the geometry or the machine changes: the same appear-range rule (`appear_range` with `APPEAR_FRAC`, or pendulum's min over brake policies) for the EDITED machine. A generalised `_first_time_within` handles any lane; it scans only up to the run's duration. The rectangle sits beside the walk on the machine's side (identical to proxsim's for the default north walk) |
| sprint | `WorkerSpec.sprint` (t, t + duration, v toward the machine's planned position at t, or along the path). Clears `sprint_trigger` |
| fall | `WorkerSpec.fall_at` + `fall_dir`, plus an armband fall event at t + `P.FALL_DETECT_DELAY` (health state with `fall = True`; with health `scenario`, the scenario's start state is held). `fall: null` removes the fall and its armband event |
| health edit on a scripted timeline | the static state replaces the scenario's `ScriptedHealth` (warning), but without a `fall` edit the scenario's own armband fall flag is kept (fall_in_path still gets its fall event) |
| export | `export3d.run_export` takes a scenario name and records only the scenario's own health source. So the server runs the edited `Scenario` under `export3d.Capture` itself, with the health source wrapped in `export3d._RecHealth`. Then it calls `export3d.export_log(log, cap, baseline=...)`. `meta.workers[j].health_source` says `sandbox: ...` when the health was edited. `Capture` patches the module-global `sim.resolve` during a run, so the server keeps the original (`_ORIG_RESOLVE`) for `/api/facts` and `/api/scenarios`, and sets `cap.health` again after the run (proxsim adapter, no proxsim edit) |

## Measured timings (dev laptop, 2026-12-16, after the review fixes)

`POST /api/run` per base scenario, untouched settings, with the no-shield baseline run:

| base | sim time | server | response |
|---|---|---|---|
| crossing | 32 s | 0.81 s | 201 KB |
| crossing_heat | 32 s | 0.83 s | 244 KB |
| body_block_nlos | 32 s | 0.78 s | 193 KB |
| fall_in_path | 35 s | 0.67 s | 189 KB |
| panic_run | 32 s | 0.90 s | 238 KB |
| radio_dropout | 30 s | 0.85 s | 182 KB |
| pendulum_load | 30 s | 0.56 s | 182 KB |
| cooling_robot_approach | 75 s | 0.81 s | 428 KB |
| three_tractors_map | 36 s | **12.4 s** | 1480 KB |
| jos3_shift | 32 s | 0.85 s | 245 KB |

A 60 s crossing takes 1.5 s. In the browser, the fetch round trip is about 1.1 s. `app.loadRun` is 5 ms when the scene
layout is unchanged. It takes **6-7 s when the layout changes** (shed moved), because
`Environment.setLayout` rebuilds the ground mask and crops. A normal scenario switch costs the same
today.

Construction drive (2026-12-17, 16 crew + crowd-located anchors + the driven arm-09 + the help
walk; budget at realtime 1 = 1000 ms of compute per sim second):

| what | measured |
|---|---|
| sim cost, realtime off (120 s, fall 15-45 s, 2 helpers there and back) | 248 ms per sim s; tick p95 16.6 ms, max 94 ms (of 50 ms per tick) |
| FakeHub drive at realtime 1 (band walking, check -> countdown -> help -> help_clear, Stop at 28.7 s) | **0.999** sim s per wall s, at most 0.08 s behind the clock |
| the same at realtime 2 (Stop at 45.4 s) | **1.999**, at most 0.32 s behind |
| help walk: flood at the fall / helper selection / each walk-back plan | 4 ms / 0.5 ms / 6-7 ms (scipy; the pure Python flood about 90 ms); the plan grid with the machines blocked about 10 ms (cached while they stand still); the slowest help tick 24-40 ms in site runs |
| live frame | about 1.3 KB per tick; an assist block at most about 110 B |
| Stop -> replay ready (export at every tick) | 0.6 s (28.7 s run), 0.9 s (45.4 s run); about 1.7 s and 5.8 MB for 120 s |

## Limits

- The construction site is pre-computed (proxsim export): no What-if base. LIVE DATA drives one
  of its workers (drive only: seed, duration 10-180 s and the worker; realtime at most 2).
- Construction help walk: simulated (the crew walk a 0.5 m plan of the site, no real positions).
  Helpers are picked by walking distance at the fall and every 1 s while down, and stop 1.2 m from
  the lying worker; scripted crew do not react otherwise (proxsim design). Helpers plan round the
  machines where they stand at that moment (a bounding box + 1 m) and check the next 3 m every
  tick; they do not predict a machine's motion (the machine's own SLOW / STOP covers that). A
  helper's path in `meta.workers[j].path` stays its script; its true walk is in the frames.
- The real simulation runs only in Python. The browser preview ignores S_rot (turning paths) and
  needs proxsim's facts for a hanging load. It is a preview, labelled as such.
- One run at a time (429 while busy). A normal run cannot be cancelled (a live run can). The
  longest allowed run is about 70 s (a 60 s map run); a live run at most 90 s of sim time; a
  drive run 120 s by default, at most 180 s of sim time (190 s wall), realtime 1.
- Live hub: one hub session per server, SSE only (no MQTT), one armband per run (the edited
  worker). The snapshot is frozen for the whole run; the recording covers 15-30 min at hub speed
  1 but only about 6-12 min at `--speed 60` with 3 devices, and is deleted when the server stops.
  A live run is real time, so the hub must keep sending.
- Edits apply to one machine (`machine.index`) and one worker (`worker.index`). A lane is straight.
- Drive with band: the band gives speed only (no position, no heading: it has no gyro or
  compass), so the direction comes from the browser. Speed lags the band by about 2-6 s (10-60 s
  with `act_lvl` only). The crossing tractor drives its lane once (about 32 s). The minimap
  window does not follow a driven worker that walks far away, and the get-up after a fall is an
  instant snap.
- LIVE DATA / SIMULATION: one click starts a run that can buzz the band a few seconds later (the
  starting card and the drive card say "buzz on"). The remembered hub is the last one that
  connected, also a sim hub on 8080 typed in the panel: the next LIVE DATA goes there (the card
  shows the URL, simulated bands say so). The real board is told apart only by the hub's `sim`
  flag (status messages); an older hub or firmware gives `null`, and then only a single online
  band is picked by itself. SIMULATION during a live run drops its replay on purpose (the server
  keeps the result until the next run, the UI no longer offers it). The bar needs Chromium 105+
  (`body:has()`) for the map-scene placement; below 1240 px wide the HUD corners and the panel
  move under the bar. dist/proxsim-3d.html must be rebuilt (`node tools/build.mjs`) for the
  desktop shortcut to show the switch.
- Props and trees are visual only: they do not block the radio or the machines. Only anchor poles
  change the simulation, and only in the anchored map scenario. Each drop re-draws the ground
  mask: the JavaScript part is 6-12 ms, but the GPU work of the 2048 x 2048 blurred 2D-canvas mask
  shows up a few frames later as one frame of 50-150 ms (largest after the first drop; measured
  with `Input.dispatchMouseEvent` drags and direct rebuilds, 2026-12-16). A rebuild that reuses a
  cached mask (crops only) has no hitch, and a pre-warm at load only cut the first hitch from
  about 125 to 70 ms, so it is not used. Not a problem while editing; avoid dragging on stage.
- SPEC-3D.md "drag/rotate scene props (trees, shed, pickup, anchor poles)": done (trees stay
  instanced; anchor poles go to proxsim as `settings.anchors`).
- Scripted workers do not react to the machines (proxsim design). The panic sprint trigger of
  `panic_run` stays tuned to the default speed unless you set your own sprint.
- The server binds 127.0.0.1 and checks Host and Origin. It is a local demo tool, not a hardened
  web service.
