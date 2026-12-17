# SafeDor Proximity Shield: 3D simulation

**Simulation only. Not safety-certified.** (This line stays visible in the app footer and on the
results card.)

A 3D view of the `proximity-sim` (proxsim) simulator for the MIT x Bangkok Bank AI & Robotics
hackathon. Tractors, a front loader with a hanging bale, the SafeDor cooling robot and field workers
who walk, stop and fall, each with the SafeDor armband on the upper arm. The armband is a UWB tag.
Every machine carries receivers and listens. There is no GPS.

Every position, range, health value and STOP / SLOW / GO decision comes from proxsim
(`../proximity-sim`, exported to `data/*.js`). The 3D layer only shows it: it interpolates the
20 Hz frames (10 Hz on the construction site) and adds the models, the animation and the
explanation graphics.

**First view: the construction site** (`construction_site`, theme `construction`). A backhoe
loader digs with its rear arm, a crane swings a wrecking ball, a crew of 16 walks the site with
armbands. The surveyed anchors stand on the hoarding: floodlight masts on the 4 corners (the map
draws the site border through them) and hoarding posts in between. The crew's armbands build a UWB
site map on the ground (where people walk, where machines drive, where both go) and locate the
anchors clipped on with no survey at the centres of the work areas (building, excavation,
laydown, rebar yard, office yard). The big site map (right half) is on by default; **M** closes it, **T** shows the
simulated truth. The camp is drawn in 3D but never mapped (privacy zone). LIVE DATA is off on
this scene (simulation only for now). `?scenario=crossing` (or any key) opens a farm scene
instead; the farm scenes are unchanged.

## Run it

| how | what |
|---|---|
| double-click `start-demo.cmd` | starts the local sandbox server `tools/server.py` (Python, 127.0.0.1 only) and opens the built app `http://127.0.0.1:8765/dist/proxsim-3d.html`: replay, presentation and the "What if" sandbox with live proxsim runs (`SANDBOX.md`) |
| `start-demo.cmd present` | same, and starts the ~90 s presentation |
| `start-demo.cmd offline` | opens `dist/proxsim-3d.html` straight from disk: no server, no Python, no internet. Replay, presentation and the sandbox preview work; **Run simulation** is disabled with a hint |
| `start-demo.cmd offline present` | offline file + presentation |
| open `dist/proxsim-3d.html` | same as `offline`, any modern browser (Edge / Chrome), works from `file://` |
| `python tools/server.py` then `http://127.0.0.1:8765/` | dev entry `index.html` (loads the `src/` modules live, no build needed) + the sandbox API |

The launcher always opens the built, tested file `dist/proxsim-3d.html`, never the live `src/`.
Port 8765: when the proxsim-3d server already runs there, the launcher reuses it; when another
program holds the port, or Python / `tools/server.py` is missing, it opens the offline file.
The app shows "Preparing the scenes…" for about 9 s while it loads (see Performance).

For the big screen: press **F** for full screen, then **P** for the presentation (the construction
storyboard; `?present=farm` runs the farm one; `?present=story` runs the 24-shot story film, see
[STORY.md](STORY.md)).

### Live hub demo (armband buzzes on SLOW / STOP)

One click (the real armband):

1. Start the SafeDor hub that the real band talks to (`http://127.0.0.1:8081`), and switch the band
   on (same Wi-Fi as the hub).
2. Double-click `start-demo.cmd`.
3. Press **LIVE DATA** at the top centre. The app connects the hub, picks the real board
   (`arm-fab0`) and walks the worker along the scenario walk: the speed comes from the band, the
   camera follows, SLOW / STOP buzz the band. The badge says `LIVE - speed from arm-fab0` and the
   screen gets a red frame. Position is simulated; speed comes from the band.
4. Press **■ Stop**. The run is shown as a `REPLAY of a live run (not live)` (amber frame), paused
   at its last frame. **SIMULATION** goes back to the scripted scenes.
   Simulation only. Not safety-certified.

Which hub LIVE DATA uses: `?hub=http://<ip>:<port>` in the page link, else the last hub that
connected in this browser, else `http://127.0.0.1:8081`. It never tries other ports. The simulated
hub below runs on 8080: open the page once with `?hub=http://127.0.0.1:8080` (or press **Change
hub URL** on the card and type it); after it connects it is remembered, also for the next LIVE
DATA (the connecting card always shows the URL, simulated bands say `· simulated` and the badge
says `(simulated armband)`). Errors (no hub running, wrong address, another run in progress) are
said in plain words on the card, with **Connect / Change hub URL / Cancel**. See `SANDBOX.md`,
"Live data or simulation (the switch)".

Expert steps (the "What if" panel: Live run, keys mode, Run simulation with the hub's health):

1. Start the SafeDor hub with simulated armbands (from `05-Hackathons/2026-12-MIT-BBL-AI-Robotics`):
   `python armband-system/hub/hub.py --sim --sim-exe armband-system/hub/tools/fake_device.py --speed 60`
   (dashboard on `http://127.0.0.1:8080`). For the firmware's own estimator, pass a *copy* of
   `armband-system/firmware/.pio/build/native/program.exe` as `--sim-exe`. A real armband on the
   LAN works the same.
2. Double-click `start-demo.cmd` (or `python tools/server.py`) and press **What if…** in the
   toolbar.
3. In **Health source** pick **Live hub**, type `http://127.0.0.1:8080` (the field starts with the
   last hub that connected, the first time `http://127.0.0.1:8081`; or type the hub's LAN address,
   `http://` only) and press **Connect**. Pick the armband the worker wears: the preview
   ring now follows its live health; **Run simulation** uses a frozen snapshot or the recording.
4. Press **Live run (armband buzzes)**: the edited scenario runs in real time with the live
   health, each SLOW / STOP makes the armband vibrate (hub dashboard: commands and `vibrate`
   events), and the run is replayed once at the end, loop off (while it runs the 3D view pauses under a
   **LIVE RUN** badge; progress and buzzes are in the panel). Details and limits: `SANDBOX.md`.
   Simulation only. Not safety-certified.
5. **Drive with band (live)** (same panel, under the Live run button): one worker walks live in
   3D. Position is simulated; speed comes from the band. The person wearing the armband walks or
   stands still; the browser sets the direction (W A S D / arrow keys / the on-screen pad, relative
   to the camera, or "follow the scenario walk"). SLOW / STOP and the buzz work as in a Live run, and
   a fall on the band makes the worker fall in 3D until it clears. Speed lags the band by about 2-6 s.
   At the end the run loads paused at its last frame. See `SANDBOX.md`, "Drive with band (live)".

Behaviour changes of the switch (2026-12-16): a live result replays with loop off; a drive result
loads paused at its last frame; a Live run plays once; the panel's hub field starts with the
remembered hub (first time `http://127.0.0.1:8081`, not 8080); the 8080 sim hub needs `?hub=` or
**Change hub URL** once; **SIMULATION** during a live run cancels it and shows no replay.

## Presentation mode

Press **P** or click **▶ Presentation** (or `?present=1`). On the construction site (the default
first view) this runs the construction storyboard, 9 shots, about 62 s:

| # | shot | what it shows |
|---|---|---|
| 1 | SafeFlow on a construction site | title card (4 s) |
| 2 | Surveyed anchors | high view of the whole site beside the big map at t = 0: the surveyed anchors on the hoarding corners and posts fix the site border (a dashed purple line between the 4 corner masts in 3D, rings under them), nothing mapped yet (6 s) |
| 3 | Backhoe digging | the first SLOW / STOP while the backhoe digs, side view of the hoe (7 s) |
| 4 | Crane at the crossing | the crane slows for a worker crossing under the swing (7 s) |
| 5 | The map grows | walk / drive / shared cells filling in, 4x (12 s) |
| 6 | Anchor located by the crew | an unsurveyed anchor located while the crew walks (the first one located after t = 6 s, one with a visible search preferred; U1 on a building column in the shipped export, camera in front of the column face), 1.5 s before to 2.7 s after the locating moment at 0.6x, rings under the anchor, truth overlay with the error; the result line names how many armband and machine-tag ranges located it (7 s) |
| 7 | Fixer near the backhoe | a fixer walks to the building's south bay as the backhoe passes (6 s) |
| 8 | Crew size | 4 / 8 / 16 armbands: mapped area and anchors located (7 s) |
| 9 | Limits | what the simulation does not show + "Simulation only. Not safety-certified." (6 s) |

Every number in the captions comes from `meta.sitemap` / the decision reasons of the export. The
farm storyboard below runs from any farm scene, or with `?present=farm`.

`?present=story` runs the story film for the final (24 shots, ~208 s: one worker's heat day without
and with the band, the fall and HELP, the crowd-built map, the supervisor view, the crane with and
without SafeFlow, results and limits). Its data is `data/story/*.js` from `python -B -m proxsim.story
--export`; play, render (`tools/render_story.mjs`, mp4 + Thai `.th.srt`) and tests are in
[STORY.md](STORY.md).

The farm show runs about 92 s and holds the results card at the
end. Every shot sets the scenario, the sim time window, the camera move, the HUD panels and the
captions. Numbers in the captions come from the exported data (`meta`, `events`, `metrics`, the
`reason` strings parsed by `src/decision.js`) and `window.PX_SUMMARY` (`out/summary.md`). None are
typed by hand. The machine panel, the toast and the captions read the same parsed decision, so a
caption never says something the panel contradicts.

| # | shot | scenario | length |
|---|---|---|---|
| 1 | Title: SafeDor Proximity Shield | three_tractors_working | 4 s |
| 2 | Three tractors at work: a worker walks toward tractor-1, only tractor-1 slows | three_tractors_working | 8 s |
| 3 | Armband close-up: pulses to the 3 receivers | crossing (0.55x) | 6 s |
| 4 | Map without GPS (relative map, big minimap) | three_tractors_map_relative | 4 s |
| 5 | Crossing, healthy worker: SLOW, then STOP | crossing | 14 s |
| 6 | Same crossing, heat strain: split screen, slow motion at the moment both tractors hear the armband | crossing / crossing_heat | 9.4 s |
| 7 | Both stop: closest gap healthy vs heat strain | crossing / crossing_heat (0.5x) | 4.5 s |
| 8 | Without the shield: freeze before contact | crossing_nosafety | 5 s |
| 9 | Worker collapses next to the lane: STOP and hold | fall_in_path | 9 s |
| 10 | Front loader with a hanging bale | pendulum_load | 8 s |
| 11 | SafeDor cooling robot stops at a safe distance, fan and mist | cooling_robot_approach (2x) | 9 s |
| 12 | Radio lost: fail-safe STOP | radio_dropout | 5 s |
| 13 | Results card (0 collisions with the shield vs baseline collisions, ranging tech) | | 6.5 s |

`three_tractors_working` is a proxsim run made by `tools/export_working.py` (3D side; it imports
`../proximity-sim` and does not change it). Re-run it after a proxsim change:
`python tools/export_working.py` (`--check` prints the events without writing).

Keys while presenting: **Space** pause / resume, **→** / **PageDown** next shot, **←** / **PageUp**
restart or previous shot, **Home** from the start, **P** or **Esc** stop. Dragging the view also
stops the show.

The presentation is a pure function of one presentation time `T` (seconds). The same `T` always
gives the same picture, so a video can be captured frame by frame:

```
node tools/capture.mjs "dist/proxsim-3d.html?play=0&sandbox=0" --t0 0 --t1 92.3667 --fps 30 \
     --js "__px.setPresentationTime(t)" --mp4 %TEMP%/px3d/video/presentation.mp4
```

The finished video is `out/proxsim-3d-presentation.mp4` (1920x1080, 30 fps, 92.4 s, 2771 frames;
cover `out/cover.jpg` = the title frame at 2.8 s). It was rendered as PNG frames with
supersampling (`dpr=1.5`, ~0.7 s per frame on the RTX 3060: 2771 frames in 32 min), then encoded:

```
node tools/capture.mjs "dist/proxsim-3d.html?play=0&dpr=1.5&sandbox=0" --t0 0 --t1 92.3667 --fps 30 \
     --js "await __px.setPresentationTime(t)" --out %TEMP%/px3d/frames --quiet
ffmpeg -framerate 30 -i %TEMP%/px3d/frames/frame_%06d.png -vf "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,setparams=range=tv:color_primaries=bt709:color_trc=bt709:colorspace=bt709" \
     -c:v libx264 -preset slow -crf 18 -colorspace bt709 -color_primaries bt709 -color_trc bt709 \
     -movflags +faststart out/proxsim-3d-presentation.mp4
```

(`setparams` makes the colour tags stick: without it the mp4 says bt709 matrix but unknown
primaries / transfer, and some players shift the colours.)

(`__px.presentation()` returns the shot list and the total length. While a presentation time is
set, `__px.setTime` / `setCam` are ignored; `__px.stopPresentation()` or `setScenario` leave it.)

## Controls (interactive mode)

| input | action |
|---|---|
| drag / right-drag / wheel | orbit / pan / zoom (orbit camera) |
| Space | play / pause |
| ← / → (Shift: fine) | step 1 s (0.1 s) |
| Home | back to the start |
| 1 to 7 | camera: orbit, follow worker, chase tractor, armband close-up, top-down, cinematic, driver's seat |
| C | compare: crossing healthy vs heat strain, side by side |
| M (construction site) | big site map on / off (on by default) |
| T (construction site) | simulated truth on the site map (off by default): true anchor places and the map's error |
| H | hide / show the HUD (the safety footer stays) |
| F | full screen |
| P | presentation |
| toolbar | scenario menu (construction site first), layer toggles (pulses, rings, paths, estimates, labels, Map), speed 0.25x to 4x |
| **LIVE DATA** / **SIMULATION** (top centre) | LIVE DATA: connect the hub, pick the armband, walk the worker live (speed from the band); ■ Stop ends it (replay paused at the end). SIMULATION: back to the scripted scenes (again: the Scenarios list). The badge under them says what the 3D view shows: SIMULATION / LIVE / REPLAY (red frame live, amber frame replay) |
| W A S D / arrows (only while **Drive with band** runs) | walk direction of the driven worker, relative to the camera (the arrows do not seek then) |

URL parameters (all optional): `scenario=<key>` (default: `construction_site`, else `crossing`), `t=<s>`, `cam=orbit|follow|chase|closeup|top|cinematic|cab`,
`play=0` (frozen, deterministic), `hud=0`, `fx=0|1|pulses,rings,...`, `labels=0`, `speed=<x>`,
`compare=1`, `present=1` (`present=farm`: the farm storyboard; `present=story`: the story film, with `shot=S06`, `storybase=`, `render=1`, see STORY.md), `quality=low` (weaker GPUs: fewer shadows, pixel ratio 1; no worker shadows on the site), `dpr=<n>`,
`post=0`, `sandbox=0` (no "What if" panel), `warm=0` (skip the load-time warm-up: faster start,
but the first visit of each scenario can stall). Position estimates (the 2-sigma ellipses) start
off; turn them on with the toolbar or `fx=1`.

## What is on screen

- **Armband pulses**: each range measurement from the armband to a receiver, as a pulse travelling
  along the link (cyan). Dashed orange links are NLOS (shed or body in the way). A lost packet draws
  no link.
- **Rings on the ground** around each machine: the protective distance `S_p` (solid) and the
  slow-down zone `1.5 x S_p` (dashed). Green GO, amber SLOW, red STOP. Heat strain makes the ring
  bigger (health factor `k`).
- **Machine panel**: command, speed, range, `S_p`, time to contact and the reason string from proxsim.
- **Health card**: core temperature, PSI, heart rate, risk and the source of the health data (static
  preset, scripted armband timeline or JOS-3).
- **Minimap**: the map the machines build from ranges only (estimate with 2-sigma ellipse, true
  position, anchor poles). In the map runs the worker ellipses are the live map's estimates (the
  ones the RMSE in the caption measures), in the 3D view and in the minimap.
- **No-shield runs** (`*_nosafety`): red banner, the replay stops 0.3 s before contact.
- **Site map** (construction site, `src/sitemap.js`): on the ground and in the map panel, the
  0.92 m cells the crew's armbands mapped: walk (cyan), drive (amber), shared (striped). Anchors:
  surveyed, unseen, searching (with the 2-sigma ellipse) and located; the panel draws the site
  border through the surveyed corner anchors (`site.border_anchors`, "Site border (surveyed
  corners)"); the 3D view draws the same outline as a dashed purple line between the modules on
  the 4 corner masts. Anchor labels: `not heard yet`, `searching`, `rough ±x m`, `located ±x m`;
  crowd-anchor ids on the panel are drawn last with a dark halo. Machines and workers on the
  panel only once the map locates them. Close calls (first SLOW / STOP per machine and worker) as
  diamonds and timeline pins (`Backhoe slows while digging: …`). The panel also shows the mapped
  area over time and the 4 / 8 / 16 armband comparison.

## Regenerate the data

The data files in `data/` are produced by the exporter in `proximity-sim`:

```
cd ../proximity-sim
python -m proxsim.export3d --all --out ../proximity-3d/data
python -m unittest discover -s tests
cd ../proximity-3d
node tools/build.mjs
```

Same seeds and settings as `run_scenarios.py`, so the numbers match `out/summary.md`. The format is
in `DATA-SCHEMA.md`.

## Regenerate the 3D models

All models are procedural Blender scripts (no downloaded assets). Blender 5.2.3, headless:

```
blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_vehicles.py
blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_human.py
blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_props.py
node tools/build.mjs
```

They write `assets/models/*.js` (PXM v1, see `MODEL-FORMAT.md`). Models: `tractor`,
`tractor_orange`, `tractor_loader`, `pickup`, `robot`, `worker_a`, `worker_b` (rigged, walk / run /
fall / idle animation), `shed`, `anchor_pole`, `fence_post`, `hay_bale`, `tree_a`, `tree_b`,
`water_tank`, and for the construction site `backhoe_loader` and `wrecking_crane`. The data's
machine `kind` picks the model through one table, `MODEL_FOR_KIND` in `src/actors/registry.js`.
Without a model file the app falls back to simple built-in shapes; an unknown kind logs a
`console.error` and shows a placeholder box.

## Build

```
node tools/build.mjs
```

Writes `dist/proxsim-3d.html`: one self-contained file (three.js, app, models, data, CSS) that opens
from `file://`. Takes under a second. Tool details: `tools/README.md`.

Construction-site check (headless Chrome, no server, no network): `node tools/test_construction.mjs`
(`--page dev|dist`, `--only 1,2,…`, `--print-times` prints the encounter times e1 / e2 / e3 and the
first located anchor). It covers the default first view, no farm dressing, the models and tool
nodes, seeking (the site map is a pure function of t), the layout at 1920x1080 / 1536x639 /
1280x800 / 1100x700 with the big map, M / T, draw calls and console errors, and the anchors
(the 4 border anchors surveyed on corner masts, every anchor on its host, the map's site border).
`tools/test_mode_e2e.mjs` flows A-E open `scenario=crossing`; flow F checks the construction
site (LIVE DATA off, the bar clear of the big map).

## Folder layout

```
index.html            dev entry (module scripts, asset block refreshed by build.mjs)
dist/proxsim-3d.html  the offline single-file app
start-demo.cmd        launcher
src/                  app: main.js, director.js (presentation), env.js (farm), camera.js, fx.js,
                      hud.js, post.js, timeline.js, loader.js (PXM), sitemap.js (construction
                      site map), actors/ (vehicle, human, driver, registry, placeholder)
assets/models/        PXM model scripts from blender/
data/                 proxsim exports (window.PX_DATA, PX_INDEX, PX_SUMMARY)
blender/              procedural model scripts
tools/                build, serve, snapshot, capture, self-test
vendor/               three.js r184 core (MIT)
```

## Performance

Measured on the dev laptop (RTX 3060, 1920x1080, pixel ratio 1.5): 60 fps in every scenario
(~500 draw calls / 1.2 M triangles for one machine, ~1000 / 1.9 M for the three-tractor map,
shadow pass included). Crops and trees are instanced. On a weak GPU use `?quality=low`.

Loading takes about 9 s ("Preparing the scenes…"). In that time the app shows every scenario
once (shaders compiled, models uploaded, ground masks drawn on the GPU and cached per layout)
and runs the presentation once under the cover. After that a scenario switch from the menu takes
20-50 ms, and the live presentation (P or `?present=1`) runs with no frame over 100 ms (95 s
measured with a headless-Chrome frame-time probe: p50 16.7 ms, max 83 ms). Before this, every switch to
another layout froze the page for 6-8 s while the ground mask was drawn on a CPU canvas.

## Credits

- three.js r184, MIT license (`vendor/THREE-LICENSE.txt`).
- All 3D models, textures and animations are procedural (Blender Python scripts in `blender/` and
  code in `src/`). No downloaded assets.
- Simulation: `proximity-sim` (proxsim) by the SafeDor team. Thermal model via the JOS-3 bridge where
  noted in the health card.

**Simulation only. Not safety-certified.** The decision logic follows the idea of speed and
separation monitoring. It does not claim compliance with any standard.
