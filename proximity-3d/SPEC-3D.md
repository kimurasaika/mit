# proximity-3d — 3D presentation simulation of proxsim (build spec)

Goal (owner, 2026-12-16): a **3D simulation for the MIT x Bangkok Bank AI & Robotics hackathon
presentation**. Realistic-looking 3D tractors, a pickup, the SafeDor cooling robot, field workers who
really walk / run / fall, each with the SafeDor armband on the upper arm. Every motion and every
decision comes from the real simulator `../proximity-sim` (proxsim) — the 3D layer only shows it.
Deliverables: (1) an interactive 3D app for a live demo that is also a **simulation UI** (sandbox: adjust machines, workers, health, tech, layout and re-run proxsim live; see "Sandbox mode"), (2) a ~90 s 1920x1080 presentation video.

**Simulation only. Not safety-certified.** Show that line in the app footer and the video end card.

## Hard rules

- No downloads, no `npm install`, no `pip install`. Use only what is on this PC:
  - three.js r184 core (MIT): `C:/Users/User/Desktop/My Project/01-Channels/ThailandLogic/_kit/vendor/three.module.min.js` + `three.core.min.js` (+ `THREE-LICENSE.txt`). **No three.js addons exist here** (no GLTFLoader, OrbitControls, Sky, RoomEnvironment): write our own small equivalents.
  - Blender 5.2.3: `C:/Users/User/Desktop/My Project/_tools/blender-5.2.3-windows-x64/blender.exe` (run headless: `blender.exe -b --factory-startup --python script.py -- args`).
  - esbuild 0.28 binary: `C:/Users/User/Desktop/My Project/02-Software/calorie-line-bot/node_modules/.bin/esbuild.cmd` (call it by absolute path; never modify that project).
  - Headless Chrome for screenshots: newest folder under `C:/Users/User/.cache/hyperframes/chrome/chrome-headless-shell/*/chrome-headless-shell-win64/chrome-headless-shell.exe`.
  - ffmpeg 9 on PATH. Node 24. Python 3.12 + numpy/scipy/matplotlib.
  - HyperFrames CLI: `node C:/Users/User/.agents/skills/hyperframes/scripts/plugin-cli.mjs` (video render; see the `hyperframes*` skills and how `01-Channels/ThailandLogic/_kit/tools/render.mjs` drives it with `PRODUCER_BROWSER_GPU_MODE=hardware`).
- Never edit `armband-system/` (another session). In `proximity-sim/` only add the exporter
  (`proxsim/export3d.py`) + its test; keep `python -m unittest discover -s tests` green.
- Screenshots, QA frames, previews, scratch: system temp dir (`$TEMP/px3d/...`), never in the project.
  Final deliverables only in the project. Keep only the latest render.
- Heavy jobs (Blender renders, video renders) one at a time on this 15 GB RAM laptop.
- Code comments and docs in English. UI text in English (international judges).

## Folder layout

```
proximity-3d/
  SPEC-3D.md  DATA-SCHEMA.md  MODEL-FORMAT.md  README.md
  vendor/            three.module.min.js, three.core.min.js, THREE-LICENSE.txt (copied)
  blender/           export_pxm.py (Blender -> PXM), build_vehicles.py, build_human.py, build_props.py
  assets/models/     <name>.js  (PXM model as a classic script, see MODEL-FORMAT.md)
  data/              <scenario>.js (proxsim export as a classic script, see DATA-SCHEMA.md)
  src/               ES modules: main.js, loader.js, env.js, actors/*.js, fx.js, hud.js, camera.js, director.js
  index.html         dev entry (needs a local server: start-demo.cmd)
  dist/proxsim-3d.html   single-file offline build (double-click, no server)  <- the live demo file
  tools/build.mjs    esbuild bundle -> dist; tools/snap.mjs (headless screenshot); tools/serve.py
  video/             HyperFrames composition for the presentation video
  out/proxsim-3d-presentation.mp4   final video (+ cover.jpg)
  start-demo.cmd     opens dist/proxsim-3d.html (fallback: local server + index.html)
```

## Coordinates

- proxsim world: x east, y north, metres, heading CCW from +x.
- three.js: Y up. **three.X = sim x, three.Z = -sim y, three.Y = height.** A sim heading `h` is
  `object.rotation.y = h`. Every model's FRONT faces **+X**, its origin is on the ground at the
  footprint centre (vehicles) or between the feet (people). Real scale, metres.
- Blender (Z up): build models with the front toward +X; the exporter converts (x, y, z)_blender ->
  (x, z, -y)_three.

## Models (all procedural in Blender, realistic PBR look, not toon)

| name | real size | must have |
|---|---|---|
| `tractor` | 3.5 m long, 1.9 m wide, ~2.5 m to the ROPS top (small Kubota-class utility tractor; matches proxsim footprint 3.5 x 2.0) | hood with grille + headlights, engine side panels, exhaust stack, seat + steering wheel, ROPS frame or cab, fenders, big lugged rear tyres (~1.4 m) and small front tyres (~0.8 m) with rims, rear 3-point hitch, amber beacon on top (status light), **3 UWB receiver modules** at proxsim's mounts (front-left, front-right, rear centre: `(L/2-0.25, ±(W/2-0.25))`, `(-L/2+0.25, 0)`), separate wheel nodes for spin, separate front-wheel steer nodes. Two paint variants (green, orange). |
| `tractor_loader` | same + front loader / boom | a boom whose tip node `hook` carries a hanging load: separate nodes `pendulum_pivot` (rotate about the lateral axis = swing) -> chain/cable -> `load` (a 0.6 m bale or bucket). |
| `pickup` | ~5.2 x 1.85 x 1.8 m | parked farm pickup (scene dressing), glass, wheels. |
| `robot` | 0.6 x 0.5 x ~1.1 m | the SafeDor cooling robot: 4-wheel base, battery box, mast with a round fan (node `fan_rotor` spins), mist nozzle, small umbrella/shade optional, status light, 2 UWB modules. |
| `anchor_pole` | 3 m pole | fixed UWB anchor with a solar panel + module + blinking LED (`led`). |
| `shed` | ~8 x 5 x 4 m | open farm shed, corrugated roof (the radio-blocking obstacle in `crossing`). |
| props | — | fence posts, water tank, hay bales, trees (2-3 kinds), crop rows (rice/sugarcane/corn: build as instanced geometry in JS if simpler). |
| `worker_a`, `worker_b` | 1.70 m / 1.60 m | Thai field worker: long-sleeve shirt, long trousers, rubber boots, gloves optional, wide-brim hat or cap with neck cloth; continuous organic body mesh (e.g. Blender skin modifier + subdivision), **skinned** to the skeleton below. **SafeDor armband on the LEFT upper arm**: dark band + module + emissive `armband_led`. |

Human skeleton (bone names exactly): `hips, spine, chest, neck, head, shoulder.L, upperarm.L,
forearm.L, hand.L, shoulder.R, upperarm.R, forearm.R, hand.R, thigh.L, shin.L, foot.L, toe.L,
thigh.R, shin.R, foot.R, toe.R`. Rest pose: A-pose, facing +X. Markers: `tag` (on upperarm.L, the
armband centre), `head_top`.

Animation of people is **procedural in JS** (speed-matched, no foot sliding): idle (breathing,
weight shift), walk (0.5-1.8 m/s), run/sprint (up to 4 m/s), turn, flinch when the armband
vibrates (glance at the arm / at the tractor), fall (knees buckle -> lie on the ground in ~0.8 s),
lie still. Vehicles: wheels spin from speed (v / r), front wheels steer from heading rate,
beacon colour = command (GO green, SLOW amber, STOP red, fail-safe flashing red), exhaust puffs,
pendulum load angle from the data `swing`.

## Visual layer (what the judges must understand at a glance)

- Realistic daylight: own sky-gradient dome + sun (directional, soft shadows), hemisphere light,
  PMREM environment from a small procedural scene, ACES filmic tone mapping, light haze/fog.
- Ground: field soil + grass procedural canvas textures, crop rows, dirt track along the tractor path,
  the shed, trees, fence, anchor poles.
- **Ranging pulses**: thin animated rings/packets from the armband to each receiver it hears
  (UWB cyan; NLOS links dashed/orange; lost = none). Optional range label in metres.
- **Protective ring S_p** on the ground around each machine (projected ring decal), colour by command;
  SLOW ring at 1.5 S_p faint. Ring grows when the worker's health is poor (S_p from data).
- Predicted worker reachable disc (translucent) + the machine's swept path until stop (ground ribbon).
- Worker badge above the head: id, risk (ok/caution/warning/danger colours), core °C, PSI,
  `k = S_p / S_p(healthy)`; armband LED colour = risk; a vibration shake + ripple when the machine
  issues SLOW/STOP for that worker.
- HUD (DOM overlay, clean, large type): scenario title + one-line caption; machine panel (speed km/h,
  big GO/SLOW/STOP, range, S_p, TTC, reason); health card (source "JOS-3 thermoregulation model");
  minimap "map without GPS" (anchors, receivers, estimated workers with 2-sigma ellipses vs true);
  timeline with event markers; toggles (pulses, rings, paths, labels, HUD); camera buttons.
- Cameras: orbit (own controls: drag rotate, wheel zoom, right-drag pan), follow worker,
  follow tractor (chase), armband close-up, top-down, cinematic (director). Smooth transitions.
- URL params for automation: `?scenario=crossing&t=12.5&cam=chase&hud=1&play=0&fx=1`
  and `window.__px = {ready:bool, setTime(t), setCam(name), scenarios:[...]}` so tools can screenshot
  deterministic frames: `chrome-headless-shell --headless --use-angle=d3d11 --enable-gpu
  --window-size=1920,1080 --virtual-time-budget=15000 --screenshot=out.png "file:///...dist/proxsim-3d.html?..."`
  (fallback `--use-angle=swiftshader` if the GPU path fails).
- Time: the app renders state at time `t` by interpolating data frames (data at 20 Hz). Playback
  speed 0.25x-4x, pause, scrub. Deterministic: same `t` -> same picture (no Math.random at render
  time; seed any noise).

## Scenarios to show (from proxsim; export all, the director uses these)

`crossing` (healthy) and `crossing_heat` (danger) — side-by-side or replay comparison,
`fall_in_path`, `panic_run`, `body_block_nlos`, `three_tractors_map` (anchored + relative map),
`cooling_robot_approach`, `radio_dropout`, `pendulum_load`, `jos3_shift` (3 crossings at shift
minutes 1 / 139 / 166 + the S_p-vs-shift-time curve as a HUD chart). Plus a **no-safety baseline**
of `crossing` (shows the collision that the system prevents — show it tastefully: freeze before
contact + red "WITHOUT PROXIMITY SHIELD" banner).

## Sandbox mode — adjust and re-run live (owner request 2026-12-16, REQUIRED)

Blender is a build-time tool only: models are exported once to `assets/models/*.js`; opening the app
never needs Blender. The owner must be able to **use it as a simulation UI**, not only replay fixed runs:

- **Sandbox panel** ("What if"): pick a base scenario, then change: tractor speed (km/h), brake decel,
  ranging tech (UWB / Wi-Fi FTM / BLE), number of receivers per machine (1-3), worker health
  (healthy / caution / warning / danger / impaired, or custom core °C + PSI + alertness), armband
  side (left/right) and facing (toward/away from the machine), worker behaviour (walk speed, sprint at
  t, fall at t), hanging-load length, safety on/off (baseline), seed.
- **Edit in 3D**: drag on the ground to set the worker's start and crossing point and the tractor lane
  start/end; drag/rotate scene props (trees, shed, pickup, anchor poles) and save the layout
  (`layout.json` export/import + localStorage). Pick model variants (tractor green/orange, worker a/b).
- **Instant preview** while dragging sliders: a small JS port of the protective-distance formula and
  the health envelope (`src/sandbox/preview.js`, constants read from data exported by proxsim, not
  retyped) redraws the S_p ring immediately, labelled "preview".
- **Run simulation** button: POST the settings to a local server `tools/server.py` (stdlib
  http.server; serves proximity-3d/ and `POST /api/run`) that imports proxsim from `../proximity-sim`,
  calls `proxsim.sim.run(name, seed, tech, health, safety, overrides=...)`, converts the Log with
  `proxsim.export3d` (expose `export_log(log) -> dict`, same schema as data/*.js) and returns JSON;
  the app replays it at once (target < 5 s). The real Python simulator stays the single source of truth.
- `start-demo.cmd` starts `tools/server.py` and opens `http://localhost:8765/`. The offline file
  `dist/proxsim-3d.html` still works without a server: replay + preview work, Run is disabled with a
  hint ("start-demo.cmd for live simulation").
- Validate server input (ranges, enums); bind to 127.0.0.1 only.

## Presentation video (~90 s, 1920x1080, 30 fps, captions, no narration, no music required)

1. Title card: "SafeDor Proximity Shield — the armband is the tag, machines listen, no GPS" (4 s)
2. Establishing: field, 3 tractors working, workers with armbands, pulses (8 s)
3. Close-up: armband on the upper arm -> pulses to 3 receivers on the tractor; minimap forms
   without GPS (10 s)
4. `crossing` healthy: worker steps out from behind the shed; SLOW then STOP before the ring (14 s)
5. Same moment, heat strain from JOS-3 (core 39.2 °C, PSI 8): ring 13.2 -> 16.2 m, stops 4.8 s earlier (14 s)
6. Without the shield (baseline): freeze before contact (5 s)
7. `fall_in_path`: collapse -> machine stops and holds (9 s)
8. `pendulum_load`: hanging load swing included in the stopping distance (8 s)
9. `cooling_robot_approach`: SafeDor robot drives to the hot worker, stops at a safe distance, fan on (9 s)
10. `radio_dropout`: link lost -> fail-safe STOP (5 s)
11. Results card from `proximity-sim/out/summary.md` (0 collisions with UWB in every scenario vs
    baseline collides; BLE alone not enough) + "Simulation only. Not safety-certified." (6 s)

Numbers on screen must come from the exported data or `proximity-sim/out/summary.md`, never typed by hand.

## Construction site (added 2026-12-16, first view)

The default first view is `construction_site` (theme `construction` in
`meta.scenario_meta.theme`; `DEFAULT_SCENES = ['construction_site', 'crossing']` in `src/main.js`,
so without the export the app opens `crossing` as before). `?scenario=<key>` always wins. The
farm scenes, their data files and the farm storyboard are unchanged (`?present=farm`).

- Machines: `backhoe_loader` (digs with the rear arm; front bucket, boom, stick, bucket driven
  by the generic tool channels `tool_a/b/c`) and `wrecking_crane` (swings a hanging wrecking
  ball; the ball is the pendulum, `setPendulumLength(spec.pendulum.L)`, swing clamp from the
  pivot's `extra.swing_min`). Kinds map to models through one table, `MODEL_FOR_KIND` in
  `src/actors/registry.js`; an unknown kind logs `console.error` and shows a placeholder box.
- Crew: 16 workers built by `makeSiteWorkerGroup` (hard hats yellow / white / blue / orange,
  orange or lime vests); each has a role shown in the badge and the health card. Workers cast
  shadows only within 45 m of the camera focus, none under `quality=low`.
- Data: 10 Hz frames (`frame_dt` 0.1); extra v columns `task_idx`, `tool_a`, `tool_b`, `tool_c`,
  `s` read by name from `meta.cols.v`; the site map in `meta.sitemap` (cells, landmarks,
  events, series, truth, crew-size comparison; `DATA-SCHEMA.md`).
- Site map (`src/sitemap.js`): ground layer (instanced 0.92 m cells: walk / drive / shared) and
  the map panel (big by default, right half; **M** toggles, **T** shows the simulated truth).
  The camp is visible in 3D and never mapped (privacy zone, hatched on the panel). Everything is
  a pure function of t, so seeking gives the same picture.
- LIVE DATA is disabled on the construction site (tooltip: "Live data runs on the farm scenes.
  The construction site is simulation only for now."); the What-if panel keeps its farm base and
  says the scene is pre-computed.
- Labels on the site are decluttered (`hud.js` `_siteLabels`, `LabelLayer` `drop`): machine tags
  first, then the ranges they act on, the worker each machine acts on and workers inside a slow
  zone; anchor, zone and other worker labels are hidden (not stacked) when they would cover one
  of those, a HUD panel or the screen edge; a range label or acted-on worker label pushed back
  onto a machine tag by a panel moves below the tag (hidden only if that is blocked too).
  Timeline pins: STOP labels first, then SLOW; a label
  with no free row is hidden (the mark and its tooltip stay). Farm scenes keep the old rules.
- Chase camera on the site: the crane is filmed 3/4 from its right side (the ball swings along
  the machine's axis); the backhoe swings to a side view of the hoe while it digs (blended by
  the proxsim `tool_c` channel) and back to the rear chase when it drives. **Top** with the big
  map fits the whole site into the left half. The toast sits clear of the fleet panel, and in the
  left half with the big map.
- `construction_site` is not in `data/index.js` (the farm index keeps its bytes); the app lists it
  from its own `meta` like any run exported outside the index.
- The title card on the construction site says "SafeFlow Proximity Shield" (the farm scenes keep
  "SafeDor").

Story film (`?present=story`, 24 shots, ~208 s, the storyboard in
`../docs/presentation/STORYBOARD-TH.md`): its own Director branch (`src/story/`), data in
`data/story/*.js` from `proxsim.story`; see STORY.md. The two storyboards below are unchanged.

Construction storyboard (`?present=1` or **P** on the construction site, ~62 s, 9 shots): title
card, surveyed anchors, backhoe digging, crane at the crossing, the map grows (4x), an
unsurveyed anchor located by the crew (truth on), a fixer near the backhoe, crew size 4 / 8 / 16, limits
card with "Simulation only. Not safety-certified." Caption numbers come from `meta.sitemap` and
the decision reasons, never typed by hand. The survey shot frames the whole hoarding rectangle
beside the big map: 14 surveyed anchors, the 4 corner masts fix the site border (drawn on the
map through `site.border_anchors`). The anchor shot shows the first anchor located after the
survey shot (t >= 6 s), preferring one whose search is visible (first estimate to located >= 1 s),
else the first located after 6 s (U1 on the building column in the shipped export, filmed from
inside the ground storey in front of the column face); the work-area anchors next to the standing
crew are located in the first second. `__px.encounters().firstLocated` still reports the first
located anchor of all.

Anchor hosts (`env.js`, `site.anchor_hosts`): `mast` floodlight mast with the lamps toward the
site centre (the 4 corners and the office yard), `hoarding` extended hoarding post just inside
the panels and tied back to them, `column` module on the RC column face, `post`, `pole`, `shed`
(under the open shed's eave), `container` / `booth` / `scaffold` / `core`. Anchor labels sit
0.5 m above the module (`h` + 0.5).
