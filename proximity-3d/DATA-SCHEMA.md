# proximity-3d data schema (proxsim export, schema 1)

The 3D app never computes safety itself. Every motion, range, ring, decision and number comes from
the Python simulator `../proximity-sim` (proxsim) through `proxsim/export3d.py`.
**Simulation only. Not safety-certified.** (also in every file: `meta.disclaimer`).

## Make the files

```
cd ../proximity-sim
python -m proxsim.export3d --all --out ../proximity-3d/data          # every key, ~1 min
python -m proxsim.export3d --only crossing,radio_dropout --out ../proximity-3d/data
python -m proxsim.export3d --list                                    # key names
python -m proxsim.export3d --only construction_site                  # ~2 min (3 runs)
```

`data/params.js` is written only with `--all`, with `--params`, or when it is missing, so `--only`
never rewrites it.

The exporter runs the same scenarios, seeds (0) and ranging tech (UWB, `uwb_twr`) as
`run_scenarios.py`, then checks every number column of the matching `out/summary.md` row (and the
S_p, k and first action in its notes) and loads every file in node. It prints one table line per key
and exits 1 on any mismatch. If `out/summary.md` is missing it runs `run_scenarios.py` first.
Tests: `python -m unittest discover -s tests` (file `tests/test_export3d.py`).

How it works: a `Capture` context wraps `World.step`, `Radio._emit` / `Radio._range_meas`,
`sim.resolve` and `params.VIZ_HZ` during one `sim.run()` and restores them afterwards. The wrappers
only observe (no random draws), so the run is identical to a plain run (tested).

## Loading

Classic scripts (no ES module, no fetch), so they work from `file://` and can be inlined in the
single-file build:

```html
<script src="data/index.js"></script>      <!-- window.PX_INDEX, window.PX_SUMMARY -->
<script src="data/params.js"></script>     <!-- window.PX_PARAMS (sandbox preview) -->
<script src="data/crossing.js"></script>   <!-- window.PX_DATA["crossing"] -->
```

Each `data/<key>.js` is exactly two lines:

```js
window.PX_DATA=window.PX_DATA||{};
window.PX_DATA["<key>"]={"meta":{...},"frames":[...],"health":{...},"events":[...],...};
```

JSON inside: no NaN / Infinity (they are `null`), ASCII only, no `_private` keys.

## Coordinates and units

- proxsim world frame: **x east, y north, metres**; angles in **radians, counter-clockwise from +x**
  (`heading`, `facing`, ellipse `angle`). Time in seconds from the run start. Speeds m/s.
- three.js (Y up): `three.X = x`, `three.Z = -y`, `three.Y = height`. A heading `h` is
  `object.rotation.y = h` for a model whose front faces +X.
- Vehicle-frame values (receiver mounts, footprint, pendulum pivot): x forward, y left, origin at the
  footprint centre.
- Everything is 2D on flat ground (z = 0). Heights come from the models.
- Precision: positions / distances 2 decimals (cm), angles 3 (mrad), speeds 2, constants 3.
  Integral values are written as integers (`45` not `45.0`).

## Codes

| name | values |
|---|---|
| `cmd`, `cmd_active` | 0 GO, 1 SLOW, 2 STOP (`meta.cmds`) |
| `risk_idx` | index into `meta.risks` = `["ok","caution","warning","danger","unknown"]` |
| `failsafe` (bitmask) | 1 = fail-safe STOP from stale range data (`heartbeat_ok` false); 2 = GO link lost: the actuator's GO watchdog stops by itself while the decision may still be GO/SLOW |
| `nlos` (bitmask) | 1 = true NLOS (torso between tag and receiver, or tag arm under a fallen body); 2 = the radio flagged the range NLOS (first-path test, can be a false alarm) |
| booleans in rows | 0 / 1 |

Suggested beacon colour: `failsafe != 0` -> flashing red, else by `cmd` (GO green, SLOW amber,
STOP red). The wheels follow `cmd_active` (it lags `cmd` by the actuator delay).

## Keys

| key | proxsim run | summary.md row (`metrics.summary_label`) |
|---|---|---|
| `crossing` | `crossing` | `crossing` (Monte Carlo 10 seeds; frames = seed 0) |
| `crossing_heat` | `crossing_heat` (health preset `danger`) | `crossing_heat [crossing (danger)]` (MC 10) |
| `crossing_nosafety` | `crossing`, `safety=False` | `crossing`, column `no-safety baseline` |
| `fall_in_path` | `fall_in_path` | `fall_in_path` |
| `panic_run` | `panic_run`, `health="impaired"` | `panic_run [panic run (impaired envelope)]` |
| `body_block_nlos_los` | `body_block_nlos`, `tag_side="left"` | `body_block_nlos [tag facing tractor (LOS)]` |
| `body_block_nlos_nlos` | `body_block_nlos`, `tag_side="right"` | `body_block_nlos [tag away from tractor (NLOS)]` |
| `three_tractors_map_anchored` | `three_tractors_map`, `mode="anchored"` | `three_tractors_map [map anchored]` |
| `three_tractors_map_relative` | `three_tractors_map`, `mode="relative"` | `three_tractors_map [map relative]` |
| `cooling_robot_approach` | `cooling_robot_approach` | `cooling_robot_approach` |
| `radio_dropout` | `radio_dropout` | `radio_dropout` |
| `pendulum_load` | `pendulum_load`, `brake_policy="best"` | `pendulum_load [pendulum, brake best]` |
| `jos3_min1`, `jos3_min139`, `jos3_min166` | `jos3_shift` with the JOS-3 fixture at that shift minute (same sample minutes, `r_appear` and `var_r` as `run_scenarios.py`) | `jos3_shift [min 1]` / `[min 139]` / `[min 166]` |
| `jos3_curve` | S_p for every shift minute (no run) | notes of the jos3_shift rows |
| `construction_site` | `construction_site`, `mode="anchored"`, `crew=16` (see "Construction site" below) | none (one seed, not Monte Carlo); `metrics.summary_label` = `construction_site`; the results are `metrics.construction` |

The jos3 key names come from the sample minutes `run_scenarios.py` picks (start, peak strain,
after cooling, first armband fall if any); with the default fixture they are 1, 139, 166.

## data/index.js

```js
window.PX_INDEX=[{key,title,group,duration,note,kind}, ...];   // presentation order
window.PX_SUMMARY={source,disclaimer,run,columns,keys,rows,runtime_s};
```

- `PX_INDEX[i]`: `key`; `title` (English, for menus); `group` (`crossing`, `baseline`, `worker`,
  `radio`, `map`, `robot`, `machine`, `jos3`, `construction`); `duration` (s; for `jos3_curve` the shift length in s);
  `note` = one-line caption whose numbers are formatted from the exported data; `kind` = `run` or
  `curve`.
- `construction_site` is NOT listed in `PX_INDEX` (`RUN_KEYS` entry `index=False`), so the farm
  `index.js` keeps its bytes. The app lists every `PX_DATA` key missing from the index from its own
  `meta` (`title`, `group`, `duration`, `note`; `main.js` App constructor), and the menu sorts groups
  by `GROUP_ORDER` (construction first).
- `PX_SUMMARY.rows[i]`: the cells of `out/summary.md` as strings, keys `scenario, tech, collisions,
  min_clearance, first_stop, stops, nuisance, pct_stopped, unneeded, baseline, notes` (the strings
  are the source of truth), plus `num` = numbers parsed from them: `collisions` (count), `runs`
  (1, or N for a Monte Carlo row), `min_clearance` m, `mean_min_clearance` m (MC rows),
  `first_stop` s (MC rows: mean), `stops`, `nuisance`, `pct_stopped` %, `unneeded` %,
  `baseline_collision` bool, `baseline_min_clearance` m, `mc` bool.
  `run` = the "Run: ..." line, `columns` = table headers, `runtime_s` = per-scenario runtime.

## data/<key>.js (kind run)

Top level: `meta`, `frames`, `health`, `events`, `actuator_events`, `reasons`, `metrics`.

### meta

| field | meaning |
|---|---|
| `schema` | 1 |
| `key`, `title`, `group`, `note` | as in the index |
| `scenario`, `label` | proxsim scenario name and variant label |
| `tech` | ranging tech: `uwb_twr` (all exported keys), `wifi_ftm`, `ble_rssi` |
| `seed` | 0 |
| `safety` | false only for `crossing_nosafety` (vehicles keep GO; no decisions) |
| `brake_policy` | `spec` or `best` |
| `duration` | s |
| `frame_dt` | 0.05 s (20 Hz, one frame per sim tick); 0.1 s for `construction_site` (every 2nd tick) |
| `n_frames`, `t0` | frame count; time of frame 0 (= 0.05: frame k is the state after tick k, t = (k+1) * 0.05) |
| `field_size` | [100, 60] m, nominal field |
| `bbox` | [xmin, ymin, xmax, ymax] m: tight box around paths, positions, anchors, sheds (no padding) |
| `obstacles` | sheds that block the radio: [[x0, y0, x1, y1]] axis-aligned rectangles, m. In `crossing`-type runs the worker is behind it until `scenario_meta.t_appear` |
| `anchors` | fixed UWB poles [[id, x, y]] (anchored map only) |
| `receivers` | global receiver table [{id, vehicle, x, y}]: vehicle receivers first (`vehicle` = vehicle index, x/y = mount in the VEHICLE frame), then anchors (`vehicle` = -1, x/y = world). `rx_idx` in `links` / `rr` points here |
| `vehicles` | see below |
| `workers` | see below |
| `map_mode` | null, `anchored` or `relative` |
| `map_nodes` | node ids for `frames[].map` (workers and vehicles) |
| `roster` | [[worker_id, t_in, t_out]]: when an armband is checked into the machines' zone (t_out null = to the end). Before t_in the worker is not expected by the machines (behind the shed) |
| `dropouts` | [[t0, t1, worker_id or null, vehicle_id or null]]: scripted range loss (shed = radio blocked; radio_dropout) |
| `go_drops` | [[t0, t1, vehicle_id or null]]: GO link to the actuator lost |
| `scenario_meta` | scenario facts: `t_appear` / `r_appear` (s, m: worker steps out of the shed), `fall_at`, `fall_event_t`, `sprint_trigger` (m), `close_t` [t0, t1], `dropout`, `go_drop`, `brake_policy`, `t0_min` (jos3) |
| `scenario_note` | proxsim's own note string |
| `risks`, `cmds` | code tables |
| `params` | `SLOW_FACTOR` (SLOW ring = SLOW_FACTOR x S_p), `WATCH_RADIUS` m, `GO_TIMEOUT` s, `LOAD_RADIUS` m, `tag_lateral_offset` m (armband from body centre), `fall_duration` s, `range_rate_hz` (ranging rounds per worker per s) |
| `cols` | column names of every row type (same as the tables below) |
| `jos3` | jos3 keys only: `minute`, `t0_min`, `label` (start / peak strain / after cooling / fall), `risk`, `psi`, `core` C, `hr` bpm, `state`, `dev`, `r_appear` m, `S_p` m, `k` |
| `disclaimer` | "Simulation only. Not safety-certified." |

`meta.vehicles[i]`:

| field | meaning |
|---|---|
| `id` | e.g. `tractor-1`, `robot-01` |
| `kind` | `tractor`, `tractor_loader` (has a hanging load), `robot` (SafeDor cooling robot) |
| `paint` | model variant hint: `green` / `orange` alternating, `white` for the robot |
| `length`, `width` | footprint m (tractor 3.5 x 2.0, robot 0.6 x 0.5) |
| `path` | planned polyline [[x, y]] m (corners already rounded with the turning radius) |
| `path_length` | m |
| `receivers` | [{id, idx, x, y}] mounts in the vehicle frame, `idx` into `meta.receivers`. Tractors: 3 (front-left (1.65, 0.9), front-right (1.65, -0.9), rear centre (-1.65, 0): `TRACTOR_RX_INSET` 0.1 m inside the corners). Robot: 1 at (0.3, 0). Place the 3D modules at these points |
| `pendulum` | null or {L: cable length m, pivot_x: pivot ahead of the footprint centre m} |
| `a_brake` | m/s^2 brake capability of the spec |
| `a`, `a_eff` | decel the controller assumes (`a_eff` = min(a_brake, mu g)) m/s^2 |
| `T_r` | s, reaction time in S_p (sense + GO timeout + actuator delay) |
| `v_cruise`, `v_slow` | m/s (GO / SLOW speeds) |
| `mass` | kg |
| `swing_bound` | m, load swing allowance inside C |
| `body_reach`, `C_static` | m, parts of C |
| `footprint` | hazard polygon in the vehicle frame [[x, y]] (includes the swing reach for a loader) |
| `sp_cruise` | protective distance at cruise for this machine: `S_p` (with the run's health at t0), `S_p_healthy`, `k = S_p / S_p_healthy`, parts `S_m, S_h, C, Z, T_r, a, v_h, v`, `var_r` (null = sigma floor; jos3 keys use the tracker variance like run_scenarios), `k_total_badge` (health.py reference ratio). For jos3 keys S_p / k are the shift-minute values |

`meta.workers[j]`:

| field | meaning |
|---|---|
| `id` | armband id, e.g. `arm-02` |
| `height`, `body_radius` | m (body = disc of body_radius; fallen = disc of height/2 for the metrics) |
| `tag_side` | `left` / `right`: upper arm that wears the armband |
| `variant` | model hint `worker_a` / `worker_b` (alternating; the sim height stays as given) |
| `path` | scripted waypoints [[t, x, y]] (truth is in the frames) |
| `fall` | null or {t: start s, duration s, dir: rad world direction the body falls, dist: m the body centre slides, tag_down: tag arm under the body} |
| `falls` | optional (live drive runs): list of fall episodes `{t, duration, dir, dist, tag_down, t_clear}`, `t_clear` = s the worker stands up again (null = still down). When present the app uses it instead of `fall`: the active episode is the newest one with `t` <= now, until its `t_clear` |
| `sprint` | null or {t0, t1 (s), vx, vy (m/s), speed, trigger: [vehicle_id, distance m] or null} |
| `health_source` | e.g. `static preset 'healthy'`, `scripted armband health (scenario timeline)`, `JOS-3 thermoregulation model (armband JSONL arm-02, shift minute 139)` |

### frames (20 Hz)

`frames[k] = {t, w, v, links?, rr?, est?, reach?, rings?, sweep?, map?}`. Keys with no entries in
that frame are omitted (`fr.links || []`). Positions are world metres.

`w[j]` per worker (order of `meta.workers`):

| col | name | meaning |
|---|---|---|
| 0, 1 | `x`, `y` | body centre (between the feet), m |
| 2 | `facing` | rad, direction of motion; held while standing still and while fallen |
| 3 | `speed` | m/s of the body centre (during a fall: the slide speed) |
| 4 | `fallen` | 1 from the fall start to the end of the run |
| 5 | `falling` | 1 while the fall is in progress (knees buckle -> lying, `params.fall_duration`) |
| 6, 7 | `tag_x`, `tag_y` | armband position (upper arm), m |
| 8 | `risk_idx` | armband risk the machines use now |
| 9 | `k_total` | health badge: S_p(this health) / S_p(healthy) for the reference vehicle |
| 10 | `can_self_evade` | 0 = fallen / unresponsive: machines must STOP when close |
| 11 | `sprinting` | 1 inside the panic sprint window |

`v[i]` per vehicle (order of `meta.vehicles`):

| col | name | meaning |
|---|---|---|
| 0, 1 | `x`, `y` | footprint centre, m |
| 2 | `heading` | rad |
| 3 | `v` | true speed m/s (wheel spin = v / wheel radius) |
| 4 | `cmd` | safety decision this tick (beacon colour) |
| 5 | `cmd_active` | command acting on the drive now (after GO watchdog + actuator delay) |
| 6 | `S_p` | protective distance m used now. The stop rule compares the range tag -> NEAREST receiver with S_p, so the ring on the ground is the union of discs of radius S_p around the receivers (draw around the machine); SLOW ring = `params.SLOW_FACTOR` x S_p. With no reported worker (or safety off) it is the controller's S_p at the current speed for a healthy worker |
| 7 | `ttc` | s, time to contact of the reported worker (null = opening / none) |
| 8 | `reason_idx` | index into `reasons` |
| 9 | `swing` | pendulum angle rad, + = load swung forward (rotate `pendulum_pivot` about the lateral axis) |
| 10 | `failsafe` | bitmask, see Codes |
| 11 | `r_used` | m, range estimate of the reported worker (null = none) |
| 12 | `worst_worker_idx` | reported worker (-1 none) |

`links[n] = [worker_idx, rx_idx, r_meas, nlos, ok]`: one entry per range MEASURED at this tick
(UWB: 10 rounds/s per worker, so every second frame; each round ranges every receiver within 40 m).
`r_meas` m (null when lost), `ok` 0 = packet lost or radio blocked (the shed, a dropout): draw
nothing for it. Draw a pulse from the armband (`tag_x, tag_y` + arm height) to the receiver
(`meta.receivers[rx_idx]` placed with the vehicle pose, or the anchor). NLOS: dashed / orange.
Delivery latency (20-30 ms) is not shown.

`rr[n] = [rx_idx_a, rx_idx_b, r_meas, ok]`: receiver-to-receiver ranges between machines and to
anchor poles (2 Hz, map runs only): the machines locating each other without GPS.

`est[n] = [worker_idx, vehicle_idx, x, y, a, b, angle]`: estimated worker position from the closest
machine that has a 2D fix (range-only tracker; vehicle-frame fix drawn with that machine's true
pose), 2-sigma ellipse semi-axes `a`, `b` m (capped 50) and the angle of `a`.

`reach[n] = [worker_idx, x, y, radius]`: predicted reachable disc of the worker within the machine's
reaction + stopping time (centre = the estimate). Translucent disc.

`rings[n] = [worker_idx, vehicle_idx, rx_x, rx_y, r]`: only a range is known (no 2D fix yet):
circle of radius `r` around the receiver at world (`rx_x`, `rx_y`).

`sweep[n] = [vehicle_idx, [x0, y0, x1, y1, ...]]`: convex hull (world) of the footprint swept from
now until a STOP issued now would be complete (only while moving). Ground ribbon.

`map[n] = [node_idx, x, y, a, b, angle]`: live map without GPS (map runs): `meta.map_nodes[node_idx]`
estimated at (x, y) with a 2-sigma ellipse (capped 20 m). `relative` maps are rigidly aligned to the
truth for display only (rotation / reflection are free in that mode). Compare with the true
positions in `w` / `v` for the minimap.

Interpolation: the state at time t lies between frames k and k+1 with t_k = t0 + k * frame_dt.
Interpolate positions, speeds, S_p and swing linearly; angles on the shortest arc; take codes,
flags and `reason_idx` from frame k (step). Show `links` / `rr` of frame k as pulses that start at
t_k.

### health

`health = {cols, workers}`; `workers[j]` = rows `[t, risk, psi, core, hr, state, alertness, fall]`,
the first row at the first frame, then one row at every change (a step function: hold each row until
the next). `risk` string (as `meta.risks`), `psi` 0-10 (null = no trusted heart rate), `core`
armband core temperature estimate C, `hr` bpm (null = none), `state` (`working`, `resting`, `worn`,
`removed`), `alertness` 0-1 (null = no sensor; a hypothetical input used only by `panic_run`),
`fall` 1 = armband fall event within the fall hold time. Source: `meta.workers[j].health_source`.

### events, actuator_events, reasons

- `events[n] = [t, vehicle_id, cmd, reason, reason_idx]`: every change of the safety decision
  (first row = initial state at t0). `cmd` as text (`GO`, `SLOW`, `STOP`), `reason` = the first two
  reasons joined by "; ". Use for timeline markers.
- `actuator_events[n] = [t, vehicle_id, cmd_applied]`: every change of the command the actuator
  receives after the GO watchdog (shows the GO-link-loss STOP in `radio_dropout`).
- `reasons[i]` = list of reason strings (proxsim text, English) for `reason_idx` i.

### metrics

From the ground truth of THIS run (seed 0):

| field | meaning |
|---|---|
| `collision` | true clearance <= 0 at any frame |
| `moving_contact` | contact while the vehicle moves |
| `min_clearance`, `t_min_clearance`, `min_pair` | smallest true gap body -> footprint or load (m), when, [vehicle_id, worker_id] |
| `t_contact` | first time of contact (null = none). For `crossing_nosafety`: freeze the replay before it |
| `first_stop` | first STOP decision s (null = never) |
| `stops`, `nuisance_stops` | count of transitions into STOP; of them counted as nuisance |
| `pct_stopped`, `unneeded_stop_pct` | % of the run in STOP; % in STOP while not needed |
| `failsafe_frames` | frames with heartbeat_ok false |
| `stop_list` | [{t, vehicle, cmd_before, cf_clearance (m, no-stop counterfactual), nuisance, reasons}] |
| `baseline` | the same run without safety: {collision, min_clearance, t_contact} (null for the baseline key) |
| `with_safety` | `crossing_nosafety` only: {collision, min_clearance, first_stop} of the safe run |
| `mc` | `crossing`, `crossing_heat` only: 10-seed Monte Carlo stats (`n, collisions, collision_rate, min_clearance, mean_min_clearance, first_stop_mean, nuisance_mean, stops_mean, pct_stopped_mean, unneeded_mean`) = the numbers in their summary rows |
| `map_rmse_workers_mean`, `map_rmse_vehicles_mean`, `map_rmse_workers` | map runs: mean map error after t = 5 s (m) and the per-frame worker RMSE |
| `summary_label` | the `scenario` cell of the matching `PX_SUMMARY` row |
| `expected_row` | the row `run_scenarios.make_row` writes for these runs (strings; verified equal to summary.md at export time; `notes` left empty) |

On screen, prefer the summary row strings for result numbers (they are what the results card
shows) and the frame values for live numbers. Never type a number by hand.

## Construction site (`construction_site`)

Same file layout as every run key. Everything below is ADDED only to this key (farm files are
byte-identical to before; `tests/test_golden_farm.py`). Theme flag for the app:
`(meta.scenario_meta || {}).theme || 'farm'` = `'construction'`.

### Export options (thinner file, same sim run)

| option | effect |
|---|---|
| `frame_stride` 2 | frames every 2nd tick: `frame_dt` 0.1, `n_frames` 600, `t_k = t0 + k * 0.1` (t0 0.05). The `links` and `rr` of the dropped tick are merged into the kept frame before it, so no measured range is lost |
| `skip_known_anchor_rows` | no `map` rows for the 14 surveyed anchors (they never move); the 5 crowd-located anchors appear in `map` once estimated |
| `thin_far` 1.0 | no `est` / `reach` row for a worker more than 20 m (`WATCH_RADIUS`) from its machine, except inside that machine's SLOW radius (`SLOW_FACTOR * S_p` + body reach) and the worst worker of any machine |
| `thin_links` 33.0 | no `links` row from an armband to a MACHINE receiver when the worker is more than 33 m from that machine (true positions at the kept frame), unless the worker is that machine's worst worker within the next 0.5 s. Armband -> anchor rows are all kept. Display thinning only: the sim used every range (the 3D draws machine links within 32 m in multi-machine runs anyway) |
| `stable_node_order` | `meta.map_nodes` sorted by (first frame estimated, id) and `map` rows by node index, so the file is the same in every process (MapBuilder starts nodes heard in the same tick in Python set order) |
| `round_reasons` 1, `max_reasons` 3 | numbers in reason strings rounded to 1 decimal; at most 3 strings per entry, then `"(+k more)"`; only entries used by kept frames and events are written. A comparison in the text (`r=17.5 < 1.5*S_p=17.6`) keeps up to 3 more decimals when 1 decimal would make a true `a < b` read false. Display text only: the decision numbers are in the frame columns |
| `drop_private` | no worker rows in `frames.map` / `est` (and no `map_nodes` entry for a worker only ever estimated there) whose ESTIMATE lies inside `meta.sitemap.privacy` (the camp): the export never carries where people sleep. The sim and the safety decisions still used them |

### meta additions

| field | meaning |
|---|---|
| `group` | `construction` |
| `scenario_meta.theme` | `construction` |
| `scenario_meta.site` | the site layout (schema `v` 1): `bounds`, `hoarding`, `roads`, `paths`, `zones` (with `label`, `label_th`), `features` (`kind`, `rect`, `h`, `block`, ...), `signs` (`at`, `yaw_deg`, `text`), `anchor_hosts` (per anchor `host`, `h`; host one of `mast`, `hoarding`, `column`, `post`, `pole`, `shed`, `container`, `booth`, `scaffold`, `core`), `border_anchors` (`["D1", "D2", "D3", "D4"]`: the surveyed anchors on the hoarding corners, counter-clockwise from the south-west; the map panel draws the site border through them), `privacy` [[x0, y0, x1, y1]]. Defined by `proxsim/site_construction.py` `SITE` |
| `scenario_meta.crews` | crew name per worker id; `crowd_anchors` (true = 5 anchors located by the crowd), `crew` (16), `encounters` (planned E1-E3: machine, worker, expected cmd, time window) |
| `task_names` | `["drive", "dig"]` for `task_idx` |
| `anchors_unknown` | `["U1", ..., "U5"]` (building column, excavation, laydown, rebar yard, office yard): anchors whose position the estimator never reads (their true mount is still in `meta.anchors`, for the 3D view and the Truth overlay) |
| `vehicles[i].kind` / `.model` | `backhoe_loader` or `wrecking_crane` (same string) |
| `vehicles[i].paint` | `yellow` (backhoe) / `white_orange` (crane) |
| `vehicles[i].stops` | work stops `[[s, dwell, task]]`: path distance m, dwell s, task (`dig`). The backhoe digs at s = 0 for 16 s (2 cycles of 8 s); the crane has none |
| `vehicles[i].pendulum` | crane: `{L: 4, pivot_x: ...}` (wrecking ball) |
| `workers[j].role`, `.look` | role text (e.g. `Rebar fixer`) and `"hat/vest"` colours (hat yellow, white, blue, orange; vest orange, lime, none) |
| `sitemap` | the site map, see below |

### per-run vehicle columns

`meta.cols.v` = the 13 farm columns + `task_idx, tool_a, tool_b, tool_c, s`. Read them BY NAME.

| col | name | meaning |
|---|---|---|
| 13 | `task_idx` | index into `meta.task_names` (step, do not interpolate) |
| 14-16 | `tool_a`, `tool_b`, `tool_c` | 0-1 tool pose (backhoe: boom, dipper + bucket, stabilisers); frozen while the machine is stopped (`cmd_active` STOP), creeping under SLOW |
| 17 | `s` | distance driven along the path, m |

### meta.sitemap (`proxsim/sitemap.py`)

Built from the MapBuilder ESTIMATES only. Fields named `truth_*`, and precision / recall / rmse /
`err`, are scoring against simulated truth (kept apart; the Truth overlay only).

| field | meaning |
|---|---|
| `cell`, `x0`, `y0`, `nx`, `ny` | 1 m grid, origin (-2, -2), 124 x 76 cells; cell (ix, iy) covers x0 + ix .. +1 |
| `sample_hz`, `gate_2sigma` | 4 Hz; an estimate counts only when its 2-sigma major axis < 1.5 m |
| `layers`, `levels` | `["walk", "drive", "shared"]`; `[1, 8, 40]` samples |
| `privacy` | [[2, 50, 34, 70]]: the camp; no walk sample and no event position is written inside |
| `cols`, `cells` | `[ix, iy, layer, t1, t8, t40]` sorted by t1: time the cell's sample count reached 1, 8, 40 (null = never). walk = a worker estimate in the cell; drive = cells within a machine's half-width of its estimate; shared = a walk cell with a drive cell within 1 cell (t = the later of both) |
| `landmarks_cols`, `landmarks` | `[id, known, t_seen, t_located, two_sigma, err, t_heard, n_walk, n_stand, n_machine]` for all 19 anchors; known anchors `[id, 1, 0, 0, 0, 0, 0, 0, 0, 0]`; `t_seen` = first estimate, `t_located` = 2-sigma first below `located_2sigma` (null = never), `two_sigma` at the end, `err` m vs truth (scoring); `t_heard` = first range from any tag, `n_walk` / `n_stand` / `n_machine` = accepted ranges from walking armbands (> 0.3 m/s), standing armbands and machine tags up to the located moment (to the end when never located). Readers find columns by name; the first 6 are unchanged |
| `located_2sigma` | m |
| `events_cols`, `events` | `[t, v_idx, w_idx, cmd_idx, x, y]`: a machine's decision changed to SLOW (1) or STOP (2); x / y = the worst worker's gated ESTIMATE (null when none, or inside privacy) |
| `series_cols`, `series` | 1 Hz `[t, walk_m2, drive_m2, shared_m2, located, on_map, precision, recall, rmse_w, rmse_lm]`; `on_map` = workers with a gated estimate outside privacy |
| `truth_cols`, `truth_walk` | `[ix, iy, t1]` true walk cells (Truth overlay only) |
| `by_crew` | `{"4": [...], "8": [...], "16": [...]}` rows `[t, walk_m2, located, on_map]` from the same seed with the first 4 / 8 / all 16 workers (same routes) |
| `radio_load` | measured range exchanges per second of the run (airtime is not modelled) |
| `note` | the estimates-only / scoring statement |

### metrics.construction

`proxsim.site_construction.analyse(log)`: `encounters` `{E1, E2, E3}` each `{ok, t, cmd, r, S_p, note,
...}` (E1 crane STOP, `max_swing_rad`; E2 backhoe STOP while digging, `tool_change_during_stop`,
`dig_resumed`; E3 backhoe SLOW), `ok`, `problems`, `min_clearance`, `collision`,
`unplanned_stop_s` per machine, `travel_m` per machine, `pairs_below_12m`, `n_slow_events`,
`n_stop_events`.

## data/jos3_curve.js (kind curve)

`{meta, curve}`. `meta`: `n_minutes`, `duration` (s), `vehicle` {id, v_cruise}, `var_r`,
`S_p_healthy`, `S_p_min`, `S_p_max` (m), `r_appear` (m, where the jos3 crossings step out),
`samples` [[minute, label, key]], `fall_events_min`, `skipped`, `health_source`, `note`.
`curve` = columns of equal length, one value per shift minute: `minute`, `S_p` (m, lane tractor at
cruise), `k` (= S_p / S_p_healthy), `risk`, `core` (C), `psi`, `hr` (bpm), `state`, `fall` (0/1),
`removed` (0/1, band off: machines hold).

## data/params.js (sandbox preview)

`window.PX_PARAMS = {constants, info, health, radio, world, vehicle_classes, envelope_vectors,
sp_vectors}`:

- `constants`: every tagged proxsim constant {name: value}; `info` {name: [unit, tag, note]}.
- `health`: the flat health table (`params_health.H`: anchors, severities, envelope limits).
- `radio`: per tech the radio model parameters; `world`: world / kinematics parameters;
  `vehicle_classes`: tractor and cooling_robot presets.
- `envelope_vectors`: [{name, state (HealthState fields), severities, envelope {v_h, a_h, t_react_h,
  q_scale, extra_margin, can_self_evade, k_total, tag_on_body, reasons}}] computed by
  `proxsim.health.envelope` for the presets and a few example states.
- `sp_vectors`: [{machine, vehicle_id, tech, health, v, S_p, parts, machine_facts}] computed by
  `SafetyController.protective_distance` (lane tractor, loader tractor, cooling robot x 3 techs x
  3 health presets x speeds 0 / v_slow / v_cruise).

A JS port (`src/sandbox/preview.js`) reads these numbers and must reproduce the vectors; label its
output "preview". The real simulation stays in Python.

## Live runs (tools/server.py)

```python
from proxsim.export3d import run_export, export_log, capture_run
d = run_export("crossing", seed=0, tech="wifi_ftm", health="danger", safety=True,
               overrides={...}, tag_side="right")   # same dict as data/<key>.js
log, cap = capture_run("crossing", seed=0); d = export_log(log, cap)
```

`run_export` takes anything `sim.run` takes and also runs the no-safety baseline (lean) for
`metrics.baseline` (`baseline=False` to skip). `export_log` needs a Log from `capture_run` /
`run_export` (a plain `sim.run` Log lacks the per-tick truth, ranges and health). Returns the
same schema (`metrics` without `mc` / `expected_row`). A crossing takes about 1 s.

### Live run frames (`POST /api/hub/live_frames`, sandbox)

A live run (sandbox **Live run** and **Drive with band**) is streamed while it runs. The browser
pages through it with cursors and builds the same dict as above, growing:

- `meta`: as above plus `live: true`, `n_frames: null` (not known yet) and `duration` = the planned
  duration. It comes once (first reply, or when asked with `meta: true`). Live meta has no
  `sitemap` (the site map is built from the whole run; only the final export has it) and, on the
  construction site, `meta.assist` (below).
- `frames[k]`: the normal frame `{t, w, v, links?, assist?}` (12 worker columns; 13 vehicle
  columns, 18 on the construction site (`V_EXT_COLS`: `task_idx, tool_a, tool_b, tool_c, s`);
  `assist` only on the construction site, below), in pages of at most 400 from `since` (`k0` = the
  first frame's index in the reply, `n` = frames so far).
- `events` / `reasons`: the normal rows from `events_from` / `reasons_from` on (append-only; a
  reason index refers to the whole list).
- `health`: `[[j, row]]` from `health_from` on; `row` = `[t, risk, psi, core, hr, state, alertness,
  fall]` (`health_cols`), appended to `health.workers[j]`.
- `falls`: every fall episode of the driven worker so far, `{worker, t, duration, dir, dist,
  tag_down, t_clear, source}` (`source` `band` or `test`); the client copies them (without `worker`
  and `source`) into `meta.workers[worker].falls`. `t_clear` is filled in when the worker gets up.
- `run_id`: a new value means a new run: the client drops what it has and starts again from 0.

A drive run's `meta`: the driven worker's `path` is the nominal walk (`[[t, x, y]]`, t = distance /
walk speed; one point when the worker has no walk path), `fall: null`, `sprint: null`, `falls: []`;
the bbox is widened by 15 m around the start; `meta.drive = {worker_index, mode: "keys" | "path",
path: [[x, y]]}` (the scenario walk polyline: start, crossing point, beyond, in both modes, since
the drive card can switch to path mode; one point when the worker has no walk path).

The finished run (`GET /api/hub/live_result`) is a normal run export. A cancelled live run (a
drive always ends with Stop) has `meta.duration` = the last frame's `t`, so the replay ends where
the run ended. For a drive run:
`metrics.baseline` is null, the driven worker's `path` is the walked track (every 0.25 s),
`meta.workers[j].falls` holds the episodes and `meta.workers[j].fall` the one still active at the
end (or null), `meta.drive` as above, and `sandbox.live.drive = {mode, mode_end, worker_index,
falls, band: {rows, last_act, last_act_lvl, demo_rows}, lag: {telemetry_s, act_window_s,
act_lvl_window_s, note}}`.

Every live run (drive or not) also has `sandbox.live.band_demo_rows` = the number of the band's
telemetry rows received during the run with `demo` not null (the band's demo mode, armband-system
DATA-CONTRACT.md line 87: those rows carry `hr` / `skin` / `core` from the band's virtual worker,
listed in `demo.sim`). When it is above 0, `sandbox.warnings` gets "band demo mode: N telemetry
row(s) of <dev> during the run carried simulated values (demo.sim) from the band's virtual worker,
not measurements", and when demo mode was on at the start the worker's `health_source` ends with
"band DEMO mode: <scenarios> (sim <fields> from the band's virtual worker, not measured), <n> s
left at the start". proxsim uses those values like measured ones (same HealthState and S_p).

### Construction drive and help (ASSIST)

`base: "construction_site"` is a drive-only base (`DRIVE_BASES` in tools/server.py; listed in
`GET /api/ping` `hub.drive_bases` and `GET /api/scenarios` `drive_bases`, never in `/api/run`).
The band drives one worker of the pre-computed site (default arm-09, index 8); the other 15 crew
walk their scripts and the machines keep theirs. When the driven worker falls, the 2 nearest crew
by WALKING distance (within 40 m, around the site obstacles and around the machines where they
stand) walk over at 1.6 m/s and stop 1.2 m from the lying worker; after the clear they walk back
and rejoin their script (`tools/site_assist.py`). Simulated: a real system would use UWB positions. These keys exist only
on construction drive runs; farm runs and the pre-computed scene have none (treat as optional).

`meta.assist` (live header meta and the final export meta):

```json
"assist": {"radius_m": 40.0, "n": 2, "hurry_mps": 1.6, "stop_m": 1.2, "cell_m": 0.5, "pad_m": 0.4,
           "states": ["going", "arrived", "returning"],
           "cols": ["worker", "state", "rem_m", "dist_m", "eta_s"],
           "note": "Simulated: the crew walk the site plan; a real system would use UWB positions."}
```

`frames[k].assist` (live frames and the final export, same values):

```json
"assist": {"ep": 1, "to": 8, "x": 45.5, "y": 19.94, "down": 1,
           "h": [[9, 0, 10.9, 11.3, 6.8], [10, 0, 13.5, 14.8, 8.5]]}
```

| key | meaning | unit / rounding |
|---|---|---|
| `ep` | fall episode of this run, from 1 | int |
| `to` | worker index of the fallen (driven) worker | int |
| `x`, `y` | the lying position T (where the fall ends; snapped to the walk grid only for planning) | m, 2 dp |
| `down` | 1 while the driven worker is fallen, 0 after the clear (helpers walking back) | 0 / 1 |
| `h` | one row per helper (`meta.assist.cols`): `[worker index, state index into meta.assist.states, rem_m, dist_m, eta_s]`, sorted by worker index. `rem_m` = walk left on its route (0 when arrived), `dist_m` = straight distance to T, `eta_s` = time to arrive (going), 0 (arrived), time until back on its script (returning) | m 1 dp, s 1 dp |
| `why` | only while `down` = 1 and no helper is going or arrived: `"radius"` (no one within 40 m walking) or `"route"` (no walkable cell within 2 m of T) | string |

- Present on every frame from the fall tick (the frame before the body's `fallen` flag: the fall
  starts at t + dt/2) until the last helper is back on its script (or until the clear when no one
  was picked). Absent otherwise. Same `t` as the frame (positions at t).
- A new fall while helpers walk back starts episode `ep` + 1; helpers are picked again.
- At most about 110 B per frame.

`drive.assist` (POST /api/hub/live_frames `drive`, GET /api/hub/live_status `drive`), for the
LIVE DRIVE card; `null` when no episode is active (farm drives: no key):

```json
"assist": {"ep": 1, "down": true, "radius_m": 40.0, "why": null,
           "target": {"worker": "arm-09", "x": 45.5, "y": 19.94},
           "helpers": [{"worker": "arm-11", "index": 10, "state": "going",
                        "rem_m": 10.9, "dist_m": 11.3, "eta_s": 6.8}]}
```

Final export (`GET /api/hub/live_result`) extras:

- `sandbox.live.assist`: one row per episode,
  `[{ep, t_fall, t_clear, x, y, why, helpers: [{worker, index, t_start, t_arrive, walk_m,
  straight_m, t_back}]}]`. `t_clear` null when the run ended fallen; `t_arrive` / `t_back` = the
  first frame time at which the helper is there / back on its script, null when not reached;
  `walk_m` = the walk planned at the pick from the helper to its stop point (1.2 m short of T;
  the 40 m radius rule uses the walk to T itself; a later detour round a machine is not added),
  `straight_m` = straight distance to T at the pick; `why` as above when nobody came. Times 2 dp,
  distances 1 dp.
- `meta.workers[j].path` of a helper = its scripted path (the frames hold the true positions).
- `meta.sitemap` present (the export keeps the site map), `metrics.baseline` null,
  `metrics.construction` not computed. Frames every tick (`frame_dt` 0.05, frame k = live frame
  k) with the pre-computed scene's other size options (`skip_known_anchor_rows`, `thin_far`,
  `thin_links`, `round_reasons`, `max_reasons`, `drop_private`, `stable_node_order`; no
  `by_crew` sweep): `w`, `v` and `assist` equal the live frames; reason strings are rounded, so
  `v` column 8 (`reason_idx`) points into the export's own `reasons`.

## Size

About 8.8 MB for all keys (`construction_site` 1.99 MB, budget 2.0 MB; the two three-tractor map
runs are about 1.5 MB each; the rest 0.15-0.45 MB). Budget: < 10 MB (checked by the exporter).
