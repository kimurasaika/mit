# proxsim: armband tag + machine receivers, no GPS

**Simulation and design study only. Not safety-certified.** The decision logic follows the idea of
speed and separation monitoring (ISO/TS 15066) and the approach-speed idea of ISO 13855. It does not
claim compliance with any standard. Every `[est]` constant below is our estimate and must be
measured before any real use.

## What it is

The SafeDor armband on the upper arm is a radio **tag**. Tractors, AGVs and the cooling robot carry
**receivers** (2-3 per machine). There is no GPS. From ranges only, proxsim:

1. tracks each worker relative to each machine (`PairTracker`: Kalman filter on range and range
   rate, innovation gate, NLOS variance inflation; 2D fix from >= 2 receivers on one machine),
2. builds a live map without GPS (`MapBuilder`: `anchored` with 3 fixed poles, or `relative` with
   MDS + Procrustes, where rotation and reflection stay free),
3. predicts with no-training models: worker reachable disc `r(tau)` from the health envelope,
   machine swept footprint along its own planned path until it stops,
4. decides STOP / SLOW / GO per machine every tick:
   `S_p = S_m + S_h + C + Z`, with `S_m = v T_r + v^2 / 2a + S_rot`, `S_h = v_h (T_r + T_s)`,
   `T_r = sense + GO_TIMEOUT + actuator delay` (a lost STOP message is only noticed by the
   actuator's GO watchdog), `S_rot = 2 rho sin(dpsi/2)` when the planned path turns by `dpsi`
   within the stop (`rho` = farthest hazard point from the vehicle origin; path corners are
   rounded with the tractor turning radius), `Z = 3 sigma_r + NLOS margin` (the margin equals the
   worst body-block bias of the radio model), `C` = body reach + load swing + margins + health
   `extra_margin`; plus TTC rules, a 2D reach-vs-sweep check, hysteresis, and a GO heartbeat (the
   actuator stops by itself when GO messages stop),
   fail-safe STOP when a worker's ranges go stale: inside the watch radius; or when the reachable
   bound `r_last - (v + v_h) * age` enters `1.5 S_p`; or when the worker is on the zone **roster**
   (armband checked in) but was never heard, and the tech cannot guarantee to hear a body-blocked
   tag far enough out (BLE RSSI: < 1 m); or when the band is reported removed,
5. grows the safety ring when the worker's health is poor: the JOS-3 heat strain, alertness, fall
   and band state map to a larger `v_h`, slower reaction, more `extra_margin`, and
   `can_self_evade = False` when fallen. The badge `k_total` is the ratio for the reference
   vehicle of `health.py`; `summary.md` reports `k = S_p / S_p(healthy)` for the actual machine.
   A worse state never gives a smaller envelope; missing numbers carry the last known values
   (within `STALE_MAX_S`),
6. accounts for machine momentum and a hanging (pendulum) load. A stop from `v` at `a` lasts
   `T_s = v/a`; the exact pendulum solution (Jacobi elliptic functions) gives the swing for that
   braking time, then the free swing after rest (`1 - cos theta = (a/g) sin theta_s`). Only a
   brake longer than half a swing period reaches the long-brake bound `2 atan(a/g)`. At 12 km/h
   with a 2.5 m load the load swings 36 deg (1.46 m), not 53 deg (2.0 m). `C` adds a resume
   allowance `2 * 2 atan(a_accel/g)`, and a **swing settle hold** keeps the machine from speeding up
   again after any slow-down until the modelled swing has decayed (no pumping by SLOW / GO / STOP
   cycles). Brake policy `best` minimises the total forward reach; with a load at rest it is the
   hardest allowed brake (`a_eff`): see `predict.best_brake_decel`.

## How to run

From this folder, Python 3.12 with numpy, scipy and matplotlib (no install, no venv):

```bash
python -m unittest discover -s tests          # all tests (about 30-40 s)
python run_scenarios.py                       # all 11 scenarios (about 50-70 s)
python run_scenarios.py --only crossing_heat  # one scenario (comma list allowed; merges its rows
                                              # into out/summary.md, other pages stay as they were)
python run_scenarios.py --tech wifi_ftm       # other ranging tech: uwb_twr | wifi_ftm | ble_rssi
python run_scenarios.py --mc 20               # Monte Carlo seeds per row
python run_scenarios.py --only jos3_shift --jos3 path/to/stdout.jsonl
python run_scenarios.py --out some/folder     # default: out/
```

Give `--out <dir>` to partial runs with `--tech` / `--jos3` / `--mc`, so `out/` keeps one
consistent full run (a partial run into `out/` merges its rows into `out/summary.md`).

Outputs in `out/` (overwritten; a full run deletes older files there):

- `<name>.html`: one self-contained replay per scenario (inline JS and JSON, no external URL).
  Variants are side by side with one shared time slider, play / pause and speed. It shows the true
  and estimated worker (2-sigma ellipse), range rings, the reachable disc, each machine's footprint,
  heading, receivers, swept path, the `S_p` ring coloured GO green / SLOW amber / STOP red, the
  hanging load, map nodes, and a health badge (risk, `k_total`). The HUD gives the command and the
  reason. A table of decision events sits under each panel.
- `<name>.png`: range vs `S_p`, command timeline, true clearance (no-safety baseline dashed), plus
  an extra panel for the map (RMSE), the pendulum (brake trade-off) and tech_compare (Monte Carlo).
- `jos3_shift.png`: `S_p` and `k = S_p / S_p(healthy)` (this tractor and tech) over the 4 h shift
  with the armband risk band, fall events (red markers), band-removed minutes (hatched) and the
  sampled minutes; `jos3_shift_crossings.png`: the crossings (start, peak strain, after cooling if
  `S_p` really dropped, and a crossing just before an armband fall if there is one).
- `summary.md`: one row per scenario variant: collisions, min clearance, first STOP, stops,
  nuisance stops, % stopped, % stop not needed (stopped while the no-stop counterfactual stays
  clear: lost availability), the no-safety baseline, and notes. `params.md`: the constants.

## Plug-in for the JOS-3 armband session

```python
from proxsim.jos3_bridge import Jos3JsonlHealth; from proxsim.sim import run
src = Jos3JsonlHealth('stdout.jsonl')          # the armband sim's JSONL (file, text, or .feed(line))
log = run('crossing', health=src); print(log.metrics().to_dict())
```

`health=` takes any `types.HealthSource` (`.get(t, dev) -> HealthState`). Unknown JSON keys (for
example the coming `_truth` keys) are ignored. `Jos3JsonlHealth(..., t0_min=140)` maps sim time 0 to
shift minute 140. `run(..., roster=...)` is not needed: the zone roster comes from
`scenario.meta["roster"]` (default: every worker checked in for the whole run); a real system gets
it from the armband check-in at the zone gate.

stdin pipe (batch: `--jos3 -` reads stdin to the end before the simulation starts, so run the
armband sim with `--speed 0`). **Never run `armband-system/firmware/.pio/build/native/program.exe`
in place**: Windows locks a running exe and the armband session's relink fails. Pipe from a copy
(Git Bash):

```bash
cp ../armband-system/firmware/.pio/build/native/program.exe "$TEMP/program-copy.exe"
"$TEMP/program-copy.exe" --role armband --scenario full_shift --speed 0 --duration-min 240 --truth \
  | python run_scenarios.py --only jos3_shift --jos3 -
rm "$TEMP/program-copy.exe"
```

Or let proxsim make the copy: `python run_scenarios.py --only jos3_shift --jos3 run`
(`jos3_bridge.run_program()` copies the exe to the temp dir, runs it, deletes the copy;
`Jos3JsonlHealth.from_program()` also deletes its temp JSONL after parsing).
The test fixture `tests/fixtures/jos3_full_shift_1min.jsonl` is the current exe's `full_shift`
output (seed 1) with telemetry thinned to one row per minute; events, status and `#` lines kept.

## Live hub bridge

`proxsim/hub_bridge.py` connects proxsim live to the SafeDor hub (`armband-system/hub/hub.py`): armband
health in (SSE `/api/stream` + `/api/state`, or MQTT), vibrate warnings out (`SLOW` -> `warning`,
`STOP` -> `danger`, only `{dev, cmd, pattern}` is sent: no positions, ranges or `S_p`). A demo bridge,
not safety-certified. Health is fail-safe: while the hub link is down, the device reported offline, or the
data is older than `STALE_MAX_S` on the device clock, proxsim uses the `unknown` floor (worst-case radius).
Details, failure table and the demo (hub in its own terminal, `--duration-min 1440`): [HUB-BRIDGE.md](HUB-BRIDGE.md).

```bash
python -m proxsim.hub_bridge --hub http://127.0.0.1:8091 --probe 5        # armband health, no sim
python -m proxsim.hub_bridge --hub http://127.0.0.1:8091 --realtime 1     # crossing with live health + warnings
python -m unittest tests.test_hub_live      # real hub + fake devices (skip: PROXSIM_SKIP_HUB=1)
```

`sim.run` has three optional live hooks (all default `None` = the batch run, bit-identical):
`on_tick(t, decisions, health)`, `realtime=r` (r sim-s per wall-s) and `stop_event` (ends early with a
truncated, valid `Log`).

## Files

| file | role |
|---|---|
| `proxsim/types.py` | shared dataclasses (contract; fields are only added at the end) |
| `proxsim/params.py` | the single access point for every constant; re-exports `params_radio` (`RADIO`, `radio_value`, `radio_tech`) and `params_health` (`HEALTH`, `H`, `HEALTH_TABLE`) |
| `proxsim/world.py` | truth: worker motion (waypoints, sprint, distance-triggered sprint, fall), vehicle path following with GO/SLOW/STOP, braking, actuator delay, pendulum load |
| `proxsim/radio.py` | ranges per tech: UWB DS-TWR, Wi-Fi FTM, BLE RSSI; body shadow NLOS, loss, latency, dropouts |
| `proxsim/tracking.py` | `PairTracker`, 2D fix, `MapBuilder` (anchored / relative, crowd-located anchors), Procrustes, map RMSE |
| `proxsim/sitemap.py` | `SiteMapper`: walk / drive / shared cells, close-call events and landmark states from the map estimates (no truth); scoring kept apart |
| `proxsim/site_construction.py` | the construction site: layout (`SITE`), 16-person crew, backhoe + wrecking-ball crane, planned encounters, `analyse`, `--check` CLI |
| `proxsim/predict.py` | stopping distance, pendulum swing (braking time aware), settle time, `best_brake_decel`, path fillet / turn sweep, swept footprint, reachable radius |
| `proxsim/health.py` | `HealthState -> HumanEnvelope` |
| `proxsim/safety.py` | `SafetyController.decide` (roster, lost-tag reachable bound, band removed, swing settle hold), `guaranteed_detect_range`, `GoHeartbeat` |
| `proxsim/jos3_bridge.py` | JOS-3 JSONL reader, `StaticHealth`, `ScriptedHealth`, `shift_series`, `run_program` |
| `proxsim/scenarios.py` | the 12 scenarios, health presets, `VARIANTS` for side-by-side pages |
| `proxsim/sim.py` | `run(name, seed, tech, health, safety, ...) -> Log` at `dt = 0.05 s`, every frame logged; live hooks `on_tick`, `realtime`, `stop_event` |
| `proxsim/hub_bridge.py` | live bridge to the SafeDor hub: `HubFeed`, `HubHealth`, `HubRecorder`, `HubWarner`, `run_live`, CLI (see HUB-BRIDGE.md) |
| `proxsim/metrics.py` | true clearance, collision, first STOP, nuisance stops, % stop not needed, Monte Carlo summary |
| `proxsim/viz.py` | `write_html`, `write_png`, `write_jos3_png` |
| `run_scenarios.py` | CLI, `out/summary.md` |

## Story film data (`proxsim/story.py`, `proxsim/story_shifts.py`)

The data of the 3D story film (`proximity-3d/?present=story`, see `proximity-3d/STORY.md`):

```
python -B -m proxsim.story --check                       # all tiers (A: R1/farm sha unchanged, B: story runs), ~20 min
python -B -m proxsim.story --export [--only r2,r3n,r3,r4,map16,shifts]
```

- R2: the construction run without SafeFlow (crane contact). R3n / R3 / R4: the hero (arm-10,
  named in one constant) without a band, with the band (rest in shade), and a day he keeps working
  (scripted `fall_at`, FALL check, HELP, the nearest helpers by walking distance on `walkgrid`).
- map16: 16 bands, 5 min, the site map filling in.
- shifts: 5 simulated shifts × 8 hours (one 90 s sample per hour); per zone × hour: workers,
  heat exposure (worker-minutes × sun/shade × hour factor, design assumptions), close calls. A
  cell of one shift is published only with 5 or more distinct workers (k = 5); no per-worker
  position is exported. The top zone gets the nearest shade by walking distance.
- Writes `proximity-3d/data/story/*.js` + `story_manifest.js` (sha256 of every file) and checks that
  the top-level `proximity-3d/data/*.js` files keep their sha256.
- Tests: `python -B -m unittest tests.test_walkgrid tests.test_story`.

## Scenarios

1. `crossing`: healthy worker steps out from behind a shed (radio blocked until then) and walks
   across a tractor lane, tractor 12 km/h, UWB. The no-safety run hits the worker.
2. `crossing_heat`: same geometry, worker in `danger` (psi 8, core 39.2 C): larger ring, earlier
   STOP, more clearance. Page shows it beside `crossing`.
3. `fall_in_path`: worker 1.2 m from the lane falls toward it; the armband fall event (1 s later)
   sets `can_self_evade = False`; the tractor STOPs and stays stopped.
4. `panic_run`: impaired worker sprints (3.5 m/s) toward the moving tractor; impaired vs healthy
   envelope. The sprint is faster than any envelope `v_h` (impaired max 3.0 m/s): an
   out-of-envelope test that the TTC rule has to catch.
5. `body_block_nlos`: arm tag facing the tractor vs on the far side of the body (NLOS bias).
6. `three_tractors_map`: 3 tractors, 4 workers, map `anchored` (3 poles) vs `relative` (none).
   Path corners are rounded with the turning radius. With `--tech wifi_ftm` (2 Hz) the relative
   map does not form ("map not formed" in the notes): too few ranges per second for MDS.
7. `cooling_robot_approach`: the cooling robot (0.5 m/s) drives to a hot worker, stops, the worker
   walks up to it; the robot stays stopped while the worker is close and resumes after they leave.
8. `radio_dropout`: ranges lost for 1.5 s with a worker near (fail-safe STOP), then the GO link is
   lost for 1 s (the actuator stops by itself).
9. `pendulum_load`: tractor with a 2.5 m hanging load; brake `spec` (max decel) vs `best` (`a*`;
   equal to `a_eff` for a load at rest). The swing settle hold delays the resume.
10. `jos3_shift`: health from the JOS-3 JSONL (default: the 4 h fixture). `S_p` per minute (a fall
    event anywhere in a minute marks that minute), and `crossing` at the start, the peak strain,
    after cooling (only if `S_p` dropped >= 0.3 m at least 10 min after the peak) and just before
    an armband fall. Only minutes with the band on and a known risk are sampled. The worker steps
    out of the shed at 1.1 x the largest `S_p` of the shift, so each minute's own ring decides.
11. `tech_compare`: `crossing` with `uwb_twr`, `wifi_ftm`, `ble_rssi`, arm tag facing the tractor
    (LOS) and on the far side of the body (NLOS), Monte Carlo.
12. `construction_site` (`proxsim/site_construction.py`): a 120 x 72 m building site, 16 armbands
    (fixers, carpenters, labourers, surveyor, safety officer, storekeeper, cook, guard), a backhoe
    loader that digs (2 cycles of 8 s, arm frozen while STOP) and then drives east, and a crane
    carrying a 4 m wrecking ball east on the south road. 14 anchors are surveyed on the hoarding:
    floodlight masts on the 4 corners (`SITE["border_anchors"]`, they fix the site border) and
    hoarding posts every 24-36 m. 5 more sit at the centres of the work areas (building column,
    excavation, laydown, rebar yard, office yard) with no survey and are located by the crowd as
    people walk past them; `sitemap.SiteMapper` turns the estimates into a map of where people
    walked and machines drove (no GPS, no drawings). Every walked cell has >= 3 anchors within
    `uwb_twr.max_range` (40 m): `site_construction.anchor_coverage()`, printed by `--check`. Planned
    encounters: E1 crane STOP for a labourer on the zebra (the ball swings forward), E2 backhoe STOP
    while digging (a labourer walks behind it), E3 backhoe SLOW for a fixer who walks to the
    building's south bay. `python -m proxsim.site_construction --check` prints the events,
    encounters, landmarks (with provenance) and the map series, and fails when a located landmark
    is off by more than 1 m or more than 3 x its own 2 sigma; `crowd=False` (`--fallback`) surveys
    all 19 anchors. Seeds 0-9 pass `--check` (E1 / E2 / E3 = STOP / STOP / SLOW, no unplanned
    STOP); seeds 0-8 locate 5/5 crowd anchors, seed 9 locates 4/5 (U1 stays a rough fix at the
    end: 2 sigma 0.53 m, error 1.35 m, inside 3 x 2 sigma). `PROXSIM_SLOW=1` runs seeds 0-6 as a
    unit test.

### Crowd-located anchors (MapBuilder, anchored mode)

An `AnchorSpec(known=False)` is a landmark: the estimator never reads its position (the radio still
uses the true mount). Each landmark is a 2-state EKF. "Better-known end teaches": a range between a
landmark and a worker with an EKF (or a receiver of an initialised machine) updates the landmark
while it is not located, or when the teacher's covariance trace is smaller than the landmark's;
otherwise it updates the worker / machine like a surveyed anchor, with the landmark covariance
added to R. A teacher must itself have 2-sigma major axis < `map.lm_teacher_2sigma`. First fix:
>= `map.lm_init_min_obs` teacher observations younger than `map.lm_init_age` whose positions
span >= `map.lm_init_spread` in both principal directions (no mirror fix from walkers on a line),
multilaterated, accepted when the RMS residual is < 3 sigma. Located = 2-sigma major axis below
`map.lm_located_2sigma` (sticky). First fix also needs >= 3 independent links (distinct workers /
machines). A teacher track must be at least `map.lm_teacher_settle` (2 s) old.

Error bounding (cross-correlations are not carried, so the landmark R is made conservative
instead): every link (landmark, worker or machine) keeps the ranges of the last
`map.lm_link_window` (10 s). Those ranges share one persistent error: the teacher's position
error (half its covariance trace) plus the NLOS bias variance when the link was flagged NLOS in
the window. R of an update = the exact shared-bias form `(kB + s²)((k-1)B + s²)/s²` (k ranges in
the window, B shared variance, s single-range sigma), so 100 ranges over one link count about as
much as one (test `test_one_link_counts_once`). The gate and the first-fix residual check use the
single-range error. A link that taught a landmark does not teach back from it within the window.
`MapBuilder.landmark_info()` gives the first range time and how many accepted ranges came from
walking / standing armbands and from machine tags (exported as `t_heard`, `n_walk`, `n_stand`,
`n_machine` in `meta.sitemap.landmarks`). Seed 0: U1 located at 28.8 s, 2 sigma 0.29 m, error
0.04 m (0.62 x its 2 sigma at worst over the run); seeds 0-9: every located landmark stays
within 1 m and within 3 x its 2 sigma (`--check`).
Anchors range at `uwb_twr.anchor_rate_hz` (2 Hz on the site, every farm scenario: same as tags).

Track integrity check (`map.wk_check_hz`, 1 Hz on the site, 0 = off everywhere else): a worker
EKF whose fresh ranges (>= 4 references, not on a line) do not fit its prediction (RMS residual
> `map.wk_check_rms`) is restarted at a multilateration fix when that fix fits well (RMS <
0.75 m) and lies more than `map.wk_check_rms` away. It catches a track pulled off by biased
long machine ranges that then rejects every anchor range (seed 6 before the check: one worker
63 m off; after: worst 3.9 m).

### Site map (`proxsim/sitemap.py`)

1 m cells over the site; samples at 4 Hz. Walk: a worker estimate with 2-sigma < 1.5 m outside the
privacy rects adds a sample to its cell; drive: a machine estimate marks the cells within its
half-width; shared: a walk cell next to a drive cell. Per cell the times its sample count reached
1, 8 and 40. Close-call events sit at the estimated position of the worst worker (none inside the
privacy rect). Precision / recall / RMSE are scoring against simulated truth, kept apart from the
map. The map shows where people and machines were, not walls.

## Honest limits

- Not safety-certified, not validated on hardware. Flat 2D field, point-mass worker with a body
  disc, rectangular machines, simple radio models (no multipath map, no interference).
- Many constants are `[est]` (see the table): body shadow loss, NLOS margins, reaction times of the
  controller, health multipliers, pendulum damping. They need measurement.
- **BLE RSSI is not enough for safety when the body can block the tag.** 19-30 dB body loss
  multiplies the RSSI range by about 9-31, so no additive margin covers it, and a close tag can be
  not heard at all. In `tech_compare` the BLE NLOS rows avoid contact only through the roster rule
  (checked in, never heard -> STOP), at the cost of stopping most of the run. Use UWB (or FTM).
- The roster and detection-range rules assume a working radio and no metal obstacle between tag
  and receiver (a shed is a blind spot); they need the armband check-in at the zone gate.
- **Band removed = no tag on the worker.** The sim still ranges to the worker, but the controller
  stops every machine in the zone while a checked-in band reports `removed` (position unknown),
  until it is worn again. A real site needs that policy (or a second detection system).
- The loaded tractor's swing settle hold (damping `world.pendulum_damping` 0.2/s `[est]`) keeps it
  stopped or slow for about 15 s after a slow-down; measure the real damping before trusting this.
- Range-only SSM is conservative: in dense layouts (`three_tractors_map`) machines stop often and
  most of those stops count as nuisance stops.
- Nuisance stops use an approximate counterfactual (the machine keeps its planned speed on its path
  for a fixed horizon, the load at rest); fail-safe stops with no worker near count as nuisance.
- The first STOP time depends on geometry: a SLOW command earlier on lowers the speed and so `S_p`.
  The crossing scenarios use a shed so the worker appears inside the danger ring but outside the
  healthy ring, which makes the health effect visible.
- The collision flag counts any contact, also a worker who walks into a parked machine (the
  cooling-robot baseline never stops, so the worker reaches it).
- `relative` map mode cannot know rotation or reflection; it is scored after best rigid alignment.
- With the braking time in the swing model, the `best` brake policy equals the hardest allowed
  brake for a load at rest (the old long-brake bound picked a softer `a*` that made the real reach
  longer). The swing model ignores lateral swing in turns.
- Health from the armband is only as good as the armband: stale or missing data is treated as
  `unknown` (larger envelope), not as healthy.
- Construction site: walls, columns and containers do not block or bias UWB here (real concrete
  adds about 0.44 m and can exceed 1 m NLOS). Walks are scripted and nobody avoids machines. The
  crane's protective distance is about 14 m at 1 m/s (3 receivers on an 11.5 m carrier give a
  5.65 m body reach), so the busy west yard keeps it at SLOW most of the run (SLOW 0.7 m/s `[est]`).
  Airtime is not modelled: the run states its `radio_load` (exchanges/s); many-tag sites use TDoA.
- Lost tag at the coverage edge: a worker last ranged within `LOST_EDGE_MARGIN` (1 m) of the
  guaranteed detection range, not closing faster than `LOST_EDGE_RDOT` (1 m/s), and then not heard
  counts as out of coverage (they are heard again at 40 m, well outside 1.5 x S_p). Without it, a
  16-armband site had machines stopped for the rest of the run by one noisy edge range. The
  exemption is bounded: it holds only while the tag is still heard by any receiver on the network
  (anchor or another machine) within `LOST_EDGE_NET_AGE` (1 s), or for `LOST_EDGE_GRACE` (2 s) after
  its last range when the controller has no network view. A tag that dies at the edge (battery,
  radio failure) is then handled by the reachable-bound rule like any lost tag, and a worker who
  walks in on a dead tag gets the fail-safe STOP (`test_dead_tag_at_edge_walking_in_fails_safe`).
  A caller of `SafetyController.decide` without `net_heard` gets the grace rule (`sim.py` passes
  it every tick).

## Constants (generated from `proxsim/params.py`)

Tags: `[std]` standard, `[paper]` paper, `[spec]` datasheet or our own spec, `[est]` our estimate.
A full `python run_scenarios.py` rewrites this table.

<!-- params:start -->
| name | value | unit | tag | source | note |
|---|---|---|---|---|---|
| `G` | 9.807 | m/s^2 | [std] | https://www.bipm.org/en/publications/si-brochure | standard acceleration of gravity (3rd CGPM 1901) |
| `KMH` | 0.2778 | (m/s)/(km/h) | [std] | https://www.bipm.org/en/publications/si-brochure | unit conversion km/h -> m/s |
| `V_H_WALK` | 1.6 | m/s | [std] | https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; https://arxiv.org/html/2412.10180v2 | ISO 13855 walking approach speed K = 1600 mm/s (used for S_h when healthy) |
| `V_H_REACH` | 2 | m/s | [std] | https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; https://arxiv.org/html/2412.10180v2 | ISO 13855 upper-limb approach speed K = 2000 mm/s (conservative option) |
| `A_H_DEFAULT` | 2 | m/s^2 | [est] | unverified | healthy worker accel bound for the reach disc (sudden step / dart) |
| `T_REACT_H_DEFAULT` | 1.25 | s | [paper] | https://doi.org/10.1207/STHF0203_1 | healthy worker reaction to the arm vibration (not used in S_p); = params_health.T_REACT_BASE (Green 2000 ~1.25 s unexpected signal, drivers; transfer to walkers is our estimate) |
| `C_HUMAN_BODY` | 0.5 | m | [est] | unverified | upper-arm tag to farthest body edge (other shoulder / outstretched hand) |
| `Q_ACC_WORKER` | 1 | (m/s^2)^2/Hz | [est] | https://arxiv.org/abs/1903.07933 | white-noise accel density for the CV worker model (research: 0.5-1 m/s^2 random accel) |
| `T_R_SENSE_UWB` | 0.3 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | UWB 10 Hz: measure + filter + send command |
| `T_R_SENSE_FTM` | 0.7 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | Wi-Fi FTM ~2 Hz (one FTM op ~636 ms) |
| `T_R_SENSE_BLE` | 1 | s | [est] | unverified | BLE RSSI needs averaging over several adverts |
| `TRACTOR_V_CRUISE` | 3.333 | m/s | [est] | https://core.ac.uk/download/84309799.pdf | 12 km/h field speed (field studies: ~2-11 km/h working, user says 5-12 km/h) |
| `TRACTOR_V_SLOW` | 1 | m/s | [est] | unverified | creep speed in SLOW |
| `TRACTOR_A_BRAKE` | 2.5 | m/s^2 | [est] | unverified | NO source gives a tractor decel in m/s^2 (https://rsa.ie/road-safety/road-users/agricultural/braking-laws-for-agricultural-tractors gives efficiency only). MEASURE IT |
| `TRACTOR_MU` | 0.5 | - | [est] | unverified | tyre-soil friction cap for braking (a <= mu g) |
| `TRACTOR_ACTUATOR_DELAY` | 0.2 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | valve / brake lag; with UWB gives T_r = 0.5 s as in research/29 |
| `TRACTOR_LENGTH` | 3.5 | m | [est] | unverified | small tractor footprint length |
| `TRACTOR_WIDTH` | 2 | m | [est] | unverified | small tractor footprint width |
| `TRACTOR_MASS` | 3000 | kg | [est] | unverified | for energy / momentum reporting |
| `TRACTOR_C_MARGIN` | 1 | m | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | implements / mirrors margin added to C |
| `ROBOT_V_CRUISE` | 0.5 | m/s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | own design speed |
| `ROBOT_V_SLOW` | 0.2 | m/s | [est] | unverified | creep speed in SLOW |
| `ROBOT_A_BRAKE` | 1 | m/s^2 | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | own design decel |
| `ROBOT_MU` | 0.6 | - | [est] | unverified | rubber wheel on concrete / packed soil |
| `ROBOT_ACTUATOR_DELAY` | 0.05 | s | [est] | unverified | relay drop-out + motor driver |
| `ROBOT_LENGTH` | 0.6 | m | [est] | unverified | footprint length |
| `ROBOT_WIDTH` | 0.5 | m | [est] | unverified | footprint width |
| `ROBOT_MASS` | 30 | kg | [est] | unverified | for energy / momentum reporting |
| `ROBOT_C_MARGIN` | 0.3 | m | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | fan / hose margin added to C |
| `BACKHOE_V_CRUISE` | 2 | m/s | [est] | https://www.hse.gov.uk/workPLACETRANSPORT/factsheets/speed.htm (site limits '10, 15 or 20 mph depending on vehicles') | backhoe loader on site roads; JCB 3CX 1st gear 4.9-6.2 km/h, top 37-40 km/h (https://cdn.shopify.com/s/files/1/0760/9257/1931/files/JCB_3CX_Spec_Sheet.pdf) |
| `BACKHOE_V_SLOW` | 0.8 | m/s | [est] | unverified | creep speed in SLOW |
| `BACKHOE_A_BRAKE` | 2.5 | m/s^2 | [est] | unverified | tractor value reused (no backhoe decel found). MEASURE IT |
| `BACKHOE_MU` | 0.5 | - | [est] | unverified | tyre-soil friction cap for braking (a <= mu g) |
| `BACKHOE_ACTUATOR_DELAY` | 0.2 | s | [est] | unverified | valve / brake lag (tractor value) |
| `BACKHOE_LENGTH` | 5.62 | m | [spec] | https://cdn.shopify.com/s/files/1/0760/9257/1931/files/JCB_3CX_Spec_Sheet.pdf | JCB 3CX travel length (footprint length) |
| `BACKHOE_WIDTH` | 2.35 | m | [spec] | https://cdn.shopify.com/s/files/1/0760/9257/1931/files/JCB_3CX_Spec_Sheet.pdf | JCB 3CX rear frame width (footprint width) |
| `BACKHOE_MASS` | 8000 | kg | [spec] | https://cdn.shopify.com/s/files/1/0760/9257/1931/files/JCB_3CX_Spec_Sheet.pdf | JCB 3CX 7,370-8,425 kg operating weight |
| `BACKHOE_C_MARGIN` | 1 | m | [est] | unverified | mirrors / loader bucket margin added to C (the rear arm reach is NOT inside the footprint) |
| `BACKHOE_TURN_RADIUS` | 4 | m | [est] | unverified | path corners of the backhoe are rounded with this radius |
| `CRANE_V_CRUISE` | 1 | m/s | [est] | https://www.hse.gov.uk/workPLACETRANSPORT/factsheets/speed.htm (site limits '10, 15 or 20 mph depending on vehicles') | crane creeps on site with a suspended load (own estimate) |
| `CRANE_V_SLOW` | 0.7 | m/s | [est] | unverified | creep speed in SLOW (0.7 of a 1 m/s cruise: the crane is slow already; at 0.5 m/s it cannot cross the busy west yard in 60 s, site_construction --check) |
| `CRANE_A_BRAKE` | 1.5 | m/s^2 | [est] | unverified | soft braking with a suspended load |
| `CRANE_MU` | 0.5 | - | [est] | unverified | tyre-soil friction cap for braking (a <= mu g) |
| `CRANE_ACTUATOR_DELAY` | 0.3 | s | [est] | unverified | brake lag of a heavy carrier |
| `CRANE_LENGTH` | 11.5 | m | [est] | unverified (close to a 25 t rough-terrain crane, Tadano GR-250N 11.53 m via a search summary, sheet not opened: https://cranepedia.com/spec/rough-terrain-crane/tadano-gr-250n-5/) | carrier footprint length |
| `CRANE_WIDTH` | 2.6 | m | [est] | unverified (close to a 25 t rough-terrain crane, Tadano GR-250N 11.53 m via a search summary, sheet not opened: https://cranepedia.com/spec/rough-terrain-crane/tadano-gr-250n-5/) | carrier footprint width |
| `CRANE_MASS` | 2.6e+04 | kg | [est] | unverified (close to a 25 t rough-terrain crane, Tadano GR-250N 11.53 m via a search summary, sheet not opened: https://cranepedia.com/spec/rough-terrain-crane/tadano-gr-250n-5/) | carrier mass for momentum reporting |
| `CRANE_C_MARGIN` | 1 | m | [est] | unverified | outriggers / mirrors margin added to C |
| `CRANE_TURN_RADIUS` | 7 | m | [est] | unverified | path corners of the crane are rounded with this radius |
| `CRANE_PENDULUM_L` | 4 | m | [est] | https://hyperphysics.gsu.edu/hbase/pend.html | wrecking ball hanging length: period 2 pi sqrt(L/g) = 4.0 s |
| `CRANE_PENDULUM_PIVOT_X` | 6.5 | m | [est] | unverified | boom tip ahead of the carrier centre (boom fixed: no slew, luff or hoist) |
| `CRANE_BALL_MASS` | 900 | kg | [est] | https://en.wikipedia.org/wiki/Wrecking_ball | steel ball r 0.30 m (= LOAD_RADIUS), inside the 450-5,400 kg range of wrecking balls; display only |
| `DIG_CYCLE_S` | 8 | s | [est] | unverified | one backhoe dig cycle (lower, curl, raise, dump) |
| `DIG_STABILISER_S` | 1 | s | [est] | unverified | stabilisers go down over the first and up over the last DIG_STABILISER_S of a dig dwell |
| `LOAD_RADIUS` | 0.3 | m | [est] | unverified | half-size of a hanging load (bale, bucket) |
| `Z_SIGMA_K` | 3 | - | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | Z = Z_SIGMA_K * sigma_r + NLOS margin |
| `SIGMA_R_FLOOR` | 0.05 | m | [est] | unverified | floor on the filter sigma used in Z |
| `Z_NLOS_UWB` | 1 | m | [est] | https://arxiv.org/pdf/2104.11042 (body NLOS study; its abstract gives no metre figure: size unverified) ; https://arxiv.org/abs/2610.41799 | = uwb_twr.nlos_bias_max: worst body-block positive bias of the radio model (DW3000 unverified) |
| `Z_NLOS_FTM` | 3 | m | [est] | unverified | = wifi_ftm.nlos_bias_max: worst body-block / multipath over-read of the radio model |
| `Z_NLOS_BLE` | 1 | m | [est] | unverified | RSSI body loss (19-30 dB) multiplies the range by ~9-31: NO additive margin covers it. BLE RSSI is not a safety ranging method when the body can block the tag |
| `SLOW_FACTOR` | 1.5 | - | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | SLOW when r < SLOW_FACTOR * S_p |
| `TTC_STOP` | 1.5 | s | [paper] | FHWA-HRT-08-051, SSAM final report (Gettman et al. 2008): default TTC threshold 1.5 s (report not re-read here: unverified) ; https://arxiv.org/pdf/2010.10262 | FHWA SSAM TTC threshold; STOP also when TTC < T_r + T_s |
| `TTC_SLOW` | 4 | s | [paper] | https://arxiv.org/pdf/2010.10262 | upper end of the 1.5-4 s TTC range in the literature |
| `CLOSING_SPEED_FLOOR` | 0.01 | m/s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | TTC = gap / max(-rdot, floor) |
| `HYST_DIST` | 1 | m | [est] | https://www.nist.gov/publications/implementing-speed-and-separation-monitoring-collaborative-robot-workcells ; https://arxiv.org/pdf/2103.01818 | resume from STOP only when r > S_p + HYST_DIST ... |
| `HYST_TIME` | 2 | s | [est] | https://www.nist.gov/publications/implementing-speed-and-separation-monitoring-collaborative-robot-workcells ; https://arxiv.org/pdf/2103.01818 | ... continuously for HYST_TIME |
| `HYST_TIME_SLOW` | 1 | s | [est] | unverified | SLOW -> GO only after the GO conditions held this long (stops SLOW / GO chatter) |
| `SOURCE_TIMEOUT_UWB` | 0.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | no fresh UWB range for 0.5 s (5 frames at 10 Hz) -> STOP (Nav2 default is 2.0 s) |
| `SOURCE_TIMEOUT_FTM` | 1.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | 3 frames at ~2 Hz |
| `SOURCE_TIMEOUT_BLE` | 1.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | several adverts |
| `GO_TIMEOUT` | 0.4 | s | [est] | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10278095 | actuator stops when no GO heartbeat for 0.4 s (research/29: 0.3-0.5 s) |
| `GO_HEARTBEAT_PERIOD` | 0.1 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | GO sent every 100 ms |
| `DETECT_SHADOW_K` | 2 | - | [est] | unverified | guaranteed detection range of a BLE tag = range where RSSI with the worst body loss and DETECT_SHADOW_K sigma of shadowing still reaches the sensitivity (UWB / FTM: max_range) |
| `WATCH_RADIUS` | 20 | m | [est] | unverified | a worker lost while last seen inside max(WATCH_RADIUS, WATCH_SP_FACTOR * S_p) -> STOP |
| `WATCH_SP_FACTOR` | 2 | - | [est] | unverified | see WATCH_RADIUS |
| `LOST_EDGE_MARGIN` | 1 | m | [est] | unverified | a worker last ranged within this of the guaranteed detection range, not closing faster than LOST_EDGE_RDOT, and then not heard has stepped out of coverage (range noise and NLOS bias at the edge); only when that range is >= SLOW_FACTOR * S_p, so they are heard again before they matter (16-armband construction site) |
| `LOST_EDGE_RDOT` | 1 | m/s | [est] | unverified | range-rate noise of a one-receiver NLOS track at the coverage edge (0.7 m/s seen in site_construction); below walking speed 1.3 m/s, so a worker walking in still fails safe; see LOST_EDGE_MARGIN |
| `REL_SIGMA_MAX_2D` | 1 | m | [est] | unverified | 2D check only when the vehicle-frame position 1-sigma (largest axis) is below this; a poorer fix gives no 2D test (the range-only S_p test covers every direction) |
| `SWEEP_DT` | 0.1 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | time step of the swept footprint (Nav2 uses 0.1 s) |
| `SIM_DT` | 0.05 | s | [spec] | proximity-sim/SPEC.md (own design spec) | main loop tick |
| `VIZ_HZ` | 10 | Hz | [spec] | proximity-sim/SPEC.md (own design spec) | HTML replay frame rate (downsampled from the sim) |
| `NUISANCE_CLEAR` | 2 | m | [spec] | proximity-sim/SPEC.md (own design spec) | a STOP is a nuisance stop when the no-stop counterfactual clearance stays above this |
| `NUISANCE_HORIZON` | 8 | s | [est] | unverified | look-ahead of the no-stop counterfactual (vehicle keeps its pre-stop speed on its path) |
| `V_STOPPED` | 0.05 | m/s | [est] | unverified | vehicle counted as standing still below this |
| `FALL_DETECT_DELAY` | 1 | s | [est] | unverified | armband IMU fall detection latency (fall event after the body hits the ground) |
| `WALK_SPEED` | 1.3 | m/s | [est] | unverified | typical adult walking speed used to script workers (literature ~1.2-1.4 m/s, not re-read) |
| `SPRINT_SPEED` | 3.5 | m/s | [est] | unverified | panic run speed of an impaired worker |
| `MC_DEFAULT` | 10 | - | [est] | unverified | default Monte Carlo seeds per tech in tech_compare |
| `PENDULUM_L` | 2.5 | m | [spec] | proximity-sim/SPEC.md (own design spec) | scenario pendulum_load: hanging load length |
| `PENDULUM_PIVOT_X` | 2.5 | m | [est] | unverified | pivot of the hanging load ahead of the tractor centre (front loader boom tip) |
| `PENDULUM_A_BRAKE` | 6 | m/s^2 | [est] | unverified | brake capability in pendulum_load, so the friction cap mu g (~4.9) binds and a* < a_max shows |
| `TRACTOR_RX_INSET` | 0.1 | m | [est] | unverified | receivers mounted this far inside the footprint corners (front left / right) + rear centre |
| `TRACTOR_TURN_RADIUS` | 4 | m | [est] | unverified | min turning radius of a small tractor: path corners are rounded with this radius |
| `TURN_STEP_DEG` | 10 | deg | [est] | unverified | a rounded corner is drawn as straight steps of at most this heading change |
| `JOS3_COOL_GAP_MIN` | 10 | min | [est] | unverified | jos3_shift: 'after cooling' sample at least this long after the peak sample |
| `JOS3_COOL_DROP_M` | 0.3 | m | [est] | unverified | jos3_shift: 'after cooling' needs S_p this much below the peak, else the row is skipped |
| `JOS3_APPEAR_FACTOR` | 1.1 | - | [est] | unverified | jos3_shift crossings: worker steps out of the shed at this x the largest S_p of the shift, so every sampled minute starts outside its own ring and the ring size decides when it stops |
| `JOS3_FALL_LEAD_S` | 5 | s | [est] | unverified | jos3_shift: the extra crossing at an armband fall starts this long before the fall event |
| `V_H_BASE` | 1.6 | m/s | [std] | ISO 13855 K = 1600 mm/s walking / 2000 mm/s upper limbs (Pilz summary) https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; used as human speed in TUM SSM reachability, https://arxiv.org/html/2412.10180v2 | health: healthy, any activity -> v_h worst-case approach speed |
| `V_H_CONSERVATIVE` | 2 | m/s | [std] | ISO 13855 K = 1600 mm/s walking / 2000 mm/s upper limbs (Pilz summary) https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; used as human speed in TUM SSM reachability, https://arxiv.org/html/2412.10180v2 ; walk-run transition: https://www.wikipedia.org/wiki/Transition_from_walking_to_running , https://arxiv.org/html/2501.00720v1 | health: context only (not used in code) -> ISO 13855 upper-limb speed; also the usual walk-to-run transition ~2.0 m/s |
| `V_H_IMPAIRED_MAX` | 3 | m/s | [est] | unverified: a forensic summary gives running 1.5-4.0 m/s for pedestrians (search result, primary page not read); disoriented / irrational behaviour and hysteria are EHS signs: Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) | health: heat severity s_heat = 1 (very high strain / near heat stroke) -> v_h grows linearly to this: confused dart or panic run (a 3.5 m/s sprint, as in scenario panic_run, is OUTSIDE this envelope: there the TTC rule has to catch it) |
| `A_H_BASE` | 2 | m/s^2 | [est] | unverified (no source found for adult start-up accel) | health: healthy -> a_h worst-case start-up accel (reachable disc growth) |
| `A_H_DART_MAX` | 4 | m/s^2 | [est] | unverified | health: s_heat = 1, or cap for heat + heavy activity -> a_h grows linearly to this (sudden dart); also the cap |
| `A_H_HEAVY_ADD` | 0.5 | m/s^2 | [est] | unverified | health: act_lvl == heavy -> a_h + this (body already moving hard) |
| `T_REACT_BASE` | 1.25 | s | [paper] | Green 2000, How long does it take to stop?, Transportation Human Factors 2(3):195-216, https://doi.org/10.1207/STHF0203_1 (brake reaction ~0.75 s expected, ~1.25 s unexpected but common signal, ~1.5 s surprise; drivers, read via search summary) ; transfer from drivers to walking workers is our estimate | health: healthy -> t_react_h: vibration -> worker starts to move away |
| `T_REACT_TOUCH_SIMPLE` | 0.2 | s | [paper] | RT to touch ~155 ms, https://pmc.ncbi.nlm.nih.gov/articles/PMC6069424 ; vibrotactile ~195 ms, https://pmc.ncbi.nlm.nih.gov/articles/PMC10977079 ; tactile collision warnings beat visual (Scott & Gray 2008, Human Factors 50:264-275, numbers not read) | health: context only (not used in code) -> lab simple RT to touch / vibrotactile, best case |
| `DT_REACT_HEAT_MAX` | 0.5 | s | [est] | direction from Piil et al. 2017, Performance in complex motor tasks deteriorates in hyperthermic humans, Temperature 4(4):420-428, https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368 (core ~39.5 C: complex and combined tasks impaired, simple tasks little changed) ; Hancock & Vasmatzidis 2003, Int J Hyperthermia 19(3):355-372, https://pubmed.ncbi.nlm.nih.gov/12745975/ (heat effect on cognition tracks deep body temperature; depends on task type; abstract only, no numeric threshold read) ; size unverified (simple RT may not slow) | health: s_heat = 1 -> t_react_h + this (linear in s_heat) |
| `DT_REACT_ALERT_MAX` | 1 | s | [est] | direction from Lim & Dinges 2008, Sleep deprivation and vigilant attention, https://www.med.upenn.edu/uep/assets/user-content/documents/LimDinges2008VigilantAttention.pdf ; Basner & Dinges 2011, https://pmc.ncbi.nlm.nih.gov/articles/PMC3079937 (sleep loss: slower responses, lapses = RT >= 500 ms); Dawson & Reid 1997, https://www.nature.com/articles/40775 (17 h awake ~ BAC 0.05 %) ; size unverified | health: alertness = 0 (hypothetical input) -> t_react_h + this (linear in s_alert) |
| `T_REACT_UNRESPONSIVE` | 10 | s | [est] | unverified | health: fallen, alertness <= ALERT_UNRESPONSIVE, or core_upper >= 40.5 C -> t_react_h floor (finite stand-in for 'will not react'), can_self_evade = False |
| `Q_SCALE_HEAT_MAX` | 3 | - | [est] | unverified (less predictable motion: stagger, dart, stop) | health: s_heat = 1 -> q_scale factor grows linearly 1 -> this |
| `Q_SCALE_ALERT_MAX` | 2 | - | [est] | unverified | health: alertness = 0 -> q_scale factor grows linearly 1 -> this |
| `Q_SCALE_HEAVY` | 1.25 | - | [est] | unverified | health: act_lvl == heavy -> q_scale x this |
| `Q_SCALE_FALL` | 2 | - | [est] | unverified (getting up / rolling; tag near the ground) | health: fall event in the last fall_hold_s -> q_scale floor |
| `STAGGER_MARGIN_MAX` | 0.5 | m | [est] | NATA 2015 signs 'loss of balance, staggering' (https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891); heat + workload worsen balance in workers, https://www.ncbi.nlm.nih.gov/pmc/articles/PMC4580810/ ; one field study of harvesters found no effect, https://pmc.ncbi.nlm.nih.gov/articles/PMC5912891 (no source gives a stagger distance in metres) | health: s_heat = 1 -> extra_margin grows linearly 0 -> this |
| `DROWSY_MARGIN_MAX` | 0.3 | m | [est] | unverified | health: alertness = 0 -> extra_margin grows linearly 0 -> this |
| `FALL_REACH` | 1.7 | m | [est] | height of the JOS-3 reference person (armband-system/docs/SIMULATOR.md); fall from standing reaches the ground in ~0.7 s (Hsiao & Robinovitch, as cited in https://www.frontiersin.org/articles/10.3389/fneur.2018.00986/full) = faster than any machine stop, so treated as instant reach | health: fallen, or collapse ramp near heat stroke -> extra_margin floor = body height (whole body may lie on the ground beyond the arm tag) |
| `COLLAPSE_S_ON` | 0.85 | - | [est] | s_heat 0.85 = PSI 9 / core 39.5 C; collapse is an EHS sign: Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) | health: s_heat above this -> collapse reach ramps 0 -> FALL_REACH between this and s_heat = 1 |
| `PSI_ANCHORS` | ((0.0, 2.0, 3.0, 5.0, 7.0, 9.0, 10.0), (0.0, 0.0, 0.1, 0.35, 0.6, 0.85, 1.0)) | psi -> s | [paper] | Moran, Shitzer, Pandolf 1998, Am J Physiol 275:R129-R134, doi:10.1152/ajpregu.1998.275.1.R129 (PSI 0-10; bands 0-2 none/little, 3-4 low, 5-6 moderate, 7-8 high, 9-10 very high, as quoted in armband-system/docs/ALGORITHMS.md s.5; band table itself not read: unverified); Buller 2008 'at risk' cutoff PSI 7.5 (search summary) ; the s values per band are [est] | health: psi (armband, Moran PSI) -> s_psi = interp(psi, x, y) |
| `CORE_ANCHORS` | ((37.5, 38.0, 38.5, 39.0, 39.5, 40.5), (0.0, 0.25, 0.5, 0.7, 0.85, 1.0)) | C -> s | [paper] | ACGIH TLV core limits 38.0 C (unacclimatized) / 38.5 C (acclimatized) as reproduced in NIOSH Pub. 2016-106, https://www.cdc.gov/niosh/docs/2016-106/ (via armband-system/docs/ALGORITHMS.md s.8) ; Schmit et al. 2017, Cognitive functioning and heat strain (review), https://www.springermedizin.de/cognitive-functioning-and-heat-strain-performance-responses-and-/12118552 (core ~38.5 C proposed as a 'threshold', inverted-U; other studies at 38.5 C found no impairment, https://pmc.ncbi.nlm.nih.gov/articles/PMC7797274): evidence mixed ; Piil et al. 2017, Performance in complex motor tasks deteriorates in hyperthermic humans, Temperature 4(4):420-428, https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368 (core ~39.5 C: complex and combined tasks impaired, simple tasks little changed) ; Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) ; the s values are [est] | health: core_upper = core + max(sqrt(core_var), CORE_SIGMA_FLOOR) -> s_core = interp(core_upper, x, y) |
| `CORE_SIGMA_FLOOR` | 0.1 | C | [spec] | same rule as the armband risk engine, armband-system/docs/ALGORITHMS.md s.8 | health: core_var missing or tiny -> min 1-sigma added to core |
| `HR_ANCHORS` | ((130.0, 160.0, 185.0), (0.0, 0.25, 0.5)) | bpm -> s | [est] | context: ACGIH sustained HR limit 180 - age (NIOSH Pub. 2016-106, https://www.cdc.gov/niosh/docs/2016-106/); HR already enters PSI, so s_hr is capped at 0.5 | health: trusted hr only (hr_ok True) -> s_hr = interp(hr, x, y) |
| `RISK_SEVERITY` | (('ok', 0.0), ('caution', 0.15), ('warning', 0.4), ('danger', 0.7)) | - | [est] | levels from the armband data contract armband-system/docs/DATA-CONTRACT.md [spec]; danger = PSI >= 7 or core >= 38.5 C there; numbers are our estimate | health: armband risk -> s_risk |
| `ALERT_OK` | 0.8 | 0..1 | [est] | unverified; alertness is a HYPOTHETICAL input, the armband has no such sensor | health: alertness >= this -> s_alert = 0 |
| `ALERT_LOW` | 0.2 | 0..1 | [est] | unverified | health: alertness <= this -> s_alert = 1 |
| `ALERT_UNRESPONSIVE` | 0.1 | 0..1 | [est] | unverified | health: alertness <= this -> can_self_evade = False |
| `STALE_MAX_S` | 60 | s | [spec] | proxsim SPEC.md / build task (armband telemetry period is 2 s) | health: no health message for longer than this -> health 'unknown' -> conservative floor |
| `S_UNKNOWN` | 0.4 | - | [est] | unverified | health: risk unknown, band removed, state 'worn' (settling), or stale -> s_heat floor (= the 'warning' level; not healthy) |
| `FALL_HOLD_S` | 30 | s | [spec] | proxsim build task (jos3_bridge default) | health: armband 'fall' event -> HealthState.fall stays True this long |
| `REF_V` | 3.33 | m/s | [spec] | proxsim SPEC.md scenario 'crossing' | health: k_total reference vehicle -> tractor speed (12 km/h) |
| `REF_A` | 2.5 | m/s^2 | [est] | unverified (guess for a loaded tractor, research/29-human-machine-proximity/raw-2) | health: k_total reference vehicle -> braking decel |
| `REF_TR` | 0.5 | s | [est] | unverified (latency + brake lag, raw-2) | health: k_total reference vehicle -> machine reaction time T_r |
| `REF_C` | 1 | m | [est] | unverified | health: k_total reference vehicle -> intrusion margin C |
| `REF_Z` | 0.8 | m | [est] | unverified (~3 sigma UWB + NLOS bias) | health: k_total reference vehicle -> position uncertainty Z |
| `EVADE_SPEED` | 1 | m/s | [est] | unverified | health: helper can_evade_in_time() -> speed of a step out of the path |
| `world.g` | 9.807 | m/s^2 | [std] | https://physics.nist.gov/cgi-bin/cuu/Value?gn | standard gravity |
| `world.actuator_delay` | 0.3 | s | [est] | unverified | FALLBACK command -> brake lag, used only when params.py has no class preset; normally the truth uses params.VEHICLE_CLASSES[kind]['actuator_delay'] so truth = what safety assumes |
| `world.a_accel` | 0.8 | m/s^2 | [est] | unverified | vehicle speed-up limit (GO after STOP) |
| `world.end_decel_frac` | 0.5 | - | [est] | unverified | vehicle eases to a stop at the end of its path with this fraction of a_brake |
| `world.pendulum_damping` | 0.2 | 1/s | [est] | unverified | c in theta'' = -(g/L) sin th - (a_x/L) cos th - c th'; ~5% damping ratio at L=2.5 m |
| `world.pendulum_substeps` | 4 | - | [est] | unverified | integration substeps per tick (numerics) |
| `world.facing_min_speed` | 0.1 | m/s | [est] | unverified | below this speed the worker keeps the last facing direction |
| `world.tag_lateral_offset` | 0.2 | m | [est] | unverified | upper-arm tag offset from the body centre, about half the shoulder width |
| `world.fall_shift_frac` | 0.5 | x height | [est] | unverified | SPEC: body centre moves up to ~height/2 when the worker falls |
| `world.fall_shift_min_frac` | 0.5 | - | [est] | unverified | actual shift = height*fall_shift_frac*U(min_frac, 1) |
| `world.fall_duration` | 0.8 | s | [est] | unverified | time from standing to lying |
| `world.fall_tag_down_prob` | 0.5 | - | [est] | unverified | after a fall the tag arm is under the body with this probability -> all links NLOS |
| `world.odom_sigma_v` | 0.05 | m/s | [est] | unverified | wheel speed white noise |
| `world.odom_scale_sigma` | 0.02 | - | [est] | unverified | per-vehicle wheel speed scale error (1 sigma) |
| `world.odom_sigma_heading` | 1 | deg | [est] | unverified | heading white noise |
| `world.odom_heading_drift` | 0.2 | deg/sqrt(s) | [est] | unverified | heading bias random walk |
| `radio.body_shadow_half_angle` | 75 | deg | [est] | https://forum.qorvo.com/t/nlos-application-experiences/2820 | link is NLOS when the receiver lies within this angle of the direction opposite the tag arm (torso between tag and receiver). SPEC says 'far side of the torso' (90 deg); a forum anecdote says the body shields <90 deg of tag view; 75 is our pick |
| `radio.min_range` | 0.1 | m | [est] | unverified | distance floor for path-loss maths |
| `uwb_twr.sigma_los` | 0.1 | m | [spec] | https://www.qorvo.com/products/p/DW3000 | Qorvo: '<10 cm' ranging accuracy; real ESP32 SS-TWR reports are worse, DS-TWR advised |
| `uwb_twr.los_bias` | 0 | m | [est] | unverified | residual LOS bias after antenna-delay calibration |
| `uwb_twr.nlos_bias_min` | 0.3 | m | [paper] | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12073671 | body-blocked bias, positive; patent: accuracy drops to ~half a metre when a body blocks |
| `uwb_twr.nlos_bias_max` | 1 | m | [est] | https://arxiv.org/pdf/2104.11042 | body-block bias upper end, our margin. A ~0.55-0.60 m human-body mean error was quoted from arXiv 2104.11042 but the abstract has no such figure: unverified; DW3000 + upper-arm numbers unverified |
| `uwb_twr.nlos_sigma_extra` | 0.15 | m | [est] | unverified | extra per-sample noise when NLOS |
| `uwb_twr.nlos_detect_prob` | 0.7 | - | [est] | https://arxiv.org/abs/2610.41799 | first-path power test flags a real NLOS link with this probability (classifiers exist; rate unverified) |
| `uwb_twr.nlos_false_alarm` | 0.03 | - | [est] | unverified | LOS link wrongly flagged NLOS |
| `uwb_twr.nlos_inflate_sigma` | 0.6 | m | [est] | unverified | estimator adds this (in quadrature) to sigma for a flagged NLOS range |
| `uwb_twr.nlos_inflate_frac` | 0 | x r | [est] | unverified | range-proportional NLOS inflation |
| `uwb_twr.rate_hz` | 10 | Hz | [paper] | https://arxiv.org/pdf/2008.04248 | ~10 Hz TWR measured in an open stack; Pozyx forklift tag 10 updates/s: https://www.pozyx.io/solutions/industry-4-0/forklift-collision-avoidance |
| `uwb_twr.max_range` | 40 | m | [est] | https://forum.qorvo.com/t/dwm3000-poor-rssi-range-despite-verified-max-tx-power-and-correct-antenna-keep-out/25050 | forum anecdote 30-60 m LOS for DWM3000; Makerfabs board ~20 m (unverified) |
| `uwb_twr.packet_loss` | 0.03 | - | [est] | unverified | per-exchange loss probability |
| `uwb_twr.latency` | 0.02 | s | [est] | https://forum.qorvo.com/t/the-typical-turnaround-time-for-twr-in-dwm3001cdk/24502 | one DS-TWR exchange ~1-1.6 ms (forum) + processing and report link |
| `uwb_twr.latency_jitter` | 0.01 | s | [est] | unverified | uniform extra delivery delay |
| `uwb_twr.rr_rate_hz` | 2 | Hz | [est] | https://arxiv.org/pdf/2203.03893 | receiver-receiver ranging rate for the map (all-to-all ToF as in multi-robot UWB papers) |
| `uwb_twr.anchor_rate_hz` | None | Hz | [est] | unverified | worker tag -> fixed anchor ranging rate; None = same as rate_hz (every existing scenario). construction_site sets 2 Hz (tag -> machine receivers stay at rate_hz for safety); each tag ranges the anchors on every k-th round, k = rate_hz / anchor_rate_hz, phase = tag index mod k |
| `wifi_ftm.sigma_los` | 1.2 | m | [paper] | https://arxiv.org/html/2401.16517v1 | ESP32-S2 outdoor LOS 40 MHz: ~90% of samples < 2 m error -> sigma ~ 2/1.645 |
| `wifi_ftm.los_bias` | 0 | m | [est] | https://www.tkn.tu-berlin.de/bib/roesler2025improving/roesler2025improving.pdf | FTM tends to over-estimate (HopFTM); offset assumed calibrated out (ftm -R -o) |
| `wifi_ftm.nlos_bias_min` | 1 | m | [est] | unverified | body-blocked positive bias, FTM |
| `wifi_ftm.nlos_bias_max` | 3 | m | [est] | https://arxiv.org/html/2401.16517v1 | indoor/multipath errors up to ~5 m (75th pct) in the same paper; body case unverified |
| `wifi_ftm.nlos_sigma_extra` | 0.8 | m | [est] | unverified | extra per-sample noise when NLOS |
| `wifi_ftm.nlos_detect_prob` | 0.3 | - | [est] | unverified | FTM gives little first-path info |
| `wifi_ftm.nlos_false_alarm` | 0.05 | - | [est] | unverified |  |
| `wifi_ftm.nlos_inflate_sigma` | 2 | m | [est] | unverified |  |
| `wifi_ftm.nlos_inflate_frac` | 0 | x r | [est] | unverified |  |
| `wifi_ftm.rate_hz` | 2 | Hz | [est] | https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md | SPEC value; ESP-IDF burst period default 2x100 ms; one FTM operation 636 ms in https://arxiv.org/html/2401.16517v1 |
| `wifi_ftm.max_range` | 30 | m | [est] | https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md | README asks RSSI >= -70 dBm; paper tested 1-20 m |
| `wifi_ftm.packet_loss` | 0.1 | - | [est] | unverified |  |
| `wifi_ftm.latency` | 0.35 | s | [est] | https://arxiv.org/html/2401.16517v1 | about half of the 636 ms operation + report link |
| `wifi_ftm.latency_jitter` | 0.1 | s | [est] | unverified |  |
| `wifi_ftm.rr_rate_hz` | 1 | Hz | [est] | unverified |  |
| `ble_rssi.p0_dbm` | -59 | dBm | [est] | unverified | RSSI at 1 m (typical calibrated beacon power) |
| `ble_rssi.path_loss_n` | 2 | - | [est] | unverified | free-space exponent is 2 (Friis); outdoor body-worn links often 2-3; estimator assumes same n |
| `ble_rssi.shadow_sigma_db` | 4 | dB | [est] | https://arxiv.org/pdf/2006.09099 | channel-dependent RSSI errors of several dB |
| `ble_rssi.shadow_tau` | 1 | s | [est] | unverified | shadowing correlation time (AR(1)) |
| `ble_rssi.body_loss_min` | 19 | dB | [paper] | https://mediatum.ub.tum.de/doc/1771287/1771287.pdf | chest-to-back attenuation 19.2 dB |
| `ble_rssi.body_loss_max` | 30 | dB | [paper] | https://arxiv.org/pdf/2005.10187 | body shadowing up to ~30 dB |
| `ble_rssi.sensitivity_dbm` | -95 | dBm | [est] | unverified | below this the packet is not heard |
| `ble_rssi.nlos_detect_prob` | 0.5 | - | [est] | https://pmc.ncbi.nlm.nih.gov/articles/PMC7085643 | body-blockage detection across 3 advertising channels; rate unverified |
| `ble_rssi.nlos_false_alarm` | 0.1 | - | [est] | unverified |  |
| `ble_rssi.nlos_inflate_sigma` | 0 | m | [est] | unverified |  |
| `ble_rssi.nlos_inflate_frac` | 1 | x r | [est] | unverified | a flagged BLE range gets sigma += 1.0*r (body loss turns 3 m into ~50 m) |
| `ble_rssi.rate_hz` | 5 | Hz | [est] | unverified | 200 ms advertising interval |
| `ble_rssi.max_range` | 60 | m | [est] | unverified |  |
| `ble_rssi.packet_loss` | 0.1 | - | [est] | unverified |  |
| `ble_rssi.latency` | 0.1 | s | [est] | unverified |  |
| `ble_rssi.latency_jitter` | 0.05 | s | [est] | unverified |  |
| `ble_rssi.rr_rate_hz` | 1 | Hz | [est] | unverified |  |
| `track.q_rel` | 2 | m^2/s^3 | [est] | https://arxiv.org/abs/1903.07933 | white-noise relative-acceleration PSD of the range CV model (CV beats CA for people); multiplied by HumanEnvelope.q_scale |
| `track.v0_sigma` | 5 | m/s | [est] | unverified | initial 1-sigma of rdot |
| `track.gate_chi2` | 9 | - | [std] | https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm | 1-dof chi-square, 99.73% (3 sigma) |
| `track.gate_chi2_2d` | 11.83 | - | [std] | https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm | 2-dof chi-square, 99.73% |
| `track.soft_reject_n` | 3 | - | [est] | unverified | after this many consecutive long outliers, retry the update as an undetected NLOS range |
| `track.reset_reject_n` | 10 | - | [est] | unverified | re-initialise after this many rejects |
| `track.manoeuvre_tau` | 1 | s | [est] | unverified | a range that is too SHORT (manoeuvre) inflates P_rr by y^2 and P_rdot by (y/tau)^2: rdot may jump by the innovation y within tau |
| `track.rel_max_age` | 0.5 | s | [est] | unverified | rel_xy older than this is not reported |
| `track.rel_tie_m` | 0.05 | m | [est] | unverified | mirror candidates closer than this in path distance are a tie -> keep continuity |
| `map.q_worker` | 0.5 | m^2/s^3 | [est] | research/29-human-machine-proximity/raw-2-prediction-safety.md (own assumption there) | CV process noise for a worker (~0.5-1 m/s^2 random accel); times q_scale |
| `map.q_vehicle_noodom` | 4 | m^2/s | [est] | unverified | vehicle random walk when odometry is missing |
| `map.q_vehicle_floor` | 0.01 | m^2/s | [est] | unverified | added vehicle process noise |
| `map.init_var_worker` | 1 | m^2 | [est] | unverified | added to the multilateration covariance at init |
| `map.init_var_v_worker` | 1 | m^2/s^2 | [est] | unverified | initial worker velocity variance |
| `map.init_buffer_age` | 1 | s | [est] | unverified | ranges kept for (re)initialisation |
| `map.wk_check_hz` | 0 | Hz | [est] | unverified | worker track integrity check rate; 0 = off (every farm scenario), construction_site 1 Hz |
| `map.wk_check_rms` | 1.5 | m | [est] | unverified | integrity check: RMS range residual above which a worker track is checked, and the minimum jump to the multilateration fix |
| `map.rate_hz` | 2 | Hz | [est] | unverified | relative mode: MDS solve rate |
| `map.max_age` | 0.6 | s | [est] | unverified | relative mode: ranges older than this are dropped |
| `map.smacof_iters` | 60 | - | [est] | https://pmc.ncbi.nlm.nih.gov/articles/PMC7926533 | weighted SMACOF iterations after classical MDS |
| `map.lm_iters` | 20 | - | [est] | unverified | Levenberg-Marquardt polish steps after SMACOF |
| `map.rigid_sigma` | 0.01 | m | [est] | unverified | weight of known intra-vehicle receiver spacings |
| `map.lm_teacher_2sigma` | 1 | m | [est] | unverified | a worker / machine receiver teaches a landmark only when its own 2-sigma major axis is below this |
| `map.lm_init_age` | 8 | s | [est] | unverified | teacher observations kept for a landmark's first fix |
| `map.lm_init_min_obs` | 4 | - | [est] | unverified | observations needed for a landmark's first fix |
| `map.lm_init_spread` | 2 | m | [est] | unverified | teacher positions must span this in BOTH principal directions (blocks the straight-line mirror fix reported by DLR 2018) |
| `map.lm_located_2sigma` | 0.5 | m | [est] | unverified | landmark state 'located' (used as a reference from then on) when its 2-sigma major axis first drops below this; 'rough' above |
| `map.lm_q` | 0.0001 | m^2/s | [est] | unverified | landmark process noise (mount assumed static) |
| `sitemap.cell` | 1 | m | [est] | unverified | grid cell size of the site map |
| `sitemap.sample_hz` | 4 | Hz | [est] | unverified | how often the map samples the estimates |
| `sitemap.gate_2sigma` | 1.5 | m | [est] | unverified | an estimate marks cells only when its 2-sigma major axis is below this |
| `sitemap.levels` | (1, 8, 40) | samples | [est] | unverified | a cell's times t1 / t8 / t40 = when its sample count first reached these |
<!-- params:end -->
