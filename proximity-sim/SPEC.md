# proxsim — build spec (armband tag + machine receivers, no GPS)

**Status 2026-12-16: built.** This file is the original build brief. Where it differs from the code (exact pendulum swing with braking time, `T_r` includes the GO timeout, zone roster rule, turn sweep), `README.md` and the code are current.

**2026-12-16 addition:** live bridge to the SafeDor hub (`proxsim/hub_bridge.py`, `HUB-BRIDGE.md`): hub health in, armband vibrate warnings out, `sim.run` hooks `on_tick` / `realtime` / `stop_event` (default off, results unchanged). Demo only, not safety-certified.

Owner intent (2026-12-15): the SafeDor armband on the upper arm acts as the **tag** (it starts each
ranging exchange, so from the user's view it "sends"). Machines (tractors, AGVs, the cooling robot)
carry **receivers**. No GPS. From ranges only: (1) track each worker relative to each machine,
(2) build a live map, (3) predict worker and machine motion with the no-training tools from
`research/29-human-machine-proximity-th.md`, (4) STOP / SLOW before contact, (5) grow the safety
radius when the worker's health or alertness is poor, because their motion is less predictable,
(6) account for machine momentum, including a swinging (pendulum) load.
It must plug into the JOS-3 armband simulator (`armband-system/firmware`, run read-only).

**Not safety-certified. A demo / design study. Never claim compliance with any standard.**

## Hard rules for every builder

- Python 3.12, only `numpy`, `scipy`, `matplotlib` + stdlib. No `pip install`, no venv.
- Never edit anything under `armband-system/` (another session owns it).
- **Never run `armband-system/firmware/.pio/build/native/program.exe` in place** (added 23:15 at the
  armband session's request): Windows locks a running exe and their `pio run -e native` / `pio test`
  relink fails. Always use `jos3_bridge.run_program()` (it copies the exe to a temp dir, runs the copy,
  deletes it, retries the copy while a relink is in progress), or copy it yourself the same way.
  README examples must pipe from a copy, not from the build folder. The JOS-3 output format will gain
  `_truth` keys (`water_loss_pct`, `co_lmin`, `hr_capped`): parsers must ignore unknown keys.
- `proxsim/types.py` is the shared contract. Do not rename fields; add optional fields at the end.
- Every physical constant lives in one table (`proxsim/params.py`) with a tag:
  `[std]` standard, `[paper]` paper, `[spec]` datasheet, `[est]` our estimate, plus a source URL or
  `unverified`. No magic numbers in other modules.
- Deterministic: every random draw from `numpy.random.Generator` seeded per run.
- Tests: `python -m unittest discover -s tests` from `proximity-sim/`. Must pass, < 60 s total.
- Scratch files / QA screenshots go to the system temp dir, not this folder.
- Generated demo files go to `proximity-sim/out/` (overwrite; keep only the latest).

## Modules

| file | owns | key API |
|---|---|---|
| `params.py` | all constants + tags + sources | `P` dict-like or dataclasses |
| `world.py` | truth: worker kinematics (waypoints, sprint, fall), vehicle kinematics (path following, speed command GO/SLOW/STOP applied with `a_brake` and actuator delay), pendulum load swing | `World(scenario, rng)`, `.step(dt, cmds)`, `.truth()` |
| `radio.py` | range measurements per tech: `uwb_twr` (DS-TWR, sigma ~0.1 m LOS, positive NLOS bias when the torso blocks the arm tag, 10 Hz), `wifi_ftm` (sigma ~1 m, 2 Hz), `ble_rssi` (log-distance path loss + shadowing + 19-30 dB body loss, inverted to range). Max range, packet loss, latency. Also receiver-receiver ranging for the map. | `Radio(tech, rng).measure(truth, t) -> list[RangeMeas]` |
| `tracking.py` | (a) `PairTracker`: per (worker, vehicle) KF on `[r, rdot]` with innovation gate, NLOS variance inflation, `q_scale` from health. (b) vehicle-frame position from >=2 receivers on one vehicle (least squares; with 2 receivers pick the conservative mirror = nearer to the vehicle's path). (c) `MapBuilder`: mode `anchored` (>=3 fixed anchors define the frame; vehicles = EKF with odometry + ranges; workers = EKF CV with ranges to all receivers, inflating for receiver pose uncertainty) and mode `relative` (no anchors: classical MDS on the inter-node range matrix + Procrustes to the previous frame; report that rotation/reflection is free). | `PairTracker.update(meas, env)`, `MapBuilder.update(meas, odom) -> MapEstimate` |
| `predict.py` | worker: CV prediction + reachable disc `r(tau) = |v_est| tau + 0.5 a_h tau^2` capped at `v_h tau` (pick and document); vehicle: swept footprint along its own planned path until stop; stopping distance `S_m = v T_r + v^2/(2a)`; momentum view `E = 0.5 m v^2`, `a = min(a_brake, mu g)`; pendulum: under constant decel `a`, an undamped hanging load swings to `2 atan(a/g)`, forward reach `L sin(2 atan(a/g))` (cap at L); trade-off curve total reach vs `a` and the `a*` that minimises it | `stopping_distance(v, a, T_r)`, `pendulum_reach(L, a)`, `best_brake_decel(v, L, a_max, T_r)`, `swept_until_stop(...)`, `reachable_radius(env, tau)` |
| `safety.py` | per vehicle decision each tick: range-only SSM `S_p = S_m + S_h + C + Z` with `S_h = v_h (T_r + T_s)`, `Z = 3 sigma_r + NLOS_bias`; plus 2D check when `rel_xy` exists (reachable disc vs swept footprint over `[0, T_r + T_s]`); TTC; STOP / SLOW / GO with hysteresis (resume when `r > S_p + 1 m` for 2 s); fail-safe: a worker last seen inside `watch_radius` with no fresh range for `source_timeout` -> STOP; GO heartbeat to the actuator, lost GO > `go_timeout` -> STOP. Swing reach adds to `C`. | `SafetyController(vehicle_spec, P).decide(t, tracks, envelopes) -> Decision` |
| `health.py` | `HealthState -> HumanEnvelope`. Healthy: `v_h` 1.6 m/s (ISO 13855; 2.0 m/s conservative). Worse heat strain / low alertness / recent fall / removed band / stale health data -> larger `v_h` or `a_h` (darting, panic run), slower `t_react_h`, bigger `q_scale`, `extra_margin` (stagger, fall reach ~ body height), `can_self_evade=False` when fallen or unresponsive. Monotonic: a worse state NEVER gives a smaller envelope. Every number tagged with source; research it on the web, mark unverified ones. | `envelope(h: HealthState, P) -> HumanEnvelope`, `HEALTH_TABLE` |
| `jos3_bridge.py` | plug-in to the JOS-3 armband sim: read its JSONL (stdout pipe or file; ignore `#` lines), keep telemetry + `fall` events per `dev`, map sim time -> armband `ts` with an offset (`t0_min`), return `HealthState`. Optional `run_program(exe, args) -> path` that runs `program.exe --role armband ... --truth` into the temp dir. Also `StaticHealth`, `ScriptedHealth` (piecewise). | classes implement `types.HealthSource` |
| `metrics.py` | from truth: min clearance worker-disc to vehicle-footprint (+ swing reach), collision flag (clearance <= 0), time to first STOP, stop count, % time stopped, nuisance stops (STOP while counterfactual no-stop clearance stays > 2 m; approximate is fine, documented) | `Metrics.from_log(log)` |
| `scenarios.py` | the list below as functions returning `(Scenario, HealthSource)` | `SCENARIOS: dict[str, callable]` |
| `sim.py` | main loop at `dt = 0.05 s`: world.step -> radio.measure -> trackers / map -> health.envelope -> predict -> safety.decide -> commands back to world; logs every frame | `run(name, seed, tech, **kw) -> Log` |
| `viz.py` | self-contained HTML replay (one file, inline JS + JSON, no CDN): field, true worker/vehicle, estimated worker (with 2-sigma ellipse), map nodes, predicted reachable disc, swept path, `S_p` ring per vehicle coloured GO/SLOW/STOP, pendulum swing, health badge per worker, time slider + play; plus a matplotlib PNG summary per scenario | `write_html(log, path)`, `write_png(log, path)` |
| `run_scenarios.py` | CLI: `python run_scenarios.py [--only NAME] [--tech uwb_twr] [--mc 30] [--jos3 PATH] [--out out]`; prints a table (collisions, min clearance, first STOP time, nuisance stops) and writes `out/<name>.html`, `out/<name>.png`, `out/summary.md` | |

## Scenarios (field ~100 x 60 m, flat)

1. `crossing` — healthy worker walks across a tractor's path, tractor 12 km/h, UWB.
2. `crossing_heat` — same geometry, worker `danger` (psi 8, core 39.2): bigger radius, earlier stop. Show side by side with 1.
3. `fall_in_path` — worker falls 1-2 m from the tractor's path (fall reach), cannot self-evade -> must STOP.
4. `panic_run` — impaired worker suddenly runs (sprint) toward the moving tractor.
5. `body_block_nlos` — arm tag on the side away from the tractor: NLOS bias; compare with tag facing.
6. `three_tractors_map` — 3 tractors + 4 workers, map without GPS: mode `anchored` (3 poles) and mode `relative` (none). Report map RMSE after best rigid alignment.
7. `cooling_robot_approach` — the SafeDor cooling robot (0.5 m/s) drives to a hot worker, stops at `S_p`, worker walks up to it; robot must stay stopped while the worker is close, resume after they leave.
8. `radio_dropout` — packets lost for 1.5 s while the worker is near: fail-safe STOP.
9. `pendulum_load` — tractor with a 2.5 m hanging load: hard braking shortens `S_m` but swings the load forward; show the trade-off and the chosen decel.
10. `jos3_shift` — health from the JOS-3 JSONL (default fixture `tests/fixtures/jos3_full_shift_1min.jsonl`, 4 h `full_shift`): for each minute compute `S_p` for the standard crossing geometry -> plot radius vs time with the risk band; also run `crossing` at 3 times (start, peak strain, after cooling).
11. `tech_compare` — same `crossing` with `uwb_twr`, `wifi_ftm`, `ble_rssi`, Monte Carlo `--mc`: collision rate and nuisance stops per tech.
12. `construction_site` (added 2026-12-16, `site_construction.py`) — 120 x 72 m building site, 16
    armbands, a backhoe loader (digs 2 cycles at its first stop, then drives east; the arm freezes on
    STOP) and a crane with a 4 m wrecking ball (east on the south road to x 52). 14 surveyed anchors
    on the hoarding (4 corner masts = the site border, 10 hoarding posts) + 5 anchors at the
    work-area centres located by the crowd (`AnchorSpec.known=False`, MapBuilder landmarks); every
    walked cell sees >= 3 anchors within 40 m (`anchor_coverage()`); `sitemap.py`
    builds walk / drive / shared cells and close-call events from the estimates only. Planned
    encounters E1 (crane STOP, zebra), E2 (backhoe STOP while digging), E3 (backhoe SLOW at the
    scaffold walk). `python -m proxsim.site_construction --check` must print `ACCEPTANCE: PASS` at
    seed 0: no contact, no unplanned STOP > 3 s, backhoe travel >= 40 m, crane reaches its path end,
    all 5 work-area anchors located (`tests/test_construction.py`). Added safety rule: a worker lost within `LOST_EDGE_MARGIN` of the
    guaranteed detection range, not closing faster than `LOST_EDGE_RDOT`, is out of coverage (farm
    exports unchanged, checked byte for byte).

## Acceptance

- All tests pass. Required tests: stopping distance and pendulum formulas vs hand values;
  `best_brake_decel` minimises total reach on a grid; PairTracker converges (|r err| < 0.3 m UWB);
  NLOS bias is positive; fail-safe STOP on stale data and on lost GO; health envelope monotonic over a
  grid of states; MDS recovers a known layout to < 0.2 m RMSE (noise-free) after Procrustes;
  jos3_bridge parses the fixture and returns `danger` near peak; scenario `crossing` and
  `crossing_heat` with UWB have 0 collisions over `--mc 20`; `fall_in_path` and `radio_dropout` STOP.
- `python run_scenarios.py` finishes < 3 min and writes the HTML/PNG files + `out/summary.md`.
- `README.md`: how to run, the plug-in API for the JOS-3 session (3 lines of code), the constants
  table (from `params.py`), honest limits, "not safety-certified".
