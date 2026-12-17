# SafeFlow UI: worker app and site lead dashboard

Two single-file pages from the models side of the team. Open them in Chrome; no build, no server.
Simulation only. Not safety-certified.

| File | Who it is for | What it shows |
|---|---|---|
| `worker-app.html` | The worker, on their phone | Core temperature ring, heat alert, fall alert with countdown, breaks, signed shift record. Only the worker sees their body data. |
| `site-lead.html` | The site lead | Isometric site map, 50 workers, machines, alerts. Safety status only: OK, needs a break, fell down. |

Below is every number and field the pages use, so they can be matched against the hub and the band.

## 1. Worker app (`worker-app.html`)

**Input.** Armband data API v1, one JSON object per line over USB serial (Web Serial, 115200). The "Connect band" button switches it from the replay to the live band.

| Field / event | Used for |
|---|---|
| `telemetry.core` | Core ring and the last-hour chart (minute mean) |
| `telemetry.hr`, `hr_ok` | Heart card (only when `hr_ok`) |
| `telemetry.core_var` | Uncertainty band on the chart |
| `telemetry.wbgt` | Site WBGT card |
| `telemetry.risk` | Colour of the ring and the heat alert |
| `telemetry.state` (`removed` / `resting`), `act_lvl` (`rest`) | "Band off arm"; a quiet minute for the break record |
| `telemetry.task`, `check` | Activity and sensor check rows. Shown as "Not sent" when absent. |
| `event.fall` | Fall alert screen |
| `event.rest_start` / `rest_end` | Break started / ended |
| `event.risk_change` | Ring colour |

**Constants (app side).**

| Name | Value | Meaning |
|---|---|---|
| `LIMIT` | 38.0 °C | Core limit line on the ring and chart |
| Ring scale | 36.6 to 38.8 °C | Ends of the gauge |
| Ring colours | 37.55 green, 37.8 amber, 37.95 orange, 38.1 red | Colour stops, display only. The band's `risk` decides alerts. |
| Heat alert | Forecast to reach 38.0 within 15 min, WBGT over 32, and not on a break | When the "Time to cool down" sheet opens |
| Escalation | No break 10 min after the heat alert | Lead sees "Rest required" |
| `BLOCK` | 15 min | One signed block of the shift record |
| `NEED` | 10 quiet minutes | A break counts after 10 quiet minutes |

**Replay (no band).** The demo replays one lab session (PROSPIE, minute data) through the ECTemp Kalman filter, run in the page. The filter starts at core 37.1, variance 0.01, process noise 0.022², observation noise 18.88², with HR model `-4.5714·c² + 384.4286·c − 7887.1` (Buller 2013).

## 2. Site lead dashboard (`site-lead.html`)

**Input.** MQTT over WebSocket. The "Simulated" chip opens a connect box (`ws://hub-ip:port`), and the page subscribes to `safedor/v1/#`. The MQTT library loads from unpkg, so this needs internet; the simulator does not. Until it connects, a built-in simulator runs: 50 workers, a fall on floor 5 of Tower B at about 12 s, and a fall by the excavator at about 80 s.

**Status mapping.** The only three statuses the lead sees:

| Lead sees | From the band |
|---|---|
| OK (green) | anything else, including `risk: caution` and `state: resting` |
| Needs a break (orange) | `risk: warning` or `danger`, and not `state: resting` |
| Fell down (red) | `event: fall`, held until handled |
| Band off (grey) | `state: removed`, `status.online: false`, or no message for 30 s |

**Constants.**

| Name | Value | Meaning |
|---|---|---|
| `LIMIT` | 32 °C WBGT | "Above the limit" in the header (median `wbgt` of all bands) |
| "Near the limit" | 30.5 to 32 °C | Header text |
| Machine danger radius | EX-03 7 m, CP-02 5.5 m | Ring on the map. A machine shows "Stopped" when a band reporting a fall is within 1.6 × radius. Positions are simulated. |
| "Near the …" | within 1.5 × radius | Text under a worker in "Needs you" |
| Close call | Worker inside the radius, at most once per worker per 15 min | White dots on the ground |
| Crowded area | over 2.6 workers per 100 m² | Area label "Crowded" |
| Fatigue (REC) | `FATIGUE.md` as written: IE 5400, K_FATIGUE 0.8 / 2.5 / 5.8, K_RECOVERY 6.8 / 5.7, levels 60 / 40 / 20 with 5 % hysteresis | Computed per band from `state` / `act_lvl`. It is not shown to the lead (ethics, see below). The simulator runs it 6× faster. |

**What the lead does not see (on purpose).** Healthy workers have no number on the map. There is no activity, no heart rate, no temperature and no fatigue per person, and no movement history: the history keeps area counts and incidents only. Workers appear under "Needs you" only when they need help. This follows the mentor's review: the dashboard must not become a way to watch people work.

**Simulated in the dashboard.** Worker positions (no location tags yet), the 50-worker crew, the rescue (the two nearest workers walk over, ride the hoist on floor 5, and walk the worker to the shade tent), the site layout, and the morning before the page was opened.

## 3. Fall posture fixes (`fall-posture/`, firmware in `armband-system/firmware/lib/core/`)

These are fixes for safety issues 1-3 in `armband-system/docs/MODEL-EVAL-MOCK.md`, rebased on `3bfd18b` (after the double-click SOS change). **All are off by default**, so the band behaves exactly as before. The test output proves the default is identical to the team flow.

| Flag | Default | Effect |
|---|---|---|
| `FALL_FLOW_POSTURE` | 0 | 1 = "moved" needs an upright posture (writhing on the ground no longer cancels), and an upright worker stepping above 0.10 g SD counts as moved (walking away now cancels) |
| `FALL_FLOW_LYING` | 0 | 1 = `lying_rule.h` as a third fall source for soft faints. **Not recommended**, see below. |
| `FALL_FLOW_UPRIGHT_CANCEL_MS` | 0 | for example 4000 = cancel the check when the worker has been upright for 4 s (jump, sit-down-hard and knock false alarms). Owner decision. |

**Results with `FALL_FLOW_POSTURE=1`** (`results.txt`):
- Synthetic: writhing now sends help, and walk-away now cancels.
- 9 h `full_shift`: false HELP went from 1 to 0, and false candidates from 6 to 4.
- The scheduled fall still sends help.

**Real data (`uci/`).** UCI "Simulated Falls and Daily Living Activities": 17 people, 3,324 trials, chest sensor 340535. The sensor was identified by measuring it: X up when standing, 61° when bending, 91° after a faint.

| | Tree | Lying rule |
|---|---|---|
| Falls caught (1,842 trials) | 90.3 % | 17.2 % |
| False alarms on daily activities (1,482) | 7.0 % | 1.8 % |
| 919 faint | 100 % | 16 of 38 |
| 815 lie down on a bed | 11 % false | **26 of 30 false** |

The UCI faints hit about 4.3 g, so the tree already catches them. An accelerometer alone cannot tell a soft collapse from lying down on purpose, which is why the lying rule stays off.

`POSTURE=1` cancelled no fall where the person stayed down, and correctly cancelled 3 slow-recovery falls. The trials are about 17 s, so walk-away and writhing could not be tested on real data. The tree numbers are on its own training data, not leave-one-subject-out.

**Run the tests.** These are host tests with no PlatformIO. Run them from a scratch copy of `armband-system/firmware`, never inside the shared `.pio`:
```
SRC="fw/lib/core/fall_flow.cpp fw/lib/core/motion.cpp fw/lib/core/heat.cpp fw/lib/sim/*.cpp fw/lib/sim/jos3/*.cpp"
INC="-Ifw/include -Ifw/lib/core -Ifw/lib/sim -Ifw/lib/hal -I. -DSAFEDOR_NATIVE=1"
g++ -O2 -std=gnu++14 -DFALL_FLOW_POSTURE=1 $INC harness.cpp $SRC -o h1 && ./h1 && ./h1 sim
```
`uci/convert.py data 340535 *.rar` turns the UCI .rar files into float32 g files. `uci/eval.cpp` and `uci/flow.cpp` run the detectors, and `uci/summ.py` makes the tables.
The Unity tests in `test/test_fall` are unchanged. The default build behaves identically to the team flow in the harness, but the Unity tests themselves were not run here, because PlatformIO is not available. Please run `pio test -e native` before merging.
