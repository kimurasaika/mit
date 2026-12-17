# SafeFlow handover (MIT BBL x Media Lab AI & Robotics Hackathon)

Written 2026-12-17 ~03:45 (Bangkok), end of the 12-16 work night. For the owner and any new Claude session:
read this first, then the folder's own README.
Repo root: `C:/Users/User/Desktop/My Project/05-Hackathons/2026-12-MIT-BBL-AI-Robotics/` (git, branch `main`,
private remote `RathaTart/safeflow-mit-hackathon-2026`). Last commits: `e02839b` construction live drive +
help walk, `ed5f218` model eval (both pushed). Uncommitted at 03:45: the `?present=story` work of the proximity
session (`src/story/`, `data/story/`, `tools/*story*`, `proxsim/story*.py`, `walkgrid.py`): theirs, in progress.
Facts marked "(unverified)" were not confirmed from a file, log or tool output while writing this.

Event clock: 17 Dec = Day 3 (10:00-17:00: refine prototype, slides, pitch rehearsal).
18 Dec 14:00-17:30 = final presentation + judging (15 min talk + 3-5 min Q&A; the handbook contradicts itself,
so rehearse 10-12 min). Source: `HANDBOOK-SUMMARY-TH.md` section 5. Team 7.

## 1. Pitch (what SafeFlow is now)

SafeFlow is a worker-safety armband for construction sites. It watches three risks: heat strain, falls, and
getting too close to moving machines. The band sends summaries (no raw streams, no location, no productivity
score) over Wi-Fi to a hub PC. The hub shows a dashboard and can buzz the band. A 3D construction-site
simulation (proxsim + proximity-3d) shows machines that slow and stop when a worker is near, a UWB site map
that grows as the crew walks (no GPS), and co-workers who come to help after a fall.

| Part | Real or simulated |
|---|---|
| Band board (XIAO ESP32-S3, accel, air temp/humidity, light, buzzer, button, OLED) | REAL, on the desk (arm-fab0) |
| Fall detection (teammate tree + FallFlow countdown/help), activity level, heat index | REAL firmware on the board |
| Wi-Fi/MQTT to hub, dashboard, hub -> band `vibrate` commands | REAL (tested on PC hotspot and on the venue Wi-Fi 12-16 night, band on a power bank, no USB) |
| Heart rate (PPG), skin temp | Skin temp REAL (NTC on D8). MAX30102 + vibration motor arrived 12-17, firmware env `armband_kit` ready; not yet tested on the board |
| Core temperature, WBGT | ESTIMATED by a model, never measured. Label "ESTIMATED" |
| UWB ranging, worker positions, machines, crew of 16, site map, help walk | SIMULATED (proxsim). No UWB hardware |
| Band drives one 3D worker's speed (LIVE DATA) | REAL band `act` -> simulated position |

Always say: "Simulation only. Not safety-certified." SafeFlow is not a medical device.

## 2. Folder map

| Folder | What it holds | Start here | Test |
|---|---|---|---|
| `armband-system/` | Firmware (PlatformIO; `lib/core` logic, `lib/sim`, `src/drivers`), PC hub `hub/hub.py` + dashboard `hub/web/`, hub tools, docs | `README.md` (status table is stale, see section 6), `docs/WIFI-RUN.md`, `docs/DATA-CONTRACT.md` | `pio test -e native` (in a scratch copy); in `hub\`: `python tools\selftest.py`; `python tools\test_wifi_tools.py`; `python tools\test_wifi_e2e.py` |
| `armband-data-api/` | Spec for the hardware team: JSON Schemas, `docs/MESSAGES.md`, real examples, `tools/validate.py`, `docs/CONTRACT-GAPS.md`, pinned `reference/` copy of firmware + hub | `README.md`, `API-EXAMPLE.md` | `python tools/test_validate.py`; `python tools/snapshot_reference.py --check` (passed 12-17 ~02:00: "reference/ matches armband-system") |
| `proximity-sim/` | proxsim: UWB/FTM/BLE ranging, Kalman tracking, STOP/SLOW/GO with health-aware radius, `hub_bridge.py` (live hub in, vibrate out), `construction_site` scenario, site map | `README.md`, `HUB-BRIDGE.md` | `python -m unittest discover -s tests`; `python run_scenarios.py` |
| `proximity-3d/` | three.js 3D app of proxsim; Sandbox server `tools/server.py`; construction site = default view; LIVE DATA / SIMULATION mode bar; presentation mode | `README.md` "Run it", `SANDBOX.md`, `start-demo.cmd` | `python -B tools/test_server.py`; `node tools/test_sandbox.mjs`; `node tools/build.mjs` then `node tools/test_mode_e2e.mjs`; `node tools/test_construction.mjs`; `python -B -m unittest tools.test_assist` |
| `docs/` | Handbook PDF, venue images, `presentation/STORYBOARD-TH.md` + `storyboard-review/` (24-shot 3:28 storyboard draft). Also 2 PDFs with personal data (see risks) | `presentation/STORYBOARD-TH.md` | - |
| `research/` | Research 01-30 (see table below) | top `README.md` Files table | - |
| `application/`, `challenge-video/` | Application backup + intro video (video gitignored); old 75 s explainer | - | - |
| Top files | `README.md` (event + file index), `HANDBOOK-SUMMARY-TH.md`, `STRATEGY-TH.md` (11 Dec idea strategy: SiangJak / PhasaLine / ScamGym; superseded by SafeFlow), `TRAVEL-GUIDE-14-18Dec.pdf` | | |

Research folders (one line each):

| Folder | First line / topic |
|---|---|
| `22-nursing-scope/` | Nursing problem scope synthesis for Track 03 (old nurse pivot, 15 Dec); PDF + sources |
| `25-worker-wearable-ai/` | Rider/driver wearable AI: persona + journey PDF, buyers list (`buyers-who-pays-th.md`), Kenzen challenge |
| `26-fatigue-helmet-sensing/` | Helmet/neck fatigue sensing raw notes (acoustic, body vibration, helmet prior art, construction kit) |
| `27-safedor-review/` | Review of teammate's SafeDor competitor file: buyer economics + full improvements (heat layer is ambient-only) |
| `29-human-machine-proximity/` | Raw notes for research/29: ranging prior art, prediction + safety |
| Files `01-21` | Judges, 2025 edition, organizer goals, ideas shortlist + scores, gap ideas, edge-tech hunt, problem/impact audit, kitchen/factory ideas, Media Lab impact, kit vs ideas |
| Files `24`, `28`, `29`, `30` | Nurse wearables vs IC policy; output actions; armband as proximity tag; construction vs manufacturing money (16 Dec) |

## 3. Hardware today

| Item | State |
|---|---|
| Board | Seeed XIAO ESP32-S3 Sense on the Seeed XIAO expansion board. Device id `arm-fab0`, USB = COM8 |
| Expansion board UI | OLED 0x3C, buzzer A3/GPIO4, user button D1/GPIO2 (active low). On by default in env `armband_s3` (`SAFEDOR_EXPANSION_UI`) |
| Fitted sensors | Grove LIS3DHTR accel (0x19), Grove DHT20 air temp/humidity (0x38), Grove Light Sensor v1.2 on A0/D0 (GPIO1) |
| Antenna | U.FL antenna MUST be on. Venue AP read -92 dBm without it (join failed: `wifi retry (status 1)`), -55 to -61 dBm with it |
| Skin temp | NTC 100 kOhm on D8 = GPIO7 (`-DPIN_THERM_ADC=7`), 100 kOhm to GND |
| Arrived 12-17 | MAX30102 (PPG heart rate, I2C 0x57, jumper wires to D4/D5/3V3/GND) and a vibration motor (exact type unknown: 3-pin module, bare coin motor or Grove; all are pin HIGH = vibrate). Code was already there; envs `armband_kit` / `bringup_kit` (12-17) have every kit pin built in. Wiring per motor type: `armband-system/docs/WIRING.md` "Kit band with every part". NOT yet tried on the board with these two parts |
| Still shipping | MAX30205 (skin temp; the NTC on D8 replaces it), LiPo 500 mAh |
| Motor | UART Grove port D7 = GPIO44. Bare coin motor: through a transistor + diode. Never D6/GPIO43 (boot log twitches it). Check which wire is D7 with a meter |
| Power | Runs wireless from a USB power bank (seen 12-16 21:20: reboots on the swap, rejoins Wi-Fi + MQTT by itself) |
| Unknown | An I2C device at 0x6B is not identified |

Standard flash (kit band with every part: light A0/D0, NTC D8, motor D7, MAX30102 on I2C; pins in
`platformio.ini` `[kit_pins]`, no flags line). Never build inside the shared `armband-system/firmware/.pio`:
copy `firmware/` to a scratch folder first, build and flash from there, delete the copy after.

```powershell
Remove-Item Env:PLATFORMIO_BUILD_FLAGS -ErrorAction SilentlyContinue
& "C:/Users/User/.platformio/penv/Scripts/pio.exe" run -e bringup_kit -t upload --upload-port COM8   # wiring check first (scratch copy)
& "C:/Users/User/.platformio/penv/Scripts/pio.exe" run -e armband_kit -t upload --upload-port COM8   # then the band
```

Close the hub `--serial` and any serial monitor first (they hold COM8).

Wi-Fi setup (USB, once per network, no reflash). Run from `armband-system\`:

```powershell
$py = "$env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe"
& $py hub\tools\band_netcfg.py --port COM8 show                       # must print "band: wifi0=..."
& $py hub\tools\band_netcfg.py --port COM8 add-wifi --ssid "AI & Robotic 2026" --pass-env WIFI_PASS
& $py hub\tools\band_netcfg.py --port COM8 set-mqtt auto              # find the PC by its UDP beacon
& $py hub\tools\band_netcfg.py --port COM8 restart
```

- `WIFI_PASS` = name of an environment variable the owner sets in their own terminal. Never type a Wi-Fi
  password into chat, a file or a command line. The tool never prints it.
- Venue network name: "AI & Robotic 2026" (2.4 GHz, WPA3; the band joined it 12-16). Its password is not written anywhere here.
- Up to 3 saved networks, newest first. Compiled fallback creds live outside the project (path in memory file
  `project-safedor-armband-firmware.md`); never commit them.

## 4. Start the demo tomorrow

1. Antenna on. Band on the power bank. Laptop on the same network as the band (venue Wi-Fi or a 2.4 GHz phone hotspot).
2. In `armband-system\`, check first, then start:
   `powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -Sandbox -CheckOnly`
   `powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -Sandbox`
   It starts the MQTT broker :1883, UDP beacon :47883, hub :8081 (`hub\data\wifi-band.db`) and Sandbox :8765.
   Ctrl+C stops everything.
3. Firewall: a new network is often "Public". If the check says TCP 1883 is blocked for python on Public, the
   owner runs the printed admin command in an admin PowerShell. The script never changes the firewall.
4. Dashboard: http://127.0.0.1:8081/ . The band should appear within ~20 s, not OFFLINE.
5. Sandbox: http://127.0.0.1:8765/dist/proxsim-3d.html?hub=http://127.0.0.1:8081 . Press LIVE DATA (top centre).
   It picks the real band (`sim:false`). `dist/` is gitignored: run `node tools/build.mjs` in `proximity-3d/` after any `src/` change.
6. If a port is busy (for example the owner's `start-demo.cmd` already holds 8765), run-wifi refuses and names the
   program. Stop it, or use `-SandboxPort 8766 -HubPort 8082`.
7. Beacon not heard on venue Wi-Fi (client isolation / broadcast drop): `band_netcfg.py --port COM8 set-mqtt <PC IP>`
   then `restart`; or switch to the phone hotspot.

Construction scene live demo (commit `e02839b`, details in `proximity-3d/SANDBOX.md` "On the construction site"):
- LIVE DATA now works on the construction scene (the first view). The band drives worker **arm-09** (Labourer),
  following its scripted work walk; speed from the band, position simulated. Run 120 s default, 180 s max.
- Band fall (countdown or help) or the card's **Fall (test)**: arm-09 falls; the 2 nearest crew within 40 m walk
  to it around site obstacles and machines (labels "arm-10 coming to help · 7 m · 5 s", then "with you";
  dashed lines; card line "Help: ..."). Clear (button / hub cancel): they walk back to their scripts.
- Tested with FakeHub only (all suites pass, hand e2e realtime ratio 1.000, ~12-14 s from fall to "with you").
  **Not yet tried with the real band**: it was offline from ~21:34 (power bank off). First thing tomorrow:
  band on, run-wifi, LIVE DATA, walk, then Fall (test) and a real fall.
- 8765 at 03:45 runs the new server from a background task of the Wi-Fi session. If it is gone, start it with
  run-wifi.ps1 -Sandbox, or `python tools\server.py` in `proximity-3d\`.

## 5. Done (newest first; Bangkok dates)

| Area | When | What |
|---|---|---|
| Repo | 12-17 01:54 | `ed5f218` `armband-system/docs/MODEL-EVAL-MOCK.md`: teammate models on mock data. Fall partial, task partial, sensor check partial, heat FAIL, rest partial (do not port) |
| Presentation | 12-17 01:39 | `a129939` `docs/presentation/STORYBOARD-TH.md`: "Same site. One difference." 24 shots, 3:28, 6 acts, for `?present=story`; owner review pending (6 questions in section 6) |
| Repo | 12-17 00:33 | `6058f7c` initial snapshot, private repo created and pushed |
| proximity-3d | 12-17 03:40 | `e02839b` construction LIVE DATA drive + help walk (sim crew walk to the fallen band worker). test_server 61, test_assist 14, test_sandbox 1747, test_mode_e2e 711, all pass. FakeHub only |
| proximity-sim + 3d | 12-16 late | `construction_site` scenario (60 s, 120 x 72 m, 16 crew, backhoe, wrecking-ball crane), crowd-located anchors U1-U5, surveyed D1-D14, "Site map from UWB" panel, 9-shot `?present=1` (62 s). proxsim 282 tests OK; test_construction 128/0 |
| Firmware | 12-16 ~21:24 | D1 OK button = `alarm_ack`, in the tree (native 149/149, armband_s3 builds). NOT flashed: the board still runs the 12-16 20:36 build |
| Firmware + hub | 12-16 ~21:09 | Light sensor "hot sun" timer (`sun`, `sun_min`, `sun_lim`, events `sun_break` / `sun_reset`, reason `sun`, advisory only); motor moved to D7/GPIO44. The board's 12-16 20:36 build sends `light`, `sun`, `sun_min`; later changes (`sun_lim` and on) are not flashed yet |
| Wi-Fi | 12-16 night | Runtime Wi-Fi config over USB (NVS, 3 networks), UDP beacon :47883, events held across outages + echo-ack (up to 8, max 10 min, hub dedupes), `hub/run-wifi.ps1 -Sandbox`, `docs/WIFI-RUN.md`. Board seen on venue Wi-Fi/MQTT |
| Hub | 12-16 | `send_cmd` guard + event dedupe; selftest 124/124; Wi-Fi E2E 19/19; dashboard title SafeFlow |
| armband-data-api | 12-16 night | Synced with light/sun/alarm_ack (schema has `sun_break`, `sun_reset`, `alarm_ack`); 101 tests |
| proximity-3d | 12-16 night | LIVE DATA / SIMULATION mode bar (1-click live drive; badges LIVE / REPLAY / SIMULATION). Not yet tried with the real board then |
| proximity-3d | 12-16 eve | "Drive with band (live)": band `act` sets worker speed; tested on hub 8081 with arm-fab0 (SLOW 7.35 s, STOP 26.7 s, 11 vibrate commands HTTP 200) |
| Firmware | 12-16 eve | Teammate fall tree + FallFlow (check 5 s, countdown 10 s, help), buzzer/button/OLED, demo mode + virtual worker, task + sensor-check models. Flashed; hub tests: fever caution 56 s, heatstroke danger 18 s, fall flow + hub cancel OK |
| Naming | 12-16 eve | Product = SafeFlow (display text only). MQTT root stays `safedor/v1`, macros `SAFEDOR_*` |
| armband-data-api | 12-16 13:30 | Spec package for the HW team + `validate.py`; real S3 on COM8 `--serial --strict` PASS |
| Firmware | 12-16 pm | `acc` telemetry; LIS3DH + DHT20 drivers, 66 native tests, flashed on the real S3 |
| proximity-3d | 12-16 11:10 | 3D app, 92 s video (`out/`, gitignored), Sandbox (edit, re-run proxsim, live hub) |
| proximity-sim | 12-16 | proxsim (00:50), `hub_bridge.py` (08:30) |
| Firmware/sim | 12-16 07:45 | JOS-3 body sim (C++), core estimator (3-state heat-balance Kalman), hub env-only policy |
| Research | 12-15 to 12-16 | research/22-30 (nurse pivot, rider wearable, helmet, SafeDor review, outputs, proximity, construction money) |

## 6. Open / next steps

| Area | Next step |
|---|---|
| Demo (today) | Run section 4 end to end on the venue network; rehearse the live part with the band on the power bank |
| Firmware | Flash the current tree (scratch copy, flags in section 3): it adds the D1 OK button. Then check by hand: buzzer sound, OLED "Button: OK", a click in check/countdown cancels, a click on a heat / hub vibrate alarm silences it (same level: heat 5 min, SLOW 30 s, STOP 5 s; higher level sounds at once), HELP clears ONLY with a fresh 3 s hold (owner decision: a bump must not clear HELP) |
| Firmware | FallFlow safety fixes NOT done, NOT approved by owner: faints/slow collapse missed (1/10), fall then walk away still sends HELP, writhing cancelled as "moved" (4/5), single jump = false HELP (5/5). Files `lib/core/fall_flow.*`, `motion.*` |
| Firmware | Real-board fall tests before the demo: staged crash-mat fall (caught 1/5 in mock), pillow drop, jump down a step |
| Firmware | Wire the MAX30102 + motor (WIRING.md "Kit band with every part"), flash `bringup_kit` (scan shows 0x57, `HR` after 10-15 s still, `v` buzzes), then `armband_kit`; send each wearer's `profile` (resting HR 5 min seated, age) |
| Firmware | Calibrate `SUN_MV_ON` / `SUN_MV_OFF` outdoors (defaults 1900 / 1700 mV) |
| proximity-3d | Try the construction live drive with the real band (walk + real fall); tune the band speed cut points on a walking wearer; fix head label "arm-02" vs arm-fab0; follow cam hides feet under toolbar at 1536x639. Known: the card's machine GO/STOP follows each machine's worst worker (can say GO while a helper is near) |
| Presentation | Owner answers storyboard questions; build `?present=story`; render an mp4 backup; slides; rehearse |
| armband-data-api | Owner questions in `docs/CONTRACT-GAPS.md` rows 31-52 unanswered; re-run `snapshot_reference.py --check` after every firmware change |
| Repo | Owner decision: remove the 2 personal-data PDFs from history (rewrite + force push). Do not add collaborators or share the repo before that |
| Docs | Stale: `armband-system/README.md` status (says C3, not on hardware, 62 tests); `proximity-3d/README.md` says LIVE DATA is off on the construction scene; `docs/WIFI-RUN.md` step 2 builds inside `firmware\` (use a scratch copy) and omits the light-kit flags; README / memory still list the old flags `-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1` (current kit: `44`) |

Main session ("Detectable features and heartbeat") open items, from that session 12-17 01:55: the FallFlow
fixes and real-board fall tests above; the PII PDFs (owner decision); CONTRACT-GAPS rows 31-52; light sensor
D7 + calibration. Its serial hub (8081 on COM8) was stopped for the Wi-Fi run and not restarted; the 8080 sim
hub is not running; nothing uncommitted on its side. Its eval harnesses live only in its scratchpad
(`model-eval/`, may be wiped).

Processes left running at 03:45 (background tasks of the Wi-Fi session; they stop if that session or the app
closes): MQTT broker 1883, beacon 47883, hub 8081 (`hub\data\wifi-band.db`) from run-wifi.ps1, and the Sandbox
8765. COM8 is free (the band is on Wi-Fi only).

Known risks:

| Risk | Detail |
|---|---|
| Button bump sensitivity | Debounce is 30 ms. The main session measured a 40 ms bump firing an action 200/200 times (teammate button, bench test). So HELP needs a 3 s hold; a bump can still OK a heat / vibrate alarm (STOP comes back in 5 s). On 12-16 21:21-21:22 three real knocks were each cancelled as `button` within 8-9 s |
| Fall tree false alarms | Hammering, sit-down-hard, jumps; 0.7-1.2 false candidates per work hour (sim). Teammate sketch stops the machine on every candidate: keep our path |
| Estimator limits | Tuned on JOS-3 only. Other body: reads ~0.3 C high, false danger ~1 h per shift. Wrong resting HR: danger up to ~3 h late. No PPG on the board yet. Only real core data settles it |
| Heat flapping | Heat-index warning flaps 5-8 times per shift in shade (mock harness) |
| Untuned speed cut points | Band speed: rest 0 / light 0.8 / moderate 1.3 / heavy 1.9 m/s at 0.025 / 0.07 / 0.20 g. Not tuned on a real walking wearer |
| Task model | Arm work (hammer, shovel) is called "walking"; display only |
| armband-data-api schema | The event schema lists `alarm_ack`, `sun_break`, `sun_reset` (12-17 02:00) and the snapshot matches. Re-check after the D1 flash and any firmware change |
| Network | Venue Wi-Fi may isolate clients or drop broadcasts. Broker is anonymous, no TLS: own network only |
| Personal data | Application form PDF and selection email PDF are tracked in the private repo |

## 7. Rules for every session

- Chat replies: short Thai, never Vietnamese. Files, code, commits stay in English (or their normal language).
- No scratch files in the project. Use the session scratchpad or `<project>/_scratch/` and delete it.
- One heavy job at a time (15 GB RAM). No parallel renders or big builds.
- Never print, log or commit Wi-Fi passwords or the team Gmail password. Use `--pass-env`.
- Label core temp and WBGT as ESTIMATED everywhere. Show "Simulation only. Not safety-certified."
- Commit + push each finished piece to `RathaTart/safeflow-mit-hackathon-2026` (`main`). Commit only your own
  files (other sessions edit `armband-system`). Scan for secrets first. Never commit `dist/`, `.pio/`, `*.db`,
  `secrets.h`, videos.
- Ports are shared: 8080 = sim hub (other session), 8081 = real hub, 8765 = Sandbox. Tests use free ports.
  Never open COM8 while another session holds it.
- Never run `firmware/.pio/build/native/program.exe` in place: run a temp copy.
- History rewrite or force push only after the owner says yes in chat.

## 8. Sessions

| Session (title) | Id | Owns |
|---|---|---|
| Detectable features and heartbeat (main) | local_fd67b4e9 | Firmware + hub: drivers, estimator, fall tree + FallFlow, demo mode, `acc`, model eval |
| Test armband ESP32 sending over Wi-Fi (MQTT) (Wi-Fi band) | local_5661e34e | Wi-Fi runtime config, beacon, echo-ack, `run-wifi.ps1`, D1 OK button, construction live drive + help walk, this handover |
| Armband-to-machine proximity stop research | local_859d98c7 | research/29, proxsim, hub_bridge, proximity-3d, construction site sim, armband-data-api. At 03:45 building `?present=story` (owner approved; files `director.js`, `post.js`, `camera.js`, `timeline.js`, `src/story/*`, `data/story/*`, `proxsim/story*.py`), uncommitted |
| Grove Light Sensor wiring + long-sun break logic | local_12a65de9 | Light sensor pins, sun timer, motor to D7 |
| MCP worker wellness device AI integration | local_e934cb45 | research/27 SafeDor review (buyer economics, full review) |
| Healthcare nursing device reminder system | local_7dbd2aed | Old nursing pivot (research/22, StepKeeper) |
| Nurse wearables vs infection-control policy | local_4403c680 | research/24 (child of the nursing session) |
| MIT hackathon project ideas | local_7f45ffeb | Early idea work, 12-14 |
| อุบัติเหตุ construction vs manufacturing (extra) | local_916719d2 | Likely research/30 (unverified) |

Team Room website (rathatart.com/workshop/mit-hack-team/) lives in the Tart CV repo, not here; owner said site work is done.
