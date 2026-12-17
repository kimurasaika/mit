# SIMULATOR - the virtual worker's body (JOS-3 + our HR layer)

Owner: simulator. Code: `firmware/lib/sim/` (`sim_body.*`, `sim_world.*`,
`sim_scenario.*`, the JOS-3 port in `lib/sim/jos3/`), CLI in
`firmware/src/sim_main.cpp`, tests in `firmware/test/test_sim/`.
The firmware (`lib/core`) never sees any of this: it only reads the virtual
sensors. Status tags as in ALGORITHMS.md: **[paper]**, **[std]**, **[spec]**,
**[est]** (our own estimate).

**The simulator is a test bench, not a validated heat-strain predictor.** It
gives the firmware a body that heats, sweats and recovers in a physically
consistent way. Its numbers are not accuracy claims for the armband.

---

## 1. Use

```
program.exe --role armband --scenario full_shift --speed 0 --duration-min 240 --truth
            [--body jos3|simple] [--sex m|f] [--age 32] [--height 1.70] [--weight 65]
            [--fat 18] [--hr-rest 68] [--person reference|random]
            [--wind 0.5] [--clo 0.6] [--fan-speed 2.5] [--mist] [--robot-shade]
            [--cooling-window HH:MM-HH:MM] [--cooling-rest]
            [--met-scale 1.0] [--met-shift 0] [--site-env robot] [--env-period-s 10]
            [--hr-offset 0] [--profile-hr-rest N]
```

| option | default | meaning |
|---|---|---|
| `--body` | `jos3` | `jos3`: this document. `simple`: the old first-order model (ALGORITHMS.md section 11), kept unchanged with its old `full_shift` schedule. It is the structurally different body of the estimator's out-of-family check (ALGORITHMS.md section 13). |
| `--sex --age --height --weight --fat --hr-rest` | m, 32 y, 1.70 m, 65 kg, 18 %, 68 bpm | body profile (section 3.6). Bad values exit with code 2. |
| `--wind` | 0.5 m/s | air speed at the worker without the robot (section 3.3) |
| `--clo` | 0.6 clo | clothing insulation, all 17 segments (section 3.4) |
| `--fan-speed` | 2.5 m/s | air speed at the worker while the robot cools (section 7) |
| `--mist` | off | the robot also mists the air at the worker (section 7) |
| `--robot-shade` | off | the robot also carries a canopy: partial shade, MRT at most 18 K lower (section 7). Off = fan only, the robot being built (docs/WIRING.md section 5) |
| `--cooling-window` | none | scripted `cooling` on at the first time, off at the second, as if the hub sent the commands (validation without a hub). Edge-triggered: hub commands still work. |
| `--cooling-rest` | off | while cooled the worker also rests (work = rest) |
| `--person random` | reference | jos3: sex 50/50, age 20-60 y, height 1.70 (m) / 1.58 (f) +- 0.06 m SD, BMI 19-30, fat % from Deurenberg (1991), hr_rest from the person draw |
| `--cooling-effect` | 0.2 C | `--body simple` only (ignored with jos3, logged) |
| `--met-scale` | 1.0 | jos3: the true metabolic rate x F (0.5-2.0) while working; the arm motion, and so the band's act_lvl, is unchanged. Tests a wrong act_lvl -> M mapping (section 3.5) |
| `--met-shift` | 0 | jos3: the true ISO 8996 class = the scenario's class + N (-2..2) while working, same arm motion. +1: carrying or shovelling with little arm swing; -1: arm-heavy light work |
| `--site-env` | none | `robot`: a virtual robot (same weather, seed and start, sun, no body) runs the real `RobotApp` beside the band, and its telemetry is sent to the band as hub-style `env` commands (`src`, `amb`, `rh`, `globe`, `wbgt`, `hi`). Use with `--sensors ppg,skin,imu,amb`, an armband without a globe (the hub's `--arm-no-globe` option; the hub's default armband has its own globe): the band then runs on the site WBGT, as such a band does in the field |
| `--sensors` | `ppg,skin,imu,amb,globe` | the band's sensors; add `light` for the Grove light sensor (sun-exposure rule, ALGORITHMS.md section 16; opt-in, so runs without it are unchanged). The simulated light follows the worker's sun / shade (`SimLight`) |
| `--no-calib` | off | start the band with no posture calibration (`pose` null until a `calib` command). Default: the band is pre-calibrated with the simulated arm's stand / sit / lie directions, so `pose` / `tilt` are in the telemetry from the start (ALGORITHMS.md section 17) |
| `--cal-file` | none | keep the band's calibration store in this file across runs (like the board's flash); a valid file wins over the pre-calibration |
| `--env-period-s` | 10 s | period of those `env` commands (hub.py `ENV_PERIOD_MS_DEFAULT`), 2-600 s |
| `--hr-offset` | 0 | both bodies: the body's HR + F x hr_rest at all times (-0.5..0.5); the lower HR clamp moves with it (x (1 + F)); core, skin and sweat are unchanged. A personal HR level the band does not know (fitness, drugs, a sensor offset): the core estimator's robustness check (round 4, ALGORITHMS.md section 13, `core_eval.py --cond hrofs_m20` etc.) |
| `--profile-hr-rest` | the body's | the `hr_rest` the band gets in `profile` (35-110 bpm) instead of the body's own: a wrong profile (`core_eval.py --cond hrrest70`: 70 bpm for every body). Logged as `# hr robustness: ...` |

`--truth` adds to each armband telemetry line:
`"_truth":{"hr","core","skin","water_loss_pct","co_lmin","hr_capped"}`.
`water_loss_pct` and `co_lmin` are `null` and `hr_capped` is `false` with
`--body simple`. The keys `hr`, `core`, `skin` keep their meaning; the hub stores
them as before. The robot role has no body and is unchanged.

Log lines at the start (`# person`, `# body`, `# env`, and `# met` / `# site
env` when those options are set) give the profile, BMR, BSA, SV0, resting
cardiac output, HRmax, the `par` of each work class and the robot's cooling
(fan, canopy, mist). The
last line `# body end ...` gives peak core, peak HR, seconds at the HR cap,
gross water loss, water drunk and the final deficit.

---

## 2. What is simulated

| quantity | model | source |
|---|---|---|
| core, skin, sweat, cardiac output | JOS-3, 17 segments, one step per simulated minute | Takahashi et al. 2021 [paper]; C++ port of pythermalcomfort 4.8.1 |
| true core (`_truth.core`) | JOS-3 pelvis core | JOS-3 output `t_core` of the pelvis |
| true skin (`_truth.skin`) | JOS-3 left upper-arm skin (`LEFT_SHOULDER` segment, = upper arm in JOS-3) | the armband sits on the upper arm |
| MAX30205 reading | true skin - 0.2 C, quantised to 0.00390625 C | section 6 |
| heart rate | cardiac output / stroke volume, our layer | section 5 |
| water balance | JOS-3 water loss minus drinking in breaks | section 5.4 |
| robot cooling | fan (air speed); optional canopy (`--robot-shade`, MRT) and mist (air) | section 7 |
| weather, globe, SHT31, PPG, IMU, respiration, HRV | shared with `--body simple` | ALGORITHMS.md section 11 (weather and sensors); the 40 mm globe now sees the worker's MRT (section 3.2) |

---

## 3. JOS-3 and its inputs

### 3.1 The model [paper]

JOS-3 (Takahashi Y, Nomoto A, Yoda S, Hisayama R, Ogata M, Ozeki Y, Tanabe S.
*Thermoregulation model JOS-3 with new open source code.* Energy and Buildings
2021;231:110575) has 17 body segments with core, muscle, fat, skin and
arteriovenous nodes, sweating, shivering, skin blood flow and the arteriovenous
anastomoses of hands and feet. The C++14 port in `lib/sim/jos3/` follows
pythermalcomfort 4.8.1 (Tartarini F, Schiavon S. SoftwareX 2020;12:100578;
MIT licence, notice kept in the files). `test_sim` guards the copy with
unrounded pythermalcomfort numbers (section 9.1).

The port is compiled with `-msse2 -mfpmath=sse` in `[env:native]`, so the
double arithmetic is the same as numpy's (no 80-bit x87 intermediates).

### 3.2 Air and radiation

- **Ta, RH**: the weather timeline (ALGORITHMS.md section 11), sampled in the
  middle of each simulated minute.
- **Mean radiant temperature**: `jos3::meanRadiantFromGlobe(tg, Ta, 0.5 m/s,
  0.15 m, 0.95)`, the ISO 7726:1998 Annex B formula for a 150 mm black globe
  [std]. `tg` is the 150 mm globe of the weather model: `Ta + excess` in the
  sun, `Ta + 1.0 C` in the shade [est, same value as the sensor model].
  **The weather's globe is defined at a fixed reference air speed of 0.5 m/s**
  (`kGlobeRefWindMs`), so the MRT is a property of the weather and does not
  change with `--wind` or the fan (before 2026-12-15 it was derived at the
  body's air speed, so more wind meant a hotter MRT). Example at noon (Ta 35 C,
  globe 49.6 C): MRT 66.0 C in the sun, 37.4 C in the shade.
- **Every globe sensor is derived from that MRT at its own air speed**: the
  armband's and the robot's 40 mm ball (`GLOBE_DIAMETER_M`) use
  `core::globeTempForMrtC` with the air speed at the ball (`--wind`, or
  `--fan-speed` on a cooled worker's arm). At noon with 0.5 m/s the 40 mm ball
  reads 45.5 C (45.0 C with the old 1 m/s ratio); the firmware, which assumes
  1 m/s, turns it into a 150 mm globe of 50.3 C (true 49.6 C), about +0.14 C
  WBGT. The worker's 150 mm globe in the truth (`tgWorker`, under a canopy)
  uses the 0.5 m/s reference.

### 3.3 Air speed 0.5 m/s [est]

The worker's relative air speed outdoors without a fan. Building sites are
sheltered by walls, scaffolding nets and the building itself, so the body
sees much less than the 10 m weather-station wind. 0.5 m/s is a low but
common value at body height; it includes the movement of working. This is
the input the results are most sensitive to (section 9.6): use `--wind`.

The armband's own WBGT uses `WBGT_WIND_ASSUMED_MS` = 1.0 m/s (firmware
config, not changed here). The body and the firmware assume different winds.
This is intended: the firmware must not know the simulator's numbers. Because
the MRT is fixed by the weather (section 3.2), `--wind` changes only the
convective and evaporative exchange of the body and the globe readings, never
the radiant load.

### 3.4 Clothing 0.6 clo [std]

Workwear of long trousers and a long-sleeve shirt: ASHRAE Standard 55
"typical ensembles" table, *trousers, long-sleeve shirt* = 0.61 clo. It is
applied uniformly to all 17 segments. A per-segment distribution
(pythermalcomfort `local_clo_typical_ensembles`) would be more correct for
bare hands and head; see limits.

### 3.5 Posture and activity [std + est]

Standing at work, sitting in breaks, lying after the `shade_light` fall.
The activity of each scenario minute maps to an ISO 8996 class; JOS-3 takes it
as `par` = metabolic rate / its own basal rate:

| scenario work | ISO 8996 class | mean W/m2 [std] | par, default body (BMR 44.67 W/m2) |
|---|---|---|---|
| rest | resting | 65 | 1.46 |
| light | low | 100 | 2.24 |
| moderate | moderate | 165 | 3.69 |
| heavy, hammering | high | 230 | 5.15 |
| (not used) | very high | 290 | 6.49 |

Class means: ISO 8996:2004, Annex A, Table A.2 (the same five classes as the
1990 edition and the ISO 7243 work classes) [std]. This one citation is used in
the code (`lib/sim/sim_body.cpp`, `lib/core/core_est.h`) and in ALGORITHMS.md
section 4.1. **Check against the standard before quoting**: we only saw the
table in secondary sources (Parsons' review reproducing it). ISO 8996:2021
gives metabolic rates in W, not W/m2.

**The same mapping is in the firmware.** The armband turns act_lvl into these
class means (ALGORITHMS.md section 4.1), and the simulator turns the scenario's
work level into the same class means; the firmware's IMU classifier sees the
simulated arm motion of that level. So on the default simulator the band's
metabolic rate is right by construction. `--met-scale` and `--met-shift`
break this on purpose (the true metabolic rate changes, the arm motion does
not); ALGORITHMS.md section 13 reports the estimator under them. `par` uses the JOS-3 basal rate of the actual body (Harris-Benedict in
JOS-3), so a small person gets a higher `par` for the same W/m2. `par` is never
below 1. Hammering forces at least the high class.

### 3.6 Default body [est]

Male, 32 y, 1.70 m, 65 kg (BMI 22.5), 18 % fat, resting HR 68 bpm. The height
is close to the mean of young adult Thai men (NCD Risk Factor Collaboration,
eLife 2016;5:e13410); the rest are assumptions for a lean manual worker.
`--person random` draws fat % from BMI, age and sex with the Deurenberg
formula `BF% = 1.2 BMI + 0.23 age - 10.8 sex - 5.4` (sex 1 = male; Deurenberg
P, Weststrate JA, Seidell JC. Br J Nutr 1991;65:105-114) [paper].

---

## 4. Time stepping and interpolation

JOS-3 runs once per simulated minute (`dtime` 60 s) with the inputs at that
moment (weather from the middle of the minute, the scenario activity, cooling
state). The 40 ms loop then interpolates linearly inside the minute:

- core, upper-arm skin, mean skin: from the start-of-minute state to the end
  state of the JOS-3 step;
- HR demand, cardiac output, water-loss rate: from the previous minute's value
  to this minute's (an about 1 min ramp at a work/rest change).

At the start the body is preconditioned: 60 min sitting at rest in the shade at
the weather of the start time, then the water balance is reset to zero.

Largest 2 s step in `full_shift` (`_truth`, 08:00-12:00): core 0.010 C, skin
0.020 C, HR 1.5 bpm, cardiac output 0.09 L/min.

Within the minute the work bursts and pauses still move HR: a zero-mean
modulation of +-6 / 10 / 14 bpm for light / moderate / heavy work (rise tau
25 s, fall tau 40 s) [est], plus the existing OU noise (SD 2 bpm, tau 120 s).
`hr = clamp(HR_base + burst + noise, 0.8 HRrest, HRmax)`. Respiration, HRV,
PPG and IMU generation are unchanged.

---

## 5. Heart rate layer (ours, not part of JOS-3)

JOS-3 gives cardiac output (CO) but has no heart: no stroke volume, no HR, no
cardiovascular limit. We add:

```
HR_demand = CO / SV
SV        = SV0 (1 + 0.30 (1 - exp(-(par - par_rest) / 2.0))) / (1 + 0.025 D)
HR_base   = min(HR_demand, HRmax),  HRmax = 208 - 0.7 age
hr_capped = HR_demand > HRmax
```

`D` = water deficit, % of body mass. `par - par_rest` below 0 counts as 0.

### 5.1 SV0 calibration

A separate JOS-3 body of the same profile sits for 120 min at rest (`par` of
the ISO resting class) in a neutral room: 26 C air and radiant, RH 50 %,
0.1 m/s, 0.6 clo [est conditions]. Its CO gives `SV0 = CO_rest / hr_rest`, so
HR equals `--hr-rest` at neutral seated rest by construction (test:
`test_body_rest_hr_equals_hr_rest`). Default body: CO_rest 5.24 L/min,
SV0 77.0 mL. Resting CO of about 5 L/min is the textbook adult value.

### 5.2 SV rises with work and plateaus [paper + est]

Stroke volume rises from rest to light/moderate work and then plateaus
(Åstrand PO et al. J Appl Physiol 1964;19:268-274; Higginbotham MB et al.
Circ Res 1986;58:281-291; review: Vella CA, Robergs RA. Br J Sports Med
2005;39:190-195) [paper]. The size (+30 %) and the `par` scale (2.0) are
[est], chosen so HR in a neutral room (20 C) follows the heart-rate-reserve
line `%HRR = %VO2R` (Swain DP, Leutholtz BC. Med Sci Sports Exerc
1997;29:410-414) for a VO2max of 40 mL/kg/min. **This line is the calibration
target of the two constants, so it is not an independent check** (it was in
the plausibility table of 9.5 before; moved here):

| class (20 C, 60 min) | our HR | %VO2R line |
|---|---|---|
| low | 70 | 78 |
| moderate | 89 | 95 |
| high | 109 | 113 |
| very high | 132 | 129 |

Our HR is a few bpm low at light work, close at high work. In heat the HR
rises further because JOS-3 sends more CO to the skin.

### 5.3 Dehydration lowers SV [paper + est]

Hypohydration raises HR in a graded, linear way (Montain SJ, Coyle EF. J Appl
Physiol 1992;73:1340-1350); about 3-5 bpm per % body mass lost (Casa DJ et
al. J Athl Train 2010;45:147-156) [paper]. `SV / (1 + 0.025 D)` gives +2.5 %
HR per % at the same CO, i.e. about 3-5 bpm per % at HR 120-200 [est fit].
Dehydration does **not** change the JOS-3 thermal state (limit 6).

### 5.4 Water balance and drinking [paper + est]

- Gross loss = JOS-3 water loss (evaporated sweat + respiration), integrated.
- Drinking only in rest breaks (scenario work = rest, not lying): up to 60 %
  of the gross loss so far is replaced, at most 1.2 L/h. Workers drink less
  than they lose ("involuntary dehydration": Greenleaf JE. Med Sci Sports
  Exerc 1992;24:645-656; Sawka MN et al. ACSM position stand, Med Sci Sports
  Exerc 2007;39:377-390) [paper]; 60 % and 1.2 L/h are [est].
- `water_loss_pct` = (gross - drunk) / body mass, %.

### 5.5 HR cap

HRmax = 208 - 0.7 age (Tanaka H, Monahan KD, Seals DR. J Am Coll Cardiol
2001;37:153-156) [paper]. When the demand is above HRmax the HR stays at HRmax
and `_truth.hr_capped` is true: the body would need more CO than the heart can
give. JOS-3 keeps heating as if the CO were delivered (limit 2).

---

## 6. Skin sensor

`_truth.skin` is the JOS-3 upper-arm skin. The MAX30205 in the armband reads
`skin - 0.2 C` [est contact offset: the sensor sits in the case on the skin and
loses a little heat to the case], quantised to 0.00390625 C (datasheet LSB).
The old skin model is used with `--body simple`.

---

## 7. Robot cooling

While the armband is in `cooling` (hub command, or `--cooling-window`):

- **Fan** (always): air speed at the worker `--fan-speed`, default 2.5 m/s
  [est: a portable fan at 1-2 m]. This is the robot being built (a fan on a
  MOSFET, docs/WIRING.md section 5), and the default since 2026-12-15. The
  worker stays where the scenario puts them, in the sun or in the shade.
  The armband's 40 mm ball sees the fan's air speed too (section 3.2).
- **Canopy** (`--robot-shade`, off by default): partial shade. In the sun the
  MRT drops by at most 18 K [est], never below the shade value: at noon 66.0
  -> 48.0 C (full shade would be 37.4 C). A canopy carried by a small robot
  shades the head and part of the trunk; the arms, the legs and the sunlit
  ground around still count. Only with this option do the armband's sun flag,
  the SHT31 sun bias and the armband globe see the canopy's MRT. Until
  2026-12-15 every cooled worker was put in full shade; the hub selftest and
  the first section-9.3 numbers used that.
- **Mist** (`--mist`): the air at the worker cools by 50 % of the wet-bulb
  depression [est], wet bulb by Stull (2011, `core::wetBulbStullC`); the
  vapour pressure rises by 0.66 hPa per K of cooling (psychrometer constant at
  sea level) [std physics]. Applied to the body only, not to the SHT31.
- No hand-tuned core offset: the effect comes only from JOS-3.
- The firmware is told nothing about the size of the effect: the band's
  estimator only knows that `cooling` is on (ALGORITHMS.md section 4.1).

Fans in very hot air (above skin temperature) can add heat; JOS-3 handles this
through convection and evaporation. In the scenarios Ta is 29-36 C.

Decomposition (scratch driver, default body, before 2026-12-15: MRT at the
body's air speed, full shade): 30 min moderate work in the noon sun (Ta 35 C,
RH 50 %, globe 49.6 C) brings core to 37.93 C; then 30 more min. The default
robot is now fan only, and the canopy option lies between fan only and
shade + fan. The "fan only" row below used the old MRT at the fan's air speed
(a hotter sun than now); the round-2 cooling runs are in section 9.3.

| next 30 min | moderate work: core change | heavy work: core change |
|---|---|---|
| no help (sun, 0.5 m/s) | +0.76 C (HR 142) | +1.34 C (HR 186) |
| shade only | +0.25 C | +0.76 C |
| fan only (sun, 2.5 m/s) | +0.29 C | +0.69 C |
| shade + fan (the robot before round 2) | +0.06 C (HR 105) | +0.34 C (HR 143) |
| shade + fan + mist | +0.01 C | +0.30 C |

---

## 8. Scenario schedules (JOS-3 only)

With continuous heavy work in full sun (the old `full_shift`), JOS-3 is
uncompensable: core 38.5 C by 08:40 and 41.8 C at noon, HR demand above 300.
The physiology was not tuned; the **schedule** was changed for `--body jos3`:

| time | work | place |
|---|---|---|
| 08:00-08:30 | moderate | shade |
| 08:30-09:00 | moderate | sun |
| 09:00-09:10 | rest | shade |
| 09:10-10:00 | moderate | sun (band removed 09:40-09:50) |
| 10:00-10:20 | heavy, hammering | sun |
| 10:20-10:40 | moderate | shade |
| 10:40-10:50 | rest | shade |
| 10:50-11:20 | moderate | sun |
| 11:20-11:40 | moderate | shade |
| 11:40-12:00 | moderate | sun |
| 12:00-13:00 | lunch rest | shade |
| 13:00-13:30 | heavy | sun (loose band 13:00-13:10 in `loose_band`) |
| 13:30-14:00 | moderate | shade |
| 14:00-14:30 | moderate | sun |
| 14:30-14:45 | rest | shade |
| 14:45-15:30 | moderate | sun |
| 15:30-16:00 | moderate | shade |
| 16:00-17:00 | moderate | sun |

`--body simple` keeps the old schedule, so its validation in ALGORITHMS.md
section 12 still applies. The other scenarios are unchanged: `shade_light`
(light work in the shade, fall 10:15:00), `rest`, `artifact`, `removed`,
`loose_band`. The robot role is unchanged.

---

## 9. Validation (2026-12-15)

All firmware numbers in 9.2-9.7 are from the **shipped build** (default flags:
heat-balance core estimator, `CORE_EST_MODE` 1, workload rule on), re-run
after review round 2 (2026-12-15 evening: weather MRT at 0.5 m/s, fan-only
robot, refitted core constants). The firmware numbers of 9.2-9.4 and 9.7
were re-run after review round 3 (2026-12-16: saturated heat-load term,
heat-response gain `g`, divergence rule, `core` null until the first minute
with body data; ALGORITHMS.md 4.1); round-2 values are in brackets where they
changed. The first version of this section quoted ECTemp (`CORE_EST_MODE` 0)
numbers; where a mode-0 number is kept it is labelled.

### 9.1 Port copy

`test_sim` compares the copied port with pythermalcomfort 4.8.1 (numpy 2.5.5),
unrounded: default JOS3 body 60 min at Ta 35 C, MRT 66.8 C, RH 50 %, 0.5 m/s,
0.6 clo, par 4 (pelvis core 39.0513 C, upper-arm skin 38.2070 C, CO
952.38 L/h, water 461.88 g); a 55 kg female 30 min; the simulator default body
(BMR, BSA, par, SV0 point); 30 min sun then 30 min robot cooling through
`Jos3Body`; MRT from the globe in both convection regimes. Tolerance 1e-6 C
and 1e-8 relative; the port matches to about 1e-12.

### 9.2 Scenarios, default body (`--truth`, seed 1)

08:00-12:00 (240 min). The body's numbers did not change in round 2: at the
default wind the weather MRT and the body's air speed are the same as before.

| scenario | core C | HR bpm | upper-arm skin C | water loss % | CO L/min |
|---|---|---|---|---|---|
| full_shift | 37.18-39.27 | 70-180 | 34.84-38.39 | 0-2.00 | 5.5-16.7 |
| shade_light | 37.18-37.53 | 70-93 | 35.03-35.37 | 0-1.11 | 5.4-7.1 |
| rest | 37.18-37.29 | 65-81 | 35.08-35.59 | 0-0.36 | 5.4-5.8 |
| artifact | 37.18-38.73 | 70-155 | 34.83-37.09 | 0-2.52 | 5.5-13.9 |
| removed | 37.18-37.53 | 70-95 | 35.03-35.34 | 0-1.44 | 5.4-7.1 |
| loose_band | = full_shift before 12:00 | | | | |

`hr_capped` never set for the default body. 08:00-17:00: full_shift deficit
3.81 % (gross 4.02 L, drunk 1.54 L); shade_light core max 37.56 C, water 2.4 %;
rest 37.31 C, 0.93 %; artifact core max 38.96 C, HR 177, 6.2 % (no breaks, so
no drinking); removed 3.62 % (no breaks).

full_shift, no help: core passes 38.0 C at 08:53:58, 38.5 C at 10:03:32 and
39.0 C at 10:17:32 (first 2 s line at or above). Breaks and lunch bring it
down: 39.27 C at 12:00, 37.62 C at 12:59; the afternoon stays at 38.8-39.2 C
(14:30 39.24 C, 17:00 39.02 C). Firmware events (seed 1, round 3): caution
08:00:31 (heat index), warning 08:46:30 (core) [08:50:30], danger 09:57:30
(core) [10:01:30]; removed 09:40:13, worn 09:50:06; after lunch warning
12:36:00 [12:30:00], danger 13:11:30 [13:10:30].
(Mode 0 gave warning 09:56:15 by WBGT and danger 10:22:32 by HR.)
shade_light: fall 10:15:03; risk only caution/warning from the heat index.
`loose_band`: no `removed` event at 13:00.

Armband vs truth (08:00-12:00): trusted-HR fraction 0.285 / 0.999 / 1.000 /
0.195 / 0.914 and mean abs HR error 0.62 / 0.54 / 0.61 / 0.73 / 0.53 bpm for
full_shift / shade_light / rest / artifact / removed. Core MAE (shipped
estimator, round 3) 0.17 / 0.04 / 0.13 / 0.16 / 0.03 C [0.19 / 0.04 / 0.13 /
0.22 / 0.03], bias +0.09 / +0.03 / +0.13 / -0.12 / +0.03 C [+0.10 / +0.03 /
+0.13 / -0.22 / +0.03]; `core` is null in the first minute (29 lines, until
the first minute with a work level). (Mode 0, ECTemp: 0.41 / 0.35 / 0.34 /
0.34 / 0.34 C, reading low.) These are one body on the simulator the constants were fitted on: an
in-model agreement, not an accuracy (ALGORITHMS.md section 13).

An armband without a globe (the hub's `--arm-no-globe` option, i.e.
`--arm-sensors ppg,skin,imu,amb`; the hub's default armband has its own globe)
runs on the robot's site WBGT. `--sensors ppg,skin,imu,amb --site-env robot`,
full_shift 08:00-12:00: warning 08:20:30 (WBGT: the robot's WBGT is the sun's
all morning), danger 10:06:30 (core; true 38.5 C at 10:03:32) [10:14:14, PSI];
core MAE 0.18 C, bias +0.01 C [0.26 / -0.26]. Before the site rule of ALGORITHMS.md 4.1 (full heat-load
excess from the site WBGT) it read +0.39 C high. See ALGORITHMS.md section 13
for the site-env runs over all profiles.

### 9.3 Cooling effect (true core)

full_shift, default body, seed 1. Default robot = **fan only** (2.5 m/s at the
worker, the worker stays in the sun or shade of the schedule). The canopy
(`--robot-shade`, MRT at most 18 K lower) and the old full-shade numbers are
given for comparison.

| run | fan only (default) | + canopy `--robot-shade` | not cooled | difference, fan only / canopy | before round 2 (full shade + fan) |
|---|---|---|---|---|---|
| `--cooling-window 11:00-12:00`, at 11:30 | 38.57 C | 38.42 C | 39.11 C | -0.54 / -0.69 C | 38.35 C (-0.76) |
| same, at 11:59 | 38.33 C | 38.16 C | 39.25 C | -0.92 / -1.09 C | 38.08 C (-1.17) |
| same + `--mist`, at 11:30 | 38.53 C | 38.39 C | 39.11 C | -0.58 / -0.72 C | 38.31 C (-0.80) |
| same + `--cooling-rest`, at 11:30 | 37.77 C | - | 39.11 C | -1.34 C | 37.77 C (-1.34) |
| `--cooling-window 10:25-12:00`, at 10:55 | 38.39 C | 38.37 C | 38.80 C | -0.41 / -0.43 C | 38.36 C (-0.44) |

A fan alone still lowers the true core by about 0.5 C in 30 min and 0.9 C in
60 min of moderate work in the noon sun (JOS-3: more convection and
evaporation at 2.5 m/s; air 35 C, below the 38 C skin). Resting in the shade
while cooled (`--cooling-rest`) is the same as before, because the rest place
was already shade.

**Firmware while cooled** (shipped build, round 3: no benefit assumed, process
variance x16 so HR leads, ALGORITHMS.md 4.1). Cooling 11:00-12:00: estimated
core 38.43 / 38.39 C at 11:30 / 11:59 (true 38.57 / 38.33 C) [38.47 / 38.42];
risk danger -> warning at 11:30 [11:32]. Cooling 10:25-12:00: estimate 38.24 /
38.15 / 38.34 C at 10:55 / 11:30 / 11:59 (true 38.39 / 38.23 / 38.20 C), risk
danger -> warning at 10:53 and warning until lunch (the true core stays above
38.0 C); with `--cooling-rest` warning 10:43 [10:44], caution 11:11. Core MAE
08:00-13:00 with cooling 0.15-0.16 C [0.13-0.15]. With a 4-fold variance the estimate read 0.3-0.45 C high
under the fan and the risk stayed at danger.

The hub selftest numbers of the first version (dispatch 09:45:34, true core
38.23 vs 38.92 C 30 min after dispatch, estimated 37.74 C) were made with the
full-shade robot and the round-1 estimator; the selftest is hub territory and
was not re-run here.

### 9.4 Population (full_shift, 08:00-17:00)

| profile | peak core | > 38.0 / 38.5 / 39.0 C | HR range | s at HR cap | deficit (gross) | firmware warning / danger | core MAE / bias C |
|---|---|---|---|---|---|---|---|
| default (m 32 y 1.70 m 65 kg 18 % HR 68) | 39.27 | 08:53 / 10:03 / 10:17 | 70-180 | 0 | 3.81 % (4.02 L) | 08:46 / 09:57 | 0.28 / +0.25 |
| small female (f 45 y 1.55 m 50 kg 30 % HR 72) | 39.37 | 08:43 / 09:57 / 10:13 | 75-177 | 2595 | 4.06 % (3.37 L) | 08:44 / 09:57 | 0.29 / +0.23 |
| big male (m 25 y 1.80 m 90 kg 22 % HR 68) | 39.28 | 08:46 / 10:00 / 10:18 | 70-171 | 0 | 3.35 % (4.79 L) | 08:45 / 10:01 | 0.16 / +0.06 |
| older male (m 55 y 1.68 m 70 kg 25 % HR 70) | 39.43 | 08:39 / 09:53 / 10:13 | 72-170 | 1361 | 3.63 % (4.11 L) | 08:44 / 09:53 (hr) | 0.15 / +0.01 |
| fit (m 28 y 1.72 m 68 kg 12 % HR 55) | 39.25 | 08:56 / 10:04 / 10:18 | 57-147 | 0 | 3.75 % (4.13 L) | 08:44 / 09:56 | 0.34 / +0.32 |
| unfit (m 35 y 1.70 m 75 kg 28 % HR 80) | 39.28 | 08:48 / 10:01 / 10:17 | 83-184 | 5011 | 3.53 % (4.26 L) | 08:45 / 09:57 (hr) | 0.14 / +0.05 |

Times are the first 2 s line at or above the level (HH:MM). Range: peak core
39.25-39.43 C, 38.5 C passed 09:53-10:04, HR 57-184, water deficit
3.35-4.06 %. JOS-3 heats all bodies alike (the thermal difference is small);
the HR differs a lot (SV0, HRmax). With the shipped estimator (round 3) every
profile warned at 08:44-08:46 (true 38.0 C at 08:39-08:56) and reached danger
at 09:53-10:01 (true 38.5 C at 09:53-10:04; the big male 1.5 min after his
10:00 crossing, the older and the unfit male by the HR rule); core MAE
0.14-0.34 C over 9 h, bias +0.01 to +0.32 C (it reads high in the hot
afternoon). Round 2: warning 08:49-08:50, danger 09:53-10:01, MAE 0.23-0.31 C,
bias +0.04 to +0.28 C; round 3 is better for four profiles and 0.03-0.05 C worse
for the fit worker (HR 55) and the small female. In mode 0 (ECTemp) the
fit worker never reached danger (core MAE 0.88 C, bias -0.88 C).

### 9.5 Plausibility against the literature

| quantity | simulator | literature |
|---|---|---|
| HR at rest | = `--hr-rest` at neutral rest (by calibration); 65-81 bpm sitting in the shade on a hot day | adult resting HR 60-100 bpm |
| HR, heavy work in heat | up to 180 bpm in full_shift (hammering 10:00-10:20, no help); 186 bpm in the heavy-work driver (section 7) | above the screening limit "sustained HR > 180 - age" of the ACGIH heat-stress TLV documentation, also used by NIOSH (2016) (148 bpm at 32 y): the scenario is meant to be dangerous |
| core rise | +0.76 C per 30 min moderate work in noon sun, +1.34 C heavy; about +0.06 C under full shade + fan (section 7); the fan-only robot lowers the core about 0.5 C in 30 min against no help (9.3) | uncompensable heat stress: core keeps rising, no plateau (Cheung SS, McLellan TM, Tenaglia S. Sports Med 2000;29:329-359); compensable work plateaus near 38 C |
| neutral heavy work | 37.85 C after 90 min at 20 C | a steady 37.5-38.0 C set by the work rate (Nielsen 1938, textbook) |
| sweat rate | 0.25 L/h (light, shade) to 0.5-0.7 L/h (heavy, sun); 9 h gross 3.4-4.8 L | 0.5-2.0 L/h in workers and athletes in heat (Sawka 2007): ours is low, see limit 3 |
| upper-arm skin | 34.8-35.6 C in the shade, up to 38.4 C in the sun | skin above 35 C in hot work narrows the core-skin gradient (Sawka MN, Cheuvront SN, Kenefick RW. Exp Physiol 2012;97:327-332) |
| cardiac output | 5.2 L/min rest, up to 16.7 L/min | rest about 5 L/min; maximum about 20 L/min in untrained men |

### 9.6 Sensitivity (full_shift, `--cooling-window 11:00-12:00`)

True core, 08:00-13:00, seed 1, fan-only robot (round 2). Wind now changes
only the convective and evaporative exchange, not the MRT (section 3.2), so
the wind effect is larger than in the first version (round 1 in brackets:
wind 0.25 / 1.0 / 2.0 gave peaks 39.75 / 38.90 / 38.73 C).

| change | peak core | 38.5 C passed | core 11:30 (cooled) |
|---|---|---|---|
| default (wind 0.5, clo 0.6, fan 2.5) | 39.20 C | 10:03 | 38.57 C |
| `--wind 0.25` | 39.99 C | 09:41 | 39.19 C |
| `--wind 1.0` | 38.72 C | 10:14 | 38.22 C |
| `--wind 2.0` | 38.45 C | never | 38.11 C |
| `--clo 0.4` | 38.81 C | 10:11 | 38.12 C |
| `--clo 0.9` | 40.01 C | 09:38 | 39.71 C |
| `--fan-speed 1.5` / `4` | 39.20 C | 10:03 | 38.71 / 38.46 C |
| `--robot-shade` | 39.20 C | 10:03 | 38.42 C |

### 9.7 `--body simple` regression

The simple model's code is unchanged, but the SSE flag changes its floating
point. **Mode-0 build** (ECTemp, `-DCORE_EST_MODE=0 -DRISK_WORKLOAD_RULE=0`,
the estimator of ALGORITHMS.md section 12), full_shift seed 1, 08:00-12:00:
caution 08:00:31, warning 08:25:11, danger 10:34:30 (section 12: 08:00:32 /
08:29:18 / 10:37:30; an x87 build of the same code gives 10:37:30 again). Core
MAE 0.28 C, trusted-HR fraction 0.157 (section 12: 0.28 C, 0.158). The
warning is 4 min earlier than in the first version because the 40 mm ball now
reads the weather's MRT at its own 0.5 m/s (section 3.2): WBGT about +0.1 C.

**Shipped build** on the simple body (round 3): caution 08:00:31, warning
08:20:30 (WBGT), danger 09:25:30 (core; true 38.0 C at 08:39:22, 38.5 C at
10:13:58, so danger is still 48 min early); removed 09:40:13 drops the risk to
warning at once (WBGT; ALGORITHMS.md section 8), danger again 09:50:36 after
the band is back on. Core MAE 0.31 C, bias +0.30 C (true core 37.00-38.77 C).
**Round 2**: danger 08:38:30, core MAE 1.16 C, bias +1.15 C: the heat-load
term, fitted on JOS-3 (whose body heats far more in the same sun and work),
had no ceiling and won against the sparse HR (review SCI-01-R). The floor of
the heat-response gain (`g` >= 0.8, chosen for danger safety on other bodies)
keeps part of that error; with no floor the same run read +0.01 C (MAE 0.10). The simple body is the out-of-family check of
ALGORITHMS.md section 13.

**Round 4** (review FW-METLO / FW-SCI01, 2026-12-16): `g` < 1 now needs 30
accepted HR minutes in the heat, `Tc` follows a low HR at the floor only
partly, and danger uses a `g` >= 1 twin (ALGORITHMS.md 4.1). Same run:
caution 08:00:31, warning 08:19:30 (core), **danger 08:45:30**, from the twin
(log `core danger on the g>=1 twin: core 38.19, twin 38.52 (g 0.50, SD 0.28,
36 hot HR min)`; true 38.5 C at 10:13:58, so danger is 88 min early, round 3:
48 min); removed 09:40:13 -> warning at once, core null while removed; worn
09:50:06, danger again 09:51:30 after the first trusted-HR minute (log
`core danger released: ...`). The core sent (the main filter, `g` learned to
0.5 after 30 hot HR minutes): MAE 0.21 C, bias +0.19 C (round 3: 0.31 /
+0.30). So the displayed core is closer, but danger fires earlier: the price
of the danger guard on a body that heats less than JOS-3.

### 9.8 Contract

A scratch checker (envelope fields, `seq` continuity, field types, `_truth`
keys and types, unknown fields, no NaN, LF only) passed every run above:
all six scenarios (240 and 540 min), the six population profiles, `--body
simple`, `--person random`, `--mist`, `--cooling-window`, the hub's no-globe sensor
set (`ppg,skin,imu,amb`, `--arm-no-globe`) and the robot role. 0 errors. Round 2 (shipped build):
`--sensors ppg,skin,imu,amb --site-env robot` (`wbgt_src` `site`, 240 min),
`--robot-shade --met-scale 1.25 --met-shift 1 --cooling-window 10:30-11:00`
and `--sensors ppg,skin,amb` (no IMU: `act_lvl` null, `wbgt_src` `none`):
same keys and types, `seq` continuous, no NaN, LF only; 0 errors.

---

## 10. Limits

1. **JOS-3 is validated for thermal comfort and exposure, not for exertional
   heat stroke.** Its controls were fitted to rest and moderate exercise.
   Core temperatures above about 39 C are an extrapolation.
2. **No cardiovascular limit in JOS-3.** It delivers any skin and muscle blood
   flow it asks for. Our HR layer only flags `hr_capped`; the thermal state does
   not feel the cap. Real workers slow down or collapse first.
3. **Evaporated sweat only.** JOS-3 caps skin wettedness at 1, and sweat that
   drips is not counted. Its water loss (0.25-0.7 L/h) is below field sweat
   rates, so `water_loss_pct` is low.
4. **The HR layer is ours** ([est] constants, section 5). It is calibrated to
   one resting point and a population line, not to any person.
5. **Globe to MRT.** A 150 mm globe is not a clothed human: the clothing's
   solar absorptivity and the body's projected area are not modelled. The sun
   MRT can be high for a worker in light clothing.
6. **Dehydration only raises HR.** In reality it also raises core (about
   0.1-0.2 C per %) and reduces sweating; JOS-3 has no hydration input.
7. **Uniform clothing.** 0.6 clo on every segment, including head and hands.
8. **Fixed set points.** JOS-3 set points are fixed at construction: no heat
   acclimatisation, no fitness term, no circadian rhythm.
9. **No self-pacing.** The worker follows the schedule however hot it is.
10. **Wind.** The body uses 0.5 m/s, the firmware's WBGT assumes 1 m/s; the
    results depend strongly on the body's wind (section 9.6). The radiant load
    (MRT) is a property of the weather, fixed at the 0.5 m/s reference
    (section 3.2); a real globe's reading, and its MRT conversion, still depend
    on the true air speed.
11. **Mist** acts on the body's air only, not on the SHT31 reading.
12. **No drinking without breaks** (`artifact`, `removed`): the deficit grows
    to 3.6-6.2 % in 9 h, which is unrealistic for a real shift.
13. **Robot cooling is a fan by default.** The optional canopy
    (`--robot-shade`) lowers the sun MRT by at most 18 K [est], not to the
    full shade value: a small canopy next to a working person shades only part
    of the body and none of the sunlit ground around it. Its size is not
    measured. The full shade (Ta + 1 C globe) is used only where the scenario
    itself is in the shade.
14. **The work-level mapping is shared** with the firmware (section 3.5): the
    band's metabolic rate is right by construction unless `--met-scale` or
    `--met-shift` is set.

---

## 11. Files and tests

- `lib/sim/jos3/jos3.h`, `jos3.cpp`: the port, an unchanged copy (MIT).
- `lib/sim/sim_body.h/.cpp`: `Jos3Body` (profile, ISO classes, SV0
  calibration, minute stepping, interpolation, HR layer, water balance).
- `lib/sim/sim_world.h/.cpp`: inputs from the world, robot cooling, truth,
  sensors.
- `lib/sim/sim_scenario.h/.cpp`: schedules (JOS-3 and legacy `full_shift`).
- `src/sim_main.cpp`: CLI options and log lines.
- `test/test_sim/test_main.cpp` (`pio test -e native`): port guard
  (pythermalcomfort numbers), ISO classes and `par`, rest HR = `--hr-rest`, SV
  rise and plateau, HR cap, dehydration raises HR, drinking limits, minute
  interpolation, robot cooling against Python, world inputs (wind, clo, fan
  only by default, MRT at the 0.5 m/s reference and independent of `--wind`,
  canopy MRT drop <= 18 K, `--met-scale` / `--met-shift`, mist, posture,
  drinking), truth wiring, `--body simple`, `--hr-offset` (round 4: HR moves by
  F x hr_rest, core unchanged).
- `src/sim_main.cpp` `--site-env robot`: a second `SimWorld` (robot options)
  and the real `RobotApp`; its telemetry is turned into hub-style `env`
  commands for the band (`envCmdFromRobot`).
- `lib/sim` is in `lib_ignore` of the ESP32 envs: nothing here is in the
  firmware images.
