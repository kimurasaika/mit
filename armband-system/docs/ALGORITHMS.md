# ALGORITHMS - every formula, constant and source

Owner: firmware-core. Code: `firmware/lib/core/`, constants: `firmware/include/config.h`
(every value can be overridden per env with `-DNAME=value`). Simulator: `firmware/lib/sim/`.

Legend for the status of each constant:

- **[paper]**: taken from the cited source.
- **[std]**: a standard or regulation.
- **[spec]**: a project design value from ARCHITECTURE.md / the task brief.
- **[est]**: our own estimate. Tune it on real hardware.

---

## 1. Pipeline at a glance

```
MAX30102 IR 25 Hz ──> PpgHr ──> hr, hr_q, hr_ok ──┐ (trusted HR = hr_ok)
MPU6050 25 Hz ──────> Motion ─> act, act_lvl, rest, fall
                         └──── motion RMS ──> PpgHr (quality + beat gate)
act_lvl (-> metabolic rate) + WBGT (+ local/site) + cooling + trusted HR / hr_rest,
1-min means            ──> CoreKalman (heat-balance Kalman) ──> core, core_var
                           (no act_lvl: HR-only step; no HR and no act_lvl 10 min: null)
                           (CORE_EST_MODE 0: trusted HR only ──> EcTemp)
core + last trusted HR ──> psiMoran ──> psi
SHT31 + DS18B20 ball -> 150 mm globe (+ site env) ──> heat index, WBGT, wbgt_lim(act_lvl), 2-h WBGT
1-h WBGT + 1-h metabolic rate ──> NIOSH REL workload rule
Grove light 1 Hz + heat index + act_lvl ──> SunExposure ──> light, sun, sun_min (section 16)
IMU 25 Hz + the wearer's stand / sit / lie references ──> PoseTracker ──> pose, tilt (section 17)
IMU 25 Hz (+ the stand reference) ──> WorkTaskDetector ──> work_task hammer / carry (section 18)
psi, core, HR, WBGT, HI, skin, workload, sun ──> RiskEngine (30 s up / 120 s down) ──> risk, why
risk ──> AlertPolicy ──> VibeRunner (coin motor)
PPG off-skin + IMU still + skin cue ──> WearTracker ──> state, removed/worn events
```

Loop timing (ArmbandApp::loop, non-blocking): IMU every 40 ms, PPG FIFO drained
every loop, skin 1 s, SHT31 2 s, DS18B20 request/poll 2 s, logic tick 1 s,
core step 60 s, telemetry 2 s, status 30 s. A slow sensor value older than
`SENSOR_STALE_MS` = 10 s is sent as `null`. PPG without samples for 2 s and the
IMU without samples for 1 s are reset (hr / act null) and re-initialised.

---

## 2. PPG heart rate (`ppg_hr.cpp`)

Input: raw IR counts (18-bit) at 25 Hz from the upper arm, plus the IMU
dynamic acceleration `m = | |a| - g |` (g) for each sample.

1. **DC tracker.** EMA with time constant `PPG_DC_TAU_S` = 1 s [est].
   `a = 1 - exp(-1/(fs*tau))`.
2. **Off-skin.** `DC < PPG_OFFSKIN_IR` = 20000 counts -> off skin [est].
   This clears all beats, and hr = null, hr_q = 0, hr_ok = false. When contact
   returns, the DC snaps to the new level and the filters re-settle for
   `PPG_SETTLE_S` = 2 s.
3. **Invert and band-pass.** `xa = -(IR - DC)`, because more blood means more
   absorption and less reflected IR. Then a 2nd-order Butterworth high-pass at
   0.5 Hz and a 2nd-order Butterworth low-pass at 4 Hz (30-240 bpm). Biquad
   coefficients follow the RBJ Audio EQ Cookbook with Q = 1/sqrt(2)
   (https://webaudio.github.io/Audio-EQ-Cookbook/audio-eq-cookbook.html).
4. **Adaptive threshold.** Peak envelope `env = max(y, env*decay)`, with a
   half-life of `PPG_ENV_HALF_S` = 1.5 s. A beat is a local maximum
   `y[n-1] > y[n-2]`, `y[n-1] >= y[n]`, `y[n-1] > 0.45*env` and
   `y[n-1] > 0.0002*DC` (noise floor) [est].
5. **Sub-sample timing.** Parabolic interpolation of the three samples around
   the peak: `d = 0.5 (y0 - y2) / (y0 - 2 y1 + y2)`, clamped to +-0.5 sample.
   At 25 Hz this matters: one sample is 40 ms, which is 6 bpm at 150 bpm.
6. **Refractory.** `max(0.30 s, min(0.50 s, 0.55 * median IBI))`. Two peaks
   inside it: keep the taller (the dicrotic notch or a ripple gives the
   smaller one).
7. **IBI.** Accept 0.30-2.0 s (200-30 bpm). Keep the last 8 IBIs with
   timestamps. Drop IBIs older than 12 s. HR = `60 / median(fresh IBIs)`.
   Fewer than 3 fresh IBIs -> hr = null.
   **Secondary-peak guard** [est]: a strong diastolic wave (0.4-0.7 of the
   systolic peak, 0.2-0.4 s after it; Millasseau et al. 2002, Clin Sci
   103:371, doi:10.1042/cs1030371) can pass the 0.45 x envelope threshold and
   double the HR. Two consecutive IBIs are merged into one (their sum) when
   - they alternate short/long with `short < 0.6 long` and the sum is within
     15 % of the median IBI or of 2 x the median (median already halved), or
   - the last 4 IBIs alternate short/long/short/long, each `short < 0.8 long`,
     with equal pair sums (within 15 %): a diastolic peak locked in at start-up.

   A merged IBI is never merged again. Unit test: diastolic 0.6-0.9 at
   +0.33..0.40 s, 50-65 bpm, gives the true HR (before: 120-130 bpm, trusted).
   Not solvable by timing: a diastolic peak at about half the IBI (e.g.
   +0.5 s at 60 bpm) gives evenly spaced peaks, the same as 120 bpm.
8. **Quality** `hr_q = qc * qn * qp * qm`, each in 0..1 [est]:
   - consistency `qc`: relative MAD of the fresh IBIs. <= 0.04 -> 1, >= 0.16 -> 0, linear between.
   - count `qn = min(1, n_fresh / 6)`.
   - perfusion `qp`: perfusion index `PI = (env+ + env-) / DC`. Inside
     0.0005..0.03 -> 1. It falls off linearly outside that range (upper-arm PI
     is much lower than fingertip PI).
   - motion `qm`: `rms = sqrt(EMA(m^2), tau 2 s)`. <= 0.08 g -> 1, >= 0.40 g -> 0.
9. **Motion gate.** A short envelope `sqrt(EMA(m^2), tau 0.4 s) >= 0.30 g`
   blocks beat detection. An IBI never spans a gated stretch.
10. **hr_ok** = `hr_q >= 0.6 && !motionHeavy`. `motionHeavy` = `rms >= 0.25 g`
    or the gate was active in the last 2 s.

Only trusted HR (hr_ok) feeds the core filter, PSI and the HR risk rule. The telemetry
still shows the untrusted `hr` with its `hr_q`.

**Stale sensor watchdog** (`ArmbandApp::watchFastSensors`): the detector only
re-evaluates inside `push()`, so a MAX30102 that stops sampling (brownout reset,
loose wire, I2C NACK) would freeze a trusted HR. No PPG sample for
`PPG_STALE_MS` = 2 s -> `ppg_.reset()` (hr null, hr_ok false). No IMU sample for
`IMU_STALE_MS` = 1 s -> `motion_.reset()` (act null). While stale, `begin()` is
retried every `SENSOR_RETRY_MS` = 5 s. The drivers also re-initialise on their
own: MAX30102 when WR_PTR has not moved for 200 ms, MPU6050 after 25 failed
reads when PWR_MGMT_1 shows SLEEP (power-on state) or the part does not answer.

Design choice: no adaptive (LMS/NLMS) motion cancellation yet. Upper-arm PPG
during hammering is mostly unusable. We prefer "no trusted HR" to a wrong HR,
and the core filter handles the gaps (section 4).

---

## 3. Motion (`motion.cpp`)

- **Calibration.** Per axis `a = (raw - ACC_OFFSET) / ACC_GAIN` (config.h,
  default 0 / 1; fill in from the 6-position check in WIRING.md step 3). An
  uncalibrated MPU6050 has a zero-g offset of +-50 mg (X/Y), +-80 mg (Z) and a
  +-3 % gain error (MPU-6000/6050 Product Specification rev 3.4), so the static
  `|a|` can be 0.92-1.08 g.
- **Gravity reference** `gRef` [est, after van Hees et al. 2014 J Appl Physiol
  117:738, doi:10.1152/japplphysiol.00421.2014]: starts at the first `|a|`
  (if 0.7-1.3 g), then follows only **still seconds** (1 s SD of `|a|` <
  `ACC_STILL_SD_G` = 13 mg, at least 5 samples): running mean of those seconds,
  later an EMA over `ACC_GREF_TAU_S` = 20 still seconds. A static offset then
  no longer shows up as motion.
- **ENMO** [paper: van Hees et al. 2013]: `ENMO = max(|a| / gRef - 1, 0)` per
  sample (g). `act` = mean ENMO over 10 s (telemetry field `act`).
  van Hees VT et al. (2013) PLoS ONE 8:e61691, doi:10.1371/journal.pone.0061691.
  The fall detector and the PPG motion signal use the same normalised `|a|`.
- **Still seconds** (for the wear state): consecutive seconds with SD of
  `|a|` < `REMOVED_STILL_SD_G` = 10 mg **and** mean ENMO <
  `REMOVED_STILL_ENMO_G` = 5 mg. A band on a table is static; an arm is not.
- **act_lvl** comes from the **60 s** mean ENMO, not the 10 s value. Real work
  is bursts with short pauses. The 10 s value would flip the WBGT limit (34/32/30)
  every few seconds. Thresholds [spec, est for the upper arm]:
  rest < 0.02 g <= light < 0.07 g <= moderate < 0.20 g <= heavy.
  These cut-points come from wrist/hip ENMO literature. On the upper arm, ENMO
  is lower for the same work. Check them with the real band (see limits).
- **Rest**: the 10 s `act` < 0.02 g for `REST_MIN_S` = 120 s in a row ->
  `rest_start` event. Then `act` > 0.03 g for 10 s -> `rest_end` [est].
- **Fall** [est, threshold method in the style of Bourke et al. 2007, Gait &
  Posture 26:194, doi:10.1016/j.gaitpost.2006.09.012]:
  1. free fall `|a| < 0.35 g` for >= 60 ms (2+ samples at 25 Hz);
  2. impact `|a| > 2.5 g` within 1 s;
  3. stillness `| |a| - 1 g | < 0.15 g` for 2 s, starting within 6 s of the impact.

  All three -> `fall` event. Fall events are not sent while the band is removed.
- **Fall gate** [est]: putting the band on is a drop, a knock and then a still
  arm, i.e. the fall pattern. A false `fall` came 2-3 s after `worn`. So no
  `fall` event for `FALL_GATE_AFTER_BOOT_MS` = 30 s after boot and
  `FALL_GATE_AFTER_WORN_MS` = 20 s after a `worn` event; a detection in the gate
  is logged (`fall ignored: ...`). At the `worn` edge the detector is also reset,
  so an impact from the handling cannot complete later. 20 s is twice the
  longest fall confirmation (impact window 1 s + stillness start within 6 s +
  2 s still = 9 s). Cost: a real fall in the first 20-30 s after putting the
  band on is not reported.
- **Fall flow** (`fall_flow.cpp`, port of Korn's SafeFlowFall sketch;
  2026-12-16): the threshold rule above is now one of two candidate sources.
  Every 25 Hz IMU sample goes to `FallFlow` together with the rule's edge and
  the fall gate; Korn's decision tree (`fall_tree.h`) is the other source. A
  candidate sends `fall` (`detail` `tree`, `rule`, `tree+rule`; `demo` for the
  hub's `fall` `test`), then: `check` (15 s; demo mode 5 s) - moving (1-s SD
  of |a| > 0.30 g for 2 s) cancels `moved`; `countdown` (30 s; demo 10 s) -
  a beep (2.2 kHz) and a motor pulse each second; then `help` - a repeating
  3 kHz alarm until a long press (>= 3 s) or the hub clears it. A short press
  cancels during `check` and `countdown`. Telemetry: `fall_st`,
  `fall_left_s`. The fall gate and "removed" still block both sources; each
  tree verdict is logged (`fall tree: FALL / not a fall` + features). When a
  flow ends (`fall_cancel` or `help_clear`) the app also resets the threshold
  rule (as the flow resets the tree): the rule can fire up to ~8 s after the
  impact, so without it the same fall started a second flow (`rule`) right
  after a cancel (test_fall `test_app_no_second_flow_after_cancel`).

---

## 4. Core temperature estimate (`core_est.cpp`, `physio.cpp`)

`CORE_EST_MODE` 1 (default): the heat-balance Kalman filter of 4.1.
`CORE_EST_MODE` 0: ECTemp only (4.2), the estimator before 2026-12-15, kept
for comparison. Both filters run every minute; the mode picks the one that
feeds `core`, `core_var`, PSI and the risk rules.

### 4.1 Heat-balance Kalman filter (`CoreKalman`, default)

**Why (review finding R7).** ECTemp maps HR to core with one population curve
and a random walk. On the JOS-3 simulator it read 0.3-0.6 C low on average
(calibration / held-out profiles) and up to 2 C low for some bodies: low
resting HR, fit workers, and workers over 60, whose core rises fast while HR
stays low. Warnings came late or
never (section 13: 10 of 40 held-out 38.5 C episodes warned more than 5 min
late, worst 214 min; 5 of 40 never reached danger).

**Idea.** Predict core from the heat load the band can measure (work level and
WBGT) and correct it with HR, with a personal HR offset learned on the way.
The time course, a first-order approach of core to an equilibrium set by the
work rate and the heat load, is the one Givoni & Goldman used; the
individualised Kalman estimates below combine such a physiological model with
HR. Our model is much simpler than Givoni & Goldman's: it has **no clothing
term, no air-speed term and no evaporative limit** (the maximum evaporative
capacity of the environment, which sets where heat stress becomes
uncompensable). The heat load enters only as WBGT above the NIOSH REL. These
missing terms are limits (14.2, and section 13 robustness).

- Givoni B, Goldman RF (1972) "Predicting rectal temperature response to
  work, environment, and clothing." J Appl Physiol 32:812-822.
  doi:10.1152/jappl.1972.32.6.812 (first-order approach of core to an
  equilibrium set by work and heat load).
- Givoni B, Goldman RF (1973) "Predicting heart rate response to work,
  environment, and clothing." J Appl Physiol 34:201-204.
  doi:10.1152/jappl.1973.34.2.201 (HR rises with work and with core).
- Laxminarayan S, Rakesh V, Oyama T, et al. (2018) "Individualized
  estimation of human core body temperature using noninvasive measurements."
  J Appl Physiol 124:1387-1402. doi:10.1152/japplphysiol.00837.2017.
- Welles AP, Xu X, Santee WR, et al. (2018) "Estimation of core body
  temperature from skin temperature, heat flux, and heart rate using a Kalman
  filter." Comput Biol Med 99:1-6. doi:10.1016/j.compbiomed.2018.05.021.

**Anchored to the standards (review SCI-02, round 2, 2026-12-15).** The steady
state is the ISO 7933 compensable-zone equilibrium plus a fitted offset `D0`,
and it rises with WBGT only above the NIOSH REL. At WBGT = REL(M), the upper
edge of the NIOSH prescriptive zone, `Tss` is at most 38.0 C for every work
class (`D0` <= 0.55 C; heavy work: 37.43 + 0.55 = 37.98 C), as the REL intends
(Lind's prescriptive zone: core held near or below 38 C). Round 1 fitted a free
linear model (`T0 + KM M + KW (W - 28)`) that the review found too dependent on
JOS-3.

**Round 3 (review SCI-01-R, 2026-12-16): the heat-load term must not win
against HR on another body.** On the out-of-family body (`--body simple`) the
round-2 filter read 0.58 C high (false danger 94 min per shift): the excess
term `KX (W - REL)` had no ceiling (41-42 C steady state in the noon sun),
trusted HR is sparse in heavy work, and the 5-SD gate rejected the very HR
minutes that showed the error, so the JOS-3-fitted prediction won. Round 3 adds
(1) a **saturation** of the excess term (`Tss` <= `TSS_MAX` 40.0 C at the
population gain), (2) a third state, the **personal heat-response gain `g`**
on the excess term, learned from HR (a body that heats less than JOS-3 gets
`g` < 1, down to a floor of 0.8 chosen for danger safety), (3) a **divergence rule** (process variance x16 while HR keeps
disagreeing with the prediction with the same sign) and (4) **gate widening**
(after 2 gated HR minutes in a row the core variance goes back to the prior).
`D0` and `KX` were refitted with the saturation on the calibration runs
(`tune_core.py`: `KX` 0.450 -> 0.572; `D0` stays at its 0.55 bound). Results
in section 13 (round 3): `--body simple` bias +0.58 -> +0.32 C and false danger
94 -> 55 min per shift on `test` (better, but the review target of 15 min was
not reached), `met_lo` 94 -> 17 min.

**Round 4 (review FW-METLO / FW-SCI01 / FW-FIT-LOW / FW-ARTIFACT / FW-BOOT /
FW-REMOVED-CORE, 2026-12-16): a low HR in the heat must not hide danger.** The
round-3 floor `g` >= 0.8 let a lasting HR deficit pull the core of a body that
does heat below the danger line: under `--met-scale 0.8` (`test` `met_lo`)
danger was missed twice (T5, T6: true peaks 38.54 / 38.61 C) and came up to
271 min late; a low HR level (a wrong `hr_rest`, an unlearned negative `b`)
did the same. HR level alone cannot tell "this body heats less" from "this
body's HR reads low": both give the same innovation. Round 4 therefore
(1) **asks for strong evidence before `g` < 1**: the floor is 1.0 until
`G_EVID_MIN` (30) accepted HR minutes with an excess (E > `G_EVID_E_MIN`),
then `G_MIN_EVID` (0.5); bodies over `G_AGE_LOCK` (55 y) never get `g` < 1
(their HR is blunted, so a low HR is no evidence of a cool body); a new
`hr_rest` resets the count; (2) **holds most of the core at the floor**: while
`g` is at its floor, an HR minute that would push `g` lower moves `Tc` with
the gain computed for `g` known, for the part `G_FLOOR_COND` (0.85) of the `g`
variance (round 3: the full variance, so the unlearned `g` made `Tc` follow
the low HR); (3) **guards danger with a twin**: a second `CoreKalman` with
`g` >= 1 always runs on the same minutes, and the danger rule uses the higher
of the two cores until the main filter's `g` < 1 is established (`nHot` >= 30
and SD(`g`) <= `G_DANGER_SD` 0.10; on the calibration runs this never
happened, so in practice danger always uses the higher core); (4) a
**plausibility bound** on the HR innovation: a doubled HR, a half-rate or a
cadence lock is evidence for nothing (below); (5) a **wider boot**: core
starts null and waits for the first accepted HR minute (SD 1.0 C when the band
boots into work or heat);
(6) **core null while removed** and a **danger hold after re-wear** until the
first accepted HR minute; (7) the steady-state **age ramp** starts at 58 y
(was 55 y) and reaches the cap at 60 y, JOS-3's step age. What this costs and
what it fixes is in section 13 (round 4). **SCI-01-R is not closed**: the
`simple` body still reads high, and false danger under `met_lo` rose against
round 3.

Three states, one step per minute (`ECTEMP_STEP_MS`): `Tc` = core (C),
`b` = the person's HR offset (in HR / hr_rest units) and `g` = the person's
heat-response gain on the excess term (no unit, prior 1).

```
inputs, means over the minute (firmware signals only):
  M   = metabolic rate (W/m2) = ISO 8996 class mean of act_lvl:
        rest 65, light 100, moderate 165, heavy 230;
        while removed: the last level seen on the arm; hub "work" overrides;
        no level all minute (no IMU, no hub "work") -> HR-only step (below)
  W   = WBGT (C) this minute; none -> the LAST value, held without limit
        (never a lower guess); never seen -> no excess term
  site = this minute's WBGT came from the hub env (`wbgt_src` "site", the robot)
  cool = the hub said `cooling` on during the minute
  REL(M) = 56.7 - 11.5 log10(1.8 M)                     NIOSH REL, 1.8 m2 worker
  ax  = (min(age, 68) - 55)/10 if age > 55, else 0          (HR slope, below)
  as  = (min(age, 68) - 58)/10 if age > 58, else 0          (round 4: was ax)
  rest = 36.6 + 0.0036 M + D0                                    ISO 7933 line + D0
         + min(0.5, KA as)                                              age term
  E   = min(f KX max(0, W - REL(M)), TSS_MAX - rest)   heat load above the REL,
                                                       saturating (round 3)
  Tss = rest + g E                         (Tss <= TSS_MAX = 40.0 C while g <= 1)
  f   = 1; SITE_KX_FRAC with a site WBGT
  qs  = the largest of: 1; Q_UNSURE (4) if W was held > 10 min or never seen,
        or W is the site's; Q_COOL (16) while cooled; Q_DIV (16) while diverging
time update:
  Tc = Tc + a (Tss - Tc),   a = 1 - exp(-1 min / tau)
  b  = b;  g = g
  P  = F P F' + diag(qs q^2, qb^2, qg^2),
       F = [[1 - a, 0, a E], [0, 1, 0], [0, 0, 1]]
calm minute = M <= 100 and qs = 1 and W known and W <= REL(M) and |Tc - Tss| <= 0.2 C
measurement (band worn, n >= 3 trusted HR seconds in the minute):
  y  = mean trusted HR / hr_rest
  h  = H0 + HM (M - 65)/100 + c (Tc - 37) + b
  c  = max(0.10, HC + HCA ax)
  R  = HR_SD^2 x max(1, 15/n)        (same 3 / 15 s weighting as ECTemp, 4.2)
  H  = [c, 1, 0];  S = H P H' + R;  K = P H' / S
  plausibility (round 4): y - h > PLAUS_HI + Z c sd or y - h < -(PLAUS_LO + Z c sd),
             sd = SD(Tc) without the unlearned g (P00 - P02^2/P22), Z = 3:
             minute IMPLAUSIBLE (doubled HR, half-rate or cadence lock): rejected,
             not noted for divergence, no gate widening, no g evidence
  the minute's innovation y - h is noted: sign, and |y - h| > DIV_Z sqrt(S)
  |y - h| > 5 sqrt(S): minute rejected (gated);
             GATE_WIDEN (2) gated minutes in a row -> P00 = 0.3^2 (prior),
             its correlations zeroed, so the next HR minute can pass
  calm:      [Tc, b, g] += K (y - h)
  otherwise: Schmidt ("consider") update, b held: K1 = 0
  at the floor (round 4): g at its floor and K2 (y - h) < 0 -> K from P with
             the part FLOOR_COND (0.85) of g's variance taken out (P - f P.2 P2./P22),
             K2 = 0: the low HR moves Tc as if g were known
  P = (I - K H) P (I - K H)' + K R K'   (Joseph form, valid for both gains)
  g learns through its covariances with Tc and b (P02, P12), built up while E > 0;
             K2 is not gated on E: after that g also moves in E = 0 minutes
  nHot += 1 for an accepted minute with E > G_EVID_E_MIN (0.1 C)
divergence (start of each step): among the last DIV_N (5) observed HR minutes
  (accepted or rejected), >= DIV_K (3) with |y - h| > DIV_Z (2) sqrt(S) and the
  same sign -> qs >= Q_DIV (16) this minute
HR-only step (act_lvl unknown all minute):
  Tc random walk, P00 += gamma^2 (0.022^2, Buller's ECTemp);
  HR above 1.65 x or below 0.5 x Buller's HR(Tc): implausible (as above);
  HR update with Buller's population curve HR(Tc) (4.2), H = [dHR/dTc, 0, 0];
  b and g held
guards: b in +-0.5, g in [floor, 2.0], Tc in [34, 43] C
  floor = 1.0 (G_MIN) while nHot < G_EVID_MIN (30) or age > G_AGE_LOCK (55 y),
          else 0.5 (G_MIN_EVID)
twin (round 4, ArmbandApp): a second filter with floor 1.0 always, same inputs;
  danger core = Tc if the main g < 1 is established (nHot >= 30 and
  SD(g) <= G_DANGER_SD 0.10), else max(Tc, Tc_twin); the twin is not sent
core null (ArmbandApp, mode 1): from boot until the first accepted HR minute,
  or CEST_BOOT_NO_HR_MIN (10) minutes with a work level and no accepted HR
  (round 4, review FW-BOOT; round 3: the first work-level minute); if the
  first minute with a work level is moderate or heavy work, or its WBGT is
  above REL(M) (booting into work or heat), P00 = P0_BOOT_SD^2 (1.0^2; the
  start state is unknown, log `core start: work or heat at the first minute,
  start SD 1.0 C`), else the prior 0.3^2; afterwards null when
  there is no accepted HR minute AND no work level for CORE_STALE_MS (10 min),
  and (round 4, FW-REMOVED-CORE) while the band is removed. Null = core,
  core_var and psi null; when data return P00 is widened to the prior 0.3^2
re-wear (round 4): on the worn edge P00 = 0.3^2 (both filters) and the core
  reason is held below danger until the first accepted HR minute, or 10 worn
  minutes without one (then the heat-balance model alone, as at boot)
```

| constant | value | status |
|---|---|---|
| M class means | 65 / 100 / 165 / 230 W/m2 | [std] ISO 8996:2004 Annex A, Table A.2 (resting, low, moderate, high); checked only against secondary sources (docs/SIMULATOR.md 3.5) |
| ISO line | 36.6 + 0.0036 M | [std] ISO 7933:2004 (PHS) equilibrium core for a compensable heat load |
| REL | 56.7 - 11.5 log10(M W), 1.8 m2 | [std] NIOSH Pub. 2016-106 (section 8) |
| D0 | 0.55 C | [fit] at its upper bound 0.55 (Tss(REL) <= 38.0 C); free fit would be higher: JOS-3 bodies run hotter than the ISO 7933 line at the REL |
| KX | 0.572 C per C of WBGT above the REL | [fit] round 3, with the saturation at TSS_MAX (0.450 without it, rounds 2) |
| TSS_MAX | 40.0 C (saturation of the excess term at g = 1) | [est] a steady core above 40 C is where exertional heat illness ends work; [tune] 39.5 (KX 0.735) and 40.0 within 0.01 C MAE on the calibration runs (also under `simple`, `met_lo`, `met_hi`, `met_up`); 40.0 kept for the flatter KX |
| g prior, SD | 1, 0.5 | [tune] `tune_core.py` grid 0.35 / 0.5 / 0.6 on calibration (+ the `simple`, `met_lo`, `met_hi`, `met_up` calibration runs): MAE within 0.01 C; 0.5 = the middle |
| qg | 0.005 per min | [est] (0.04 per hour: clothing, wind and shade change slowly) |
| g range | 0.5 / 1.0 - 2.0 (round 4) | floor 1.0 (G_MIN) until 30 accepted HR minutes with E > 0.1 C (G_EVID_MIN, G_EVID_E_MIN [est]: 30 min of evidence in the heat, about the core time constant) and always above 55 y (G_AGE_LOCK = CEST_AGE_REF [est], review FW-METLO option a); 0.5 (G_MIN_EVID [est]) after. Round 3 below. |
| g floor, round 3 | 0.8 - 2.0 | floor [tune] on calibration (`tune_core.py`, core-rule danger misses at minute level over `calib` + `simple`, `met_lo`, `met_hi`, `met_up`, `met_down`; round 2: 64 of 386 events): floor 0.1 / 0.5 / 0.7 / 0.75 / 0.8 -> 116 / 78 / 56 / 54 / 54. 0.8 was chosen: no condition above round 2 except one extra miss in `met_down` (an older body; 0.75 has one in `met_lo` instead); the firmware harness on calibration (all rules) has no condition with more missed dangers than round 2 at 0.8. 0.1 gave less false danger on `--body simple` (`test`: 33 min per shift, 0.8: 55, round 2: 94) but missed danger in 16 of 30 `--met-scale 0.8` events (among them a 60-y body at a true 39.4 C); ceiling [est] |
| divergence | 3 of the last 5 observed HR minutes > 2 SD with one sign -> x16 process variance | [est] review SCI-01-R suggestion; x16 = Q_COOL |
| gate widening | 2 gated (not implausible) HR minutes in a row -> core variance back to the prior | [est] review SCI-01-R |
| FLOOR_COND | 0.85 | [tune] round 4, on calibration (`none`, `met_lo`, `met_down`, `simple`, `hrrest70`; screened by replaying the kept calibration minutes through the filter, then checked with `core_eval.py`): 0.5 / 0.75 / 0.85 / 0.9 / 1.0 -> false danger under `met_lo` 16 / 26 / 33-36 / 64 / 102 min per shift, under `met_down` 0.8 / 1.5 / 2.6 / 3.7 / 65; worst danger delay under `hrrest70` - / 265 / 156 / - / 66 min, under `met_down` 324 / 124 / 62 / 60 / 56 min; 0.5 missed one `met_lo` danger episode. 0.85 = the knee |
| G_DANGER_SD | 0.10 | [est] the twin guard ends when SD(g) <= 0.10 after 30 hot HR minutes; 0 (never) and 0.10 gave identical calibration results, 0.20 missed one `met_lo` danger episode |
| PLAUS_HI, PLAUS_LO, Z | +0.80, -0.45 (HR / hr_rest), 3 SD of core | [est] round 4 (review FW-ARTIFACT: 0.45 suggested). Asymmetric: a doubled HR is +1.0 (rest) to +2 (heavy), a half-rate lock in heavy work -1 or more, but a real HR far ABOVE the prediction (a hotter body, a work class too low, a boot into heavy work) reaches +0.7 and must pass for danger safety; a real HR far below only loses information (the core stays on the model). The band of Z c SD(core) lets a real change through after boot or re-wear. HR-only minutes: 1.65 x / 0.5 x Buller's curve (a population curve: 55 bpm at rest is 0.66 x) |
| P0_BOOT_SD | 1.0 C, only when booting into moderate / heavy work or WBGT above the REL | [est] review FW-BOOT: a reboot can happen on a worker at 38.6 C; with 0.3 C the first HR minutes could not lift the 37.1 C prior fast enough (danger 8-25 min late in the unit test). A first run with the wide start at every boot raised false core-warning under `hrofs_p20` (calibration) from 10.8 to 21.9 min per shift: at rest the older bodies' flat HR slope (c 0.17-0.26) turned a +0.2 HR offset into a core up to 1 C high; at rest and light work in the shade the start SD is therefore the normal 0.3 C |
| tau | 35 min | [fit] grid 25-50 min, lowest filter MAE |
| KA, age range | 2.5 C per 10 y above 58 y (round 4; round 3: 1.0 above 55 y), age clamped at 68 y, term capped at 0.5 C | KA [est]: reaches the cap at 60 y, JOS-3's step age (below); start 58 y [tune] calibration C9 (57 y) 55 / 56 / 57 / 58 y: equal within 0.3 min per shift, 58 y gives a 59-y-old +0.25 C instead of +0.4 C (review FW-SCI01, `test3` V1); a heat-load-only age term (none at rest) read the calibration bodies over 60 0.1 C lower on average (MAE 0.22 -> 0.31), so it was not used; cap [paper] Kenny group, PMID 28609164; 68 y = oldest calibration profile |
| H0, HM, HC, HCA | 0.890, 0.359, 0.448, -0.213 | [fit] |
| HR_SD | 0.117 (HR / hr_rest) | [fit] residual SD |
| b prior SD | 0.10 | [fit] 0.084 between calibration profiles, rounded up |
| qb | 0.0032 per min | [est] (0.024 per hour) |
| q | 0.02 C per min | [est] close to Buller's gamma 0.022 |
| Q_UNSURE | 4 (process variance factor) | [est] |
| Q_COOL | 16 | [tune] calibration, `--cooling-window 10:30-12:00`: false danger 10.0 -> 3.2 min per shift (Q_COOL 4 -> 16); applying 0.5 or 0 of the excess while cooled gave 3.3 / 2.4 but assumes a benefit, so it was not used |
| SITE_KX_FRAC | 0.25 (with Q_UNSURE) | [tune] calibration, `--sensors ppg,skin,imu,amb --site-env robot`: false danger 100 / 31 / 0.5 / 0.0 min per shift for 1 / 0.5 / 0.25 / 0; at 0 danger was missed in 12 of 60 events; a 16-fold variance with it gave a lower MAE but more false danger (2.4) |
| calm: M, deviation | <= 100 W/m2, <= 0.2 C | [est] |
| Tc start, SD | 37.1 C, 0.3 C (1.0 C at boot, round 4) | [paper] ECTemp CT0; [est] SD |
| gate | 5 SD | [est] |

[fit] = least squares on the **calibration** body profiles of the JOS-3
simulator only (section 13), with `firmware/tools/eval/tune_core.py`.
[tune] = chosen on calibration runs of `core_eval.py` under the site-env and
cooling conditions (section 13). Every constant was fitted or tuned on the
calibration runs only, but not every choice was blind to the held-out
profiles: the round-3 `g` floor (`G_MIN`) and the round-4 guards were
designed after the `test` robustness results had been seen (round 4 took the
`test` `met_lo` danger of T5-T7 as its regression target; section 13). Only
`test3` was untouched when the round-3 constants were chosen, and it is now
spent. **All [fit] and [tune] values are JOS-3-specific**: they
describe the simulator, not people. Refit them on real data (pill core) before
field use (limit 13).

- **Personal baseline (review F1/SCI-01).** HR is divided by the profile's
  `hr_rest` (hub `profile`, default 70), and `b` absorbs the rest of the
  person's steady HR level (fitness, body size). `b` is learned **only in calm
  minutes**: light work or rest, in the band's own fresh WBGT at or below the
  REL, not cooled, with the core near its steady state. In every other minute
  `b` is held and the HR residual moves only `Tc` (Schmidt update). Round 1
  learned `b` in every minute, so over hours `b` took up most of a lasting
  error of the heat-load prediction (other clothing or wind) and HR corrected
  it only in part. A new `hr_rest` resets `b`.
- **Heat-response gain `g` (round 3, review SCI-01-R).** `KX` is a JOS-3
  number: how much a JOS-3 body's core rises per C of WBGT above the REL.
  Another body (or clothing, wind, shade) may heat less or more. `g` scales the
  excess term and is learned from HR in accepted HR minutes, through its
  covariances with `Tc` and `b` that the minutes with an excess (E > 0) build
  up; `b` is still held outside calm minutes, so a lasting HR residual in the
  heat now goes into `Tc` and `g`, not into `b`. The `g` gain is not gated on
  E: after a spell in the heat, `g` keeps moving in minutes with no excess
  (shade, rest) through those covariances, and can move up there too (e.g.
  when a low resting HR lowers `b`). A new `hr_rest` (another worker) resets `b` and
  `g`. This follows the individualised Kalman idea of Laxminarayan 2018 (the
  person's parameters estimated online), in its simplest form. A low `g` lets
  a lasting HR deficit (e.g. a work class that is too high for the real work,
  which lowers HR and heat alike, a wrong `hr_rest`, an unlearned negative
  `b`, or the blunted HR of an older body) pull the core of a body that does
  heat down below the danger line. Round 3 used a fixed floor of 0.8 and
  still lost danger under `met_lo` (above). Round 4: `g` stays >= 1 until 30
  accepted HR minutes in the heat (then >= 0.5), never < 1 above 55 y, `Tc`
  follows a low HR at the floor only through the core's own variance (85 % of
  `g`'s variance left out), and danger uses the higher of this filter and a
  `g` >= 1 twin until a `g` < 1 is established. The saturation
  acts on `E`, not on `g E`, so `g` keeps a gradient (and can still be learned)
  when the heat load is far above the REL; a learned `g` > 1 can lift `Tss`
  above 40 C (at most `rest + 2 E`).
- **Divergence and the gate (round 3).** A lasting disagreement between HR and
  the prediction that `g` cannot explain (no excess, or `g` at its limit) shows
  up as innovations of one sign: then the process variance is raised 16-fold
  until they stop, so HR re-acquires the core faster (unit test: about half of
  a 1 C step in 10 min, as `b` is held outside calm minutes). Two gated minutes in
  a row widen the core variance to the prior, so a real change cannot be
  locked out.
- **HR plausibility (round 4, review FW-ARTIFACT).** Round 3 said "the 5-SD
  gate stays for single bad minutes (a doubled HR)"; that was wrong for a
  PERSISTENT artifact: two doubled minutes widened the gate and the doubled HR
  then passed (false danger), and while `g` is unlearned `S` contains
  `(SD(g) E)^2`, so the gate is wide in the heat anyway; a half-rate or cadence
  lock in heavy work pulled the core 2.4 C low (unit test). Now a minute
  outside the plausibility bound (table) is rejected, counts for nothing
  (no divergence, no gate widening, no `g` evidence) and the core stays on the
  heat-balance model. The 5-SD gate stays for plausible outliers. A cadence or
  motion lock that lands within the bound (about 0.5-1.9 x the expected HR at
  rest, 0.77-1.4 x in heavy work, wider while SD(core) is large) is not
  detected (limit 1).
- **Age.** Older workers sweat less and have less skin blood flow, so core
  rises faster in the same heat (Kenney WL, Munce TA (2003) "Invited review:
  aging and human temperature regulation." J Appl Physiol 95:2598-2603.
  doi:10.1152/japplphysiol.00202.2003), while the HR response is blunted. Age
  comes from the hub `profile` (default 35). The term is capped at 0.5 C
  [paper: older adults' core rose about 0.4-0.5 C more over 3 h of heat; Kenny
  group, PMID 28609164] and the age is clamped at 68 y, the oldest calibration
  profile. **KA and HCA describe a JOS-3 artefact**: JOS-3 lowers sweating and
  skin vasodilation in one step at 60 y. A free fit on the four calibration
  profiles of 55-68 y (57 / 62 / 64 / 68 y: one below 60, three above) gave KA
  3.8, i.e. the full cap from 56 y, and read the 57-y-old 0.27 C high (about
  200 false core-warning minutes per shift). KA is therefore set, not fitted.
  Round 3 used 1.0 C per 10 y above 55 y, which read a 59-y-old 0.4 C high
  (review FW-SCI01, `test3` V1). Round 4: 2.5 C per 10 y (`CEST_SS_KAGE`)
  above 58 y (`CEST_SS_AGE_REF`), so the term is 0 up to 58 y and reaches the
  cap at 60 y, JOS-3's step age; the profiles over 60 still read low in JOS-3
  (the cap binds; section 13).
- **Cooling** (`cooling` command): the benefit of the robot is unknown (limit
  11), so the filter does not assume one: the heat load is unchanged. While
  cooled it raises the process variance 16-fold (Q_COOL), so trusted HR pulls
  the core down as fast as HR falls; `b` is not learned. Round 1 ignored the
  flag, and the estimate stayed high under the fan (review F1).
- **Site WBGT** (`wbgt_src` "site": the hub's env from the robot, for an
  armband without a globe, e.g. the hub's `--arm-no-globe` option, i.e.
  `--arm-sensors ppg,skin,imu,amb`; the hub's default armband has its own
  globe): the
  robot stands in the sun while the worker moves between sun and shade, so the
  site WBGT is an upper bound of the worker's. The filter applies SITE_KX_FRAC
  of the excess and Q_UNSURE (review F1: with the full excess, false danger
  was 100 min per shift on the calibration profiles, section 13).
- **WBGT missing** (review SCI-08): the last value is held for as long as it
  takes, never replaced by a lower reference value; after 10 min, and when no
  WBGT was ever seen (then no excess term), the process variance is x4.
- **No HR** for a long time (heavy work, PPG off skin): the core follows the
  heat-load prediction. `core_var` then tends to `q^2 / (1 - (1-a)^2)`, i.e. SD
  about 0.09 C (more with qs > 1), plus the unlearned part of the heat
  response, `(SD(g) E)^2` (round 3: with the 0.5 prior and E = 1.7 C, about
  0.85 C SD); it does not grow without bound as in ECTemp, because the
  prediction is anchored to the measured heat load. `core + SD` (caution and
  warning) is therefore earlier in heavy heat before HR has taught `g`. `core stale`
  is logged after `CORE_STALE_MS` = 10 min without an accepted HR minute.
- **No work level** (review F2: no IMU and no hub `work`): round 1 assumed
  moderate work and kept a confident heat-load prediction without any body
  signal. Now a minute with no act_lvl is an HR-only ECTemp step (4.2): a random
  walk corrected by HR with Buller's population curve, `b` held. With **neither
  trusted HR nor a work level for 10 min** the core is **null** (`core`,
  `core_var` and `psi` null, log `core null: ...`), so the `core` reason cannot
  fire on defaults alone; when data return, the variance starts from the prior
  (log `core estimate back`). **At boot** (round 3, review BOOT-CORE) the core
  is null from the start (log `core null: no work level or trusted HR yet`)
  until the first minute with a work level or an accepted HR minute (log
  `core estimate starts: ...`); round 2 sent the 37.1 C prior for the first
  10 min. **Round 4 (review FW-BOOT):** a work level carries no core
  information, so the core stays null until the first accepted HR minute (log
  `core estimate starts: first trusted-HR minute`), or 10 minutes with a work
  level and no trusted HR (log `core estimate starts: 10 min of work level
  without trusted HR (heat-balance model only)`). Booting into moderate or
  heavy work, or into WBGT above the REL, the start variance is 1.0 C^2: a
  reboot on a hot worker (38.6 C) reaches danger within 2 minutes of the first
  HR minute (round 3: 8-25 min); at rest or light work in the shade it stays
  0.3^2. Unit tests:
  `test_armband_app_no_imu_rest`, `test_armband_app_no_sensors_core_null`,
  `test_armband_app_core_null_until_first_body_minute`,
  `test_armband_app_core_starts_on_first_hr_minute`,
  `test_core_kalman_boot_hot_worker`.
- **Band removed (round 4, review FW-REMOVED-CORE).** While removed the band
  has no information on the body (no HR, the work level is the last one seen),
  so `core`, `core_var` and `psi` are null; the filters keep predicting. On the
  worn edge both filters widen to the prior (0.3 C SD) and the core reason is
  held below danger (log `core danger held: ...`) until the first accepted HR
  minute (log `core danger released: first trusted-HR minute ...`), or 10
  worn minutes without one. Caution and warning from `core + SD` stay active.
  Unit test: `test_armband_app_removed_drops_body_reasons`.
- **Shared mapping.** The act_lvl -> M class means are the same ones the
  simulator uses to drive its body (docs/SIMULATOR.md 3.5), and the simulated
  arm motion is classified by this firmware's IMU code. On the default
  simulator the metabolic rate is therefore right by construction; section 13
  breaks it on purpose (`--met-scale`, `--met-shift`).
- **Risk** uses `core + max(sqrt(core_var), 0.1 C)` for caution and warning,
  and `core` itself for danger (`RISK_CORE_DANGER_ON_UPPER` 0; section 8).
- **Cost** on the ESP32-C3: about 150 float operations per minute (expf only at
  reset, one log10f, a 3x3 Joseph update), symmetric 3x3 covariance, no heap;
  about 90 bytes of state.
- **Unit tests** (round 3): `test_core_kalman_divergence_sparse_hr` (a body
  that heats less than the model, sparse HR: the model alone > 1 C high, the
  filter within 0.5 C, `g` < 0.9 once the evidence count is reached (round 3:
  < 0.6); and the opposite body: `g` > 1, danger not later than the model
  alone), `test_core_kalman_divergence_rule`, `test_core_kalman_gate_widens`
  (round 4: a plausible out-of-gate HR widens, a 2.2 x HR never counts), and
  the saturation in `test_core_kalman_process_model`. Round 4:
  `test_core_kalman_low_hr_in_heat_danger_guard` (b -0.10 / -0.20 and
  hr_rest 70 for 55 in heavy heat: `g` >= 1 before the evidence, the twin
  >= 1, danger at most 3 / 8 / 25 min late; round 3 was 6 / - / 38),
  `test_core_kalman_g_needs_strong_evidence` (a young body that heats less
  learns `g` < 0.9 only after 30 hot HR minutes; a 60-y body never < 1; a new
  `hr_rest` resets), `test_core_kalman_persistent_hr_artifact` (156 minutes of
  doubled HR at light work and at rest, a half-rate and a 105-bpm cadence lock
  in heavy work: all implausible, no gate widening, no divergence, no false
  and no missed danger, core within 0.05 C of the model; also HR-only
  minutes), `test_core_kalman_boot_hot_worker`.

### 4.2 ECTemp (`EcTemp`, `CORE_EST_MODE` 0)

Buller MJ, Tharion WJ, Cheuvront SN, et al. (2013) "Estimation of human core
temperature from sequential heart rate observations." Physiol Meas
34:781-798. doi:10.1088/0967-3334/34/7/781.

An extended Kalman filter with 1-minute steps. Mode 1 uses the same random
walk and population HR curve for its HR-only minutes (no act_lvl, 4.1).

```
time update:   CT- = CT ;  v- = v + gamma^2
observation:   HR  = b2*CT^2 + b1*CT + b0          (+ noise, SD sigma)
               c   = 2*b2*CT- + b1
               k   = v- * c / (c^2 * v- + sigma^2)
               CT  = CT- + k * (HRmean - (b2*CT-^2 + b1*CT- + b0))
               v   = (1 - k*c) * v-
```

| constant | value | status |
|---|---|---|
| CT0 | 37.1 C | [paper] |
| v0 | 0 | [paper] |
| gamma | 0.022 C/min | [paper] |
| b2, b1, b0 | -4.5714, 384.4286, -7887.1 | [paper] |
| sigma | 18.88 bpm | [paper] |

The constants were checked (review, 2026-12) against Buller's patent
US 10,702,165 B2 (col. 16 and the MATLAB listing in col. 21): gamma = 0.022
(variance 0.022^2), sigma = 18.88 (variance 18.88^2), b0/b1/b2 as listed,
v0 = 0. https://patentimages.storage.googleapis.com/6b/8d/15/c125063926631c/US10702165.pdf

**Published accuracy** (same source, Table 4): bias -0.03 +- 0.32 C, limits
of agreement +-0.63 C, RMSE 0.30 C. ECTemp underestimates core at low work
rates in hot conditions (33-35 C). **Expect about 0.3 C RMSE**, not the
simulator number (section 12).

- Input: the mean of the **trusted** HR samples in that minute. Trusted HR
  comes mostly from short low-motion pauses (7-10 % of heavy-work time), when
  HR is already recovering, so that mean is biased low [est]. Therefore:
  - fewer than `ECT_MIN_TRUSTED_S` = 3 trusted seconds: no observation (time
    update only);
  - 3-14 trusted seconds: observation with variance `sigma^2 x 15/n` (less
    weight); 15 or more (`ECT_FULL_TRUSTED_S`): full weight.

  A hard "15 trusted seconds or nothing" rule was tried: in heavy work almost
  every minute was dropped, the core estimate froze and fell 1.3 C behind the
  truth in the simulator (MAE 0.10 -> 0.83 C), i.e. more under-warning. The
  weighting keeps tracking (MAE 0.27 C). The real bias must be measured
  (limit 9).
- A minute without an observation: time update only. The variance grows by
  gamma^2, and `core_var` shows the growing uncertainty. No observation for
  `CORE_STALE_MS` = 10 min -> log `core stale` (no contract field yet).
- Model fixed points: HR 83 bpm <-> 37.1 C, HR 120 <-> 38.0 C, HR 140 <-> 38.6 C.
- PSI uses `core`. The **risk rule uses `core + max(sqrt(core_var), 0.1 C)`**
  (in mode 0 also for danger), so uncertainty pushes toward warning, not away
  from it.

---

## 5. PSI (`physio.cpp`)

Moran DS, Shitzer A, Pandolf KB (1998) "A physiological strain index to
evaluate heat stress." Am J Physiol 275:R129-R134.
doi:10.1152/ajpregu.1998.275.1.R129.

`PSI = 5 (Tc - Tc0)/(39.5 - Tc0) + 5 (HR - HR0)/(180 - HR0)`, clamped to 0..10.

- `Tc0` = 37.1 C (the ECTemp start value) [est]. `HR0` = the profile's
  `hr_rest` (default 70 until the hub sends `profile`) [spec].
- HR = the last trusted HR, held for at most 60 s (`HR_TRUST_HOLD_MS`) [est].
  No trusted HR in the last 60 s, or the band is removed -> `psi = null`.
- Moran's scale: 0-2 none/little, 3-4 low, 5-6 moderate, 7-8 high, 9-10 very high.

---

## 6. Heat (`heat.cpp`)

### 6.1 Heat index [std]

NWS / Rothfusz regression, used exactly as published by NWS:
https://www.wpc.ncep.noaa.gov/html/heatindex_equation.shtml

1. `simple = 0.5 (T + 61 + 1.2 (T - 68) + 0.094 RH)` (T in F).
2. If `(simple + T)/2 < 80 F`, use `simple`.
3. Otherwise use the full regression:
   `-42.379 + 2.04901523T + 10.14333127R - 0.22475541TR - 0.00683783T^2 - 0.05481717R^2 + 0.00122874T^2R + 0.00085282TR^2 - 0.00000199T^2R^2`.
   - RH < 13 % and 80-112 F: subtract `((13-RH)/4) sqrt((17-|T-95|)/17)`.
   - RH > 85 % and 80-87 F: add `((RH-85)/10)((87-T)/5)`.

Unit test: 8 chart points within 1 F, plus all three branches.

### 6.2 Psychrometric wet bulb [paper]

Stull R (2011) "Wet-bulb temperature from relative humidity and air
temperature." J Appl Meteor Climatol 50:2267-2269. doi:10.1175/JAMC-D-11-0143.1

`Tw = T atan(0.151977 (RH + 8.313659)^0.5) + atan(T + RH) - atan(RH - 1.676331) + 0.00391838 RH^1.5 atan(0.023101 RH) - 4.686035`

RH is clamped to 5..99 % (the validity range of the fit). Test: 20 C, 50 % -> 13.7 C.

### 6.3 Natural wet bulb [paper] and the blend [est]

Bernard TE, Pourmoghani M (1999) "Prediction of workplace wet bulb global
temperature." Appl Occup Environ Hyg 14:126-134. doi:10.1080/104732299303296.
Used as given in Lemke B, Kjellstrom T (2012) "Calculating workplace WBGT
from meteorological data." Ind Health 50:267-278 (Eq. 6),
https://www.jniosh.johas.go.jp/en/indu_hel/doc/IH_50_4_267.pdf

- `Tg - Ta >= 4`: `Tnwb = Tpwb + 0.25 (Tg - Ta) + 0.1 / v^1.1 - 0.2`
- `Tg - Ta < 4` and `v > 3 m/s`: `Tnwb = Tpwb`
- otherwise: `Tnwb = Ta - (0.96 + 0.069 log10 v)(Ta - Tpwb)`

We have no anemometer. `v = WBGT_WIND_ASSUMED_MS` = 1.0 m/s [est]: the
apparent wind of a moving worker on a calm site. The published formula jumps
at `Tg - Ta = 4 C`. We blend linearly between the two branches over 3..4 C, so
WBGT has no step when a cloud passes [est, our choice]. A unit test checks that
WBGT never decreases as the globe temperature rises.

**Outdoor caveat.** Bernard's Tnwb was derived for indoor radiant heat. Lemke &
Kjellstrom (p.270) say it is not suitable for outdoor WBGT in the sun and
recommend Liljegren et al. (2008) outdoors. In full sun Tnwb can be up to
about 10 C above Tpwb at low wind, while Bernard gives +3.65 C at Tg - Ta =
14.6 C. We keep Bernard on the MCU. **Expect about +-1 C WBGT uncertainty** in
the sun. Cross-check on the PC with a Liljegren implementation fed the
converted 150 mm globe (R package HeatStress `wbgt.Liljegren`,
https://github.com/anacv/HeatStress, or the Argonne C code), or side by side
with a commercial WBGT meter on site. The simulator uses the same function as
its truth, so it cannot show this error.

### 6.4 WBGT and the Thai limits

- **Small ball -> 150 mm globe** [std, ISO 7726 forced convection; also
  Thorsson et al. 2007, Int J Climatol 27:1983, doi:10.1002/joc.1537]. The
  DS18B20 sits in a small black ball (`GLOBE_DIAMETER_M` = 0.040 m, ping-pong
  ball). A small globe has a larger convective coefficient (h ~ v^0.6 / D^0.4),
  so in the sun it reads far below the standard globe. Before Bernard and WBGT:

  ```
  Tmrt = [ (Tg+273.15)^4 + 1.1e8 v^0.6 / (0.95 D^0.4) (Tg - Ta) ]^0.25 - 273.15
  Tg150 = the globe temperature with D = 0.150 m and the same Tmrt
          (bisection between Ta and Tmrt, 32 steps)
  ```

  At sim noon (Ta 35.3 C, v 1 m/s) a 40 mm ball at 45.3 C means Tg150 =
  49.8 C: the raw ball would read WBGT about 1.7 C low. The telemetry field
  `globe` stays the **raw ball** reading; `wbgt` uses Tg150. The robot does the
  same (`heat.h: globeStdFromSmallC`).
- **Settling.** The ball needs 10-15 min to warm from indoor temperature.
  For `GLOBE_SETTLE_MS` = 15 min after boot or after the globe reconnects the
  device logs `wbgt settling` (WBGT may read low). No contract field yet.
- Outdoor WBGT [std, ISO 7243]: `0.7 Tnwb + 0.2 Tg150 + 0.1 Ta`.
- `wbgt_src`: `local` (own SHT31 + globe), `site` (any part from the robot's
  site env), `none`.
- Limits [std, Thai Ministerial Regulation on heat, light and noise, B.E. 2559 /
  2016, Royal Gazette 133/91ก/48, 17 Oct 2016]: light work 34 C, moderate
  32 C, heavy 30 C. Rest uses the light limit. While act_lvl is unknown (no
  IMU), we use the moderate limit (32 C) [est].
- **Instantaneous vs legal.** The `wbgt` risk reason compares the current WBGT
  with the limit: an **early warning**, not a legal finding. The regulation
  (art. 1) defines the heat level as the WBGT averaged over the 2 hours of
  normal work with the highest WBGT, and the work class by metabolic rate
  (light <= 200, moderate 200-350, heavy > 350 kcal/h; nailing = moderate,
  large-hammer pounding = heavy). The armband also keeps a rolling 2-h mean of
  1-min WBGT means (`WBGT_LEGAL_WINDOW_MIN` = 120, needs >= 90 % of the 2 h)
  and the 2-h mean work class (hub profile `work`, else the mean act_lvl with
  rest counted as light; the ENMO -> kcal/h mapping is [est]). It logs
  `legal wbgt: 2-h mean ... exceeds the ... limit` on each change. No contract
  field yet.
- Not done: the shade/indoor formula of art. 1(1), `0.7 Tnwb + 0.3 Tg`. Under
  a hot roof (Tg > Ta, no sun) the outdoor formula reads 0.1 (Tg - Ta) low. It
  needs a shade/indoor flag from the hub or site, which the contract does not
  have.

---

## 7. Site environment fusion (`ArmbandApp::fuseEnv`)

From DATA-CONTRACT: "use site env only for fields its own sensors do not
have, and only if ts is less than 120 s old."

- Freshness: received less than 120 s ago (device clock) **and**, when both
  clocks are synced, `|epoch_now - ts| < 120 s`.
- An armband with an SHT31 never takes the site `amb`/`rh`. An armband with a
  globe never takes the site `globe`.
- When the armband has neither part, it uses the site `wbgt` and `hi` as sent.
- Otherwise WBGT is computed locally from the mix.

---

## 8. Risk (`risk.cpp`)

Each reason gives a raw level (0 ok, 1 caution, 2 warning, 3 danger). The raw
risk is the maximum over all reasons. `why` lists every reason at the current
level.

| reason (`why`) | caution | warning | danger | status |
|---|---|---|---|---|
| `psi` | >= 3 | >= 5 | >= 7 | [spec], Moran bands |
| `core` | >= 37.8 C | >= 38.0 C | >= 38.5 C | [spec]; caution and warning on `core + max(sqrt(core_var), 0.1)`, danger on the danger core (mode 1: the higher of the filter and its `g` >= 1 twin until a `g` < 1 is established, section 4.1, round 4) or on the same upper value (mode 0, `RISK_CORE_DANGER_ON_UPPER`); no danger from `core` after re-wear until the first accepted HR minute (round 4); 38.0/38.5 follow the ACGIH heat-stress TLV core limits for unacclimatized / acclimatized workers |
| `hr` | - | - | trusted HR > 180 - age sustained 3 min | [std] ACGIH TLV physiological limit "sustained (several minutes) HR > 180 - age", as reproduced in NIOSH Pub. 2016-106 (https://www.cdc.gov/niosh/docs/2016-106/) |
| `wbgt` | > limit - 2 C | > limit | - | [spec]; instantaneous = early warning (section 6.4) |
| `wbgt` (workload rule) | - | 1-h TWA WBGT > NIOSH REL(1-h TWA M) | - | [std] NIOSH Pub. 2016-106: REL = 56.7 - 11.5 log10(M), M in W (1-h TWA), WBGT as 1-h TWA; `RISK_WORKLOAD_RULE` |
| `hi` | >= 33 C | >= 42 C | - | [std] Thai Meteorological Department bands: caution 27.0-32.9, warning 33.0-41.9, danger 42.0-51.9, extreme >= 52 C (https://www.thaipbs.or.th/news/content/504055). Our "caution" = TMD warning, our "warning" = TMD danger |
| `skin` | - | >= 37.0 C while not resting | - | [spec] |
| `sun` | hot-sun minutes >= caution limit (moderate work: 30) | >= warning limit (moderate: 45) = go to the shade | - | [est] section 16 (light sensor only) |

- **HR sustained** [est window]: the limit is `180 - age` (age from the hub
  profile, default 35 -> 145 bpm). Trusted HR is sparse in heavy work, so the
  run is counted over trusted samples: it starts at a trusted value at or
  above the limit, breaks at a trusted value below it or after 5 min with no
  trusted HR, and counts as sustained after 3 min **and** at least 30 trusted
  high seconds in the last 5 min. (The old rule, 0.9 x (208 - 0.7 age), was
  20 bpm more lenient at age 35 and broke after a 60 s gap.)
- The `wbgt` reason does not depend on HR: heavy act_lvl lowers the limit to
  30 C, so heavy work above 30 C WBGT is a warning at once.
- **Workload rule** (`RISK_WORKLOAD_RULE` 1) [std]: NIOSH's recommended
  exposure limit for acclimatized workers, REL [C-WBGT] = 56.7 - 11.5 log10(M [W]),
  with WBGT and metabolic rate as 1-hour time-weighted averages (NIOSH (2016)
  Criteria for a Recommended Standard: Occupational Exposure to Heat and Hot
  Environments, DHHS (NIOSH) Pub. 2016-106). The band keeps a 60-minute ring of
  1-min means: WBGT, and M from act_lvl (section 4.1, x 1.8 m2, the NIOSH /
  ISO standard worker; unknown act_lvl = moderate). Above the REL (with >= 20
  min of WBGT data in the hour) the `wbgt` reason is at least warning; the edge
  is logged (`workload: 1-h WBGT ...`). Values: rest 117 W -> 32.9 C, light
  180 W -> 30.8 C, moderate 297 W -> 28.3 C, heavy 414 W -> 26.6 C.
  `RISK_WL_USE_RAL` 1 uses the stricter RAL for unacclimatized workers
  (59.9 - 14.1 log10 M); the profile has no acclimatization field yet. The
  rule uses no HR and no core model, so it also covers the time the band is
  removed (body reasons off) and the first minutes after it is put back on.
  The why list has no own code for it; it reuses `wbgt` (DATA-CONTRACT v1).
  It is a second, independent line of defence: on the held-out profiles the
  estimator alone warned 2 of 40 episodes 5.5-5.9 min after onset (both
  while the band was off), the rule closes that gap (section 13).
  **When it was fixed (review SCI-12):** `RISK_WORKLOAD_RULE` 1 became the
  default on 2026-12-15 **after** the first held-out run (round 1) had shown
  those two late warnings, so the round-1 "test" profiles no longer judge it
  untouched. Round 2 checks it on a fresh held-out set (`test2`: 7 new
  profiles, seeds 3-6), run once after the configuration was frozen
  (section 13).
- `RISK_BODY_REASONS` 0 switches off `psi`, `core`, `hr` and `skin` (evaluation
  only: the "environment rules alone" row of section 13).
- The NWS heat index assumes shade; NWS notes full sun can raise it by up to
  15 F (8 C). A sunlit SHT31 also reads high (limit 10).
- **Removed** band: body reasons (`psi`, `core`, `hr`, `skin`) are ignored. Only
  environment reasons count. **On the removed edge** (round 3, review
  REG-REMOVED) the body reasons are cleared from the latched `why` at once and
  the level drops at once to the environment-only level (a `risk_change`
  event), without the 120 s down-hysteresis; round 2 kept e.g. "danger, why
  core" for 120 s after the band came off. Putting the band back on starts the
  normal 30 s up-hysteresis. **Round 4 (review FW-REMOVED-CORE):** while
  removed `core` and `core_var` are sent as null (the band has no body
  information); on the worn edge the core variance is widened to the prior
  and the `core` reason is held below danger until the first accepted HR
  minute (or 10 worn minutes without one; section 4.1). Unit tests:
  `test_risk_removed_drops_body_reasons_at_once`,
  `test_armband_app_removed_drops_body_reasons`.
- **Hysteresis** [spec]: the level rises only after a higher raw level has held
  for 30 s. It falls only after the raw level has stayed below the current
  level for 120 s. It then falls to the highest raw level seen during those
  120 s, not straight to ok.
- A `risk_change` event carries `detail` = `"psi X core Y why a,b"`.

**Alerts** (`AlertPolicy`, `VibeRunner`) [spec]:

| level | pattern | repeat |
|---|---|---|
| caution | 1 x 200 ms | once on entry |
| warning | 2 x 300 ms | every 5 min |
| danger | 3 x 600 ms | every 60 s; every 180 s while cooling or resting |

The gap between pulses is 250 ms. There is no vibration while the band is
removed. A hub `vibrate` command plays its pattern at once and logs a
`vibrate` event.

---

## 9. Wear state (`wear_state.cpp`) [est]

- `removed` needs **positive evidence**, because "removed" switches off every
  body reason and all vibration. All three:
  1. PPG off-skin for `OFFSKIN_REMOVED_MS` = 10 s;
  2. the IMU still for `REMOVED_STILL_S` = 10 s (section 3: SD of `|a|` <
     10 mg and ENMO < 5 mg); no IMU or a stale IMU = unknown = never removed;
  3. a skin cue: the skin sensor **falls** >= 0.5 C/min since contact was lost
     (window 10-30 s), **or** the air is clearly cooler than the worn skin
     (`amb <= skin_at_contact_loss - 2 C`) and `skin - amb < 2 C`.

  In hot air (air >= skin - 2 C) the skin test is "unknown", never "removed".
  A loose or sweaty band on a working arm in the hottest hour therefore stays
  worn: hr is null (off skin) but core, psi and the environment reasons keep
  working and danger still vibrates. Cost: a band laid down in hot air with no
  skin cue is not detected as removed (fail safe). Sim scenario `loose_band`
  (PPG contact lost 13:00-13:10 during heavy work in the sun) checks this.
- `worn` again: on skin for 5 s -> `worn` event. The state shows `worn` for the
  first 30 s of data after boot or after being put on. Fall events are gated
  for 20 s after `worn` and 30 s after boot (section 3, fall gate).
- `resting`: worn and the rest detector is active. Otherwise `working`.
- While removed, telemetry sends `hr`, `skin`, `act`, `psi`, `core` and
  `core_var` as null (round 4: `core` / `core_var` were sent from the
  filter's prediction before), and act_lvl keeps the last value seen on the
  arm. Rest and fall events are suppressed. After `worn` the core reason
  cannot reach danger until the first accepted HR minute (section 4.1).

---

## 10. Robot (`robot_app.cpp`)

Modes: `idle -> going -> cooling -> returning -> idle`.

- `cool {target, on:true}` while idle -> `going`. While going or cooling with
  a different target -> retarget (`going`). The same target is ignored.
- `cool` with `on:true` needs `target` = a string of 1-23 chars (`DEV_ID_MAX` - 1).
  A missing, empty, non-string or longer target is rejected by the parser and
  logged (`bad cmd cool: cool on:true needs a string "target" of 1-23 chars`);
  the robot does not move. (Before, an empty target sent the robot to nobody and
  a long one was cut, i.e. a wrong worker.) `on:false` needs no target.
- `going` -> `cooling` after `ROBOT_TRAVEL_MS` = 45 s [spec], until real
  navigation exists (`RobotNavHook`).
- `cool {on:false}` -> `returning`, then `idle` after `ROBOT_RETURN_MS` = 30 s.
  `off` while idle is ignored (and logged).
- Fan at `ROBOT_FAN_COOL_PCT` = 100 % only while cooling. Each mode change sends
  a `robot_mode` event. Telemetry is sent every 2 s.

---

## 11. Simulator model (`lib/sim/`) - NOT the firmware equations

**The simulator is documented in docs/SIMULATOR.md**: the default body is
JOS-3 with our HR layer (`--body jos3`), the robot's cooling (fan by default),
the options (`--met-scale`, `--met-shift`, `--site-env`, ...) and its
validation. This section keeps only what docs/SIMULATOR.md refers to: the
weather, sensors and scenarios shared by both bodies, and the old first-order
body (`--body simple`), which section 12 and the out-of-family check of section
13 use. All numbers here are **[est]**, tuned only to give plausible curves.

- **Weather** (`sim_weather.cpp`): a pure function of (seed, local time).
  Anchors: 08:00 29.5 C / 72 %, 12:00 35.3 C / 52 %, 14:00 36.0 C / 48 %, plus
  smooth value noise. Globe excess in the sun = `14.6 sin(pi (h - 6.6)/11.3)^0.8 x cloud`.
- **Globe sensors**: the worker's body sees the radiant load at once. The
  weather's 150 mm globe defines the mean radiant temperature at a fixed
  0.5 m/s (docs/SIMULATOR.md 3.2); it does not change with `--wind`. The small
  ball (armband and robot) moves with a 4 min time constant toward the ISO
  7726 equilibrium of a `GLOBE_DIAMETER_M` ball for that MRT at the air speed
  at the ball (`--wind`, or `--fan-speed` on a cooled worker's arm): at noon
  and 0.5 m/s the 40 mm ball reads 45.5 C for a 49.6 C 150 mm globe. (The old
  factor 0.93 misread Lemke & Kjellstrom's "< 7 % low", which is 7 % of Tg in
  C, not of the excess.) The ball starts at an indoor 27 C, so the boot
  warm-up is exercised.
- **Core temperature** (`--body simple` only): first order (tau 25 min) toward
  `Tc_ss = 36.9 + M[work] + K[work] max(WBGT - 25, 0) - C (cooling)`.
  M = {0.10, 0.35, 0.55, 0.75}, K = {0.03, 0.06, 0.09, 0.12} for rest/light/moderate/heavy.
  `C` = `--cooling-effect`, default **0.2 C**: an assumption for fan/air cooling.
  Fans at about 36 C only delayed HR and core rises in resting young men
  (Ravanelli et al., JAMA 2015;313:724), with no benefit or more strain in
  other trials. Use larger values only for a stated method (cold towels, ice).
  `--cooling-rest` models forced rest in the shade while cooled (work = rest).
- **Heart rate** (`--body simple` only): `HRrest + W_eff + k_HR (Tc - 37) - 4 C (cooling) + OU noise`
  (SD about 2 bpm, tau 120 s). `W_eff` follows the work bursts (rise tau 25 s,
  fall tau 40 s). Reference person: HRrest 68 (`--hr-rest`), k_HR 33 bpm/C.
- **Virtual person** (`--person random`, one per `--seed`; this paragraph is the
  `--body simple` draw, JOS-3: docs/SIMULATOR.md section 1): HRrest 55-85,
  k_HR 25-40 bpm/C, work HR offsets x0.6-1.4, M and K x0.7-1.3. The reference
  person puts the steady (HR, core) pairs almost on the ECTemp curve, which
  makes its core error near-circular; the random persons do not.
- **Skin** (`--body simple` only): first order (tau 4 min) toward
  `33.2 + 0.30 (Ta - 30) + 0.07 (Tg - Ta) + 0.45 (Tc - 37) - sweat[work] - 1.5 C (cooling)`.
- **SHT31 on the armband**: +0.15 C in shade, +0.35 C in sun, plus
  `--amb-bias` C in the sun (an unshielded SHT31 on a TPU band against hot
  skin can read 2-4 C high). RH is corrected so the vapour pressure is kept.
- **PPG**: a 100 Hz pulse shape (systolic Gaussian + 0.32 diastolic at about
  +0.24 s; `--diastolic R,S` = R x systolic at +S s) at the
  true HR, with respiratory sinus arrhythmia (up to 3.5 %, less at high HR)
  and 1 % random IBI jitter. AC is 0.3-1.0 % of DC (higher with warm skin),
  plus respiration baseline wander, slow DC drift and noise. The motion
  artifact is `0.004 x DC` per g of low-passed arm acceleration. The signal is
  averaged 4:1 to 25 Hz (like the MAX30102 sample averaging) into a 32-sample
  FIFO. Off the arm, IR drops to about 700 counts (ambient only).
- **IMU**: arm swing (pendulum, 0.18 m) + body bounce at 2x the swing
  frequency, in work bursts and pauses. Quantised to the MPU6050 LSB.
  `--acc-offset X,Y,Z` (g) and `--acc-gain G` add the calibration error of an
  uncalibrated MPU6050.
- **Scenarios** (the JOS-3 `full_shift` schedule differs: docs/SIMULATOR.md
  section 8):
  - `full_shift`: heavy work in the sun; hammering 10:00-10:20; rests at
    09:00, 10:40 and lunch 12:00; band removed 09:40-09:50.
  - `shade_light`: light shade work; a fall at 10:15:00, then lying still.
  - `rest`: sitting in the shade.
  - `artifact`: moderate shade work with 60 s hammer bursts every 4 min.
  - `removed`: band off 10:00-15:00 past each hour (elapsed time).
  - `loose_band`: `full_shift` plus PPG contact lost 13:00-13:10 while the
    band stays on the working arm (skin sensor halfway to the air). Must not
    give `removed`.
- `--truth` adds `"_truth":{"hr","core","skin",...}` to each armband telemetry
  line (for validation only, never in real firmware; keys: docs/SIMULATOR.md
  section 1).

---

## 12. Validation on the simulator

**Historical:** ECTemp (`CORE_EST_MODE` 0) on the old simple body
(`--body simple`). The default estimator and its validation on the JOS-3 body
are in section 13.

**The simulator numbers are a plumbing test, not an accuracy claim.** Quote
Buller's published accuracy (RMSE about 0.3 C, LoA +-0.63 C, section 4) as the
expected core accuracy.

Run: `program.exe --scenario <s> --speed 0 --duration-min 240 --truth`, 08:00-12:00
(re-run 2026-12-15 after the review fixes).

| scenario | trusted-HR fraction | mean abs(hr - true) when hr_ok | core MAE (max) |
|---|---|---|---|
| full_shift (seeds 1/2/3) | 0.158 / 0.161 / 0.160 | 0.63 / 0.61 / 0.61 bpm | 0.28 / 0.25 / 0.26 C (0.56 / 0.52 / 0.52) |
| shade_light | 0.999 | 0.52 bpm | 0.13 C (0.20) |
| rest | 1.000 | 0.60 bpm | 0.23 C (rest underestimate, see limits) |
| artifact | 0.186 | 0.67 bpm | 0.06 C (0.18) |
| removed | 0.914 | 0.52 bpm | 0.12 C (0.16) |

The full_shift core error rose from about 0.1 C because a minute with few
trusted seconds now has less weight (section 4).

**24 random persons** (`--person random --seed 1..24`, full_shift): core MAE
median 0.30 C, 90th percentile 0.57 C, worst 0.65 C; worst single error
0.86 C; mean bias -0.22 C (ECTemp reads low for people with a low resting HR
or a flat HR-core slope).

full_shift seed 1: caution 08:00:32, warning 08:29:18, danger 10:37:30;
removed 09:40:13, worn 09:50:06. The trusted-HR fraction is 0.018 during the
10:00-10:20 hammering. `loose_band` 12:30-13:30: no `removed` event, state
working/resting only. `removed`: removed 08:10:13, worn 08:15:06, removed
09:10:13. `--acc-offset 0.05,0.05,0.08 --acc-gain 1.03`: the same rest events
as without offset (act 0.002 g in the 09:00 break). `--amb-bias 3`: heat index
+4 C (41.6 -> 45.6 C at 11:00), WBGT -0.1 C (the RH correction and the small
Ta weight cancel).

Cooling (piped `cooling on` 11:00-11:30, start 10:30): default effect 0.2 C
lowers the true core at 11:30 from 38.51 to 38.38 C and the risk stays at
warning; `--cooling-effect 1.0` (the old model) gives 37.84 C; `--cooling-rest`
gives 37.28 C and the risk falls to caution. The cooling benefit is an
assumption until it is measured (limit 11).

---

## 13. Validation on the JOS-3 simulator

**This is simulation, not people.** JOS-3 (Takahashi Y et al. (2021)
"Thermoregulation model JOS-3 with new open source code." Energy Build
231:110575, doi:10.1016/j.enbuild.2020.110575; docs/SIMULATOR.md) is a model.
**The core errors below are in-model agreement, not accuracy (review
SCI-01).** The constants were fitted on JOS-3 bodies; the HR normalisation
(HR / hr_rest) matches the simulator's HR layer by construction (HR = cardiac
output / stroke volume, stroke volume set from hr_rest); and the band's
metabolic rate is right by construction, because the firmware and the
simulator use the same act_lvl -> ISO 8996 class mapping (docs/SIMULATOR.md
3.5). A held-out JOS-3 body therefore tests the logic and the fit to other
bodies of the same model family, not the model. The **out-of-family check**
(a structurally different body, another true metabolic rate, other clothing
and wind) is part of every validation round (robustness, below). Expect larger
errors on workers (limit 13).

**Harness.** `firmware/tools/eval/core_eval.py` (Python stdlib). It builds one
simulator exe per variant with compile flags into a scratch folder (never into
`.pio/build/native`), runs each variant over body profiles x scenarios x seeds
(`--speed 0 --truth`, 08:00-17:00), and scores the telemetry against
`_truth.core`. The fit of section 4.1 is `tune_core.py` on the calibration runs.

```
python core_eval.py build --out <scratch>                         # 5 variant exes
python core_eval.py run   --out <scratch> --set calib             # 110 runs per variant
python core_eval.py run   --out <scratch> --set test              # 70 runs per variant
python core_eval.py run   --out <scratch> --set test2             # 140 runs (seeds 3-6)
python core_eval.py run   --out <scratch> --set test3             # 120 runs (round 3, once)
python core_eval.py run   --out <scratch> --set random --variants a,d   # 24 random bodies
python core_eval.py run   --out <scratch> --set test --cond site  # robustness conditions
python core_eval.py table --out <scratch> --set test2 --clusters
python core_eval.py run   --out <scratch> --variants d --set calib --keep-runs
python core_eval.py run   --out <scratch> --variants d --set calib --cond simple --keep-runs  # (and met_lo, met_hi, met_up)
python tune_core.py --runs <scratch>/runs/d --robust <scratch>/runs/d_simple,...  # the [fit] / [tune] constants of 4.1
```

**Population.** Body profiles (`--sex --age --height --weight --fat
--hr-rest`) in three sets. Only `calib` was used to fit or tune anything.

| set | profiles (sex age, height m / weight kg / fat %, hr_rest bpm) |
|---|---|
| calibration | C1 m32 1.70/65/18 68; C2 m24 1.75/70/12 52; C3 f45 1.52/50/30 76; C4 m25 1.85/95/22 64; C5 f55 1.58/70/38 82; C6 m28 1.60/52/12 70; C7 m20 1.78/68/15 88; C8 f62 1.60/65/35 74; **C9 m57 1.68/70/24 70; C10 m64 1.70/68/22 66; C11 f68 1.56/60/36 78** (round 2) |
| test (round-1 held-out) | T1 m45 1.68/82/28 84; T2 m58 1.65/68/24 72; T3 f22 1.62/54/22 58; T4 m38 1.72/75/20 60; T5 m40 1.70/100/33 78; T6 f33 1.65/62/27 66; T7 m60 1.75/72/18 56 |
| test2 (fresh held-out, round 2) | U1 m63 1.66/74/26 68; U2 f66 1.55/58/34 76; U3 m70 1.68/66/24 62; U4 f27 1.60/72/35 80; U5 m50 1.80/88/25 58; U6 m19 1.65/55/10 64; U7 f42 1.70/64/26 70 |
| test3 (fresh held-out, round 3) | group `jos3`: V1 f59 1.62/68/33 72; V2 m67 1.72/80/27 64; V3 m35 1.76/78/19 50; V4 f24 1.68/60/24 86; V5 m46 1.64/90/34 76; V6 f51 1.58/52/28 66; V7 m30 1.90/85/16 62 (seeds 7, 8); group `simple`: `--body simple --person random` with S1 29 y (seeds 11, 12), S2 47 y (13, 14), S3 63 y (15, 16) |
| random | `--person random`, one JOS-3 body per seed 1-24 (age 20-60 y) |

Scenarios `full_shift`, `artifact`, `shade_light`, `rest`, `removed`
(docs/SIMULATOR.md), 540 min each; seeds 1 and 2 (calib, test), 3-6 (test2);
`test3` adds `loose_band` (6 scenarios: 7 x 6 x 2 = 84 JOS-3 runs plus
3 x 6 x 2 = 36 simple-body runs).
The simulator sends the profile (hr_rest, age) to the firmware at start, as
the hub does.

**Rounds and what was fixed when.**

- Round 1 (2026-12-15): fit on C1-C8, one held-out run on T1-T7. Afterwards
  the workload rule was switched on (section 8) because of two late warnings
  in that run, so `test` is no longer untouched.
- Round 2 (2026-12-15 evening, review F1/F2/F3/SCI-01..13): the process model
  was anchored to ISO 7933 / NIOSH, `b` is learned only in calm minutes, the
  HR-only step and `core` null were added, C9-C11 (57-68 y) joined the
  calibration set, the age term was capped, and the site-WBGT and cooling
  rules were tuned on `calib` only (4.1). The acceptance conditions (2) and
  (3) below were added before any round-2 held-out run. Then the
  configuration was **frozen**, and `test`, `test2` (once) and the robustness
  conditions were run.
- Round 3 (2026-12-16, review SCI-01-R / REG-REMOVED / BOOT-CORE): the fresh
  held-out set `test3` was **defined in `core_eval.py` before any round-3 code
  change** (new JOS-3 bodies, new seeds 7-8, `loose_band` added, and an
  out-of-family `simple` group with its own seeds). The filter got the
  saturation, the gain `g`, the divergence rule and gate widening (4.1); `KX`
  was refitted and `G_SD0` / `TSS_MAX` chosen with `tune_core.py` on the
  calibration runs only (plus the calibration runs of the `simple`, `met_lo`,
  `met_hi`, `met_up` conditions). `test` and `test2` became regression sets
  (acceptance must still hold). After the freeze, `test3` was run **once**
  (all five variants).
- Round 4 (2026-12-16, review FW-METLO / FW-SCI01 / FW-FIT-LOW / FW-ARTIFACT /
  FW-BOOT / FW-REMOVED-CORE): `test`, `test2` and `test3` are all regression
  sets now; `test3` is spent and was not run (it cannot judge round 4). The
  new constants (4.1) were chosen on `calib` only (`none`, `met_lo`,
  `met_down`, `simple`, `hrrest70`, `hrofs_m20`): first screened by replaying
  the kept calibration minutes of the round-4 code through `core_est.cpp`
  (a scratch harness, not in the repo), then run with `core_eval.py`. Two
  reference variants rebuild the round-2 and round-3 filters from today's
  code by compile flags (`r2`, `r3` in `core_eval.py`; their boot and
  re-wear are today's, so they differ slightly from the shipped round-2 /
  round-3 numbers above). New robustness conditions: `hrrest70` (the band's
  `hr_rest` is 70 for every body), `hrofs_m20` / `hrofs_m10` / `hrofs_p10` /
  `hrofs_p20` (the body's HR offset by -0.20 .. +0.20 x hr_rest), and the
  metric "missed danger minutes" (true core >= 38.5 C while risk < danger).

**Metrics** (per variant, all runs of a set): core MAE and bias against the
true core (every 2 s line). An **event** is the true core >= 38.0 C or >= 38.5 C
for >= 5 min (dips < 2 min bridged). **Delay** = onset to the first line with
risk >= warning (or = danger); 0 = already at that level at onset; none before
the event ends = **missed**. **Core rule warn+** = the delay of the `core`
reason's own raw level (`core + max(SD, 0.1) >= 38.0 C`, no hysteresis; for
(c) and (e) what that rule would have done). **False danger** = minutes per
shift at danger while the true core < 38.5 C and the true HR < 180 - age.
**False core-warning** = minutes per shift at warning or higher with `core` in
`why` while the true core < 38.0 C. **Warning+** = minutes per shift at risk
>= warning, and the parts with the true core < 38.0 C and < 37.8 C
(specificity, review SCI-07). **Clusters** = (profile, scenario) pairs with an
event: seeds of one pair share the body and the schedule, so the effective
number of independent cases is the number of clusters, not of events. With no
late case, the 95 % upper bound of the per-cluster late rate is 3 / clusters
(rule of three).

**Acceptance** (held-out): (1) every 38.5 C event gets warning+ within 5 min of
onset, none missed; (2) false danger <= 5 min per shift; (3) false
core-warning <= 15 min per shift.

**Variants** (compile flags):
(a) previous estimator: `-DCORE_EST_MODE=0 -DRISK_WORKLOAD_RULE=0` (ECTemp; danger on core + SD);
(b) new estimator: `-DCORE_EST_MODE=1 -DRISK_WORKLOAD_RULE=0`;
(c) environment rules only: `-DRISK_BODY_REASONS=0 -DRISK_WORKLOAD_RULE=0` (instantaneous WBGT limit, heat index);
(d) new estimator + workload rule: the shipped default (no flags);
(e) environment rules + workload rule, no body reasons: `-DRISK_BODY_REASONS=0 -DRISK_WORKLOAD_RULE=1` (review SCI-07: what the band does without the estimator).
(c) and (e) send the estimate as `core` but no body reason uses it, so their
MAE is that of (b).

**Fresh held-out set `test2`** (7 profiles x 5 scenarios x seeds 3-6 = 140 runs
per variant, run once after the round-2 freeze, 2026-12-16; round-2 build; the
round-3 build is in the round-3 table below):

| variant | core MAE / bias C | 38.5 C events (clusters) | 38.5 warn+ delay median / worst min | missed | > 5 min | core rule warn+ median / worst min | 38.5 danger delay median / worst min | danger missed | 38.0 C events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (b) new estimator | 0.28 / -0.20 | 72 (14) | 0.0 / 8.9 | 0 | 4 | 0.0 / 8.4 | 4.4 / 130.9 | 0 | 108 | 20.6 / 71.3 | 0 | 1.9 (38) | 6.6 (84) | 371 (96 / 59) |
| (d) new estimator + workload rule (shipped) | 0.28 / -0.20 | 72 (14) | 0.0 / 4.2 | 0 | 0 | 0.0 / 8.4 | 4.4 / 130.9 | 0 | 108 | 19.8 / 63.3 | 0 | 1.9 (38) | 6.6 (84) | 374 (96 / 59) |
| (e) WBGT / heat-index + workload rule, no body reasons | 0.28 / -0.20 | 72 (14) | 0.0 / 57.2 | 0 | 24 | 0.0 / 8.4 | - / - | 72 | 108 | 34.9 / 182.9 | 0 | 0.0 (0) | 0.0 (0) | 327 (95 / 59) |

**Round-1 held-out set `test`** (7 x 5 x 2 = 70 runs per variant, round-2 build;
round 3 below):

| variant | core MAE / bias C | 38.5 C events (clusters) | 38.5 warn+ delay median / worst min | missed | > 5 min | core rule warn+ median / worst min | 38.5 danger delay median / worst min | danger missed | 38.0 C events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (a) previous estimator | 0.65 / -0.56 | 40 (14) | 0.0 / 213.6 | 0 | 10 | 1.0 / 388.1 | 7.6 / 286.5 | 5 | 48 | 33.6 / 235.1 | 2 | 1.0 (23) | 1.4 (21) | 275 (100 / 80) |
| (b) new estimator | 0.20 / -0.10 | 40 (14) | 0.0 / 5.9 | 0 | 2 | 0.0 / 0.0 | 0.0 / 86.5 | 0 | 48 | 6.8 / 63.2 | 0 | 2.4 (32) | 8.5 (113) | 313 (102 / 80) |
| (c) WBGT / heat-index rules only | 0.20 / -0.10 | 40 (14) | 3.6 / 213.6 | 0 | 19 | 0.0 / 0.0 | - / - | 40 | 48 | 69.2 / 235.1 | 2 | 0.0 (0) | 0.0 (0) | 200 (100 / 80) |
| (d) new estimator + workload rule (shipped) | 0.20 / -0.10 | 40 (14) | 0.0 / 0.0 | 0 | 0 | 0.0 / 0.0 | 0.0 / 86.5 | 0 | 48 | 6.8 / 51.2 | 0 | 2.4 (32) | 8.5 (113) | 316 (102 / 80) |
| (e) WBGT / heat-index + workload rule, no body reasons | 0.20 / -0.10 | 40 (14) | 0.0 / 43.6 | 0 | 4 | 0.0 / 0.0 | - / - | 40 | 48 | 11.0 / 197.7 | 0 | 0.0 (0) | 0.0 (0) | 295 (100 / 80) |

**Calibration set** (11 x 5 x 2 = 110 runs per variant; the set the constants
were fitted and tuned on; round-2 build, round 3 below):

| variant | core MAE / bias C | 38.5 C events (clusters) | 38.5 warn+ delay median / worst min | missed | > 5 min | core rule warn+ median / worst min | 38.5 danger delay median / worst min | danger missed | 38.0 C events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (a) previous estimator | 0.63 / -0.47 | 60 (22) | 0.0 / 107.2 | 0 | 13 | 0.3 / 145.6 | 1.2 / 146.6 | 6 | 84 | 21.4 / 224.0 | 6 | 2.2 (46) | 6.1 (201) | 288 (87 / 72) |
| (b) new estimator | 0.22 / -0.11 | 60 (22) | 0.0 / 7.0 | 0 | 1 | 0.0 / 8.0 | 0.0 / 74.1 | 0 | 84 | 6.4 / 59.4 | 0 | 2.2 (36) | 8.1 (119) | 331 (88 / 70) |
| (c) WBGT / heat-index rules only | 0.22 / -0.11 | 60 (22) | 10.0 / 221.4 | 0 | 33 | 0.0 / 8.0 | - / - | 60 | 84 | 83.6 / 241.7 | 8 | 0.0 (0) | 0.0 (0) | 200 (84 / 70) |
| (d) new estimator + workload rule (shipped) | 0.22 / -0.11 | 60 (22) | 0.0 / 7.0 | 0 | 1 | 0.0 / 8.0 | 0.0 / 74.1 | 0 | 84 | 6.4 / 59.4 | 0 | 2.2 (36) | 8.1 (119) | 334 (88 / 70) |
| (e) WBGT / heat-index + workload rule, no body reasons | 0.22 / -0.11 | 60 (22) | 0.0 / 51.0 | 0 | 12 | 0.0 / 8.0 | - / - | 60 | 84 | 18.2 / 224.0 | 0 | 0.0 (0) | 0.0 (0) | 295 (86 / 70) |

**Round 3: before / after, shipped variant (d)** (2026-12-16; "round 2" = the
build before the round-3 changes, "round 3" = the frozen round-3 build; same
runs, same seeds; `test` and `test2` are regression sets now, `calib` is the
set everything was fitted and tuned on). Acceptance is judged on all rows,
also the robustness rows, which are not expected to pass.

| set / condition | build | core MAE / bias C | 38.5 C events | 38.5 warn+ worst min (> 5 min, missed) | 38.5 danger median / worst min (missed) | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) | acceptance |
|---|---|---|---|---|---|---|---|---|---|
| test none | round 2 | 0.20 / -0.10 | 40 | 0.0 (0 late, 0 missed) | 0.0 / 86.5 (0) | 2.4 (32) | 8.5 (113) | 316 (102 / 80) | PASS |
| test none | round 3 | 0.20 / -0.10 | 40 | 0.0 (0 late, 0 missed) | 0.0 / 71.6 (0) | 2.3 (25) | 9.2 (113) | 317 (102 / 80) | PASS |
| test simple | round 2 | 0.58 / +0.58 | 56 | 0.0 (0 late, 0 missed) | 0.0 / 0.0 (0) | 93.8 (428) | 139.2 (504) | 322 (237 / 150) | FAIL |
| test simple | round 3 | 0.33 / +0.32 | 56 | 0.0 (0 late, 0 missed) | 0.0 / 0.0 (0) | 55.0 (439) | 137.4 (504) | 323 (237 / 150) | FAIL |
| test site | round 2 | 0.22 / -0.15 | 40 | 0.0 (0 late, 0 missed) | 9.5 / 86.6 (0) | 0.2 (4) | 43.9 (405) | 453 (230 / 188) | FAIL |
| test site | round 3 | 0.18 / -0.07 | 40 | 0.0 (0 late, 0 missed) | 3.4 / 77.9 (0) | 2.1 (21) | 50.2 (405) | 453 (230 / 188) | FAIL |
| test cool | round 2 | 0.19 / -0.09 | 52 | 0.0 (0 late, 0 missed) | 0.0 / 76.6 (4) | 2.8 (29) | 16.4 (259) | 320 (111 / 87) | FAIL |
| test cool | round 3 | 0.19 / -0.11 | 52 | 0.0 (0 late, 0 missed) | 0.0 / 71.6 (4) | 1.8 (19) | 16.9 (259) | 321 (112 / 87) | FAIL |
| test site_cool | round 2 | 0.21 / -0.14 | 52 | 0.0 (0 late, 0 missed) | 4.1 / 78.9 (4) | 0.5 (13) | 38.5 (367) | 453 (235 / 196) | FAIL |
| test site_cool | round 3 | 0.18 / -0.10 | 52 | 0.0 (0 late, 0 missed) | 0.0 / 77.9 (4) | 1.0 (18) | 47.4 (356) | 453 (236 / 196) | FAIL |
| test met_lo | round 2 | 0.27 / +0.16 | 30 | 0.0 (0 late, 0 missed) | 0.0 / 55.9 (0) | 93.8 (378) | 35.5 (211) | 315 (132 / 98) | FAIL |
| test met_lo | round 3 | 0.15 / -0.05 | 30 | 0.0 (0 late, 0 missed) | 0.0 / 270.9 (2) | 16.7 (138) | 27.5 (176) | 315 (132 / 98) | FAIL |
| test met_hi | round 2 | 0.57 / -0.55 | 53 | 28.5 (8 late, 0 missed) | 0.0 / 100.4 (9) | 0.1 (1) | 3.9 (113) | 322 (79 / 44) | FAIL |
| test met_hi | round 3 | 0.39 / -0.27 | 53 | 6.4 (2 late, 0 missed) | 0.0 / 63.4 (6) | 2.2 (40) | 3.9 (113) | 325 (79 / 44) | FAIL |
| test met_up | round 2 | 0.91 / -0.90 | 58 | 18.1 (13 late, 0 missed) | 3.6 / 75.2 (14) | 0.2 (4) | 3.5 (113) | 349 (48 / 36) | FAIL |
| test met_up | round 3 | 0.62 / -0.55 | 58 | 12.3 (6 late, 0 missed) | 0.0 / 51.1 (14) | 0.9 (12) | 3.5 (113) | 351 (48 / 36) | FAIL |
| test met_down | round 2 | 0.37 / +0.30 | 6 | 0.0 (0 late, 0 missed) | 0.0 / 0.0 (0) | 116.3 (400) | 161.8 (480) | 315 (262 / 140) | FAIL |
| test met_down | round 3 | 0.16 / -0.06 | 6 | 0.0 (0 late, 0 missed) | 12.7 / 246.8 (1) | 0.4 (11) | 85.5 (461) | 313 (260 / 139) | FAIL |
| test clo_hot | round 2 | 0.88 / -0.87 | 34 | 6.7 (1 late, 0 missed) | 4.7 / 72.6 (6) | 0.0 (0) | 3.5 (96) | 323 (82 / 45) | FAIL |
| test clo_hot | round 3 | 0.64 / -0.60 | 34 | 6.7 (1 late, 0 missed) | 0.2 / 60.6 (6) | 0.2 (6) | 3.5 (96) | 323 (82 / 45) | FAIL |
| test clo_cool | round 2 | 0.23 / +0.08 | 14 | 0.0 (0 late, 0 missed) | 0.0 / 78.4 (2) | 76.3 (338) | 21.3 (173) | 311 (118 / 92) | FAIL |
| test clo_cool | round 3 | 0.17 / -0.03 | 14 | 0.0 (0 late, 0 missed) | 0.0 / 98.4 (3) | 24.7 (177) | 21.6 (173) | 312 (118 / 92) | FAIL |
| test2 none | round 2 | 0.28 / -0.20 | 72 | 4.2 (0 late, 0 missed) | 4.4 / 130.9 (0) | 1.9 (38) | 6.6 (84) | 374 (96 / 59) | PASS |
| test2 none | round 3 | 0.27 / -0.11 | 72 | 4.2 (0 late, 0 missed) | 6.9 / 76.3 (0) | 1.7 (32) | 7.5 (84) | 375 (96 / 59) | PASS |
| calib none | round 2 | 0.22 / -0.11 | 60 | 7.0 (1 late, 0 missed) | 0.0 / 74.1 (0) | 2.2 (36) | 8.1 (119) | 334 (88 / 70) | FAIL |
| calib none | round 3 | 0.22 / -0.07 | 60 | 7.0 (1 late, 0 missed) | 0.0 / 63.2 (0) | 2.2 (28) | 8.9 (119) | 334 (88 / 70) | FAIL |
| calib simple | round 2 | 0.62 / +0.62 | 88 | 0.0 (0 late, 0 missed) | 0.0 / 0.0 (0) | 75.3 (339) | 158.7 (501) | 337 (252 / 164) | FAIL |
| calib simple | round 3 | 0.36 / +0.35 | 88 | 0.0 (0 late, 0 missed) | 0.0 / 1.7 (0) | 36.6 (391) | 151.5 (501) | 337 (252 / 164) | FAIL |
| calib site | round 2 | 0.27 / -0.15 | 60 | 0.0 (0 late, 0 missed) | 3.7 / 73.3 (0) | 0.5 (30) | 34.5 (422) | 460 (201 / 163) | FAIL |
| calib site | round 3 | 0.21 / -0.04 | 60 | 0.0 (0 late, 0 missed) | 0.0 / 66.8 (0) | 6.9 (208) | 40.8 (424) | 460 (202 / 163) | FAIL |
| calib cool | round 2 | 0.21 / -0.10 | 72 | 7.0 (1 late, 0 missed) | 0.0 / 74.1 (2) | 3.2 (33) | 14.0 (209) | 338 (96 / 75) | FAIL |
| calib cool | round 3 | 0.21 / -0.07 | 72 | 7.0 (1 late, 0 missed) | 0.0 / 63.2 (2) | 2.0 (30) | 14.7 (209) | 338 (96 / 75) | FAIL |
| calib site_cool | round 2 | 0.25 / -0.13 | 72 | 0.0 (0 late, 0 missed) | 0.5 / 70.8 (2) | 0.9 (24) | 32.9 (422) | 460 (207 / 168) | FAIL |
| calib site_cool | round 3 | 0.20 / -0.05 | 72 | 0.0 (0 late, 0 missed) | 0.0 / 66.8 (2) | 5.9 (187) | 41.8 (424) | 460 (208 / 168) | FAIL |
| calib met_lo | round 2 | 0.28 / +0.16 | 42 | 0.0 (0 late, 0 missed) | 0.0 / 70.0 (0) | 81.8 (388) | 55.6 (436) | 331 (138 / 84) | FAIL |
| calib met_lo | round 3 | 0.18 / -0.02 | 42 | 0.0 (0 late, 0 missed) | 0.6 / 97.0 (0) | 18.0 (182) | 48.3 (418) | 331 (138 / 84) | FAIL |
| calib met_hi | round 2 | 0.62 / -0.59 | 90 | 20.3 (5 late, 0 missed) | 0.0 / 120.2 (22) | 0.1 (4) | 2.1 (119) | 340 (73 / 55) | FAIL |
| calib met_hi | round 3 | 0.44 / -0.32 | 90 | 6.7 (1 late, 0 missed) | 0.0 / 120.2 (14) | 2.8 (52) | 2.1 (119) | 342 (73 / 55) | FAIL |
| calib met_up | round 2 | 0.98 / -0.95 | 88 | 23.3 (12 late, 0 missed) | 0.0 / 176.9 (4) | 0.2 (4) | 1.8 (119) | 369 (40 / 32) | FAIL |
| calib met_up | round 3 | 0.73 / -0.63 | 88 | 23.3 (6 late, 0 missed) | 0.0 / 176.9 (4) | 0.9 (16) | 1.8 (119) | 371 (40 / 32) | FAIL |
| calib met_down | round 2 | 0.39 / +0.32 | 18 | 0.0 (0 late, 0 missed) | 0.0 / 8.1 (0) | 99.1 (396) | 134.6 (468) | 331 (220 / 150) | FAIL |
| calib met_down | round 3 | 0.18 / -0.01 | 18 | 0.0 (0 late, 0 missed) | 4.6 / 336.1 (0) | 1.2 (24) | 75.3 (464) | 330 (219 / 150) | FAIL |
| calib clo_hot | round 2 | 0.93 / -0.91 | 64 | 8.7 (2 late, 0 missed) | 2.7 / 165.2 (18) | 0.0 (0) | 1.5 (83) | 338 (71 / 46) | FAIL |
| calib clo_hot | round 3 | 0.72 / -0.66 | 64 | 8.7 (2 late, 0 missed) | 0.0 / 165.2 (18) | 0.4 (9) | 1.5 (83) | 338 (71 / 46) | FAIL |
| calib clo_cool | round 2 | 0.25 / +0.08 | 28 | 1.0 (0 late, 0 missed) | 0.0 / 85.0 (2) | 69.1 (338) | 44.4 (436) | 327 (129 / 81) | FAIL |
| calib clo_cool | round 3 | 0.20 / +0.01 | 28 | 1.0 (0 late, 0 missed) | 0.0 / 82.0 (2) | 23.2 (177) | 45.5 (440) | 328 (130 / 81) | FAIL |

**Fresh held-out set `test3`** (round 3, defined before any round-3 code
change, run **once** after the freeze, all variants; 120 runs per variant):

| variant | core MAE / bias C | 38.5 events (clusters) | 38.5 warn+ delay median / worst min | missed | >5 min | core rule warn median / worst min (missed) | 38.5 danger delay median / worst min | danger missed | 38.0 events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (a) previous estimator (ECTemp, weighted minutes) | 0.57 / -0.40 | 98 (31) | 0.0 / 115.0 | 0 | 16 | 0.0 / 236.5 (6) | 0.6 / 129.1 | 18 | 121 | 0.0 / 175.7 | 8 | 7.2 (366) | 18.6 (482) | 327 (128 / 100) |
| (b) new estimator | 0.26 / +0.10 | 98 (31) | 0.0 / 6.2 | 0 | 4 | 0.0 / 0.6 (0) | 0.0 / 70.1 | 0 | 121 | 0.0 / 60.5 | 0 | 10.9 (202) | 60.0 (459) | 370 (148 / 111) |
| (c) WBGT / heat-index rules only | 0.26 / +0.10 | 98 (31) | 0.0 / 180.9 | 0 | 22 | 0.0 / 0.6 (0) | - / - | 98 | 121 | 0.0 / 203.0 | 8 | 0.0 (0) | 0.0 (0) | 261 (118 / 92) |
| (d) new estimator + workload rule (shipped) | 0.26 / +0.10 | 98 (31) | 0.0 / 2.1 | 0 | 0 | 0.0 / 0.6 (0) | 0.0 / 70.1 | 0 | 121 | 0.0 / 60.5 | 0 | 10.9 (202) | 59.9 (459) | 374 (149 / 112) |
| (e) WBGT / heat-index rules + workload rule, no body reasons | 0.26 / +0.10 | 98 (31) | 0.0 / 48.1 | 0 | 6 | 0.0 / 0.6 (0) | - / - | 98 | 121 | 0.0 / 175.7 | 0 | 0.0 (0) | 0.0 (0) | 348 (134 / 102) |

Per group, (d) only:

| variant | core MAE / bias C | 38.5 events (clusters) | 38.5 warn+ delay median / worst min | missed | >5 min | core rule warn median / worst min (missed) | 38.5 danger delay median / worst min | danger missed | 38.0 events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| (d) group `jos3` (7 JOS-3 bodies, 84 runs) | 0.20 / -0.03 | 66 (21) | 0.0 / 2.1 | 0 | 0 | 0.0 / 0.6 (0) | 0.0 / 70.1 | 0 | 80 | 0.0 / 60.5 | 0 | 3.0 (32) | 23.3 (382) | 371 (110 / 78) |
| (d) group `simple` (3 x 2 simple bodies, 36 runs) | 0.40 / +0.40 | 32 (10) | 0.0 / 0.0 | 0 | 0 | 0.0 / 0.0 (0) | 0.0 / 6.1 | 0 | 41 | 0.0 / 0.0 | 0 | 29.1 (202) | 145.2 (459) | 382 (241 / 192) |

**Round-3 results** (honest summary; the review targets were false danger
<= 15 min per shift and |bias| <= 0.3 C for `simple` and `met_lo`, without
more missed dangers for `met_up` or older workers):

- **Regression sets still pass.** `test`: 40 of 40 events warned in time,
  false danger 2.3, false core-warning 9.2 min per shift (PASS); `test2`: 72 of
  72, worst 4.2 min, 1.7 / 7.5 (PASS). Danger worst delay fell (`test` 86.5 ->
  71.6 min, `test2` 130.9 -> 76.3) but the `test2` median rose 4.4 -> 6.9 min.
- **`--body simple`: improved, targets not met.** `test`: bias +0.58 -> +0.32 C
  (target 0.3: missed by 0.02), false danger 93.8 -> 55.0 min per shift (target
  15: not met), no danger missed. `calib`: +0.62 -> +0.35, 75.3 -> 36.6. `test3`
  `simple` group: +0.40 C, 29.1 min. What is left (limit 16): the floor
  `g` >= 0.8 (the simple body heats less than 0.8 x JOS-3 above the REL), the
  age term (T7 60 y: +0.77 C over all scenarios, +1.15 C in `full_shift`;
  `test3` S3 63 y +0.76 C) and HR / hr_rest for low-hr_rest bodies (`full_shift`
  T3 / T4, hr_rest 58 / 60: +0.60 / +0.56 C, against T1 / T5, hr_rest 84 / 78:
  +0.12 / +0.24 C). A candidate with no
  floor (`g` >= 0.1) reached +0.22 C and 33.1 min on `test` but missed danger in
  16 of 30 `met_lo` events, among them a 60-y body (T7) at a true 39.4 C; it
  was rejected (the floor was chosen on calibration runs by the rule in 4.1,
  after this was first seen on the `test` robustness runs).
- **`--met-scale 0.8` (`met_lo`): bias target met, false danger just above.**
  `test`: bias +0.16 -> -0.05 C, false danger 93.8 -> 16.7 min per shift
  (target 15), **2 of 30 events no longer reach danger** (T5, T6, true peaks
  38.54 / 38.61 C; round 2: none missed), and the 60-y T7 reached danger 40-48
  min (`full_shift`) and 247-271 min (`artifact`) after onset (round 2: 4 and
  55 min). Warning stayed on time for all. `calib`: 81.8 -> 18.0 min, no danger
  missed.
- **`met_up` and older workers: missed dangers not more than round 2.** `met_up` (`test`):
  danger missed 14 -> 14, late warnings 13 -> 6, bias -0.90 -> -0.55 C; `met_hi`
  9 -> 6 missed, 8 -> 2 late. Older workers (T2, T7, U1-U3) in `test` / `test2`
  and the `met_up`, `met_lo`, `met_hi`, `clo_hot`, `simple` conditions: danger
  missed never higher than round 2; worst delay lower everywhere except
  `met_lo` (above); `test` median 0 -> 9.8 min (worst 76.6 -> 71.6). The extra
  misses in `met_down` and `clo_cool` (below) were not split by age.
- **Other conditions.** `met_down`: false danger 116 -> 0.4 min per shift, but
  1 of 6 events missed danger (round 2: 0). `clo_cool`: false danger 76 -> 25,
  but 3 of 14 events missed danger (round 2: 2). `clo_hot`: bias -0.87 ->
  -0.60 C, danger missed 6 -> 6. Site env: false danger 0.2 -> 2.1 (`test`),
  0.5 -> 6.9 (`calib`) and false core-warning 44 -> 50 min per shift: the
  site WBGT is the sun's, and `g` can raise the heat load where HR is high.
  Cooling: no change that matters.
- **`test3` (fresh held-out, once).** (d) warned all 98 events of >= 38.5 C
  within 5 min (31 clusters, none late; 95 % upper bound of the late rate
  10 %), no danger missed, but **acceptance (2) and (3) fail on the whole
  set**: false danger 10.9 and false core-warning 59.9 min per shift. The
  `jos3` group alone: MAE 0.20 / bias -0.03 C, false danger 3.0 (PASS), false
  core-warning 23.3 (FAIL): almost all from V1 (59 y: 110 min per shift in
  `removed` / `shade_light`, the age ramp of 4.1 against JOS-3's step at
  60 y; the other six bodies 3-16 min). The `simple` group carries the rest
  (S3 63 y: bias +0.76 C). The environment rules with the workload rule (e)
  warned 3 of 31 clusters late and never reach danger. No round-2 build was
  run on `test3`, so it has no before / after.

**Round 4: shipped variant (d) against the round-2 and round-3 filters rebuilt
from today's code (`r2`, `r3`)** (2026-12-16; same runs, same seeds; `calib`
is the only set anything was chosen on; `test` and `test2` are regression
sets; `test3` is spent and was not run). "Missed danger min" = minutes with a
true core >= 38.5 C while the risk was below danger, summed over the set.
`test2` was run for (d) only (round 3 shipped, above: 0.27 / -0.11, warn+
worst 4.2, danger 6.9 / 76.3, false danger 1.7, false core-warning 7.5).

| set / condition | build | core MAE / bias C | 38.5 C events (clusters) | 38.5 warn+ worst min (> 5 min, missed) | 38.5 danger median / worst min (missed) | missed danger min | false danger min/shift (max) | false core-warning min/shift (max) | acceptance |
|---|---|---|---|---|---|---|---|---|---|
| test none | round 2 (r2) | 0.20 / -0.10 | 40 (14) | 0.0 (0, 0) | 0.0 / 86.5 (0) | 753 | 2.3 (30) | 8.8 (113) | PASS |
| test none | round 3 (r3) | 0.20 / -0.10 | 40 (14) | 0.0 (0, 0) | 0.0 / 71.6 (0) | 615 | 2.3 (25) | 9.4 (113) | PASS |
| test none | round 4 (d) | 0.20 / -0.12 | 40 (14) | 0.0 (0, 0) | 0.0 / 68.6 (0) | 487 | 2.5 (32) | 7.0 (113) | PASS |
| test met_lo | round 2 (r2) | 0.27 / +0.16 | 30 (7) | 0.0 (0, 0) | 0.0 / 55.9 (0) | 143 | 92.7 (371) | 35.5 (211) | FAIL |
| test met_lo | round 3 (r3) | 0.15 / -0.04 | 30 (7) | 0.0 (0, 0) | 0.0 / 270.9 (0) | 748 | 17.6 (162) | 27.6 (176) | FAIL |
| test met_lo | round 4 (d) | 0.12 / -0.05 | 30 (7) | 0.0 (0, 0) | 0.0 / 66.9 (0) | 226 | 31.8 (216) | 31.2 (220) | FAIL |
| test simple | round 2 (r2) | 0.59 / +0.58 | 56 (7) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 0 | 93.6 (428) | 139.9 (504) | FAIL |
| test simple | round 3 (r3) | 0.33 / +0.32 | 56 (7) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 3 | 55.2 (439) | 138.3 (504) | FAIL |
| test simple | round 4 (d) | 0.29 / +0.28 | 56 (7) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 0 | 72.2 (437) | 136.1 (506) | FAIL |
| test2 none | round 4 (d) | 0.27 / -0.11 | 72 (14) | 0.9 (0, 0) | 1.2 / 71.2 (0) | 1683 | 2.1 (39) | 8.0 (84) | PASS |
| calib none | round 2 (r2) | 0.22 / -0.11 | 60 (22) | 7.0 (1, 0) | 0.0 / 74.1 (0) | 859 | 2.2 (33) | 8.1 (119) | FAIL |
| calib none | round 3 (r3) | 0.22 / -0.07 | 60 (22) | 7.0 (1, 0) | 0.0 / 63.2 (0) | 587 | 2.3 (28) | 8.9 (119) | FAIL |
| calib none | round 4 (d) | 0.23 / -0.08 | 60 (22) | 3.0 (0, 0) | 0.0 / 63.2 (0) | 533 | 2.7 (35) | 8.4 (119) | PASS |
| calib met_lo | round 2 (r2) | 0.28 / +0.16 | 42 (10) | 0.0 (0, 0) | 0.0 / 70.0 (0) | 467 | 80.9 (374) | 55.5 (436) | FAIL |
| calib met_lo | round 3 (r3) | 0.18 / -0.02 | 42 (10) | 0.0 (0, 0) | 0.1 / 97.0 (0) | 1172 | 18.5 (188) | 48.3 (418) | FAIL |
| calib met_lo | round 4 (d) | 0.16 / -0.00 | 42 (10) | 0.0 (0, 0) | 0.0 / 62.0 (0) | 461 | 30.7 (274) | 53.4 (445) | FAIL |
| calib met_down | round 2 (r2) | 0.39 / +0.31 | 18 (6) | 0.0 (0, 0) | 0.0 / 9.0 (0) | 31 | 97.4 (382) | 134.1 (468) | FAIL |
| calib met_down | round 3 (r3) | 0.18 / -0.01 | 18 (6) | 0.0 (0, 0) | 4.6 / 336.1 (0) | 2503 | 1.4 (24) | 75.6 (464) | FAIL |
| calib met_down | round 4 (d) | 0.17 / +0.05 | 18 (6) | 0.0 (0, 0) | 0.0 / 81.1 (0) | 446 | 6.7 (100) | 108.0 (464) | FAIL |
| calib simple | round 2 (r2) | 0.62 / +0.62 | 88 (11) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 0 | 75.1 (338) | 159.3 (501) | FAIL |
| calib simple | round 3 (r3) | 0.37 / +0.36 | 88 (11) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 5 | 36.8 (391) | 152.3 (501) | FAIL |
| calib simple | round 4 (d) | 0.36 / +0.35 | 88 (11) | 0.0 (0, 0) | 0.0 / 0.0 (0) | 0 | 52.5 (398) | 151.9 (503) | FAIL |
| calib hrrest70 | round 2 (r2) | 0.22 / -0.11 | 60 (22) | 4.0 (0, 0) | 0.0 / 83.6 (0) | 994 | 2.0 (29) | 8.2 (104) | PASS |
| calib hrrest70 | round 3 (r3) | 0.28 / -0.03 | 60 (22) | 4.0 (0, 0) | 0.0 / 317.1 (0) | 1884 | 3.7 (78) | 8.6 (104) | PASS |
| calib hrrest70 | round 4 (d) | 0.28 / -0.03 | 60 (22) | 0.0 (0, 0) | 0.0 / 173.1 (0) | 1180 | 4.0 (76) | 8.4 (104) | PASS |
| calib hrofs_m20 | round 2 (r2) | 0.24 / -0.15 | 60 (22) | 12.0 (4, 0) | 7.8 / 88.0 (0) | 1646 | 2.2 (30) | 7.3 (88) | FAIL |
| calib hrofs_m20 | round 3 (r3) | 0.26 / -0.21 | 60 (22) | 12.0 (4, 0) | 12.3 / 139.6 (0) | 2304 | 0.9 (16) | 6.1 (88) | FAIL |
| calib hrofs_m20 | round 4 (d) | 0.27 / -0.22 | 60 (22) | 16.1 (6, 0) | 8.6 / 80.6 (0) | 1529 | 1.3 (23) | 6.1 (88) | FAIL |
| calib hrofs_m10 | round 4 (d) | 0.24 / -0.15 | 60 (22) | 9.0 (4, 0) | 2.1 / 67.2 (0) | 906 | 2.2 (28) | 7.6 (99) | FAIL |
| calib hrofs_p10 | round 4 (d) | 0.24 / -0.02 | 60 (22) | 0.0 (0, 0) | 0.0 / 59.2 (0) | 374 | 5.1 (45) | 10.0 (159) | FAIL |
| calib hrofs_p20 | round 2 (r2) | 0.22 / -0.08 | 60 (22) | 0.0 (0, 0) | 0.0 / 56.3 (0) | 427 | 2.8 (37) | 10.1 (99) | PASS |
| calib hrofs_p20 | round 3 (r3) | 0.26 / +0.05 | 60 (22) | 0.0 (0, 0) | 0.0 / 15.0 (0) | 253 | 7.8 (69) | 10.8 (99) | FAIL |
| calib hrofs_p20 | round 4 (d) | 0.26 / +0.04 | 60 (22) | 0.0 (0, 0) | 0.0 / 15.0 (0) | 232 | 7.8 (70) | 11.2 (99) | FAIL |

**Round-4 results** (honest summary):

- **The `met_lo` danger regression is fixed.** `test` `met_lo`: danger worst
  delay 270.9 -> 66.9 min, no episode missed; T5 / T6 (true peaks 38.54-38.61 C)
  reach danger at onset in every run; T7 (60 y) `artifact` danger 247 / 271 min
  after onset in round 3 -> 46 / 67 min (round-2 filter: 55 / 56 min),
  `full_shift` 33.7 / 0.1 min (round 3: 33.7 / 46.1). Missed danger minutes
  748 -> 226 (round 2: 143). `calib`: worst 97 -> 62 min, `met_down` 336 ->
  81 min (round 2: 9 min).
- **The price is false danger.** `test` `met_lo` 17.6 -> 31.8 min per shift
  (round 2: 92.7); `test` `simple` 55.2 -> 72.2 (round 2: 93.6); `calib`
  `simple` 36.8 -> 52.5, `met_down` 1.4 -> 6.7. The danger rule uses the
  `g` >= 1 twin, i.e. the JOS-3 heat response, until a `g` < 1 is
  established, and on these runs it never was (SD(`g`) stays above 0.10).
  The displayed core is not worse: `simple` bias +0.32 -> +0.28 C (`test`).
  **SCI-01-R stays open** (limit 16).
- **Regression sets still pass.** `test` none: 40 of 40 events warned in time,
  false danger 2.5, false core-warning 7.0 min per shift; `test2` none: 72 of
  72, warn+ worst 0.9 min (round 3: 4.2), danger worst 71.2 min (76.3), false
  danger 2.1 (1.7), false core-warning 8.0 (7.5). `calib` none now passes
  (the late warning, 7.0 min in round 2 / 3, is 3.0 min).
- **FIT-LOW (`hrrest70`, `hrofs_*`): no danger episode missed anywhere, but
  not always better than round 2.** `hrrest70`: danger worst 317 (round 3) ->
  173 min, missed danger minutes 1884 -> 1180; the round-2 filter (g fixed at
  1) has 84 min and 994. `hrofs_m20`: danger worst 140 -> 81 min (round 2:
  88), missed danger minutes 2304 -> 1529 (round 2: 1646), but **warning+
  came late in 3 clusters (worst 16.1 min) against 2 (12.0 min)**: three older
  bodies (C8, C10, C11) in `artifact`, 4-6 min later than round 2 / 3. A run
  with the round-3 boot SD (0.3 C) gave the round-2 / round-3 delays exactly,
  so this is the wide start SD of a band booted into work (4.1, FW-BOOT): it
  lets the first low HR minutes pull the core down. `hrofs_m10`: warn+ worst
  9.0 min (4 events late, no round-2 / round-3 run). `hrofs_p20`: false
  core-warning 11.2 (round 3: 10.8). A first round-4 build widened the start
  SD at every boot and gave 21.9 here; the wide start is now used only when
  booting into work or heat.
- **HR artifacts.** On the `hrofs_m20` `artifact` runs a build without the
  plausibility bound gave the same numbers; it was not checked separately on
  the other sets. Its effect is shown by the unit tests (156 min of doubled
  HR, a half-rate and a cadence lock: no false or missed danger).

**Results.**

- **Acceptance is met by (d)** on both held-out sets: `test2` 72 of 72 events
  of >= 38.5 C got warning+ within 5 min (worst 4.2 min), `test` 40 of 40 (all
  already at warning at onset); false danger 1.9 and 2.4 min per shift; false
  core-warning 6.6 and 8.5 min per shift. Events come in clusters: 14
  (profile, scenario) clusters per set, 28 together, none late, so the 95 %
  upper bound of the per-cluster late rate is 21 % per set and 11 % (3 / 28)
  for both. On the calibration set one of 60 events (C8, 62 y, `artifact`
  seed 2, onset 32 min after the start) warned 7.0 min after onset.
- **What the estimator adds (review SCI-07).** Without body reasons, (e)
  warned late in 24 of 72 `test2` events and in 4 of 40 `test` events: every
  one is an older worker (U1 63 y, U2 66 y, U3 70 y; T7 60 y), whose JOS-3 core
  rises early in the morning while the WBGT is still under the limits. (e)
  never reaches danger. So the estimator's value on this simulator is (1)
  **danger escalation** and (2) **warning the older workers in time**; for
  the other bodies the workload rule alone was on time in `test2`.
- **Danger is slower than in round 1.** (d) reached danger in every held-out
  event, but `test2` median 4.4 min, worst 131 min after onset; 32 of 72 events
  took > 10 min (U1 and U3 in both hot scenarios, U4-U7 in `artifact`); `test` median 0.0,
  worst 86.5 min (12 of 40 > 10 min, all `artifact` and T7). Round 1 (free
  fit, `b` learned every minute) had worst 21 min on `test`. The cause is the
  anchored model: the estimate reads low for workers over 60 (`test2` bias
  -0.32 to -0.36 C for U1-U3; the age term is capped at 0.5 C) and in the
  `artifact` scenario (bias -0.48 C `test2`, -0.29 C `test`: hammer bursts in
  the shade heat JOS-3 more than the class means predict). Warning is still on
  time because `core + SD` and the workload rule cover it.
- **Core agreement** (in-model): MAE 0.28 C / bias -0.20 C on `test2`, 0.20 /
  -0.10 C on `test`, 0.22 / -0.11 C on `calib` (round 1: 0.16 C on `test`;
  the anchoring traded a little in-model agreement for less dependence on
  JOS-3). Per scenario (`test2`): `full_shift` 0.29 C (bias -0.01), `rest` 0.14,
  `shade_light` 0.24, `removed` 0.26, `artifact` 0.48 C. Per profile: 0.12-0.16
  C for U6/U7, 0.28-0.38 C for U1-U5.
- **Specificity.** Warning or higher covers 374 min per shift on `test2` (96
  min with the true core < 38.0 C, 59 min < 37.8 C), 316 on `test`; the
  environment rules alone give 200 (c) to 327 (e) min. The core rule's own
  false warnings are 6.6-8.5 min per shift.

**Robustness and out-of-family checks** (standing checks, run every round;
`core_eval.py run --set test --cond <name>`, conditions listed at the top of
`core_eval.py`; frozen **round-2** build, 2026-12-16, kept for the (a) and (e)
rows; the round-3 (d) numbers are in the round-3 table above; `random` = 24
JOS-3 bodies, 48 clusters, not re-run in round 3):

| condition (held-out `test` profiles unless noted) | variant | core MAE / bias C | 38.5 C events | 38.5 warn+ worst min (> 5 min, missed) | 38.5 danger median / worst min (missed) | false danger min/shift (max) | false core-warning min/shift (max) | warning+ min/shift (true core < 38.0) | acceptance |
|---|---|---|---|---|---|---|---|---|---|
| none (round-2 build) | (d) | 0.20 / -0.10 | 40 | 0.0 (0, missed 0) | 0.0 / 86.5 (0) | 2.4 (32) | 8.5 (113) | 316 (102) | PASS |
| `--person random`, 24 bodies, seeds 1-24 | (a) | 0.48 / -0.33 | 72 | 103.7 (10, missed 0) | 6.5 / 253.4 (3) | 1.9 (34) | 2.7 (57) | 306 (131) | FAIL |
| `--person random`, 24 bodies, seeds 1-24 | (d) | 0.21 / -0.09 | 72 | 5.5 (1, missed 0) | 0.0 / 112.7 (0) | 2.4 (34) | 15.1 (385) | 324 (137) | FAIL |
| `--clo 0.9 --wind 0.2` (hotter) | (a) | 0.96 / -0.95 | 34 | 86.7 (8, missed 0) | 29.8 / 108.1 (6) | 0.0 (0) | 11.7 (295) | 309 (87) | FAIL |
| `--clo 0.9 --wind 0.2` (hotter) | (d) | 0.88 / -0.87 | 34 | 6.7 (1, missed 0) | 4.7 / 72.6 (6) | 0.0 (0) | 3.5 (96) | 323 (82) | FAIL |
| `--clo 0.4 --wind 1.5` (cooler) | (a) | 0.59 / -0.56 | 14 | 204.8 (4, missed 2) | 2.2 / 4.4 (12) | 6.0 (142) | 2.4 (55) | 231 (110) | FAIL |
| `--clo 0.4 --wind 1.5` (cooler) | (d) | 0.23 / +0.08 | 14 | 0.0 (0, missed 0) | 0.0 / 78.4 (2) | 76.3 (338) | 21.3 (173) | 311 (118) | FAIL |
| `--met-scale 0.8` | (d) | 0.27 / +0.16 | 30 | 0.0 (0, missed 0) | 0.0 / 55.9 (0) | 93.8 (378) | 35.5 (211) | 315 (132) | FAIL |
| `--met-scale 0.8` | (e) | 0.27 / +0.16 | 30 | 14.0 (2, missed 0) | - / - (30) | 0.0 (0) | 0.0 (0) | 296 (124) | FAIL |
| `--met-scale 1.25` | (d) | 0.57 / -0.55 | 53 | 28.5 (8, missed 0) | 0.0 / 100.4 (9) | 0.1 (1) | 3.9 (113) | 322 (79) | FAIL |
| `--met-scale 1.25` | (e) | 0.57 / -0.55 | 53 | 113.3 (21, missed 1) | - / - (53) | 0.0 (0) | 0.0 (0) | 296 (78) | FAIL |
| `--met-shift -1` (one class lower) | (d) | 0.37 / +0.30 | 6 | 0.0 (0, missed 0) | 0.0 / 0.0 (0) | 116.3 (400) | 161.8 (480) | 315 (262) | FAIL |
| `--met-shift -1` (one class lower) | (e) | 0.37 / +0.30 | 6 | 0.0 (0, missed 0) | - / - (6) | 0.0 (0) | 0.0 (0) | 295 (244) | PASS |
| `--met-shift 1` (one class higher) | (d) | 0.91 / -0.90 | 58 | 18.1 (13, missed 0) | 3.6 / 75.2 (14) | 0.2 (4) | 3.5 (113) | 349 (48) | FAIL |
| `--met-shift 1` (one class higher) | (e) | 0.91 / -0.90 | 58 | 205.8 (30, missed 0) | - / - (58) | 0.0 (0) | 0.0 (0) | 295 (46) | FAIL |
| site env: `--sensors ppg,skin,imu,amb --site-env robot` | (d) | 0.22 / -0.15 | 40 | 0.0 (0, missed 0) | 9.5 / 86.6 (0) | 0.2 (4) | 43.9 (405) | 453 (230) | FAIL |
| site env: `--sensors ppg,skin,imu,amb --site-env robot` | (e) | 0.22 / -0.15 | 40 | 0.0 (0, missed 0) | - / - (40) | 0.0 (0) | 0.0 (0) | 450 (229) | PASS |
| `--cooling-window 10:30-12:00` (fan) | (d) | 0.19 / -0.09 | 52 | 0.0 (0, missed 0) | 0.0 / 76.6 (4) | 2.8 (29) | 16.4 (259) | 320 (111) | FAIL |
| site env + cooling window | (d) | 0.21 / -0.14 | 52 | 0.0 (0, missed 0) | 4.1 / 78.9 (4) | 0.5 (13) | 38.5 (367) | 453 (235) | FAIL |
| site env + cooling window | (e) | 0.21 / -0.14 | 52 | 0.0 (0, missed 0) | - / - (52) | 0.0 (0) | 0.0 (0) | 450 (234) | PASS |
| `--body simple` (another body model) | (a) | 0.26 / -0.13 | 56 | 0.0 (0, missed 0) | 0.0 / 45.2 (12) | 9.8 (147) | 53.1 (478) | 268 (185) | FAIL |
| `--body simple` (another body model) | (d) | 0.58 / +0.58 | 56 | 0.0 (0, missed 0) | 0.0 / 0.0 (0) | 93.8 (428) | 139.2 (504) | 322 (237) | FAIL |

- **Random bodies** (ages 20-59): (d) warned 71 of 72 events in time; one
  (51 y, `artifact`) 5.5 min after onset; 48 clusters, 1 late. False
  core-warning 15.1 min per shift, almost all from two 59-y bodies in
  `shade_light` / `removed` (260-385 min each): the age ramp gives +0.4 C at
  59 y, while JOS-3 changes only at 60 y (4.1).
- **Clothing and wind** (the model has no clothing or air-speed term): hotter
  clothing in still air reads 0.87 C low (round 1: 0.77) because JOS-3 runs
  away to 40-42 C while HR is at its cap; warning stays on time except one
  event (6.7 min), danger is missed in 6 short episodes. Lighter clothing with
  more wind: bias +0.08 C (round 1 +0.16) but false danger 76 min per shift
  (round 1 87), almost all in the sunny heavy-work scenarios.
- **True metabolic rate off the class mean (review SCI-06)**, the arm motion
  unchanged: the estimate moves by 0.16-0.90 C. A lower true rate (x0.8, or one
  class lower) reads high: false danger 94-116 min per shift. A higher one
  (x1.25, or one class higher) reads low: 8 and 13 of 53 / 58 events warned
  late (worst 29 and 18 min), danger missed in 9 and 14. The environment rules
  alone (e) are worse for the higher rate (21 and 30 late). **The act_lvl ->
  M mapping is the input the estimate depends on most**; it is right by
  construction on the default simulator (limit 7).
- **Site WBGT (review F1)**, an armband without a globe (the hub's
  `--arm-no-globe` option):
  acceptance (1) and (2) hold (0 of 40 late, false danger 0.2 min per shift),
  (3) does not: false core-warning 44 min per shift. Danger is slower (median
  9.5 min). The site WBGT is the sun's, so the environment rules alone already
  give warning+ 450 min per shift. With the full heat-load excess (round 1
  rule) the calibration profiles had 100 min per shift of false danger; with
  none, danger was missed in 12 of 60 events (4.1). The real fix is a globe on
  the band, which the hub's default armband now has (`--arm-sensors
  ppg,skin,imu,amb,globe`).
- **Cooling** (fan 10:30-12:00): false danger 2.8 min per shift (with the
  4-fold variance on calibration: 10.0), false core-warning 16.4. Danger is
  not reached in 4 events that the cooling cuts short.
- **Out-of-family body (`--body simple`, review F3 / SCI-01)**: the old
  first-order body heats much less than JOS-3 in the same sun and work. (d)
  reads **0.58 C high** there (false danger 94 min per shift), while ECTemp
  (a) reads 0.13 C low; no event is warned late by either. This is the
  remaining model dependence of the heat-load prediction: it carries JOS-3's
  heat response. Round 2 reduced it (anchored steady state, `b` only in calm
  minutes); a cap on |Tc - ECTemp| was not used, because ECTemp reads 0.5-2 C
  low for fit and older JOS-3 bodies (section 4.2), which would bring back the
  late warnings of round 1. The metabolic mapping is shared with the
  simulator (4.1), so the out-of-family checks that matter most for the field
  are `met_*` and `simple`.

**Caveats.**

1. Simulation, not people (see top): in-model agreement only.
2. The HR measurement model (HR / hr_rest, linear in core and work) matches
   the simulator's HR layer by construction; real HR also depends on
   hydration, posture, emotion and drugs (beta blockers).
3. Age: four calibration profiles of 55-68 y now straddle JOS-3's step at
   60 y, but KA is fixed, not fitted (4.1), and the paper cap keeps workers
   over 60 reading 0.3-0.4 C low in JOS-3. The held-out older workers (T7,
   U1-U3) still warn in time; danger comes late for them.
4. Held-out = different bodies and seeds only. Schedules, weather and motion
   are those the constants were fitted on (see the robustness runs for
   clothing, wind, metabolic rate, site WBGT, cooling and another body).
   Acclimatization is not modelled by the simulator.
5. The metabolic rate comes from act_lvl class means, and the simulator uses
   the same means (by construction right; robustness `met_*` breaks it). Real
   upper-arm ENMO may put work in the wrong class (limit 7).
6. Trusted HR in the simulator is only about 1 bpm below the true HR; the
   pause-HR bias on a real arm may be larger (limit 9).
7. Independent HR model: the simulator's HR is cardiac output / stroke volume
   from JOS-3, so it shares JOS-3's thermal state. An independent HR
   generator (e.g. from the heart-rate reserve, %HRR = %VO2R) was suggested in
   the review and is not done.

---

## 14. Known limits

1. **Upper-arm PPG.** The perfusion index is lower than at the fingertip, and
   hammering makes most beats unusable (hr_ok fraction about 0.02 in the sim).
   Core then runs on the time update only (`core stale` after 10 min). Expect
   a large `core_var` during long heavy work. A diastolic peak at about half
   the IBI cannot be told from a doubled HR by timing (section 2). Round 4:
   the core filter rejects an HR minute far from the HR it expects (a doubled
   HR, a half-rate lock, a cadence lock far below; section 4.1). A cadence or
   motion lock within about 0.77-1.4 x the expected HR in heavy work (0.5-1.9 x
   at rest) passes and moves the core.
2. **The core estimate is a model.** Mode 1 (section 4.1) predicts core from
   act_lvl and WBGT and corrects it with HR. Without HR it is only as good as
   the work class (limit 7) and the WBGT (limits 3-4). Unlike Givoni &
   Goldman's model it has no clothing term, no air-speed term and no
   evaporative limit: clothing, wind on the worker, hydration,
   acclimatization, illness and drugs are not inputs, and the point where heat
   becomes uncompensable is not modelled (section 13: other clothing and wind,
   a true metabolic rate off the class mean, or another body model move the
   bias by up to 0.9 C in round 2 and up to 0.6-0.8 C in round 3). ECTemp (mode
   0) is a population HR model (published RMSE 0.30 C, LoA +-0.63 C) that reads
   low for low resting HR, fit and older workers (JOS-3: bias -0.47 to -0.56 C,
   section 13).
3. **WBGT without wind, Bernard outdoors.** v = 1 m/s is assumed; real wind
   lowers Tnwb and the globe reading. Bernard's Tnwb is an indoor method;
   expect about +-1 C WBGT in the sun (section 6.3).
4. **Small globe.** Converted to the 150 mm globe with ISO 7726 at the assumed
   1 m/s (section 6.4). A wrong wind or diameter makes the conversion wrong;
   check against a 150 mm globe or a WBGT meter once. The ball responds faster
   than the ~20 min of the 150 mm globe, and WBGT is "settling" for 15 min
   after boot.
5. **Skin is not core.** `skin` is only a "hot skin while working" flag; it is
   never used as core temperature.
6. **25 Hz IMU.** The 21 Hz DLPF is point-sampled at 25 Hz (Nyquist 12.5 Hz),
   so 12.5-21 Hz vibration aliases into ENMO, and impacts shorter than 40 ms
   can be missed or under-read, so a fall can go undetected. `IMU_DLPF_CFG 5`
   (10 Hz) gives cleaner ENMO but smaller impact peaks. The rate is fixed by
   hal.h; the real fix is a 100 Hz FIFO read with the fall detector at 100 Hz
   (needs a hal change). Validate the fall detector with drop tests.
7. **ENMO cut-points on the upper arm.** 0.02/0.07/0.20 g are wrist/hip-style
   values. Real upper-arm ENMO for "heavy" work may be lower. The simulator's
   heavy work was tuned to give ENMO about 0.25 g, so the sim agrees with the
   thresholds by construction. The core estimate depends on this mapping more
   than on anything else: one class off moves it by 0.3-0.9 C (section 13,
   `met_*`). Calibrate act_lvl against measured work (e.g. heart-rate reserve
   or task observation) on real workers.
8. **Heat index has no hysteresis.** Near 42 C (warning) it can flip between
   warning and caution. The 120 s down-hysteresis of the risk engine damps
   this, but the `why` list can still change.
9. **Pause-HR bias** (both core filters). Trusted upper-arm HR comes from pauses, when
   HR is already falling (fast vagal recovery within 30 s; Imai et al. 1994,
   JACC 24:1529, doi:10.1016/0735-1097(94)90150-3). A 5-10 bpm bias would put
   core 0.15-0.3 C low. The size is an estimate: measure trusted armband HR
   against a chest strap (e.g. Polar H10) during work-pause cycles, then tune
   `ECT_MIN_TRUSTED_S` / `ECT_FULL_TRUSTED_S`.
10. **SHT31 on the band.** Unshielded on a TPU band against 35-36 C skin in the
    sun it can read 2-4 C high: heat index then reads high (+4 C for +3 C in
    the sim). Vent or shield it on the outer face, or prefer the shaded robot
    SHT31 for Ta/RH (an armband without SHT31 takes the site values). Check
    against a shaded reference thermometer.
11. **Cooling effect.** The robot's benefit is not known. In the JOS-3
    simulator it is not a set number: the robot's fan raises the air speed at
    the worker (2.5 m/s), and JOS-3's convection and sweat evaporation give the
    effect (about -0.5 C of true core after 30 min of moderate work in the noon
    sun, docs/SIMULATOR.md 9.3). A canopy (`--robot-shade`, off by default: the
    robot being built has only a fan) lowers the mean radiant temperature by
    at most 18 K; mist cools the air. Only the old `--body simple` uses a fixed
    0.2 C. The firmware assumes no benefit (section 4.1: cooling raises the
    process variance so HR leads). Measure skin, HR and pill core with and
    without the robot.
12. **Contract gaps.** Settling, core stale, the legal 2-h WBGT flag and the
    shade/indoor formula have no field in DATA-CONTRACT v1; they are logged
    (`# ...` lines) or not done. The NIOSH workload rule reuses the `wbgt`
    reason (no own `why` code); `workload: ...` and `fall ignored: ...` are log
    lines only. The profile has no acclimatization field, so the workload rule
    always uses the REL (acclimatized), not the stricter RAL.
13. **Core constants come from the simulator.** The [fit] and [tune] values of
    section 4.1 (D0, KX, tau, the HR model, SITE_KX_FRAC, Q_COOL, TSS_MAX,
    the g prior) describe JOS-3 bodies, not people; KA and the age cap stand for JOS-3's one-step
    age change. The validation (section 13) is in-model agreement; the
    out-of-family runs show how far it moves under another body model. Before
    field use, refit them the same way (`tune_core.py`) on real data:
    ingestible-pill core, chest-strap HR and the band's own act_lvl and WBGT,
    from at least 10 workers including several over 60, then check the
    acceptance on held-out workers. Until then, treat `core` as a heat-strain
    index, not a measured temperature.
14. **Alarm load.** With the new estimate and the workload rule, warning or
    higher covers about 316-375 of 540 simulated minutes on a hot day
    (section 13, rounds 2 and 3; `test3` 374; the environment rules alone
    give 200-348).
    On a real site this may cause alarm fatigue; check it with workers and
    supervisors, and use the vibration repeat intervals (section 8) to limit
    it.
15. **Site WBGT on the band.** An armband without a globe (the hub's
    `--arm-no-globe` option) runs on the robot's WBGT, measured in the sun. A worker in the shade
    then has a too-high WBGT: the environment rules warn most of the day, and
    the core rule gives about 44 false core-warning minutes per shift (section
    13) even with only a quarter of the heat-load excess applied. A globe on
    the band (the hub's default armband, `--arm-sensors ppg,skin,imu,amb,globe`)
    removes this.
16. **What the heat-response gain cannot fix (round 3, round 4).** `g` corrects how
    strongly the heat load above the REL heats the body, and only while HR is
    trusted. It does not correct (a) the HR measurement model, which divides
    HR by `hr_rest`: a body whose HR rises by a fixed number of beats (the
    `simple` body, and possibly real people) reads high when `hr_rest` is low
    (`test` T3 / T4, hr_rest 58 / 60: +0.56 to +0.60 C in `full_shift`, against
    +0.12 to +0.24 C for hr_rest 78-84); (b) the age term, a JOS-3 artefact
    (4.1): a 60-y-old on the `simple` body reads +0.5 to +1.15 C high (T7);
    (c) the rest-level offset in minutes without excess (`rest` scenario
    +0.25 C on the `simple` body); (d) a body that heats less than 0.8 x the
    JOS-3 rate (the floor of `g`, chosen for danger safety). And because `g`
    follows HR, a pause-HR bias (limit 9) now also lowers `g`, so a real arm
    could read low in the heat; measure it before field use. Until `g` is
    learned, `core_var` carries the unlearned heat response (SD up to about
    1 C in heavy heat without HR), so `core + SD` (caution, warning) fires
    early in that phase. **Round 4:** HR level alone cannot tell a body that
    heats less (the `simple` body, `--met-scale 0.8`) from a body whose HR
    reads low (a wrong `hr_rest`, a negative offset not yet learned, an older
    body's blunted HR): both give a lasting negative innovation in the heat.
    Round 4 chose danger safety: `g` < 1 needs 30 hot HR minutes and never
    above 55 y, `Tc` follows a low HR at the floor only partly, and danger
    uses a `g` >= 1 twin. The price (section 13, round 4): false danger under
    `met_lo` and on the `simple` body is higher than in round 3, and (d) still
    misreads a wrong `hr_rest` (`hrrest70`: danger up to 2.9 h late on one
    body; the round-2 filter, `g` fixed, 1.4 h). The age term (b) now starts at
    58 y (a 59-y-old +0.25 C, was +0.4 C) but is still a JOS-3 fit: a 63-y-old
    on the `simple` body still reads about +0.5 C high. A real `hr_rest` (set
    at rest, by the profile) and a real core reference are needed; the
    `simple` body result is not a pass (SCI-01-R stays open).

---

## 15. Demo mode and the band's buzzer, button and OLED (2026-12-16)

Firmware notes for the `demo` / `scn` / `fall` commands (DATA-CONTRACT.md).

- **Virtual worker** (`virtual_worker.cpp`) [est, demo only]: the simulator's
  `--body simple` model, same constants (`simple_body.h`, shared with
  `lib/sim/sim_world.cpp`, so the sim output is unchanged). Core tends to
  `36.9 + M[work] + K[work] * max(WBGT - 25, 0) - cooling`; the core time
  constant is 60 s in demo (the sim's 25 min is too slow for a 15-min demo).
  HR = `hr_rest` + work term (0/12/22/30 bpm, 25 s up / 40 s down) +
  `ectempHrModel(core) - ectempHrModel(37)` - 4 bpm while cooled, capped at
  the Tanaka HRmax. Skin = the simulator's skin formula, 60 s lag. Inputs:
  the band's work level (or the `profile` `work` override), its own `amb` /
  `rh` (else 30 C / 60 %), WBGT if known (else outdoor WBGT with globe = air
  + 1 C).
- **Scenarios**: `fever` +1.0 C core; `dehydrated` +0.3 C core and +20 bpm;
  `heatstroke` core toward 40.5 C with a 20 s time constant. Measured on the
  PC (test_core, band with IMU only): `fever` + `work:"heavy"` reaches
  `caution` 53 s after the commands; `heatstroke` reaches `danger` 41 s after
  the command (30 s of that is the normal `RISK_ESCALATE_MS` hold).
- **What is replaced**: `hr` only when there is no PPG, `skin` only when there
  is no skin sensor, `core` always (the Kalman steps once a minute; it keeps
  running on real data and is never fed virtual HR). Virtual values go
  through the normal PSI, risk engine and alert policy. The wear tracker
  keeps the real skin, so demo never changes `state`. Demo off or its
  `ttl_s` timeout resets the risk engine and alert policy (`risk_change` to
  `ok`, `detail` `demo off`).
- **Buzzer** (`hal::IBuzzer`, LEDC square wave): the fall flow's beeps first;
  else the same on/off pattern as the risk vibration at `BUZZER_FREQ_HZ`
  2.7 kHz (`BUZZER_RISK_ALERTS` 1; the expansion-board build has no motor).
  The `vibrate` event is sent when a motor or a buzzer played the pattern.
- **Button** (`hal::IButton`, debounced, active low): read every loop pass;
  edges, short and long press are timed by `FallFlow`. Kit build (XIAO S3,
  `-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1`): buzzer A3 = GPIO4 and button D1 =
  GPIO2 are the `armband_s3` / `bringup_s3` defaults (WIRING.md).
  PC simulator: a virtual button (`lib/sim` `SimButton`) pressed by the
  simulated worker 2 s after a fall stage starts, band on and not lying after
  the scheduled fall: a short press in `check` / `countdown` (false alarm while
  working -> `fall_cancel` `button`), a 3.5 s hold in `help`. Never in the
  `check` / `countdown` of a flow that started while the worker lay after the
  fall (so `shade_light` still shows check -> countdown -> help, then
  `help_clear` `button` once the worker is up), and never for a hub `fall`
  `test` (src `demo`: the hub clears it).
- **OLED** (`hal::IDisplay`, SSD1306 128x64 as 16 x 8 text): the app
  composes the page every 250 ms (`DISPLAY_PERIOD_MS`) and writes at most one
  changed row per loop pass (about 4 ms of I2C), so the 25 Hz IMU read is
  not held up. Normal page: dev id + risk, core (`SIM` when virtual), HR
  (`SIM`), PSI + work level, `DEMO m:ss` + scenarios. Fall flow page: big
  `FALL? n` / `OK? n` / `HELP!`, what to do, dev id + risk.

---

## 16. Sun exposure (`sun_exposure.cpp`, Grove Light Sensor v1.2) [est] (2026-12-16)

**Why.** On the XIAO expansion board the band has no globe (the DS18B20 pin D3 is
the buzzer, `PIN_ONEWIRE -1`), so it cannot measure radiant heat. The DHT20 gives air
temperature and RH, and the heat index from them is defined for shade: NWS says the
value "can be increased by up to 15°F" in direct sunlight
(https://www.weather.gov/ama/heatindex). The light sensor adds the one thing the band
cannot see: whether this worker is in the sun, and for how long.

**The sensor** (Seeed wiki, https://wiki.seeedstudio.com/Grove-Light_Sensor/): v1.2
uses an LS06-S light sensor with an LM358 op-amp buffer; 3-5 V, 0.5-3 mA, response
20-30 ms, peak 540 nm. The wiki says the output is only a trend of the light, not a
lux value; no calibration is given. On the band's 3V3 the LM358 output cannot reach the
rail: the bench test (16 Dec 2026) read 550-2,180 mV, so direct sun saturates it [est].
It tells sun from shade, minutes in sun, whether a shade break happened, passing
clouds. It cannot give lux or W/m2, WBGT, or radiant heat in the shade (hot metal
roof, hot ground); a sleeve over it reads as shade; an arm turned away reads lower; a
bright lamp indoors can read as sun (the heat-index gate below limits that).

**Rule** (once a second from `ArmbandApp::tick`, pure logic, unit-tested):

1. Light = median of the last `SUN_MEDIAN_S` = 9 one-second readings (mean of 4 ADC
   samples each). Bright when the median >= `SUN_MV_ON` 1,900 mV; a bright second stays
   bright down to `SUN_MV_OFF` 1,700 mV [tune on site]. The median ignores the arm
   swinging out of the sun for a second or two.
2. Each minute: **sun** when >= 50 % of its read seconds are bright, **shade** when
   <= 20 %, else mixed. A minute with < 30 worn seconds with a reading is skipped
   (band off: nothing counts, nothing resets).
3. **Hot** = the minute's mean heat index >= `SUN_HOT_HI_C` 33 C (our `hi` caution, the
   start of the Thai Meteorological Department warning band, section 8). No heat index
   at all (no air sensor and no site env) counts as hot: safety first.
4. Sun + hot: `sun_min` + 1. Shade: shade streak + 1; `SUN_RESET_SHADE_MIN` = 15 shade
   minutes in a row = a break: `sun_min` = 0 (`sun_reset` event). Mixed, or sun that is
   not hot: the shade streak restarts, `sun_min` is kept.
5. Level from `sun_min` against the limits for the current work level (act_lvl, or the
   hub profile's `work`; unknown = moderate, as for the WBGT limit):

| work level | caution at | warning (go to the shade) at |
|---|---|---|
| rest / light | 45 min | 60 min |
| moderate (or unknown) | 30 min | 45 min |
| heavy | 15 min | 30 min |
| heavy, heat index >= 42 C | 10 min | 20 min |

   At a heat index >= `SUN_EXTREME_HI_C` 42 C (TMD danger band) every row moves one
   step stricter (light uses the moderate row, moderate the heavy row).

**Where the numbers come from.** All minute limits are [est]: shaped on the 75 / 50 / 25 %
work-per-hour steps of the ACGIH TLV and NIOSH work-rest regimens (NIOSH Pub.
2016-106; the ACGIH table itself is copyrighted and not reproduced, and its WBGT values
need a globe), with a 15-minute break = 25 % of an hour. They are meant as an early,
simple prompt, not a legal finding (the legal rule is the 2-h WBGT, section 6.4). Tune
them on site.

**Not done on purpose:** adding NWS's "+8 C in full sun" to `hi`. The DHT20 on the band
already reads high in the sun (section 14, limit 10): that would count the sun twice.

**Output.** Risk reason `sun` (environment, at most warning; never danger), with the
usual 30 s up / 120 s down hysteresis and the warning alert (motor + buzzer every 5 min).
Telemetry `light` (median mV), `sun` (bright now), `sun_min`, `sun_lim` (the warning limit
now in force, so `sun_lim - sun_min` = minutes left); `sensors.light`. Events
`sun_break` (`sun 45 min hi 38.2 moderate`, once per sun streak) and `sun_reset`
(`shade 15 min after sun 47 min`). OLED row 6: `Sun  12/45 min`, at warning
`SHADE 15 MIN NOW`. Dashboard (WBGT tile): `in sun now · hot sun 32/45 min · 13 min left`,
`shade break soon` at caution, `go to the shade 15 min now` at the limit. The hub shows the heat advisory (shade, rest, water) and never sends
the robot for `sun` alone: its fan cannot shade the worker.

**Calibrate on site** (`bringup_s3` with the WIRING.md flags prints `LIGHT GPIO1 ... mV`):
read direct sun, outdoor shade and indoors; set `-DSUN_MV_ON` halfway between shade and
sun and `-DSUN_MV_OFF` about 200 mV lower. If the shade also reads the maximum, put a
diffuser over the sensor (a layer of white PTFE tape or a milky cap): it lowers the
level and widens the angle. Mount it on the outer face of the band, facing out / up,
never under a sleeve.

**Simulator.** Opt-in: `--sensors ppg,skin,imu,amb,globe,light` (the default sensor set
has no light sensor, so earlier validation runs are unchanged). `SimLight`: in the sun
400 + 3,500 x solar shape x cloud mV, capped at 2,180; one second in four the arm faces
away (shade value); shade 250 + 900 x solar shape; noise +-30 mV; hash-based, so it never
draws from the world's random sequence.

**Tests** (`test/test_core`): `test_sun_limits_table`,
`test_sun_counts_warns_and_resets_after_shade`, `test_sun_hot_gate_mixed_and_removed`,
`test_armband_app_sun_exposure_break` (whole path: reason, events, telemetry, OLED),
`test_armband_app_no_light_sensor_nulls`; pin map `test/test_pins`
`test_kit_light_and_motor_together`.

## 17. Posture calibration (`calib.cpp`, `armband_calib.cpp`) [est] (2026-12-17)

**Why.** At a demo the presenter puts the band on and says "stand", "sit", "lie"; from
then on the band reports the wearer's posture. A worker found lying after an impact is
the strongest hint that a fall was real. One accelerometer on the upper arm cannot see
the trunk, so the band does not guess a posture from fixed angles: it learns THIS
wearer's arm orientation in each posture and reports which one the arm is in now.

**Geometry.** Standing with relaxed arms the upper arm hangs (gravity along the arm).
Sitting with the hands on the thighs or a desk the upper arm leans forward, typically
25-45 deg from the stand direction. Lying, the upper arm is roughly horizontal (60-90 deg
from stand, also rotated). These are separate directions on the unit sphere, so
"nearest calibrated direction" works when the wearer keeps the arm the way it was
calibrated. It cannot tell standing from sitting with the arms in the same place (arms
hanging beside a stool); the band then says `stand`, honestly.

**Capture** (`PoseCapture`, `cmd calib stand|sit|lie` or the button wizard):

1. `CAL_POSE_MS` 5 s of the 25 Hz IMU samples, after `ACC_OFFSET_*` / `ACC_GAIN_*`
   (the same correction as `motion.h`).
2. Refused as `moving` when the SD of |a| over the 5 s > `CAL_STILL_SD_G` 0.05 g
   (a still person: 0.005-0.02 g; walking 0.15-0.3 g) or when a 1-s mean points more
   than `CAL_STILL_DEG` 10 deg away from the 5-s mean (a slow turn keeps |a| = 1 g).
   `bad g` when the mean |a| is outside 0.75..1.25 g (wrong range, broken axis);
   `no imu` with fewer than 80 % of the expected samples.
3. Else the unit mean vector is that posture's reference, stored with the epoch time.
   A second posture closer than `CAL_POSE_SEP_WARN_DEG` 12 deg to another is kept but
   the event says `close to <pose> N deg` (posture may mix them up).

**Tracking** (`PoseTracker`, every IMU sample + once a second):

- Gravity = 1st-order low-pass of the samples, tau `POSE_LPF_TAU_MS` 1 s (walking
  swings average out; the arm's own direction stays).
- Once a second: angle to every stored reference; the nearest within
  `POSE_MATCH_MAX_DEG` 35 deg is the candidate, else `unknown` (arm overhead, reaching).
- Hysteresis: leaving the current posture needs another one `POSE_HYST_DEG` 5 deg
  closer than it, or the current one 5 deg beyond the 35 deg limit. A new candidate must
  hold `POSE_HOLD_MS` 2 s. So an arm halfway between stand and sit never flickers, and a
  1-s reach does not change the posture.
- `tilt` = angle between the low-passed gravity and the stand reference, whole degrees,
  changed only when it moves more than `TILT_DEADBAND_DEG` 3 deg.
- `pose` / `tilt` are `null` while nothing is calibrated, while `removed`, and when the
  IMU is missing or stopped (no sample for `IMU_STALE_MS` 1 s; the filter restarts when it comes back).

**Built-in references (kit band, 2026-12-17).** The kit envs (`armband_kit`, `bringup_kit`)
build with `POSE_DEFAULT_REFS=1`: while no stand / sit / lie is stored, the tracker uses
`POSE_DEFAULT_VEC` (`calib.h`), the references of the kit band arm-fab0 from its wizard
(hub telemetry `acc` during the three 5-s captures), with the same rule as above:

| posture | unit gravity vector (x, y, z), sensor axes | angle from stand |
|---|---|---|
| stand (arms relaxed, the upper arm hangs) | -0.075, 0.995, 0.068 | 0 |
| sit (hands on the thighs) | -0.321, 0.884, 0.340 | 22 deg |
| lie (on the back, the upper arm level) | -0.992, 0.020, 0.127 | 84 deg |

So without a calibration: the nearest of these within 35 deg is the posture (in practice
tilt under ~11 deg = stand, ~11-57 deg toward the sit direction = sit, toward the lie
direction = lie, the arm raised forward or overhead = `unknown`), and `tilt` and `carry`
(section 18) use the built-in stand. Any stored pose turns all three off: a wearer's own
calibration is used alone (a partial one gives only the poses captured). `calib clear`
brings them back; `calib show` logs them. They fit the kit band worn as arm-fab0 was (the
LIS3DHTR y axis up the arm); another arm, a flipped band or another housing can read sit
as unknown or lie wrong, so calibrate the wearer for a demo. Other envs: 0 (unchanged).

**Quick calibrations** (same command, other `pose` values):

| item | capture | result |
|---|---|---|
| `rest_hr` | 60 s sitting still, trusted HR seconds only | median becomes `hr_rest` (as the hub's `profile`); needs >= 15 trusted s and 30..120 bpm. A later hub `profile` `hr_rest` wins; `clear` resets only a calibrated value. |
| `shade` | 5 s median light mV | stored |
| `sun` | 5 s median light mV (sun, or a lamp / phone torch on the sensor indoors) | with shade: the sun timer's thresholds become on = shade + 60 % of the gap, off = shade + 40 % (section 16); refused when < `CAL_SUN_MIN_GAP_MV` 200 mV from shade |

`sun_min` still counts only hot minutes (heat index >= 33 C, section 16): an indoor
lamp makes `sun` true, it does not make the minutes count in an air-conditioned room.

**Storage.** One blob (magic `SFC1`, version 1, CRC32, 112 bytes) under key `cal` in
`hal::IStore`: ESP32 `Preferences` namespace `safeflow_cal` (`drv::NvsStore`), simulator
RAM or `--cal-file`. A damaged or other-layout blob is ignored and logged, never half
used. No store, or a failed write: the event ends in ` unsaved` and the values are used
until reboot.

**Start without a PC: button hold 6 s.** The button already has short press (alarm OK /
fall cancel), double click (SOS: FallFlow raises help on the 2nd release within 600 ms)
and hold 3 s (clear help). Any multi-click would raise SOS on the way, so the only free
gesture is a longer hold. The wizard starts after a `CAL_HOLD_MS` 6 s hold that began
with no fall flow running, no alarm that a click would OK, the band worn and an IMU.
From 3 s the OLED shows `CAL? 3` ("keep holding"); releasing earlier does nothing (a
hold in state None is a no-op for FallFlow). A hold that begins in `help` clears help at
3 s as before and never starts the wizard. During a capture or the wizard a 3 s hold
stops it (`wizard abort button`).

**Wizard** (`calib wizard` or the hold): stand, sit, lie in a row. Each step: the OLED
shows `STAND? 6` + an instruction for `CAL_WIZ_PREP_MS` 6 s (time to take the posture),
then the 5 s capture (`STAND 5`, "hold still 5 s"); a failed step is retried
`CAL_WIZ_RETRIES` 2 times. Motor + buzzer: 1 pulse at a capture start, 2 short at a
wizard prompt and at ok, 3 short when the wizard is done, 1 long low tone at a failure. A fall flow, `removed` or `cancel` aborts it; the fall page always
wins over the calibration page.

**Fall hint, not a detector.** At every `fall` event the band logs
`fall pose <pose> tilt <deg> (hint only)`. FallFlow, risk and the alerts are unchanged.

**Simulator.** The simulated arm leans 35 deg forward while resting (`sitFlex_`, ramped
with tau 1.5 s), hangs while working, and lies at (0.15, 0.10, 0.983) after a fall.
`sim_main` pre-calibrates the band with `SimWorld::poseVector` (`--no-calib` to start
empty, `--cal-file PATH` to keep the store across runs). `full_shift` 4 h: stand while
working, sit while resting, lie after the fall, `null` while removed; 8 changes, no
flicker.

**Tests** (`test/test_calib`, 20): built-in references (real arm-fab0 samples: stand,
sit, lie, arm forward = unknown; a stored pose turns them off), command parsing, capture ok / moving (shake and slow
turn) / bad g / no data, classify with noise + unknown, hysteresis + hold + tilt
deadband, blob round trip + damage, app events / telemetry / status / OLED, fail
moving / busy / no imu, persistence across a reboot + clear, unsaved, `pose` null when
removed, shade / sun thresholds, rest_hr, the button wizard, hold blocked during an
alarm / in help, fall aborts, fall pose hint, the simulated worker's posture.


## 18. Work task: hammer and carry (`work_task.cpp`, `armband_work.cpp`) [est] (2026-12-17)

**Why.** The team's task tree (section 1, `task`) knows still / walking / fast and reads
hammering as `walking` (`test_safeflow`). A construction demo wants "hammering" and
"carrying a box". No open model fits a single upper-arm accelerometer at 25 Hz for these
two: the public construction IMU set VTT-ConIot (CC-BY 4.0, an upper-arm sensor among
three) has painting, cleaning, hands-up, floor work, cart pushing and walking but no
hammering or box carrying; HARNet (OxWearables, self-supervised on wrist data) needs
labelled data from our placement and is too large for the band. So: two explainable rules
now, and a recording mode to tune them on the real band.

**Physics that drives the features.** An arm swing about the shoulder is mostly
tangential acceleration: |a| hardly changes (sqrt(1 + a_t^2)), the direction does. So the
rules use the 3-axis vector, not |a|, for the arm, and |a| only for the body's bounce
(steps). Hammer impacts last ~10-40 ms; sampled at 25 Hz they alternate in size from strike
to strike, which makes the autocorrelation peak at twice the strike period. The rhythm
search therefore takes the shortest lag that is a local peak within 60 % of the best one.

**Features** (4 s window = 100 samples, every 1 s; samples after `ACC_OFFSET` / `ACC_GAIN`):

| feature | meaning |
|---|---|
| `range` | p90 - p10 of \|a\| (g): body bounce |
| `jerk` | mean \|a[i] - a[i-1]\| of the vector (g per 40 ms) |
| `dyn` | RMS of a - window mean (vector, g) |
| `step` | autocorrelation peak of \|a\| at lags 7..25 (3.6..1.0 Hz) and its frequency |
| `arm` | the same on the vector a - mean: the arm's own rhythm |
| `swing` | RMS angle of the 200 ms smoothed direction to the window mean (deg) |
| `tilt` | window mean direction vs the calibrated stand reference (deg; none without it) |
| `gait` | ac(2T) - ac(T) of the vector, T = the \|a\| step lag (0 without a step rhythm >= 0.20) |
| `moving` | from the tag position (`cmd pos`): 1 moved, 0 stayed, -1 unknown |

**Rules.** `hammer` = arm rhythm >= 0.35 at 1.6-3.6 Hz, `dyn` >= 0.30 g, `jerk` >= 0.15 g,
`gait` < 0.40 and `moving` not 1.
`carry` = step rhythm >= 0.30 at 1.4-2.6 Hz, 0.12 <= `range` < 0.9 g, `swing` <= 12 deg,
`jerk` < 0.15 g and `tilt` 15-75 deg (needs a stand reference: the calibrated one, or on
the kit band the built-in one while no pose is calibrated, section 17). Reported
after 2 windows in a row (2 s), dropped after 3 windows without it. While `carry`, `pose`
reports `stand` instead of `sit` (the arm is held like sitting, but the wearer walks).

**Checked on** (`test/test_work_task`): synthetic upper-arm motion (pendulum model as the
simulator, 60 s each): still, walking, brisk walking, sitting and jogging never trigger;
hammering with and without visible impacts, and carrying, are found in all windows after
the 2-s hold; carrying without a stand calibration is never reported. Simulator: hammer
found in 98-99 % of the hammering windows of `artifact` and `full_shift`, no false hammer or
carry in 31,189 windows of light / moderate / heavy work and rest; the whole band in
`full_shift` reports `hammer` in 412 of 420 telemetry messages of the 10:00 hammering.

| synthetic (60 s) | range g | jerk g | dyn g | arm ac @ Hz | swing deg | result |
|---|---|---|---|---|---|---|
| walking | 0.29 | 0.057 | 0.14 | 0.30 @ 1.8 | 4.3 | none |
| brisk walking | 0.57 | 0.115 | 0.24 | 0.63 @ 2.0 | 4.7 | none |
| hammering | 0.68 | 0.486 | 0.76 | 0.68 @ 2.0 | 20.1 | hammer |
| hammering, no impact seen | 0.56 | 0.214 | 0.42 | 0.84 @ 2.0 | 14.1 | hammer |
| carrying (arm 31 deg forward) | 0.37 | 0.068 | 0.15 | 0.83 @ 1.8 | 2.1 | carry |
| jogging | 1.28 | 0.383 | 0.62 | 0.81 @ 1.4 | 14.4 | none (arm rate < 1.6 Hz) |

**Hammer vs walking / running (2026-12-17).** On the band, walking and running read as
hammer: fast steps put the step bounce and the heel strikes inside the strike band, and
the arm vector's rhythm is then the step rate. Two vetoes on the hammer rule:

- *gait index* (IMU only). Walking and running swing the arm once per stride (two steps);
  the body bounces once per step; a hammer swing and its jolt share one period. With T =
  the \|a\| step lag, `gait` = ac(2T) - ac(T) of the vector: the arm is out of phase after
  one step and back in phase after two, so walking / running give 0.5-0.6 and hammering
  -0.2..0 (synthetic). `gait` >= `WT_GAIT_MAX` (0.40) = never hammer. It cannot see steps
  with little arm swing (brisk walking 0.16, fast heavy steps -0.05): the arm's own swing
  is a pendulum near its natural rate, whose tangential and gravity parts nearly cancel.
- *tag position*. `hub/tools/ble_range.py --mqtt` sends each band its BLE distance to the
  laptop pole once a second (`cmd pos`, `d` in m). `PosMotion` keeps the last 10 s; the
  wearer is `moving` when the medians of 3 consecutive distances spread >= `POS_MOVE_M`
  (1.5 m) in `POS_WIN_MS` (10 s): one outlier cannot do it, standing still with +-0.8 m
  BLE noise does not. No `cmd pos` for `POS_STALE_MS` (4 s) = unknown, and the IMU rules
  alone decide. One pole sees only the distance: walking around it at the same radius looks
  still, and a wearer hammering while the BLE reading jumps by more than 1.5 m (a body in
  the way) loses the hammer for those windows. Telemetry carries only `pos_moving`, never
  the distance (privacy rule).

| synthetic (60 s), raw windows | arm ac @ Hz | gait | IMU rules before | now | tag moving |
|---|---|---|---|---|---|
| walking | 0.30 @ 1.8 | 0.62 | none | none | none |
| brisk walking | 0.63 @ 2.0 | 0.16 | none | none | none |
| jogging | 0.81 @ 1.4 | 0.52 | none | none | none |
| running, 1.7 strides / s | 0.79 @ 1.7 | 0.57 | hammer 57 / 57 | none | none |
| fast heavy steps, little swing | 0.70 @ 2.2 | -0.05 | hammer 57 / 57 | hammer 57 / 57 | none |
| hammering | 0.68 @ 2.0 | -0.19 | hammer | hammer | (not moving) |
| hammering, no impact seen | 0.84 @ 2.0 | -0.11 | hammer | hammer | (not moving) |

The motions are a pendulum model, not people: check `gait` and `m` in the `# wt` lines of
an `imu_rec` recording (walking, running, hammering) before trusting the 0.40 threshold.

**Known limits.** Every threshold is an estimate from a model, not from people: record
first. The band must be on the hammer arm (the holding arm barely moves). Fast steps with
little arm swing still read as hammer without a tag position (above); walking with the
hands in front (phone) can read as carry; standing still holding a box reads as `sit` with no task (no steps). Lifting
itself (floor to table) is not detected: one upper-arm sensor cannot see the trunk bend.
Display only: risk, alerts, the work level and the fall flow are unchanged.

**Tuning with recordings** (`imu_rec`, DATA-CONTRACT.md). With the hub off the port:
`python tools\imu_record.py --serial COM8 --plan still:20,walk:40,carry:40,hammer:60`
records labelled 25 Hz samples and the band's per-window features to `hub\data\imu\`
(git-ignored) and prints, per label, how the band judged the windows and the feature
medians. Move the `WT_*` thresholds (`-DWT_HAM_JERK_G=...` per env or in `work_task.h`)
between the medians of the labels that must be told apart, then re-check. The lines go to
USB Serial only, never MQTT, and recording stops by itself (`ttl_s`, default 600 s).

**Output.** Telemetry `work_task` (`hammer` / `carry` / null), OLED activity row tag
`HAM` / `BOX` (before the posture tag), a log line at each change
(`work_task hammer (arm 0.68 @ 2.0 Hz, jerk 0.49 g, swing 20 deg)`).
