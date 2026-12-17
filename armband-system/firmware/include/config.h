// config.h - every tunable of the armband + robot firmware, in one place.
//
// Shared by all PlatformIO envs (native simulator, ESP32 armband, ESP32 robot).
// No Arduino includes here. Every value is wrapped in #ifndef so an env can
// override it with a build flag, e.g.  build_flags = -DTELEMETRY_PERIOD_MS=5000
//
// Sources and reasoning for every algorithm constant: docs/ALGORITHMS.md.
#pragma once

// ============================================================================
// Identity
// ============================================================================
#ifndef FW_VERSION
#define FW_VERSION "0.1.0"
#endif
#ifndef TOPIC_ROOT
#define TOPIC_ROOT "safedor/v1"
#endif
#ifndef CONTRACT_VERSION
#define CONTRACT_VERSION 1
#endif

// ============================================================================
// Scheduling (ms)
// ============================================================================
#ifndef TELEMETRY_PERIOD_MS
#define TELEMETRY_PERIOD_MS 2000UL       // armband + robot telemetry
#endif
#ifndef STATUS_PERIOD_MS
#define STATUS_PERIOD_MS 30000UL         // status (retained on MQTT)
#endif
#ifndef IMU_PERIOD_MS
#define IMU_PERIOD_MS 40UL               // MPU6050 read rate = PPG rate (25 Hz)
#endif
#ifndef SKIN_PERIOD_MS
#define SKIN_PERIOD_MS 1000UL            // MAX30205 read
#endif
#ifndef AMB_PERIOD_MS
#define AMB_PERIOD_MS 2000UL             // SHT31 read
#endif
#ifndef GLOBE_PERIOD_MS
#define GLOBE_PERIOD_MS 2000UL           // DS18B20 conversion request (12-bit: 750 ms)
#endif
#ifndef LOGIC_PERIOD_MS
#define LOGIC_PERIOD_MS 1000UL           // state, risk, alerts
#endif
#ifndef ECTEMP_STEP_MS
#define ECTEMP_STEP_MS 60000UL           // ECTemp Kalman step (Buller 2013 uses 1 min)
#endif
#ifndef SENSOR_STALE_MS
#define SENSOR_STALE_MS 10000UL          // a slow sensor value older than this -> null
#endif
#ifndef SITE_ENV_MAX_AGE_MS
#define SITE_ENV_MAX_AGE_MS 120000UL     // site env older than this is ignored
#endif
#ifndef PPG_STALE_MS
#define PPG_STALE_MS 2000UL              // no PPG sample this long -> hr null, hr_ok false
#endif
#ifndef IMU_STALE_MS
#define IMU_STALE_MS 1000UL              // no IMU sample this long -> act null (motion reset)
#endif
#ifndef SENSOR_RETRY_MS
#define SENSOR_RETRY_MS 5000UL           // while a fast sensor is stale, retry its begin() this often
#endif

// ============================================================================
// PPG heart rate (MAX30102, IR channel, 25 samples/s)
// ============================================================================
#ifndef PPG_FS_HZ
#define PPG_FS_HZ 25
#endif
#ifndef PPG_DC_TAU_S
#define PPG_DC_TAU_S 1.0f                // DC tracker (EMA) time constant
#endif
#ifndef PPG_HP_HZ
#define PPG_HP_HZ 0.5f                   // band-pass low edge  (30 bpm)
#endif
#ifndef PPG_LP_HZ
#define PPG_LP_HZ 4.0f                   // band-pass high edge (240 bpm)
#endif
#ifndef PPG_SETTLE_S
#define PPG_SETTLE_S 2.0f                // ignore beats while filters settle
#endif
#ifndef PPG_THR_FRAC
#define PPG_THR_FRAC 0.45f               // peak threshold = frac * peak envelope
#endif
#ifndef PPG_ENV_HALF_S
#define PPG_ENV_HALF_S 1.5f              // peak envelope half-life
#endif
#ifndef PPG_MIN_AMP_FRAC
#define PPG_MIN_AMP_FRAC 0.0002f         // peaks smaller than 0.02 % of DC = noise
#endif
#ifndef PPG_REFRACTORY_S
#define PPG_REFRACTORY_S 0.30f           // min time between beats
#endif
#ifndef PPG_REFRACTORY_MAX_S
#define PPG_REFRACTORY_MAX_S 0.50f       // adaptive refractory cap (0.55 * median IBI)
#endif
#ifndef PPG_ALT_SHORT_FRAC
#define PPG_ALT_SHORT_FRAC 0.6f          // IBIs alternating short < 0.6 * long = secondary (diastolic) peak counted:
#endif                                   // the pair is merged when its sum is near median or 2 x median
#ifndef PPG_ALT_PERSIST_FRAC
#define PPG_ALT_PERSIST_FRAC 0.8f        // 4 IBIs in a row alternating short/long (each short < 0.8 long,
#endif                                   // equal pair sums): a diastolic peak locked in -> merge the pairs
#ifndef PPG_ALT_SUM_TOL
#define PPG_ALT_SUM_TOL 0.15f            // relative tolerance of that sum
#endif
#ifndef PPG_IBI_MIN_S
#define PPG_IBI_MIN_S 0.30f              // 200 bpm
#endif
#ifndef PPG_IBI_MAX_S
#define PPG_IBI_MAX_S 2.0f               // 30 bpm
#endif
#ifndef PPG_IBI_N
#define PPG_IBI_N 8                      // HR = 60 / median(last 8 IBIs)
#endif
#ifndef PPG_IBI_MIN_COUNT
#define PPG_IBI_MIN_COUNT 3              // fewer fresh IBIs -> hr = null
#endif
#ifndef PPG_IBI_FULL_COUNT
#define PPG_IBI_FULL_COUNT 6             // IBI count that gives full quality
#endif
#ifndef PPG_IBI_MAX_AGE_S
#define PPG_IBI_MAX_AGE_S 12.0f          // IBIs older than this are dropped
#endif
#ifndef PPG_OFFSKIN_IR
#define PPG_OFFSKIN_IR 20000.0f          // IR DC below this = not on skin (counts, 18-bit)
#endif
#ifndef PPG_PI_MIN
#define PPG_PI_MIN 0.0005f               // perfusion index AC/DC plausible range (upper arm)
#endif
#ifndef PPG_PI_MAX
#define PPG_PI_MAX 0.03f
#endif
#ifndef PPG_IBI_RELMAD_GOOD
#define PPG_IBI_RELMAD_GOOD 0.04f        // relative MAD of IBIs <= this -> consistency 1
#endif
#ifndef PPG_IBI_RELMAD_BAD
#define PPG_IBI_RELMAD_BAD 0.16f         // >= this -> consistency 0
#endif
#ifndef PPG_MOTION_TAU_S
#define PPG_MOTION_TAU_S 2.0f            // motion energy window (EMA of m^2)
#endif
#ifndef PPG_MOTION_LO_G
#define PPG_MOTION_LO_G 0.08f            // motion RMS below this: no quality penalty
#endif
#ifndef PPG_MOTION_HI_G
#define PPG_MOTION_HI_G 0.40f            // motion RMS at/above this: quality 0
#endif
#ifndef PPG_MOTION_HEAVY_G
#define PPG_MOTION_HEAVY_G 0.25f         // motion RMS >= this = heavy artifact -> hr_ok false
#endif
#ifndef PPG_MOTION_GATE_G
#define PPG_MOTION_GATE_G 0.30f          // short-term motion envelope >= this: beats not accepted
#endif
#ifndef PPG_GATE_TAU_S
#define PPG_GATE_TAU_S 0.4f              // short-term motion envelope time constant
#endif
#ifndef HR_Q_MIN
#define HR_Q_MIN 0.6f                    // hr_ok needs hr_q >= this
#endif
#ifndef HR_TRUST_HOLD_MS
#define HR_TRUST_HOLD_MS 60000UL         // PSI may use the last trusted HR for this long
#endif

// ============================================================================
// Motion (MPU6050, upper arm, 25 Hz)
// ============================================================================
#ifndef ACT_WINDOW_S
#define ACT_WINDOW_S 10                  // act = mean ENMO over 10 s
#endif
#ifndef ACT_LEVEL_WINDOW_S
#define ACT_LEVEL_WINDOW_S 60            // act_lvl uses the 60 s mean (work-rest cycles)
#endif
#ifndef ACT_REST_MAX_G
#define ACT_REST_MAX_G 0.02f             // ENMO < 0.02 g      -> rest
#endif
#ifndef ACT_LIGHT_MAX_G
#define ACT_LIGHT_MAX_G 0.07f            // ENMO < 0.07 g      -> light
#endif
#ifndef ACT_MODERATE_MAX_G
#define ACT_MODERATE_MAX_G 0.20f         // ENMO < 0.20 g      -> moderate, else heavy
#endif
#ifndef ACC_OFFSET_X_G
#define ACC_OFFSET_X_G 0.0f              // per-axis accel calibration: a_cal = (a - offset) / gain
#endif                                   // (6-position check in bring-up, docs/WIRING.md step 3)
#ifndef ACC_OFFSET_Y_G
#define ACC_OFFSET_Y_G 0.0f
#endif
#ifndef ACC_OFFSET_Z_G
#define ACC_OFFSET_Z_G 0.0f
#endif
#ifndef ACC_GAIN_X
#define ACC_GAIN_X 1.0f
#endif
#ifndef ACC_GAIN_Y
#define ACC_GAIN_Y 1.0f
#endif
#ifndef ACC_GAIN_Z
#define ACC_GAIN_Z 1.0f
#endif
#ifndef ACC_STILL_SD_G
#define ACC_STILL_SD_G 0.013f            // 1-s SD of |a| below this = still second (van Hees 2014: 13 mg)
#endif
#ifndef ACC_GREF_TAU_S
#define ACC_GREF_TAU_S 20                // |a| reference ("1 g") follows still seconds with this time constant
#endif
#ifndef REMOVED_STILL_SD_G
#define REMOVED_STILL_SD_G 0.010f        // removal needs every 1-s SD of |a| below this ...
#endif
#ifndef REMOVED_STILL_ENMO_G
#define REMOVED_STILL_ENMO_G 0.005f      // ... and every 1-s mean ENMO below this ...
#endif
#ifndef REMOVED_STILL_S
#define REMOVED_STILL_S 10               // ... for the last 10 s (a band on a table is static)
#endif
#ifndef REST_MIN_S
#define REST_MIN_S 120                   // low motion this long -> rest_start
#endif
#ifndef REST_END_G
#define REST_END_G 0.03f                 // act above this ...
#endif
#ifndef REST_END_S
#define REST_END_S 10                    // ... for this long -> rest_end
#endif
#ifndef FALL_FREE_G
#define FALL_FREE_G 0.35f                // free fall: |a| < 0.35 g
#endif
#ifndef FALL_FREE_MS
#define FALL_FREE_MS 60UL                // ... for >= 60 ms
#endif
#ifndef FALL_IMPACT_G
#define FALL_IMPACT_G 2.5f               // then impact > 2.5 g
#endif
#ifndef FALL_IMPACT_WINDOW_MS
#define FALL_IMPACT_WINDOW_MS 1000UL     // ... within 1 s of the free fall
#endif
#ifndef FALL_STILL_DEV_G
#define FALL_STILL_DEV_G 0.15f           // then stillness: | |a| - 1 g | < 0.15 g
#endif
#ifndef FALL_STILL_MS
#define FALL_STILL_MS 2000UL             // ... for 2 s
#endif
#ifndef FALL_STILL_TIMEOUT_MS
#define FALL_STILL_TIMEOUT_MS 6000UL     // stillness must start within this after impact
#endif
#ifndef FALL_GATE_AFTER_BOOT_MS
#define FALL_GATE_AFTER_BOOT_MS 30000UL  // no fall event in the first 30 s after boot (band being put on)
#endif
#ifndef FALL_GATE_AFTER_WORN_MS
#define FALL_GATE_AFTER_WORN_MS 20000UL  // ... nor 20 s after a "worn" event: handling + strapping the band
#endif                                   // looks like drop + impact + stillness (a fall needs <= 9 s)

// ============================================================================
// ECTemp: core temperature from heart rate (Buller et al. 2013)
// ============================================================================
#ifndef ECT_CT0
#define ECT_CT0 37.1f                    // initial core temperature (C)
#endif
#ifndef ECT_V0
#define ECT_V0 0.0f                      // initial variance (C^2)
#endif
#ifndef ECT_GAMMA
#define ECT_GAMMA 0.022f                 // process noise SD per 1-min step (C)
#endif
#ifndef ECT_B2
#define ECT_B2 (-4.5714f)                // HR = b2*CT^2 + b1*CT + b0
#endif
#ifndef ECT_B1
#define ECT_B1 384.4286f
#endif
#ifndef ECT_B0
#define ECT_B0 (-7887.1f)
#endif
#ifndef ECT_SIGMA
#define ECT_SIGMA 18.88f                 // observation noise SD (bpm)
#endif
#ifndef ECT_MIN_TRUSTED_S
#define ECT_MIN_TRUSTED_S 3              // a minute is an observation only with >= 3 trusted HR seconds
#endif
#ifndef ECT_FULL_TRUSTED_S
#define ECT_FULL_TRUSTED_S 15            // ... and has full weight only with >= 15; with n < 15 the
#endif                                   // observation variance is sigma^2 x 15/n (less weight)
#ifndef CORE_STALE_MS
#define CORE_STALE_MS 600000UL           // no ECTemp observation this long -> core stale (logged)
#endif
#ifndef RISK_CORE_SD_FLOOR
#define RISK_CORE_SD_FLOOR 0.1f          // core caution/warning use core + max(sqrt(core_var), 0.1)
#endif

// ============================================================================
// Core estimate (docs/ALGORITHMS.md section 4)
//   CORE_EST_MODE 1 (default): heat-balance Kalman filter. State = core temperature
//   + a personal HR offset. Time update = first-order approach to a steady-state
//   core ANCHORED to the standards: the ISO 7933 compensable equilibrium
//   36.6 + 0.0036 M, plus a fitted rise per C of WBGT above the NIOSH REL of the
//   metabolic rate M (act_lvl -> ISO 8996 class mean). Measurement = trusted
//   HR / hr_rest. The free constants (tau, D0, KX, age, HR model) were fitted on
//   the JOS-3 simulator's CALIBRATION profiles only (firmware/tools/eval/tune_core.py):
//   they describe JOS-3, not people.
//   CORE_EST_MODE 0: Buller ECTemp only (the previous estimator, kept for comparison).
// ============================================================================
#ifndef CORE_EST_MODE
#define CORE_EST_MODE 1
#endif
#ifndef RISK_CORE_DANGER_ON_UPPER
#if CORE_EST_MODE == 1
#define RISK_CORE_DANGER_ON_UPPER 0      // core danger on the estimate itself (it is not biased low);
#else                                    // caution / warning keep the upper bound core + SD
#define RISK_CORE_DANGER_ON_UPPER 1      // ECTemp reads low in work: danger on core + SD too
#endif
#endif
#ifndef CEST_CT0
#define CEST_CT0 37.1f                   // initial core (C), = ECT_CT0
#endif
#ifndef CEST_P0_SD
#define CEST_P0_SD 0.30f                 // core SD (C) when the core comes back after "core null" or the
#endif                                   // band is put back on (re-wear) [est]
#ifndef CEST_P0_BOOT_SD
#define CEST_P0_BOOT_SD 1.0f             // core SD at boot (C) [est; review FW-BOOT]: the start state is
#endif                                   // unknown (a mid-shift reboot of a hot worker), so the first HR
                                         // minutes decide it and core + SD warns until they come
#ifndef CEST_BOOT_NO_HR_MIN
#define CEST_BOOT_NO_HR_MIN 10           // after boot core stays null until the first accepted HR minute,
#endif                                   // or this many minutes with a work level (then the model alone,
                                         // with its wide SD) [est; review FW-BOOT]
#ifndef CEST_TAU_MIN
#define CEST_TAU_MIN 35.0f               // core time constant toward the steady state (min) [fit]
#endif
// Tss = rest + g min(KX max(0, WBGT - REL(M)), CEST_TSS_MAX - rest),
//   rest = 36.6 + 0.0036 M + D0 + age term   (M in W/m2; g = learned heat-response gain, prior 1)
//   At WBGT = REL(M), the upper limit of the NIOSH prescriptive zone, Tss = the ISO 7933
//   line + D0 <= 38.0 C for every work class (heavy 230 W/m2: 37.43 + D0), as the REL
//   requires (Lind 1963: 95 % of workers thermoregulate there). Only above the REL does
//   the core rise with WBGT.
#ifndef CEST_SS_D0
#define CEST_SS_D0 0.55f                 // steady core above the ISO 7933 line (C) [fit; at its bound 0.55:
#endif                                   //  JOS-3 bodies run hotter than ISO 7933 at the REL]
#ifndef CEST_SS_KX
#define CEST_SS_KX 0.572f                // + C per C of WBGT above the NIOSH REL(M) [fit, round 3: refitted with
#endif                                   //  the saturation at CEST_TSS_MAX; 0.450 without it]
#ifndef CEST_SS_KAGE
#define CEST_SS_KAGE 2.5f                // + C per 10 years above CEST_SS_AGE_REF [est]: reaches the cap at
#endif                                   //  60 y, the age of JOS-3's one-step change (a free fit, 3.8, gave
                                         //  the full cap from 56 y and read a 57-y-old 0.27 C high; round 3:
                                         //  1.0 from 55 y read a 59-y-old 0.4 C high, review FW-SCI01 V1)
#ifndef CEST_AGE_REF
#define CEST_AGE_REF 55.0f               // age (y) above which heat loss falls (sweating, skin blood flow)
#endif
#ifndef CEST_AGE_MAX
#define CEST_AGE_MAX 68.0f               // ages above are treated as 68 y (oldest calibration profile)
#endif
#ifndef CEST_SS_AGE_CAP
#define CEST_SS_AGE_CAP 0.5f             // age term <= 0.5 C [paper]: older adults' core rises ~0.4-0.5 C
#endif                                   // more over 3 h of heat (Kenny group, PMID 28609164)
#ifndef CEST_SS_AGE_REF
#define CEST_SS_AGE_REF 58.0f            // age (y) where the steady-state age term starts (round 4; round 3:
#endif                                   //  CEST_AGE_REF 55) [tune: calib C9 57 y; JOS-3 steps at 60 y]
#ifndef CEST_PRESC_A
#define CEST_PRESC_A 36.6f               // ISO 7933 equilibrium core in the compensable zone:
#endif
#ifndef CEST_PRESC_B
#define CEST_PRESC_B 0.0036f             // ... 36.6 + 0.0036 x M (W/m2)
#endif
#ifndef CEST_WBGT_HOLD_MIN
#define CEST_WBGT_HOLD_MIN 10            // no WBGT this minute: the last value is held (never a lower one);
#endif                                   // after 10 min with CEST_Q_UNSURE x process variance
#ifndef CEST_Q_UNSURE
#define CEST_Q_UNSURE 4.0f               // process-variance factor while the heat load is uncertain: WBGT
#endif                                   // held > 10 min or never seen, or WBGT from the site env (another
                                         // place); HR gets more weight
#ifndef CEST_Q_COOL
#define CEST_Q_COOL 16.0f                // process-variance factor while the robot cools the worker [tune]:
#endif                                   // HR leads (no benefit is assumed in the heat load)
#ifndef CEST_SITE_KX_FRAC
#define CEST_SITE_KX_FRAC 0.25f          // part of KX applied when the WBGT is the site's (the robot's, in
#endif                                   // the sun) [tune]: calibration, site env, false danger 100 -> 0.5
                                         // min per shift (1.0 -> 0.25); 0 lost danger in 12 of 60 events
#ifndef CEST_CALM_MET_MAX
#define CEST_CALM_MET_MAX 100.0f         // the HR offset b is learned only in CALM minutes: rest / light
#endif                                   // work (W/m2), ...
#ifndef CEST_CALM_DEV_C
#define CEST_CALM_DEV_C 0.2f             // ... own fresh WBGT <= REL(M), not cooled, |Tc - Tss| <= 0.2 C;
#endif                                   // otherwise HR corrects the core only (b held, Schmidt update)
#ifndef CEST_Q_SD
#define CEST_Q_SD 0.02f                  // core process noise SD per minute (C) (Buller gamma = 0.022)
#endif
#ifndef CEST_HR_H0
#define CEST_HR_H0 0.890f                // HR / hr_rest = H0 + HM x (M-65)/100 + c x (Tc - 37) + offset [fit]
#endif
#ifndef CEST_HR_HM
#define CEST_HR_HM 0.359f
#endif
#ifndef CEST_HR_C
#define CEST_HR_C 0.448f                 // cardiovascular drift: HR rises 0.448 x hr_rest per C of core [fit]
#endif
#ifndef CEST_HR_CAGE
#define CEST_HR_CAGE (-0.213f)           // ... less per 10 years above CEST_AGE_REF, up to CEST_AGE_MAX
#endif                                   // (blunted response) [fit: JOS-3, see CEST_SS_KAGE]
#ifndef CEST_HR_C_MIN
#define CEST_HR_C_MIN 0.10f              // floor of that slope
#endif
#ifndef CEST_HR_SD
#define CEST_HR_SD 0.117f                // SD of a full-weight minute of HR / hr_rest about the model [fit]
#endif
#ifndef CEST_OFS_SD0
#define CEST_OFS_SD0 0.10f               // prior SD of the personal HR offset: between-person spread
                                         // (0.084 on the calibration profiles, rounded up) [fit]
#endif
#ifndef CEST_OFS_Q_SD
#define CEST_OFS_Q_SD 0.0032f            // offset random walk per minute (SD 0.024 per hour)
#endif
#ifndef CEST_OFS_MAX
#define CEST_OFS_MAX 0.5f                // |offset| clamp
#endif
#ifndef CEST_GATE_SD
#define CEST_GATE_SD 5.0f                // HR minutes with |innovation| > 5 SD are rejected (doubled HR, artifact)
#endif
#ifndef CEST_HR_PLAUS_HI
#define CEST_HR_PLAUS_HI 0.80f           // HR plausibility (round 4, review FW-ARTIFACT), HR / hr_rest units:
#endif                                   // a minute whose innovation y - h is above +0.80 or below -0.45,
#ifndef CEST_HR_PLAUS_LO                 // each plus CEST_HR_PLAUS_Z x c x SD(core without g), is rejected as
#define CEST_HR_PLAUS_LO 0.45f           // an artifact and is evidence for nothing (no gate widening, no
#endif                                   // divergence, no g evidence) [est; review: 0.45 = 3.8 HR_SD].
#ifndef CEST_HR_PLAUS_Z                  // A doubled HR is +1.0 (rest) to +2 (work); a half-rate lock in heavy
#define CEST_HR_PLAUS_Z 3.0f             // work -1 or more. Above: asymmetric so that a real HR far above the
#endif                                   // prediction (a hotter body, a work class too low: up to ~+0.7)
                                         // still passes (boot / re-wear: the band); below, a rejection keeps
                                         // the core on the model
#ifndef CEST_HRONLY_PLAUS_HI
#define CEST_HRONLY_PLAUS_HI 1.65f       // HR-only minutes (no work level, Buller's population curve): a
#endif                                   // minute above 1.65 x or below 0.5 x the curve's HR is an artifact
#ifndef CEST_HRONLY_PLAUS_LO             // (doubled / half rate) [est]; a low resting HR (55 vs 83 bpm at
#define CEST_HRONLY_PLAUS_LO 0.5f        // 37.1 C: 0.66 x) stays inside
#endif
// Round 3 (review SCI-01-R): the heat-load prediction must not win against HR when the
// body is not the one the constants were fitted on (JOS-3).
#ifndef CEST_TSS_MAX
#define CEST_TSS_MAX 40.0f               // the heat-load excess saturates at Tss 40.0 C for g = 1 [est; 39.5 / 40.0
#endif                                   //  within 0.01 C MAE on calibration]: no steady state above where
                                         //  exhaustion ends work; 39.5 needs KX 0.735 (steeper below the cap)
#ifndef CEST_G_SD0
#define CEST_G_SD0 0.5f                  // prior SD of the personal heat-response gain g (mean 1) on the excess
#endif                                   //  term; learned from HR [tune_core grid 0.35 / 0.5 / 0.6: within 0.01 C]
#ifndef CEST_G_Q_SD
#define CEST_G_Q_SD 0.005f               // g random walk per minute (SD 0.04 per hour: clothing, wind, shade) [est]
#endif
#ifndef CEST_G_MIN
#define CEST_G_MIN 1.0f                  // floor of g on weak evidence (round 4, review FW-FIT-LOW): g learns
#endif                                   //  upward only. Round 3 used 0.8 always: a low HR in the heat (b not
                                         //  learned, wrong hr_rest, older body, work below the class mean)
                                         //  then pulled a hot body's core under the danger line
#ifndef CEST_G_MIN_EVID
#define CEST_G_MIN_EVID 0.5f             // floor of g on strong evidence [est; review FW-SCI01: 0.5]
#endif
#ifndef CEST_G_EVID_MIN
#define CEST_G_EVID_MIN 30               // strong evidence = this many accepted HR minutes with a heat-load
#endif                                   //  excess > CEST_G_EVID_E_MIN since the profile was set [est; FW-SCI01]
#ifndef CEST_G_EVID_E_MIN
#define CEST_G_EVID_E_MIN 0.1f           // (C at g = 1) a minute below this carries almost nothing about g
#endif
#ifndef CEST_G_AGE_LOCK
#define CEST_G_AGE_LOCK 55.0f            // above this age g never goes below CEST_G_MIN [est; FW-METLO option
#endif                                   //  (a)]: older bodies lose heat worse, and their blunted HR is what
                                         //  pulled g down in round 3 (T7, 60 y, danger 4 h late)
#ifndef CEST_G_FLOOR_COND
#define CEST_G_FLOOR_COND 0.85f          // while g is at its floor, an HR minute that would push it lower moves
#endif                                   //  Tc with this part of g's variance left out of the gain (round 4,
                                         //  FW-FIT-LOW; 1 = as if g were known, 0 = round 3, full P00) [tune:
                                         //  0.5-1.0 on calib; trades met_lo false danger against hr_rest misses]
#ifndef CEST_G_DANGER_SD
#define CEST_G_DANGER_SD 0.10f           // danger guard (ArmbandApp): core danger follows a g < 1 only once
#endif                                   //  SD(g) <= this and the evidence is strong; before that danger uses
                                         //  the higher of the filter and its twin with g >= 1 [tune]
#ifndef CEST_G_MAX
#define CEST_G_MAX 2.0f
#endif
#ifndef CEST_DIV_N
#define CEST_DIV_N 5                     // divergence: of the last N observed HR minutes (accepted or gated) ...
#endif
#ifndef CEST_DIV_K
#define CEST_DIV_K 3                     // ... K or more with |innovation| > CEST_DIV_Z SD and the same sign ...
#endif
#ifndef CEST_DIV_Z
#define CEST_DIV_Z 2.0f
#endif
#ifndef CEST_Q_DIV
#define CEST_Q_DIV 16.0f                 // ... -> process-variance factor x16 (as CEST_Q_COOL) so HR re-acquires [est]
#endif
#ifndef CEST_GATE_WIDEN
#define CEST_GATE_WIDEN 2                // after 2 gated HR minutes in a row the core variance is widened to the
#endif                                   // prior (CEST_P0_SD^2), so the gate cannot lock out a lasting HR change
#ifndef CEST_MET_REST
#define CEST_MET_REST 65.0f              // ISO 8996 class means (W/m2): resting ...
#endif
#ifndef CEST_MET_LIGHT
#define CEST_MET_LIGHT 100.0f            // ... low
#endif
#ifndef CEST_MET_MODERATE
#define CEST_MET_MODERATE 165.0f         // ... moderate (the workload rule's value while act_lvl is unknown)
#endif
#ifndef CEST_MET_HEAVY
#define CEST_MET_HEAVY 230.0f            // ... high
#endif
#ifndef CEST_BSA_M2
#define CEST_BSA_M2 1.8f                 // body surface area of the NIOSH / ISO standard worker (W/m2 -> W)
#endif

// ============================================================================
// PSI (Moran et al. 1998)
// ============================================================================
#ifndef PSI_TC0
#define PSI_TC0 37.1f                    // baseline core = ECTemp CT0
#endif
#ifndef PSI_TC_MAX
#define PSI_TC_MAX 39.5f
#endif
#ifndef PSI_HR_MAX
#define PSI_HR_MAX 180.0f
#endif
#ifndef PROFILE_HR_REST_DEFAULT
#define PROFILE_HR_REST_DEFAULT 70.0f    // until the hub sends "profile"
#endif
#ifndef PROFILE_AGE_DEFAULT
#define PROFILE_AGE_DEFAULT 35.0f
#endif

// ============================================================================
// Heat: Thai WBGT limits (Ministerial Regulation 2016, B.E. 2559)
// ============================================================================
#ifndef WBGT_LIM_LIGHT
#define WBGT_LIM_LIGHT 34.0f             // light work (also used for rest)
#endif
#ifndef WBGT_LIM_MODERATE
#define WBGT_LIM_MODERATE 32.0f
#endif
#ifndef WBGT_LIM_HEAVY
#define WBGT_LIM_HEAVY 30.0f
#endif
#ifndef WBGT_WIND_ASSUMED_MS
#define WBGT_WIND_ASSUMED_MS 1.0f        // no anemometer: apparent wind of a working person
#endif
#ifndef GLOBE_DIAMETER_M
#define GLOBE_DIAMETER_M 0.040f          // our black ball (40 mm = ping-pong ball); WBGT needs the 150 mm globe
#endif
#ifndef GLOBE_STD_DIAMETER_M
#define GLOBE_STD_DIAMETER_M 0.150f      // standard (Vernon) globe of ISO 7243
#endif
#ifndef GLOBE_SETTLE_MS
#define GLOBE_SETTLE_MS 900000UL         // WBGT "settling" for 15 min after boot / globe reconnect
#endif
#ifndef WBGT_LEGAL_WINDOW_MIN
#define WBGT_LEGAL_WINDOW_MIN 120        // Thai regulation: WBGT averaged over the hottest 2 h of work
#endif

// ============================================================================
// Risk
// ============================================================================
#ifndef RISK_ESCALATE_MS
#define RISK_ESCALATE_MS 30000UL         // condition must hold 30 s to raise the level
#endif
#ifndef RISK_DEESCALATE_MS
#define RISK_DEESCALATE_MS 120000UL      // and be gone 120 s to lower it
#endif
#ifndef RISK_PSI_CAUTION
#define RISK_PSI_CAUTION 3.0f
#endif
#ifndef RISK_PSI_WARNING
#define RISK_PSI_WARNING 5.0f
#endif
#ifndef RISK_PSI_DANGER
#define RISK_PSI_DANGER 7.0f
#endif
#ifndef RISK_CORE_CAUTION
#define RISK_CORE_CAUTION 37.8f
#endif
#ifndef RISK_CORE_WARNING
#define RISK_CORE_WARNING 38.0f
#endif
#ifndef RISK_CORE_DANGER
#define RISK_CORE_DANGER 38.5f
#endif
#ifndef RISK_HR_LIMIT_BASE
#define RISK_HR_LIMIT_BASE 180.0f        // danger: trusted HR >= 180 - age (ACGIH heat strain TLV) ...
#endif
#ifndef RISK_HR_SUSTAIN_MS
#define RISK_HR_SUSTAIN_MS 180000UL      // ... with every trusted sample high for >= 180 s ...
#endif
#ifndef RISK_HR_WINDOW_MS
#define RISK_HR_WINDOW_MS 300000UL       // ... and >= RISK_HR_MIN_TRUSTED_S trusted seconds in the last 5 min
#endif
#ifndef RISK_HR_MIN_TRUSTED_S
#define RISK_HR_MIN_TRUSTED_S 30
#endif
#ifndef RISK_HR_GAP_MS
#define RISK_HR_GAP_MS 300000UL          // no trusted HR this long breaks "sustained"
#endif
#ifndef RISK_WBGT_CAUTION_MARGIN
#define RISK_WBGT_CAUTION_MARGIN 2.0f    // caution when wbgt > limit - 2
#endif
#ifndef RISK_HI_CAUTION
#define RISK_HI_CAUTION 33.0f            // heat index (C): Thai Meteorological Department "warning" band 33-41.9
#endif
#ifndef RISK_HI_WARNING
#define RISK_HI_WARNING 42.0f            // TMD "danger" band 42-51.9 (see docs/ALGORITHMS.md 8)
#endif
#ifndef RISK_SKIN_WARNING
#define RISK_SKIN_WARNING 37.0f          // skin >= 37 while not resting
#endif
#ifndef RISK_WORKLOAD_RULE
#define RISK_WORKLOAD_RULE 1             // NIOSH workload rule: 1-h TWA WBGT > REL(1-h TWA metabolic rate)
#endif                                   // -> at least warning (reason "wbgt"); 0 = off (ablation)
#ifndef RISK_WL_WINDOW_MIN
#define RISK_WL_WINDOW_MIN 60            // NIOSH: 1-h time-weighted averages of WBGT and metabolic rate
#endif
#ifndef RISK_WL_MIN_MIN
#define RISK_WL_MIN_MIN 20               // needs >= 20 min of WBGT + metabolic data in the window
#endif
#ifndef RISK_WL_USE_RAL
#define RISK_WL_USE_RAL 0                // 1 = NIOSH RAL (unacclimatized workers) instead of the REL
#endif
#ifndef RISK_BODY_REASONS
#define RISK_BODY_REASONS 1              // 0 = ablation only: psi/core/hr/skin reasons off (env rules alone)
#endif

// ============================================================================
// Sun exposure (Grove Light Sensor v1.2 on PIN_LIGHT_ADC; lib/core/sun_exposure.h)
// ============================================================================
// Minutes in hot sun -> risk reason "sun" (caution, then warning = "go to the shade").
// The light value is RELATIVE (mV at the ADC pin, not lux): set SUN_MV_ON / OFF on site
// from three readings (direct sun, outdoor shade, indoors). docs/ALGORITHMS.md section 16.
#ifndef SUN_MV_ON
#define SUN_MV_ON 1900.0f                // median light >= this -> bright (sun) [tune on site]
#endif
#ifndef SUN_MV_OFF
#define SUN_MV_OFF 1700.0f               // a bright second stays bright down to this (hysteresis) [tune]
#endif
#ifndef SUN_MEDIAN_S
#define SUN_MEDIAN_S 9                   // median of the last 9 one-second readings (arm swing, passing shadows)
#endif
#ifndef SUN_FRAC_SUN
#define SUN_FRAC_SUN 0.5f                // a minute is "sun" when >= 50 % of its read seconds are bright [est]
#endif
#ifndef SUN_FRAC_SHADE
#define SUN_FRAC_SHADE 0.2f              // ... "shade" when <= 20 %; in between = mixed (pauses both) [est]
#endif
#ifndef SUN_MIN_READ_S
#define SUN_MIN_READ_S 30                // a minute needs >= 30 worn seconds with a reading, else it is skipped
#endif
#ifndef SUN_HOT_HI_C
#define SUN_HOT_HI_C 33.0f               // a sun minute counts when the heat index >= 33 C (= RISK_HI_CAUTION,
#endif                                   // TMD warning band); no heat index known -> counts (safety first)
#ifndef SUN_EXTREME_HI_C
#define SUN_EXTREME_HI_C 42.0f           // heat index >= 42 C (TMD danger band): the next stricter row below
#endif
#ifndef SUN_RESET_SHADE_MIN
#define SUN_RESET_SHADE_MIN 15           // 15 shade minutes in a row = a break: sun_min back to 0 (75/25 cycle)
#endif
// Continuous hot-sun minutes before caution / warning, by work level [est, tune on site]:
// shaped on the 75 / 50 / 25 % work-per-hour steps of the ACGIH / NIOSH work-rest regimens.
#ifndef SUN_CAUTION_MIN_LIGHT
#define SUN_CAUTION_MIN_LIGHT 45         // rest / light work
#endif
#ifndef SUN_WARN_MIN_LIGHT
#define SUN_WARN_MIN_LIGHT 60
#endif
#ifndef SUN_CAUTION_MIN_MODERATE
#define SUN_CAUTION_MIN_MODERATE 30      // moderate work (also: work level unknown)
#endif
#ifndef SUN_WARN_MIN_MODERATE
#define SUN_WARN_MIN_MODERATE 45
#endif
#ifndef SUN_CAUTION_MIN_HEAVY
#define SUN_CAUTION_MIN_HEAVY 15         // heavy work
#endif
#ifndef SUN_WARN_MIN_HEAVY
#define SUN_WARN_MIN_HEAVY 30
#endif
#ifndef SUN_CAUTION_MIN_EXTREME
#define SUN_CAUTION_MIN_EXTREME 10       // heavy work at heat index >= SUN_EXTREME_HI_C
#endif
#ifndef SUN_WARN_MIN_EXTREME
#define SUN_WARN_MIN_EXTREME 20
#endif

// ============================================================================
// Vibration patterns (coin motor). N pulses of ON ms with GAP ms between.
// ============================================================================
#ifndef VIB_GAP_MS
#define VIB_GAP_MS 250UL
#endif
#ifndef VIB_CAUTION_N
#define VIB_CAUTION_N 1
#endif
#ifndef VIB_CAUTION_ON_MS
#define VIB_CAUTION_ON_MS 200UL
#endif
#ifndef VIB_WARNING_N
#define VIB_WARNING_N 2
#endif
#ifndef VIB_WARNING_ON_MS
#define VIB_WARNING_ON_MS 300UL
#endif
#ifndef VIB_WARNING_REPEAT_MS
#define VIB_WARNING_REPEAT_MS 300000UL   // every 5 min while at warning
#endif
#ifndef VIB_DANGER_N
#define VIB_DANGER_N 3
#endif
#ifndef VIB_DANGER_ON_MS
#define VIB_DANGER_ON_MS 600UL
#endif
#ifndef VIB_DANGER_REPEAT_MS
#define VIB_DANGER_REPEAT_MS 60000UL     // every 60 s while at danger
#endif
#ifndef VIB_DANGER_REPEAT_SLOW_MS
#define VIB_DANGER_REPEAT_SLOW_MS 180000UL  // every 180 s while cooling or resting
#endif
#ifndef VIB_TEST_N
#define VIB_TEST_N 1
#endif
#ifndef VIB_TEST_ON_MS
#define VIB_TEST_ON_MS 500UL
#endif
// Alarm OK (band button, short click in fall state none; rules in lib/core/alarm_ack.h).
// The fall flow is not affected: help is still cleared only by the >= 3 s hold.
#ifndef ACK_REALERT_MS
#define ACK_REALERT_MS 300000UL          // risk alarm OK'd: same / lower level quiet 5 min, then again if still there
#endif
#ifndef ACK_HUB_HOLDOFF_MS
#define ACK_HUB_HOLDOFF_MS 30000UL       // hub "vibrate" caution / warning OK'd: same / lower level quiet 30 s
#endif
#ifndef ACK_HUB_HOLDOFF_DANGER_MS
#define ACK_HUB_HOLDOFF_DANGER_MS 5000UL  // hub "danger" OK'd (proximity STOP, re-sent ~4 s): about one re-send quiet
#endif
#ifndef ACK_CLICK_WINDOW_MS
#define ACK_CLICK_WINDOW_MS 3000UL       // a click up to 3 s after a pattern ended still OKs it (caution = one 200 ms pulse)
#endif

// ============================================================================
// Wear state
// ============================================================================
#ifndef OFFSKIN_REMOVED_MS
#define OFFSKIN_REMOVED_MS 10000UL       // off-skin this long (+ IMU still + skin cue) -> removed
#endif
#ifndef SKIN_AMB_REMOVED_DELTA
#define SKIN_AMB_REMOVED_DELTA 2.0f      // skin - ambient below this = sensor not on a body (only when
#endif                                   // ambient is >= 2 C below the skin seen while worn)
#ifndef SKIN_FALL_REMOVED_C_PER_MIN
#define SKIN_FALL_REMOVED_C_PER_MIN 0.5f // or skin falling this fast since the PPG lost contact
#endif
#ifndef WORN_AGAIN_MS
#define WORN_AGAIN_MS 5000UL             // on-skin this long -> worn
#endif
#ifndef WORN_SETTLE_MS
#define WORN_SETTLE_MS 30000UL           // "worn" until this much data after boot / put on
#endif

// ============================================================================
// Robot
// ============================================================================
#ifndef ROBOT_TRAVEL_MS
#define ROBOT_TRAVEL_MS 45000UL          // going -> cooling (timer until real navigation exists)
#endif
#ifndef ROBOT_RETURN_MS
#define ROBOT_RETURN_MS 30000UL          // returning -> idle
#endif
#ifndef ROBOT_FAN_COOL_PCT
#define ROBOT_FAN_COOL_PCT 100
#endif

// ============================================================================
// Buffers
// ============================================================================
#ifndef JSON_OUT_BUF
#define JSON_OUT_BUF 1024                // one outgoing message
#endif
#ifndef JSON_ARENA_BYTES
#define JSON_ARENA_BYTES 6144            // static ArduinoJson arena (no heap in loop)
#endif
#ifndef DEV_ID_MAX
#define DEV_ID_MAX 24
#endif

// ============================================================================
// PINS + ESP32 hardware (esp32 envs only; the native simulator ignores these)
// ============================================================================
// Plain integers = ESP32 GPIO numbers. Board picked by a build flag in
// platformio.ini: -DSAFEDOR_BOARD_XIAO_C3=1 (default) or -DSAFEDOR_BOARD_XIAO_S3=1.
// Any value can be overridden with a build flag, e.g. -DPIN_VIBRATOR=3.
// Wiring, addresses and the motor driver circuit: docs/WIRING.md.
//
// XIAO ESP32-C3 pads -> GPIO (checked: Arduino-ESP32 2.0.17 variants/XIAO_ESP32C3/pins_arduino.h):
//   D0/A0=2  D1/A1=3  D2/A2=4  D3=5  D4/SDA=6  D5/SCL=7  D6/TX=21  D7/RX=20
//   D8/SCK=8  D9/MISO=9  D10/MOSI=10
//   Strapping pins: GPIO2, GPIO8, GPIO9 (BOOT button). No outputs and no dividers on them
//   (GPIO2 and GPIO8 have no pull-up on the XIAO; they must read HIGH at every reset).
// XIAO ESP32-S3 pads -> GPIO (checked: Arduino-ESP32 2.0.17 variants/XIAO_ESP32S3/pins_arduino.h):
//   D0/A0=1  D1/A1=2  D2/A2=3  D3/A3=4  D4/SDA=5  D5/SCL=6  D6/TX=43  D7/RX=44
//   D8/SCK=7  D9/MISO=8  D10/MOSI=9
//   Strapping pins: GPIO0 (BOOT button), GPIO3 (= D2), GPIO45, GPIO46.
#if defined(SAFEDOR_BOARD_XIAO_S3)
#ifndef BOARD_NAME
#define BOARD_NAME "XIAO ESP32-S3"
#endif
#ifndef PIN_I2C_SDA
#define PIN_I2C_SDA 5                    // D4
#endif
#ifndef PIN_I2C_SCL
#define PIN_I2C_SCL 6                    // D5
#endif
#ifndef PIN_VIBRATOR
#define PIN_VIBRATOR 2                   // D1 (D2 = GPIO3 is a strapping pin on the S3)
#endif
#ifndef PIN_FAN_PWM
#define PIN_FAN_PWM 2                    // D1, robot fan MOSFET gate (LEDC PWM)
#endif
#ifndef PIN_BAT_ADC
#define PIN_BAT_ADC 1                    // A0 = D0 (ADC1)
#endif
// Seeed XIAO expansion board pin map = the kit build (-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1,
// motor and fan moved off D1). The armband + bring-up envs (-DSAFEDOR_EXPANSION_UI=1 in
// platformio.ini) then use the board's buzzer (A3 = GPIO4) and button (D1 = GPIO2) by
// default, and the DS18B20 pin D3 (the same pad as A3) is off. The robot envs do not set
// SAFEDOR_EXPANSION_UI: their globe keeps D3. Any value can still be set with a flag.
#if defined(SAFEDOR_EXPANSION_UI) && PIN_VIBRATOR != 2 && PIN_FAN_PWM != 2
#ifndef PIN_BUZZER
#define PIN_BUZZER 4                     // A3, passive buzzer on the expansion board
#endif
#ifndef PIN_BUTTON
#define PIN_BUTTON 2                     // D1, user button on the expansion board (active low)
#endif
#endif
#ifndef PIN_ONEWIRE
#if defined(SAFEDOR_EXPANSION_UI) && defined(PIN_BUZZER) && PIN_BUZZER == 4
#define PIN_ONEWIRE -1                   // D3 = A3 is the buzzer: no DS18B20 globe on the band
#else
#define PIN_ONEWIRE 4                    // D3, DS18B20 data + 4.7k pull-up to 3V3
#endif
#endif
#else  // XIAO ESP32-C3 (default)
#ifndef BOARD_NAME
#define BOARD_NAME "XIAO ESP32-C3"
#endif
#ifndef PIN_I2C_SDA
#define PIN_I2C_SDA 6                    // D4
#endif
#ifndef PIN_I2C_SCL
#define PIN_I2C_SCL 7                    // D5
#endif
#ifndef PIN_ONEWIRE
#define PIN_ONEWIRE 5                    // D3, DS18B20 data + 4.7k pull-up to 3V3
#endif
#ifndef PIN_VIBRATOR
#define PIN_VIBRATOR 4                   // D2, base/gate of the motor transistor (never the motor itself)
#endif
#ifndef PIN_FAN_PWM
#define PIN_FAN_PWM 4                    // D2, robot fan MOSFET gate (LEDC PWM)
#endif
#ifndef PIN_BAT_ADC
#define PIN_BAT_ADC 3                    // A1 = D1 (ADC1_CH3). Never A0 = GPIO2: strapping pin, must be HIGH at reset
#endif
#endif

// ---- I2C bus + addresses (7-bit) ----
#ifndef I2C_CLOCK_HZ
#define I2C_CLOCK_HZ 400000UL            // all parts support 400 kHz; use 100000 for long wires
#endif
#ifndef I2C_ADDR_MAX30102
#define I2C_ADDR_MAX30102 0x57           // fixed
#endif
#ifndef I2C_ADDR_MAX30205
#define I2C_ADDR_MAX30205 0x48           // A0/A1/A2 = GND; 0x48..0x4F on other strap settings
#endif
#ifndef I2C_ADDR_MPU6050
#define I2C_ADDR_MPU6050 0x68            // AD0 = GND; 0x69 when AD0 = 3V3 (tried as a fallback)
#endif
#ifndef I2C_ADDR_SHT31
#define I2C_ADDR_SHT31 0x44              // ADDR = GND; 0x45 when ADDR = 3V3 (tried as a fallback)
#endif
#ifndef I2C_ADDR_LIS3DH
#define I2C_ADDR_LIS3DH 0x19             // LIS3DH SA0/SDO high (Grove LIS3DHTR default); 0x18 tried as a fallback
#endif
#ifndef I2C_ADDR_DHT20
#define I2C_ADDR_DHT20 0x38              // DHT20 / AHT20, fixed
#endif

// ---- MPU6050 (IMU) ----
#ifndef IMU_DLPF_CFG
#define IMU_DLPF_CFG 4                   // CONFIG 0x1A: 4 = accel 21 Hz (hal.h). 5 = 10 Hz: less aliasing
#endif                                   // at the 25 Hz read rate, smaller fall-impact peaks
#ifndef IMU_ACCEL_DLPF2
#define IMU_ACCEL_DLPF2 0x04             // ACCEL_CONFIG2 0x1D on MPU-6500-class clones: 4 = 21.2 Hz, 5 = 10.2 Hz
#endif
#ifndef IMU_GYRO_ENABLED
#define IMU_GYRO_ENABLED 0               // lib/core never reads the gyro: standby saves ~3.6 mA (gx/gy/gz = 0)
#endif

// ---- LIS3DH (IMU on the kit's Grove 3-Axis Digital Accelerometer) ----
// Used when no MPU6050 answers (drivers/lis3dh_imu.h). CTRL_REG4 is fixed at
// +-8 g high-resolution (the 4 mg/digit conversion depends on it).
#ifndef LIS3DH_CTRL_REG1
#define LIS3DH_CTRL_REG1 0x57            // ODR 100 Hz, normal power, X/Y/Z on; HR bandwidth = ODR/9 ~ 11 Hz.
#endif                                   // Only 0x57 or faster (0x67 200 Hz) is supported: init waits 80 ms
                                         // (turn-on 7/ODR), and slower rates drop 25 Hz reads and fall peaks

// ---- DHT20 (air temp + RH on the kit's Grove Temperature & Humidity Sensor V2.0) ----
// Used when no SHT31 answers (drivers/dht20_ambient.h).
#ifndef DHT20_MEAS_MS
#define DHT20_MEAS_MS 80UL               // datasheet: wait 80 ms after the 0xAC 0x33 0x00 trigger
#endif

// ---- Grove Light Sensor v1.2 (sun exposure) ----
// Analog pin the light sensor signal is on, or -1 = not fitted. ADC1 only (GPIO1-10
// on the S3: ADC2 does not work while Wi-Fi is on). On the XIAO expansion board the
// only analog Grove port is A0/D0 (GPIO1 on the S3): use -DPIN_LIGHT_ADC=1 there.
// The armband reads it once a second for the sun-exposure rule (relative mV, not
// lux; SUN_* above). Motor then on the UART Grove port, D7 = GPIO44
// (-DPIN_VIBRATOR=44 -DPIN_FAN_PWM=44; never D6 = GPIO43: the ROM prints the boot
// log on it, so the motor would buzz at every reset). With the light sensor on the
// motor pin the armband runs without the motor and the robot build stops with an #error.
#ifndef PIN_THERM_ADC
#define PIN_THERM_ADC -1                 // NTC thermistor as skin temp (drivers/therm_adc.h); -1 = MAX30205
#endif
#ifndef PIN_LIGHT_ADC
#define PIN_LIGHT_ADC -1
#endif

// ---- Seeed XIAO expansion board: passive buzzer, user button, OLED ----
// Armband + bring-up only (the robot ignores them). -1 = not used (default).
// Expansion board wiring: passive buzzer on A3, user button on D1 (to GND,
// active-low, INPUT_PULLUP), SSD1306 128x64 OLED at 0x3C on the shared I2C bus
// (found by a probe at boot; nothing to set). XIAO ESP32-S3 kit build
// (-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1): armband_s3 / bringup_s3 default to
// PIN_BUZZER 4, PIN_BUTTON 2 and PIN_ONEWIRE -1 (PINS above), no extra flags;
// the same as -DPIN_BUZZER=4 -DPIN_BUTTON=2 -DPIN_ONEWIRE=-1 by hand.
// Why PIN_ONEWIRE -1: A3 = GPIO4 is also D3, the S3 default DS18B20 pin. A
// buzzer and a OneWire bus cannot share a pin, so the build stops with an #error
// if both are set (armband + bring-up then skip the optional DS18B20 globe). Do
// NOT pass -DPIN_ONEWIRE=-1 when building the robot: its globe sensor needs that pin.
// D1 = GPIO2 is also the S3 default PIN_VIBRATOR / PIN_FAN_PWM: move them
// (e.g. -DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1) or the build stops with an #error.
#ifndef PIN_BUZZER
#define PIN_BUZZER -1
#endif
#ifndef PIN_BUTTON
#define PIN_BUTTON -1
#endif
#ifndef BUZZER_FREQ_HZ
#define BUZZER_FREQ_HZ 2700              // near the resonance of the usual 12 mm passive buzzer: loudest
#endif
#ifndef BUZZER_LEDC_CHANNEL
#define BUZZER_LEDC_CHANNEL 2            // core 2.x: LEDC timer 1 (the fan uses channel 0 = timer 0)
#endif
#ifndef BUTTON_DEBOUNCE_MS
#define BUTTON_DEBOUNCE_MS 30            // level must be stable this long before pressed() changes
#endif
#ifndef I2C_ADDR_OLED
#define I2C_ADDR_OLED 0x3C               // SSD1306 on the expansion board
#endif

#if !defined(SAFEDOR_NATIVE)
#if PIN_BUZZER >= 0 &&                                                                                 \
    (PIN_BUZZER == PIN_I2C_SDA || PIN_BUZZER == PIN_I2C_SCL || PIN_BUZZER == PIN_VIBRATOR ||           \
     PIN_BUZZER == PIN_FAN_PWM || PIN_BUZZER == PIN_BAT_ADC || PIN_BUZZER == PIN_LIGHT_ADC ||          \
     PIN_BUZZER == PIN_BUTTON)
#error "PIN_BUZZER is also an I2C, motor/fan, battery, light or button pin: move one of them (config.h PINS)"
#endif
#if PIN_BUZZER >= 0 && PIN_BUZZER == PIN_ONEWIRE
#error "PIN_BUZZER is the DS18B20 OneWire pin (A3 = D3 = GPIO4 on the XIAO S3): add -DPIN_ONEWIRE=-1 (no globe on the band) or move the buzzer"
#endif
#if PIN_BUTTON >= 0 &&                                                                                 \
    (PIN_BUTTON == PIN_I2C_SDA || PIN_BUTTON == PIN_I2C_SCL || PIN_BUTTON == PIN_VIBRATOR ||           \
     PIN_BUTTON == PIN_FAN_PWM || PIN_BUTTON == PIN_BAT_ADC || PIN_BUTTON == PIN_LIGHT_ADC ||          \
     PIN_BUTTON == PIN_ONEWIRE)
#error "PIN_BUTTON is also an I2C, motor/fan, battery, light or OneWire pin: move one of them (S3 expansion board: -DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1)"
#endif
// The light sensor needs an ADC1 pin (ADC2 is blocked while Wi-Fi is on): S3 GPIO1-10, C3 GPIO0-4.
#if PIN_LIGHT_ADC >= 0 && defined(SAFEDOR_BOARD_XIAO_S3) && (PIN_LIGHT_ADC < 1 || PIN_LIGHT_ADC > 10)
#error "PIN_LIGHT_ADC must be an ADC1 pin on the S3 (GPIO1-10); the expansion board's analog Grove port A0/D0 is GPIO1"
#endif
#if PIN_LIGHT_ADC >= 0 && !defined(SAFEDOR_BOARD_XIAO_S3) && PIN_LIGHT_ADC > 4
#error "PIN_LIGHT_ADC must be an ADC1 pin on the C3 (GPIO0-4)"
#endif
#if PIN_LIGHT_ADC >= 0 && (PIN_LIGHT_ADC == PIN_I2C_SDA || PIN_LIGHT_ADC == PIN_I2C_SCL || PIN_LIGHT_ADC == PIN_ONEWIRE)
#error "PIN_LIGHT_ADC is also an I2C or OneWire pin: move one of them"
#endif
// The NTC skin thermistor (drivers/therm_adc.h) is analog too: an ADC1 pin of its own.
#if PIN_THERM_ADC >= 0 && defined(SAFEDOR_BOARD_XIAO_S3) && (PIN_THERM_ADC < 1 || PIN_THERM_ADC > 10)
#error "PIN_THERM_ADC must be an ADC1 pin on the S3 (GPIO1-10); the kit band uses D8 = GPIO7"
#endif
#if PIN_THERM_ADC >= 0 && !defined(SAFEDOR_BOARD_XIAO_S3) && PIN_THERM_ADC > 4
#error "PIN_THERM_ADC must be an ADC1 pin on the C3 (GPIO0-4)"
#endif
#if PIN_THERM_ADC >= 0 &&                                                                              \
    (PIN_THERM_ADC == PIN_I2C_SDA || PIN_THERM_ADC == PIN_I2C_SCL || PIN_THERM_ADC == PIN_ONEWIRE ||   \
     PIN_THERM_ADC == PIN_VIBRATOR || PIN_THERM_ADC == PIN_FAN_PWM || PIN_THERM_ADC == PIN_BAT_ADC ||   \
     PIN_THERM_ADC == PIN_LIGHT_ADC || PIN_THERM_ADC == PIN_BUZZER || PIN_THERM_ADC == PIN_BUTTON)
#error "PIN_THERM_ADC is also an I2C, OneWire, motor/fan, battery, light, buzzer or button pin: move one of them"
#endif
#endif

// ---- MAX30102 (PPG) ----
#ifndef PPG_LED_AMPLITUDE
#define PPG_LED_AMPLITUDE 0x3F           // IR LED current: 0x1F ~6.4 mA, 0x3F ~12.5 mA, 0x7F ~25 mA, 0xFF ~50 mA.
#endif                                   // Upper arm needs more than a fingertip; raise if IR DC < ~50000.
#ifndef PPG_LED_RED_AMPLITUDE
#define PPG_LED_RED_AMPLITUDE 0          // red is not used for HR: off saves ~0.5 mA average
#endif
#ifndef PPG_SAMPLE_RATE
#define PPG_SAMPLE_RATE 100              // sensor sample rate (Hz) ...
#endif
#ifndef PPG_SAMPLE_AVG
#define PPG_SAMPLE_AVG 4                 // ... averaged 4x on chip = 25 samples/s out (PPG_FS_HZ)
#endif
#ifndef PPG_PULSE_WIDTH_US
#define PPG_PULSE_WIDTH_US 411           // 18-bit ADC
#endif
#ifndef PPG_ADC_RANGE_NA
#define PPG_ADC_RANGE_NA 16384           // full scale (nA)
#endif
#ifndef PPG_POLL_MS
#define PPG_POLL_MS 20UL                 // FIFO poll period (FIFO = 32 samples = 1.28 s at 25 Hz)
#endif

// ---- DS18B20 (black globe) ----
#ifndef GLOBE_RESOLUTION_BITS
#define GLOBE_RESOLUTION_BITS 12         // 0.0625 C, 750 ms conversion
#endif

// ---- motor + fan outputs ----
#ifndef VIB_ACTIVE_HIGH
#define VIB_ACTIVE_HIGH 1                // NPN / N-MOSFET low-side switch: HIGH = motor on
#endif
#ifndef FAN_PWM_FREQ_HZ
#define FAN_PWM_FREQ_HZ 25000            // above hearing; fine for a MOSFET low-side switch
#endif
#ifndef FAN_PWM_BITS
#define FAN_PWM_BITS 8
#endif

// ---- battery (optional 2x 200k divider from BAT+ to PIN_BAT_ADC: C3 D1/A1, S3 A0) ----
#ifndef BAT_ADC_ENABLED
#define BAT_ADC_ENABLED 0                // 1 once the divider is fitted; else bat_v = null
#endif
#ifndef BAT_DIVIDER_RATIO
#define BAT_DIVIDER_RATIO 2.0f           // 200k / 200k -> V_bat = 2 x V_pin
#endif
#ifndef BAT_MIN_V
#define BAT_MIN_V 2.5f                   // below this the reading is not a LiPo -> null
#endif
#ifndef BAT_MAX_V
#define BAT_MAX_V 4.5f
#endif
#ifndef BAT_PERIOD_MS
#define BAT_PERIOD_MS 5000UL             // ADC read period (value is cached in between)
#endif

// ---- Wi-Fi / MQTT / NTP (credentials live in include/secrets.h) ----
// Device id: define DEVICE_ID per env as a build flag, e.g. -DDEVICE_ID=\"arm-02\" (docs/WIRING.md 7).
// Not in secrets.h: that file is shared by every env. An id whose prefix does not
// match the role ("arm-" / "robot-") is ignored. Without it the id is the role
// prefix + the last 2 MAC bytes in hex.
#ifndef MQTT_BUFFER_BYTES
#define MQTT_BUFFER_BYTES (JSON_OUT_BUF + 256)  // PubSubClient default (256) is too small
#endif
#ifndef MQTT_KEEPALIVE_S
#define MQTT_KEEPALIVE_S 15
#endif
#ifndef MQTT_SOCKET_TIMEOUT_S
#define MQTT_SOCKET_TIMEOUT_S 5          // CONNACK wait (runs in the network task, not loop())
#endif
#ifndef NET_TXQ_DEPTH
#define NET_TXQ_DEPTH 6                  // outgoing MQTT messages waiting for the network task
#endif
#ifndef NET_RXQ_DEPTH
#define NET_RXQ_DEPTH 4                  // incoming commands waiting for loop()
#endif
#ifndef CMD_LINE_MAX
#define CMD_LINE_MAX 512                 // longest command / env line accepted
#endif
#ifndef WIFI_RETRY_MIN_MS
#define WIFI_RETRY_MIN_MS 15000UL        // re-kick Wi-Fi after this long without a link ...
#endif
#ifndef WIFI_RETRY_MAX_MS
#define WIFI_RETRY_MAX_MS 120000UL       // ... doubling up to this
#endif
#ifndef MQTT_RETRY_MIN_MS
#define MQTT_RETRY_MIN_MS 1000UL         // MQTT reconnect backoff 1 s ...
#endif
#ifndef MQTT_RETRY_MAX_MS
#define MQTT_RETRY_MAX_MS 60000UL        // ... doubling up to 60 s
#endif
#ifndef NTP_SERVER_1
#define NTP_SERVER_1 "pool.ntp.org"
#endif
#ifndef NTP_SERVER_2
#define NTP_SERVER_2 "time.google.com"
#endif
#ifndef EPOCH_VALID_AFTER_S
#define EPOCH_VALID_AFTER_S 1704067200UL // 2024-01-01: earlier wall time = not synced
#endif
