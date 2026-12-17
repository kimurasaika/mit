// core_est.h - core temperature estimate: heat-balance Kalman filter
// (CORE_EST_MODE 1, the default; docs/ALGORITHMS.md section 4).
//
// Why: ECTemp (Buller 2013, physio.h) maps HR to core with ONE population
// curve and a random walk. On the upper arm, trusted HR is sparse in work, and
// the HR-core relation differs a lot between people (resting HR, fitness, age),
// so the estimate read low and core warnings came late (review finding R7).
//
// What: a 3-state linear Kalman filter, one step per minute (cheap: a few dozen
// multiplications, one log10f per minute, 3x3 covariance, no heap).
//   state      Tc = core temperature (C), b = personal HR offset (HR / hr_rest units),
//              g = personal heat-response gain on the heat load above the REL (prior 1)
//   time update (first-order approach to an equilibrium core, as in Givoni &
//   Goldman 1972, with an equilibrium anchored to the standards):
//              Tss = rest + g E
//              rest = 36.6 + 0.0036 M + D0                   ISO 7933 compensable line
//                     + min(cap, KA max(0, min(age, 68) - 55)/10)
//              E   = min(KX max(0, WBGT - REL(M)),           heat load above the NIOSH REL,
//                        CEST_TSS_MAX - rest)                saturating: Tss <= 40 C at g = 1
//              Tc  = Tc + (Tss - Tc) (1 - exp(-1 min / tau))
//              b, g = b, g                 (slow random walks)
//              M   = metabolic rate (W/m2): ISO 8996 class mean of act_lvl
//   measurement (minute with >= ECT_MIN_TRUSTED_S trusted HR seconds):
//              y   = mean trusted HR / hr_rest      (personal baseline from the hub profile)
//              y   = H0 + HM (M - 65)/100 + c (Tc - 37) + b + noise
//              c   = HC + HCA max(0, min(age, 68) - 55)/10, >= 0.10
//              noise variance = HR_SD^2 x max(1, ECT_FULL_TRUSTED_S / n)
//   b is learned only in CALM minutes (rest/light work, own fresh WBGT <= REL,
//   not cooled, Tc near Tss). In the other minutes b is held (Schmidt update),
//   so a lasting HR excess or deficit moves Tc and g instead of being absorbed
//   into b. g is learned through its correlation with Tc: a body that heats less
//   (or more) than the JOS-3-fitted KX predicts gets a smaller (larger) g, so the
//   heat-load prediction itself follows HR (review SCI-01-R).
//   Round 4 (review FW-FIT-LOW / FW-METLO / FW-SCI01): a LOW HR in the heat has
//   other causes than a weak heat response (b not learned yet, a wrong hr_rest, the
//   blunted HR of an older body, a true work rate below the class mean), so g
//   learns upward freely but goes below CEST_G_MIN (1.0) only on strong evidence:
//   >= CEST_G_EVID_MIN accepted HR minutes with a heat-load excess, and never above
//   CEST_G_AGE_LOCK years. Then its floor is CEST_G_MIN_EVID. While g sits at its
//   floor, an HR minute that would push it lower moves Tc with the gain computed with
//   the part CEST_G_FLOOR_COND (0.85) of g's variance left out, so the unlearned heat
//   response can pull the core of a hot body down only a little. A twin filter with
//   g >= 1 always (gUpOnly) gives the danger guard of ArmbandApp.
//   Plausibility (review FW-ARTIFACT): an HR minute more than CEST_HR_PLAUS_HI above or
//   CEST_HR_PLAUS_LO below the predicted HR / hr_rest (plus CEST_HR_PLAUS_Z SD of the
//   core, without g: a doubled HR, a half-rate or cadence lock) is rejected and is
//   evidence for nothing: no gate widening, no divergence, no g evidence.
//   Divergence: if >= CEST_DIV_K of the last CEST_DIV_N observed HR minutes
//   (accepted or gated, plausible) disagree with the prediction by > CEST_DIV_Z SD
//   with the same sign, the process variance is x CEST_Q_DIV until they stop; after
//   CEST_GATE_WIDEN gated (plausible) minutes in a row the core variance is widened
//   to the prior, so the 5-SD gate cannot lock out a lasting change.
//   Uncertain heat load (WBGT held / never seen / from the site env): process
//   variance x CEST_Q_UNSURE, so HR gets more weight; a site WBGT adds only
//   CEST_SITE_KX_FRAC of the excess. Robot cooling: x CEST_Q_COOL, no benefit
//   assumed in the heat load.
//   act_lvl unknown (no IMU, no hub "work"): an HR-only ECTemp step on Tc
//   (random walk + Buller's population HR curve), b and g held.
//
// Inputs come only from the armband (act_lvl / hub "work", WBGT and its source,
// the cooling flag, trusted HR, hub profile hr_rest + age). Simulator truth and
// JOS-3 internals are never read; the fitted constants (config.h, [fit]) come
// from the JOS-3 simulator's calibration profiles (firmware/tools/eval/tune_core.py)
// and must be re-fitted against real core measurements (ingestible pill) before
// field use.
#pragma once
#include <stdint.h>

#include "config.h"
#include "core_types.h"

namespace core {

// One 1-minute step: means over the minute.
struct CoreMinute {
  float metWm2 = NAN;     // metabolic rate, W/m2; NAN = act_lvl unknown all minute (HR-only ECTemp step)
  float wbgt = NAN;       // WBGT, C; NAN = none this minute
  bool wbgtSite = false;  // some of this minute's WBGT came from the site env (another place)
  bool cooling = false;   // the hub said the robot was cooling this worker during the minute
  float hrMean = NAN;     // mean trusted HR, bpm; NAN = no observation
  uint16_t nTrusted = 0;  // trusted HR seconds in the minute
};

float metabolicWm2(ActLevel a);  // ISO 8996:2004 Annex A class means: 65 / 100 / 165 / 230 W/m2
// NIOSH 2016 (Pub. 2016-106) for a 1-h TWA metabolic rate M in W/m2 (x CEST_BSA_M2 = W):
//   REL = 56.7 - 11.5 log10(M_W) (acclimatized), RAL = 59.9 - 14.1 log10(M_W) (unacclimatized)
float nioshRelC(float metWm2);
float nioshRalC(float metWm2);
// Age term of the steady state (C): KA per 10 y above CEST_SS_AGE_REF (58), age clamped to 68, <= CEST_SS_AGE_CAP.
float coreAgeTermC(float age);
// Steady-state core of the process model (C). Unknown M = moderate; unknown WBGT = no
// heat load above the REL. gain = the heat-response gain g; the excess term saturates so
// that Tss <= CEST_TSS_MAX at gain 1 (a learned g > 1 scales the saturated term).
float coreSteadyStateC(float metWm2, float wbgt, float age, float kxFrac = 1.0f, float gain = 1.0f);

class CoreKalman {
 public:
  // gUpOnly: g never below CEST_G_MIN whatever the evidence (the danger-guard twin).
  explicit CoreKalman(bool gUpOnly = false) : gUpOnly_(gUpOnly) { reset(); }
  void reset(float ct0 = CEST_CT0);
  // hr_rest (bpm) and age (y) from the hub profile. A changed hr_rest resets the offset.
  void setProfile(float hrRest, float age);
  void step(const CoreMinute& in);
  // Core variance at least minVar (C^2): used when the core comes back after "core null".
  void widen(float minVar);

  float ct() const { return t_; }
  float var() const { return p00_; }          // core variance (C^2), "core_var"
  float hrOffset() const { return b_; }       // learned personal HR offset (HR / hr_rest units)
  float hrOffsetVar() const { return p11_; }
  float heatGain() const { return g_; }       // learned heat-response gain g (prior 1)
  float heatGainVar() const { return p22_; }
  float heatGainFloor() const;                // g floor now: CEST_G_MIN, or CEST_G_MIN_EVID on strong evidence
  uint16_t hotHrMinutes() const { return nHot_; }  // accepted HR minutes with a heat-load excess
  // g below 1 is established: strong evidence and SD(g) <= CEST_G_DANGER_SD (danger may follow it)
  bool heatGainEstablished() const;
  bool gainUpOnly() const { return gUpOnly_; }
  bool lastImplausible() const { return lastImpl_; }  // the last HR minute failed the plausibility bound
  float steadyState() const { return tss_; }  // Tss of the last step (= Tc in an HR-only step)
  float lastQScale() const { return lastQ_; } // process-variance factor of the last step
  bool lastObserved() const { return lastObs_; }
  bool lastRejected() const { return lastRej_; }
  bool lastCalm() const { return lastCalm_; }        // b could learn in the last step
  bool lastHrOnly() const { return lastHrOnly_; }    // act_lvl unknown: HR-only ECTemp step
  bool lastDiverging() const { return lastDiv_; }    // the last step ran with CEST_Q_DIV (divergence)
  uint8_t gatedRun() const { return gatedRun_; }     // gated HR minutes in a row
  unsigned long steps() const { return steps_; }

 private:
  void stepHrOnly(const CoreMinute& in);
  bool diverging() const;
  void noteInnovation(bool positive, bool big);
  void gated();
  void guards();
  void resetGain();
  static bool hrPlausible(float innov, float c, float v);

  // state and its symmetric 3x3 covariance (0 = Tc, 1 = b, 2 = g)
  float t_, b_, g_;
  float p00_, p01_, p02_, p11_, p12_, p22_;
  float hrRest_, age_;
  float lastW_;
  uint16_t wAgeMin_;
  float tss_, alpha_, lastQ_;
  // the last observed HR minutes, newest in bit 0: |innovation| > CEST_DIV_Z SD, and its sign
  uint8_t obsBig_, obsPos_, obsN_;
  uint8_t gatedRun_;
  uint16_t nHot_;  // accepted HR minutes with E > CEST_G_EVID_E_MIN since the last profile change
  bool gUpOnly_;
  bool lastObs_, lastRej_, lastCalm_, lastHrOnly_, lastDiv_, lastImpl_;
  unsigned long steps_;
};

}  // namespace core
