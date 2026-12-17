// risk.h - risk level with reasons, alert policy and the non-blocking
// vibration pattern runner.
//
// Raw level per reason (thresholds in config.h):
//   danger : psi >= 7 | core >= 38.5 (core+ in ECTemp mode) | HR sustained >= 180 - age (ACGIH)
//   warning: psi >= 5 | core+ >= 38.0 | wbgt > wbgt_lim | hi >= 42 | (skin >= 37 and act_lvl != rest)
//   caution: psi >= 3 | core+ >= 37.8 | wbgt > wbgt_lim - 2 | hi >= 33
//   sun    : caution / warning from the hot-sun minutes (SunExposure; never danger)
// core+ = core + max(sqrt(core_var), 0.1): uncertainty pushes toward caution /
// warning. Danger uses core+ only with RISK_CORE_DANGER_ON_UPPER (default for the
// old ECTemp mode, which reads low in work); the heat-balance estimate (mode 1)
// raises core danger on core >= 38.5 itself.
// HR sustained: every trusted HR sample high for >= RISK_HR_SUSTAIN_MS (180 s),
// with >= RISK_HR_MIN_TRUSTED_S trusted seconds in the last RISK_HR_WINDOW_MS
// (5 min); a trusted sample below the limit or no trusted HR for RISK_HR_GAP_MS
// (5 min) breaks it. Sparse trusted HR (heavy work) can still complete the run.
// The wbgt rule is independent of HR: heavy work above the limit is a warning.
// Workload rule (RISK_WORKLOAD_RULE): the NIOSH 1-h TWA WBGT above the REL for
// the 1-h TWA metabolic rate also gives "wbgt" at warning.
// The level rises when a raw level has held for RISK_ESCALATE_MS (30 s) and
// falls only after the raw level stayed below for RISK_DEESCALATE_MS (120 s);
// it then falls to the highest raw level seen during that 120 s.
// Mode 1 danger uses coreDanger (the higher of the filter and its g >= 1 twin until a g < 1
// is established, review FW-METLO); coreDangerHold keeps the core reason at warning after
// the band was put back on until the first trusted-HR minute (FW-REMOVED-CORE).
// Body reasons (psi, core, hr, skin) are ignored while the armband is removed;
// on the removed edge the latched body reasons are cleared and the level falls
// at once (no 120 s hold) to the environment-only raw level.
#pragma once
#include <stdint.h>

#include "config.h"
#include "core_types.h"

namespace core {

struct RiskInputs {
  float psi = NAN;
  float core = NAN;
  float coreVar = NAN;    // Kalman variance (C^2); NAN = use the floor only
  float coreDanger = NAN; // the core the danger rule uses (mode 1 danger guard); NAN = core
  bool coreDangerHold = false;  // the core reason stays below danger (band re-worn, no HR minute yet)
  float hrTrusted = NAN;  // NAN when the current HR is not trusted
  float wbgt = NAN;
  float wbgtLim = WBGT_LIM_MODERATE;
  float hi = NAN;
  float skin = NAN;
  bool actKnown = false;
  ActLevel act = ActLevel::Rest;
  bool removed = false;
  float age = PROFILE_AGE_DEFAULT;
  bool workload = false;  // NIOSH 1-h TWA WBGT above the REL (ArmbandApp::updateWorkload)
  uint8_t sun = 0;        // sun-exposure level 0 ok, 1 caution, 2 warning (SunExposure; reason "sun")
};

class RiskEngine {
 public:
  RiskEngine() { reset(); }
  void reset();
  // Call once per second (any steady rate works; timing uses nowMs).
  void update(const RiskInputs& in, uint32_t nowMs);

  Risk level() const { return level_; }
  Risk raw() const { return raw_; }
  uint8_t why() const;                         // WHY_* bits for the current level
  uint8_t reasonsAt(Risk l) const;             // raw reasons with level >= l
  bool takeChange(Risk& prev, Risk& now);      // edge, cleared when read
  bool hrSustained() const { return hrSustainedNow_; }
  float coreForRisk() const { return coreRisk_; }

 private:
  Risk level_, raw_;
  uint8_t reasonLvl_[WHY_COUNT];
  bool aboveActive_[4];
  uint32_t aboveSince_[4];
  bool belowActive_;
  uint32_t belowSince_;
  Risk maxRawBelow_;
  uint8_t latched_;
  bool changed_;
  Risk prev_;
  bool removedPrev_;  // in.removed of the last update: its rising edge drops body reasons at once
  // HR sustained tracker: 30 buckets of 10 s with trusted-high counts
  static const int kHrBuckets = 30;
  uint8_t hrHigh_[kHrBuckets];
  uint32_t hrBucketSec_;  // index (now / 10 s) of the newest bucket
  bool hrBucketInit_;
  bool hrRunActive_, hrSustainedNow_;
  uint32_t hrRunStart_, lastTrustedMs_;
  bool haveTrusted_;
  float coreRisk_;
  void hrClear();
};

// Decides when to vibrate. Call once per second with the current level.
//   rise to caution: caution pattern once
//   warning: warning pattern on entry, then every 5 min
//   danger : danger pattern on entry, then every 60 s (180 s while cooling or resting)
//   never while removed (the schedule continues when worn again)
class AlertPolicy {
 public:
  AlertPolicy() { reset(); }
  void reset();
  VibePattern update(Risk level, bool removed, bool slowDanger, uint32_t nowMs);

 private:
  Risk last_;
  bool pending_;
  bool haveAlert_;
  uint32_t lastAlertMs_;
};

// Plays N pulses of ON ms separated by VIB_GAP_MS. Non-blocking.
class VibeRunner {
 public:
  VibeRunner() { stop(); }
  void start(VibePattern p, uint32_t nowMs);
  void stop();
  bool update(uint32_t nowMs);  // returns desired motor state
  bool busy() const { return pattern_ != VibePattern::None; }
  VibePattern pattern() const { return pattern_; }
  static void shape(VibePattern p, uint8_t& n, uint32_t& onMs);

 private:
  VibePattern pattern_;
  uint8_t n_;
  uint32_t onMs_, startMs_;
};

}  // namespace core
