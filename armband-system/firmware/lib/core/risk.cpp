#include "risk.h"

#include <math.h>

#include "physio.h"

namespace core {

static inline uint8_t lvl3(float x, float c, float w, float d) {
  if (!isNum(x)) return 0;
  if (x >= d) return 3;
  if (x >= w) return 2;
  if (x >= c) return 1;
  return 0;
}

void RiskEngine::reset() {
  level_ = raw_ = Risk::Ok;
  for (int i = 0; i < WHY_COUNT; ++i) reasonLvl_[i] = 0;
  for (int i = 0; i < 4; ++i) {
    aboveActive_[i] = false;
    aboveSince_[i] = 0;
  }
  belowActive_ = false;
  belowSince_ = 0;
  maxRawBelow_ = Risk::Ok;
  latched_ = 0;
  changed_ = false;
  prev_ = Risk::Ok;
  removedPrev_ = false;
  hrClear();
  lastTrustedMs_ = 0;
  haveTrusted_ = false;
  coreRisk_ = NAN;
}

void RiskEngine::hrClear() {
  for (int i = 0; i < kHrBuckets; ++i) hrHigh_[i] = 0;
  hrBucketSec_ = 0;
  hrBucketInit_ = false;
  hrRunActive_ = hrSustainedNow_ = false;
  hrRunStart_ = 0;
}

uint8_t RiskEngine::reasonsAt(Risk l) const {
  uint8_t bits = 0;
  for (int i = 0; i < WHY_COUNT; ++i)
    if (reasonLvl_[i] > 0 && reasonLvl_[i] >= (uint8_t)l) bits |= (uint8_t)(1u << i);
  return bits;
}

uint8_t RiskEngine::why() const {
  if (level_ == Risk::Ok) return 0;
  const uint8_t a = reasonsAt(level_);
  if (a) return a;
  return (uint8_t)(latched_ | reasonsAt(Risk::Caution));
}

bool RiskEngine::takeChange(Risk& prev, Risk& now) {
  if (!changed_) return false;
  changed_ = false;
  prev = prev_;
  now = level_;
  return true;
}

void RiskEngine::update(const RiskInputs& in, uint32_t now) {
  // ---- sustained high trusted HR (ACGIH: HR > 180 - age for several minutes) --
  const float hrLim = RISK_HR_LIMIT_BASE - in.age;
  const uint32_t bucketMs = RISK_HR_WINDOW_MS / kHrBuckets;
  const uint32_t bsec = now / bucketMs;
  if (!hrBucketInit_) {
    hrBucketSec_ = bsec;
    hrBucketInit_ = true;
  }
  if (bsec != hrBucketSec_) {  // clear the buckets that slid out of the window
    uint32_t steps = bsec - hrBucketSec_;
    if (steps > (uint32_t)kHrBuckets) steps = kHrBuckets;
    for (uint32_t k = 1; k <= steps; ++k) hrHigh_[(hrBucketSec_ + k) % kHrBuckets] = 0;
    hrBucketSec_ = bsec;
  }
  if (in.removed) {
    hrClear();
  } else if (isNum(in.hrTrusted)) {
    haveTrusted_ = true;
    lastTrustedMs_ = now;
    if (in.hrTrusted >= hrLim) {
      if (!hrRunActive_) {
        hrRunActive_ = true;
        hrRunStart_ = now;
      }
      uint8_t& b = hrHigh_[bsec % kHrBuckets];
      if (b < 255) ++b;
    } else {
      hrRunActive_ = false;  // one trusted sample below the limit breaks the run
    }
  } else if (hrRunActive_ && (!haveTrusted_ || now - lastTrustedMs_ > RISK_HR_GAP_MS)) {
    hrRunActive_ = false;
  }
  int nHigh = 0;
  for (int i = 0; i < kHrBuckets; ++i) nHigh += hrHigh_[i];
  hrSustainedNow_ = hrRunActive_ && now - hrRunStart_ >= RISK_HR_SUSTAIN_MS && nHigh >= RISK_HR_MIN_TRUSTED_S;

  // ---- raw level per reason -------------------------------------------------
  reasonLvl_[0] = lvl3(in.psi, RISK_PSI_CAUTION, RISK_PSI_WARNING, RISK_PSI_DANGER);
  float sd = isNum(in.coreVar) && in.coreVar > 0 ? sqrtf(in.coreVar) : 0.0f;
  if (sd < RISK_CORE_SD_FLOOR) sd = RISK_CORE_SD_FLOOR;
  coreRisk_ = isNum(in.core) ? in.core + sd : NAN;
  reasonLvl_[1] = lvl3(coreRisk_, RISK_CORE_CAUTION, RISK_CORE_WARNING, RISK_CORE_DANGER);
#if !RISK_CORE_DANGER_ON_UPPER
  // Danger (stop work, robot) on the estimate itself (coreDanger: the danger guard of
  // mode 1, else core); the SD margin only makes caution / warning earlier (precaution
  // without a day of false "danger").
  {
    const float cd = isNum(in.coreDanger) ? in.coreDanger : in.core;
    if (reasonLvl_[1] == 3) reasonLvl_[1] = 2;
    if (cd >= RISK_CORE_DANGER) reasonLvl_[1] = 3;
  }
#endif
  if (in.coreDangerHold && reasonLvl_[1] == 3) reasonLvl_[1] = 2;
  reasonLvl_[2] = hrSustainedNow_ ? 3 : 0;
  uint8_t w = 0;
  if (isNum(in.wbgt) && isNum(in.wbgtLim)) {
    if (in.wbgt > in.wbgtLim)
      w = 2;
    else if (in.wbgt > in.wbgtLim - RISK_WBGT_CAUTION_MARGIN)
      w = 1;
  }
#if RISK_WORKLOAD_RULE
  if (in.workload && w < 2) w = 2;
#endif
  reasonLvl_[3] = w;
  uint8_t h = 0;
  if (isNum(in.hi)) {
    if (in.hi >= RISK_HI_WARNING)
      h = 2;
    else if (in.hi >= RISK_HI_CAUTION)
      h = 1;
  }
  reasonLvl_[4] = h;
  const bool notResting = !in.actKnown || in.act != ActLevel::Rest;
  reasonLvl_[5] = (isNum(in.skin) && in.skin >= RISK_SKIN_WARNING && notResting) ? 2 : 0;
  reasonLvl_[6] = in.sun > 2 ? 2 : in.sun;  // environment reason: at most warning (go to the shade)
  if (in.removed || !RISK_BODY_REASONS) {  // RISK_BODY_REASONS 0 = ablation: environment rules alone
    for (int i = 0; i < WHY_COUNT; ++i)
      if (WHY_BODY & (1u << i)) reasonLvl_[i] = 0;
  }
  uint8_t r = 0;
  for (int i = 0; i < WHY_COUNT; ++i)
    if (reasonLvl_[i] > r) r = reasonLvl_[i];
  raw_ = (Risk)r;

  // ---- band removed: body reasons are dropped AT ONCE (no 120 s hold) ----------
  // A removed band measures no body, so a level and a why list held up by a body
  // reason (e.g. danger from core) must not stay for the de-escalation hold:
  // the latched body reasons are cleared and the level falls straight to the
  // environment-only raw level (docs/ALGORITHMS.md section 8, docs/HUB.md rule 3).
  const bool removedEdge = in.removed && !removedPrev_;
  removedPrev_ = in.removed;
  if (removedEdge) {
    latched_ &= (uint8_t)~WHY_BODY;
    belowActive_ = false;
    if (raw_ < level_) {
      prev_ = level_;
      level_ = raw_;
      changed_ = true;
      latched_ = reasonsAt(level_);
    }
  }

  // ---- hysteresis -------------------------------------------------------------
  for (int l = 1; l <= 3; ++l) {
    if (r >= l) {
      if (!aboveActive_[l]) {
        aboveActive_[l] = true;
        aboveSince_[l] = now;
      }
    } else {
      aboveActive_[l] = false;
    }
  }
  int target = (int)level_;
  for (int l = 3; l > (int)level_; --l) {
    if (aboveActive_[l] && now - aboveSince_[l] >= RISK_ESCALATE_MS) {
      target = l;
      break;
    }
  }
  if (target > (int)level_) {
    prev_ = level_;
    level_ = (Risk)target;
    changed_ = true;
    belowActive_ = false;
    latched_ = reasonsAt(level_);
    return;
  }
  if (r < (uint8_t)level_) {
    if (!belowActive_) {
      belowActive_ = true;
      belowSince_ = now;
      maxRawBelow_ = raw_;
    } else if (raw_ > maxRawBelow_) {
      maxRawBelow_ = raw_;
    }
    if (now - belowSince_ >= RISK_DEESCALATE_MS) {
      prev_ = level_;
      level_ = maxRawBelow_;
      changed_ = true;
      belowActive_ = false;
      latched_ = reasonsAt(level_);
    }
  } else {
    belowActive_ = false;
  }
}

// ------------------------------------------------------------ alerts --------
void AlertPolicy::reset() {
  last_ = Risk::Ok;
  pending_ = false;
  haveAlert_ = false;
  lastAlertMs_ = 0;
}

VibePattern AlertPolicy::update(Risk level, bool removed, bool slowDanger, uint32_t now) {
  if (level > last_)
    pending_ = true;
  else if (level < last_)
    pending_ = false;
  last_ = level;
  if (level == Risk::Ok) {
    pending_ = false;
    return VibePattern::None;
  }
  if (removed) return VibePattern::None;
  VibePattern p = VibePattern::None;
  if (pending_) {
    pending_ = false;
    p = level == Risk::Danger ? VibePattern::Danger
                              : (level == Risk::Warning ? VibePattern::Warning : VibePattern::Caution);
  } else if (haveAlert_ && level == Risk::Warning && now - lastAlertMs_ >= VIB_WARNING_REPEAT_MS) {
    p = VibePattern::Warning;
  } else if (haveAlert_ && level == Risk::Danger &&
             now - lastAlertMs_ >= (slowDanger ? VIB_DANGER_REPEAT_SLOW_MS : VIB_DANGER_REPEAT_MS)) {
    p = VibePattern::Danger;
  }
  if (p != VibePattern::None) {
    haveAlert_ = true;
    lastAlertMs_ = now;
  }
  return p;
}

// ------------------------------------------------------------ vibration -----
void VibeRunner::shape(VibePattern p, uint8_t& n, uint32_t& onMs) {
  switch (p) {
    case VibePattern::Caution: n = VIB_CAUTION_N; onMs = VIB_CAUTION_ON_MS; return;
    case VibePattern::Warning: n = VIB_WARNING_N; onMs = VIB_WARNING_ON_MS; return;
    case VibePattern::Danger: n = VIB_DANGER_N; onMs = VIB_DANGER_ON_MS; return;
    case VibePattern::Test: n = VIB_TEST_N; onMs = VIB_TEST_ON_MS; return;
    case VibePattern::None: break;
  }
  n = 0;
  onMs = 0;
}

void VibeRunner::start(VibePattern p, uint32_t now) {
  shape(p, n_, onMs_);
  pattern_ = n_ ? p : VibePattern::None;
  startMs_ = now;
}

void VibeRunner::stop() {
  pattern_ = VibePattern::None;
  n_ = 0;
  onMs_ = 0;
  startMs_ = 0;
}

bool VibeRunner::update(uint32_t now) {
  if (pattern_ == VibePattern::None) return false;
  const uint32_t el = now - startMs_;
  const uint32_t period = onMs_ + VIB_GAP_MS;
  if (el / period >= n_) {
    stop();
    return false;
  }
  return (el % period) < onMs_;
}

}  // namespace core
