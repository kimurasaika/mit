#include "sun_exposure.h"

#include <math.h>

namespace core {

void SunExposure::reset() {
  for (int i = 0; i < SUN_MEDIAN_S; ++i) ring_[i] = NAN;
  ringN_ = ringHead_ = 0;
  mv_ = NAN;
  haveMv_ = bright_ = false;
  minuteStartMs_ = 0;
  minuteInit_ = false;
  readS_ = brightS_ = 0;
  hiSum_ = 0;
  hiN_ = 0;
  minutes_ = shadeStreak_ = 0;
  lastHi_ = NAN;
  level_ = 0;
  limits(false, ActLevel::Moderate, NAN, cautionMin_, warnMin_);
  breakEdge_ = resetEdge_ = false;
  breakMin_ = resetMin_ = 0;
}

void SunExposure::setThresholds(float onMv, float offMv) {
  if (isNum(onMv) && isNum(offMv) && onMv > offMv) {
    onMv_ = onMv;
    offMv_ = offMv;
  } else {
    onMv_ = SUN_MV_ON;
    offMv_ = SUN_MV_OFF;
  }
}

void SunExposure::limits(bool actKnown, ActLevel act, float hi, int& caution, int& warn) {
  static const int kCaution[4] = {SUN_CAUTION_MIN_LIGHT, SUN_CAUTION_MIN_MODERATE, SUN_CAUTION_MIN_HEAVY,
                                  SUN_CAUTION_MIN_EXTREME};
  static const int kWarn[4] = {SUN_WARN_MIN_LIGHT, SUN_WARN_MIN_MODERATE, SUN_WARN_MIN_HEAVY, SUN_WARN_MIN_EXTREME};
  int row = 1;  // unknown work level -> moderate (as the WBGT limit)
  if (actKnown) row = act == ActLevel::Heavy ? 2 : (act == ActLevel::Moderate ? 1 : 0);
  if (isNum(hi) && hi >= SUN_EXTREME_HI_C && row < 3) ++row;
  caution = kCaution[row];
  warn = kWarn[row];
}

static float median(const float* v, int n) {
  float s[SUN_MEDIAN_S];
  for (int i = 0; i < n; ++i) s[i] = v[i];
  for (int i = 1; i < n; ++i) {  // insertion sort: n <= 9
    const float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      --j;
    }
    s[j + 1] = x;
  }
  return (n & 1) ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

void SunExposure::update(float mv, bool removed, float hi, bool actKnown, ActLevel act, uint32_t now) {
  if (!minuteInit_) {
    minuteInit_ = true;
    minuteStartMs_ = now;
  }
  // ---- minute boundary first: this second belongs to the new minute ----
  if (now - minuteStartMs_ >= 60000u) {
    minuteStartMs_ = (now - minuteStartMs_ > 5u * 60000u) ? now : minuteStartMs_ + 60000u;
    endMinute();
  }
  // ---- this second: median light, bright with hysteresis ----
  if (!removed && isNum(mv)) {
    ring_[ringHead_] = mv;
    ringHead_ = (ringHead_ + 1) % SUN_MEDIAN_S;
    if (ringN_ < SUN_MEDIAN_S) ++ringN_;
    float tmp[SUN_MEDIAN_S];
    for (int i = 0; i < ringN_; ++i) tmp[i] = ring_[i];
    mv_ = median(tmp, ringN_);
    haveMv_ = true;
    bright_ = mv_ >= (bright_ ? offMv_ : onMv_);
    ++readS_;
    if (bright_) ++brightS_;
    if (isNum(hi)) {
      hiSum_ += hi;
      ++hiN_;
    }
  }
  setLevel(actKnown, act, isNum(hi) ? hi : lastHi_);
}

void SunExposure::endMinute() {
  const uint16_t readS = readS_, brightS = brightS_;
  const float hiMean = hiN_ ? hiSum_ / (float)hiN_ : NAN;
  readS_ = brightS_ = 0;
  hiSum_ = 0;
  hiN_ = 0;
  if (readS < SUN_MIN_READ_S) return;  // band off or no light reading most of the minute: skipped
  const float frac = (float)brightS / (float)readS;
  if (frac >= SUN_FRAC_SUN) {
    shadeStreak_ = 0;
    const bool hot = !isNum(hiMean) || hiMean >= SUN_HOT_HI_C;  // no heat index known: counts (safety first)
    if (hot) {
      ++minutes_;
      lastHi_ = hiMean;
    }
  } else if (frac <= SUN_FRAC_SHADE) {
    ++shadeStreak_;
    if (shadeStreak_ >= SUN_RESET_SHADE_MIN && minutes_ > 0) {
      resetEdge_ = true;
      resetMin_ = minutes_;
      minutes_ = 0;
      breakEdge_ = false;  // a break taken before anyone read the edge: nothing to announce
    }
  } else {
    shadeStreak_ = 0;  // mixed sun and shade is not a break
  }
}

void SunExposure::setLevel(bool actKnown, ActLevel act, float hi) {
  limits(actKnown, act, hi, cautionMin_, warnMin_);
  const uint8_t prev = level_;
  level_ = minutes_ >= warnMin_ ? 2 : (minutes_ >= cautionMin_ ? 1 : 0);
  // one break edge per sun streak: a work level going up and down does not repeat it
  if (level_ == 2 && prev < 2 && breakMin_ == 0) {
    breakEdge_ = true;
    breakMin_ = minutes_;
  }
  if (minutes_ == 0) breakMin_ = 0;
}

bool SunExposure::takeBreak(int& m) {
  if (!breakEdge_) return false;
  breakEdge_ = false;
  m = breakMin_;
  return true;
}

bool SunExposure::takeReset(int& afterMin) {
  if (!resetEdge_) return false;
  resetEdge_ = false;
  afterMin = resetMin_;
  return true;
}

}  // namespace core
