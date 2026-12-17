#include "ppg_hr.h"

#include <math.h>

#include "core_types.h"

namespace core {

static const float kPi = 3.14159265f;

void Biquad::setLowpass(float fs, float fc, float q) {
  const float w0 = 2.0f * kPi * fc / fs;
  const float cw = cosf(w0), alpha = sinf(w0) / (2.0f * q);
  const float a0 = 1.0f + alpha;
  b0 = (1.0f - cw) * 0.5f / a0;
  b1 = (1.0f - cw) / a0;
  b2 = b0;
  a1 = -2.0f * cw / a0;
  a2 = (1.0f - alpha) / a0;
  reset();
}

void Biquad::setHighpass(float fs, float fc, float q) {
  const float w0 = 2.0f * kPi * fc / fs;
  const float cw = cosf(w0), alpha = sinf(w0) / (2.0f * q);
  const float a0 = 1.0f + alpha;
  b0 = (1.0f + cw) * 0.5f / a0;
  b1 = -(1.0f + cw) / a0;
  b2 = b0;
  a1 = -2.0f * cw / a0;
  a2 = (1.0f - alpha) / a0;
  reset();
}

float medianSmall(const float* v, int n) {
  if (n <= 0) return NAN;
  float t[16];
  if (n > 16) n = 16;
  for (int i = 0; i < n; ++i) {
    float x = v[i];
    int j = i - 1;
    while (j >= 0 && t[j] > x) {
      t[j + 1] = t[j];
      --j;
    }
    t[j + 1] = x;
  }
  return (n & 1) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
}

static float emaAlpha(float fs, float tauS) { return 1.0f - expf(-1.0f / (fs * tauS)); }

PpgHr::PpgHr() { reset(PPG_FS_HZ); }

void PpgHr::reset(float fsHz) {
  fs_ = fsHz > 0 ? fsHz : (float)PPG_FS_HZ;
  aDc_ = emaAlpha(fs_, PPG_DC_TAU_S);
  aMotWin_ = emaAlpha(fs_, PPG_MOTION_TAU_S);
  aMotGate_ = emaAlpha(fs_, PPG_GATE_TAU_S);
  envDecay_ = powf(0.5f, 1.0f / (fs_ * PPG_ENV_HALF_S));
  hp_.setHighpass(fs_, PPG_HP_HZ, 0.70710678f);
  lp_.setLowpass(fs_, PPG_LP_HZ, 0.70710678f);
  n_ = 0;
  baseN_ = 0;
  settleUntil_ = (uint32_t)(PPG_SETTLE_S * fs_);
  dcInit_ = false;
  dc_ = 0;
  y0_ = y1_ = 0;
  hist_ = 0;
  envPos_ = envNeg_ = 0;
  motWin_ = motGate_ = 0;
  lastGatedN_ = 0;
  offSkin_ = false;
  resetBeats();
}

void PpgHr::resetBeats() {
  lastPeakValid_ = prevPeakValid_ = lastIbiPushed_ = lastMerged_ = false;
  rawN_ = 0;
  lastPeakT_ = lastPeakV_ = prevPeakT_ = 0;
  ibiCount_ = ibiHead_ = 0;
  beats_ = 0;
  hr_ = NAN;
  q_ = 0;
  pi_ = 0;
  medIbi_ = NAN;
  ok_ = false;
  motionHeavy_ = false;
  nFresh_ = 0;
}

float PpgHr::motionRms() const { return sqrtf(motWin_); }

void PpgHr::pushIbi(float ibi, float tEnd) {
  ibi_[ibiHead_] = ibi;
  ibiT_[ibiHead_] = tEnd;
  ibiHead_ = (ibiHead_ + 1) % PPG_IBI_N;
  if (ibiCount_ < PPG_IBI_N) ++ibiCount_;
}

static bool alternates(const float* r) {  // r[0..3] short/long/short/long (or long/short/...)
  for (int i = 0; i < 3; ++i) {
    const float a = r[i], b = r[i + 1];
    const float sh = a < b ? a : b, lo = a < b ? b : a;
    if (!(sh < PPG_ALT_PERSIST_FRAC * lo)) return false;
  }
  if (!((r[1] - r[0]) * (r[2] - r[1]) < 0 && (r[2] - r[1]) * (r[3] - r[2]) < 0)) return false;
  const float s1 = r[0] + r[1], s2 = r[2] + r[3];
  return fabsf(s2 - s1) <= 0.15f * s2;
}

void PpgHr::acceptIbi(float ibi, float tEnd) {
  if (!lastIbiPushed_) rawN_ = 0;  // keep only consecutive IBIs
  if (rawN_ == 4) {
    for (int i = 0; i < 3; ++i) raw_[i] = raw_[i + 1];
    rawN_ = 3;
  }
  raw_[rawN_++] = ibi;
  if (lastIbiPushed_ && !lastMerged_ && ibiCount_ > 0) {
    const float p = ibi_[(ibiHead_ + PPG_IBI_N - 1) % PPG_IBI_N];
    const float sh = p < ibi ? p : ibi, lo = p < ibi ? ibi : p, sum = p + ibi;
    if (sum <= PPG_IBI_MAX_S) {
      bool merge = false;
      if (sh < PPG_ALT_SHORT_FRAC * lo && isNum(medIbi_) && nFresh_ >= PPG_IBI_MIN_COUNT) {
        merge = fabsf(sum - medIbi_) <= PPG_ALT_SUM_TOL * medIbi_ ||
                fabsf(sum - 2.0f * medIbi_) <= PPG_ALT_SUM_TOL * 2.0f * medIbi_;
      }
      if (!merge && rawN_ == 4) merge = alternates(raw_);
      if (merge) {
        popIbi();
        pushIbi(sum, tEnd);
        prevPeakT_ = tEnd - sum;  // the merged IBI starts at the primary peak before the pair
        lastMerged_ = true;
        lastIbiPushed_ = true;
        return;
      }
    }
  }
  pushIbi(ibi, tEnd);
  lastMerged_ = false;
  lastIbiPushed_ = true;
}

void PpgHr::popIbi() {
  if (ibiCount_ <= 0) return;
  ibiHead_ = (ibiHead_ + PPG_IBI_N - 1) % PPG_IBI_N;
  --ibiCount_;
}

float PpgHr::refractory() const {
  if (isNum(medIbi_) && nFresh_ >= PPG_IBI_MIN_COUNT)
    return clampf(0.55f * medIbi_, PPG_REFRACTORY_S, PPG_REFRACTORY_MAX_S);
  return PPG_REFRACTORY_S;
}

void PpgHr::rebase() {
  // Keep float time stamps small (float has 24 bits of mantissa).
  const uint32_t shiftN = 25000;
  baseN_ += shiftN;
  const float s = shiftN / fs_;
  lastPeakT_ -= s;
  prevPeakT_ -= s;
  for (int i = 0; i < PPG_IBI_N; ++i) ibiT_[i] -= s;
}

void PpgHr::push(uint32_t ir, float motionG) {
  ++n_;
  if (n_ - baseN_ >= 30000u) rebase();
  const float t = (float)(n_ - baseN_) / fs_;
  const float x = (float)ir;

  // Motion energy: long window (quality) and short envelope (beat gate).
  const float m2 = motionG * motionG;
  motWin_ += aMotWin_ * (m2 - motWin_);
  motGate_ += aMotGate_ * (m2 - motGate_);
  const bool gated = motGate_ >= PPG_MOTION_GATE_G * PPG_MOTION_GATE_G;
  if (gated) {
    lastGatedN_ = n_;
    lastPeakValid_ = false;  // an IBI must not span a gated stretch
    prevPeakValid_ = false;
    lastIbiPushed_ = false;
    lastMerged_ = false;
  }

  // DC tracker + off-skin detection.
  if (!dcInit_) {
    dc_ = x;
    dcInit_ = true;
  } else {
    dc_ += aDc_ * (x - dc_);
  }
  if (offSkin_ && x >= PPG_OFFSKIN_IR) dc_ = x;  // contact again: snap the DC
  if (dc_ < PPG_OFFSKIN_IR) {
    if (!offSkin_) {
      offSkin_ = true;
      resetBeats();
    }
    hist_ = 0;
    hr_ = NAN;
    q_ = 0;
    ok_ = false;
    pi_ = 0;
    nFresh_ = 0;
    return;
  }
  if (offSkin_) {
    offSkin_ = false;
    hp_.reset();
    lp_.reset();
    hist_ = 0;
    envPos_ = envNeg_ = 0;
    settleUntil_ = n_ + (uint32_t)(PPG_SETTLE_S * fs_);
  }

  // Invert (more blood = more absorption = less IR), band-pass.
  const float xa = -(x - dc_);
  const float y = lp_.step(hp_.step(xa));

  envPos_ = fmaxf(y, envPos_ * envDecay_);
  envNeg_ = fmaxf(-y, envNeg_ * envDecay_);
  pi_ = dc_ > 0 ? (envPos_ + envNeg_) / dc_ : 0;

  // Local maximum at y[n-1]?
  if (n_ >= settleUntil_ && hist_ >= 2 && !gated) {
    if (y1_ > y0_ && y1_ >= y && y1_ > PPG_THR_FRAC * envPos_ && y1_ > PPG_MIN_AMP_FRAC * dc_) {
      const float den = y0_ - 2.0f * y1_ + y;
      float d = (den < 0.0f) ? 0.5f * (y0_ - y) / den : 0.0f;
      d = clampf(d, -0.5f, 0.5f);
      const float tp = ((float)(n_ - 1 - baseN_) + d) / fs_;
      if (lastPeakValid_) {
        const float ibi = tp - lastPeakT_;
        if (ibi < refractory()) {
          // Two candidates inside the refractory time: keep the taller one.
          if (y1_ > lastPeakV_) {
            if (lastIbiPushed_) popIbi();
            lastIbiPushed_ = false;
            lastPeakT_ = tp;
            lastPeakV_ = y1_;
            lastMerged_ = false;
            rawN_ = 0;
            if (prevPeakValid_) {
              const float ibi2 = tp - prevPeakT_;
              if (ibi2 >= PPG_IBI_MIN_S && ibi2 <= PPG_IBI_MAX_S) {
                pushIbi(ibi2, tp);
                lastIbiPushed_ = true;
              }
            }
          }
        } else {
          prevPeakT_ = lastPeakT_;
          prevPeakValid_ = true;
          lastPeakT_ = tp;
          lastPeakV_ = y1_;
          if (ibi >= PPG_IBI_MIN_S && ibi <= PPG_IBI_MAX_S) {
            acceptIbi(ibi, tp);
            ++beats_;
          } else {
            lastIbiPushed_ = false;
            lastMerged_ = false;
          }
        }
      } else {
        lastPeakT_ = tp;
        lastPeakV_ = y1_;
        lastPeakValid_ = true;
        prevPeakValid_ = false;
        lastIbiPushed_ = false;
      }
    }
  }
  y0_ = y1_;
  y1_ = y;
  if (hist_ < 2) ++hist_;

  evaluate(t);
}

void PpgHr::evaluate(float tNow) {
  float fresh[PPG_IBI_N];
  int nf = 0;
  for (int k = 0; k < ibiCount_; ++k) {
    const int i = (ibiHead_ + PPG_IBI_N - 1 - k) % PPG_IBI_N;
    if (tNow - ibiT_[i] <= PPG_IBI_MAX_AGE_S) fresh[nf++] = ibi_[i];
  }
  nFresh_ = nf;
  const float rms = sqrtf(motWin_);
  const bool recentGate = lastGatedN_ != 0 && (n_ - lastGatedN_) < (uint32_t)(2.0f * fs_);
  motionHeavy_ = rms >= PPG_MOTION_HEAVY_G || recentGate;

  if (nf < PPG_IBI_MIN_COUNT) {
    hr_ = NAN;
    q_ = 0;
    ok_ = false;
    return;
  }
  const float med = medianSmall(fresh, nf);
  medIbi_ = med;
  hr_ = 60.0f / med;

  float dev[PPG_IBI_N];
  for (int i = 0; i < nf; ++i) dev[i] = fabsf(fresh[i] - med);
  const float rel = medianSmall(dev, nf) / med;
  const float qc =
      clampf(1.0f - (rel - PPG_IBI_RELMAD_GOOD) / (PPG_IBI_RELMAD_BAD - PPG_IBI_RELMAD_GOOD), 0, 1);
  const float qn = clampf((float)nf / (float)PPG_IBI_FULL_COUNT, 0, 1);
  float qp = 1.0f;
  if (pi_ < PPG_PI_MIN)
    qp = pi_ / PPG_PI_MIN;
  else if (pi_ > PPG_PI_MAX)
    qp = clampf(1.0f - (pi_ - PPG_PI_MAX) / PPG_PI_MAX, 0, 1);
  const float qm = clampf(1.0f - (rms - PPG_MOTION_LO_G) / (PPG_MOTION_HI_G - PPG_MOTION_LO_G), 0, 1);
  q_ = qc * qn * qp * qm;
  ok_ = q_ >= HR_Q_MIN && !motionHeavy_;
}

}  // namespace core
