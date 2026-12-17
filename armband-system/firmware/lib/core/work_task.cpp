// work_task.cpp - see work_task.h.
#include "work_task.h"

#include <string.h>

namespace core {

namespace {
const float kRad2Deg = 57.2957795f;
const int kLagMin = 7, kLagMax = 25;  // 3.57 .. 1.0 Hz at 25 Hz
const int kSmooth = 2;                // swing: 5-sample (200 ms) moving average

inline float clamp1(float c) { return c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c); }

// Rhythm of ac[kLagMin..kLagMax] (ac[kLagMin-1], ac[kLagMax+1] filled too): the SHORTEST lag
// that is a local peak within kPeakShare of the best one (the fundamental, not a multiple:
// hammer impacts sampled at 25 Hz alternate in size and make lag 2T the highest), refined by
// a parabola.
const float kPeakShare = 0.6f;
void bestLag(const float* ac, float& peak, float& hz) {
  int top = kLagMin;
  for (int L = kLagMin; L <= kLagMax; ++L)
    if (ac[L] > ac[top]) top = L;
  int best = top;
  for (int L = kLagMin; L < top; ++L)
    if (ac[L] >= ac[L - 1] && ac[L] >= ac[L + 1] && ac[L] >= kPeakShare * ac[top]) {
      best = L;
      break;
    }
  float lag = (float)best;
  const float d = ac[best - 1] - 2.0f * ac[best] + ac[best + 1];
  if (d < -1e-6f) {
    const float off = 0.5f * (ac[best - 1] - ac[best + 1]) / d;
    if (off > -0.5f && off < 0.5f) lag += off;
  }
  peak = ac[best];
  hz = (float)WorkTaskDetector::FS / lag;
}
}  // namespace

const char* workTaskName(WorkTask t) {
  switch (t) {
    case WorkTask::Hammer: return "hammer";
    case WorkTask::Carry: return "carry";
    default: return nullptr;
  }
}

WorkTaskDetector::WorkTaskDetector() {
  setStandRef(nullptr);
  reset();
}

void WorkTaskDetector::reset() {
  n_ = 0;
  f_ = WorkFeatures();
  cur_ = raw_ = cand_ = WorkTask::None;
  candN_ = offN_ = 0;
}

void WorkTaskDetector::setStandRef(const float* v) {
  hasRef_ = false;
  ref_[0] = ref_[1] = ref_[2] = 0;
  if (!v) return;
  const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (!(n > 0.5f)) return;
  for (int i = 0; i < 3; ++i) ref_[i] = v[i] / n;
  hasRef_ = true;
}

void WorkTaskDetector::computeFeatures(const float (*ring)[3], int start, const float* ref, WorkFeatures& f) {
  f = WorkFeatures();
  float m[WIN], srt[WIN];
  float sum[3] = {0, 0, 0};
  double ms = 0, jerk = 0;
  for (int j = 0; j < WIN; ++j) {
    const float* v = ring[(start + j) % WIN];
    m[j] = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    ms += m[j];
    for (int c = 0; c < 3; ++c) sum[c] += v[c];
    if (j) {
      const float* p = ring[(start + j - 1) % WIN];
      const float dx = v[0] - p[0], dy = v[1] - p[1], dz = v[2] - p[2];
      jerk += sqrtf(dx * dx + dy * dy + dz * dz);
    }
  }
  f.jerk = (float)(jerk / (WIN - 1));

  // p90 - p10 of |a| (insertion sort of 100 values, once a second)
  memcpy(srt, m, sizeof(srt));
  for (int i = 1; i < WIN; ++i) {
    const float x = srt[i];
    int k = i - 1;
    while (k >= 0 && srt[k] > x) {
      srt[k + 1] = srt[k];
      --k;
    }
    srt[k + 1] = x;
  }
  f.magRange = srt[(WIN * 9) / 10] - srt[WIN / 10];

  // rhythm of |a| (steps) and of the 3-axis vector (the arm's own swing)
  const double mean = ms / WIN;
  const float mu[3] = {sum[0] / WIN, sum[1] / WIN, sum[2] / WIN};
  double denM = 1e-9, denV = 1e-9;
  for (int j = 0; j < WIN; ++j) {
    const float* v = ring[(start + j) % WIN];
    denM += (m[j] - mean) * (m[j] - mean);
    for (int c = 0; c < 3; ++c) denV += (double)(v[c] - mu[c]) * (v[c] - mu[c]);
  }
  f.dynRms = (float)sqrt(denV / WIN);
  float acM[kLagMax + 2], acV[kLagMax + 2];
  for (int L = kLagMin - 1; L <= kLagMax + 1; ++L) {
    double cm = 0, cv = 0;
    for (int j = 0; j + L < WIN; ++j) {
      cm += (m[j] - mean) * (m[j + L] - mean);
      const float* p = ring[(start + j) % WIN];
      const float* q = ring[(start + j + L) % WIN];
      for (int c = 0; c < 3; ++c) cv += (double)(p[c] - mu[c]) * (q[c] - mu[c]);
    }
    acM[L] = (float)(cm / denM);
    acV[L] = (float)(cv / denV);
  }
  bestLag(acM, f.stepAc, f.stepHz);
  bestLag(acV, f.armAc, f.armHz);

  // gait index: walking / running swing the arm once per two steps (see work_task.h)
  f.gait = 0;
  if (f.stepAc >= WT_GAIT_STEP_AC && f.stepHz > 0) {
    const int T = (int)lroundf((float)FS / f.stepHz);
    if (T >= 1 && 2 * T <= WIN - 20) {
      double c1 = 0, c2 = 0;
      for (int j = 0; j + 2 * T < WIN; ++j) {
        const float* p = ring[(start + j) % WIN];
        const float* q1 = ring[(start + j + T) % WIN];
        const float* q2 = ring[(start + j + 2 * T) % WIN];
        for (int c = 0; c < 3; ++c) {
          c1 += (double)(p[c] - mu[c]) * (q1[c] - mu[c]);
          c2 += (double)(p[c] - mu[c]) * (q2[c] - mu[c]);
        }
      }
      const double n = (double)(WIN - 2 * T), var = denV / WIN;  // same pairs at both lags
      f.gait = (float)((c2 - c1) / n / var);
    }
  }

  // window mean direction, arm swing around it, tilt from the stand reference
  const float sn = sqrtf(sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]);
  if (!(sn > 1e-6f)) return;
  const float u[3] = {sum[0] / sn, sum[1] / sn, sum[2] / sn};
  double sq = 0;
  int cnt = 0;
  for (int j = kSmooth; j < WIN - kSmooth; ++j) {
    float s[3] = {0, 0, 0};
    for (int k = -kSmooth; k <= kSmooth; ++k) {
      const float* v = ring[(start + j + k) % WIN];
      for (int c = 0; c < 3; ++c) s[c] += v[c];
    }
    const float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    if (!(n > 1e-6f)) continue;
    const float ang = acosf(clamp1((s[0] * u[0] + s[1] * u[1] + s[2] * u[2]) / n));
    sq += (double)ang * ang;
    ++cnt;
  }
  if (cnt) f.swingDeg = (float)sqrt(sq / cnt) * kRad2Deg;
  if (ref) f.tiltDeg = acosf(clamp1(u[0] * ref[0] + u[1] * ref[1] + u[2] * ref[2])) * kRad2Deg;
}

WorkTask WorkTaskDetector::classify(const WorkFeatures& f) {
  if (f.armAc >= WT_HAM_AC_MIN && f.armHz >= WT_HAM_HZ_MIN && f.armHz <= WT_HAM_HZ_MAX && f.dynRms >= WT_HAM_DYN_G &&
      f.jerk >= WT_HAM_JERK_G && f.gait < WT_GAIT_MAX && f.moving != 1)
    return WorkTask::Hammer;
  if (isfinite(f.tiltDeg) && f.stepAc >= WT_CARRY_AC_MIN && f.stepHz >= WT_CARRY_HZ_MIN &&
      f.stepHz <= WT_CARRY_HZ_MAX && f.magRange >= WT_CARRY_RANGE_MIN_G && f.magRange < WT_CARRY_RANGE_MAX_G &&
      f.swingDeg <= WT_CARRY_SWING_DEG && f.jerk < WT_HAM_JERK_G && f.tiltDeg >= WT_CARRY_TILT_MIN_DEG &&
      f.tiltDeg <= WT_CARRY_TILT_MAX_DEG)
    return WorkTask::Carry;
  return WorkTask::None;
}

bool WorkTaskDetector::push(float ax, float ay, float az) {
  float* s = a_[n_ % WIN];
  s[0] = ax;
  s[1] = ay;
  s[2] = az;
  ++n_;
  if (n_ < (uint32_t)WIN || (n_ - WIN) % HOP != 0) return false;
  computeFeatures(a_, (int)(n_ % WIN), hasRef_ ? ref_ : nullptr, f_);
  f_.moving = moving_;
  raw_ = classify(f_);
  if (raw_ == cur_) {
    candN_ = offN_ = 0;
  } else if (raw_ == WorkTask::None) {  // the running task paused
    candN_ = 0;
    if (++offN_ >= WT_CLEAR_WINDOWS) {
      cur_ = WorkTask::None;
      offN_ = 0;
    }
  } else {  // another task: it must hold WT_SET_WINDOWS windows
    if (raw_ == cand_)
      ++candN_;
    else {
      cand_ = raw_;
      candN_ = 1;
    }
    if (candN_ >= WT_SET_WINDOWS) {
      cur_ = raw_;
      candN_ = offN_ = 0;
    }
  }
  return true;
}

// ---- PosMotion ----------------------------------------------------------------
void PosMotion::push(float d, uint32_t now) {
  if (d >= 0 && d <= 200) push(d, 0.0f, now);
}

void PosMotion::push(float x, float y, uint32_t now) {
  if (!(fabsf(x) <= 500 && fabsf(y) <= 500)) return;
  d_[head_] = x;
  y_[head_] = y;
  t_[head_] = now;
  head_ = (head_ + 1) % kN;
  if (n_ < kN) ++n_;
  last_ = now;
}

float PosMotion::spread(uint32_t now) const {
  // samples inside the window, oldest first
  int idx[kN], m = 0;
  for (int i = 0; i < n_; ++i) {
    const int k = (head_ - n_ + i + kN) % kN;
    if (now - t_[k] <= POS_WIN_MS) idx[m++] = k;
  }
  if (m < 3) return NAN;
  float x[kN], y[kN], maxSq = 0;
  for (int i = 0; i + 2 < m; ++i) {
    auto med = [&](const float* v) {
      float a = v[idx[i]], b = v[idx[i+1]], c = v[idx[i+2]];
      return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
    };
    x[i] = med(d_);
    y[i] = med(y_);
    for (int j = 0; j < i; ++j) {
      const float dx = x[i]-x[j], dy = y[i]-y[j];
      maxSq = fmaxf(maxSq, dx*dx + dy*dy);
    }
  }
  return sqrtf(maxSq);
}

int8_t PosMotion::moving(uint32_t now) const {
  if (!fresh(now)) return -1;
  const float s = spread(now);
  if (!isfinite(s)) return -1;
  return s >= POS_MOVE_M ? 1 : 0;
}

}  // namespace core
