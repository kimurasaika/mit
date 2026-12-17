// fall_tree.h - impact-window fall classifier (decision tree), 25 Hz.
//
// SafeFlowFall by Korn (team): decision tree trained on the UCI Simulated Falls
// and Daily Living Activities dataset (CC BY 4.0), 25 Hz.
//
// Ported from SafeFlowFall/fall_core.h. Plain C++, no Arduino dependency, so
// the same code runs on the band and in the host tests (test/test_fall).
// The feature arithmetic is unchanged: the tree (fall_tree_model.h) was trained
// on exactly these features. Port changes:
//   - names: namespace core, FallTree / FallTreeResult (core::FallDetector in
//     motion.h is the threshold rule detector), FALL_TREE_* macros;
//   - tracking(): true while a candidate window is being filled (FallFlow
//     waits for the tree's verdict when the threshold rule fires first);
//   - peak search fix: the sketch kept looking for a higher peak for 0.5 s
//     after the LATEST higher peak, so a rising run of peaks could move the
//     window centre (and the verdict) further and further. The SafeFlowFall
//     README states the intended rule: the highest peak in the first 0.5 s
//     after the trigger. The search is now anchored on the trigger sample
//     (verdict at most 0.5 s + 4 s after the trigger).
//
// How it works. Feed every accelerometer sample (g, gravity included, 25 Hz =
// one per IMU_PERIOD_MS = 40 ms; the tree counts samples, not time). When |a|
// reaches FALL_TREE_TRIGGER_G (1.8 g), at least 4 s after reset(), the highest
// |a| in the next 0.5 s becomes the impact. 4 s after the impact the window
// [impact - 4 s, impact + 4 s) is complete and push() returns a verdict with 6
// features:
//   peak_g          |a| at the impact
//   min_before_g    lowest |a| in the 1 s before the impact (free fall)
//   drop_to_peak_g  peak_g - min_before_g
//   std_g           SD of |a| over the 8 s window
//   post_std_g      SD of |a| from 0.5 s to 2.5 s after the impact (lying still?)
//   orientation_change_deg  angle between the mean acceleration vector of the
//                   window's first 1 s and its last 2 s (posture change)
//
// Range: our LIS3DH runs at +-8 g (Korn's sketch used +-16 g). No split needs a
// value above 2 g (largest raw-g split: drop_to_peak_g 1.309 g; trigger 1.8 g),
// so the driver stays at +-8 g. Clipping only lowers peak_g / drop_to_peak_g
// (still far above their splits) and std_g. Hard impacts are rejected by the
// tree at either range: the peak itself lifts std_g above the 0.543 split
// (test/test_fall: an 11 g fall gives std_g 0.78 at +-16 g, 0.70 clipped at
// +-8 g, both "not a fall"); the threshold rule (motion.h) catches those.
//
// RAM: two 256-sample rings, 4 KB.
#pragma once

#include <math.h>
#include <stdint.h>

#include "fall_tree_model.h"

namespace core {

struct FallTreeResult {
  bool isFall;
  float features[FALL_TREE_N_FEATURES];  // peak_g, min_before_g, drop_to_peak_g,
                                         // std_g, post_std_g, orientation_change_deg
  uint32_t peakSample;                   // sample index of the impact
};

class FallTree {
 public:
  static const int FS = 25;                      // Hz, same as training data
  static const int PRE = FALL_TREE_PRE_S * FS;   // samples before the peak
  static const int POST = FALL_TREE_POST_S * FS; // samples after the peak
  static const int WIN = PRE + POST;
  static const int PEAK_SEARCH = FS / 2;         // look for a higher peak for 0.5 s after the trigger
  static const int RING = 256;                   // must be > WIN + PEAK_SEARCH

  FallTree() { reset(); }

  void reset() {
    n_ = 0;
    tracking_ = false;
  }

  // Add one sample in g. Returns true when a candidate window has been
  // classified; the result is written to `out`.
  bool push(float ax, float ay, float az, FallTreeResult& out) {
    const uint32_t i = n_ % RING;
    buf_[i][0] = ax; buf_[i][1] = ay; buf_[i][2] = az;
    const float m = sqrtf(ax * ax + ay * ay + az * az);
    mag_[i] = m;
    const uint32_t idx = n_;
    n_++;

    if (!tracking_) {
      if (idx >= (uint32_t)PRE && m >= FALL_TREE_TRIGGER_G) {
        tracking_ = true;
        trigIdx_ = idx;
        peakIdx_ = idx;
        peakMag_ = m;
      }
      return false;
    }

    // Anchored on the trigger (port fix, see the header comment).
    if (idx <= trigIdx_ + PEAK_SEARCH && m > peakMag_) {
      peakIdx_ = idx;
      peakMag_ = m;
    }
    if (idx < peakIdx_ + POST - 1) return false;   // window not complete yet

    computeFeatures(peakIdx_ - PRE, out.features);
    out.isFall = fallTreePredict(out.features) == 1;
    out.peakSample = peakIdx_;
    tracking_ = false;
    return true;
  }

  // Standard deviation of the magnitude over the last `count` samples.
  float recentStd(int count) const {
    if ((uint32_t)count > n_) count = (int)n_;
    if (count > RING) count = RING;
    if (count < 2) return 0.0f;
    float s = 0, s2 = 0;
    for (int k = 0; k < count; k++) {
      const float v = mag_[(n_ - 1 - k) % RING];
      s += v; s2 += v * v;
    }
    const float mean = s / count;
    const float var = s2 / count - mean * mean;
    return var > 0 ? sqrtf(var) : 0.0f;
  }

  uint32_t samples() const { return n_; }
  bool tracking() const { return tracking_; }

 private:
  // Same arithmetic as window_features() in train_fall_device.py.
  void computeFeatures(uint32_t start, float* f) const {
    const int k = PRE;  // peak position inside the window

    float mn = 1e9f;
    for (int j = k - FS; j <= k; j++) mn = fminf(mn, magAt(start, j));

    double s = 0, s2 = 0;
    for (int j = 0; j < WIN; j++) { const double v = magAt(start, j); s += v; s2 += v * v; }
    const double mean = s / WIN;
    const double var = s2 / WIN - mean * mean;

    const int a0 = k + FS / 2, aN = 2 * FS;
    double ps = 0, ps2 = 0;
    for (int j = a0; j < a0 + aN; j++) { const double v = magAt(start, j); ps += v; ps2 += v * v; }
    const double pmean = ps / aN;
    const double pvar = ps2 / aN - pmean * pmean;

    float st[3] = {0, 0, 0}, en[3] = {0, 0, 0};
    for (int j = 0; j < FS; j++)
      for (int c = 0; c < 3; c++) st[c] += accAt(start, j, c) / FS;
    for (int j = WIN - 2 * FS; j < WIN; j++)
      for (int c = 0; c < 3; c++) en[c] += accAt(start, j, c) / (2 * FS);
    const float dot = st[0] * en[0] + st[1] * en[1] + st[2] * en[2];
    const float ns = sqrtf(st[0] * st[0] + st[1] * st[1] + st[2] * st[2]);
    const float ne = sqrtf(en[0] * en[0] + en[1] * en[1] + en[2] * en[2]);
    float c = dot / (ns * ne + 1e-9f);
    c = fmaxf(-1.0f, fminf(1.0f, c));

    const float peak = magAt(start, k);
    f[0] = peak;
    f[1] = mn;
    f[2] = peak - mn;
    f[3] = var > 0 ? (float)sqrt(var) : 0.0f;
    f[4] = pvar > 0 ? (float)sqrt(pvar) : 0.0f;
    f[5] = acosf(c) * 57.2957795f;
  }

  float magAt(uint32_t start, int j) const { return mag_[(start + j) % RING]; }
  float accAt(uint32_t start, int j, int c) const { return buf_[(start + j) % RING][c]; }

  float buf_[RING][3];
  float mag_[RING];
  uint32_t n_;
  bool tracking_;
  uint32_t trigIdx_;
  uint32_t peakIdx_;
  float peakMag_;
};

}  // namespace core
