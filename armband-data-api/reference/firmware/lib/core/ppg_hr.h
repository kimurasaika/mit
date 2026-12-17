// ppg_hr.h - heart rate + signal quality from raw MAX30102 IR at 25 Hz.
//
// Pipeline (details and sources in docs/ALGORITHMS.md):
//   raw IR -> DC tracker (EMA) -> invert (pulses are DIPS in reflected IR)
//   -> 2nd-order Butterworth high-pass 0.5 Hz + low-pass 4 Hz
//   -> local maxima above an adaptive threshold (fraction of a decaying peak
//      envelope), refractory 0.3..0.5 s, beats rejected while the short-term
//      motion envelope is above the gate
//   -> parabolic interpolation of the peak time (25 Hz is coarse: 40 ms)
//   -> IBIs 0.3..2.0 s kept with their time stamps -> HR = 60 / median(last 8)
//   -> secondary-peak guard: two IBIs that alternate short/long (short < 0.6 long)
//      with a sum near the median (or near 2x a median that is already halved),
//      or 4 IBIs in a row that alternate (short < 0.8 long, equal pair sums),
//      are one beat with its diastolic wave counted: merged into their sum
//   -> quality = consistency(IBI MAD) * count * perfusion(AC/DC) * motion
//
// No heap. All state is fixed-size. Float math only (ESP32-C3 has no FPU, the
// rate is 25 Hz so the cost is negligible).
#pragma once
#include <stdint.h>

#include "config.h"

namespace core {

// Direct form II transposed biquad (RBJ audio-EQ cookbook coefficients).
struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;
  void setLowpass(float fs, float fc, float q);
  void setHighpass(float fs, float fc, float q);
  void reset() { z1 = z2 = 0; }
  float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

class PpgHr {
 public:
  PpgHr();
  void reset(float fsHz = PPG_FS_HZ);

  // One sample. ir = raw counts. motionG = motion magnitude at the same time
  // (| |a| - 1 g |, from Motion::push), 0 if no IMU.
  void push(uint32_t ir, float motionG);

  float hr() const { return hr_; }            // bpm, NAN if none
  float quality() const { return q_; }        // 0..1
  bool ok() const { return ok_; }             // trusted (q >= HR_Q_MIN, motion not heavy)
  bool offSkin() const { return offSkin_; }   // IR DC below PPG_OFFSKIN_IR
  float dc() const { return dc_; }
  float perfusion() const { return pi_; }     // AC peak-to-peak / DC
  float motionRms() const;                    // g, over ~PPG_MOTION_TAU_S
  bool motionHeavy() const { return motionHeavy_; }
  int freshIbiCount() const { return nFresh_; }
  uint32_t beats() const { return beats_; }   // accepted beats since reset (debug)

 private:
  void resetBeats();
  void pushIbi(float ibi, float tEnd);
  void acceptIbi(float ibi, float tEnd);  // pushIbi + secondary-peak merge
  void popIbi();
  void evaluate(float tNow);
  float refractory() const;
  void rebase();

  float fs_;
  float aDc_, aMotWin_, aMotGate_, envDecay_;
  Biquad hp_, lp_;
  uint32_t n_;            // sample counter
  uint32_t baseN_;        // time origin (sample index) for float time stamps
  uint32_t settleUntil_;  // sample index
  bool dcInit_;
  float dc_;
  float y0_, y1_;         // last two filtered samples (y[n-2], y[n-1])
  int hist_;              // how many filtered samples are valid (0..2)
  float envPos_, envNeg_;
  float motWin_, motGate_;
  uint32_t lastGatedN_;
  bool offSkin_;

  // beats
  bool lastPeakValid_, prevPeakValid_, lastIbiPushed_, lastMerged_;
  float raw_[4];  // last consecutive IBIs before merging (secondary-peak guard)
  int rawN_;
  float lastPeakT_, lastPeakV_, prevPeakT_;
  float ibi_[PPG_IBI_N];
  float ibiT_[PPG_IBI_N];
  int ibiCount_, ibiHead_;
  uint32_t beats_;

  // outputs
  float hr_, q_, pi_, medIbi_;
  bool ok_, motionHeavy_;
  int nFresh_;
};

// Median of a small array (copies into a scratch buffer; n <= 16).
float medianSmall(const float* v, int n);

}  // namespace core
