// motion.h - activity (ENMO), work level, rest detection and fall detection
// from the MPU6050 on the upper arm (25 Hz).
//
//   calibration: a_cal = (a - ACC_OFFSET) / ACC_GAIN per axis (config.h, from a
//              6-position check), then |a| is divided by gRef, the mean |a| of
//              still seconds (1-s SD of |a| < 13 mg, van Hees et al. 2014). This
//              removes the static |a| error of an uncalibrated MPU6050 (zero-g
//              offset +-50/80 mg, gain +-3 %) for the orientations seen at rest.
//   ENMO = max(|a|/gRef - 1, 0) per sample (van Hees et al. 2013)
//   act      = mean ENMO over the last ACT_WINDOW_S (10 s), updated every second
//   act_lvl  = thresholds on the ACT_LEVEL_WINDOW_S (60 s) mean, so a normal
//              work/pause cycle does not flip the WBGT limit every few seconds
//   rest     = act < ACT_REST_MAX_G for REST_MIN_S (120 s) -> rest_start;
//              act > REST_END_G for REST_END_S -> rest_end
//   fall     = free fall (|a| < 0.35 g for >= 60 ms), impact (> 2.5 g within 1 s),
//              then stillness (| |a| - 1 | < 0.15 g for 2 s)
#pragma once
#include <stdint.h>

#include "config.h"
#include "core_types.h"
#include "hal.h"

namespace core {

class FallDetector {
 public:
  FallDetector() { reset(); }
  void reset();
  // |a| in g and the sample time. Returns true once when a fall is confirmed.
  bool push(float magG, uint32_t tMs);

 private:
  enum State : uint8_t { Idle, Free, Impact };
  State st_;
  bool inFree_;
  uint32_t freeStart_, freeEnd_, impactT_, stillStart_, lastT_, period_;
  bool freeEnded_, stillRun_, haveLast_;
};

class Motion {
 public:
  Motion() { reset(); }
  void reset();
  void resetRest();  // e.g. when the armband is put back on
  void resetFall() {  // drop a half-detected fall (band handled while put on)
    fall_.reset();
    fallEdge_ = false;
  }

  // One IMU sample. Returns the motion magnitude for the PPG quality /
  // beat gate: | |a| - g_est | where g_est tracks the accelerometer's 1 g.
  float push(const hal::ImuSample& s, uint32_t tMs);

  float act() const { return act_; }            // g, NAN until >= 3 s of data
  float actLevelMean() const { return actLvlMean_; }
  ActLevel level() const { return level_; }
  bool valid() const { return isNum(act_); }
  bool resting() const { return resting_; }
  float lastMag() const { return lastMag_; }
  float gRef() const { return gMag_; }          // |a| of a still device (calibration reference)
  // Consecutive closed seconds that were still enough for "band on a table":
  // SD of |a| < REMOVED_STILL_SD_G and mean ENMO < REMOVED_STILL_ENMO_G.
  int stillSeconds() const { return stillSecs_; }

  // Edge flags, cleared when read.
  bool takeRestStart() { bool r = restStartEdge_; restStartEdge_ = false; return r; }
  bool takeRestEnd() { bool r = restEndEdge_; restEndEdge_ = false; return r; }
  bool takeFall() { bool r = fallEdge_; fallEdge_ = false; return r; }

  // Exposed for tests.
  static ActLevel classify(float enmoG);

 private:
  void closeSecond();

  float gMag_;
  bool gInit_;
  uint16_t gStillN_;
  float lastMag_;
  float secDevSum_, secDevSq_;  // per-second |a| - gMag_ (SD of |a|)
  int stillSecs_;
  // per-second bins
  uint32_t curSec_;
  bool haveSec_;
  float secSum_;
  uint16_t secCnt_;
  float bins_[ACT_LEVEL_WINDOW_S];
  int binCount_, binHead_;
  float act_, actLvlMean_;
  ActLevel level_;
  // rest
  bool resting_;
  uint16_t lowSecs_, highSecs_;
  bool restStartEdge_, restEndEdge_, fallEdge_;
  FallDetector fall_;
};

}  // namespace core
