// work_task.h - rule-based construction work tasks from the upper-arm accelerometer [est].
//
// The team's task tree (task_core.h) knows still / walking / fast and reads hammering
// as "walking". This adds two site tasks, from the same 25 Hz samples (ACC_OFFSET/GAIN
// applied), on a 4 s window every 1 s:
//
//   hammer  repeated strikes: the 3-axis acceleration is periodic at 1.6-3.6 Hz (one arm
//           swing per strike), strong (RMS around the mean >= WT_HAM_DYN_G) and fast
//           (mean sample-to-sample change >= WT_HAM_JERK_G; walking ~0.05-0.12 g).
//           A swing is mostly tangential: |a| hardly changes, so the rules use the vector.
//   carry   walking with the arms held: |a| periodic at the step rate 1.4-2.6 Hz with a
//           walking-sized range, little arm swing (the smoothed direction stays within
//           WT_CARRY_SWING_DEG RMS) and the upper arm held forward 15-75 deg from the
//           wearer's calibrated stand reference (calib.h). Needs that reference.
//
// A task is reported after WT_SET_WINDOWS windows in a row (2 s) and dropped after
// WT_CLEAR_WINDOWS windows without it (3 s). All thresholds are estimates from the
// simulator and textbook motion sizes: tune them with recordings (cmd imu_rec,
// hub/tools/imu_record.py). Known limits: walking with the hands in front (phone) can
// read as carry; the band must be on the arm that swings the hammer. Display only:
// never used by risk, alerts or the fall flow.
//
// Hammer vs walking / running (2026-12-17), two vetoes on the hammer rule:
//   gait    walking and running swing the arm once per STRIDE (two steps), while the
//           body bounces once per STEP; a hammer swing and its jolt share one period.
//           With T = the |a| step lag, gait = ac(2T) - ac(T) of the 3-axis vector:
//           walking / running ~0.6-1.6 (the arm is out of phase after one step, back in
//           phase after two), hammering ~0 (in phase at both). gait >= WT_GAIT_MAX = no hammer.
//   moving  the tag position from the laptop pole (cmd pos, BLE RSSI distance): moved
//           >= POS_MOVE_M within POS_WIN_MS = walking somewhere, no hammer (PosMotion).
// docs/ALGORITHMS.md section 18.
#pragma once
#include <math.h>
#include <stdint.h>

#ifndef WT_HAM_AC_MIN
#define WT_HAM_AC_MIN 0.35f         // autocorrelation peak of the arm vector (0..1) for a rhythm
#endif
#ifndef WT_HAM_HZ_MIN
#define WT_HAM_HZ_MIN 1.6f          // strike rate band (Hz); jogging swings the arm at ~1.3-1.5 Hz
#endif
#ifndef WT_HAM_HZ_MAX
#define WT_HAM_HZ_MAX 3.6f
#endif
#ifndef WT_HAM_DYN_G
#define WT_HAM_DYN_G 0.30f          // RMS of a - mean (g); brisk walking ~0.15-0.25
#endif
#ifndef WT_HAM_JERK_G
#define WT_HAM_JERK_G 0.15f         // mean |a[i] - a[i-1]| (g per 40 ms sample)
#endif
#ifndef WT_GAIT_MAX
#define WT_GAIT_MAX 0.40f           // gait index at or above this = walking / running, never hammer
#endif
#ifndef WT_GAIT_STEP_AC
#define WT_GAIT_STEP_AC 0.20f       // |a| step rhythm needed before the gait index is computed
#endif
#ifndef WT_CARRY_AC_MIN
#define WT_CARRY_AC_MIN 0.30f
#endif
#ifndef WT_CARRY_HZ_MIN
#define WT_CARRY_HZ_MIN 1.4f        // step rate band (Hz)
#endif
#ifndef WT_CARRY_HZ_MAX
#define WT_CARRY_HZ_MAX 2.6f
#endif
#ifndef WT_CARRY_RANGE_MIN_G
#define WT_CARRY_RANGE_MIN_G 0.12f  // steps must show in |a| ...
#endif
#ifndef WT_CARRY_RANGE_MAX_G
#define WT_CARRY_RANGE_MAX_G 0.9f   // ... but not as hard as hammering / running
#endif
#ifndef WT_CARRY_SWING_DEG
#define WT_CARRY_SWING_DEG 12.0f    // RMS direction change of the arm in the window
#endif
#ifndef WT_CARRY_TILT_MIN_DEG
#define WT_CARRY_TILT_MIN_DEG 15.0f  // upper arm forward from the stand reference
#endif
#ifndef WT_CARRY_TILT_MAX_DEG
#define WT_CARRY_TILT_MAX_DEG 75.0f
#endif
// Raw IMU recording (cmd imu_rec, armband_work.cpp): USB Serial log lines only, never MQTT.
#ifndef IMU_REC_TTL_MIN_S
#define IMU_REC_TTL_MIN_S 10
#endif
#ifndef IMU_REC_TTL_MAX_S
#define IMU_REC_TTL_MAX_S 3600
#endif
#ifndef IMU_REC_TTL_DEFAULT_S
#define IMU_REC_TTL_DEFAULT_S 600
#endif
#ifndef WT_SET_WINDOWS
#define WT_SET_WINDOWS 2
#endif
#ifndef WT_CLEAR_WINDOWS
#define WT_CLEAR_WINDOWS 3
#endif

namespace core {

enum class WorkTask : uint8_t { None = 0, Hammer, Carry };
const char* workTaskName(WorkTask t);  // "hammer", "carry"; nullptr for None (JSON null)

struct WorkFeatures {
  float magRange = 0;   // p90 - p10 of |a| (g): body bounce (steps) shows here
  float jerk = 0;       // mean |a[i] - a[i-1]| (vector), g per sample
  float dynRms = 0;     // RMS of a - window mean (vector, g): arm swing + bounce + impacts
  float stepAc = 0;     // best normalized autocorrelation of |a| at lags 7..25 (3.6..1.0 Hz)
  float stepHz = 0;     // its frequency (Hz): the step rate when walking
  float armAc = 0;      // the same on the 3-axis vector (a - mean): the arm's own rhythm
  float armHz = 0;      // its frequency (Hz): one swing per strike when hammering
  float swingDeg = 0;   // RMS angle of the 5-sample-smoothed direction to the window mean
  float tiltDeg = NAN;  // window mean direction vs the stand reference; NAN without one
  float gait = 0;       // ac(2T) - ac(T) of the vector at the |a| step lag T (0 without a step rhythm)
  int8_t moving = -1;   // tag position (cmd pos): 1 moved >= POS_MOVE_M lately, 0 stayed, -1 unknown
};

class WorkTaskDetector {
 public:
  static const int FS = 25, WIN = 100, HOP = 25;

  WorkTaskDetector();
  void reset();                    // empty window, no task (keeps the stand reference)
  void setStandRef(const float* v);  // unit stand vector, nullptr = none (carry off)
  bool hasStandRef() const { return hasRef_; }
  bool push(float ax, float ay, float az);  // one sample (g); true when a window was judged
  WorkTask task() const { return cur_; }    // after the set / clear hold
  WorkTask raw() const { return raw_; }     // the last window's rule, before the hold
  const WorkFeatures& features() const { return f_; }
  void setMoving(int8_t m) { moving_ = m; }  // tag position for the next windows: 1 / 0 / -1 unknown

  // Pure parts (unit-tested): the features of WIN samples, sample j = ring[(start + j) % WIN],
  // oldest first; ref = unit stand vector or nullptr. And the rule for one window.
  static void computeFeatures(const float (*ring)[3], int start, const float* ref, WorkFeatures& f);
  static WorkTask classify(const WorkFeatures& f);

 private:
  float a_[WIN][3];
  uint32_t n_;
  float ref_[3];
  bool hasRef_;
  WorkFeatures f_;
  WorkTask cur_, raw_, cand_;
  uint8_t candN_, offN_;
  int8_t moving_ = -1;
};

#ifndef POS_MOVE_M
#define POS_MOVE_M 1.5f             // tag distance spread (m) within POS_WIN_MS that counts as moving
#endif
#ifndef POS_WIN_MS
#define POS_WIN_MS 10000UL
#endif
#ifndef POS_STALE_MS
#define POS_STALE_MS 4000UL         // no cmd pos for this long = position unknown
#endif

// The tag's distance to the laptop pole (cmd pos, about 1 per second, BLE RSSI so +-1 m
// noise): moving() = the medians of 3 consecutive distances spread >= POS_MOVE_M within
// POS_WIN_MS (a single outlier cannot do it). One pole sees only the distance, so walking
// around it at the same radius looks still: the gait index stays the main check.
class PosMotion {
 public:
  void reset() { n_ = 0; last_ = 0; }
  void push(float d, uint32_t now);
  int8_t moving(uint32_t now) const;  // 1 moving, 0 still, -1 unknown (stale / too few)
  bool fresh(uint32_t now) const { return n_ > 0 && now - last_ < POS_STALE_MS; }
  float last() const { return n_ ? d_[(head_ + kN - 1) % kN] : NAN; }
  float spread(uint32_t now) const;  // of the 3-medians inside the window, NAN if < 3 samples

 private:
  static const int kN = 24;
  float d_[kN];
  uint32_t t_[kN];
  int head_ = 0, n_ = 0;
  uint32_t last_ = 0;
};

}  // namespace core
