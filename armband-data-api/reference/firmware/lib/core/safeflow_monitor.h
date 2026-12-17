// safeflow_monitor.h - the teammate's SafeFlow task detector and sensor check,
// adapted to the upper-arm armband (telemetry fields "task" and "check").
//
// Source: SafeFlow-models-merge (team, 16 Dec 2026): task_core.h + task_model.h
// (decision tree trained on UCI 455, CHEST sensor, 25 Hz, 4 s window every 2 s)
// and sensor_check.h (range / spike / stuck flags, tuned on PROSPIE MINUTE data).
// Those three files are copied unchanged; the changes for this band are here:
//
// task  The tree's features are |a| statistics plus tilt_change_deg (angle
//       between the mean acceleration of the window's first and last 1 s). On
//       the chest the tilt is the trunk; on the upper arm it is the arm. A
//       synthetic upper-arm check (test/test_safeflow) gave: still, walking and
//       jogging right in 100 % of windows, but an overhead reach with a straight
//       back -> "bending" in 100 %, a trunk bend with the arm hanging -> never
//       "bending", repetitive arm work while standing (hammering) -> "walking".
//       So the band reports "still", "walking" and "fast", and null where the
//       tree says "bending" (on the arm that means "arm raised", not a bend).
//       Arm work can still read as "walking": the field is EXPERIMENTAL and is
//       not used by the risk logic. Retraining needs upper-arm recordings.
// check Called once per telemetry message (2 s, not 1 min as in the tuning).
//       Inputs are real sensor values only (never the demo virtual worker):
//       trusted HR, the skin sensor, the band's own air sensor. NAN = skip.
//       The IMU "stuck" test of sensor_check.h compares one |a| every 2 s and
//       flags a quiet sensor lying on a table (8 % of readings with 0.8 mg
//       noise in the synthetic check), so it is replaced: imu_stuck = every raw
//       25 Hz sample bit-identical on all three axes for SF_IMU_FROZEN_S (a
//       live LIS3DH changes at least one digit within seconds, even on a table).
//       The check only reports; it changes no hr, skin or risk.
//
// RAM: TaskDetector 1.2 KB + SensorCheck 128 B + a few words.
#pragma once
#include <stdint.h>

#include "config.h"
#include "sensor_check.h"
#include "task_core.h"

#ifndef SF_IMU_FROZEN_S
#define SF_IMU_FROZEN_S 60                // imu_stuck after this many seconds of identical raw samples
#endif

namespace core {

class SafeflowMonitor {
 public:
  SafeflowMonitor() { reset(); }
  void reset();       // boot: task and check history emptied
  void resetTask();   // band taken off / put on: the 4 s window restarts

  // Every IMU sample (25 Hz), raw g as read. gRef = Motion::gRef() (|a| of the still
  // band), so the tree sees |a| = 1 g at rest as in training.
  void pushImu(float ax, float ay, float az, float gRef);

  // Telemetry "task": "still" | "walking" | "fast" | nullptr (JSON null).
  const char* taskName() const;
  // Once per telemetry message. NAN = no real reading. Returns safeflow::CHK_* bits.
  uint16_t check(float hrTrusted, float skin, float air);

  uint32_t sameSamples() const { return same_; }  // for tests

 private:
  safeflow::TaskDetector task_;
  safeflow::SensorCheck chk_;
  float last_[3];
  bool haveLast_;
  uint32_t same_;  // consecutive raw samples identical to the one before
};

}  // namespace core
