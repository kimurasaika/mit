// Copied unchanged from the teammate package SafeFlow-models-merge/lib/core/sensor_check.h (16 Dec 2026).
// Wired in through safeflow_monitor.h; read that file for what is used on the upper arm and why.
// SafeFlow sensor consistency check.
// Runs once per telemetry message (every 2 s) and flags readings that cannot
// be right, so a broken or loose sensor does not raise or hide a heat alarm.
//
// For heart rate, skin temperature and air temperature:
//   range  the value is outside what a person / site can have
//   spike  one reading jumps and the next comes back (2 s late)
//   stuck  the value has not changed at all for 60 s (frozen sensor);
//          heart rate and skin only
// For the accelerometer:
//   stuck  |a| has not changed at all for 60 s (a real sensor always shows noise)
//
// The check only reports; it does not change hr, skin or risk.
#pragma once

#include <math.h>
#include <stdint.h>

namespace safeflow {

enum CheckFlag : uint16_t {
  CHK_HR_RANGE = 1 << 0, CHK_HR_SPIKE = 1 << 1, CHK_HR_STUCK = 1 << 2,
  CHK_SKIN_RANGE = 1 << 3, CHK_SKIN_SPIKE = 1 << 4, CHK_SKIN_STUCK = 1 << 5,
  CHK_AIR_RANGE = 1 << 6, CHK_AIR_SPIKE = 1 << 7, CHK_IMU_STUCK = 1 << 8,
};
static const int CHK_COUNT = 9;
inline const char* checkName(int i) {
  static const char* n[CHK_COUNT] = {"hr_range", "hr_spike", "hr_stuck", "skin_range", "skin_spike",
                                     "skin_stuck", "air_range", "air_spike", "imu_stuck"};
  return (i >= 0 && i < CHK_COUNT) ? n[i] : "";
}

// One signal: range, spike and stuck tests.
// A spike is a reading that jumps away from the one before AND comes back on
// the next one (both by more than minJump, in opposite directions). A real
// change, such as heart rate rising when work starts, does not come back, so
// it is not a spike. The spike flag therefore comes one reading (2 s) late.
class SignalCheck {
 public:
  SignalCheck(float lo, float hi, float minJump, int stuckN)
      : lo_(lo), hi_(hi), minJump_(minJump), stuckN_(stuckN) { reset(); }
  void reset() { have_ = 0; same_ = 0; }

  // Returns bit 0 = range, bit 1 = spike (previous reading), bit 2 = stuck. NAN = no reading.
  uint8_t update(float v) {
    if (isnan(v)) { have_ = 0; same_ = 0; return 0; }
    if (v < lo_ || v > hi_) { have_ = 0; same_ = 0; return 1; }
    uint8_t r = 0;
    if (have_ >= 2) {
      const float up = b_ - a_, back = b_ - v;
      if (fabsf(up) > minJump_ && fabsf(back) > minJump_ && up * back > 0) r |= 2;
    }
    same_ = (have_ >= 1 && v == b_) ? same_ + 1 : 0;
    if (stuckN_ > 0 && same_ >= stuckN_) r |= 4;
    a_ = b_; b_ = v; if (have_ < 2) have_++;
    return r;
  }

 private:
  float lo_, hi_, minJump_;
  int stuckN_;
  float a_ = 0, b_ = 0;
  int have_, same_;
};

class SensorCheck {
 public:
  SensorCheck()
      : hr_(35, 220, 25.0f, 30),        // bpm; jump and back > 25 bpm; frozen 60 s
        skin_(25, 42, 1.0f, 30),        // C; jump and back > 1 C; frozen 60 s
        air_(-10, 60, 3.0f, 0),         // C; jump and back > 3 C; no stuck test (a still room can read the same)
        imu_(0.0f, 1000.0f, 1e9f, 30) {} // only the stuck test
  void reset() { hr_.reset(); skin_.reset(); air_.reset(); imu_.reset(); }

  // hr only when the band trusts it (hr_ok); NAN for anything missing.
  uint16_t update(float hr, float skin, float air, float imuMag) {
    uint16_t f = 0;
    const uint8_t h = hr_.update(hr), s = skin_.update(skin), a = air_.update(air), m = imu_.update(imuMag);
    if (h & 1) f |= CHK_HR_RANGE;
    if (h & 2) f |= CHK_HR_SPIKE;
    if (h & 4) f |= CHK_HR_STUCK;
    if (s & 1) f |= CHK_SKIN_RANGE;
    if (s & 2) f |= CHK_SKIN_SPIKE;
    if (s & 4) f |= CHK_SKIN_STUCK;
    if (a & 1) f |= CHK_AIR_RANGE;
    if (a & 2) f |= CHK_AIR_SPIKE;
    if (m & 4) f |= CHK_IMU_STUCK;
    return f;
  }

 private:
  SignalCheck hr_, skin_, air_, imu_;
};

}  // namespace safeflow
