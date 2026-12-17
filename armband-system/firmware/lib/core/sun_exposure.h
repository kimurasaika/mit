// sun_exposure.h - minutes in hot sun from the Grove Light Sensor v1.2 [est].
//
// The band has no globe (the DS18B20 pin is the buzzer on the expansion board), so it
// cannot measure radiant heat. The light sensor only tells sun from shade: a RELATIVE
// value (mV at the ADC pin, not lux; it saturates in direct sun). This rule counts how
// long the worker has been in hot sun without a break and asks for one:
//
//   each second : light mV -> median of the last SUN_MEDIAN_S readings; bright when the
//                 median >= SUN_MV_ON (stays bright down to SUN_MV_OFF)
//   each minute : sun   = >= SUN_FRAC_SUN of the read seconds bright
//                 shade = <= SUN_FRAC_SHADE bright; in between = mixed
//                 (a minute with < SUN_MIN_READ_S worn seconds with a reading is skipped)
//   sun + hot (minute's mean heat index >= SUN_HOT_HI_C, or no heat index) -> minutes + 1
//   shade -> shade streak + 1; SUN_RESET_SHADE_MIN shade minutes in a row -> minutes = 0
//   mixed, or sun but not hot -> the shade streak restarts; minutes unchanged
//   level: minutes >= caution limit -> 1, >= warning limit -> 2 (warning = go to the shade);
//   limits by work level (rest / light, moderate or unknown, heavy; heavy at a heat index
//   >= SUN_EXTREME_HI_C uses the EXTREME row; light and moderate move one row stricter
//   there). Removed band: minutes paused, light / sun not reported.
//
// Pure logic, no hardware: ArmbandApp feeds it once a second. docs/ALGORITHMS.md section 16.
#pragma once
#include <stdint.h>

#include "config.h"
#include "core_types.h"

namespace core {

class SunExposure {
 public:
  SunExposure() : onMv_(SUN_MV_ON), offMv_(SUN_MV_OFF) { reset(); }
  void reset();  // counters only; the thresholds stay
  // Bright thresholds (mV): SUN_MV_ON / SUN_MV_OFF, or the band's shade / sun calibration
  // (calib.h). on <= off is refused (defaults kept).
  void setThresholds(float onMv, float offMv);
  float onMv() const { return onMv_; }
  float offMv() const { return offMv_; }
  // Once per second. mv = light reading (NAN = none this second); hi = heat index now
  // (NAN = unknown); act = work level for the limits (actKnown false -> moderate row).
  void update(float mv, bool removed, float hi, bool actKnown, ActLevel act, uint32_t nowMs);

  bool haveLight() const { return haveMv_; }   // a median exists (else light / sun are null)
  float lightMv() const { return mv_; }        // median of the last SUN_MEDIAN_S readings (NAN = none)
  bool bright() const { return bright_; }      // sun now (median over the threshold)
  int minutes() const { return minutes_; }     // hot-sun minutes since the last break
  int shadeStreak() const { return shadeStreak_; }
  uint8_t level() const { return level_; }     // 0 ok, 1 caution, 2 warning (go to the shade)
  int cautionMin() const { return cautionMin_; }  // limits in force now
  int warnMin() const { return warnMin_; }
  float lastHi() const { return lastHi_; }     // mean heat index of the last counted minute (NAN = none)
  // Edges (cleared when read): warning reached (break needed), and a break credited after
  // sun minutes (afterMin = the minutes it cleared).
  bool takeBreak(int& minutes);
  bool takeReset(int& afterMin);

  // Limits for a work level and heat index (exposed for tests and the docs table).
  static void limits(bool actKnown, ActLevel act, float hi, int& caution, int& warn);

 private:
  void endMinute();
  void setLevel(bool actKnown, ActLevel act, float hi);

  float onMv_, offMv_;
  float ring_[SUN_MEDIAN_S];
  int ringN_, ringHead_;
  float mv_;
  bool haveMv_, bright_;
  uint32_t minuteStartMs_;
  bool minuteInit_;
  uint16_t readS_, brightS_;
  float hiSum_;
  uint16_t hiN_;
  int minutes_, shadeStreak_;
  float lastHi_;
  uint8_t level_;
  int cautionMin_, warnMin_;
  bool breakEdge_, resetEdge_;
  int breakMin_, resetMin_;
};

}  // namespace core
