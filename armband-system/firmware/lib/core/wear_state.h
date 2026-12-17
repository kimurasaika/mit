// wear_state.h - worn / working / resting / removed.
//
//   removed : needs positive evidence on three channels at once
//             1. PPG off-skin for >= OFFSKIN_REMOVED_MS (10 s), AND
//             2. IMU still for the last REMOVED_STILL_S (10 s): every 1-s SD of
//                |a| < 0.01 g and mean ENMO < 0.005 g (a band on a table is
//                static; a loose band on a working arm is not), AND
//             3. a skin cue: skin falling >= 0.5 C/min since the PPG lost
//                contact, OR skin - ambient < 2 C while ambient is at least
//                2 C below the skin value seen while worn. In hot air
//                (ambient >= worn skin - 2 C) the skin-vs-air test is
//                "unknown", never "removed".
//             Missing PPG, IMU or skin sensor = that evidence is unknown, so
//             the band is never called removed (fail safe: body reasons and
//             danger vibration stay on while the state is uncertain).
//   worn    : after boot, or on-skin again for >= WORN_AGAIN_MS (5 s) after removed;
//             stays "worn" until WORN_SETTLE_MS (30 s) of data
//   working / resting : from rest detection (Motion::resting)
#pragma once
#include <stdint.h>

#include "config.h"
#include "core_types.h"

namespace core {

class WearTracker {
 public:
  WearTracker() { reset(0); }
  void reset(uint32_t nowMs);
  // Call once per second. stillSecs = Motion::stillSeconds(), or < 0 when there
  // is no IMU data (stillness unknown).
  void update(uint32_t nowMs, bool havePpg, bool offSkin, float skin, float amb, bool resting, int stillSecs);
  WearState state() const { return state_; }
  bool removed() const { return state_ == WearState::Removed; }
  bool takeRemoved() { bool r = removedEdge_; removedEdge_ = false; return r; }
  bool takeWorn() { bool r = wornEdge_; wornEdge_ = false; return r; }

 private:
  static const int kSkinHist = 32;  // 1 skin value per update (s)
  bool skinCue(uint32_t now, float skin, float amb) const;

  WearState state_;
  uint32_t wornSince_;
  bool offActive_, onActive_;
  uint32_t offSince_, onSince_;
  bool removedEdge_, wornEdge_;
  float skinOnRef_;              // last skin value while the PPG was on skin
  float skinAtOff_;              // skinOnRef_ frozen when the PPG lost contact
  float skinHist_[kSkinHist];    // ring of recent skin values (1 per update)
  int skinHead_, skinCount_;
};

}  // namespace core
