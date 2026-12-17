#include "wear_state.h"

namespace core {

void WearTracker::reset(uint32_t now) {
  state_ = WearState::Worn;
  wornSince_ = now;
  offActive_ = onActive_ = false;
  offSince_ = onSince_ = now;
  removedEdge_ = wornEdge_ = false;
  skinOnRef_ = skinAtOff_ = NAN;
  for (int i = 0; i < kSkinHist; ++i) skinHist_[i] = NAN;
  skinHead_ = skinCount_ = 0;
}

bool WearTracker::skinCue(uint32_t now, float skin, float amb) const {
  if (!isNum(skin)) return false;
  // (a) skin falling since contact was lost (window: up to 30 s, at least 10 s).
  int dtS = (int)((now - offSince_) / 1000u);
  if (dtS > 30) dtS = 30;
  if (dtS >= 10 && dtS < skinCount_) {
    const float past = skinHist_[(skinHead_ + kSkinHist - 1 - dtS) % kSkinHist];
    if (isNum(past) && (past - skin) * 60.0f / (float)dtS >= SKIN_FALL_REMOVED_C_PER_MIN) return true;
  }
  // (b) skin near air, only when the air is clearly cooler than the worn skin.
  if (isNum(amb) && isNum(skinAtOff_) && amb <= skinAtOff_ - SKIN_AMB_REMOVED_DELTA &&
      (skin - amb) < SKIN_AMB_REMOVED_DELTA)
    return true;
  return false;  // no cue, or "unknown" (hot air): never removed on skin alone
}

void WearTracker::update(uint32_t now, bool havePpg, bool offSkin, float skin, float amb, bool resting,
                         int stillSecs) {
  skinHist_[skinHead_] = skin;
  skinHead_ = (skinHead_ + 1) % kSkinHist;
  if (skinCount_ < kSkinHist) ++skinCount_;

  const bool off = havePpg && offSkin;
  if (off) {
    if (!offActive_) {
      offActive_ = true;
      offSince_ = now;
      skinAtOff_ = skinOnRef_;
    }
    onActive_ = false;
  } else {
    if (!onActive_) {
      onActive_ = true;
      onSince_ = now;
    }
    offActive_ = false;
    if (isNum(skin) && state_ != WearState::Removed) skinOnRef_ = skin;
  }

  if (state_ != WearState::Removed) {
    const bool offLong = offActive_ && now - offSince_ >= OFFSKIN_REMOVED_MS;
    const bool still = stillSecs >= REMOVED_STILL_S;
    if (offLong && still && skinCue(now, skin, amb)) {
      state_ = WearState::Removed;
      removedEdge_ = true;
      return;
    }
    if (now - wornSince_ < WORN_SETTLE_MS) {
      state_ = WearState::Worn;
    } else {
      state_ = resting ? WearState::Resting : WearState::Working;
    }
  } else {
    if (onActive_ && now - onSince_ >= WORN_AGAIN_MS) {
      state_ = WearState::Worn;
      wornSince_ = now;
      wornEdge_ = true;
    }
  }
}

}  // namespace core
