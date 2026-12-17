#include "alarm_ack.h"

#include "risk.h"  // VibeRunner::shape (pattern length)

namespace core {

uint8_t AlarmAck::level(VibePattern p) {
  switch (p) {
    case VibePattern::Caution: return 1;
    case VibePattern::Warning: return 2;
    case VibePattern::Danger: return 3;
    default: return 0;  // test, none
  }
}

VibePattern AlarmAck::patternOf(uint8_t lvl) {
  switch (lvl) {
    case 1: return VibePattern::Caution;
    case 2: return VibePattern::Warning;
    case 3: return VibePattern::Danger;
    default: return VibePattern::None;
  }
}

uint32_t AlarmAck::lengthMs(VibePattern p) {
  uint8_t n;
  uint32_t onMs;
  VibeRunner::shape(p, n, onMs);
  return (uint32_t)n * (onMs + VIB_GAP_MS);  // VibeRunner stops after n periods
}

void AlarmAck::reset() {
  pat_ = VibePattern::None;
  src_ = AlarmSrc::None;
  patAt_ = 0;
  riskLvl_ = hubLvl_ = 0;
  riskAt_ = hubAt_ = 0;
  riskMuted_ = false;
}

void AlarmAck::played(VibePattern p, AlarmSrc src, uint32_t now) {
  if (p == VibePattern::None) return;
  pat_ = p;
  src_ = src;
  patAt_ = now;
}

bool AlarmAck::clickable(uint32_t now) const {
  return pat_ != VibePattern::None && now - patAt_ < lengthMs(pat_) + ACK_CLICK_WINDOW_MS;
}

bool AlarmAck::click(uint32_t now, VibePattern& p) {
  if (!clickable(now)) {
    pat_ = VibePattern::None;
    return false;
  }
  p = pat_;
  const uint8_t lvl = level(p);
  if (lvl) {  // "test" mutes nothing
    if (src_ == AlarmSrc::Hub) {
      hubLvl_ = lvl;
      hubAt_ = now;
    } else {
      riskLvl_ = lvl;
      riskAt_ = now;
      riskMuted_ = false;
    }
  }
  pat_ = VibePattern::None;  // OK'd: a second click does nothing
  return true;
}

VibePattern AlarmAck::risk(Risk lvlNow, bool removed, VibePattern decided, uint32_t now, bool& muted) {
  muted = false;
  // Called every second: drop a click window / hub ack that has run out, so the
  // unsigned time checks cannot bring it back when millis() wraps (~49.7 days).
  if (pat_ != VibePattern::None && now - patAt_ >= lengthMs(pat_) + ACK_CLICK_WINDOW_MS) pat_ = VibePattern::None;
  if (hubLvl_ != 0 && now - hubAt_ >= hubHoldoffMs(hubLvl_)) hubLvl_ = 0;
  if (lvlNow == Risk::Ok) {  // the alarm is over: a new rise is a new alarm
    riskLvl_ = 0;
    riskMuted_ = false;
    return decided;
  }
  if (riskLvl_ == 0) return decided;
  if (now - riskAt_ >= ACK_REALERT_MS) {
    const bool again = riskMuted_ && !removed;
    riskLvl_ = 0;
    riskMuted_ = false;
    if (decided == VibePattern::None && again) return patternOf((uint8_t)lvlNow);
    return decided;
  }
  if (decided == VibePattern::None) return decided;
  if (level(decided) <= riskLvl_) {
    riskMuted_ = true;
    muted = true;
    return VibePattern::None;
  }
  riskLvl_ = 0;  // a higher level: it sounds, the ack is over
  riskMuted_ = false;
  return decided;
}

uint32_t AlarmAck::hubHoldoffMs(uint8_t lvl) {
  // Nothing is above danger, so "a higher level sounds at once" never ends a danger
  // ack: keep it to about one proximity STOP re-send.
  return lvl >= 3 ? ACK_HUB_HOLDOFF_DANGER_MS : ACK_HUB_HOLDOFF_MS;
}

bool AlarmAck::allowHub(VibePattern p, uint32_t now) {
  if (hubLvl_ == 0 || p == VibePattern::Test) return true;
  if (now - hubAt_ >= hubHoldoffMs(hubLvl_) || level(p) > hubLvl_) {
    hubLvl_ = 0;  // hold-off over, or a higher level: it sounds, the ack is over
    return true;
  }
  return false;
}

VibePattern AlarmAck::hubAck(uint32_t now) const {
  if (hubLvl_ == 0 || now - hubAt_ >= hubHoldoffMs(hubLvl_)) return VibePattern::None;
  return patternOf(hubLvl_);
}

}  // namespace core
