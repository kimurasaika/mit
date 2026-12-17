// alarm_ack.h - the wearer's "OK" on a sounding alarm (band button, short click).
//
// No hardware: the app reports what it plays, the clicks it gets and the risk
// level each second; this class says what may sound. The tests (test/test_core)
// drive it with plain numbers.
//
// What can be acknowledged: a VibeRunner pattern (motor and / or buzzer) started
// by the risk alert policy (AlarmSrc::Risk) or by a hub "vibrate" command
// (AlarmSrc::Hub), while it sounds or up to ACK_CLICK_WINDOW_MS after it ended
// (the caution pattern is one 200 ms pulse: nobody clicks inside it). The fall
// flow is not handled here: in check / countdown a press cancels the fall, in
// help only the >= 3 s hold clears it (fall_flow.h); the app only passes clicks
// made in fall state none (FallFlow::takeClick).
//
// Levels: caution 1 < warning 2 < danger 3. "test" has no level: a click stops
// it, it mutes nothing and it is never muted.
//
// Rules (each source has its own ack; one never mutes the other, so an OK on a
// heat alert does not silence a proximity STOP and the reverse):
//   click        the pattern stops at once (the app: motor + buzzer off) and the
//                app sends event "alarm_ack" (detail = pattern name). A second
//                click on the same alarm, or a click with no alarm, does nothing.
//   risk ack L   risk alerts of level <= L are muted for ACK_REALERT_MS (5 min);
//                a higher level sounds at once and ends the ack; risk back to ok
//                ends the ack (a new rise is a new alarm). When ACK_REALERT_MS has
//                passed and a repeat was muted meanwhile, the current risk level's
//                pattern sounds at once if the risk is still above ok and the band
//                is worn (caution never repeats, so an OK'd caution stays quiet).
//   hub ack L    hub "vibrate" commands of level <= L are muted for
//                ACK_HUB_HOLDOFF_MS (30 s) after a caution / warning OK and for
//                ACK_HUB_HOLDOFF_DANGER_MS (5 s) after a danger OK; a higher one
//                sounds at once and ends the ack. Nothing is above danger, so the
//                danger hold-off is short: the hub re-sends while its hazard holds
//                (proximity STOP = "danger" about every 4 s; a new STOP after GO
//                is sent at once), so an OK'd STOP is silent for at most the 5 s
//                hold-off plus one re-send period (~9 s), never a whole approach.
//   removed      the app resets every ack when the band is removed and when it is
//                worn again: an OK belongs to one wearing session.
//   stale state  risk() (called every second) drops a click window or a hub ack
//                that has run out, so nothing comes back when millis() wraps.
#pragma once
#include <stdint.h>

#include "config.h"  // ACK_REALERT_MS, ACK_HUB_HOLDOFF_MS, ACK_CLICK_WINDOW_MS
#include "core_types.h"

namespace core {

enum class AlarmSrc : uint8_t { None = 0, Risk, Hub };

class AlarmAck {
 public:
  AlarmAck() { reset(); }
  void reset();  // no alarm, no ack

  // A pattern started (the app plays it on the motor and / or buzzer).
  void played(VibePattern p, AlarmSrc src, uint32_t nowMs);
  // A short click (fall state none). true = an alarm was OK'd: p = its pattern;
  // the app stops the runner and sends "alarm_ack". false = no alarm: nothing.
  bool click(uint32_t nowMs, VibePattern& p);
  // An alarm the click would OK now (OLED "Button: OK").
  bool clickable(uint32_t nowMs) const;

  // Once per second: the risk level, removed, and AlertPolicy's decision.
  // Returns the pattern to play (None = quiet); muted = a decision was muted.
  VibePattern risk(Risk level, bool removed, VibePattern decided, uint32_t nowMs, bool& muted);
  // A hub "vibrate" command: true = play it, false = muted by the hub ack.
  bool allowHub(VibePattern p, uint32_t nowMs);

  // Acknowledged level of each source (None = no ack running), for tests / logs.
  VibePattern riskAck() const { return patternOf(riskLvl_); }
  VibePattern hubAck(uint32_t nowMs) const;

  static uint8_t level(VibePattern p);  // caution 1, warning 2, danger 3, test / none 0
  static VibePattern patternOf(uint8_t level);
  static uint32_t lengthMs(VibePattern p);  // how long the pattern sounds (VibeRunner)

  // How long a hub ack of this level mutes (danger: ACK_HUB_HOLDOFF_DANGER_MS).
  static uint32_t hubHoldoffMs(uint8_t level);

 private:
  VibePattern pat_;  // last pattern played (None once OK'd)
  AlarmSrc src_;
  uint32_t patAt_;
  uint8_t riskLvl_, hubLvl_;
  uint32_t riskAt_, hubAt_;
  bool riskMuted_;
};

}  // namespace core
