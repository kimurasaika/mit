// fall_flow.h - fall alarm flow: candidate -> still check -> countdown -> help.
//
// Port of the state machine in SafeFlowFall.ino by Korn (team), without any
// hardware: every input is a call, every output is a query or an edge flag, so
// the app wires it to the IMU, button, buzzer, motor and events, and the host
// tests (test/test_fall) drive it with synthetic traces. Same rules and timer
// values as the sketch:
//
//   none      -> check      a candidate (see "Candidates") or trigger()
//   check     -> none       moving: SD of |a| over the last 1 s > 0.30 g for
//                           >= 2 s -> cancelled "moved"
//   check     -> none       button press (short or long) -> cancelled "button"
//   check     -> countdown  after 5 s (demo timers) / 15 s (field timers)
//   countdown -> none       button press (short or long) -> cancelled "button"
//   countdown -> help       after 10 s (demo) / 30 s (field): worker may be down
//   none      -> help       double click (two short presses, releases <= 600 ms apart):
//                           the wearer asks for help -> event "help" "button" (manual SOS)
//   help      -> none       button press (short or long) -> help cleared "button"
//                           (team decision 2026-12-17: one press clears help, was a 3 s hold;
//                           a press already down when help starts counts only after a release)
//   check / countdown -> none  hubCancel() -> cancelled "hub"
//   help      -> none       hubCancel() -> help cleared "hub"
//   back to none            the tree is reset (as the sketch): no new tree
//                           candidate for 4 s (it needs 4 s of history)
// Changes from the sketch (data contract): a button press also cancels during
// "check" (the sketch ignored it there); gate, hub cancel, trigger() and the
// threshold rule as a second candidate source are new.
//
// Candidates. Two detectors see the same samples:
//   tree  FallTree (fall_tree.h, Korn's decision tree): verdict 4 s after the impact
//   rule  the existing threshold rule, core::Motion::takeFall() (motion.h):
//         free fall + impact + 2 s still, fires >= 2 s after the impact
// Either one starts the flow. When the rule fires while the tree is still
// filling a window, the flow waits for the tree's verdict (at most 4.5 s after
// the tree's trigger) so the source can be "tree+rule"; a tree "not a fall"
// verdict then starts the flow as "rule". Source names: tree | rule |
// tree+rule | demo (trigger()).
// Candidates are ignored while a flow runs and while the app's fall gate is
// active (boot / band just put on). A tree window that saw any gated sample is
// dropped even if its verdict comes after the gate ends, and so is a rule edge
// that was waiting for that window (same impact).
//
// API (times are the app's millis(); call order inside one loop pass does not matter):
//   pushSample(now, ax, ay, az, ruleFall, gated)
//        every IMU sample (25 Hz; g, gravity included, as read). ruleFall = the
//        Motion::takeFall() edge seen with this sample; gated = the app's fall gate.
//   trigger(now, FallSrc::Demo)   hub "fall test": starts the flow now. Not gated
//                                 (a deliberate test). false while a flow runs.
//   hubCancel(now)                hub "fall cancel". false when there is nothing to cancel.
//   button(now, pressed)          every loop; pressed = true while the button is
//                                 down (active-low pin: pass digitalRead(pin) == LOW).
//                                 30 ms debounce; long press = held >= 3 s.
//   tick(now, demoTimers)         every loop: runs the check / countdown timers.
//                                 demoTimers = demo on (5 s / 10 s) or off (15 s / 30 s);
//                                 a change applies to the running stage at once.
//   state(), fallStateName()      telemetry "fall_st": none | check | countdown | help
//   leftS(now)                    telemetry "fall_left_s": whole seconds left in
//                                 check / countdown (sketch rounding), -1 = null
//   buzzerOn(now), buzzerHz()     countdown: 200 ms beep at 2200 Hz every 1 s;
//                                 help: 600 ms at 3000 Hz every 3 s; else off / 0
//   vibeOn(now)                   motor pulses in step with the beeps; OR it with
//                                 VibeRunner's state (risk alerts keep their patterns)
//   takeCandidate(src)            edge -> event "fall", detail fallSrcName(src)
//   takeCancelled(by)             edge -> event "fall_cancel", detail fallByName(by)
//   takeHelp(src)                 edge -> event "help", detail fallSrcName(src)
//   takeHelpCleared(by)           edge -> event "help_clear", detail fallByName(by)
//   takeClick()                   edge: the first short press in state none (no flow ran it);
//                                 the second press of a double click starts help instead.
//                                 The app uses it as the alarm OK (alarm_ack.h). Never
//                                 set by a press in check / countdown (= cancel), in
//                                 help (= clear), by a long
//                                 press or by the release after one.
//   takeTreeVerdict(res)          every tree verdict (fall or not) with its 6
//                                 features, for logs; also while gated / in a flow
#pragma once
#include <stdint.h>

#include "fall_tree.h"

// Timer values from SafeFlowFall.ino (DEMO_MODE 1 / 0) and its movement rule.
#ifndef FALL_FLOW_CHECK_DEMO_MS
#define FALL_FLOW_CHECK_DEMO_MS 5000UL        // still check, demo timers
#endif
#ifndef FALL_FLOW_COUNTDOWN_DEMO_MS
#define FALL_FLOW_COUNTDOWN_DEMO_MS 10000UL   // countdown, demo timers
#endif
#ifndef FALL_FLOW_CHECK_MS
#define FALL_FLOW_CHECK_MS 15000UL            // still check, field timers
#endif
#ifndef FALL_FLOW_COUNTDOWN_MS
#define FALL_FLOW_COUNTDOWN_MS 30000UL        // countdown, field timers
#endif
#ifndef FALL_FLOW_MOVE_STD_G
#define FALL_FLOW_MOVE_STD_G 0.30f            // 1-s SD of |a| above this = moving ...
#endif
#ifndef FALL_FLOW_MOVE_HOLD_MS
#define FALL_FLOW_MOVE_HOLD_MS 2000UL         // ... for this long during the check -> "moved"
#endif
#ifndef FALL_FLOW_LONG_PRESS_MS
#define FALL_FLOW_LONG_PRESS_MS 3000UL        // long press (fires while held; also clears help)
#endif
#ifndef FALL_FLOW_DOUBLE_CLICK_MS
#define FALL_FLOW_DOUBLE_CLICK_MS 600UL      // second short press released within this of the first = help
#endif
#ifndef FALL_FLOW_DEBOUNCE_MS
#define FALL_FLOW_DEBOUNCE_MS 30UL            // button level must be stable longer than this
#endif

namespace core {

enum class FallState : uint8_t { None = 0, Check, Countdown, Help };
enum class FallSrc : uint8_t { None = 0, Tree, Rule, TreeRule, Demo, Button };
enum class FallBy : uint8_t { None = 0, Moved, Button, Hub };

const char* fallStateName(FallState s);  // none | check | countdown | help
const char* fallSrcName(FallSrc s);      // tree | rule | tree+rule | demo | button ("" for None)
const char* fallByName(FallBy b);        // moved | button | hub ("" for None)

class FallFlow {
 public:
  FallFlow() { reset(); }
  void reset();  // back to none, tree emptied, edges and button state cleared

  void pushSample(uint32_t nowMs, float ax, float ay, float az, bool ruleFall, bool gated);
  bool trigger(uint32_t nowMs, FallSrc src);
  bool hubCancel(uint32_t nowMs);
  void button(uint32_t nowMs, bool pressed);
  void tick(uint32_t nowMs, bool demoTimers);

  FallState state() const { return st_; }
  bool active() const { return st_ != FallState::None; }
  FallSrc src() const { return src_; }  // source of the running flow
  int leftS(uint32_t nowMs) const;
  bool buzzerOn(uint32_t nowMs) const;
  uint16_t buzzerHz() const;
  bool vibeOn(uint32_t nowMs) const { return buzzerOn(nowMs); }

  bool takeCandidate(FallSrc& src);
  bool takeCancelled(FallBy& by);
  bool takeHelp(FallSrc& src);
  bool takeHelpCleared(FallBy& by);
  bool takeClick();
  bool takeTreeVerdict(FallTreeResult& out);

  // Low-impact evidence for Live band only. No buzzer, SOS or dispatch.
  bool impactOnly() const { return st_ == FallState::Check && impactOnly_; }
  bool possible(uint32_t now) const {
    return possible_ && now-possibleAt_ < 8000u && now-lastSample_ <= 120u && !active();
  }
  const FallTree& tree() const { return tree_; }

 private:
  void start(uint32_t nowMs, FallSrc src);
  void enter(FallState s, uint32_t nowMs);
  void endFlow(uint32_t nowMs);
  void onShortPress(uint32_t nowMs);
  void onLongPress(uint32_t nowMs);
  uint32_t stageMs() const;  // length of the current check / countdown

  FallTree tree_;
  uint32_t lastSample_, possibleAt_;
  bool possible_, impactOnly_;
  FallState st_;
  FallSrc src_;
  uint32_t stateAt_;
  bool demo_;
  // check: movement
  bool moving_;
  uint32_t movingSince_;
  // candidates
  bool pendingRule_;  // rule fired, waiting for the tree's verdict
  bool treeGated_;    // the tree window in progress saw a gated sample
  // button (debounce as the sketch)
  bool btnLast_, btnStable_, btnLongFired_;
  uint32_t btnChangedAt_, btnPressedAt_;
  // edges
  bool candEdge_, cancelEdge_, helpEdge_, clearEdge_, verdictEdge_;
  bool clickEdge_;  // short press in state none (takeClick)
  bool clickArmed_;      // a first click in state none, waiting for a second
  uint32_t lastClickAt_;  // release time of that first click
  FallSrc candSrc_, helpSrc_;
  FallBy cancelBy_, clearBy_;
  FallTreeResult verdict_;
};

}  // namespace core
