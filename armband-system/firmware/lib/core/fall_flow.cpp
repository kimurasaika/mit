#include "fall_flow.h"

#ifndef FALL_FLOW_HELP_GRACE_MS
#define FALL_FLOW_HELP_GRACE_MS 1500UL
#endif

namespace core {

namespace {
// Beeps from SafeFlowFall.ino: buzz(2200, 200) every 1 s in the countdown,
// buzz(3000, 600) every 3 s in help, the first one on entry.
const uint16_t kCountdownHz = 2200;
const uint32_t kCountdownOnMs = 200, kCountdownEveryMs = 1000;
const uint16_t kHelpHz = 3000;
const uint32_t kHelpOnMs = 600, kHelpEveryMs = 3000;
}  // namespace

const char* fallStateName(FallState s) {
  switch (s) {
    case FallState::None: return "none";
    case FallState::Check: return "check";
    case FallState::Countdown: return "countdown";
    case FallState::Help: return "help";
  }
  return "none";
}

const char* fallSrcName(FallSrc s) {
  switch (s) {
    case FallSrc::Tree: return "tree";
    case FallSrc::Rule: return "rule";
    case FallSrc::TreeRule: return "tree+rule";
    case FallSrc::Demo: return "demo";
    case FallSrc::Button: return "button";
    case FallSrc::None: break;
  }
  return "";
}

const char* fallByName(FallBy b) {
  switch (b) {
    case FallBy::Moved: return "moved";
    case FallBy::Button: return "button";
    case FallBy::Hub: return "hub";
    case FallBy::None: break;
  }
  return "";
}

void FallFlow::reset() {
  tree_.reset();
  lastSample_ = possibleAt_ = 0;
  impactOnly_ = false;
  possible_ = false;
  st_ = FallState::None;
  src_ = FallSrc::None;
  stateAt_ = 0;
  demo_ = false;
  moving_ = false;
  movingSince_ = 0;
  pendingRule_ = treeGated_ = false;
  btnLast_ = btnStable_ = btnLongFired_ = false;
  btnChangedAt_ = btnPressedAt_ = 0;
  candEdge_ = cancelEdge_ = helpEdge_ = clearEdge_ = verdictEdge_ = false;
  clickEdge_ = false;
  clickArmed_ = false;
  lastClickAt_ = 0;
  candSrc_ = helpSrc_ = FallSrc::None;
  cancelBy_ = clearBy_ = FallBy::None;
  verdict_ = FallTreeResult();
}

void FallFlow::enter(FallState s, uint32_t now) {
  st_ = s;
  stateAt_ = now;
  moving_ = false;
  movingSince_ = 0;
}

void FallFlow::start(uint32_t now, FallSrc src) {
  clickArmed_ = false;
  possible_ = false;
  impactOnly_ = false;
  src_ = src;
  pendingRule_ = false;
  candEdge_ = true;
  candSrc_ = src;
  enter(FallState::Check, now);
}

void FallFlow::endFlow(uint32_t now) {
  enter(FallState::None, now);
  src_ = FallSrc::None;
  // As the sketch (enter(MONITOR) -> detector.reset()): monitor again with an
  // empty window, so the fall and the getting up are not classified again.
  tree_.reset();
  pendingRule_ = false;
  treeGated_ = false;
}

uint32_t FallFlow::stageMs() const {
  if (st_ == FallState::Check) return demo_ ? FALL_FLOW_CHECK_DEMO_MS : FALL_FLOW_CHECK_MS;
  if (st_ == FallState::Countdown) return demo_ ? FALL_FLOW_COUNTDOWN_DEMO_MS : FALL_FLOW_COUNTDOWN_MS;
  return 0;
}

void FallFlow::pushSample(uint32_t now, float ax, float ay, float az, bool ruleFall, bool gated) {
  // A gap invalidates the sample-count window, never an active alert.
  if (now - lastSample_ > 120u) {
    tree_.reset();
    moving_ = treeGated_ = possible_ = false;
  }
  lastSample_ = now;
  FallTreeResult r;
  const bool verdict = tree_.push(ax, ay, az, r);
  if (gated && (tree_.tracking() || verdict)) treeGated_ = true;
  const bool windowGated = treeGated_;
  if (verdict) {
    verdict_ = r;
    verdictEdge_ = true;
    treeGated_ = false;
  }

  if (st_ != FallState::None) {
    pendingRule_ = false;  // candidates are ignored while a flow runs
    if (st_ == FallState::Check) {
      // A worker who gets up and moves around does not need the alert.
      const bool moving = tree_.recentStd(FallTree::FS) > FALL_FLOW_MOVE_STD_G;
      if (moving) {
        if (!moving_) {
          moving_ = true;
          movingSince_ = now;
        }
        if (now - movingSince_ >= FALL_FLOW_MOVE_HOLD_MS) {
          cancelEdge_ = true;
          cancelBy_ = FallBy::Moved;
          endFlow(now);
        }
      } else {
        moving_ = false;
      }
    }
    return;
  }

  if (possible_ && (tree_.recentStd(FallTree::FS) > 0.10f || now-possibleAt_ >= 8000u)) possible_=false;
  if (gated) {
    possible_ = false;
    pendingRule_ = false;
    return;
  }
  if (ruleFall) pendingRule_ = true;
  if (verdict && windowGated) {
    // The impact was in the gate: drop the verdict and a rule edge that waited for it.
    pendingRule_ = false;
    return;
  }
  if (verdict && r.isFall) {
    start(now, pendingRule_ ? FallSrc::TreeRule : FallSrc::Tree);
    impactOnly_ = r.features[5] < 22.f;  // no clear rotation, do not animate a collapse
    return;
  }
  // An inconclusive tree result may still show unloading, impact,
  // quiet recovery and a large orientation change. Keep this advisory local.
  if (verdict && !r.isFall && r.features[1] < .55f && r.features[2] > 1.25f &&
      r.features[4] < .065f && r.features[5] > 55.f) {
    possibleAt_=now;
    possible_=true;
  }
  // Rule alone: no tree window open (none, or its verdict was "not a fall").
  // While a window is open, wait for its verdict (<= 4.5 s).
  if (pendingRule_ && !tree_.tracking()) {
    start(now, FallSrc::Rule);
    impactOnly_ = verdict && r.features[5] < 22.f;
  }
}

bool FallFlow::trigger(uint32_t now, FallSrc src) {
  if (st_ != FallState::None) return false;
  start(now, src == FallSrc::None ? FallSrc::Demo : src);
  return true;
}

bool FallFlow::hubCancel(uint32_t now) {
  if (st_ == FallState::Check || st_ == FallState::Countdown) {
    cancelEdge_ = true;
    cancelBy_ = FallBy::Hub;
    endFlow(now);
    return true;
  }
  if (st_ == FallState::Help) {
    clearEdge_ = true;
    clearBy_ = FallBy::Hub;
    endFlow(now);
    return true;
  }
  return false;
}

void FallFlow::onShortPress(uint32_t now) {
  if (st_ == FallState::Check || st_ == FallState::Countdown) {
    cancelEdge_ = true;
    cancelBy_ = FallBy::Button;
    endFlow(now);
  } else if (st_ == FallState::None) {
    if (clickArmed_ && now - lastClickAt_ <= FALL_FLOW_DOUBLE_CLICK_MS) {
      // double click: manual help request (SOS). Same help state as a fall nobody
      // cancelled: buzzer + event "help" "button"; a press (or the hub) clears it.
      clickArmed_ = false;
      src_ = FallSrc::Button;
      helpEdge_ = true;
      helpSrc_ = FallSrc::Button;
      enter(FallState::Help, now);
    } else {
      clickArmed_ = true;
      lastClickAt_ = now;
      clickEdge_ = true;  // not ours: the app's alarm OK (takeClick)
    }
  } else if (st_ == FallState::Help) {
    if (now - stateAt_ < FALL_FLOW_HELP_GRACE_MS) return;
    // one press clears help (team decision 2026-12-17; was the >= 3 s hold only). Never a click.
    clearEdge_ = true;
    clearBy_ = FallBy::Button;
    endFlow(now);
  }
}

void FallFlow::onLongPress(uint32_t now) {
  if (st_ == FallState::Check || st_ == FallState::Countdown) {
    cancelEdge_ = true;
    cancelBy_ = FallBy::Button;
    endFlow(now);
  } else if (st_ == FallState::Help) {
    clearEdge_ = true;
    clearBy_ = FallBy::Button;
    endFlow(now);
  }
}

// Debounce and short / long press exactly as the sketch's Button::update():
// a level must be stable for > 30 ms; release before 3 s = short press;
// held 3 s = long press (fires while held, no short press on release).
void FallFlow::button(uint32_t now, bool pressed) {
  if (pressed != btnLast_) {
    btnLast_ = pressed;
    btnChangedAt_ = now;
  }
  if (now - btnChangedAt_ > FALL_FLOW_DEBOUNCE_MS && pressed != btnStable_) {
    btnStable_ = pressed;
    if (pressed) {
      btnPressedAt_ = now;
      btnLongFired_ = false;
    } else if (!btnLongFired_) {
      onShortPress(now);
    }
  }
  if (btnStable_ && !btnLongFired_ && now - btnPressedAt_ >= FALL_FLOW_LONG_PRESS_MS) {
    btnLongFired_ = true;
    onLongPress(now);
  }
}

void FallFlow::tick(uint32_t now, bool demoTimers) {
  demo_ = demoTimers;
  if (st_ == FallState::Check) {
    if (now - stateAt_ >= stageMs()) enter(FallState::Countdown, now);
  } else if (st_ == FallState::Countdown) {
    if (now - stateAt_ >= stageMs()) {
      helpEdge_ = true;
      helpSrc_ = src_;
      // A press already down when help starts (e.g. the downed worker lying on the
      // button) must not clear help: it neither long-fires nor short-presses; the
      // wearer releases and holds a fresh >= 3 s in help.
      if (btnStable_) btnLongFired_ = true;
      enter(FallState::Help, now);
    }
  }
}

int FallFlow::leftS(uint32_t now) const {
  if (st_ != FallState::Check && st_ != FallState::Countdown) return -1;
  const uint32_t len = stageMs(), el = now - stateAt_;
  if (el >= len) return 0;
  return (int)((len - el + 999) / 1000);  // = the sketch's CANCEL_S - elapsed / 1000
}

bool FallFlow::buzzerOn(uint32_t now) const {
  if (st_ == FallState::Countdown) return (now - stateAt_) % kCountdownEveryMs < kCountdownOnMs;
  if (st_ == FallState::Help) return (now - stateAt_) % kHelpEveryMs < kHelpOnMs;
  return false;
}

uint16_t FallFlow::buzzerHz() const {
  if (st_ == FallState::Countdown) return kCountdownHz;
  if (st_ == FallState::Help) return kHelpHz;
  return 0;
}

bool FallFlow::takeCandidate(FallSrc& src) {
  if (!candEdge_) return false;
  candEdge_ = false;
  src = candSrc_;
  return true;
}

bool FallFlow::takeCancelled(FallBy& by) {
  if (!cancelEdge_) return false;
  cancelEdge_ = false;
  by = cancelBy_;
  return true;
}

bool FallFlow::takeHelp(FallSrc& src) {
  if (!helpEdge_) return false;
  helpEdge_ = false;
  src = helpSrc_;
  return true;
}

bool FallFlow::takeHelpCleared(FallBy& by) {
  if (!clearEdge_) return false;
  clearEdge_ = false;
  by = clearBy_;
  return true;
}

bool FallFlow::takeClick() {
  if (!clickEdge_) return false;
  clickEdge_ = false;
  return true;
}

bool FallFlow::takeTreeVerdict(FallTreeResult& out) {
  if (!verdictEdge_) return false;
  verdictEdge_ = false;
  out = verdict_;
  return true;
}

}  // namespace core
