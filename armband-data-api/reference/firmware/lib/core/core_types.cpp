#include "core_types.h"

#include <string.h>

namespace core {

const char* riskName(Risk r) {
  switch (r) {
    case Risk::Ok: return "ok";
    case Risk::Caution: return "caution";
    case Risk::Warning: return "warning";
    case Risk::Danger: return "danger";
  }
  return "ok";
}

const char* actLevelName(ActLevel a) {
  switch (a) {
    case ActLevel::Rest: return "rest";
    case ActLevel::Light: return "light";
    case ActLevel::Moderate: return "moderate";
    case ActLevel::Heavy: return "heavy";
  }
  return "rest";
}

const char* wearStateName(WearState s) {
  switch (s) {
    case WearState::Worn: return "worn";
    case WearState::Working: return "working";
    case WearState::Resting: return "resting";
    case WearState::Removed: return "removed";
  }
  return "worn";
}

const char* vibePatternName(VibePattern p) {
  switch (p) {
    case VibePattern::None: return "none";
    case VibePattern::Caution: return "caution";
    case VibePattern::Warning: return "warning";
    case VibePattern::Danger: return "danger";
    case VibePattern::Test: return "test";
  }
  return "none";
}

const char* robotModeName(RobotMode m) {
  switch (m) {
    case RobotMode::Idle: return "idle";
    case RobotMode::Going: return "going";
    case RobotMode::Cooling: return "cooling";
    case RobotMode::Returning: return "returning";
  }
  return "idle";
}

const char* whyName(int bitIndex) {
  static const char* const names[WHY_COUNT] = {"psi", "core", "hr", "wbgt", "hi", "skin", "sun"};
  if (bitIndex < 0 || bitIndex >= WHY_COUNT) return "";
  return names[bitIndex];
}

const char* demoScnName(DemoScn s) {
  switch (s) {
    case DemoScn::Fever: return "fever";
    case DemoScn::Dehydrated: return "dehydrated";
    case DemoScn::Heatstroke: return "heatstroke";
    case DemoScn::Clear: return "clear";
    case DemoScn::None: break;
  }
  return "";
}

bool parseVibePattern(const char* s, VibePattern& out) {
  if (!s) return false;
  if (strcmp(s, "caution") == 0) { out = VibePattern::Caution; return true; }
  if (strcmp(s, "warning") == 0) { out = VibePattern::Warning; return true; }
  if (strcmp(s, "danger") == 0) { out = VibePattern::Danger; return true; }
  if (strcmp(s, "test") == 0) { out = VibePattern::Test; return true; }
  return false;
}

bool parseWorkOverride(const char* s, WorkOverride& out) {
  if (!s) return false;
  if (strcmp(s, "auto") == 0) { out = WorkOverride::Auto; return true; }
  if (strcmp(s, "light") == 0) { out = WorkOverride::Light; return true; }
  if (strcmp(s, "moderate") == 0) { out = WorkOverride::Moderate; return true; }
  if (strcmp(s, "heavy") == 0) { out = WorkOverride::Heavy; return true; }
  return false;
}

bool parseDemoScn(const char* s, DemoScn& out) {
  if (!s) return false;
  if (strcmp(s, "fever") == 0) { out = DemoScn::Fever; return true; }
  if (strcmp(s, "dehydrated") == 0) { out = DemoScn::Dehydrated; return true; }
  if (strcmp(s, "heatstroke") == 0) { out = DemoScn::Heatstroke; return true; }
  if (strcmp(s, "clear") == 0) { out = DemoScn::Clear; return true; }
  return false;
}

bool parseFallAction(const char* s, FallAction& out) {
  if (!s) return false;
  if (strcmp(s, "test") == 0) { out = FallAction::Test; return true; }
  if (strcmp(s, "cancel") == 0) { out = FallAction::Cancel; return true; }
  return false;
}

}  // namespace core
