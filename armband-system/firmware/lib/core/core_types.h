// core_types.h - small shared types and helpers for lib/core.
#pragma once
#include <math.h>
#include <stdint.h>

namespace core {

enum class Risk : uint8_t { Ok = 0, Caution = 1, Warning = 2, Danger = 3 };
enum class ActLevel : uint8_t { Rest = 0, Light = 1, Moderate = 2, Heavy = 3 };
enum class WearState : uint8_t { Worn = 0, Working = 1, Resting = 2, Removed = 3 };
enum class WorkOverride : uint8_t { Auto = 0, Light = 1, Moderate = 2, Heavy = 3 };
enum class VibePattern : uint8_t { None = 0, Caution, Warning, Danger, Test };
enum class RobotMode : uint8_t { Idle = 0, Going, Cooling, Returning };
// Demo mode (cmd "scn"): scenarios of the built-in virtual worker; Clear removes all.
enum class DemoScn : uint8_t { None = 0, Fever, Dehydrated, Heatstroke, Clear };
static const int DEMO_SCN_MAX = 3;  // fever, dehydrated, heatstroke can be active together
// cmd "fall": action
enum class FallAction : uint8_t { None = 0, Test, Cancel };
// telemetry demo.sim: fields whose value comes from the virtual worker (order = JSON order)
enum : uint8_t { DEMO_SIM_HR = 1u << 0, DEMO_SIM_SKIN = 1u << 1, DEMO_SIM_CORE = 1u << 2 };

// "why" reason bits (risk). Order = order printed in JSON.
enum : uint8_t {
  WHY_PSI = 1u << 0,
  WHY_CORE = 1u << 1,
  WHY_HR = 1u << 2,
  WHY_WBGT = 1u << 3,
  WHY_HI = 1u << 4,
  WHY_SKIN = 1u << 5,
  WHY_SUN = 1u << 6,  // minutes in hot sun (light sensor, sun_exposure.h): environment reason
};
static const int WHY_COUNT = 7;
static const uint8_t WHY_BODY = WHY_PSI | WHY_CORE | WHY_HR | WHY_SKIN;

const char* riskName(Risk r);
const char* actLevelName(ActLevel a);
const char* wearStateName(WearState s);
const char* vibePatternName(VibePattern p);
const char* robotModeName(RobotMode m);
const char* whyName(int bitIndex);  // 0..WHY_COUNT-1
const char* demoScnName(DemoScn s);  // fever | dehydrated | heatstroke | clear ("" for None)

bool parseVibePattern(const char* s, VibePattern& out);
bool parseWorkOverride(const char* s, WorkOverride& out);
bool parseDemoScn(const char* s, DemoScn& out);
bool parseFallAction(const char* s, FallAction& out);  // test | cancel

inline bool isNum(float x) { return !(x != x) && x < 1e30f && x > -1e30f; }
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

}  // namespace core
