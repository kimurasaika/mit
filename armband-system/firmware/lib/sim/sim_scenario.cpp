#include "sim_scenario.h"

#include <math.h>
#include <string.h>

namespace sim {

namespace {
struct Seg {
  int fromMin, toMin;  // local minutes [from, to)
  Work work;
  bool sun;
  bool hammer;
};

#define HM(h, m) ((h) * 60 + (m))

// JOS-3 body (default). Moderate work (ISO 8996 class 2: sustained hand and arm
// work, light pushing, walking) alternating between sun and shade tasks, heavy
// work (class 3: sledgehammer, carrying) in two blocks. Same breaks, removal and
// hammering times as the legacy schedule below.
const Seg kFullShift[] = {
    {HM(8, 0), HM(8, 30), Work::Moderate, false, false},  // setting up in the shade
    {HM(8, 30), HM(9, 0), Work::Moderate, true, false},
    {HM(9, 0), HM(9, 10), Work::Rest, false, false},       // short break in the shade
    {HM(9, 10), HM(10, 0), Work::Moderate, true, false},   // band removed 09:40-09:50
    {HM(10, 0), HM(10, 20), Work::Heavy, true, true},      // hammering burst
    {HM(10, 20), HM(10, 40), Work::Moderate, false, false},
    {HM(10, 40), HM(10, 50), Work::Rest, false, false},    // short break
    {HM(10, 50), HM(11, 20), Work::Moderate, true, false},
    {HM(11, 20), HM(11, 40), Work::Moderate, false, false},
    {HM(11, 40), HM(12, 0), Work::Moderate, true, false},
    {HM(12, 0), HM(13, 0), Work::Rest, false, false},      // lunch
    {HM(13, 0), HM(13, 30), Work::Heavy, true, false},     // carrying in the sun (loose_band 13:00-13:10)
    {HM(13, 30), HM(14, 0), Work::Moderate, false, false},
    {HM(14, 0), HM(14, 30), Work::Moderate, true, false},
    {HM(14, 30), HM(14, 45), Work::Rest, false, false},
    {HM(14, 45), HM(15, 30), Work::Moderate, true, false},
    {HM(15, 30), HM(16, 0), Work::Moderate, false, false},
    {HM(16, 0), HM(17, 0), Work::Moderate, true, false},
};
const int kFullShiftN = sizeof(kFullShift) / sizeof(kFullShift[0]);

// Legacy schedule (--body simple): heavy work in the sun all day.
const Seg kFullShiftLegacy[] = {
    {HM(8, 0), HM(9, 0), Work::Heavy, true, false},
    {HM(9, 0), HM(9, 10), Work::Rest, false, false},  // short break in the shade
    {HM(9, 10), HM(10, 0), Work::Heavy, true, false},
    {HM(10, 0), HM(10, 20), Work::Heavy, true, true},  // hammering burst
    {HM(10, 20), HM(10, 40), Work::Heavy, true, false},
    {HM(10, 40), HM(10, 50), Work::Rest, false, false},  // short break
    {HM(10, 50), HM(12, 0), Work::Heavy, true, false},
    {HM(12, 0), HM(13, 0), Work::Rest, false, false},  // lunch
    {HM(13, 0), HM(14, 30), Work::Heavy, true, false},
    {HM(14, 30), HM(14, 45), Work::Rest, false, false},
    {HM(14, 45), HM(17, 0), Work::Heavy, true, false},
};
const int kFullShiftLegacyN = sizeof(kFullShiftLegacy) / sizeof(kFullShiftLegacy[0]);
const int kFullShiftRemovedFrom = HM(9, 40), kFullShiftRemovedTo = HM(9, 50);
const int kLooseFrom = HM(13, 0), kLooseTo = HM(13, 10);

const Seg kShadeLight[] = {
    {HM(8, 0), HM(10, 15), Work::Light, false, false},
    {HM(10, 16), HM(10, 26), Work::Rest, false, false},  // sits down after the fall
    {HM(10, 26), HM(12, 0), Work::Light, false, false},
    {HM(12, 0), HM(13, 0), Work::Rest, false, false},
    {HM(13, 0), HM(17, 0), Work::Light, false, false},
};
const int kShadeLightN = sizeof(kShadeLight) / sizeof(kShadeLight[0]);
const double kShadeLightFall = HM(10, 15) * 60.0;

Activity fromTable(const Seg* t, int n, double localSec) {
  Activity a;
  const double m = localSec / 60.0;
  for (int i = 0; i < n; ++i) {
    if (m >= t[i].fromMin && m < t[i].toMin) {
      a.work = t[i].work;
      a.sun = t[i].sun;
      a.hammer = t[i].hammer;
      return a;
    }
  }
  return a;  // outside the shift: resting in the shade
}
}  // namespace

bool Scenario::parse(const char* s, ScenarioId& out) {
  if (!s) return false;
  if (strcmp(s, "full_shift") == 0) { out = ScenarioId::FullShift; return true; }
  if (strcmp(s, "shade_light") == 0) { out = ScenarioId::ShadeLight; return true; }
  if (strcmp(s, "rest") == 0) { out = ScenarioId::Rest; return true; }
  if (strcmp(s, "artifact") == 0) { out = ScenarioId::Artifact; return true; }
  if (strcmp(s, "removed") == 0) { out = ScenarioId::Removed; return true; }
  if (strcmp(s, "loose_band") == 0) { out = ScenarioId::LooseBand; return true; }
  return false;
}

const char* Scenario::name(ScenarioId id) {
  switch (id) {
    case ScenarioId::FullShift: return "full_shift";
    case ScenarioId::ShadeLight: return "shade_light";
    case ScenarioId::Rest: return "rest";
    case ScenarioId::Artifact: return "artifact";
    case ScenarioId::Removed: return "removed";
    case ScenarioId::LooseBand: return "loose_band";
  }
  return "?";
}

double Scenario::fallLocalSec() const { return id_ == ScenarioId::ShadeLight ? kShadeLightFall : -1.0; }

Activity Scenario::at(double localSec, double elapsedSec) const {
  double t = fmod(localSec, 86400.0);
  if (t < 0) t += 86400.0;
  Activity a;
  switch (id_) {
    case ScenarioId::FullShift:
    case ScenarioId::LooseBand: {
      a = legacy_ ? fromTable(kFullShiftLegacy, kFullShiftLegacyN, t) : fromTable(kFullShift, kFullShiftN, t);
      const double m = t / 60.0;
      if (m >= kFullShiftRemovedFrom && m < kFullShiftRemovedTo) a.worn = false;
      if (id_ == ScenarioId::LooseBand && m >= kLooseFrom && m < kLooseTo) a.loose = true;
      break;
    }
    case ScenarioId::ShadeLight:
      a = fromTable(kShadeLight, kShadeLightN, t);
      break;
    case ScenarioId::Rest:
      a.work = Work::Rest;
      break;
    case ScenarioId::Artifact: {
      a.work = Work::Moderate;
      const double c = fmod(elapsedSec, 240.0);
      a.hammer = (c >= 120.0 && c < 180.0);
      break;
    }
    case ScenarioId::Removed: {
      a.work = Work::Light;
      const double c = fmod(elapsedSec, 3600.0);
      a.worn = !(c >= 600.0 && c < 900.0);
      break;
    }
  }
  return a;
}

}  // namespace sim
