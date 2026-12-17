// sim_scenario.h - what the virtual worker does over the day.
//
//   full_shift  : construction work in the sun with short breaks in the shade
//                 (09:00-09:10, 10:40-10:50, lunch 12:00-13:00, 14:30-14:45);
//                 armband removed 09:40-09:50 (worker keeps working);
//                 hammering (motion artifact burst, ISO "high") 10:00-10:20.
//                 Reaches danger before noon unless cooled / rested.
//                 JOS-3 body (default): moderate work, alternating sun and shade
//                 tasks, heavy work (ISO high) 10:00-10:20 and 13:00-13:30
//                 (see docs/SIMULATOR.md: continuous heavy work in full sun is
//                 uncompensable in JOS-3 and drives core past 41 C before noon).
//                 --body simple keeps the original schedule: heavy work in the
//                 sun all day, so the old model's validation runs reproduce.
//   shade_light : light work in the shade; one fall at 10:15:00, lies still
//                 45 s, sits 10 min, then light work again.
//   rest        : sitting in the shade all day.
//   artifact    : moderate work in the shade with 60 s hammering bursts every
//                 4 min (relative to the start time).
//   removed     : light work in the shade; armband off for 5 min starting
//                 10 min after the start, then again every hour.
//   loose_band  : full_shift, plus a loose band 13:00-13:10 while the worker
//                 does heavy work in the sun (hottest hour): the PPG loses
//                 contact, the band stays on the moving arm. Must NOT be "removed".
#pragma once
#include <stdint.h>

namespace sim {

enum class Work : uint8_t { Rest = 0, Light = 1, Moderate = 2, Heavy = 3 };
enum class ScenarioId : uint8_t { FullShift, ShadeLight, Rest, Artifact, Removed, LooseBand };

struct Activity {
  Work work = Work::Rest;
  bool sun = false;     // in direct sun (else shade)
  bool worn = true;     // armband on the arm
  bool hammer = false;  // hammering: strong arm jolts at ~2 Hz
  bool loose = false;   // band on the arm but loose: PPG has no skin contact
};

class Scenario {
 public:
  // legacy = the schedule of the original simple body model (--body simple).
  explicit Scenario(ScenarioId id, bool legacy = false) : id_(id), legacy_(legacy) {}
  static bool parse(const char* name, ScenarioId& out);
  static const char* name(ScenarioId id);
  // localSec: seconds since local midnight; elapsedSec: since the sim start.
  Activity at(double localSec, double elapsedSec) const;
  // Local time (s since midnight) of the scheduled fall, or -1.
  double fallLocalSec() const;
  ScenarioId id() const { return id_; }
  bool legacy() const { return legacy_; }

 private:
  ScenarioId id_;
  bool legacy_;
};

}  // namespace sim
