// virtual_worker.h - demo mode's built-in virtual worker (stage demo, hub cmd "demo").
//
// No new physiology: it is the PC simulator's simple body (simple_body.h, the
// same equations as `--body simple`) plus ECTemp's HR-core curve (physio.h
// ectempHrModel) for "HR follows core", run in STAGE TIME:
//
//   core : first order toward simple_body::coreSteadyC(work, WBGT, cooling)
//          + fever 1.0 C + dehydrated 0.3 C, time constant DEMO_CORE_TAU_S (60 s;
//          the simulator's 25 min would show nothing on stage). heatstroke: toward
//          max(that, 40.5 C) with DEMO_HEATSTROKE_TAU_S (20 s).
//   HR   : hr_rest + W(t) + ectempHrModel(core) - ectempHrModel(37.0)
//          (+ 20 bpm dehydrated), clamped to [hr_rest - 8, 208 - 0.7 age];
//          W(t) = simple_body work term, tau 25 s up / 40 s down (simulator values).
//   skin : first order toward simple_body::skinSteadyC, DEMO_SKIN_TAU_S (60 s).
// Inputs: the real work level (act_lvl or the hub's profile "work" override),
// the real amb / rh when the band has them (else 30 C / 60 %), the band's WBGT
// when it has one (else WBGT from amb / rh with a shade globe, Ta + 1 C), the
// profile hr_rest / age and the "cooling" flag (simulator cooling effect 0.2 C).
//
// ArmbandApp uses it only while demo is on: hr when there is no PPG, skin when
// there is no skin sensor, and core always (the core estimator steps once per
// minute and cannot show a scenario within 60 s); those fields are listed in
// telemetry demo.sim. sensors.* keep meaning "hardware present".
#pragma once
#include <stdint.h>

#include "core_types.h"

#ifndef DEMO_TTL_DEFAULT_S
#define DEMO_TTL_DEFAULT_S 900         // demo on without ttl_s, or turned on by "scn"
#endif
#ifndef DEMO_TTL_MIN_S
#define DEMO_TTL_MIN_S 60
#endif
#ifndef DEMO_TTL_MAX_S
#define DEMO_TTL_MAX_S 7200
#endif
#ifndef DEMO_CORE_TAU_S
#define DEMO_CORE_TAU_S 60.0f          // stage time (simulator: 25 min)
#endif
#ifndef DEMO_HEATSTROKE_TAU_S
#define DEMO_HEATSTROKE_TAU_S 20.0f    // heatstroke: core toward DEMO_HEATSTROKE_C fast
#endif
#ifndef DEMO_SKIN_TAU_S
#define DEMO_SKIN_TAU_S 60.0f          // stage time (simulator: 4 min)
#endif
#ifndef DEMO_FEVER_C
#define DEMO_FEVER_C 1.0f
#endif
#ifndef DEMO_DEHYD_C
#define DEMO_DEHYD_C 0.3f
#endif
#ifndef DEMO_DEHYD_HR
#define DEMO_DEHYD_HR 20.0f
#endif
#ifndef DEMO_HEATSTROKE_C
#define DEMO_HEATSTROKE_C 40.5f
#endif
#ifndef DEMO_AMB_DEFAULT_C
#define DEMO_AMB_DEFAULT_C 30.0f       // no air sensor and no site env
#endif
#ifndef DEMO_RH_DEFAULT
#define DEMO_RH_DEFAULT 60.0f
#endif
#ifndef DEMO_COOLING_C
#define DEMO_COOLING_C 0.2f            // simulator --cooling-effect default
#endif
#ifndef DEMO_CORE_VAR
#define DEMO_CORE_VAR 0.01f            // telemetry core_var of the virtual core (SD 0.1 C)
#endif

namespace core {

struct VwInputs {
  ActLevel work = ActLevel::Rest;  // unknown work level = rest
  float amb = NAN, rh = NAN;       // NAN = DEMO_AMB_DEFAULT_C / DEMO_RH_DEFAULT
  float wbgt = NAN;                // NAN = from amb / rh with a shade globe
  float hrRest = 70.0f, age = 35.0f;
  bool cooling = false;
  bool fever = false, dehydrated = false, heatstroke = false;
};

class VirtualWorker {
 public:
  VirtualWorker() { reset(VwInputs()); }
  // Start at the steady state of `in` WITHOUT scenarios (they then act in stage time).
  void reset(const VwInputs& in);
  void step(const VwInputs& in, float dtS);  // ArmbandApp: once per second
  float core() const { return (float)tc_; }
  float hr() const { return (float)hr_; }
  float skin() const { return (float)tsk_; }

 private:
  double hrNow(const VwInputs& in) const;
  double tc_, weff_, tsk_, hr_;
};

}  // namespace core
