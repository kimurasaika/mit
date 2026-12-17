#include "virtual_worker.h"

#include "heat.h"
#include "physio.h"
#include "simple_body.h"

namespace core {

namespace {

struct Env {
  double ta, tg, wbgt;
  int w;
  double cool;
};

Env envOf(const VwInputs& in) {
  Env e;
  const float ta = isNum(in.amb) ? in.amb : DEMO_AMB_DEFAULT_C;
  const float rh = isNum(in.rh) ? in.rh : DEMO_RH_DEFAULT;
  const float tg = ta + (float)simple_body::kShadeGlobeExcessC;
  float wbgt = isNum(in.wbgt) ? in.wbgt : wbgtOutdoorC(ta, rh, tg);
  if (!isNum(wbgt)) wbgt = 25.0f;  // no heat term
  e.ta = ta;
  e.tg = tg;
  e.wbgt = wbgt;
  e.w = (int)in.work;
  if (e.w < 0 || e.w > 3) e.w = 0;
  e.cool = in.cooling ? (double)DEMO_COOLING_C : 0.0;
  return e;
}

double lag(double x, double target, double dt, double tau) {
  const double k = tau > 0 ? dt / tau : 1.0;
  return x + (target - x) * (k > 1.0 ? 1.0 : k);
}

}  // namespace

double VirtualWorker::hrNow(const VwInputs& in) const {
  // HR follows core on ECTemp's HR-core curve (physio.h), around the simulator's 37.0 C reference.
  double hr = (double)in.hrRest + weff_ + (double)ectempHrModel((float)tc_) - (double)ectempHrModel(37.0f) -
              4.0 * (in.cooling ? (double)DEMO_COOLING_C : 0.0);
  if (in.dehydrated) hr += (double)DEMO_DEHYD_HR;
  const double lo = (double)in.hrRest - 8.0, hi = (double)hrMaxTanaka(in.age);
  return hr < lo ? lo : (hr > hi ? hi : hr);
}

void VirtualWorker::reset(const VwInputs& in) {
  const Env e = envOf(in);
  tc_ = simple_body::coreSteadyC(e.w, e.wbgt, e.cool);
  weff_ = simple_body::kHrWork[e.w];
  tsk_ = simple_body::skinSteadyC(e.w, e.ta, e.tg, tc_, e.cool);
  VwInputs plain = in;
  plain.fever = plain.dehydrated = plain.heatstroke = false;
  hr_ = hrNow(plain);
}

void VirtualWorker::step(const VwInputs& in, float dtS) {
  const Env e = envOf(in);
  const double dt = dtS > 0 ? (double)dtS : 0.0;
  double tss = simple_body::coreSteadyC(e.w, e.wbgt, e.cool);
  if (in.fever) tss += (double)DEMO_FEVER_C;
  if (in.dehydrated) tss += (double)DEMO_DEHYD_C;
  double tau = (double)DEMO_CORE_TAU_S;
  if (in.heatstroke) {
    if (tss < (double)DEMO_HEATSTROKE_C) tss = (double)DEMO_HEATSTROKE_C;
    tau = (double)DEMO_HEATSTROKE_TAU_S;
  }
  tc_ = lag(tc_, tss, dt, tau);
  const double wt = simple_body::kHrWork[e.w];
  weff_ = lag(weff_, wt, dt, wt > weff_ ? simple_body::kHrUpTauS : simple_body::kHrDownTauS);
  tsk_ = lag(tsk_, simple_body::skinSteadyC(e.w, e.ta, e.tg, tc_, e.cool), dt, (double)DEMO_SKIN_TAU_S);
  hr_ = hrNow(in);
}

}  // namespace core
