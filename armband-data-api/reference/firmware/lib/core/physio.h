// physio.h - core temperature from heart rate (ECTemp) and the
// Physiological Strain Index (PSI).
//
// ECTemp: Buller MJ, Tharion WJ, Cheuvront SN, et al. "Estimation of human
// core temperature from sequential heart rate observations."
// Physiol Meas 2013;34(7):781-798. doi:10.1088/0967-3334/34/7/781
//   time update:   CT = CT,  v = v + gamma^2                (gamma = 0.022 C / min)
//   observation:   HR = b2*CT^2 + b1*CT + b0                 (b2 -4.5714, b1 384.4286, b0 -7887.1)
//                  c  = 2*b2*CT + b1 = -9.1428*CT + 384.4286
//                  k  = v*c / (c^2*v + sigma^2)              (sigma = 18.88 bpm)
//                  CT = CT + k*(HR - model(CT)),  v = (1 - k*c)*v
//   CT0 = 37.1 C, v0 = 0. One step per minute on the mean trusted HR of that
//   minute; a minute with no trusted HR does the time update only.
//
// PSI: Moran DS, Shitzer A, Pandolf KB. "A physiological strain index to
// evaluate heat stress." Am J Physiol 1998;275:R129-R134.
//   PSI = 5*(Tc - Tc0)/(39.5 - Tc0) + 5*(HR - HR0)/(180 - HR0), clamped 0..10
#pragma once
#include "config.h"

namespace core {

float ectempHrModel(float ct);  // expected steady-state HR (bpm) at core temperature ct

class EcTemp {
 public:
  EcTemp() { reset(); }
  void reset(float ct0 = ECT_CT0, float v0 = ECT_V0) {
    ct_ = ct0;
    v_ = v0;
    steps_ = 0;
  }
  // One 1-minute step. hrMean = mean trusted HR of the minute, NAN = none.
  // rScale >= 1 inflates the observation variance (sigma^2) for a minute that
  // holds only a few trusted seconds.
  void step(float hrMean, float rScale = 1.0f);
  float ct() const { return ct_; }
  float var() const { return v_; }
  unsigned long steps() const { return steps_; }

 private:
  float ct_, v_;
  unsigned long steps_;
};

// NAN if tc or hr is missing. Result clamped to 0..10.
float psiMoran(float tc, float hr, float tc0 = PSI_TC0, float hr0 = PROFILE_HR_REST_DEFAULT);

// Age-predicted maximal heart rate (Tanaka, Monahan, Seals 2001): 208 - 0.7*age.
inline float hrMaxTanaka(float age) { return 208.0f - 0.7f * age; }

}  // namespace core
