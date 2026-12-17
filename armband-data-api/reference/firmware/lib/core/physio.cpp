#include "physio.h"

#include <math.h>

#include "core_types.h"

namespace core {

float ectempHrModel(float ct) { return ECT_B2 * ct * ct + ECT_B1 * ct + ECT_B0; }

void EcTemp::step(float hrMean, float rScale) {
  // Time update: core temperature is a random walk.
  v_ += ECT_GAMMA * ECT_GAMMA;
  // Observation update (extended Kalman filter, linearised at the prior CT).
  if (isNum(hrMean)) {
    const float c = 2.0f * ECT_B2 * ct_ + ECT_B1;
    const float r = ECT_SIGMA * ECT_SIGMA * (rScale > 1.0f ? rScale : 1.0f);
    const float k = v_ * c / (c * c * v_ + r);
    ct_ += k * (hrMean - ectempHrModel(ct_));
    v_ = (1.0f - k * c) * v_;
  }
  ++steps_;
}

float psiMoran(float tc, float hr, float tc0, float hr0) {
  if (!isNum(tc) || !isNum(hr) || !isNum(tc0) || !isNum(hr0)) return NAN;
  const float dTc = PSI_TC_MAX - tc0;
  const float dHr = PSI_HR_MAX - hr0;
  if (dTc <= 0.1f || dHr <= 1.0f) return NAN;
  const float p = 5.0f * (tc - tc0) / dTc + 5.0f * (hr - hr0) / dHr;
  return clampf(p, 0.0f, 10.0f);
}

}  // namespace core
