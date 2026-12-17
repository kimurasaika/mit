#include "heat.h"

#include <math.h>

namespace core {

float heatIndexC(float ta, float rh) {
  if (!isNum(ta) || !isNum(rh)) return NAN;
  rh = clampf(rh, 0.0f, 100.0f);
  const float T = cToF(ta);
  const float R = rh;
  // NWS: compute the simple formula first; if its average with T is < 80 F, use it.
  const float simple = 0.5f * (T + 61.0f + ((T - 68.0f) * 1.2f) + (R * 0.094f));
  if (0.5f * (simple + T) < 80.0f) return fToC(simple);

  float hi = -42.379f + 2.04901523f * T + 10.14333127f * R - 0.22475541f * T * R -
             0.00683783f * T * T - 0.05481717f * R * R + 0.00122874f * T * T * R +
             0.00085282f * T * R * R - 0.00000199f * T * T * R * R;
  if (R < 13.0f && T >= 80.0f && T <= 112.0f) {
    hi -= ((13.0f - R) / 4.0f) * sqrtf((17.0f - fabsf(T - 95.0f)) / 17.0f);
  } else if (R > 85.0f && T >= 80.0f && T <= 87.0f) {
    hi += ((R - 85.0f) / 10.0f) * ((87.0f - T) / 5.0f);
  }
  return fToC(hi);
}

float wetBulbStullC(float ta, float rh) {
  if (!isNum(ta) || !isNum(rh)) return NAN;
  const float R = clampf(rh, 5.0f, 99.0f);  // validity range of the fit
  const float T = ta;
  return T * atanf(0.151977f * sqrtf(R + 8.313659f)) + atanf(T + R) - atanf(R - 1.676331f) +
         0.00391838f * powf(R, 1.5f) * atanf(0.023101f * R) - 4.686035f;
}

float naturalWetBulbC(float ta, float rh, float tg, float v) {
  if (!isNum(ta) || !isNum(rh) || !isNum(tg)) return NAN;
  if (!isNum(v) || v < 0.3f) v = 0.3f;  // Bernard's fit starts at 0.3 m/s
  const float tpwb = wetBulbStullC(ta, rh);
  const float d = tg - ta;
  // Radiant branch (globe at least 4 C above air).
  const float hot = tpwb + 0.25f * d + 0.1f / powf(v, 1.1f) - 0.2f;
  // Low-radiation branch.
  const float cool = (v > 3.0f) ? tpwb : ta - (0.96f + 0.069f * log10f(v)) * (ta - tpwb);
  if (d >= 4.0f) return hot;
  if (d <= 3.0f) return cool;
  const float w = d - 3.0f;  // linear blend over 3..4 C
  return cool + w * (hot - cool);
}

float wbgtOutdoorC(float ta, float rh, float tg) {
  const float tnwb = naturalWetBulbC(ta, rh, tg);
  if (!isNum(tnwb)) return NAN;
  return 0.7f * tnwb + 0.2f * tg + 0.1f * ta;
}

// ISO 7726 forced convection: h_cg / (eps sigma) = 1.1e8 v^0.6 / (eps D^0.4), eps = 0.95.
static float globeConvCoef(float v, float d) {
  if (!isNum(v) || v < 0.1f) v = 0.1f;
  if (!isNum(d) || d < 0.01f) d = 0.01f;
  return 1.1e8f * powf(v, 0.6f) / (0.95f * powf(d, 0.4f));
}

static inline float k4(float c) {
  const float k = c + 273.15f;
  const float k2 = k * k;
  return k2 * k2;
}

float meanRadiantTempC(float tg, float ta, float v, float d) {
  if (!isNum(tg) || !isNum(ta)) return NAN;
  float x = k4(tg) + globeConvCoef(v, d) * (tg - ta);
  if (x <= 0) return NAN;
  return sqrtf(sqrtf(x)) - 273.15f;
}

float globeTempForMrtC(float tmrt, float ta, float v, float d) {
  if (!isNum(tmrt) || !isNum(ta)) return NAN;
  // f(tg) = k4(tg) + C (tg - ta) - k4(tmrt) rises with tg; the root lies between ta and tmrt.
  const float c = globeConvCoef(v, d);
  const float target = k4(tmrt);
  float lo = ta < tmrt ? ta : tmrt;
  float hi = ta < tmrt ? tmrt : ta;
  for (int i = 0; i < 32; ++i) {
    const float mid = 0.5f * (lo + hi);
    if (k4(mid) + c * (mid - ta) < target)
      lo = mid;
    else
      hi = mid;
  }
  return 0.5f * (lo + hi);
}

float globeStdFromSmallC(float tgSmall, float ta, float v, float dSmall) {
  const float tmrt = meanRadiantTempC(tgSmall, ta, v, dSmall);
  return globeTempForMrtC(tmrt, ta, v, GLOBE_STD_DIAMETER_M);
}

float wbgtLimitC(ActLevel lvl) {
  switch (lvl) {
    case ActLevel::Rest:
    case ActLevel::Light: return WBGT_LIM_LIGHT;
    case ActLevel::Moderate: return WBGT_LIM_MODERATE;
    case ActLevel::Heavy: return WBGT_LIM_HEAVY;
  }
  return WBGT_LIM_MODERATE;
}

}  // namespace core
