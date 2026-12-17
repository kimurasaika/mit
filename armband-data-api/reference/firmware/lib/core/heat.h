// heat.h - heat index, wet bulb, natural wet bulb and WBGT (all in C).
//
// Heat index: NWS Rothfusz regression with the simple-formula branch below
//   80 F and both NWS adjustments.
//   https://www.wpc.ncep.noaa.gov/html/heatindex_equation.shtml
// Psychrometric wet bulb: Stull R. "Wet-bulb temperature from relative
//   humidity and air temperature." J Appl Meteor Climatol 2011;50:2267-2269.
//   Valid RH 5..99 %, T -20..50 C, error about +-1 C (mostly < 0.3 C).
// Natural wet bulb: Bernard TE, Pourmoghani M. "Prediction of workplace wet
//   bulb global temperature." Appl Occup Environ Hyg 1999;14:126-134, as given
//   in Lemke B, Kjellstrom T. Ind Health 2012;50:267-278 (Eq. 6):
//     Tg - Ta >= 4:            Tnwb = Tpwb + 0.25(Tg - Ta) + 0.1/v^1.1 - 0.2
//     Tg - Ta <  4, v > 3:     Tnwb = Tpwb
//     otherwise:               Tnwb = Ta - (0.96 + 0.069 log10 v)(Ta - Tpwb)
//   No anemometer on our devices: v = WBGT_WIND_ASSUMED_MS (1 m/s, the
//   apparent wind of a working person, as Lemke & Kjellstrom assume). Between
//   Tg - Ta = 3 and 4 C we blend linearly to avoid a 0.6 C step (our choice).
// Outdoor WBGT (ISO 7243): 0.7 Tnwb + 0.2 Tg + 0.1 Ta. ESTIMATE, see ALGORITHMS.md.
//   Tg must be the 150 mm standard globe. Our globe is a small black ball
//   (GLOBE_DIAMETER_M), which reads lower in the sun (higher convective
//   coefficient). globeStdFromSmallC() converts it through the mean radiant
//   temperature, ISO 7726 forced convection (also Thorsson et al. 2007,
//   Int J Climatol 27:1983, doi:10.1002/joc.1537):
//     Tmrt = [(Tg+273.15)^4 + 1.1e8 v^0.6 / (0.95 D^0.4) (Tg - Ta)]^0.25 - 273.15
//   then solves the same equation for D = 0.15 m by bisection.
#pragma once
#include "config.h"
#include "core_types.h"

namespace core {

float heatIndexC(float ta, float rh);            // NAN if any input NAN
float wetBulbStullC(float ta, float rh);         // psychrometric wet bulb
float naturalWetBulbC(float ta, float rh, float tg, float windMs = WBGT_WIND_ASSUMED_MS);
float wbgtOutdoorC(float ta, float rh, float tg);  // tg = 150 mm globe; NAN if any input NAN
// ISO 7726 mean radiant temperature from a globe of diameter dM (forced convection).
float meanRadiantTempC(float tg, float ta, float windMs, float dM);
// Globe temperature of diameter dM that sees mean radiant temperature tmrt (inverse of the above).
float globeTempForMrtC(float tmrt, float ta, float windMs, float dM);
// Small-ball reading -> equivalent 150 mm standard globe (NAN if any input NAN).
float globeStdFromSmallC(float tgSmall, float ta, float windMs = WBGT_WIND_ASSUMED_MS,
                         float dSmallM = GLOBE_DIAMETER_M);
float wbgtLimitC(ActLevel lvl);                  // Thai limit (rest uses the light limit)

inline float cToF(float c) { return c * 9.0f / 5.0f + 32.0f; }
inline float fToC(float f) { return (f - 32.0f) * 5.0f / 9.0f; }

}  // namespace core
