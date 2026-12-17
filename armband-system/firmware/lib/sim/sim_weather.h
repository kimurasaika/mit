// sim_weather.h - a hot, sunny Bangkok day as a pure function of local time.
//
// Air temperature / RH: hourly anchor table (cosine interpolated) shaped like
// a clear hot-season day in Bangkok: about 29.5 C / 72 % at 08:00, peak
// 36 C / 48 % around 13:30-14:00, minimum 26.8 C near sunrise. Plus smooth
// noise (+-0.4 C, +-2.5 %RH, RH anti-correlated with temperature).
//
// Sun: sunrise 06:36, sunset 17:54 (Bangkok, mid December). The steady-state
// excess of a black globe in full sun over air temperature is modelled as
//   dTg_sun = 14.6 C * sin(pi * (h - 6.6) / 11.3)^0.8 * cloud
// i.e. ~6.5 C at 08:00 and ~14.6 C at noon (globe ~50 C at 12:00-14:00).
// The exponent 0.8 (not ~1.2 as for horizontal irradiance) because a sphere
// intercepts the direct beam on its cross-section whatever the sun elevation.
// Cloud: smooth noise; passing clouds dim the solar term by up to 60 %.
// A pure function of (seed, local time) so the armband and robot processes
// share the same weather timeline when they use the same --seed.
#pragma once
#include <stdint.h>

namespace sim {

struct WeatherSample {
  double ta;          // air temperature, C
  double rh;          // relative humidity, %
  double cloud;       // 1 = clear, down to 0.4 under a cloud
  double globeExcess; // steady-state Tg - Ta of a 150 mm black globe in full sun, C
};

class Weather {
 public:
  explicit Weather(uint32_t seed) : seed_(seed) {}
  WeatherSample at(double localSec) const;
  static double sunShape(double hour);  // 0..1, the solar term without clouds

 private:
  uint32_t seed_;
};

}  // namespace sim
