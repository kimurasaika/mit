#include "sim_weather.h"

#include <math.h>

#include "sim_rng.h"

namespace sim {

namespace {
struct Anchor {
  double h, ta, rh;
};
// Hourly anchors (local time). Clear hot day, Bangkok.
const Anchor kDay[] = {
    {0, 27.5, 80}, {6, 26.8, 84}, {7, 28.0, 79},  {8, 29.5, 72},  {9, 31.2, 66},
    {10, 33.0, 60}, {11, 34.3, 55}, {12, 35.3, 52}, {13, 35.9, 49}, {14, 36.0, 48},
    {15, 35.6, 50}, {16, 34.6, 53}, {17, 33.2, 58}, {18, 31.8, 63}, {19, 30.6, 68},
    {21, 29.4, 72}, {24, 27.5, 80},
};
const int kN = sizeof(kDay) / sizeof(kDay[0]);
const double kSunrise = 6.6, kSunset = 17.9;
}  // namespace

double Weather::sunShape(double h) {
  if (h <= kSunrise || h >= kSunset) return 0.0;
  const double s = sin(3.141592653589793 * (h - kSunrise) / (kSunset - kSunrise));
  return pow(s, 0.8);
}

WeatherSample Weather::at(double localSec) const {
  double t = fmod(localSec, 86400.0);
  if (t < 0) t += 86400.0;
  const double h = t / 3600.0;
  double ta = kDay[0].ta, rh = kDay[0].rh;
  for (int i = 0; i < kN - 1; ++i) {
    if (h >= kDay[i].h && h <= kDay[i + 1].h) {
      double f = (h - kDay[i].h) / (kDay[i + 1].h - kDay[i].h);
      f = 0.5 - 0.5 * cos(3.141592653589793 * f);
      ta = kDay[i].ta + (kDay[i + 1].ta - kDay[i].ta) * f;
      rh = kDay[i].rh + (kDay[i + 1].rh - kDay[i].rh) * f;
      break;
    }
  }
  // Absolute time for the noise so it is continuous across midnight.
  const double nT = 0.30 * valueNoise(seed_ + 11, localSec, 420.0) + 0.12 * valueNoise(seed_ + 12, localSec, 97.0);
  ta += nT;
  rh += 2.0 * valueNoise(seed_ + 13, localSec, 600.0) - 3.0 * nT;
  if (rh < 20) rh = 20;
  if (rh > 98) rh = 98;

  // Clouds: only when the slow noise is high (mostly clear sky).
  const double c = valueNoise(seed_ + 14, localSec, 900.0);
  double cloud = 1.0;
  if (c > 0.45) {
    double k = (c - 0.45) / 0.3;
    if (k > 1) k = 1;
    cloud = 1.0 - 0.6 * k;
  }
  WeatherSample w;
  w.ta = ta;
  w.rh = rh;
  w.cloud = cloud;
  w.globeExcess = 14.6 * sunShape(h) * cloud;
  return w;
}

}  // namespace sim
