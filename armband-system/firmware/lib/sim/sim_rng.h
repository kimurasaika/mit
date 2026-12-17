// sim_rng.h - deterministic random numbers for the simulator (native only).
#pragma once
#include <math.h>
#include <stdint.h>

namespace sim {

// SplitMix64: tiny, fast, good enough for simulation noise.
class Rng {
 public:
  explicit Rng(uint64_t seed = 1) : s_(seed * 0x9E3779B97F4A7C15ull + 0x632BE59BD9B4E019ull) {}
  uint64_t next() {
    uint64_t z = (s_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  double uniform() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }  // [0,1)
  double range(double a, double b) { return a + (b - a) * uniform(); }
  double gauss() {  // Box-Muller
    if (haveSpare_) {
      haveSpare_ = false;
      return spare_;
    }
    double u1 = uniform(), u2 = uniform();
    if (u1 < 1e-300) u1 = 1e-300;
    const double r = sqrt(-2.0 * log(u1)), th = 6.283185307179586 * u2;
    spare_ = r * sin(th);
    haveSpare_ = true;
    return r * cos(th);
  }

 private:
  uint64_t s_;
  bool haveSpare_ = false;
  double spare_ = 0;
};

inline uint32_t hash32(uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// Deterministic value in [-1, 1] for integer grid point k.
inline double hashSigned(uint32_t seed, int64_t k) {
  const uint32_t h = hash32(seed * 0x9E3779B9u ^ hash32((uint32_t)k) ^ (uint32_t)(k >> 32));
  return (double)h / 2147483647.5 - 1.0;
}

// Smooth value noise in [-1, 1]: cosine interpolation between hashed grid
// points spaced `period` seconds apart. A pure function of (seed, t), so two
// processes with the same seed see the same weather.
inline double valueNoise(uint32_t seed, double t, double period) {
  const double x = t / period;
  const double fl = floor(x);
  const int64_t k = (int64_t)fl;
  const double f = x - fl;
  const double w = 0.5 - 0.5 * cos(3.141592653589793 * f);
  return hashSigned(seed, k) * (1.0 - w) + hashSigned(seed, k + 1) * w;
}

}  // namespace sim
