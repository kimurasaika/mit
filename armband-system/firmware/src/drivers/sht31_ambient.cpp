#include "sht31_ambient.h"

#include <math.h>

namespace drv {

bool Sht31Ambient::begin() {
  ok_ = false;
  const uint8_t other = (addr_ == 0x44) ? 0x45 : 0x44;
  if (sht_.begin(addr_)) {
    ok_ = true;
  } else if (sht_.begin(other)) {
    addr_ = other;
    ok_ = true;
  }
  if (ok_) sht_.heater(false);
  return ok_;
}

bool Sht31Ambient::read(float& celsius, float& rh) {
  if (!ok_) return false;
  float t = NAN, h = NAN;
  if (!sht_.readBoth(&t, &h)) return false;  // CRC or bus error
  if (!(t > -40.0f && t < 125.0f) || !(h >= 0.0f && h <= 100.0f)) return false;
  celsius = t;
  rh = h;
  return true;
}

}  // namespace drv
