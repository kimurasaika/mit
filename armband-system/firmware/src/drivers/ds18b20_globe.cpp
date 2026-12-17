#include "ds18b20_globe.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"

namespace drv {

bool Ds18b20Globe::begin() {
  ok_ = pending_ = false;
  dt_.begin();
  if (dt_.getDeviceCount() == 0) return false;
  if (!dt_.getAddress(addr_, 0)) return false;
  if (!dt_.validAddress(addr_)) return false;
  dt_.setResolution(addr_, GLOBE_RESOLUTION_BITS);
  dt_.setWaitForConversion(false);
  waitMs_ = (uint32_t)dt_.millisToWaitForConversion(GLOBE_RESOLUTION_BITS);
  ok_ = true;
  return true;
}

void Ds18b20Globe::request() {
  if (!ok_) return;
  dt_.requestTemperaturesByAddress(addr_);
  reqAt_ = millis();
  pending_ = true;
}

bool Ds18b20Globe::poll(float& celsius) {
  if (!ok_ || !pending_) return false;
  // Time-based (no bus traffic while waiting); +10 ms margin.
  if (millis() - reqAt_ < waitMs_ + 10u) return false;
  pending_ = false;
  const float c = dt_.getTempC(addr_);
  // -127 = disconnected / CRC error; exactly 85.0 = power-on value (no conversion ran).
  if (c <= DEVICE_DISCONNECTED_C + 1.0f || c == 85.0f || !(c > -40.0f && c < 125.0f)) {
    celsius = NAN;
  } else {
    celsius = c;
  }
  return true;
}

}  // namespace drv
