#include "esp_power.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"
#include "net_link.h"

namespace drv {

void EspPower::begin() {
  if (!enabled_) return;
  pinMode(pin_, INPUT);  // no pull-up: it would load the divider
  analogReadResolution(12);
  analogSetPinAttenuation(pin_, ADC_11db);  // ~0..2.5 V (C3) / ~0..3.1 V (S3); 4.2 V / 2 = 2.1 V
  started_ = true;
}

float EspPower::readNow() {
  if (!enabled_ || !started_) return NAN;
  uint32_t sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogReadMilliVolts(pin_);
  return (sum / 8.0f) * ratio_ / 1000.0f;
}

bool EspPower::batteryVolts(float& v) {
  if (!enabled_ || !started_) return false;
  const uint32_t now = millis();
  if (!haveV_ || now - lastMs_ >= BAT_PERIOD_MS) {
    lastMs_ = now;
    v_ = readNow();
    haveV_ = true;
  }
  if (!(v_ >= BAT_MIN_V && v_ <= BAT_MAX_V)) return false;  // no LiPo on BAT+ / divider missing
  v = v_;
  return true;
}

bool EspPower::rssi(int& dbm) { return net_ && net_->rssi(dbm); }

}  // namespace drv
