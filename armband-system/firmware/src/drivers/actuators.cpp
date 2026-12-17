#include "actuators.h"

#include <Arduino.h>

namespace drv {

void GpioVibrator::begin() {
  digitalWrite(pin_, activeHigh_ ? LOW : HIGH);
  pinMode(pin_, OUTPUT);
  set(false);
}

void GpioVibrator::set(bool on) {
  on_ = on;
  digitalWrite(pin_, (on == activeHigh_) ? HIGH : LOW);
}

void LedcFan::begin() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin_, freq_, bits_);
#else
  ledcSetup(ch_, freq_, bits_);
  ledcAttachPin(pin_, ch_);
#endif
  setPercent(0);
}

void LedcFan::end() {
  setPercent(0);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(pin_);
#else
  ledcDetachPin(pin_);
#endif
}

void LedcFan::setPercent(uint8_t pct) {
  if (pct > 100) pct = 100;
  pct_ = pct;
  const uint32_t maxDuty = (1u << bits_) - 1u;
  const uint32_t duty = (maxDuty * pct + 50u) / 100u;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin_, duty);
#else
  ledcWrite(ch_, duty);
#endif
}

}  // namespace drv
