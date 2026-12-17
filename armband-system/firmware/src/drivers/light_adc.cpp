#include "light_adc.h"

#include <Arduino.h>

namespace drv {

bool AdcLight::begin() {
  if (pin_ < 0) return false;
  pinMode(pin_, INPUT);  // the LM358 drives the line: no pull-up
  analogReadResolution(12);
  analogSetPinAttenuation(pin_, ADC_11db);  // ~0..3.1 V on the S3 (~0..2.5 V on the C3)
  return true;
}

bool AdcLight::read(float& mv) {
  if (pin_ < 0) return false;
  uint32_t sum = 0;
  for (int i = 0; i < 4; ++i) sum += analogReadMilliVolts(pin_);
  mv = (float)sum / 4.0f;
  return true;
}

}  // namespace drv
