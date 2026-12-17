#include "therm_adc.h"

#include <Arduino.h>
#include <math.h>

namespace drv {

bool AdcThermistor::begin() {
  if (pin_ < 0) return false;
  pinMode(pin_, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(pin_, ADC_11db);  // ~0..3.1 V on the S3
  float c;
  return read(c);  // false when nothing sensible is on the pin
}

bool AdcThermistor::read(float& celsius) {
  if (pin_ < 0) return false;
  uint32_t sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogReadMilliVolts(pin_);
  const float mv = (float)sum / 8.0f;
  if (mv < 50.0f || mv > THERM_VCC_MV - 50.0f) return false;  // open or shorted
  const float r = THERM_VCC_MV / mv - 1.0f;                     // R / R0
  const float t = 1.0f / (logf(r) / THERM_B + 1.0f / 298.15f) - 273.15f;
  if (!(t > -20.0f && t < 80.0f)) return false;
  celsius = t;
  return true;
}

}  // namespace drv
