// light_adc.h - Grove Light Sensor v1.2 (LS06-S + LM358 buffer) on an ADC1 pin.
//
// read() returns the mean of 4 analogReadMilliVolts() samples: a RELATIVE level
// (brighter = higher), not lux. On the 3V3 supply the LM358 output tops out near
// 2.2 V (bench, 16 Dec 2026: 550-2,180 mV), so direct sun saturates it. begin()
// cannot see whether a sensor is plugged in (an analog pin always reads something):
// it returns true for a configured pin (PIN_LIGHT_ADC >= 0).
#pragma once
#include <stdint.h>

#include "hal.h"

namespace drv {

class AdcLight : public hal::ILightSensor {
 public:
  explicit AdcLight(int pin) : pin_(pin) {}
  bool begin() override;
  bool read(float& mv) override;

 private:
  int pin_;
};

}  // namespace drv
