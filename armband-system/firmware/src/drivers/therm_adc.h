// therm_adc.h - NTC thermistor (Grove Temperature Sensor v1.2 style) on an ADC1 pin,
// used as the band's SKIN temperature when no MAX30205 is fitted (-DPIN_THERM_ADC=<gpio>).
//
// Grove v1.2: NTC (R0 = 100 kOhm at 25 C, B = 4275) on the high side of a divider with a
// 100 kOhm resistor to GND, supplied from 3V3, so V rises with temperature:
//   R/R0 = Vcc/V - 1 ;  T = 1 / (ln(R/R0)/B + 1/298.15) - 273.15
// Taped to the skin it reads skin temperature; in free air it reads air temperature.
#pragma once
#include <stdint.h>

#include "hal.h"

#ifndef THERM_B
#define THERM_B 4275.0f      // NTC B constant (Grove v1.2)
#endif
#ifndef THERM_VCC_MV
#define THERM_VCC_MV 3300.0f // divider supply
#endif

namespace drv {

class AdcThermistor : public hal::ITempSensor {
 public:
  explicit AdcThermistor(int pin) : pin_(pin) {}
  bool begin() override;
  bool read(float& celsius) override;  // false when the pin reads open / shorted

 private:
  int pin_;
};

}  // namespace drv
