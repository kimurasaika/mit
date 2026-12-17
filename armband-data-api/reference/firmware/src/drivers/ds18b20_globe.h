// ds18b20_globe.h - DS18B20 inside the black globe (OneWire + DallasTemperature).
//
// Non-blocking: request() starts a conversion (12-bit = 750 ms) and returns at
// once (setWaitForConversion(false)); poll() returns true once, when the
// conversion is done, with the value (NAN if the read failed). Needs a 4.7k
// pull-up from the data line to 3V3 and VDD wired to 3V3 (not parasite power).
#pragma once
#include <DallasTemperature.h>
#include <OneWire.h>

#include "hal.h"

namespace drv {

class Ds18b20Globe : public hal::IGlobeSensor {
 public:
  explicit Ds18b20Globe(uint8_t pin) : ow_(pin), dt_(&ow_), ok_(false), pending_(false), reqAt_(0), waitMs_(750) {}
  bool begin() override;
  void request() override;
  bool poll(float& celsius) override;
  bool parasite() { return dt_.isParasitePowerMode(); }
  const uint8_t* address() const { return addr_; }

 private:
  OneWire ow_;
  DallasTemperature dt_;
  DeviceAddress addr_;
  bool ok_, pending_;
  uint32_t reqAt_, waitMs_;
};

}  // namespace drv
