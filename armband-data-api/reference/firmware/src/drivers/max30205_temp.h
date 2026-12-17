// max30205_temp.h - MAX30205 clinical skin temperature sensor (raw registers).
//
// Continuous conversion, normal data format: 16-bit two's complement,
// LSB = 0.00390625 C, +-0.1 C from 37 to 39 C. Address 0x48..0x4F (A0-A2).
#pragma once
#include <Wire.h>

#include "hal.h"

namespace drv {

class Max30205Temp : public hal::ITempSensor {
 public:
  explicit Max30205Temp(TwoWire& w, uint8_t addr) : w_(w), addr_(addr), ok_(false) {}
  bool begin() override;
  bool read(float& celsius) override;
  uint8_t address() const { return addr_; }

 private:
  TwoWire& w_;
  uint8_t addr_;
  bool ok_;
};

}  // namespace drv
