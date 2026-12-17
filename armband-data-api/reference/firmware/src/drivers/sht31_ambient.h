// sht31_ambient.h - SHT31 air temperature + humidity (Adafruit SHT31 library).
// readBoth() runs one high-repeatability measurement (~20 ms, blocking); the
// app reads every AMB_PERIOD_MS (2 s), well inside the 1.28 s PPG FIFO margin.
#pragma once
#include <Adafruit_SHT31.h>
#include <Wire.h>

#include "hal.h"

namespace drv {

class Sht31Ambient : public hal::IAmbientSensor {
 public:
  explicit Sht31Ambient(TwoWire& w, uint8_t addr) : sht_(&w), addr_(addr), ok_(false) {}
  bool begin() override;  // tries addr, then the other ADDR-pin address
  bool read(float& celsius, float& rh) override;
  uint8_t address() const { return addr_; }

 private:
  Adafruit_SHT31 sht_;
  uint8_t addr_;
  bool ok_;
};

}  // namespace drv
