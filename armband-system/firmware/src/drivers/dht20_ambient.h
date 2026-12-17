// dht20_ambient.h - Aosong DHT20 air temperature + humidity (Seeed Grove
// Temperature & Humidity Sensor V2.0, also AHT20-compatible), raw I2C, no
// extra library. Fixed address 0x38.
//
// Non-blocking: each read() collects the measurement that the previous call (or
// begin()) started, if DHT20_MEAS_MS (80 ms) has passed, then starts the next
// one. The app reads every AMB_PERIOD_MS (2 s), so the value is at most ~2 s old
// and the sensor measures once per 2 s, which keeps self-heating low. A read()
// less than 80 ms after the last one returns false (nothing new yet).
// begin() does one blocking measurement (~0.1 s) and only succeeds when the
// frame's CRC checks out, so another part at 0x38 is not taken for a DHT20.
#pragma once
#include <Wire.h>

#include "hal.h"

namespace drv {

class Dht20Ambient : public hal::IAmbientSensor {
 public:
  explicit Dht20Ambient(TwoWire& w, uint8_t addr)
      : w_(w),
        addr_(addr),
        ok_(false),
        pending_(false),
        needInit_(false),
        trigMs_(0),
        fails_(0),
        readsSinceInit_(0),
        lastStatus_(0),
        reinits_(0),
        lastErr_("not started") {}
  bool begin() override;
  bool read(float& celsius, float& rh) override;
  uint8_t address() const { return addr_; }
  uint32_t reinits() const { return reinits_; }
  const char* lastError() const { return lastErr_; }  // why the last read() returned false
  uint8_t lastStatus() const { return lastStatus_; }   // status byte of the last frame (0x18 bits = calibrated)

 private:
  bool init();
  bool readStatus(uint8_t& st);
  bool resetReg(uint8_t reg);
  bool trigger();
  bool fetch(float& celsius, float& rh);
  TwoWire& w_;
  uint8_t addr_;
  bool ok_;
  bool pending_;
  bool needInit_;  // a frame showed the calibration bits clear (sensor reset on its own)
  uint32_t trigMs_;
  int fails_;
  int readsSinceInit_;
  uint8_t lastStatus_;
  uint32_t reinits_;
  const char* lastErr_;
};

}  // namespace drv
