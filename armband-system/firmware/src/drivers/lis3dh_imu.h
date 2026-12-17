// lis3dh_imu.h - ST LIS3DH accelerometer (Seeed Grove 3-Axis Digital
// Accelerometer, LIS3DHTR), raw registers, no extra library.
//
// +-8 g, high-resolution 12-bit (4 mg/digit), block data update on, output data
// rate from LIS3DH_CTRL_REG1 (default 100 Hz; in high-resolution mode the
// bandwidth is ODR/9, about 11 Hz, so the 25 Hz app reads alias little). The
// part has no gyro: gx/gy/gz = 0 (lib/core does not use them).
// read() returns false when no new sample is ready (STATUS_REG ZYXDA clear).
// ~1 s of failed reads -> CTRL_REG1 check and re-init: a brownout resets the
// part to power-down (CTRL_REG1 0x07) and its outputs stop updating.
#pragma once
#include <Wire.h>

#include "hal.h"

namespace drv {

class Lis3dhImu : public hal::IImu {
 public:
  explicit Lis3dhImu(TwoWire& w, uint8_t addr) : w_(w), addr_(addr), ok_(false), fails_(0), reinits_(0) {}
  bool begin() override;  // tries addr, then the other SA0 address (0x19 <-> 0x18)
  bool read(hal::ImuSample& out) override;
  uint8_t address() const { return addr_; }
  uint32_t reinits() const { return reinits_; }

 private:
  bool init(uint8_t addr);
  void recover();
  TwoWire& w_;
  uint8_t addr_;
  bool ok_;
  int fails_;
  uint32_t reinits_;
};

}  // namespace drv
