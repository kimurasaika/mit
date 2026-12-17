// mpu6050_imu.h - MPU6050 accelerometer + gyro (raw registers, no extra lib).
//
// +-8 g (4096 LSB/g), +-500 deg/s (65.5 LSB/(deg/s)), DLPF_CFG IMU_DLPF_CFG
// (default 4: accel 21 Hz, gyro 20 Hz), output data rate 100 Hz; the app reads
// the latest sample at 25 Hz. Clones that are not WHO_AM_I 0x68 (MPU-6500 class)
// also get ACCEL_CONFIG2 0x1D = IMU_ACCEL_DLPF2, else their accel is unfiltered.
// IMU_GYRO_ENABLED 0 (default): gyro in standby, gx/gy/gz = 0 (lib/core does not
// use them). ~1 s of failed reads -> SLEEP bit check and re-init (brownout).
#pragma once
#include <Wire.h>

#include "hal.h"

namespace drv {

class Mpu6050Imu : public hal::IImu {
 public:
  explicit Mpu6050Imu(TwoWire& w, uint8_t addr)
      : w_(w), addr_(addr), ok_(false), whoAmI_(0), accelDlpf2_(false), fails_(0), reinits_(0) {}
  bool begin() override;  // tries addr, then the other AD0 address
  bool read(hal::ImuSample& out) override;
  uint8_t address() const { return addr_; }
  uint8_t whoAmI() const { return whoAmI_; }  // 0x68 genuine; clones report 0x70/0x72/0x98...
  bool accelDlpf2Set() const { return accelDlpf2_; }  // clone: ACCEL_CONFIG2 written and read back
  uint32_t reinits() const { return reinits_; }

 private:
  bool init(uint8_t addr);
  bool readRaw(hal::ImuSample& out);
  void recover();
  TwoWire& w_;
  uint8_t addr_;
  bool ok_;
  uint8_t whoAmI_;
  bool accelDlpf2_;
  int fails_;
  uint32_t reinits_;
};

}  // namespace drv
