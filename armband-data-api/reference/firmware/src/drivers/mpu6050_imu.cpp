#include "mpu6050_imu.h"

#include <Arduino.h>

#include "config.h"
#include "i2c_util.h"

namespace drv {

namespace {
const uint8_t REG_SMPLRT_DIV = 0x19;
const uint8_t REG_CONFIG = 0x1A;
const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_CONFIG2 = 0x1D;  // MPU-6500 class only (absent on a genuine MPU6050)
const uint8_t REG_INT_ENABLE = 0x38;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_PWR_MGMT_2 = 0x6C;
const uint8_t REG_WHO_AM_I = 0x75;

const float ACCEL_LSB_PER_G = 4096.0f;  // +-8 g
const float GYRO_LSB_PER_DPS = 65.5f;   // +-500 deg/s
const uint8_t PWR1_SLEEP = 0x40;
const int FAIL_REINIT = 25;             // ~1 s of failed reads at 25 Hz -> check SLEEP / re-init
}  // namespace

bool Mpu6050Imu::init(uint8_t addr) {
  if (!i2cProbe(w_, addr)) return false;
  uint8_t who = 0;
  if (!i2cReadRegs(w_, addr, REG_WHO_AM_I, &who, 1)) return false;
  if (who == 0x00 || who == 0xFF) return false;  // nothing sensible answered
  whoAmI_ = who;
  if (!i2cWriteReg8(w_, addr, REG_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
#if IMU_GYRO_ENABLED
  // Wake with the X-gyro PLL as clock (more stable than the 8 MHz RC).
  bool ok = i2cWriteReg8(w_, addr, REG_PWR_MGMT_1, 0x01);
  ok = ok && i2cWriteReg8(w_, addr, REG_PWR_MGMT_2, 0x00);
#else
  // lib/core never uses the gyro: internal 8 MHz clock and the three gyro axes in
  // standby (STBY_XG/YG/ZG) save ~3.6 mA. gx/gy/gz then read 0.
  bool ok = i2cWriteReg8(w_, addr, REG_PWR_MGMT_1, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_PWR_MGMT_2, 0x07);
#endif
  ok = ok && i2cWriteReg8(w_, addr, REG_CONFIG, IMU_DLPF_CFG);  // 4: 21 Hz accel / 20 Hz gyro, 1 kHz internal
  ok = ok && i2cWriteReg8(w_, addr, REG_SMPLRT_DIV, 9);       // 1 kHz / (1 + 9) = 100 Hz output data rate
  ok = ok && i2cWriteReg8(w_, addr, REG_GYRO_CONFIG, 0x08);   // FS_SEL 1: +-500 deg/s
  ok = ok && i2cWriteReg8(w_, addr, REG_ACCEL_CONFIG, 0x10);  // AFS_SEL 2: +-8 g
  ok = ok && i2cWriteReg8(w_, addr, REG_INT_ENABLE, 0x00);
  if (!ok) return false;
  // MPU-6500-class clones (WHO_AM_I 0x70/0x71/0x73...) take the accelerometer
  // filter from ACCEL_CONFIG2, not from CONFIG: without this write the accel
  // runs at ~218-460 Hz bandwidth and aliases into the 25 Hz reads. A genuine
  // MPU6050 has no 0x1D, so it is written only for other WHO_AM_I values and a
  // failed write does not fail init.
  accelDlpf2_ = false;
  if (who != 0x68) {
    uint8_t c2 = 0;
    if (i2cWriteReg8(w_, addr, REG_ACCEL_CONFIG2, IMU_ACCEL_DLPF2) &&
        i2cReadRegs(w_, addr, REG_ACCEL_CONFIG2, &c2, 1) && (c2 & 0x0F) == (IMU_ACCEL_DLPF2 & 0x0F))
      accelDlpf2_ = true;
  }
  delay(20);
  uint8_t check = 0;
  if (!i2cReadRegs(w_, addr, REG_ACCEL_CONFIG, &check, 1) || (check & 0x18) != 0x10) return false;
  addr_ = addr;
  fails_ = 0;
  return true;
}

// ~1 s of failed reads: the part may have browned out (reset -> SLEEP bit set,
// all-zero data) or the bus glitched. Re-init if it is asleep or not answering.
void Mpu6050Imu::recover() {
  fails_ = 0;
  uint8_t p1 = 0;
  const bool answered = i2cReadRegs(w_, addr_, REG_PWR_MGMT_1, &p1, 1);
  if (!answered || (p1 & PWR1_SLEEP)) {
    ++reinits_;
    init(addr_);
  }
}

bool Mpu6050Imu::begin() {
  ok_ = false;
  const uint8_t other = (addr_ == 0x68) ? 0x69 : 0x68;
  ok_ = init(addr_) || init(other);
  return ok_;
}

bool Mpu6050Imu::read(hal::ImuSample& out) {
  if (!ok_) return false;
  if (!readRaw(out)) {
    if (++fails_ >= FAIL_REINIT) recover();
    return false;
  }
  fails_ = 0;
  return true;
}

bool Mpu6050Imu::readRaw(hal::ImuSample& out) {
  uint8_t b[14];
  if (!i2cReadRegs(w_, addr_, REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  const int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  const int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  const int16_t az = (int16_t)((b[4] << 8) | b[5]);
  // b[6..7] = die temperature (unused)
  const int16_t gx = (int16_t)((b[8] << 8) | b[9]);
  const int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  const int16_t gz = (int16_t)((b[12] << 8) | b[13]);
  // All bytes 0x00 (or all 0xFF) together = the part lost power / reset. Such a
  // sample would look like free fall, so drop it.
  // (With the gyro in standby gx/gy/gz are 0 anyway: test the accel axes.)
  if (ax == 0 && ay == 0 && az == 0) return false;
  if (ax == -1 && ay == -1 && az == -1 && gx == -1 && gy == -1 && gz == -1) return false;
  out.ax = ax / ACCEL_LSB_PER_G;
  out.ay = ay / ACCEL_LSB_PER_G;
  out.az = az / ACCEL_LSB_PER_G;
  out.gx = gx / GYRO_LSB_PER_DPS;
  out.gy = gy / GYRO_LSB_PER_DPS;
  out.gz = gz / GYRO_LSB_PER_DPS;
  return true;
}

}  // namespace drv
