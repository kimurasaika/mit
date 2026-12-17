#include "lis3dh_imu.h"

#include <Arduino.h>

#include "config.h"
#include "i2c_util.h"
#include "sensor_decode.h"

namespace drv {

namespace {
// Register map: ST LIS3DH datasheet (DocID17530), section 7.
const uint8_t REG_WHO_AM_I = 0x0F;      // reads 0x33
const uint8_t REG_TEMP_CFG = 0x1F;      // ADC_EN | TEMP_EN: 0 = off
const uint8_t REG_CTRL1 = 0x20;         // ODR[7:4] LPen[3] Zen Yen Xen
const uint8_t REG_CTRL2 = 0x21;         // high-pass filter: 0 = bypassed
const uint8_t REG_CTRL3 = 0x22;         // INT1 routing: 0 = none
const uint8_t REG_CTRL4 = 0x23;         // BDU[7] BLE[6] FS[5:4] HR[3] ST[2:1] SIM[0]
const uint8_t REG_CTRL5 = 0x24;         // BOOT[7] FIFO_EN[6] ...
const uint8_t REG_CTRL6 = 0x25;         // INT2 routing: 0 = none
const uint8_t REG_STATUS = 0x27;        // ZYXDA = bit 3 (new X, Y and Z data)
const uint8_t REG_FIFO_CTRL = 0x2E;     // 0 = bypass mode
const uint8_t AUTO_INC = 0x80;          // I2C sub-address MSB: auto-increment

const uint8_t WHO_AM_I_VALUE = 0x33;
// CTRL_REG4: BDU = 1 (high and low byte from the same sample), little endian,
// FS = 10 (+-8 g), HR = 1 (12-bit high-resolution), self-test off.
const uint8_t CTRL4_VALUE = 0xA8;
const uint8_t CTRL5_BOOT = 0x80;        // reload the factory trim from flash
const uint8_t STATUS_ZYXDA = 0x08;
const int FAIL_REINIT = 25;             // ~1 s of failed reads at 25 Hz -> check CTRL_REG1 / re-init

uint8_t ctrl1Value() { return (uint8_t)(LIS3DH_CTRL_REG1); }
}  // namespace

bool Lis3dhImu::init(uint8_t addr) {
  if (!i2cProbe(w_, addr)) return false;
  uint8_t who = 0;
  if (!i2cReadRegs(w_, addr, REG_WHO_AM_I, &who, 1) || who != WHO_AM_I_VALUE) return false;
  // Reboot the trim memory (also clears a half-done config after a glitch); the
  // boot sequence takes ~5 ms and BOOT clears itself.
  if (!i2cWriteReg8(w_, addr, REG_CTRL5, CTRL5_BOOT)) return false;
  delay(10);
  bool ok = i2cWriteReg8(w_, addr, REG_CTRL1, ctrl1Value());
  ok = ok && i2cWriteReg8(w_, addr, REG_CTRL2, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_CTRL3, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_CTRL4, CTRL4_VALUE);
  ok = ok && i2cWriteReg8(w_, addr, REG_CTRL5, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_CTRL6, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_TEMP_CFG, 0x00);
  ok = ok && i2cWriteReg8(w_, addr, REG_FIFO_CTRL, 0x00);
  if (!ok) return false;
  uint8_t c1 = 0, c4 = 0;
  if (!i2cReadRegs(w_, addr, REG_CTRL1, &c1, 1) || c1 != ctrl1Value()) return false;
  if (!i2cReadRegs(w_, addr, REG_CTRL4, &c4, 1) || c4 != CTRL4_VALUE) return false;
  // High-resolution turn-on time is 7/ODR (70 ms at 100 Hz): skip the first
  // samples, then drain the output registers once so read() starts fresh.
  delay(80);
  uint8_t b[7];
  i2cReadRegs(w_, addr, REG_STATUS | AUTO_INC, b, sizeof(b));
  addr_ = addr;
  fails_ = 0;
  return true;
}

bool Lis3dhImu::begin() {
  ok_ = false;
  const uint8_t other = (addr_ == 0x19) ? 0x18 : 0x19;
  ok_ = init(addr_) || init(other);
  return ok_;
}

// ~1 s without a good sample: re-init if the part stopped answering or lost its
// configuration (power-down after a brownout).
void Lis3dhImu::recover() {
  fails_ = 0;
  uint8_t c1 = 0;
  const bool answered = i2cReadRegs(w_, addr_, REG_CTRL1, &c1, 1);
  if (!answered || c1 != ctrl1Value()) {
    ++reinits_;
    init(addr_);
  }
}

bool Lis3dhImu::read(hal::ImuSample& out) {
  if (!ok_) return false;
  // One burst: STATUS_REG then OUT_X_L .. OUT_Z_H (0x27..0x2D).
  uint8_t b[7];
  const bool got = i2cReadRegs(w_, addr_, REG_STATUS | AUTO_INC, b, sizeof(b)) && (b[0] & STATUS_ZYXDA);
  if (!got || (b[1] == 0 && b[2] == 0 && b[3] == 0 && b[4] == 0 && b[5] == 0 && b[6] == 0)) {
    // No new sample, a bus error, or all-zero data (a part that just reset).
    if (++fails_ >= FAIL_REINIT) recover();
    return false;
  }
  fails_ = 0;
  out.ax = core::lis3dhHr8gToG(b[1], b[2]);
  out.ay = core::lis3dhHr8gToG(b[3], b[4]);
  out.az = core::lis3dhHr8gToG(b[5], b[6]);
  out.gx = out.gy = out.gz = 0.0f;
  return true;
}

}  // namespace drv
