#include "max30205_temp.h"

#include <math.h>

#include "i2c_util.h"

namespace drv {

namespace {
const uint8_t REG_TEMP = 0x00;
const uint8_t REG_CONFIG = 0x01;
// CONFIG: bit7 one-shot, bit6 timeout disable, bit5 extended format,
// bit4..3 fault queue, bit2 OS polarity, bit1 comparator/interrupt, bit0 shutdown.
// 0x00 = continuous conversion, normal format, bus timeout enabled.
const uint8_t CONFIG_CONTINUOUS = 0x00;
}  // namespace

bool Max30205Temp::begin() {
  ok_ = false;
  if (!i2cProbe(w_, addr_)) return false;
  if (!i2cWriteReg8(w_, addr_, REG_CONFIG, CONFIG_CONTINUOUS)) return false;
  uint8_t cfg = 0xFF;
  if (!i2cReadRegs(w_, addr_, REG_CONFIG, &cfg, 1) || cfg != CONFIG_CONTINUOUS) return false;
  ok_ = true;
  return true;
}

bool Max30205Temp::read(float& celsius) {
  if (!ok_) return false;
  uint8_t b[2];
  if (!i2cReadRegs(w_, addr_, REG_TEMP, b, 2)) return false;
  const int16_t raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  const float c = raw * 0.00390625f;
  // A body-worn sensor outside this range is a bus error or a disconnected part.
  if (!(c > -20.0f && c < 60.0f)) return false;
  celsius = c;
  return true;
}

}  // namespace drv
