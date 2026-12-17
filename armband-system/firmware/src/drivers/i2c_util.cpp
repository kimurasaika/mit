#include "i2c_util.h"

#include "config.h"

namespace drv {

bool i2cProbe(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}

bool i2cWriteReg8(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t val) {
  w.beginTransmission(addr);
  w.write(reg);
  w.write(val);
  return w.endTransmission() == 0;
}

bool i2cReadRegs(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  const size_t got = w.requestFrom(addr, (uint8_t)n);
  if (got != n) {
    while (w.available()) w.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) out[i] = (uint8_t)w.read();
  return true;
}

const char* i2cDeviceName(uint8_t addr) {
  switch (addr) {
    case 0x57:
      return "MAX30102 (PPG heart rate)";
    case 0x48:
      return "MAX30205 (skin temp)";
    case 0x49:
    case 0x4A:
    case 0x4B:
    case 0x4C:
    case 0x4D:
    case 0x4E:
    case 0x4F:
      return "MAX30205? (skin temp, A0-A2 strapped; set I2C_ADDR_MAX30205)";
    case 0x68:
      return "MPU6050 (IMU, AD0=GND)";
    case 0x69:
      return "MPU6050 (IMU, AD0=3V3)";
    case 0x44:
      return "SHT31 (air temp/RH, ADDR=GND)";
    case 0x45:
      return "SHT31 (air temp/RH, ADDR=3V3)";
    case 0x19:
      return "LIS3DH (accelerometer, Grove LIS3DHTR)";
    case 0x18:
      return "LIS3DH? (accelerometer with SDO=GND)";
    case 0x38:
      return "DHT20 (air temp/RH, Grove V2.0)";
    case 0x3C:
      return "SSD1306 OLED (XIAO expansion board, not used)";
    case 0x51:
      return "PCF8563 clock (XIAO expansion board, not used)";
    default:
      return nullptr;
  }
}

}  // namespace drv
