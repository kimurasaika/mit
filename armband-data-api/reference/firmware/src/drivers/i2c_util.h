// i2c_util.h - small I2C helpers shared by the raw-register drivers and the
// bring-up scanner. All addresses are 7-bit.
#pragma once
#include <Arduino.h>
#include <Wire.h>

namespace drv {

// true if a device ACKs its address.
bool i2cProbe(TwoWire& w, uint8_t addr);
// Write one 8-bit register.
bool i2cWriteReg8(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t val);
// Read n bytes starting at reg (repeated start). false on NACK / short read.
bool i2cReadRegs(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* out, size_t n);
// Human name of the parts this project uses, else nullptr.
const char* i2cDeviceName(uint8_t addr);

}  // namespace drv
