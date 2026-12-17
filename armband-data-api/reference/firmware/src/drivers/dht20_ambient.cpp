#include "dht20_ambient.h"

#include <Arduino.h>

#include "config.h"
#include "i2c_util.h"
#include "sensor_decode.h"

namespace drv {

namespace {
// Aosong DHT20 datasheet V1.0 (2021-05), section 7.4 "sensor reading process".
const uint8_t STATUS_CAL_MASK = 0x18;   // status & 0x18 != 0x18 -> re-init registers 0x1B/0x1C/0x1E
const uint8_t CMD_TRIGGER[3] = {0xAC, 0x33, 0x00};
const int FAIL_REINIT = 5;              // 5 failed reads in a row (~10 s) -> status check / register reset

void drain(TwoWire& w) {
  while (w.available()) w.read();
}
}  // namespace

// "Send 0x71 to get a byte of status word": 0x71 is the read address byte
// (0x38 << 1 | 1), i.e. a plain 1-byte read.
bool Dht20Ambient::readStatus(uint8_t& st) {
  if (w_.requestFrom(addr_, (uint8_t)1) != 1) {
    drain(w_);
    return false;
  }
  st = (uint8_t)w_.read();
  return true;
}

// Aosong's register re-init routine (same as their sample code and the
// RobTillaart DHT20 library): write {reg, 0, 0}, read 3 bytes back, write
// {0xB0 | reg, byte1, byte2}.
bool Dht20Ambient::resetReg(uint8_t reg) {
  w_.beginTransmission(addr_);
  w_.write(reg);
  w_.write((uint8_t)0x00);
  w_.write((uint8_t)0x00);
  if (w_.endTransmission() != 0) return false;
  delay(5);
  uint8_t v[3] = {0, 0, 0};
  if (w_.requestFrom(addr_, (uint8_t)3) != 3) {
    drain(w_);
    return false;
  }
  for (int i = 0; i < 3; ++i) v[i] = (uint8_t)w_.read();
  delay(10);
  w_.beginTransmission(addr_);
  w_.write((uint8_t)(0xB0 | reg));
  w_.write(v[1]);
  w_.write(v[2]);
  if (w_.endTransmission() != 0) return false;
  delay(5);
  return true;
}

bool Dht20Ambient::init() {
  const uint32_t up = millis();
  if (up < 100) delay(100 - up);  // datasheet: wait >= 100 ms after power-on
  uint8_t st = 0;
  if (!readStatus(st)) return false;
  if ((st & STATUS_CAL_MASK) != STATUS_CAL_MASK) {
    if (!resetReg(0x1B) || !resetReg(0x1C) || !resetReg(0x1E)) return false;
    delay(10);
    // Not re-checked here: the CRC of the first measurement decides whether the
    // part works.
  }
  return true;
}

bool Dht20Ambient::trigger() {
  w_.beginTransmission(addr_);
  w_.write(CMD_TRIGGER, sizeof(CMD_TRIGGER));
  if (w_.endTransmission() != 0) {
    pending_ = false;
    lastErr_ = "bus error (trigger NACK)";
    return false;
  }
  trigMs_ = millis();
  pending_ = true;
  return true;
}

bool Dht20Ambient::fetch(float& celsius, float& rh) {
  uint8_t b[7];
  if (w_.requestFrom(addr_, (uint8_t)sizeof(b)) != sizeof(b)) {
    drain(w_);
    lastErr_ = "bus error (short read)";
    return false;
  }
  for (size_t i = 0; i < sizeof(b); ++i) b[i] = (uint8_t)w_.read();
  lastStatus_ = b[0];
  const core::Dht20Result r = core::dht20Decode(b, celsius, rh);
  if (r != core::Dht20Result::Ok) {
    lastErr_ = core::dht20ResultName(r);
    return false;
  }
  // The datasheet checks the calibration bits only at power-on. If the sensor
  // power-cycled on its own (Grove cable reseated), they read clear here: run
  // the register init again before the next trigger. The value itself passed
  // the CRC and range checks, so it is kept.
  if ((b[0] & STATUS_CAL_MASK) != STATUS_CAL_MASK) needInit_ = true;
  lastErr_ = "ok";
  return true;
}

bool Dht20Ambient::begin() {
  ok_ = false;
  pending_ = false;
  fails_ = 0;
  if (!i2cProbe(w_, addr_)) {
    lastErr_ = "no ACK at 0x38";
    return false;
  }
  if (!init()) {
    lastErr_ = "status / register init failed";
    return false;
  }
  needInit_ = false;
  readsSinceInit_ = 0;
  float t, h;
  bool got = false;
  for (int attempt = 0; attempt < 2 && !got; ++attempt) {
    if (!trigger()) return false;
    delay(DHT20_MEAS_MS);
    got = fetch(t, h);
    if (!got) delay(20);  // busy: give it a little longer, then trigger again
  }
  pending_ = false;
  if (!got) return false;
  ok_ = true;
  trigger();  // the first read() collects this one
  return true;
}

bool Dht20Ambient::read(float& celsius, float& rh) {
  if (!ok_) return false;
  if (pending_ && millis() - trigMs_ < DHT20_MEAS_MS) {
    lastErr_ = "waiting for the measurement";
    return false;
  }
  float t = 0, h = 0;
  bool got = false;
  if (pending_) {
    pending_ = false;
    got = fetch(t, h);
  }
  ++readsSinceInit_;
  if (got) {
    fails_ = 0;
  } else if (++fails_ >= FAIL_REINIT) {
    fails_ = 0;
    needInit_ = true;
  }
  // Re-init (~70 ms blocking) at most once per FAIL_REINIT reads (~10 s).
  if (needInit_ && readsSinceInit_ >= FAIL_REINIT) {
    needInit_ = false;
    readsSinceInit_ = 0;
    ++reinits_;
    init();
  }
  trigger();  // start the next measurement
  if (!got) return false;
  celsius = t;
  rh = h;
  return true;
}

}  // namespace drv
