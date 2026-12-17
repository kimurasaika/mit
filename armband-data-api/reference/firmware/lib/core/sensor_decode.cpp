#include "sensor_decode.h"

namespace core {

uint8_t crc8Poly31(const uint8_t* d, size_t n) {
  uint8_t crc = 0xFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= d[i];
    for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}

Dht20Result dht20Decode(const uint8_t b[7], float& celsius, float& rh) {
  if (b[0] & 0x80) return Dht20Result::Busy;
  if (crc8Poly31(b, 6) != b[6]) return Dht20Result::BadCrc;
  const uint32_t rawH = ((uint32_t)b[1] << 12) | ((uint32_t)b[2] << 4) | ((uint32_t)b[3] >> 4);
  const uint32_t rawT = (((uint32_t)b[3] & 0x0F) << 16) | ((uint32_t)b[4] << 8) | (uint32_t)b[5];
  const float h = (float)rawH * (100.0f / 1048576.0f);
  const float t = (float)rawT * (200.0f / 1048576.0f) - 50.0f;
  // Sensor range -40..80 C (datasheet); a powered-down or reset part reads
  // all-zero data (T = -50 C), so the lower bound also catches that.
  if (!(t >= -40.0f && t <= 85.0f) || !(h >= 0.0f && h <= 100.0f)) return Dht20Result::OutOfRange;
  celsius = t;
  rh = h;
  return Dht20Result::Ok;
}

const char* dht20ResultName(Dht20Result r) {
  switch (r) {
    case Dht20Result::Ok:
      return "ok";
    case Dht20Result::Busy:
      return "busy";
    case Dht20Result::BadCrc:
      return "CRC mismatch";
    case Dht20Result::OutOfRange:
      return "out of range";
  }
  return "?";
}

float lis3dhHr8gToG(uint8_t lo, uint8_t hi) {
  const int16_t raw = (int16_t)(((uint16_t)hi << 8) | lo);
  return (float)raw * (0.004f / 16.0f);
}

}  // namespace core
