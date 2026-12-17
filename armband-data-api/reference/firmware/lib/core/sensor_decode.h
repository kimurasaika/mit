// sensor_decode.h - pure byte decoders for the raw-register I2C drivers in
// src/drivers (no Arduino headers, so the PC tests in test/test_core check them).
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace core {

// CRC-8 with polynomial 0x31 (x^8 + x^5 + x^4 + 1), init 0xFF, no reflection,
// no final XOR (CRC-8/NRSC-5). Used by the Aosong DHT20/AHT20 and Sensirion SHT3x.
// Check values: "123456789" -> 0xF7, {0xBE, 0xEF} -> 0x92.
uint8_t crc8Poly31(const uint8_t* d, size_t n);

// DHT20 measurement frame (7 bytes read after the 0xAC 0x33 0x00 trigger):
//   b[0] status (bit 7 = busy), b[1..2] + b[3] high nibble = 20-bit humidity,
//   b[3] low nibble + b[4..5] = 20-bit temperature, b[6] = CRC-8 of b[0..5].
//   RH % = raw / 2^20 * 100, T C = raw / 2^20 * 200 - 50  (Aosong DHT20 datasheet V1.0).
// celsius / rh are written only when the result is Ok.
enum class Dht20Result : uint8_t { Ok, Busy, BadCrc, OutOfRange };
Dht20Result dht20Decode(const uint8_t b[7], float& celsius, float& rh);
const char* dht20ResultName(Dht20Result r);

// LIS3DH output register pair (OUT_x_L, OUT_x_H) in high-resolution mode at
// +-8 g: 12-bit value left-justified in 16 bits, 4 mg/digit (ST LIS3DH datasheet,
// table 4). The low 4 bits are 0 in this mode, so raw16 * (0.004 / 16) is exact.
float lis3dhHr8gToG(uint8_t lo, uint8_t hi);

}  // namespace core
