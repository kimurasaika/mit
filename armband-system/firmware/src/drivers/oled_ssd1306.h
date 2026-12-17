// oled_ssd1306.h - SSD1306 128x64 I2C OLED (XIAO expansion board, 0x3C) as a
// 16x8 text grid, through U8g2's U8x8 API (no frame buffer, ~0 RAM).
//
// Shares the global Wire bus with the sensors: call drv::i2cBegin() first.
// begin() probes the address with Wire and returns false (nothing else touched)
// when no panel answers. U8g2's own Wire.begin() is then a no-op (bus already
// started on PIN_I2C_SDA/SCL), and its per-transfer Wire.setClock() gets
// I2C_CLOCK_HZ, the clock the bus already runs at, so the LIS3DH / DHT20 /
// other sensors see no change.
#pragma once
#include <U8x8lib.h>
#include <stdint.h>

#include "hal.h"

namespace drv {

class OledSsd1306 : public hal::IDisplay {
 public:
  explicit OledSsd1306(uint8_t addr7 = 0x3C) : u8x8_(), addr_(addr7), ok_(false) {}
  bool begin() override;
  void clear() override;
  void print(uint8_t row, const char* text) override;
  void printBig(uint8_t row, const char* text) override;  // 2x2 font, rows row/row+1, 8 chars
  bool ok() const { return ok_; }
  uint8_t address() const { return addr_; }

 private:
  U8X8_SSD1306_128X64_NONAME_HW_I2C u8x8_;
  uint8_t addr_;
  bool ok_;
};

}  // namespace drv
