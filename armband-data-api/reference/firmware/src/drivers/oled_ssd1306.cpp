#include "oled_ssd1306.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "i2c_util.h"

namespace drv {

bool OledSsd1306::begin() {
  ok_ = false;
  if (!i2cProbe(Wire, addr_)) return false;
  u8x8_.setI2CAddress((uint8_t)(addr_ << 1));  // U8g2 wants the 8-bit address
  u8x8_.setBusClock(I2C_CLOCK_HZ);             // same clock as the sensors (U8g2 sets it on every transfer)
  u8x8_.begin();                               // init, clear, display on
  u8x8_.setFont(u8x8_font_chroma48medium8_r);
  ok_ = true;
  return true;
}

void OledSsd1306::clear() {
  if (ok_) u8x8_.clearDisplay();
}

namespace {
// text cut / padded with spaces to exactly n chars (no stale characters left on
// the panel); non-printable chars become '?'. buf holds n + 1.
void fitText(char* buf, uint8_t n, const char* text) {
  uint8_t i = 0;
  for (; text && i < n && text[i]; ++i) {
    const char c = text[i];
    buf[i] = (c >= 32 && c < 127) ? c : '?';
  }
  for (; i < n; ++i) buf[i] = ' ';
  buf[n] = '\0';
}
}  // namespace

void OledSsd1306::print(uint8_t row, const char* text) {
  if (!ok_ || row >= kRows) return;
  char buf[kCols + 1];
  fitText(buf, kCols, text);
  u8x8_.drawString(0, row, buf);
}

void OledSsd1306::printBig(uint8_t row, const char* text) {
  if (!ok_ || row + 1 >= kRows) return;
  char buf[kCols / 2 + 1];
  fitText(buf, kCols / 2, text);
  u8x8_.draw2x2String(0, row, buf);
}

}  // namespace drv
