#include "button_gpio.h"

#include <Arduino.h>

namespace drv {

void GpioButton::begin() {
  pinMode(pin_, INPUT_PULLUP);
  delayMicroseconds(50);  // let the pull-up charge the line before the first read
  stable_ = last_ = raw();
  changedAt_ = millis();
}

bool GpioButton::raw() const { return digitalRead(pin_) == LOW; }

bool GpioButton::pressed() {
  const bool now = raw();
  const uint32_t t = millis();
  if (now != last_) {
    last_ = now;
    changedAt_ = t;
  } else if (now != stable_ && t - changedAt_ >= debounceMs_) {
    stable_ = now;
  }
  return stable_;
}

}  // namespace drv
