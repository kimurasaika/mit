// button_gpio.h - push button to GND on a GPIO with the internal pull-up
// (XIAO expansion board user button: D1, active-low).
//
// pressed() returns the DEBOUNCED level (true while held): the raw level must
// stay the same for debounceMs before the result changes. It reads the pin on
// every call, so call it every loop (>= ~50 Hz) or short presses are missed.
#pragma once
#include <stdint.h>

#include "hal.h"

namespace drv {

class GpioButton : public hal::IButton {
 public:
  explicit GpioButton(uint8_t pin, uint16_t debounceMs = 30)
      : pin_(pin), debounceMs_(debounceMs), stable_(false), last_(false), changedAt_(0) {}
  void begin();             // INPUT_PULLUP; the level at begin() is the start state
  bool pressed() override;  // debounced, true = held down
  bool raw() const;         // undebounced level now, true = held down

 private:
  uint8_t pin_;
  uint16_t debounceMs_;
  bool stable_, last_;
  uint32_t changedAt_;
};

}  // namespace drv
