// actuators.h - coin vibration motor (armband) and fan (robot).
//
// Both drive a transistor / MOSFET, never the load directly: a coin motor draws
// ~60-90 mA, far more than a GPIO can source. Circuit: docs/WIRING.md.
#pragma once
#include <stdint.h>

#include "hal.h"

namespace drv {

// Plain on/off GPIO into the base (1k resistor) / gate of the low-side switch.
class GpioVibrator : public hal::IVibrator {
 public:
  explicit GpioVibrator(uint8_t pin, bool activeHigh = true) : pin_(pin), activeHigh_(activeHigh), on_(false) {}
  void begin();  // pin to output, motor off
  void set(bool on) override;
  bool isOn() const { return on_; }

 private:
  uint8_t pin_;
  bool activeHigh_;
  bool on_;
};

// LEDC PWM into a logic-level N-MOSFET gate (low-side switch + flyback diode).
class LedcFan : public hal::IFan {
 public:
  LedcFan(uint8_t pin, uint32_t freqHz, uint8_t bits, uint8_t channel = 0)
      : pin_(pin), freq_(freqHz), bits_(bits), ch_(channel), pct_(0) {}
  void begin();  // attach PWM, fan off
  void end();    // fan off, detach PWM (pin becomes a plain GPIO again)
  void setPercent(uint8_t pct) override;
  uint8_t percent() const { return pct_; }

 private:
  uint8_t pin_;
  uint32_t freq_;
  uint8_t bits_;
  uint8_t ch_;
  uint8_t pct_;
};

}  // namespace drv
