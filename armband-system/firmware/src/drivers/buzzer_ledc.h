// buzzer_ledc.h - passive buzzer driven by an LEDC square wave (XIAO expansion
// board: A3). A passive buzzer needs a tone; a steady level is silent.
//
// begin() drives the pin LOW and attaches LEDC with duty 0 (silent). setTone(hz)
// is non-blocking and skips the LEDC timer reconfig when hz did not change, so it
// may be called every loop. Arduino-ESP32 2.x uses LEDC channel `channel`
// (timer = channel / 2); 3.x picks a channel itself (`channel` unused).
#pragma once
#include <stdint.h>

#include "hal.h"

namespace drv {

class LedcBuzzer : public hal::IBuzzer {
 public:
  explicit LedcBuzzer(uint8_t pin, uint8_t channel = 2) : pin_(pin), ch_(channel), hz_(0), started_(false) {}
  void begin();
  void setTone(uint16_t hz) override;
  uint16_t toneHz() const { return hz_; }

 private:
  uint8_t pin_;
  uint8_t ch_;
  uint16_t hz_;
  bool started_;
};

}  // namespace drv
