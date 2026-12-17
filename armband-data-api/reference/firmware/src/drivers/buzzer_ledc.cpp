#include "buzzer_ledc.h"

#include <Arduino.h>

#include "config.h"

namespace drv {

void LedcBuzzer::begin() {
  digitalWrite(pin_, LOW);
  pinMode(pin_, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin_, BUZZER_FREQ_HZ, 10);
  ledcWrite(pin_, 0);
#else
  ledcSetup(ch_, BUZZER_FREQ_HZ, 10);
  ledcAttachPin(pin_, ch_);
  ledcWrite(ch_, 0);
#endif
  hz_ = 0;
  started_ = true;
}

void LedcBuzzer::setTone(uint16_t hz) {
  if (!started_ || hz == hz_) return;
  hz_ = hz;
  // hz 0: duty 0 (silent). Else: timer set to hz, 10-bit, 50 % duty.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(pin_, hz);
#else
  ledcWriteTone(ch_, hz);
#endif
}

}  // namespace drv
