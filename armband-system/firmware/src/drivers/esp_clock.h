// esp_clock.h - hal::IClock on the ESP32: millis() + NTP wall time.
//
// NTP starts when Wi-Fi first connects (NetLink calls startNtp()). Until the
// first sync epochValid() is false and epochMs() returns millis(), so messages
// carry tsync:false and the hub stamps its own receive time.
#pragma once
#include "hal.h"

namespace drv {

class EspClock : public hal::IClock {
 public:
  EspClock() : ntpStarted_(false) {}
  uint32_t millis() override;
  bool epochValid() override;
  uint64_t epochMs() override;
  void startNtp();  // configTime(UTC); safe to call more than once
  bool ntpStarted() const { return ntpStarted_; }

 private:
  volatile bool ntpStarted_;
};

}  // namespace drv
