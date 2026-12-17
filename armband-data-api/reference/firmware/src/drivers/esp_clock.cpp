#include "esp_clock.h"

#include <Arduino.h>
#include <sys/time.h>
#include <time.h>

#include "config.h"

namespace drv {

uint32_t EspClock::millis() { return (uint32_t)::millis(); }

bool EspClock::epochValid() {
  struct timeval tv;
  if (gettimeofday(&tv, nullptr) != 0) return false;
  return (uint32_t)tv.tv_sec > (uint32_t)EPOCH_VALID_AFTER_S;
}

uint64_t EspClock::epochMs() {
  struct timeval tv;
  if (gettimeofday(&tv, nullptr) != 0 || (uint32_t)tv.tv_sec <= (uint32_t)EPOCH_VALID_AFTER_S)
    return (uint64_t)::millis();
  return (uint64_t)tv.tv_sec * 1000ull + (uint64_t)(tv.tv_usec / 1000);
}

void EspClock::startNtp() {
  if (ntpStarted_) return;
  configTime(0, 0, NTP_SERVER_1, NTP_SERVER_2);  // UTC; the hub shows local time
  ntpStarted_ = true;
}

}  // namespace drv
