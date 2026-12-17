// esp_power.h - hal::IPower: battery voltage (optional A0 divider) + Wi-Fi RSSI.
//
// Battery: 2x 200k divider from BAT+ to A0, BAT_ADC_ENABLED 1 in config.h.
// analogReadMilliVolts() uses the factory ADC calibration; 8 samples averaged,
// cached for BAT_PERIOD_MS. RSSI comes from NetLink's cache (no Wi-Fi calls
// from loop()).
#pragma once
#include "hal.h"

namespace drv {

class NetLink;

class EspPower : public hal::IPower {
 public:
  EspPower(int batPin, bool batEnabled, float ratio, NetLink* net)
      : pin_(batPin), enabled_(batEnabled), ratio_(ratio), net_(net), haveV_(false), v_(0), lastMs_(0), started_(false) {}
  void begin();
  bool batteryVolts(float& v) override;
  bool rssi(int& dbm) override;
  float readNow();  // raw divider reading in volts (bring-up), NAN if disabled

 private:
  int pin_;
  bool enabled_;
  float ratio_;
  NetLink* net_;
  bool haveV_;
  float v_;
  uint32_t lastMs_;
  bool started_;
};

}  // namespace drv
