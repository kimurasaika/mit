// esp_output.h - hal::IOutput on the ESP32: every message goes to USB Serial
// as one JSON line, and to MQTT <root>/<dev>/<type> when the link is up
// (status retained). Logs go to Serial only, as "# text".
//
// status "ip": hal.h has no IP getter, so lib/core always builds "ip":null.
// This output fills in the Wi-Fi IP (from NetLink) when it has one.
#pragma once
#include <Arduino.h>

#include "config.h"
#include "hal.h"

namespace drv {

class NetLink;

class EspOutput : public hal::IOutput {
 public:
  EspOutput(Stream& serial, NetLink* net) : s_(serial), net_(net) {}
  void publish(const char* type, const char* json) override;
  void log(const char* text) override;

 private:
  size_t patchIp(const char* json, size_t len);  // -> buf_, 0 if not patched
  void serialLine(const char* json, size_t len);  // one write: json + '\n'
  Stream& s_;
  NetLink* net_;
  char buf_[JSON_OUT_BUF + 24];   // status with the ip filled in
  char line_[JSON_OUT_BUF + 24];  // json + '\n' for Serial
};

}  // namespace drv
