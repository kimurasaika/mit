#include "device_id.h"

#include <Arduino.h>
#include <esp_system.h>
#include <stdio.h>
#include <string.h>
#if __has_include(<esp_mac.h>)
#include <esp_mac.h>
#endif

#include "secrets_cfg.h"

namespace drv {

void makeDeviceId(const char* prefix, char* out, size_t n) {
#ifdef DEVICE_ID
  // A fixed id is used only if it belongs to this role ("arm-02" on the armband,
  // "robot-01" on the robot): an id shared by every env would make two boards
  // publish under one name with different roles.
  const size_t pl = strlen(prefix);
  if (strncmp(DEVICE_ID, prefix, pl) == 0 && DEVICE_ID[pl] == '-') {
    snprintf(out, n, "%s", DEVICE_ID);
    return;
  }
  Serial.printf("# DEVICE_ID \"%s\" ignored: not a \"%s-\" id; using the MAC id\n", DEVICE_ID, prefix);
#endif
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);  // factory MAC, works without Wi-Fi started
  snprintf(out, n, "%s-%02x%02x", prefix, mac[4], mac[5]);
}

}  // namespace drv
