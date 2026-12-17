// ble_beacon.cpp - see ble_beacon.h.
#include "ble_beacon.h"

#if BLE_BEACON
#include <Arduino.h>
#include <NimBLEDevice.h>

#include <string>
#endif

namespace drv {

#if BLE_BEACON
static bool g_on = false;

bool bleBeaconBegin(const char* devId) {
  std::string name = std::string("SF-") + (devId ? devId : "band");
  NimBLEDevice::init(name);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);  // strongest fixed level: steadier RSSI far away
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv) return false;
  NimBLEAdvertisementData ad;
  ad.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  ad.setName(name);
  const int8_t tx = (int8_t)NimBLEDevice::getPower();
  std::string md;
  md += (char)0xFF;  // company 0xFFFF (little endian): none, for tests
  md += (char)0xFF;
  md += 'S';
  md += 'F';
  md += (char)1;  // payload version
  md += (char)tx;
  ad.setManufacturerData(md);
  adv->setAdvertisementData(ad);
  adv->setScanResponse(false);
  adv->setAdvertisementType(BLE_GAP_CONN_MODE_NON);
  const uint16_t units = (uint16_t)(BLE_BEACON_INTERVAL_MS * 1000UL / 625UL);  // 0.625 ms steps
  adv->setMinInterval(units);
  adv->setMaxInterval(units);
  g_on = adv->start();
  Serial.printf("# ble: %s as %s every %d ms, tx %d dBm (distance: hub/tools/ble_range.py)\n",
                g_on ? "advertising" : "FAILED to advertise", name.c_str(), (int)BLE_BEACON_INTERVAL_MS, (int)tx);
  return g_on;
}

bool bleBeaconOn() { return g_on; }
#else
bool bleBeaconBegin(const char*) { return false; }
bool bleBeaconOn() { return false; }
#endif

}  // namespace drv
