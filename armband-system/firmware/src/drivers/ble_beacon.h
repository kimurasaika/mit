// ble_beacon.h - BLE advertising beacon, so a laptop (or any BLE scanner) can estimate
// its distance to the band from the received signal strength [experiment, 2026-12-17].
//
// Not UWB: the ESP32-S3 has no UWB radio and no BLE Channel Sounding, so this is RSSI
// ranging (log-distance path loss, hub/tools/ble_range.py). Expect metres, not cm:
// the body, the band's side and walls move RSSI by 5-10 dB (a factor 2-3 in distance).
// Good for near / mid / far zones, not for positions.
//
// Build flag BLE_BEACON=1 (env armband_kit): non-connectable advertising every
// BLE_BEACON_INTERVAL_MS at BLE TX power +9 dBm, next to Wi-Fi (software coexistence).
//   name               "SF-<devId>", e.g. SF-arm-fab0
//   manufacturer data  FF FF 'S' 'F' 01 <tx dBm, int8>   (0xFFFF = no company, tests)
// Advertising only: no connection, no data from the band, no pairing.
#pragma once
#include <stdint.h>

#ifndef BLE_BEACON
#define BLE_BEACON 0
#endif
#ifndef BLE_BEACON_INTERVAL_MS
#define BLE_BEACON_INTERVAL_MS 100
#endif

namespace drv {

// Starts advertising. false when built without BLE_BEACON or the BLE stack failed.
bool bleBeaconBegin(const char* devId);
bool bleBeaconOn();

}  // namespace drv
