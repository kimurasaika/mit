// secrets.example.h - template for include/secrets.h (Wi-Fi + MQTT settings).
//
//   copy include/secrets.example.h include/secrets.h     then edit secrets.h
//
// secrets.h is gitignored: never commit real passwords.
// Without secrets.h (or with WIFI_SSID "") and with no network saved at run
// time, the firmware runs in Serial-only mode: JSON lines on the USB port,
// read by `python hub.py --serial COMx`.
//
// Wi-Fi is 2.4 GHz only. Venue Wi-Fi often blocks device-to-device traffic
// (client isolation), so the PC running the broker + hub and the boards
// should join the same phone hotspot. MQTT_HOST = that PC's IP on the hotspot.
//
// New venue, no reflash (runtime config, stored in NVS on the board, kept
// across reflashes of the same partition layout): send JSON lines on the USB
// port, e.g. with hub/tools/band_netcfg.py. USB Serial only, never over MQTT.
//   {"cmd":"wifi_add","ssid":"Venue","pass":"..."}   up to 3 networks, newest tried first
//   {"cmd":"mqtt_set","host":"auto"}                  or "host":"<PC IP>","port":1883
//   {"cmd":"net_show"}   {"cmd":"wifi_del","ssid":"Venue"}   {"cmd":"wifi_clear"}
//   {"cmd":"net_reset"}                               restart: saved changes apply now
// Wi-Fi order: saved networks (newest first), then WIFI_SSID below as the last
// fallback. MQTT host order: a host set with mqtt_set > MQTT_HOST below > the
// hub's UDP beacon (port 47883, hub/tools/hub_beacon.py on the PC). With host
// "auto" (default) the beacon replaces MQTT_HOST once it failed 2 connects in a
// row, so MQTT_HOST may stay "" and the band finds the PC by itself.
#pragma once

#define WIFI_SSID "my-phone-hotspot"
#define WIFI_PASS "change-me"

#define MQTT_HOST "192.168.43.10"  // PC running the broker (amqtt / Mosquitto)
#define MQTT_PORT 1883
#define MQTT_USER ""                // "" = no login
#define MQTT_PASS ""

// No DEVICE_ID here: this file is shared by every env (armband, robot, bringup),
// so one id would be flashed into both boards. Set a fixed id per env as a build
// flag instead (platformio.ini, e.g. -DDEVICE_ID=\"arm-02\"); else the id is
// "arm-" / "robot-" + the last 2 MAC bytes.
