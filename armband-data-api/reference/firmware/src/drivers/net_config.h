// net_config.h - runtime network settings on the board (lib/netcfg): the NVS
// store (Preferences namespace "safeflow_net") and the USB Serial config
// commands, so a band can join a new venue's Wi-Fi without reflashing.
//
//   {"cmd":"net_show"}
//   {"cmd":"wifi_add","ssid":"<ssid>","pass":"<pass>"}   pass "" = open network
//   {"cmd":"wifi_del","ssid":"<ssid>"}
//   {"cmd":"wifi_clear"}
//   {"cmd":"mqtt_set","host":"auto"}  or  {"cmd":"mqtt_set","host":"172.20.10.11","port":1883}
//   {"cmd":"net_reset"}   reply, then restart
// Changes are saved at once and used after the next restart (net_reset).
// Replies: "# netcfg ok|err|show ..." (formats: lib/netcfg/netcfg.h). A Wi-Fi
// password is never printed.
//
// USB Serial ONLY: the mains call netConfigCommand() for Serial lines, never
// for MQTT payloads (a network peer must not redirect the band).
// NVS is written only here, on an operator's USB command (rare; loop() context).
#pragma once
#include "hal.h"
#include "netcfg.h"

namespace drv {

class NetLink;

// Saved settings, read from NVS once on first use (NetLink::begin() in setup()).
// Empty with -DSAFEDOR_NO_WIFI.
const netcfg::Config& savedNetConfig();

// A JSON line from USB Serial. true = it was a config command: handled here
// (reply via out.log), the app must not see it. false = give it to the app.
bool netConfigCommand(const char* line, NetLink& net, hal::IOutput& out);

}  // namespace drv
