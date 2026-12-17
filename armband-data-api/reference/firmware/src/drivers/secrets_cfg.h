// secrets_cfg.h - pulls in include/secrets.h if it exists, else Serial-only.
//
// NET_ENABLED = 1 when secrets.h defines WIFI_SSID (a compiled network). Wi-Fi
// also starts without one when a network was saved at run time (NVS, see
// net_config.h): NetLink decides at run time. Build flag -DSAFEDOR_NO_WIFI=1
// forces Serial-only even with secrets.h present or networks saved.
#pragma once

#if !defined(SAFEDOR_NO_WIFI) && __has_include("secrets.h")
#include "secrets.h"
#endif

#if defined(WIFI_SSID) && !defined(SAFEDOR_NO_WIFI)
#define NET_ENABLED 1
#else
#define NET_ENABLED 0
#endif

#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASS
#define WIFI_PASS ""
#endif
#ifndef MQTT_HOST
#define MQTT_HOST ""
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif
#ifndef MQTT_USER
#define MQTT_USER ""
#endif
#ifndef MQTT_PASS
#define MQTT_PASS ""
#endif
