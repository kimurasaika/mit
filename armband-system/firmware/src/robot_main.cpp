// robot_main.cpp - ESP32 cooling robot entry (env:robot, XIAO ESP32-C3).
//
// SHT31 + black-globe DS18B20 + fan (LEDC PWM into a MOSFET). Runs the same
// core::RobotApp as the PC simulator: telemetry every 2 s (the hub turns it
// into the site env for armbands), mode machine idle/going/cooling/returning
// on the "cool" command. Navigation is a timer until a real drive exists
// (core::RobotApp::setNavHook).
#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "drivers/actuators.h"
#include "drivers/board.h"
#include "drivers/device_id.h"
#include "drivers/ds18b20_globe.h"
#include "drivers/esp_clock.h"
#include "drivers/esp_output.h"
#include "drivers/esp_power.h"
#include "drivers/net_config.h"
#include "drivers/net_link.h"
#include "drivers/serial_lines.h"
#include "drivers/dht20_ambient.h"
#include "drivers/sht31_ambient.h"
#include "sensor_pick.h"
#include "robot_app.h"

// The Grove light sensor output must never be driven by the fan PWM: this is a
// bring-up flag left set in the same PowerShell window.
#if PIN_LIGHT_ADC >= 0 && PIN_LIGHT_ADC == PIN_FAN_PWM
#error "PIN_LIGHT_ADC is the fan pin: remove -DPIN_LIGHT_ADC (Remove-Item Env:PLATFORMIO_BUILD_FLAGS) before building the robot"
#endif
#if PIN_ONEWIRE < 0
#error "The robot needs its DS18B20 globe: remove -DPIN_ONEWIRE=-1 (and -DPIN_BUZZER/-DPIN_BUTTON, armband-only) before building the robot"
#endif

namespace {

const char kPing[] = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}";

char g_devId[DEV_ID_MAX];
drv::EspClock g_clock;
drv::NetLink g_net;
drv::EspOutput g_out(Serial, &g_net);
drv::Sht31Ambient g_sht(Wire, I2C_ADDR_SHT31);
drv::Dht20Ambient g_dht(Wire, I2C_ADDR_DHT20);  // kit Grove DHT20 when no SHT31 answers
core::PickAmbient g_amb(g_sht, "SHT31", g_dht, "DHT20");
drv::Ds18b20Globe g_globe(PIN_ONEWIRE);
drv::LedcFan g_fan(PIN_FAN_PWM, FAN_PWM_FREQ_HZ, FAN_PWM_BITS);
drv::EspPower g_power(PIN_BAT_ADC, BAT_ADC_ENABLED, BAT_DIVIDER_RATIO, &g_net);
drv::SerialLines g_serialRx;
core::RobotApp* g_app = nullptr;

void onLine(const char* line) { g_app->onCommand(line); }
// USB Serial only: network config commands, never from MQTT (as on the armband).
void onSerialLine(const char* line) {
  if (!drv::netConfigCommand(line, g_net, g_out)) g_app->onCommand(line);
}

}  // namespace

void setup() {
  g_fan.begin();  // fan off first: serialBegin() waits up to 1.5 s for USB
  drv::serialBegin(1500, 10);
  drv::makeDeviceId("robot", g_devId, sizeof(g_devId));
  drv::i2cBegin();
  g_power.begin();
  g_net.begin(g_devId, false, &g_clock);  // the robot is the site env source: no site/env subscription
  drv::printBanner("robot", g_devId, g_net.enabled());

  hal::RobotHal hal;
  hal.clock = &g_clock;
  hal.ambient = &g_amb;
  hal.globe = &g_globe;
  hal.fan = &g_fan;
  hal.power = &g_power;
  hal.out = &g_out;
  core::AppConfig cfg;
  cfg.devId = g_devId;
  cfg.isSim = false;
  static core::RobotApp app(hal, cfg);
  g_app = &app;
  app.begin();
  char line[48];
  snprintf(line, sizeof(line), "air chip: %s", g_amb.name());
  g_out.log(line);
}

void loop() {
  g_serialRx.poll(Serial, onSerialLine);
  g_net.pollInbound(onLine);
  if (g_net.takeConnected()) g_app->onCommand(kPing);
  char logLine[drv::NetLink::kLogLine];
  for (int i = 0; i < 2 && g_net.takeLog(logLine, sizeof(logLine)); ++i) g_out.log(logLine);
  g_app->loop();
  delay(1);
}
