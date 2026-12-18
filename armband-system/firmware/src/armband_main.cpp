// armband_main.cpp - ESP32 armband entry (env:armband = XIAO ESP32-C3,
// env:armband_s3 = XIAO ESP32-S3).
//
// Wires the real drivers (src/drivers) into hal::ArmbandHal and runs the same
// core::ArmbandApp as the PC simulator. Messages: JSON lines on USB Serial and,
// with include/secrets.h or a saved network, MQTT safedor/v1/<dev>/<type>.
// Commands: JSON lines on Serial RX, MQTT safedor/v1/<dev>/cmd and the retained
// safedor/v1/site/env. Network config commands: Serial RX only (net_config.h).
#include <Arduino.h>
#include <Wire.h>

#include "armband_app.h"
#include "config.h"
#include "drivers/actuators.h"
#include "drivers/ble_beacon.h"
#include "drivers/board.h"
#include "drivers/button_gpio.h"
#include "drivers/buzzer_ledc.h"
#include "drivers/device_id.h"
#include "drivers/dht20_ambient.h"
#include "drivers/ds18b20_globe.h"
#include "drivers/esp_clock.h"
#include "drivers/esp_output.h"
#include "drivers/esp_power.h"
#include "drivers/light_adc.h"
#include "drivers/lis3dh_imu.h"
#include "drivers/max30102_ppg.h"
#include "drivers/max30205_temp.h"
#include "drivers/mpu6050_imu.h"
#include "drivers/net_config.h"
#include "drivers/net_link.h"
#include "drivers/nvs_store.h"
#include "drivers/therm_adc.h"
#include "drivers/oled_ssd1306.h"
#include "drivers/serial_lines.h"
#include "drivers/sht31_ambient.h"
#include "sensor_pick.h"

namespace {

const char kPing[] = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}";

char g_devId[DEV_ID_MAX];
drv::EspClock g_clock;
drv::NetLink g_net;
drv::EspOutput g_out(Serial, &g_net);
drv::Max30102Ppg g_ppg(Wire);
drv::Max30205Temp g_skin(Wire, I2C_ADDR_MAX30205);
#if PIN_THERM_ADC >= 0
drv::AdcThermistor g_therm(PIN_THERM_ADC);  // skin temp from an NTC on an ADC pin
#endif
// Motion: MPU6050 board, else the kit's Grove LIS3DHTR. Air: SHT31, else the
// kit's Grove DHT20 (optional on the band; the hub's site env otherwise).
drv::Mpu6050Imu g_mpu(Wire, I2C_ADDR_MPU6050);
drv::Lis3dhImu g_lis(Wire, I2C_ADDR_LIS3DH);
core::PickImu g_imu(g_mpu, "MPU6050", g_lis, "LIS3DH");
drv::Sht31Ambient g_sht(Wire, I2C_ADDR_SHT31);
drv::Dht20Ambient g_dht(Wire, I2C_ADDR_DHT20);
core::PickAmbient g_amb(g_sht, "SHT31", g_dht, "DHT20");
#if PIN_ONEWIRE >= 0
drv::Ds18b20Globe g_globe(PIN_ONEWIRE);          // optional on the band; -DPIN_ONEWIRE=-1 = none
#endif
drv::GpioVibrator g_vib(PIN_VIBRATOR, VIB_ACTIVE_HIGH);
drv::EspPower g_power(PIN_BAT_ADC, BAT_ADC_ENABLED, BAT_DIVIDER_RATIO, &g_net);
drv::SerialLines g_serialRx;
drv::NvsStore g_calStore("safeflow_cal");  // posture / rest_hr / light calibration (calib.h)
// XIAO expansion board UI (config.h): buzzer / button only with PIN_BUZZER /
// PIN_BUTTON >= 0, OLED when 0x3C answers. Started here, used by ArmbandApp.
#if PIN_BUZZER >= 0
drv::LedcBuzzer g_buzzer(PIN_BUZZER, BUZZER_LEDC_CHANNEL);
#endif
#if PIN_BUTTON >= 0
drv::GpioButton g_button(PIN_BUTTON, BUTTON_DEBOUNCE_MS);
#endif
drv::OledSsd1306 g_oled(I2C_ADDR_OLED);
core::ArmbandApp* g_app = nullptr;
// A light sensor flashed onto the motor pin (old bring-up flags left set) must never
// be driven: the band then runs without the motor. Light + motor together: light on
// A0/D0 (GPIO1), motor on the UART Grove port D7 (-DPIN_VIBRATOR=44), WIRING.md.
const bool kLightOnMotorPin = PIN_LIGHT_ADC >= 0 && PIN_LIGHT_ADC == PIN_VIBRATOR;
#if PIN_LIGHT_ADC >= 0
drv::AdcLight g_light(PIN_LIGHT_ADC);  // Grove Light Sensor v1.2: sun exposure (relative mV)
#endif

void onLine(const char* line) { g_app->onCommand(line); }
// USB Serial only: network config commands ("# netcfg ..." replies) are handled
// before the app and never accepted from MQTT (pollInbound -> onLine).
void onSerialLine(const char* line) {
  if (!drv::netConfigCommand(line, g_net, g_out)) g_app->onCommand(line);
}

}  // namespace

void setup() {
  if (!kLightOnMotorPin) g_vib.begin();  // motor off first: serialBegin() waits up to 1.5 s for USB
  drv::serialBegin(1500, 10);
  drv::makeDeviceId("arm", g_devId, sizeof(g_devId));
  drv::i2cBegin();
#if PIN_BUZZER >= 0
  g_buzzer.begin();  // silent
#endif
#if PIN_BUTTON >= 0
  g_button.begin();
#endif
  const bool oledOk = g_oled.begin();  // after i2cBegin(): shares the bus
  if (oledOk) {
    g_oled.print(0, "SafeFlow");
    g_oled.print(1, g_devId);
  }
  g_power.begin();
  g_net.begin(g_devId, true, &g_clock);
  drv::printBanner("armband", g_devId, g_net.enabled());
  drv::bleBeaconBegin(g_devId);  // BLE_BEACON=1 (kit band): RSSI distance to a laptop, ble_beacon.h

  hal::ArmbandHal hal;
  hal.clock = &g_clock;
  hal.ppg = &g_ppg;
#if PIN_THERM_ADC >= 0
  hal.skin = &g_therm;
#else
  hal.skin = &g_skin;
#endif
  hal.imu = &g_imu;
  hal.ambient = &g_amb;
#if PIN_ONEWIRE >= 0
  hal.globe = &g_globe;
#else
  hal.globe = nullptr;
#endif
  hal.vibrator = kLightOnMotorPin ? nullptr : &g_vib;
  hal.power = &g_power;
  hal.out = &g_out;
#if PIN_BUZZER >= 0
  hal.buzzer = &g_buzzer;
#endif
#if PIN_BUTTON >= 0
  hal.button = &g_button;
#endif
  hal.display = oledOk ? &g_oled : nullptr;
#if PIN_LIGHT_ADC >= 0
  hal.light = &g_light;  // begin() in app.begin()
#endif
  hal.store = &g_calStore;  // calibration survives a reboot (NVS "safeflow_cal")
  core::AppConfig cfg;
  cfg.devId = g_devId;
  cfg.isSim = false;
#ifdef LIVE_MOTION_MS
  cfg.motionPeriodMs = LIVE_MOTION_MS;
#endif
  static core::ArmbandApp app(hal, cfg);  // after the device id is known
  g_app = &app;
  app.begin();  // probes every sensor, sends boot event + status
  char line[64];
  snprintf(line, sizeof(line), "imu chip: %s, air chip: %s", g_imu.name(), g_amb.name());
  g_out.log(line);
  snprintf(line, sizeof(line), "ui: buzzer %s, button %s, oled %s", PIN_BUZZER >= 0 ? "on" : "off",
           PIN_BUTTON >= 0 ? "on" : "off", oledOk ? "found" : "none");
  g_out.log(line);
  snprintf(line, sizeof(line), "motor: %s, light sensor: %s", kLightOnMotorPin ? "off" : "on",
           PIN_LIGHT_ADC >= 0 ? "on (sun exposure)" : "none");
  g_out.log(line);
  if (kLightOnMotorPin) g_out.log("motor off: PIN_LIGHT_ADC is the motor pin (remove -DPIN_LIGHT_ADC to use the motor)");
}

void loop() {
  g_serialRx.poll(Serial, onSerialLine);
  g_net.pollInbound(onLine);
  if (g_net.takeConnected()) g_app->onCommand(kPing);  // fresh retained online status
  char logLine[drv::NetLink::kLogLine];
  for (int i = 0; i < 2 && g_net.takeLog(logLine, sizeof(logLine)); ++i) g_out.log(logLine);
  g_app->loop();
  delay(1);  // let the idle task and the network task run; loop still runs ~500-1000 Hz
}
