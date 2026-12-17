// bringup_main.cpp - hardware bring-up for the day the parts arrive
// (env:bringup = XIAO ESP32-C3, env:bringup_s3 = XIAO ESP32-S3).
//
//   pio run -e bringup -t upload && pio device monitor
//
// 1. I2C scan with names (0x57 MAX30102, 0x48 MAX30205, 0x68/0x69 MPU6050 or
//    0x19/0x18 LIS3DH, 0x44/0x45 SHT31 or 0x38 DHT20, plus the expansion
//    board's 0x3C OLED and 0x51 clock) and a OneWire search (DS18B20 family 0x28).
// 2. Starts every driver (the same classes the armband uses) and says which
//    ones answered, with a hint when one did not.
// 3. Vibration test: 3 short pulses. Expansion board (config.h, PIN_BUZZER /
//    PIN_BUTTON / OLED 0x3C): OLED found yes/no + a test line, buzzer 2 beeps.
// 4. Once per second: raw readings of every sensor, plus a live heart rate from
//    lib/core PpgHr so the MAX30102 LED current can be tuned on the upper arm.
//    With -DPIN_LIGHT_ADC=<gpio> also the Grove light sensor (relative mV). When
//    that pin is the motor/fan pin, the motor and fan tests are switched off.
//    With -DPIN_THERM_ADC=<gpio> also the NTC skin thermistor (env bringup_kit: D8).
//    With -DPIN_BUTTON=<gpio> also "BTN pressed/released".
// Keys (type in the monitor, then Enter): v vibrate, b beep, f fan ramp, s rescan,
// w Wi-Fi/MQTT test, p pause/resume printing, h help.
// Output is plain text for people, not the JSON contract.
#include <Arduino.h>
#include <OneWire.h>
#include <Wire.h>
#include <math.h>

#include "config.h"
#include "drivers/actuators.h"
#include "drivers/board.h"
#include "drivers/button_gpio.h"
#include "drivers/buzzer_ledc.h"
#include "drivers/device_id.h"
#include "drivers/dht20_ambient.h"
#include "drivers/ds18b20_globe.h"
#include "drivers/esp_clock.h"
#include "drivers/esp_power.h"
#include "drivers/i2c_util.h"
#include "drivers/lis3dh_imu.h"
#include "drivers/max30102_ppg.h"
#include "drivers/max30205_temp.h"
#include "drivers/mpu6050_imu.h"
#include "drivers/net_link.h"
#include "drivers/oled_ssd1306.h"
#include "drivers/sht31_ambient.h"
#include "drivers/therm_adc.h"
#include "motion.h"
#include "ppg_hr.h"
#include "sensor_pick.h"

namespace {

inline bool isNan(float x) { return x != x; }

char g_devId[DEV_ID_MAX];
drv::EspClock g_clock;
drv::NetLink g_net;
drv::Max30102Ppg g_ppg(Wire);
drv::Max30205Temp g_skin(Wire, I2C_ADDR_MAX30205);
#if PIN_THERM_ADC >= 0
drv::AdcThermistor g_therm(PIN_THERM_ADC);  // NTC skin temp (the armband uses it instead of the MAX30205)
#endif
drv::Mpu6050Imu g_mpu(Wire, I2C_ADDR_MPU6050);
drv::Lis3dhImu g_lis(Wire, I2C_ADDR_LIS3DH);
core::PickImu g_imu(g_mpu, "MPU6050", g_lis, "LIS3DH");  // same choice as the armband
drv::Sht31Ambient g_sht(Wire, I2C_ADDR_SHT31);
drv::Dht20Ambient g_dht(Wire, I2C_ADDR_DHT20);
core::PickAmbient g_amb(g_sht, "SHT31", g_dht, "DHT20");
#if PIN_ONEWIRE >= 0
drv::Ds18b20Globe g_globe(PIN_ONEWIRE);  // -DPIN_ONEWIRE=-1 (buzzer on GPIO4): no DS18B20 checks
#endif
#if PIN_BUZZER >= 0
drv::LedcBuzzer g_buzzer(PIN_BUZZER, BUZZER_LEDC_CHANNEL);
#endif
#if PIN_BUTTON >= 0
drv::GpioButton g_button(PIN_BUTTON, BUTTON_DEBOUNCE_MS);
#endif
drv::OledSsd1306 g_oled(I2C_ADDR_OLED);
drv::GpioVibrator g_vib(PIN_VIBRATOR, VIB_ACTIVE_HIGH);
drv::EspPower g_power(PIN_BAT_ADC, true, BAT_DIVIDER_RATIO, &g_net);  // always read the battery pin here
core::PpgHr g_hr;
core::Motion g_motion;

#if defined(SAFEDOR_BOARD_XIAO_S3)
struct PinFindCand {
  int gpio;
  const char* label;
};
static const PinFindCand kPinFindCands[] = {{2, "D1"}, {3, "D2"}, {8, "D9"}, {9, "D10"}, {43, "D6"}};
static bool pinFindSkip(int g) {
  return g == PIN_VIBRATOR || g == PIN_FAN_PWM || g == PIN_LIGHT_ADC || g == PIN_THERM_ADC ||
         g == PIN_BUZZER || g == PIN_I2C_SDA || g == PIN_I2C_SCL || g == PIN_BAT_ADC ||
         g == PIN_ONEWIRE;
}
static int8_t pinFindLast[5] = {-1, -1, -1, -1, -1};
static uint32_t pinFindAt = 0;
#endif

// The light sensor output must never be driven: no motor / fan test on its pin.
const bool kLightOnMotorPin = PIN_LIGHT_ADC >= 0 && PIN_LIGHT_ADC == PIN_VIBRATOR;
const bool kLightOnFanPin = PIN_LIGHT_ADC >= 0 && PIN_LIGHT_ADC == PIN_FAN_PWM;

bool okPpg = false, okSkin = false, okImu = false, okAmb = false, okGlobe = false, okOled = false;
bool g_paused = false, g_netStarted = false;
uint32_t g_lastPrint = 0, g_lastImu = 0, g_ppgCount = 0;
uint32_t g_irMin = 0xFFFFFFFF, g_irMax = 0;
hal::ImuSample g_imuSample = {0, 0, 0, 0, 0, 0};  // last good sample from loop() (printed once a second)
uint32_t g_imuOkMs = 0;
bool g_imuSeen = false;
float g_dyn = 0;

void scanI2c() {
  Serial.printf("\n== I2C scan (SDA GPIO%d, SCL GPIO%d) ==\n", PIN_I2C_SDA, PIN_I2C_SCL);
  int found = 0;
  bool seen[128] = {false};
  for (uint8_t a = 0x08; a < 0x78; ++a) {
    if (!drv::i2cProbe(Wire, a)) continue;
    seen[a] = true;
    ++found;
    const char* name = drv::i2cDeviceName(a);
    Serial.printf("  0x%02X  %s\n", a, name ? name : "(unknown device)");
  }
  if (found == 0) {
    Serial.println("  nothing found: check 3V3/GND, SDA<->D4, SCL<->D5, and that the modules have pull-ups");
  }
  struct Want {
    const char* part;
    uint8_t a[4];
  };
  const Want want[] = {{"MAX30102 PPG", {0x57, 0x57, 0x57, 0x57}},
                       {"MAX30205 skin temp", {I2C_ADDR_MAX30205, I2C_ADDR_MAX30205, I2C_ADDR_MAX30205, I2C_ADDR_MAX30205}},
                       {"IMU (MPU6050/LIS3DH)", {0x68, 0x69, 0x19, 0x18}},
                       {"air (SHT31/DHT20)", {0x44, 0x45, 0x38, 0x38}}};
  for (const Want& w : want) {
    const bool ok = seen[w.a[0]] || seen[w.a[1]] || seen[w.a[2]] || seen[w.a[3]];
    Serial.printf("  %-22s %s\n", w.part, ok ? "present" : "MISSING");
  }
}

void scanOneWire() {
#if PIN_ONEWIRE < 0
  Serial.println("\n== OneWire search: off (PIN_ONEWIRE -1) ==");
#else
  Serial.printf("\n== OneWire search (GPIO%d, needs 4.7k pull-up to 3V3) ==\n", PIN_ONEWIRE);
  OneWire ow(PIN_ONEWIRE);
  uint8_t addr[8];
  int n = 0;
  ow.reset_search();
  while (ow.search(addr) && n < 8) {
    ++n;
    const bool crcOk = OneWire::crc8(addr, 7) == addr[7];
    Serial.printf("  ROM %02X%02X%02X%02X%02X%02X%02X%02X  %s%s\n", addr[0], addr[1], addr[2], addr[3], addr[4],
                  addr[5], addr[6], addr[7], addr[0] == 0x28 ? "DS18B20" : "other family",
                  crcOk ? "" : "  (CRC BAD: check wiring / pull-up)");
  }
  if (n == 0) Serial.println("  no device: check the 4.7k pull-up (DATA to 3V3), VDD to 3V3, GND");
#endif
}

void startDrivers() {
  Serial.println("\n== drivers ==");
  okPpg = g_ppg.begin();
  Serial.printf("  MAX30102  %s\n", okPpg ? "OK (red+IR, 100 Hz / 4 avg = 25 sps, 411 us, 16384 nA)"
                                           : "FAIL: part id 0x15 not read at 0x57");
  okSkin = g_skin.begin();
  Serial.printf("  MAX30205  %s\n", okSkin ? "OK" : "FAIL: not at I2C_ADDR_MAX30205 (see the scan for 0x48..0x4F)");
  okImu = g_imu.begin();
  g_imuSeen = false;  // no stale sample after a rescan ('s')
  if (okImu && g_imu.usingFirst())
    Serial.printf("  MPU6050   OK at 0x%02X, WHO_AM_I 0x%02X%s%s\n", g_mpu.address(), g_mpu.whoAmI(),
                  g_mpu.whoAmI() == 0x68 ? "" : " (clone chip; works if the readings look right)",
                  g_mpu.whoAmI() == 0x68 ? "" : (g_mpu.accelDlpf2Set() ? ", accel DLPF set via 0x1D"
                                                                       : ", 0x1D write failed: accel unfiltered"));
  else if (okImu)
    Serial.printf("  LIS3DH    OK at 0x%02X (WHO_AM_I 0x33, +-8 g, 12-bit, CTRL_REG1 0x%02X, no gyro)\n", g_lis.address(),
                  (unsigned)LIS3DH_CTRL_REG1);
  else
    Serial.println("  IMU       FAIL: no MPU6050 at 0x68/0x69 and no LIS3DH (WHO_AM_I 0x33) at 0x19/0x18");
  okAmb = g_amb.begin();
  if (okAmb && g_amb.usingFirst())
    Serial.printf("  SHT31     OK at 0x%02X\n", g_sht.address());
  else if (okAmb)
    Serial.println("  DHT20     OK at 0x38 (first measurement CRC good)");
  else
    Serial.printf("  AIR       FAIL: no SHT31 at 0x44/0x45 and no DHT20 at 0x38 (DHT20: %s)\n", g_dht.lastError());
#if PIN_THERM_ADC >= 0
  Serial.printf("  NTC       %s on GPIO%d\n", g_therm.begin() ? "OK" : "FAIL: open or shorted (100 kOhm to GND fitted?)",
                PIN_THERM_ADC);
#endif
  if (PIN_LIGHT_ADC >= 0)
    Serial.printf("  LIGHT     analog on GPIO%d%s\n", PIN_LIGHT_ADC,
                  kLightOnMotorPin || kLightOnFanPin ? " (same pin as the motor/fan: those tests are off)" : "");
#if PIN_ONEWIRE >= 0
  okGlobe = g_globe.begin();
  if (okGlobe) {
    const bool parasite = g_globe.parasite();
    Serial.printf("  DS18B20   OK%s\n", parasite ? " but PARASITE power: wire VDD to 3V3" : " (12-bit, non-blocking)");
    g_globe.request();
  } else {
    Serial.println("  DS18B20   FAIL: no device on the OneWire pin");
  }
#else
  Serial.println("  DS18B20   off (PIN_ONEWIRE -1)");
#endif
  okOled = g_oled.begin();
  if (okOled) {
    g_oled.print(0, "SafeFlow bringup");
    g_oled.print(1, g_devId);
    g_oled.print(3, "OLED test line");
    g_oled.print(4, "0123456789ABCDEF");  // all 16 columns
    Serial.printf("  OLED      OK at 0x%02X (SSD1306 128x64): check the 4 test lines on the panel\n", g_oled.address());
  } else {
    Serial.printf("  OLED      not found at 0x%02X (expansion board OLED)\n", (unsigned)I2C_ADDR_OLED);
  }
#if PIN_BUZZER >= 0
  Serial.printf("  BUZZER    LEDC on GPIO%d, %d Hz\n", PIN_BUZZER, BUZZER_FREQ_HZ);
#else
  Serial.println("  BUZZER    off (PIN_BUZZER -1; S3 expansion board: -DPIN_BUZZER=4 -DPIN_ONEWIRE=-1)");
#endif
#if PIN_BUTTON >= 0
  Serial.printf("  BUTTON    GPIO%d, active-low with pull-up, now %s\n", PIN_BUTTON,
                g_button.raw() ? "PRESSED (stuck or held?)" : "released");
#else
  Serial.println("  BUTTON    off (PIN_BUTTON -1; S3 expansion board: -DPIN_BUTTON=2)");
#endif
  if (okPpg) Serial.printf("  MAX30102 die temp %.2f C\n", (double)g_ppg.dieTempC());
  g_hr.reset((float)g_ppg.sampleRateHz());
  g_motion.reset();
}

void buzz(int n, uint32_t onMs, uint32_t offMs) {
  if (kLightOnMotorPin) {
    Serial.printf("# motor test off: PIN_LIGHT_ADC %d is the motor pin\n", PIN_LIGHT_ADC);
    return;
  }
  for (int i = 0; i < n; ++i) {
    g_vib.set(true);
    delay(onMs);
    g_vib.set(false);
    delay(offMs);
  }
}

// Passive buzzer: n beeps at BUZZER_FREQ_HZ. Blocking, bring-up only.
void beep(int n, uint32_t onMs, uint32_t offMs) {
#if PIN_BUZZER >= 0
  for (int i = 0; i < n; ++i) {
    g_buzzer.setTone(BUZZER_FREQ_HZ);
    delay(onMs);
    g_buzzer.off();
    delay(offMs);
  }
#else
  (void)n;
  (void)onMs;
  (void)offMs;
  Serial.println("# no buzzer: build with -DPIN_BUZZER=<gpio>");
#endif
}

void fanRamp() {
  // Same pin as the motor (D2 on the C3). Blocking, bring-up only.
  if (kLightOnFanPin) {
    Serial.printf("# fan test off: PIN_LIGHT_ADC %d is the fan pin\n", PIN_LIGHT_ADC);
    return;
  }
  Serial.println("# fan ramp 0 -> 100 -> 0 % over 6 s (LEDC PWM on the motor/fan pin)");
  drv::LedcFan fan(PIN_FAN_PWM, FAN_PWM_FREQ_HZ, FAN_PWM_BITS);
  fan.begin();
  for (int p = 0; p <= 100; p += 10) {
    fan.setPercent((uint8_t)p);
    delay(300);
  }
  for (int p = 100; p >= 0; p -= 10) {
    fan.setPercent((uint8_t)p);
    delay(300);
  }
  fan.end();
  if (!kLightOnMotorPin) g_vib.begin();  // give the pin back to the plain GPIO driver
}

void help() {
  Serial.println("keys: v vibrate 0.5 s | b beep | f fan ramp | s rescan + restart drivers | w Wi-Fi/MQTT test | p pause | h help");
#if defined(SAFEDOR_BOARD_XIAO_S3)
  Serial.println("  pin finder: press any button wired to GND; prints PINFIND GPIOx (Dy)");
#endif
}

void handleKey(int c) {
  switch (c) {
    case 'v':
      Serial.println("# vibrate 500 ms");
      buzz(1, 500, 0);
      break;
    case 'b':
      Serial.println("# beep 200 ms");
      beep(1, 200, 0);
      break;
    case 'f':
      fanRamp();
      break;
    case 's':
      scanI2c();
      scanOneWire();
      startDrivers();
      break;
    case 'w':
      if (g_netStarted) {
        Serial.println("# network already started");
      } else {
        g_net.begin(g_devId, false, &g_clock);
        g_netStarted = true;
        if (!g_net.enabled()) Serial.println("# no include/secrets.h (or WIFI_SSID \"\"): nothing to test");
      }
      break;
    case 'p':
      g_paused = !g_paused;
      Serial.printf("# printing %s\n", g_paused ? "paused" : "resumed");
      break;
    case 'h':
    case '?':
      help();
      break;
    default:
      break;
  }
}

void printReadings(uint32_t now) {
  Serial.printf("[%6lu s]\n", (unsigned long)(now / 1000));
  if (okPpg) {
    const hal::PpgSample last = g_ppg.last();
    const float hr = g_hr.hr();
    const float pi = g_irMax > g_irMin && g_irMax > 0 ? 100.0f * (g_irMax - g_irMin) / (float)g_irMax : NAN;
    Serial.printf("  PPG    %2lu sps  IR %6lu  red %6lu  IR p-p %.2f %%  lost %lu  %s\n", (unsigned long)g_ppgCount,
                  (unsigned long)last.ir, (unsigned long)last.red, (double)pi, (unsigned long)g_ppg.lost(),
                  last.ir < (uint32_t)PPG_OFFSKIN_IR ? "OFF SKIN (IR < PPG_OFFSKIN_IR)" : "on skin");
    if (isNan(hr))
      Serial.printf("  HR     --- (q %.2f, beats %lu; hold still ~10 s)\n", (double)g_hr.quality(),
                    (unsigned long)g_hr.beats());
    else
      Serial.printf("  HR     %.1f bpm  q %.2f  PI %.2f %%  %s\n", (double)hr, (double)g_hr.quality(),
                    (double)(100.0f * g_hr.perfusion()), g_hr.ok() ? "trusted" : "not trusted");
  }
  if (okSkin) {
    float c;
    if (g_skin.read(c))
      Serial.printf("  SKIN   %.3f C\n", (double)c);
    else
      Serial.println("  SKIN   read failed");
  }
  if (okImu) {
    if (g_imuSeen && now - g_imuOkMs <= 500) {
      const hal::ImuSample& s = g_imuSample;
      const float mag = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
      if (g_imu.usingFirst())
        Serial.printf("  IMU    a %+.3f %+.3f %+.3f g  |a| %.3f g   gyro %+7.1f %+7.1f %+7.1f dps  motion %.3f g\n",
                      (double)s.ax, (double)s.ay, (double)s.az, (double)mag, (double)s.gx, (double)s.gy, (double)s.gz,
                      (double)g_dyn);
      else
        Serial.printf("  IMU    a %+.3f %+.3f %+.3f g  |a| %.3f g   motion %.3f g  (LIS3DH; flat on a table |a| ~ 1.00)\n",
                      (double)s.ax, (double)s.ay, (double)s.az, (double)mag, (double)g_dyn);
    } else {
      Serial.println("  IMU    no sample for 0.5 s (read failed)");
    }
  }
  if (okAmb) {
    float t, h;
    const bool got = g_amb.read(t, h);
    if (got && g_amb.usingSecond())
      Serial.printf("  AIR    %.2f C  %.1f %%RH  (DHT20, status 0x%02X, re-inits %lu)\n", (double)t, (double)h,
                    g_dht.lastStatus(), (unsigned long)g_dht.reinits());
    else if (got)
      Serial.printf("  AIR    %.2f C  %.1f %%RH  (SHT31)\n", (double)t, (double)h);
    else if (g_amb.usingSecond())
      Serial.printf("  AIR    no value this second (DHT20: %s)\n", g_dht.lastError());
    else
      Serial.println("  AIR    read failed");
  }
#if PIN_THERM_ADC >= 0
  {
    float c;
    if (g_therm.read(c))
      Serial.printf("  NTC    GPIO%d %.2f C  (room air, ~32-35 C taped to skin)\n", PIN_THERM_ADC, (double)c);
    else
      Serial.printf("  NTC    GPIO%d open or shorted\n", PIN_THERM_ADC);
  }
#endif
#if PIN_LIGHT_ADC >= 0
  {
    const uint32_t mv = analogReadMilliVolts(PIN_LIGHT_ADC);
    Serial.printf("  LIGHT  GPIO%d %4lu mV  (relative only: cover it and it drops)\n", PIN_LIGHT_ADC,
                  (unsigned long)mv);
  }
#endif
#if PIN_BUTTON >= 0
  Serial.printf("  BTN    %s\n", g_button.pressed() ? "pressed" : "released");
#endif
#if PIN_ONEWIRE >= 0
  if (okGlobe) {
    float c;
    if (g_globe.poll(c)) {
      if (isNan(c))
        Serial.println("  GLOBE  read failed (CRC / disconnected)");
      else
        Serial.printf("  GLOBE  %.2f C\n", (double)c);
    }
    g_globe.request();  // next conversion, read on the next line (1 s > 750 ms)
  }
#endif
  const float v = g_power.readNow();
  Serial.printf("  BAT    GPIO%d x%.1f = %.2f V %s\n", PIN_BAT_ADC, (double)BAT_DIVIDER_RATIO, (double)v,
                BAT_ADC_ENABLED ? "" : "(BAT_ADC_ENABLED 0: the armband sends bat_v null)");
  if (g_netStarted && g_net.enabled()) {
    int r;
    char ip[16];
    if (g_net.rssi(r) && g_net.ip(ip, sizeof(ip)))
      Serial.printf("  WIFI   %s  rssi %d dBm  mqtt %s  ntp %s\n", ip, r, g_net.mqttUp() ? "up" : "down",
                    g_clock.epochValid() ? "synced" : "not yet");
    else
      Serial.println("  WIFI   not connected");
  }
}

}  // namespace

void setup() {
  if (!kLightOnMotorPin) g_vib.begin();  // motor (or fan gate) off first: serialBegin() waits up to 3 s
  drv::serialBegin(3000, 200);  // wait for the monitor so the scan is not missed
  drv::makeDeviceId("bringup", g_devId, sizeof(g_devId));  // shows the MAC suffix; never an arm/robot DEVICE_ID
  drv::i2cBegin();
#if PIN_BUZZER >= 0
  g_buzzer.begin();  // silent
#endif
#if PIN_BUTTON >= 0
  g_button.begin();
#endif
  g_power.begin();
  Serial.println();
  drv::printBanner("bringup", g_devId, false);
  scanI2c();
  scanOneWire();
  startDrivers();
  Serial.printf("\n== vibration test: 3 pulses on GPIO%d (motor via transistor) ==\n", PIN_VIBRATOR);
  buzz(3, 200, 200);
#if PIN_BUZZER >= 0
  Serial.printf("\n== buzzer test: 2 short beeps on GPIO%d ==\n", PIN_BUZZER);
  beep(2, 120, 150);
#endif
  help();
  g_lastPrint = g_lastImu = millis();
#if defined(SAFEDOR_BOARD_XIAO_S3)
  Serial.print("# pin finder: press the new button; watching");
  for (size_t i = 0; i < 5; ++i) {
    const int g = kPinFindCands[i].gpio;
    if (pinFindSkip(g)) continue;
    if (g != PIN_BUTTON) pinMode(g, INPUT_PULLUP);
    Serial.printf(" GPIO%d(%s)", g, kPinFindCands[i].label);
  }
  Serial.print("  skipped:");
  for (size_t i = 0; i < 5; ++i) {
    const int g = kPinFindCands[i].gpio;
    if (!pinFindSkip(g)) continue;
    Serial.printf(" GPIO%d(%s)", g, kPinFindCands[i].label);
  }
  Serial.println();
#endif
}

void loop() {
  const uint32_t now = millis();
  while (Serial.available() > 0) handleKey(Serial.read());
#if PIN_BUTTON >= 0
  {
    // sample every loop: the debounce needs a steady stream of reads
    static bool btnWas = false;
    const bool btn = g_button.pressed();
    if (btn && !btnWas) {
      Serial.printf("# button GPIO%d pressed: vibrate 200 ms\n", PIN_BUTTON);
      buzz(1, 200, 0);
    }
    btnWas = btn;
  }
#endif
#if defined(SAFEDOR_BOARD_XIAO_S3)
  if (now - pinFindAt >= 20) {
    pinFindAt = now;
    for (size_t i = 0; i < 5; ++i) {
      const int g = kPinFindCands[i].gpio;
      if (pinFindSkip(g)) continue;
      const int8_t lvl = (int8_t)digitalRead(g);
      if (pinFindLast[i] >= 0 && lvl != pinFindLast[i]) {
        Serial.printf("PINFIND GPIO%d (%s) %s\n", g, kPinFindCands[i].label,
                      lvl == LOW ? "LOW = pressed" : "HIGH = released");
      }
      pinFindLast[i] = lvl;
    }
  }
#endif

  if (okImu && now - g_lastImu >= IMU_PERIOD_MS) {
    g_lastImu = now;
    hal::ImuSample s;
    if (g_imu.read(s)) {
      g_dyn = g_motion.push(s, now);
      g_imuSample = s;
      g_imuOkMs = now;
      g_imuSeen = true;
    }
  }
  if (okPpg) {
    hal::PpgSample b[8];
    size_t k;
    while ((k = g_ppg.read(b, 8)) > 0) {
      for (size_t i = 0; i < k; ++i) {
        g_hr.push(b[i].ir, okImu ? g_dyn : 0.0f);
        if (b[i].ir < g_irMin) g_irMin = b[i].ir;
        if (b[i].ir > g_irMax) g_irMax = b[i].ir;
      }
      g_ppgCount += k;
    }
  }
  char logLine[drv::NetLink::kLogLine];
  while (g_net.takeLog(logLine, sizeof(logLine))) Serial.printf("# %s\n", logLine);

  if (now - g_lastPrint >= 1000) {
    g_lastPrint = now;
    if (!g_paused) printReadings(now);
    g_ppgCount = 0;
    g_irMin = 0xFFFFFFFF;
    g_irMax = 0;
  }
  delay(1);
}
