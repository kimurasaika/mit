#include "board.h"

#include <Wire.h>

#include "config.h"
#include "secrets_cfg.h"

namespace drv {

void serialBegin(uint32_t waitForHostMs, uint32_t txTimeoutMs) {
  Serial.setRxBufferSize(1024);  // before begin(): several command lines can queue up
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxBufferSize(2048);  // a few telemetry lines (~700 B each) fit without waiting
#endif
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(txTimeoutMs);  // PC not reading: drop output after this instead of blocking
#else
  (void)txTimeoutMs;
#endif
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < waitForHostMs) delay(10);
}

void i2cBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
  Wire.setTimeOut(20);
}

void printBanner(const char* role, const char* devId, bool netEnabled) {
  Serial.printf("# safedor %s fw %s on %s, dev %s\n", role, FW_VERSION, BOARD_NAME, devId);
  Serial.printf("# pins: SDA %d SCL %d onewire %d motor/fan %d bat_adc %d (%s), i2c %lu Hz\n", PIN_I2C_SDA,
                PIN_I2C_SCL, PIN_ONEWIRE, PIN_VIBRATOR, PIN_BAT_ADC, BAT_ADC_ENABLED ? "on" : "off",
                (unsigned long)I2C_CLOCK_HZ);
  // Compiled values; saved networks / MQTT host (NVS) come first: {"cmd":"net_show"}.
  if (netEnabled)
    Serial.printf("# network: Wi-Fi \"%s\", MQTT %s:%d, topics %s/%s/...\n", WIFI_SSID[0] ? WIFI_SSID : "(saved)",
                  MQTT_HOST[0] ? MQTT_HOST : "(auto)", (int)MQTT_PORT, TOPIC_ROOT, devId);
  else
    Serial.printf("# network: Serial-only (no include/secrets.h, no saved Wi-Fi); use hub.py --serial COMx\n");
}

}  // namespace drv
