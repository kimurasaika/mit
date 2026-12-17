// The kit build (XIAO ESP32-S3 on the expansion board, light sensor on D0), exactly
// as flashed: pio run -e armband_s3 with
// PLATFORMIO_BUILD_FLAGS="-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1".
// SAFEDOR_NATIVE is dropped so config.h's pin clash #errors run on these values too.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define SAFEDOR_EXPANSION_UI 1  // env armband_s3 / bringup_s3
#define PIN_VIBRATOR 1
#define PIN_FAN_PWM 1
#define PIN_BAT_ADC 3
#define PIN_LIGHT_ADC 1
#include "config.h"

extern const int kKitPins[4] = {PIN_BUZZER, PIN_BUTTON, PIN_ONEWIRE, PIN_VIBRATOR};
