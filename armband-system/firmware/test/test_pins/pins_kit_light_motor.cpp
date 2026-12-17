// Kit build with the light sensor AND the motor (sun exposure + vibration): light sensor
// on the analog Grove port A0/D0 (GPIO1), motor on the UART Grove port D7 (GPIO44):
// PLATFORMIO_BUILD_FLAGS="-DPIN_VIBRATOR=44 -DPIN_FAN_PWM=44 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1".
// SAFEDOR_NATIVE is dropped so config.h's pin clash #errors run on these values too.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define SAFEDOR_EXPANSION_UI 1
#define PIN_VIBRATOR 44
#define PIN_FAN_PWM 44
#define PIN_BAT_ADC 3
#define PIN_LIGHT_ADC 1
#include "config.h"

extern const int kKitLightMotorPins[5] = {PIN_BUZZER, PIN_BUTTON, PIN_ONEWIRE, PIN_VIBRATOR, PIN_LIGHT_ADC};
