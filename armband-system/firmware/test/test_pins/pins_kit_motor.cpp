// Kit build without the light sensor (motor on D0): -DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1 -DPIN_BAT_ADC=3.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define SAFEDOR_EXPANSION_UI 1
#define PIN_VIBRATOR 1
#define PIN_FAN_PWM 1
#define PIN_BAT_ADC 3
#include "config.h"

extern const int kKitMotorPins[4] = {PIN_BUZZER, PIN_BUTTON, PIN_ONEWIRE, PIN_LIGHT_ADC};
