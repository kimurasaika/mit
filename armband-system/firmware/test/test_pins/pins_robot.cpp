// robot_s3 built with the same PLATFORMIO_BUILD_FLAGS still set: no SAFEDOR_EXPANSION_UI,
// so the globe keeps D3 and there is no buzzer / button.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define PIN_VIBRATOR 1
#define PIN_FAN_PWM 1
#define PIN_BAT_ADC 3
#include "config.h"

extern const int kRobotPins[3] = {PIN_BUZZER, PIN_BUTTON, PIN_ONEWIRE};
