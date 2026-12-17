// armband_s3 with no flags (motor on D1 = the button pad): the expansion UI stays off.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define SAFEDOR_EXPANSION_UI 1
#include "config.h"

extern const int kPlainPins[4] = {PIN_BUZZER, PIN_BUTTON, PIN_ONEWIRE, PIN_VIBRATOR};
