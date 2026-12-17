// Kit band with every part (envs armband_kit / bringup_kit, platformio.ini [kit_pins]):
// light sensor on A0/D0 (GPIO1), NTC skin thermistor on D8 (GPIO7), motor on the UART
// Grove port D7 (GPIO44), battery pin D2 (GPIO3); MAX30102, LIS3DH, DHT20 on I2C.
// Keep these values in step with [kit_pins] in platformio.ini.
// SAFEDOR_NATIVE is dropped so config.h's pin clash #errors run on these values too.
#undef SAFEDOR_NATIVE
#define SAFEDOR_BOARD_XIAO_S3 1
#define SAFEDOR_EXPANSION_UI 1
#define PIN_VIBRATOR 44
#define PIN_FAN_PWM 44
#define PIN_BAT_ADC 3
#define PIN_LIGHT_ADC 1
#define PIN_THERM_ADC 7
#define PIN_BUTTON 8
#include "config.h"

// buzzer, button, onewire, vibrator, light, thermistor, I2C SDA, I2C SCL, battery
extern const int kKitFullPins[9] = {PIN_BUZZER,    PIN_BUTTON,  PIN_ONEWIRE, PIN_VIBRATOR, PIN_LIGHT_ADC,
                                    PIN_THERM_ADC, PIN_I2C_SDA, PIN_I2C_SCL, PIN_BAT_ADC};
