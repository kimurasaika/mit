// Unity tests for the board pin defaults in include/config.h (PINS). Each pins_*.cpp
// includes config.h with the defines of one real build (platformio.ini env flags +
// PLATFORMIO_BUILD_FLAGS) and exports the values the mains use. armband_main.cpp
// wires the buzzer / button (and status io.buzzer / io.button = true) only when
// PIN_BUZZER / PIN_BUTTON >= 0. Run: pio test -e native
#include <unity.h>

extern const int kKitPins[4];       // buzzer, button, onewire, vibrator
extern const int kKitMotorPins[4];  // buzzer, button, onewire, light
extern const int kRobotPins[3];     // buzzer, button, onewire
extern const int kPlainPins[4];     // buzzer, button, onewire, vibrator
extern const int kKitLightMotorPins[5];  // buzzer, button, onewire, vibrator, light
extern const int kKitFullPins[9];  // buzzer, button, onewire, vibrator, light, thermistor, SDA, SCL, battery

void setUp() {}
void tearDown() {}

// The kit flags alone give the expansion board's buzzer (A3 = GPIO4) and button
// (D1 = GPIO2), and turn the DS18B20 pin off (A3 is also D3).
static void test_kit_build_has_buzzer_and_button() {
  TEST_ASSERT_EQUAL_INT(4, kKitPins[0]);
  TEST_ASSERT_EQUAL_INT(2, kKitPins[1]);
  TEST_ASSERT_EQUAL_INT(-1, kKitPins[2]);
  TEST_ASSERT_EQUAL_INT(1, kKitPins[3]);  // = PIN_LIGHT_ADC: no motor on this build
  TEST_ASSERT_EQUAL_INT(4, kKitMotorPins[0]);
  TEST_ASSERT_EQUAL_INT(2, kKitMotorPins[1]);
  TEST_ASSERT_EQUAL_INT(-1, kKitMotorPins[2]);
  TEST_ASSERT_EQUAL_INT(-1, kKitMotorPins[3]);
}

// Light sensor (A0/D0 = GPIO1) and motor (UART Grove port D7 = GPIO44) together:
// buzzer and button stay on, the motor pin is not the light pin, so the band keeps its motor.
static void test_kit_light_and_motor_together() {
  TEST_ASSERT_EQUAL_INT(4, kKitLightMotorPins[0]);
  TEST_ASSERT_EQUAL_INT(2, kKitLightMotorPins[1]);
  TEST_ASSERT_EQUAL_INT(-1, kKitLightMotorPins[2]);
  TEST_ASSERT_EQUAL_INT(44, kKitLightMotorPins[3]);
  TEST_ASSERT_EQUAL_INT(1, kKitLightMotorPins[4]);
  TEST_ASSERT_TRUE(kKitLightMotorPins[3] != kKitLightMotorPins[4]);
}

// Kit band with every part (envs armband_kit / bringup_kit): light A0/D0 = GPIO1,
// NTC D8 = GPIO7, motor D7 = GPIO44, MAX30102 on I2C D4/D5. Buzzer and button stay on,
// and no two parts share a pin (config.h also stops the build on a clash).
static void test_kit_full_band_pins() {
  TEST_ASSERT_EQUAL_INT(4, kKitFullPins[0]);
  TEST_ASSERT_EQUAL_INT(8, kKitFullPins[1]);  // external button on D9
  TEST_ASSERT_EQUAL_INT(-1, kKitFullPins[2]);
  TEST_ASSERT_EQUAL_INT(44, kKitFullPins[3]);
  TEST_ASSERT_EQUAL_INT(1, kKitFullPins[4]);
  TEST_ASSERT_EQUAL_INT(7, kKitFullPins[5]);
  TEST_ASSERT_EQUAL_INT(5, kKitFullPins[6]);
  TEST_ASSERT_EQUAL_INT(6, kKitFullPins[7]);
  TEST_ASSERT_EQUAL_INT(3, kKitFullPins[8]);
  for (int i = 0; i < 9; ++i) {
    if (kKitFullPins[i] < 0) continue;
    for (int j = i + 1; j < 9; ++j) TEST_ASSERT_TRUE_MESSAGE(kKitFullPins[i] != kKitFullPins[j], "two kit parts on one pin");
  }
}

// The robot keeps its globe on D3 even with the same flags still set.
static void test_robot_keeps_globe() {
  TEST_ASSERT_EQUAL_INT(-1, kRobotPins[0]);
  TEST_ASSERT_EQUAL_INT(-1, kRobotPins[1]);
  TEST_ASSERT_EQUAL_INT(4, kRobotPins[2]);
}

// Motor still on D1 (the button pad): no expansion UI, globe on D3 as before.
static void test_s3_default_map_unchanged() {
  TEST_ASSERT_EQUAL_INT(-1, kPlainPins[0]);
  TEST_ASSERT_EQUAL_INT(-1, kPlainPins[1]);
  TEST_ASSERT_EQUAL_INT(4, kPlainPins[2]);
  TEST_ASSERT_EQUAL_INT(2, kPlainPins[3]);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_kit_build_has_buzzer_and_button);
  RUN_TEST(test_kit_light_and_motor_together);
  RUN_TEST(test_kit_full_band_pins);
  RUN_TEST(test_robot_keeps_globe);
  RUN_TEST(test_s3_default_map_unchanged);
  return UNITY_END();
}
