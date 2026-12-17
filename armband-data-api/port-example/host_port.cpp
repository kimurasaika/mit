// host_port.cpp - the smallest port of the armband logic: lib/core on a PC, no real sensors.
//
// It shows route A of README section 1: implement the hal.h interfaces your board has, pass nullptr for the
// sensors it lacks, then call ArmbandApp::begin() once, loop() at >= 25 Hz and onCommand() for every received
// line. The JSON is then right by construction (same code as the ESP32 firmware and the simulator).
//
// Here: a fake clock that never gets NTP (so tsync is false and ts is uptime ms), stdout as the output, one
// optional constant air sensor (--amb) and no other sensors. Time runs as fast as the CPU allows.
//
// Build (any C++14 compiler; ArduinoJson 7.4.3 from https://github.com/bblanchon/ArduinoJson, src/ folder):
//   g++ -std=gnu++14 -O1 -I reference/firmware/include -I reference/firmware/lib/hal -I reference/firmware/lib/core
//       -I <ArduinoJson>/src port-example/host_port.cpp reference/firmware/lib/core/*.cpp -o host_port.exe
// Run:
//   host_port.exe [--seconds 60] [--amb] [--cmd '{"v":1,"type":"cmd","cmd":"ping"}' ...]
//   Each --cmd is delivered 5 s, 6 s, 7 s ... after boot.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "armband_app.h"
#include "hal.h"

namespace {

// Required: a clock. millis() since boot; epochValid() true only once the board has real wall time (NTP, RTC).
class FakeClock : public hal::IClock {
 public:
  uint32_t ms = 0;
  uint32_t millis() override { return ms; }
  bool epochValid() override { return false; }  // no NTP: the app sends tsync:false and ts = millis()
  uint64_t epochMs() override { return ms; }
};

// Required: an output. publish() gets one complete JSON object (no newline); log() gets human text.
// A real board writes "json\n" to Serial and/or publishes it to MQTT <root>/<dev>/<type>.
class StdoutOutput : public hal::IOutput {
 public:
  void publish(const char* type, const char* json) override {
    (void)type;
    printf("%s\n", json);
  }
  void log(const char* text) override { printf("# %s\n", text); }
};

// Optional sensor example: an air sensor that always reads 31.0 C and 60 %RH.
class ConstAmbient : public hal::IAmbientSensor {
 public:
  bool begin() override { return true; }  // false = not fitted / not answering: the app then sends null
  bool read(float& celsius, float& rh) override {
    celsius = 31.0f;
    rh = 60.0f;
    return true;
  }
};

}  // namespace

int main(int argc, char** argv) {
  double seconds = 60;
  bool withAmb = false;
  const char* cmds[16];
  int nCmd = 0;
  for (int i = 1; i < argc; ++i) {
    if (!strcmp(argv[i], "--seconds") && i + 1 < argc) {
      seconds = atof(argv[++i]);
    } else if (!strcmp(argv[i], "--amb")) {
      withAmb = true;
    } else if (!strcmp(argv[i], "--cmd") && i + 1 < argc && nCmd < 16) {
      cmds[nCmd++] = argv[++i];
    } else {
      fprintf(stderr, "usage: host_port [--seconds 60] [--amb] [--cmd JSON ...]\n");
      return 2;
    }
  }

  static FakeClock clock;
  static StdoutOutput out;
  static ConstAmbient amb;
  hal::ArmbandHal hal;
  hal.clock = &clock;                       // required
  hal.out = &out;                           // required
  hal.ppg = nullptr;                        // no MAX30102: hr null, hr_q 0, hr_ok false
  hal.skin = nullptr;                       // no MAX30205: skin null
  hal.imu = nullptr;                        // no IMU: act / act_lvl null, no fall, no rest, never "removed"
  hal.ambient = withAmb ? &amb : nullptr;   // no air sensor: amb / rh / hi null unless the hub sends site env
  hal.globe = nullptr;                      // no DS18B20 ball: globe / wbgt null unless site env
  hal.vibrator = nullptr;                   // no motor: no vibration and no "vibrate" events
  hal.power = nullptr;                      // no battery divider, no Wi-Fi: bat_v / rssi null

  core::AppConfig cfg;
  cfg.devId = "arm-90";
  cfg.isSim = false;
  static core::ArmbandApp app(hal, cfg);
  app.begin();  // probes the sensors, sends event boot + status

  const uint32_t endMs = (uint32_t)(seconds * 1000.0);
  int next = 0;
  for (clock.ms = 0; clock.ms <= endMs; clock.ms += 40) {  // 25 Hz
    if (next < nCmd && clock.ms >= 5000u + 1000u * (uint32_t)next) app.onCommand(cmds[next++]);
    app.loop();
  }
  return 0;
}
