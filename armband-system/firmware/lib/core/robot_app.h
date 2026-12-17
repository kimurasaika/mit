// robot_app.h - the cooling robot application (same code on ESP32 and PC sim).
//
// Reads SHT31 + black-globe DS18B20, computes heat index and WBGT (the ball is
// converted to the 150 mm globe first, see heat.h; telemetry "globe" stays raw), sends
// telemetry every 2 s and runs the mode machine:
//   idle --cool on--> going --(ROBOT_TRAVEL_MS or nav hook)--> cooling (fan 100 %)
//   going/cooling --cool off--> returning --(ROBOT_RETURN_MS or nav hook)--> idle
// Every mode change sends a robot_mode event.
#pragma once
#include <stdint.h>

#include "armband_app.h"  // AppConfig
#include "config.h"
#include "core_types.h"
#include "hal.h"
#include "json_io.h"

namespace core {

// Navigation hook (TODO: real navigation). Called every loop while the robot
// is going or returning; return true when the robot has arrived. Without a
// hook the robot uses the ROBOT_TRAVEL_MS / ROBOT_RETURN_MS timers.
typedef bool (*RobotNavHook)(RobotMode mode, const char* target, uint32_t elapsedMs, void* ctx);

class RobotApp {
 public:
  RobotApp(const hal::RobotHal& hal, const AppConfig& cfg);
  void begin();
  void loop();
  void onCommand(const char* jsonLine);

  void setNavHook(RobotNavHook fn, void* ctx) {
    nav_ = fn;
    navCtx_ = ctx;
  }
  RobotMode mode() const { return mode_; }
  const char* target() const { return target_[0] ? target_ : nullptr; }
  uint8_t fan() const { return fan_; }
  float wbgt() const { return wbgt_; }
  bool wbgtSettling() const { return wbgtSettling_; }
  uint32_t seq() const { return seq_; }

 private:
  void setMode(RobotMode m, uint32_t now);
  void sendTelemetry(uint32_t now);
  void sendStatus(uint32_t now);
  MsgHeader header();
  void publish(const char* type, size_t len);
  void log(const char* text);

  hal::RobotHal hal_;
  AppConfig cfg_;
  char devId_[DEV_ID_MAX];
  bool started_, sensAmb_, sensGlobe_, globePending_;
  uint32_t seq_, bootMs_, lastAmbMs_, lastGlobeReqMs_, lastTelMs_, lastStatusMs_, modeSince_;
  float amb_, rh_, globe_, hi_, wbgt_;
  uint32_t ambAt_, globeAt_;
  bool haveAmb_, haveGlobe_;
  bool globeWasFresh_, wbgtSettling_;
  uint32_t globeSettleStart_;
  RobotMode mode_;
  char target_[DEV_ID_MAX];
  uint8_t fan_;
  RobotNavHook nav_;
  void* navCtx_;
  char buf_[JSON_OUT_BUF];
};

}  // namespace core
