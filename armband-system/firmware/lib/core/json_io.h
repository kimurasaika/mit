// json_io.h - build and parse the JSON messages of docs/DATA-CONTRACT.md.
//
// Uses ArduinoJson 7 with a static arena allocator (JsonArena), so building a
// message never touches the heap. Missing values (NAN) are written as null.
// Not re-entrant: one message at a time (the apps are single-threaded).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "calib.h"
#include "config.h"
#include "core_types.h"
#include "work_task.h"

namespace core {

struct MsgHeader {
  const char* dev;
  uint32_t seq;
  uint64_t ts;
  bool tsync;
};

struct SensorFlags {
  bool ppg = false, skin = false, imu = false, amb = false, globe = false;
  bool light = false;  // Grove light sensor (sun exposure); armband only
};

// status "io": user-interface hardware fitted / found (armband only)
struct IoFlags {
  bool vib = false, buzzer = false, button = false, oled = false;
};

struct ArmTelemetry {
  float hr = NAN, hrQ = 0;
  bool hrOk = false;
  float skin = NAN, core = NAN, coreVar = NAN, psi = NAN, act = NAN;
  bool actLvlKnown = false;
  ActLevel actLvl = ActLevel::Rest;
  bool haveAcc = false;                // acc: raw accelerometer X/Y/Z in g, mean since the last telemetry
  float acc[3] = {NAN, NAN, NAN};
  float amb = NAN, rh = NAN, hi = NAN, globe = NAN, wbgt = NAN;
  const char* wbgtSrc = "none";
  float wbgtLim = NAN;
  // sun exposure (sun_exposure.h): light = median mV (NAN -> null), sun = -1 null / 0 shade / 1 sun,
  // sunMin = hot-sun minutes since the last break, sunLim = its "go to the shade" limit for the
  // current work level and heat index (< 0 -> null)
  float light = NAN;
  int sun = -1;
  int sunMin = -1;
  int sunLim = -1;
  Risk risk = Risk::Ok;
  uint8_t why = 0;
  WearState state = WearState::Worn;
  bool cooling = false;
  float batV = NAN;
  bool haveRssi = false;
  int rssi = 0;
  SensorFlags sensors;
  // demo mode: "demo" is null unless demo is on
  bool demo = false;
  int demoLeftS = 0;                    // seconds until demo turns itself off
  uint8_t demoSim = 0;                  // DEMO_SIM_* bits: fields from the virtual worker
  DemoScn scn[DEMO_SCN_MAX] = {DemoScn::None, DemoScn::None, DemoScn::None};
  uint8_t nScn = 0;                     // active scenarios, in the order added
  // fall flow (fall_flow.h)
  const char* fallSt = "none";          // none | check | countdown | help
  int fallLeftS = -1;                   // seconds left in check / countdown, < 0 -> null
  // SafeFlow (safeflow_monitor.h): "task" still | walking | fast, nullptr -> null (experimental);
  // "check" = safeflow::CHK_* bits, names from safeflow::checkName()
  const char* task = nullptr;
  const char* fallSource = nullptr;
  const char* armMotion = nullptr;  // independent upper-arm movement estimate for Live band
  uint16_t check = 0;
  // posture (calib.h): "pose" stand | sit | lie | unknown, nullptr -> null; "tilt" whole degrees
  // from the stand reference, < 0 -> null
  const char* pose = nullptr;
  int tilt = -1;
  // work task (work_task.h): "work_task" hammer | carry, nullptr -> null (rule-based, display only)
  const char* workTask = nullptr;
  int8_t posMoving = -1;  // pos_moving: 1 / 0, -1 = null (unknown). The distance itself is never sent.
};

struct RobotTelemetry {
  float amb = NAN, rh = NAN, hi = NAN, globe = NAN, wbgt = NAN;
  RobotMode mode = RobotMode::Idle;
  const char* target = nullptr;  // nullptr -> null
  uint8_t fan = 0;
  float batV = NAN;
  bool haveRssi = false;
  int rssi = 0;
  bool sensAmb = false, sensGlobe = false;
};

struct EventMsg {
  const char* ev = "";
  const char* detail = nullptr;  // nullptr -> field omitted
  bool hasRisk = false;
  Risk risk = Risk::Ok, prev = Risk::Ok;
  bool hasMode = false;
  RobotMode mode = RobotMode::Idle;
  const char* target = nullptr;  // with hasMode: nullptr -> null
};

struct StatusMsg {
  const char* role = "armband";
  const char* fw = FW_VERSION;
  uint32_t uptimeS = 0;
  bool armband = true;           // armband: sensors ppg..globe; robot: amb, globe
  SensorFlags sensors;
  float batV = NAN;
  bool haveRssi = false;
  int rssi = 0;
  const char* ip = nullptr;      // nullptr -> null
  bool sim = false;
  bool hasIo = false;            // armband: "io" (buzzer, button, OLED, motor fitted)
  IoFlags io;
  bool hasCalib = false;         // armband: "calib" = names of the stored calibrations
  uint8_t calib = 0;             // bit i = CalItem i (stand, sit, lie, rest_hr, shade, sun)
};

// Each returns the JSON length (no newline), 0 if it did not fit.
size_t buildMotion(char* out, size_t n, const MsgHeader& h, uint32_t baseSeq, const ArmTelemetry& t, bool vitals);
size_t buildArmTelemetry(char* out, size_t n, const MsgHeader& h, const ArmTelemetry& t);
size_t buildRobotTelemetry(char* out, size_t n, const MsgHeader& h, const RobotTelemetry& t);
size_t buildEvent(char* out, size_t n, const MsgHeader& h, const EventMsg& e);
size_t buildStatus(char* out, size_t n, const MsgHeader& h, const StatusMsg& s);

// ---- commands (hub -> device) ----------------------------------------------
enum class CmdType : uint8_t { Invalid = 0, Unknown, Vibrate, Profile, Cooling, Env, Ping, Cool, Demo, Scn, Fall, Calib,
                               ImuRec, Pos };

struct Command {
  CmdType type = CmdType::Invalid;
  char name[16] = {0};
  const char* err = nullptr;  // why parseCommand() returned false (static text), else nullptr
  // vibrate
  bool patternValid = false;
  VibePattern pattern = VibePattern::None;
  // profile
  bool hasHrRest = false, hasAge = false, hasWork = false;
  float hrRest = NAN, age = NAN;
  WorkOverride work = WorkOverride::Auto;
  // cooling / cool / demo / imu_rec
  bool hasOn = false, on = false;
  // demo: ttl_s (whole seconds, DEMO_TTL_MIN_S..DEMO_TTL_MAX_S); imu_rec: IMU_REC_TTL_MIN_S..MAX_S
  bool hasTtl = false;
  int ttlS = 0;
  // scn
  DemoScn scn = DemoScn::None;
  // fall
  FallAction fall = FallAction::None;
  // calib: "pose" stand | sit | lie | rest_hr | shade | sun | clear | show | wizard | cancel
  CalItem cal = CalItem::None;
  bool hasTarget = false;
  char target[DEV_ID_MAX] = {0};
  // env (site environment)
  char src[DEV_ID_MAX] = {0};
  bool hasTs = false;
  uint64_t ts = 0;
  float amb = NAN, rh = NAN, globe = NAN, wbgt = NAN, hi = NAN;
  // pos: the tag's distance to the ranging pole (m, 0..200), from hub/tools/ble_range.py --mqtt
  float dist = NAN;
  float posX = NAN, posY = NAN;  // both set for a 2-D command, preferred over dist
};

// Accepts {"v":1,"type":"cmd","cmd":"<name>",...} and also a raw site
// environment message {"v":1,"type":"env",...} (treated as cmd "env").
// Returns false (type Invalid, err set) for bad JSON, a message that is not a
// command, v != 1, cooling/cool without a boolean "on", cool with on:true
// without a string "target" of 1..DEV_ID_MAX-1 (23) chars, vibrate without a
// string "pattern", demo without a boolean "on" or with a "ttl_s" that is not a
// whole number 60..7200, scn without a known "name", fall without a known
// "action", calib without a known "pose", or imu_rec without a boolean "on" or with a
// "ttl_s" that is not a whole number 10..3600, or pos without a number "d" in 0..200 (m).
// A malformed command must never act
// (e.g. silently stop cooling).
bool parseCommand(const char* line, Command& out);

// Write the WHY_* bits as a JSON-ready list into a JsonArray (internal use) or
// as text "psi,wbgt" (for logs / event detail). Returns length.
size_t whyToText(uint8_t why, char* out, size_t n);

}  // namespace core
