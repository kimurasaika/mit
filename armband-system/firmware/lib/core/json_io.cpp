#include "json_io.h"

#include "sensor_check.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "virtual_worker.h"

namespace core {

// ---------------------------------------------------------------- arena -----
// Bump allocator over a static buffer. Every block has an 8-byte header with
// its size so reallocate() can copy. deallocate() only frees the last block;
// the whole arena is reset before each message.
namespace {
class JsonArena : public ArduinoJson::Allocator {
 public:
  JsonArena() : used_(0), last_(nullptr) {}
  void reset() {
    used_ = 0;
    last_ = nullptr;
  }
  void* allocate(size_t size) override {
    const size_t sz = align(size);
    if (used_ + kHdr + sz > sizeof(buf_)) return nullptr;
    uint8_t* p = buf_ + used_ + kHdr;
    setSize(p, sz);
    used_ += kHdr + sz;
    last_ = p;
    return p;
  }
  void deallocate(void* ptr) override {
    if (ptr && ptr == last_) {
      used_ = (size_t)((uint8_t*)ptr - buf_) - kHdr;
      last_ = nullptr;
    }
  }
  void* reallocate(void* ptr, size_t newSize) override {
    if (!ptr) return allocate(newSize);
    const size_t sz = align(newSize);
    const size_t old = getSize(ptr);
    if (ptr == last_) {
      const size_t start = (size_t)((uint8_t*)ptr - buf_);
      if (start + sz > sizeof(buf_)) return nullptr;
      setSize(ptr, sz);
      used_ = start + sz;
      return ptr;
    }
    if (sz <= old) {
      return ptr;  // shrink in place (space is reclaimed at reset)
    }
    void* q = allocate(newSize);
    if (!q) return nullptr;
    memcpy(q, ptr, old);
    return q;
  }

 private:
  static const size_t kHdr = 8;
  static size_t align(size_t n) { return (n + 7u) & ~(size_t)7u; }
  static void setSize(void* p, size_t n) { memcpy((uint8_t*)p - kHdr, &n, sizeof(n)); }
  static size_t getSize(void* p) {
    size_t n;
    memcpy(&n, (uint8_t*)p - kHdr, sizeof(n));
    return n;
  }
  alignas(8) uint8_t buf_[JSON_ARENA_BYTES];
  size_t used_;
  void* last_;
};

JsonArena g_arena;

double roundTo(float x, int dec) {
  static const double p10[] = {1, 10, 100, 1000, 10000, 100000};
  const double m = p10[dec < 0 ? 0 : (dec > 5 ? 5 : dec)];
  return floor((double)x * m + 0.5) / m;
}

void putNum(JsonObject o, const char* k, float x, int dec) {
  if (!isNum(x))
    o[k] = nullptr;
  else
    o[k] = roundTo(x, dec);
}

void putStr(JsonObject o, const char* k, const char* s) {
  if (s)
    o[k] = s;
  else
    o[k] = nullptr;
}

void putHeader(JsonObject o, const char* type, const MsgHeader& h) {
  o["v"] = CONTRACT_VERSION;
  o["type"] = type;
  o["dev"] = h.dev;
}

void putSeqTs(JsonObject o, const MsgHeader& h) {
  o["seq"] = h.seq;
  o["ts"] = h.ts;
  o["tsync"] = h.tsync;
}

void putRssi(JsonObject o, bool have, int rssi) {
  if (have)
    o["rssi"] = rssi;
  else
    o["rssi"] = nullptr;
}

size_t finish(JsonDocument& doc, char* out, size_t n) {
  if (doc.overflowed() || n == 0) {
    if (n) out[0] = 0;
    return 0;
  }
  const size_t len = serializeJson(doc, out, n);
  if (len == 0 || len >= n - 1) {  // possibly truncated
    out[0] = 0;
    return 0;
  }
  return len;
}

float getNum(JsonVariantConst v) {
  if (v.is<float>()) return v.as<float>();
  return NAN;
}

void copyStr(char* dst, size_t n, const char* src) {
  if (!src) {
    dst[0] = 0;
    return;
  }
  strncpy(dst, src, n - 1);
  dst[n - 1] = 0;
}
}  // namespace

size_t whyToText(uint8_t why, char* out, size_t n) {
  size_t len = 0;
  if (n == 0) return 0;
  out[0] = 0;
  for (int i = 0; i < WHY_COUNT; ++i) {
    if (!(why & (1u << i))) continue;
    const int w = snprintf(out + len, n - len, "%s%s", len ? "," : "", whyName(i));
    if (w < 0 || (size_t)w >= n - len) break;
    len += (size_t)w;
  }
  return len;
}

// ------------------------------------------------------------- builders -----
static void putMotionAxes(JsonObject o, const ArmTelemetry& t) {
  if (t.haveAcc && isNum(t.acc[0]) && isNum(t.acc[1]) && isNum(t.acc[2])) {
    JsonArray acc = o["acc"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) acc.add(roundTo(t.acc[i], 3));
  } else {
    o["acc"] = nullptr;
  }
  putStr(o, "pose", t.pose);
  if (t.tilt >= 0)
    o["tilt"] = t.tilt;
  else
    o["tilt"] = nullptr;
  putStr(o, "work_task", t.workTask);
}

// Transient preview, tied to a full report. Never publish raw 25 Hz samples.
size_t buildMotion(char* out, size_t n, const MsgHeader& h, uint32_t baseSeq, const ArmTelemetry& t, bool vitals) {
  g_arena.reset();
  JsonDocument doc(&g_arena);
  JsonObject o = doc.to<JsonObject>();
  putHeader(o, "motion", h);
  putSeqTs(o, h);
  o["base_seq"] = baseSeq;
  if (t.posMoving >= 0) o["pos_moving"] = t.posMoving == 1;
  else o["pos_moving"] = nullptr;
  if (vitals) {
    JsonObject v = o["vitals"].to<JsonObject>();
    putNum(v, "hr", t.hr, 1);
    putNum(v, "hr_q", t.hrQ, 2);
    v["hr_ok"] = t.hrOk;
    putNum(v, "skin", t.skin, 2);
  }
  o["state"] = wearStateName(t.state);
  putStr(o, "task", t.task);
  putStr(o, "arm_motion", t.armMotion);
  putMotionAxes(o, t);
  o["fall_st"] = t.fallSt;
  putStr(o, "fall_src", t.fallSource);
  if (t.fallLeftS >= 0) o["fall_left_s"] = t.fallLeftS;
  return finish(doc, out, n);
}

size_t buildArmTelemetry(char* out, size_t n, const MsgHeader& h, const ArmTelemetry& t) {
  g_arena.reset();
  JsonDocument doc(&g_arena);
  JsonObject o = doc.to<JsonObject>();
  putHeader(o, "telemetry", h);
  o["role"] = "armband";
  putSeqTs(o, h);
  putNum(o, "hr", t.hr, 1);
  putNum(o, "hr_q", t.hrQ, 2);
  o["hr_ok"] = t.hrOk;
  putNum(o, "skin", t.skin, 2);
  putNum(o, "core", t.core, 2);
  putNum(o, "core_var", t.coreVar, 4);
  putNum(o, "psi", t.psi, 1);
  putNum(o, "act", t.act, 3);
  putStr(o, "act_lvl", t.actLvlKnown ? actLevelName(t.actLvl) : nullptr);
  putStr(o, "task", t.task);
  putStr(o, "arm_motion", t.armMotion);
  if (t.fallSource) putStr(o, "fall_src", t.fallSource);
  JsonArray chk = o["check"].to<JsonArray>();
  for (int i = 0; i < safeflow::CHK_COUNT; ++i)
    if (t.check & (1u << i)) chk.add(safeflow::checkName(i));
  putMotionAxes(o, t);
  if (t.posMoving >= 0)
    o["pos_moving"] = t.posMoving == 1;
  else
    o["pos_moving"] = nullptr;
  putNum(o, "amb", t.amb, 2);
  putNum(o, "rh", t.rh, 1);
  putNum(o, "hi", t.hi, 1);
  putNum(o, "globe", t.globe, 2);
  putNum(o, "wbgt", t.wbgt, 1);
  o["wbgt_src"] = t.wbgtSrc ? t.wbgtSrc : "none";
  putNum(o, "wbgt_lim", t.wbgtLim, 1);
  if (isNum(t.light))
    o["light"] = (int32_t)lroundf(t.light);
  else
    o["light"] = nullptr;
  if (t.sun >= 0)
    o["sun"] = t.sun != 0;
  else
    o["sun"] = nullptr;
  if (t.sunMin >= 0)
    o["sun_min"] = t.sunMin;
  else
    o["sun_min"] = nullptr;
  if (t.sunLim >= 0)
    o["sun_lim"] = t.sunLim;
  else
    o["sun_lim"] = nullptr;
  o["risk"] = riskName(t.risk);
  JsonArray why = o["why"].to<JsonArray>();
  for (int i = 0; i < WHY_COUNT; ++i)
    if (t.why & (1u << i)) why.add(whyName(i));
  o["state"] = wearStateName(t.state);
  o["cooling"] = t.cooling;
  putNum(o, "bat_v", t.batV, 2);
  putRssi(o, t.haveRssi, t.rssi);
  JsonObject s = o["sensors"].to<JsonObject>();
  s["ppg"] = t.sensors.ppg;
  s["skin"] = t.sensors.skin;
  s["imu"] = t.sensors.imu;
  s["amb"] = t.sensors.amb;
  s["globe"] = t.sensors.globe;
  s["light"] = t.sensors.light;
  if (t.demo) {
    JsonObject d = o["demo"].to<JsonObject>();
    d["left_s"] = t.demoLeftS > 0 ? t.demoLeftS : 0;
    JsonArray sim = d["sim"].to<JsonArray>();
    if (t.demoSim & DEMO_SIM_HR) sim.add("hr");
    if (t.demoSim & DEMO_SIM_SKIN) sim.add("skin");
    if (t.demoSim & DEMO_SIM_CORE) sim.add("core");
    JsonArray scn = d["scn"].to<JsonArray>();
    for (int i = 0; i < t.nScn && i < DEMO_SCN_MAX; ++i) scn.add(demoScnName(t.scn[i]));
  } else {
    o["demo"] = nullptr;
  }
  o["fall_st"] = t.fallSt ? t.fallSt : "none";
  if (t.fallLeftS >= 0)
    o["fall_left_s"] = t.fallLeftS;
  else
    o["fall_left_s"] = nullptr;
  return finish(doc, out, n);
}

size_t buildRobotTelemetry(char* out, size_t n, const MsgHeader& h, const RobotTelemetry& t) {
  g_arena.reset();
  JsonDocument doc(&g_arena);
  JsonObject o = doc.to<JsonObject>();
  putHeader(o, "telemetry", h);
  o["role"] = "robot";
  putSeqTs(o, h);
  putNum(o, "amb", t.amb, 2);
  putNum(o, "rh", t.rh, 1);
  putNum(o, "hi", t.hi, 1);
  putNum(o, "globe", t.globe, 2);
  putNum(o, "wbgt", t.wbgt, 1);
  o["mode"] = robotModeName(t.mode);
  putStr(o, "target", t.target);
  o["fan"] = t.fan;
  putNum(o, "bat_v", t.batV, 2);
  putRssi(o, t.haveRssi, t.rssi);
  JsonObject s = o["sensors"].to<JsonObject>();
  s["amb"] = t.sensAmb;
  s["globe"] = t.sensGlobe;
  return finish(doc, out, n);
}

size_t buildEvent(char* out, size_t n, const MsgHeader& h, const EventMsg& e) {
  g_arena.reset();
  JsonDocument doc(&g_arena);
  JsonObject o = doc.to<JsonObject>();
  putHeader(o, "event", h);
  putSeqTs(o, h);
  o["ev"] = e.ev;
  if (e.hasRisk) {
    o["risk"] = riskName(e.risk);
    o["prev"] = riskName(e.prev);
  }
  if (e.hasMode) {
    o["mode"] = robotModeName(e.mode);
    putStr(o, "target", e.target);
  }
  if (e.detail) o["detail"] = e.detail;
  return finish(doc, out, n);
}

size_t buildStatus(char* out, size_t n, const MsgHeader& h, const StatusMsg& st) {
  g_arena.reset();
  JsonDocument doc(&g_arena);
  JsonObject o = doc.to<JsonObject>();
  putHeader(o, "status", h);
  o["role"] = st.role;
  putSeqTs(o, h);
  o["fw"] = st.fw;
  o["online"] = true;
  o["uptime_s"] = st.uptimeS;
  JsonObject s = o["sensors"].to<JsonObject>();
  if (st.armband) {
    s["ppg"] = st.sensors.ppg;
    s["skin"] = st.sensors.skin;
    s["imu"] = st.sensors.imu;
  }
  s["amb"] = st.sensors.amb;
  s["globe"] = st.sensors.globe;
  if (st.armband) s["light"] = st.sensors.light;
  putNum(o, "bat_v", st.batV, 2);
  putRssi(o, st.haveRssi, st.rssi);
  putStr(o, "ip", st.ip);
  o["sim"] = st.sim;
  if (st.hasIo) {
    JsonObject io = o["io"].to<JsonObject>();
    io["vib"] = st.io.vib;
    io["buzzer"] = st.io.buzzer;
    io["button"] = st.io.button;
    io["oled"] = st.io.oled;
  }
  if (st.hasCalib) {
    JsonArray cal = o["calib"].to<JsonArray>();
    for (int i = 0; i < CAL_STORED; ++i)
      if (st.calib & (1u << i)) cal.add(calItemName((CalItem)i));
  }
  return finish(doc, out, n);
}

// --------------------------------------------------------------- parser -----
bool parseCommand(const char* line, Command& c) {
  c = Command();
  if (!line) return false;
  g_arena.reset();
  JsonDocument doc(&g_arena);
  DeserializationError err = deserializeJson(doc, line);
  c.err = "not a JSON command";
  if (err || !doc.is<JsonObject>()) return false;
  JsonObjectConst o = doc.as<JsonObjectConst>();
  const char* type = o["type"] | "";
  const char* name = nullptr;
  if (strcmp(type, "cmd") == 0) {
    name = o["cmd"] | (const char*)nullptr;
    if (!name) return false;
  } else if (strcmp(type, "env") == 0) {
    name = "env";
  } else {
    return false;
  }
  copyStr(c.name, sizeof(c.name), name);
  if (!o["v"].is<int>() || o["v"].as<int>() != CONTRACT_VERSION) {
    c.err = "v must be 1";
    return false;
  }
  c.err = nullptr;

  if (strcmp(name, "vibrate") == 0) {
    if (!o["pattern"].is<const char*>()) {
      c.err = "vibrate needs a string \"pattern\"";
      return false;
    }
    c.type = CmdType::Vibrate;
    c.patternValid = parseVibePattern(o["pattern"].as<const char*>(), c.pattern);
  } else if (strcmp(name, "profile") == 0) {
    c.type = CmdType::Profile;
    c.hrRest = getNum(o["hr_rest"]);
    c.hasHrRest = isNum(c.hrRest);
    c.age = getNum(o["age"]);
    c.hasAge = isNum(c.age);
    const char* w = o["work"] | (const char*)nullptr;
    c.hasWork = w && parseWorkOverride(w, c.work);
  } else if (strcmp(name, "cooling") == 0 || strcmp(name, "cool") == 0) {
    if (!o["on"].is<bool>()) {
      c.err = "on must be true or false";
      return false;
    }
    c.type = (strcmp(name, "cooling") == 0) ? CmdType::Cooling : CmdType::Cool;
    c.hasOn = true;
    c.on = o["on"].as<bool>();
    const char* tgt = o["target"].is<const char*>() ? o["target"].as<const char*>() : (const char*)nullptr;
    const size_t tlen = tgt ? strlen(tgt) : 0;
    // The robot must know whom to cool: "cool" with on:true needs a device id
    // that fits (1..DEV_ID_MAX-1 chars). A cut or empty id would cool the wrong
    // worker or nobody, so reject it (the device logs "bad cmd cool: ...").
    if (c.type == CmdType::Cool && c.on && (tlen == 0 || tlen > sizeof(c.target) - 1)) {
      c.type = CmdType::Invalid;
      c.hasOn = false;
      c.err = "cool on:true needs a string \"target\" of 1-23 chars";
      return false;
    }
    if (tgt && tlen <= sizeof(c.target) - 1) {
      c.hasTarget = true;
      copyStr(c.target, sizeof(c.target), tgt);
    }
  } else if (strcmp(name, "env") == 0) {
    c.type = CmdType::Env;
    copyStr(c.src, sizeof(c.src), o["src"] | "");
    JsonVariantConst ts = o["ts"];
    if (ts.is<uint64_t>()) {
      c.hasTs = true;
      c.ts = ts.as<uint64_t>();
    } else if (ts.is<double>() && ts.as<double>() > 0) {
      c.hasTs = true;
      c.ts = (uint64_t)ts.as<double>();
    }
    c.amb = getNum(o["amb"]);
    c.rh = getNum(o["rh"]);
    c.globe = getNum(o["globe"]);
    c.wbgt = getNum(o["wbgt"]);
    c.hi = getNum(o["hi"]);
  } else if (strcmp(name, "ping") == 0) {
    c.type = CmdType::Ping;
  } else if (strcmp(name, "demo") == 0) {
    if (!o["on"].is<bool>()) {
      c.err = "demo needs \"on\": true or false";
      return false;
    }
    JsonVariantConst ttl = o["ttl_s"];
    if (!ttl.isNull()) {
      // a whole number of seconds (900, not 900.0 or "900"), as the hub checks
      if (!ttl.is<int>() || ttl.as<int>() < DEMO_TTL_MIN_S || ttl.as<int>() > DEMO_TTL_MAX_S) {
        c.err = "demo ttl_s must be a whole number 60-7200";
        return false;
      }
      c.hasTtl = true;
      c.ttlS = ttl.as<int>();
    }
    c.type = CmdType::Demo;
    c.hasOn = true;
    c.on = o["on"].as<bool>();
  } else if (strcmp(name, "scn") == 0) {
    const char* sn = o["name"].is<const char*>() ? o["name"].as<const char*>() : (const char*)nullptr;
    if (!parseDemoScn(sn, c.scn)) {
      c.err = "scn needs \"name\": fever, dehydrated, heatstroke or clear";
      return false;
    }
    c.type = CmdType::Scn;
  } else if (strcmp(name, "fall") == 0) {
    const char* act = o["action"].is<const char*>() ? o["action"].as<const char*>() : (const char*)nullptr;
    if (!parseFallAction(act, c.fall)) {
      c.err = "fall needs \"action\": test or cancel";
      return false;
    }
    c.type = CmdType::Fall;
  } else if (strcmp(name, "calib") == 0) {
    const char* it = o["pose"].is<const char*>() ? o["pose"].as<const char*>() : (const char*)nullptr;
    if (!parseCalItem(it, c.cal)) {
      c.err = "calib needs \"pose\": stand sit lie rest_hr shade sun clear show wizard cancel";
      return false;
    }
    c.type = CmdType::Calib;
  } else if (strcmp(name, "imu_rec") == 0) {
    if (!o["on"].is<bool>()) {
      c.err = "imu_rec needs \"on\": true or false";
      return false;
    }
    JsonVariantConst ttl = o["ttl_s"];
    if (!ttl.isNull()) {
      if (!ttl.is<int>() || ttl.as<int>() < IMU_REC_TTL_MIN_S || ttl.as<int>() > IMU_REC_TTL_MAX_S) {
        c.err = "imu_rec ttl_s must be a whole number 10-3600";
        return false;
      }
      c.hasTtl = true;
      c.ttlS = ttl.as<int>();
    }
    c.type = CmdType::ImuRec;
    c.hasOn = true;
    c.on = o["on"].as<bool>();
  } else if (strcmp(name, "pos") == 0) {
    JsonVariantConst x = o["x"], y = o["y"], d = o["d"];
    const bool xy = !x.isUnbound() || !y.isUnbound();
    auto valid = [](JsonVariantConst v, float lo, float hi) {
      return (v.is<float>() || v.is<int>()) && v.as<float>() >= lo && v.as<float>() <= hi;
    };
    if (xy ? (!valid(x, -500, 500) || !valid(y, -500, 500)) : !valid(d, 0, 200)) {
      c.err = "pos needs \"d\" (0-200 m) or \"x\",\"y\" (-500..500 m)";
      return false;
    }
    c.type = CmdType::Pos;
    if (xy) {
      c.posX = x.as<float>();
      c.posY = y.as<float>();
    } else {
      c.dist = d.as<float>();
    }
  } else {
    c.type = CmdType::Unknown;
  }
  return true;
}

}  // namespace core
