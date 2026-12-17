// Unity tests for the rule-based work tasks (lib/core/work_task.h) and the raw IMU
// recording (cmd imu_rec): synthetic upper-arm motion, the simulator's hammering,
// and the app path (telemetry work_task, OLED tag, pose override, USB-only lines).
// Run: pio test -e native -f test_work_task
#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>
#include <vector>

#include "armband_app.h"
#include "calib.h"
#include "sim_world.h"
#include "work_task.h"

using namespace core;

void setUp() {}
void tearDown() {}

static const float kPi = 3.14159265f;
static const float kStand[3] = {1, 0, 0};  // arm hanging: gravity along the arm (sim frame)

struct Lcg {
  uint32_t s = 777;
  float next() {  // uniform -1..1
    s = s * 1664525u + 1013904223u;
    return ((s >> 8) & 0xFFFF) / 32767.5f - 1.0f;
  }
};

// Upper-arm motion in the device frame (as the simulator): the arm swings in the x-y plane
// around `flex` (rad from hanging), the body bounces along gravity, an optional strike.
struct ArmMotion {
  const char* name;
  float flex;            // mean upper-arm angle from hanging (rad)
  float swing, fSwing;   // arm swing amplitude (rad), Hz
  float bounce, fBounce; // body bounce (g), Hz
  float strike;          // g, 40 ms half-sine at the bottom of each swing (hammer impact)
  float noise;           // g, uniform +-
};

static void sampleAt(const ArmMotion& m, float t, Lcg& r, float out[3]) {
  const float L = 0.18f, g = 9.80665f;
  const float w = 2 * kPi * m.fSwing;
  const float th = m.flex + m.swing * sinf(w * t);
  const float thd = m.swing * w * cosf(w * t);
  const float thdd = -m.swing * w * w * sinf(w * t);
  const float av = m.bounce * sinf(2 * kPi * m.fBounce * t);
  float jolt = 0;
  if (m.strike > 0) {
    float ph = fmodf(t * m.fSwing + 0.25f, 1.0f);  // 0 at the bottom of the swing
    const float len = 0.040f * m.fSwing;
    if (ph < len) jolt = m.strike * sinf(kPi * ph / len);
  }
  out[0] = cosf(th) * (1 + av) + L * thd * thd / g + m.noise * r.next();
  out[1] = sinf(th) * (1 + av) + L * thdd / g + jolt + m.noise * r.next();
  out[2] = 0.3f * m.bounce * sinf(2 * kPi * m.fBounce * t + 1.3f) + m.noise * r.next();
}

static const ArmMotion kStill = {"still", 0.0f, 0, 1, 0, 1, 0, 0.01f};
static const ArmMotion kWalk = {"walk", 0.05f, 0.26f, 0.9f, 0.15f, 1.8f, 0, 0.02f};
static const ArmMotion kBrisk = {"brisk walk", 0.05f, 0.35f, 1.0f, 0.30f, 2.0f, 0, 0.03f};
static const ArmMotion kHammer = {"hammer", 0.50f, 0.35f, 2.0f, 0.10f, 2.0f, 2.2f, 0.03f};
static const ArmMotion kHammerSoft = {"hammer, no impact seen", 0.50f, 0.30f, 2.0f, 0.10f, 2.0f, 0.0f, 0.03f};
static const ArmMotion kCarry = {"carry", 0.55f, 0.03f, 0.9f, 0.20f, 1.8f, 0, 0.02f};
static const ArmMotion kSitStill = {"sit still", 0.61f, 0, 1, 0, 1, 0, 0.01f};
static const ArmMotion kJog = {"jog", 0.30f, 0.60f, 1.4f, 0.70f, 2.8f, 0, 0.04f};

struct Count {
  int n = 0, none = 0, hammer = 0, carry = 0;
  WorkFeatures sum;
};

// runs `secs` of a motion through a fresh detector; counts the reported (held) task per window
static Count run(const ArmMotion& m, int secs, const float* ref, bool raw = false) {
  WorkTaskDetector d;
  d.setStandRef(ref);
  Lcg r;
  Count c;
  for (int k = 0; k < secs * 25; ++k) {
    float a[3];
    sampleAt(m, k / 25.0f, r, a);
    if (!d.push(a[0], a[1], a[2])) continue;
    const WorkTask t = raw ? d.raw() : d.task();
    ++c.n;
    if (t == WorkTask::Hammer) ++c.hammer;
    else if (t == WorkTask::Carry) ++c.carry;
    else ++c.none;
    const WorkFeatures& f = d.features();
    c.sum.magRange += f.magRange;
    c.sum.jerk += f.jerk;
    c.sum.dynRms += f.dynRms;
    c.sum.stepAc += f.stepAc;
    c.sum.stepHz += f.stepHz;
    c.sum.armAc += f.armAc;
    c.sum.armHz += f.armHz;
    c.sum.swingDeg += f.swingDeg;
    c.sum.tiltDeg = f.tiltDeg;
  }
  return c;
}

static void report(const char* name, const Count& c) {
  const float n = c.n ? (float)c.n : 1.0f;
  printf("  %-22s n %2d: none %2d ham %2d carry %2d | range %.2f jerk %.3f dyn %.2f step %.2f@%.2f arm %.2f@%.2f swing %.1f tilt %.0f\n",
         name, c.n, c.none, c.hammer, c.carry, c.sum.magRange / n, c.sum.jerk / n, c.sum.dynRms / n, c.sum.stepAc / n,
         c.sum.stepHz / n, c.sum.armAc / n, c.sum.armHz / n, c.sum.swingDeg / n, (double)c.sum.tiltDeg);
}

// =============================================================================
// Features and the rule on synthetic upper-arm motion
// =============================================================================
static void test_features_basic() {
  // a 2 Hz |a| rhythm is found at 2 Hz; a still arm has no range and no rhythm
  float ring[WorkTaskDetector::WIN][3];
  for (int j = 0; j < WorkTaskDetector::WIN; ++j) {
    ring[j][0] = 1.0f + 0.4f * sinf(2 * kPi * 2.0f * j / 25.0f);
    ring[j][1] = 0;
    ring[j][2] = 0;
  }
  WorkFeatures f;
  WorkTaskDetector::computeFeatures(ring, 0, kStand, f);
  TEST_ASSERT_FLOAT_WITHIN(0.08f, 2.0f, f.stepHz);
  TEST_ASSERT_TRUE(f.stepAc > 0.7f);
  TEST_ASSERT_FLOAT_WITHIN(0.08f, 2.0f, f.armHz);  // one axis only: the vector has the same rhythm
  TEST_ASSERT_TRUE(f.armAc > 0.7f);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.283f, f.dynRms);  // RMS of a 0.4 g sine
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.76f, f.magRange);  // p90 - p10 of a 0.4 g sine
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, f.swingDeg);   // the direction never moves
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, f.tiltDeg);
  // the same rhythm with the arm 30 deg forward: tilt 30, no swing
  for (int j = 0; j < WorkTaskDetector::WIN; ++j) {
    const float k = 1.0f + 0.4f * sinf(2 * kPi * 2.0f * j / 25.0f);
    ring[j][0] = k * cosf(30 * kPi / 180);
    ring[j][1] = k * sinf(30 * kPi / 180);
  }
  WorkTaskDetector::computeFeatures(ring, 37, kStand, f);  // any start index: same window
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 30.0f, f.tiltDeg);
  WorkTaskDetector::computeFeatures(ring, 0, nullptr, f);
  TEST_ASSERT_TRUE(isnan(f.tiltDeg));
  TEST_ASSERT_NULL(workTaskName(WorkTask::None));
  TEST_ASSERT_EQUAL_STRING("hammer", workTaskName(WorkTask::Hammer));
  TEST_ASSERT_EQUAL_STRING("carry", workTaskName(WorkTask::Carry));
}

static void test_synthetic_report_and_rules() {
  printf("\n  -- synthetic upper-arm motion, 60 s each (held output) --\n");
  const Count still = run(kStill, 60, kStand), walk = run(kWalk, 60, kStand), brisk = run(kBrisk, 60, kStand),
              ham = run(kHammer, 60, kStand), soft = run(kHammerSoft, 60, kStand), carry = run(kCarry, 60, kStand),
              carryNoRef = run(kCarry, 60, nullptr), sit = run(kSitStill, 60, kStand), jog = run(kJog, 60, kStand);
  report(kStill.name, still);
  report(kWalk.name, walk);
  report(kBrisk.name, brisk);
  report(kHammer.name, ham);
  report(kHammerSoft.name, soft);
  report(kCarry.name, carry);
  report("carry, no stand calib", carryNoRef);
  report(kSitStill.name, sit);
  report(kJog.name, jog);
  TEST_ASSERT_EQUAL(still.n, still.none);
  TEST_ASSERT_EQUAL(walk.n, walk.none);
  TEST_ASSERT_EQUAL(brisk.n, brisk.none);
  TEST_ASSERT_EQUAL(sit.n, sit.none);
  TEST_ASSERT_EQUAL(0, jog.hammer);  // the arm swings at 1.4 Hz, under WT_HAM_HZ_MIN
  TEST_ASSERT_TRUE(ham.hammer >= ham.n - 2);      // all but the first windows (2-window hold)
  TEST_ASSERT_TRUE(soft.hammer >= soft.n - 2);    // the swing alone is enough
  TEST_ASSERT_TRUE(carry.carry >= carry.n - 2);
  TEST_ASSERT_EQUAL(0, carry.hammer);
  TEST_ASSERT_EQUAL(carryNoRef.n, carryNoRef.none);  // carry needs the stand reference
}

static void test_hold_set_and_clear() {
  WorkTaskDetector d;
  d.setStandRef(kStand);
  Lcg r;
  float t = 0;
  auto feed = [&](const ArmMotion& m, float secs) {
    for (int k = 0; k < (int)(secs * 25); ++k, t += 0.04f) {
      float a[3];
      sampleAt(m, t, r, a);
      d.push(a[0], a[1], a[2]);
    }
  };
  feed(kStill, 6);
  TEST_ASSERT_EQUAL((int)WorkTask::None, (int)d.task());
  feed(kHammer, 4);  // the window is now 4 s of hammering, judged only once or twice: not yet
  TEST_ASSERT_EQUAL((int)WorkTask::Hammer, (int)d.raw());
  feed(kHammer, 2);
  TEST_ASSERT_EQUAL((int)WorkTask::Hammer, (int)d.task());
  // a 2-s pause (taking the next nail) keeps it
  feed(kStill, 2);
  feed(kHammer, 2);
  TEST_ASSERT_EQUAL((int)WorkTask::Hammer, (int)d.task());
  // stopped: gone within the window length + the clear hold
  feed(kStill, 4 + WT_CLEAR_WINDOWS + 1);
  TEST_ASSERT_EQUAL((int)WorkTask::None, (int)d.task());
  // reset keeps the stand reference
  d.reset();
  TEST_ASSERT_TRUE(d.hasStandRef());
  d.setStandRef(nullptr);
  TEST_ASSERT_FALSE(d.hasStandRef());
  const float bad[3] = {0, 0, 0};
  d.setStandRef(bad);
  TEST_ASSERT_FALSE(d.hasStandRef());
}

// =============================================================================
// The simulator's hammering (scenario artifact: hammer 120-180 s of every 240 s, else
// moderate work; full_shift: every work level, hammering 10:00-10:20)
// =============================================================================
struct SimCount {
  int hamWin = 0, hamHit = 0, otherWin = 0, otherFalse = 0, carryFalse = 0;
};

static SimCount simRun(sim::ScenarioId sc, uint32_t seconds, bool (*isHammer)(double)) {
  sim::SimOptions o;
  o.scenario = sc;
  o.body = sim::BodyModel::Simple;
  o.startEpochMs = 1797382800000ull;  // 08:00 local (UTC+7)
  sim::SimWorld w(o);
  hal::ArmbandHal h = w.armbandHal();
  WorkTaskDetector d;
  float ref[3];
  sim::SimWorld::poseVector(0, ref);
  d.setStandRef(ref);
  SimCount c;
  for (uint32_t k = 0; k < seconds * 25u; ++k) {
    w.step40ms();
    hal::ImuSample s{};
    if (!h.imu->read(s)) continue;
    if (!d.push(s.ax, s.ay, s.az)) continue;
    const double t = (k + 1) * 0.04;
    const bool truth = isHammer(t), clean = isHammer(t - 7.0) == truth && isHammer(t + 1.0) == truth;
    if (!clean) continue;  // window / hold edges
    if (truth) {
      ++c.hamWin;
      if (d.task() == WorkTask::Hammer) ++c.hamHit;
    } else {
      ++c.otherWin;
      if (d.task() == WorkTask::Hammer) ++c.otherFalse;
    }
    if (d.task() == WorkTask::Carry) ++c.carryFalse;
  }
  return c;
}

static bool artifactHammer(double t) {
  const double c = fmod(t, 240.0);
  return c >= 120.0 && c < 180.0;
}
static bool fullShiftHammer(double t) { return t >= 2 * 3600.0 && t < 2 * 3600.0 + 20 * 60.0; }  // 10:00-10:20

static void test_sim_hammering() {
  const SimCount a = simRun(sim::ScenarioId::Artifact, 960, artifactHammer);
  const SimCount f = simRun(sim::ScenarioId::FullShift, 9 * 3600, fullShiftHammer);
  printf("\n  sim artifact:   hammer windows %d, reported hammer %d (%.0f %%); other windows %d, false hammer %d, carry %d\n",
         a.hamWin, a.hamHit, 100.0 * a.hamHit / (a.hamWin ? a.hamWin : 1), a.otherWin, a.otherFalse, a.carryFalse);
  printf("  sim full_shift: hammer windows %d, reported hammer %d (%.0f %%); other windows %d, false hammer %d, carry %d\n",
         f.hamWin, f.hamHit, 100.0 * f.hamHit / (f.hamWin ? f.hamWin : 1), f.otherWin, f.otherFalse, f.carryFalse);
  // hammering comes in 20-40 s bursts with 2-5 s pauses: most hammer windows are hammer
  TEST_ASSERT_TRUE(a.hamHit * 10 >= a.hamWin * 7);
  TEST_ASSERT_TRUE(f.hamHit * 10 >= f.hamWin * 7);
  // light / moderate / heavy work and rest are (almost) never hammer
  TEST_ASSERT_TRUE(a.otherFalse * 100 <= a.otherWin * 2);
  TEST_ASSERT_TRUE(f.otherFalse * 100 <= f.otherWin * 2);
  TEST_ASSERT_TRUE(f.carryFalse * 100 <= (f.otherWin + f.hamWin) * 2);
}

// =============================================================================
// The app: telemetry work_task, OLED tag, pose override, cmd imu_rec
// =============================================================================
struct FakeClock : hal::IClock {
  uint32_t ms = 0;
  uint32_t millis() override { return ms; }
  bool epochValid() override { return true; }
  uint64_t epochMs() override { return 1797382800000ull + ms; }
};

struct CaptureOut : hal::IOutput {
  std::vector<std::string> types, msgs, logs;
  void publish(const char* type, const char* json) override {
    types.push_back(type);
    msgs.push_back(json);
  }
  void log(const char* text) override { logs.push_back(text); }
  std::string last(const char* type) const {
    for (size_t i = msgs.size(); i-- > 0;)
      if (types[i] == type) return msgs[i];
    return "";
  }
  int logsStarting(const char* p) const {
    int n = 0;
    for (const std::string& l : logs)
      if (l.rfind(p, 0) == 0) ++n;
    return n;
  }
  bool hasEvent(const char* ev, const char* detail) const {
    for (size_t i = 0; i < msgs.size(); ++i) {
      if (types[i] != "event") continue;
      JsonDocument d;
      deserializeJson(d, msgs[i]);
      if (strcmp(d["ev"] | "", ev) == 0 && strcmp(d["detail"] | "", detail) == 0) return true;
    }
    return false;
  }
};

struct FakeDisplay : hal::IDisplay {
  bool begin() override { return true; }
  void clear() override {}
  void print(uint8_t, const char*) override {}
  void printBig(uint8_t, const char*) override {}
};

// The arm doing one ArmMotion at a time (25 Hz reads, time from the fake clock).
struct MotionImu : hal::IImu {
  FakeClock* clk = nullptr;
  const ArmMotion* m = &kStill;
  bool alive = true;
  Lcg r;
  bool begin() override { return true; }
  bool read(hal::ImuSample& s) override {
    if (!alive) return false;
    float a[3];
    sampleAt(*m, clk->ms / 1000.0f, r, a);
    s.ax = a[0];
    s.ay = a[1];
    s.az = a[2];
    s.gx = s.gy = s.gz = 0;
    return true;
  }
};

struct Rig {
  FakeClock clk;
  CaptureOut out;
  MotionImu imu;
  FakeDisplay disp;
  RamStore store;
  hal::ArmbandHal h{};
  Rig() {
    imu.clk = &clk;
    h.clock = &clk;
    h.out = &out;
    h.imu = &imu;
    h.display = &disp;
    h.store = &store;
  }
  void calibrate() {  // stand / sit / lie references as the simulator's arm
    CalData d;
    for (int i = 0; i < CAL_POSES; ++i) {
      sim::SimWorld::poseVector(i, d.vec[i]);
      d.mark((CalItem)i, 1);
    }
    uint8_t b[CAL_BLOB_BYTES];
    store.save("cal", b, calEncode(d, b, sizeof(b)));
  }
};

static void runMs(ArmbandApp& app, FakeClock& clk, uint32_t ms) {
  const uint32_t end = clk.ms + ms;
  while (clk.ms < end) {
    clk.ms += 20;
    app.loop();
  }
}

static JsonDocument lastTel(const CaptureOut& out) {
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  return d;
}

static void test_app_work_task_telemetry_and_oled() {
  Rig r;
  r.calibrate();
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  runMs(app, r.clk, 6000);
  JsonDocument t = lastTel(r.out);
  TEST_ASSERT_TRUE(t["work_task"].isNull());
  TEST_ASSERT_FALSE(t.as<JsonObjectConst>()["work_task"].isUnbound());  // the key is always sent
  r.imu.m = &kHammer;
  runMs(app, r.clk, 8000);
  t = lastTel(r.out);
  TEST_ASSERT_EQUAL_STRING("hammer", t["work_task"]);
  TEST_ASSERT_EQUAL((int)WorkTask::Hammer, (int)app.workTask());
  TEST_ASSERT_EQUAL_STRING("HAM", std::string(app.pageRow(3)).substr(13).c_str());
  TEST_ASSERT_EQUAL(1, r.out.logsStarting("work_task hammer"));
  TEST_ASSERT_EQUAL(0, r.out.logsStarting("imu "));  // not recording: no raw lines
  // carrying: the arm forward like sitting, but walking -> carry, and pose says stand
  r.imu.m = &kCarry;
  runMs(app, r.clk, 10000);
  t = lastTel(r.out);
  TEST_ASSERT_EQUAL_STRING("carry", t["work_task"]);
  TEST_ASSERT_EQUAL_STRING("stand", t["pose"]);
  TEST_ASSERT_EQUAL_STRING("BOX", std::string(app.pageRow(3)).substr(13).c_str());
  // the same arm angle held still = sitting
  r.imu.m = &kSitStill;
  runMs(app, r.clk, 10000);
  t = lastTel(r.out);
  TEST_ASSERT_TRUE(t["work_task"].isNull());
  TEST_ASSERT_EQUAL_STRING("sit", t["pose"]);
  TEST_ASSERT_EQUAL_STRING("SIT", std::string(app.pageRow(3)).substr(13).c_str());
  // the IMU stops: null
  r.imu.m = &kHammer;
  runMs(app, r.clk, 8000);
  r.imu.alive = false;
  runMs(app, r.clk, 4000);
  TEST_ASSERT_TRUE(lastTel(r.out)["work_task"].isNull());
  // without a stand calibration carry is never reported (hammer still is)
  Rig n;
  ArmbandApp b(n.h, AppConfig());
  b.begin();
  n.imu.m = &kCarry;
  runMs(b, n.clk, 12000);
  TEST_ASSERT_TRUE(lastTel(n.out)["work_task"].isNull());
  n.imu.m = &kHammer;
  runMs(b, n.clk, 8000);
  TEST_ASSERT_EQUAL_STRING("hammer", lastTel(n.out)["work_task"]);
}

static void test_imu_rec_usb_lines_only() {
  Rig r;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  runMs(app, r.clk, 2000);
  r.imu.m = &kHammer;
  const size_t pub0 = r.out.msgs.size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true,\"ttl_s\":12}");
  TEST_ASSERT_TRUE(app.imuRec());
  TEST_ASSERT_TRUE(r.out.hasEvent("imu_rec", "on 12 s"));
  runMs(app, r.clk, 10000);
  const int n = r.out.logsStarting("imu ");
  TEST_ASSERT_INT_WITHIN(3, 250, n);  // 25 Hz for 10 s
  TEST_ASSERT_INT_WITHIN(2, 10, r.out.logsStarting("wt "));
  // the line format the PC tool parses: "imu <ms> <x> <y> <z>" (mg) / "wt <ms> <raw> <held> r .. t .."
  std::string imuLine, wtLine;
  for (const std::string& l : r.out.logs) {
    if (imuLine.empty() && l.rfind("imu ", 0) == 0) imuLine = l;
    if (l.rfind("wt ", 0) == 0) wtLine = l;
  }
  unsigned long ms;
  long x, y, z;
  TEST_ASSERT_EQUAL(4, sscanf(imuLine.c_str(), "imu %lu %ld %ld %ld", &ms, &x, &y, &z));
  TEST_ASSERT_TRUE(x > 0 && x < 2000);
  TEST_ASSERT_TRUE(wtLine.find(" hammer hammer r ") != std::string::npos);
  TEST_ASSERT_TRUE(wtLine.find(" t -") != std::string::npos);  // no stand calibration
  // raw samples are never published (published messages stay JSON telemetry / events / status)
  for (size_t i = pub0; i < r.out.msgs.size(); ++i) {
    TEST_ASSERT_TRUE(r.out.msgs[i][0] == '{');
    TEST_ASSERT_TRUE(r.out.msgs[i].find("imu ") == std::string::npos);
  }
  // timeout
  runMs(app, r.clk, 3000);
  TEST_ASSERT_FALSE(app.imuRec());
  TEST_ASSERT_TRUE(r.out.hasEvent("imu_rec", "off timeout"));
  const int after = r.out.logsStarting("imu ");
  runMs(app, r.clk, 2000);
  TEST_ASSERT_EQUAL(after, r.out.logsStarting("imu "));
  // on (default ttl) then off by command
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true}");
  TEST_ASSERT_TRUE(r.out.hasEvent("imu_rec", "on 600 s"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":false}");
  TEST_ASSERT_TRUE(r.out.hasEvent("imu_rec", "off hub"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":false}");
  TEST_ASSERT_EQUAL(1, r.out.logsStarting("imu_rec off: not recording"));
  // strict parsing
  Command c;
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\"}", c));
  TEST_ASSERT_EQUAL_STRING("imu_rec needs \"on\": true or false", c.err);
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true,\"ttl_s\":5}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true,\"ttl_s\":4000}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true,\"ttl_s\":60.5}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":\"yes\"}", c));
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true,\"ttl_s\":3600}", c));
  TEST_ASSERT_EQUAL((int)CmdType::ImuRec, (int)c.type);
  TEST_ASSERT_EQUAL(3600, c.ttlS);
  // a band without an IMU refuses
  Rig q;
  q.h.imu = nullptr;
  ArmbandApp b(q.h, AppConfig());
  b.begin();
  b.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"imu_rec\",\"on\":true}");
  TEST_ASSERT_FALSE(b.imuRec());
  TEST_ASSERT_EQUAL(1, q.out.logsStarting("imu_rec: no IMU"));
}

// The whole simulated band: full_shift telemetry says hammer during the 10:00-10:20 hammering.
static void test_sim_band_telemetry_hammer() {
  sim::SimOptions o;
  o.scenario = sim::ScenarioId::FullShift;
  o.body = sim::BodyModel::Simple;
  o.startEpochMs = 1797382800000ull + 115ull * 60000ull;  // 09:55 local
  sim::SimWorld w(o);
  hal::ArmbandHal h = w.armbandHal();
  CaptureOut out;
  h.out = &out;
  ArmbandApp app(h, AppConfig());
  app.begin();
  int hamTel = 0, tel = 0, hamBefore = 0;
  size_t seen = 0;
  for (uint32_t k = 0; k < 25u * 60u * 22u; ++k) {  // 22 min
    w.step40ms();
    app.loop();
    for (; seen < out.msgs.size(); ++seen) {
      if (out.types[seen] != "telemetry") continue;
      JsonDocument d;
      deserializeJson(d, out.msgs[seen]);
      const bool ham = strcmp(d["work_task"] | "", "hammer") == 0;
      const double t = k * 0.04;
      if (t < 270) hamBefore += ham;            // 09:55-09:59:30: moderate work
      else if (t > 330 && t < 1170) {           // 10:00:30-10:14:30: hammering
        ++tel;
        hamTel += ham;
      }
    }
  }
  printf("\n  sim band telemetry: hammering %d of %d messages say hammer; before it %d\n", hamTel, tel, hamBefore);
  TEST_ASSERT_TRUE(hamTel * 10 >= tel * 7);
  TEST_ASSERT_EQUAL(0, hamBefore);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_features_basic);
  RUN_TEST(test_synthetic_report_and_rules);
  RUN_TEST(test_hold_set_and_clear);
  RUN_TEST(test_sim_hammering);
  RUN_TEST(test_app_work_task_telemetry_and_oled);
  RUN_TEST(test_imu_rec_usb_lines_only);
  RUN_TEST(test_sim_band_telemetry_hammer);
  return UNITY_END();
}
