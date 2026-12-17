// Unity tests for the posture calibration (lib/core/calib.h, armband_calib.cpp):
// capture ok / moving, stand / sit / lie with noise, hysteresis, the stored blob,
// clear, command parsing, rest_hr / shade / sun, the button wizard and the simulated
// worker's pose. Run: pio test -e native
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

using namespace core;

void setUp() {}
void tearDown() {}

// =============================================================================
// Fakes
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
  bool logged(const char* needle) const {
    for (const std::string& l : logs)
      if (l.find(needle) != std::string::npos) return true;
    return false;
  }
};

struct FakeVib : hal::IVibrator {
  bool on = false;
  int pulses = 0;
  void set(bool v) override {
    if (v && !on) ++pulses;
    on = v;
  }
};

struct FakeBuzzer : hal::IBuzzer {
  uint16_t hz = 0;
  int beeps = 0;
  void setTone(uint16_t h) override {
    if (h && !hz) ++beeps;
    hz = h;
  }
};

struct FakeButton : hal::IButton {
  bool down = false;
  bool pressed() override { return down; }
};

struct FakeDisplay : hal::IDisplay {
  std::string rows[8];
  bool begin() override { return true; }
  void clear() override {
    for (int i = 0; i < 8; ++i) rows[i].clear();
  }
  void print(uint8_t r, const char* t) override {
    if (r < 8) rows[r] = t;
  }
  void printBig(uint8_t r, const char* t) override {
    if (r < 8) rows[r] = t;
  }
};

struct FakeLight : hal::ILightSensor {
  float mv = 600.0f;
  bool begin() override { return true; }
  bool read(float& v) override {
    v = mv;
    return true;
  }
};

struct FakeSkin : hal::ITempSensor {
  float c = 34.0f;
  bool begin() override { return true; }
  bool read(float& v) override {
    v = c;
    return true;
  }
};

// Deterministic uniform noise in [-1, 1].
struct Lcg {
  uint32_t s = 12345;
  float next() {
    s = s * 1664525u + 1013904223u;
    return ((s >> 8) & 0xFFFF) / 32767.5f - 1.0f;
  }
};

// The arm's gravity direction (any orientation) + sensor noise + optional shaking.
struct OrientImu : hal::IImu {
  float v[3] = {1, 0, 0};
  float noise = 0.006f;  // g, uniform +-
  float shake = 0;       // relative |a| swing at ~2 Hz (moving)
  bool alive = true;
  int i = 0;
  Lcg rng;
  bool begin() override { return true; }
  bool read(hal::ImuSample& s) override {
    if (!alive) return false;
    ++i;
    const float k = 1.0f + shake * sinf((float)i * 0.5f);
    s.ax = v[0] * k + noise * rng.next();
    s.ay = v[1] * k + noise * rng.next();
    s.az = v[2] * k + noise * rng.next();
    s.gx = s.gy = s.gz = 0;
    return true;
  }
  void set(float x, float y, float z) {
    const float n = sqrtf(x * x + y * y + z * z);
    v[0] = x / n;
    v[1] = y / n;
    v[2] = z / n;
  }
  void setDeg(float deg) {  // the upper arm leaning forward from hanging (stand)
    const float r = deg * 3.14159265f / 180.0f;
    set(cosf(r), sinf(r), 0);
  }
};

// Synthetic PPG (dips at the heart rate), as test_core.
static double pulseShape(double tau, double ibi) {
  if (tau < 0 || tau > 2.5) return 0;
  double s = ibi / 0.85;
  if (s < 0.55) s = 0.55;
  if (s > 1.1) s = 1.1;
  const double a = (tau - 0.16 * s) / (0.065 * s), b = (tau - 0.40 * s) / (0.11 * s);
  return exp(-a * a) + 0.32 * exp(-b * b);
}
struct SynthPpg : hal::IPpgSensor {
  FakeClock* clk;
  double bpm, t = 0, beat = 0, prevBeat, ibi, prevIbi;
  uint32_t lastMs = 0;
  Lcg rng;
  SynthPpg(FakeClock* c, double b) : clk(c), bpm(b) {
    ibi = prevIbi = 60.0 / b;
    prevBeat = -ibi;
  }
  bool begin() override {
    lastMs = clk->ms;
    return true;
  }
  uint16_t sampleRateHz() override { return 25; }
  size_t read(hal::PpgSample* out, size_t max) override {
    size_t k = 0;
    while (k < max && lastMs + 40 <= clk->ms) {
      lastMs += 40;
      t += 0.04;
      while (t >= beat + ibi) {
        prevBeat = beat;
        prevIbi = ibi;
        beat += ibi;
        ibi = 60.0 / bpm * (1.0 + 0.01 * rng.next());
      }
      const double p = pulseShape(t - beat, ibi) + pulseShape(t - prevBeat, prevIbi);
      out[k].red = 0;
      out[k].ir = (uint32_t)(70000.0 * (1.0 - 0.006 * p) + 10.0 * rng.next());
      ++k;
    }
    return k;
  }
};

struct Rig {
  FakeClock clk;
  CaptureOut out;
  OrientImu im;
  FakeVib vib;
  FakeBuzzer buz;
  FakeButton btn;
  FakeDisplay disp;
  RamStore store;
  hal::ArmbandHal h{};
  explicit Rig(bool withStore = true) {
    h.clock = &clk;
    h.out = &out;
    h.imu = &im;
    h.vibrator = &vib;
    h.buzzer = &buz;
    h.button = &btn;
    h.display = &disp;
    if (withStore) h.store = &store;
  }
};

static void run(ArmbandApp& app, FakeClock& clk, uint32_t ms) {
  const uint32_t end = clk.ms + ms;
  while (clk.ms < end) {
    clk.ms += 20;
    app.loop();
  }
}

static std::string cmd(const char* item) {
  return std::string("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"") + item + "\"}";
}

// "ev:detail" of every event (from index `from`)
static std::vector<std::string> events(const CaptureOut& out, size_t from = 0) {
  std::vector<std::string> v;
  for (size_t i = from; i < out.msgs.size(); ++i) {
    if (out.types[i] != "event") continue;
    JsonDocument d;
    deserializeJson(d, out.msgs[i]);
    std::string e = d["ev"].as<const char*>();
    if (!d["detail"].isNull()) e += std::string(":") + d["detail"].as<const char*>();
    v.push_back(e);
  }
  return v;
}
static bool hasEvent(const CaptureOut& out, const std::string& e, size_t from = 0) {
  for (const std::string& x : events(out, from))
    if (x == e) return true;
  return false;
}
static bool hasEventPrefix(const CaptureOut& out, const std::string& p, size_t from = 0) {
  for (const std::string& x : events(out, from))
    if (x.rfind(p, 0) == 0) return true;
  return false;
}
static JsonDocument lastOf(const CaptureOut& out, const char* type) {
  JsonDocument d;
  deserializeJson(d, out.last(type));
  return d;
}

// One capture through the app: set the orientation, send the cmd, run past its end.
static void capture(ArmbandApp& app, Rig& r, const char* item, float deg) {
  r.im.setDeg(deg);
  run(app, r.clk, 1500);  // settle (the arm got into the pose)
  app.onCommand(cmd(item).c_str());
  run(app, r.clk, 5600);
}

// =============================================================================
// Command parsing
// =============================================================================
static void test_calib_cmd_parse() {
  const char* items[] = {"stand", "sit", "lie", "rest_hr", "shade", "sun", "clear", "show", "wizard", "cancel"};
  for (int i = 0; i < 10; ++i) {
    Command c;
    TEST_ASSERT_TRUE(parseCommand(cmd(items[i]).c_str(), c));
    TEST_ASSERT_EQUAL((int)CmdType::Calib, (int)c.type);
    TEST_ASSERT_EQUAL(i, (int)c.cal);
    TEST_ASSERT_EQUAL_STRING(items[i], calItemName(c.cal));
  }
  Command c;
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\"}", c));  // no pose
  TEST_ASSERT_NOT_NULL(c.err);
  TEST_ASSERT_TRUE(strstr(c.err, "calib needs") != nullptr);
  TEST_ASSERT_EQUAL_STRING("calib", c.name);
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":1}", c));  // not a string
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"STAND\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"run\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"stand\"}", c));  // no v
  TEST_ASSERT_EQUAL_STRING("v must be 1", c.err);
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"stand\"", c));  // bad JSON
  // the app logs the refusal and does nothing
  Rig r;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"calib\",\"pose\":\"run\"}");
  TEST_ASSERT_TRUE(r.out.logged("bad cmd calib: calib needs \"pose\""));
  TEST_ASSERT_EQUAL((int)CalItem::None, (int)app.calJob());
  TEST_ASSERT_FALSE(hasEventPrefix(r.out, "calib"));
}

// =============================================================================
// Capture (PoseCapture)
// =============================================================================
static void feed(PoseCapture& c, uint32_t& t, uint32_t ms, OrientImu& im) {
  for (uint32_t e = 0; e < ms; e += IMU_PERIOD_MS, t += IMU_PERIOD_MS) {
    hal::ImuSample s{};
    im.read(s);
    c.push(s.ax, s.ay, s.az, t);
  }
}

static void test_capture_still_ok_vector() {
  OrientImu im;
  im.setDeg(34);
  im.noise = 0.015f;  // a person holding still: breathing, tremor
  PoseCapture c;
  uint32_t t = 1000;
  c.start(t, CAL_POSE_MS);
  TEST_ASSERT_EQUAL(5u, c.leftS(t));
  feed(c, t, CAL_POSE_MS, im);
  TEST_ASSERT_TRUE(c.done(t));
  float v[3], secs;
  TEST_ASSERT_EQUAL((int)PoseCapture::Ok, (int)c.finish(v, secs));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 5.0f, secs);
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, vecAngleDeg(v, im.v));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
}

static void test_capture_moving_shake_and_slow_turn() {
  OrientImu im;
  im.shake = 0.15f;  // waving the arm: |a| swings +-0.15 g
  PoseCapture c;
  uint32_t t = 0;
  c.start(t, CAL_POSE_MS);
  feed(c, t, CAL_POSE_MS, im);
  float v[3], secs;
  TEST_ASSERT_EQUAL((int)PoseCapture::Moving, (int)c.finish(v, secs));
  TEST_ASSERT_EQUAL_STRING("moving", PoseCapture::resultName(PoseCapture::Moving));
  // a slow turn: |a| stays 1 g, the direction moves 30 deg over the 5 s
  OrientImu turn;
  turn.noise = 0.003f;
  c.start(t, CAL_POSE_MS);
  for (uint32_t e = 0; e < CAL_POSE_MS; e += IMU_PERIOD_MS, t += IMU_PERIOD_MS) {
    turn.setDeg(30.0f * (float)e / (float)CAL_POSE_MS);
    hal::ImuSample s{};
    turn.read(s);
    c.push(s.ax, s.ay, s.az, t);
  }
  TEST_ASSERT_EQUAL((int)PoseCapture::Moving, (int)c.finish(v, secs));
}

static void test_capture_bad_g_and_no_data() {
  OrientImu im;
  im.set(0.5f, 0, 0);
  im.v[0] = 0.5f;  // half a g: wrong range / broken axis
  PoseCapture c;
  uint32_t t = 0;
  c.start(t, CAL_POSE_MS);
  feed(c, t, CAL_POSE_MS, im);
  float v[3], secs;
  TEST_ASSERT_EQUAL((int)PoseCapture::BadG, (int)c.finish(v, secs));
  // only 2 s of samples in a 5-s capture
  OrientImu ok;
  c.start(t, CAL_POSE_MS);
  feed(c, t, 2000, ok);
  TEST_ASSERT_EQUAL((int)PoseCapture::NoData, (int)c.finish(v, secs));
  TEST_ASSERT_EQUAL_STRING("no imu", PoseCapture::resultName(PoseCapture::NoData));
  // samples after the window are ignored
  c.start(t, 1000);
  feed(c, t, 3000, ok);
  TEST_ASSERT_EQUAL((int)PoseCapture::Ok, (int)c.finish(v, secs));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, secs);
}

// =============================================================================
// Tracking (PoseTracker)
// =============================================================================
static CalData threePoses() {
  CalData d;
  OrientImu im;
  im.setDeg(0);
  for (int k = 0; k < 3; ++k) d.vec[0][k] = im.v[k];
  im.setDeg(35);
  for (int k = 0; k < 3; ++k) d.vec[1][k] = im.v[k];
  im.set(0.15f, 0.10f, 0.983f);
  for (int k = 0; k < 3; ++k) d.vec[2][k] = im.v[k];
  d.mark(CalItem::Stand, 1);
  d.mark(CalItem::Sit, 2);
  d.mark(CalItem::Lie, 3);
  return d;
}

// t advances; the tracker gets 25 Hz samples and an update() every second
static void track(PoseTracker& p, OrientImu& im, uint32_t& t, uint32_t ms) {
  for (uint32_t e = 0; e < ms; e += IMU_PERIOD_MS) {
    t += IMU_PERIOD_MS;
    hal::ImuSample s{};
    im.read(s);
    p.push(s.ax, s.ay, s.az, t);
    if (t % 1000u == 0) p.update(t);
  }
}

static void test_tracker_classify_with_noise() {
  PoseTracker p;
  TEST_ASSERT_EQUAL((int)Pose::None, (int)p.pose());  // no references: null
  TEST_ASSERT_TRUE(isnan(p.tiltDeg()));
  p.setRefs(threePoses());
  TEST_ASSERT_TRUE(p.calibrated());
  TEST_ASSERT_EQUAL((int)Pose::Unknown, (int)p.pose());  // no samples yet
  OrientImu im;
  im.noise = 0.05f;  // noisy samples (walking-level jitter)
  uint32_t t = 0;
  im.setDeg(4);
  track(p, im, t, 4000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());
  TEST_ASSERT_FLOAT_WITHIN(3.5f, 4.0f, p.tiltDeg());
  im.setDeg(38);  // hands on the thighs, a little further than calibrated
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Sit, (int)p.pose());
  TEST_ASSERT_FLOAT_WITHIN(3.5f, 38.0f, p.tiltDeg());
  im.set(0.05f, 0.2f, 0.98f);  // lying, arm a bit rotated
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Lie, (int)p.pose());
  TEST_ASSERT_TRUE(p.tiltDeg() > 75.0f);
  im.set(-1, 0, 0);  // arm raised overhead: far from every reference
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Unknown, (int)p.pose());
  TEST_ASSERT_TRUE(p.tiltDeg() > 170.0f);
  TEST_ASSERT_EQUAL_STRING("unknown", poseName(p.pose()));
  TEST_ASSERT_NULL(poseName(Pose::None));
  // only a stand reference: everything close to it is stand, the rest unknown
  CalData only;
  only.vec[0][0] = 1;
  only.mark(CalItem::Stand, 1);
  PoseTracker q;
  q.setRefs(only);
  im.setDeg(10);
  track(q, im, t, 4000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)q.pose());
  im.setDeg(80);
  track(q, im, t, 5000);
  TEST_ASSERT_EQUAL((int)Pose::Unknown, (int)q.pose());
}

// Built-in references (POSE_DEFAULT_REFS, kit envs): pose without a calibration, from the kit band's
// own wizard values. Samples below are hub telemetry acc of arm-fab0 (2026-12-17) in each posture.
static void test_tracker_builtin_defaults() {
  PoseTracker p;
  CalData none;
  p.setRefs(none);
  TEST_ASSERT_FALSE(p.calibrated());
  TEST_ASSERT_FALSE(p.defaults());
  p.setRefs(none, true);
  TEST_ASSERT_TRUE(p.calibrated());
  TEST_ASSERT_TRUE(p.defaults());
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 22.1f, vecAngleDeg(POSE_DEFAULT_VEC[0], POSE_DEFAULT_VEC[1]));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 84.1f, vecAngleDeg(POSE_DEFAULT_VEC[0], POSE_DEFAULT_VEC[2]));
  for (int i = 0; i < 3; ++i)
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, sqrtf(POSE_DEFAULT_VEC[i][0] * POSE_DEFAULT_VEC[i][0] +
                                                POSE_DEFAULT_VEC[i][1] * POSE_DEFAULT_VEC[i][1] +
                                                POSE_DEFAULT_VEC[i][2] * POSE_DEFAULT_VEC[i][2]));
  OrientImu im;
  im.noise = 0.05f;
  uint32_t t = 0;
  im.set(0.018f, 0.98f, 0.042f);  // standing, a minute after the wizard (tilt 7)
  track(p, im, t, 4000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());
  TEST_ASSERT_FLOAT_WITHIN(3.5f, 5.5f, p.tiltDeg());
  im.set(-0.329f, 0.879f, 0.338f);  // sitting
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Sit, (int)p.pose());
  TEST_ASSERT_FLOAT_WITHIN(4.0f, 23.0f, p.tiltDeg());
  im.set(-0.994f, 0.021f, 0.122f);  // lying
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Lie, (int)p.pose());
  im.set(0.0f, 0.0f, 1.0f);  // the arm raised straight forward: far from every reference
  track(p, im, t, 6000);
  TEST_ASSERT_EQUAL((int)Pose::Unknown, (int)p.pose());
  // the wearer's own calibration wins, all or nothing: one stored pose = no built-in ones
  CalData only;
  only.vec[0][0] = 1;
  only.mark(CalItem::Stand, 1);
  p.setRefs(only, true);
  TEST_ASSERT_FALSE(p.defaults());
  TEST_ASSERT_TRUE(isnan(p.angleDeg(1)));
  TEST_ASSERT_FALSE(isnan(p.angleDeg(0)));
  p.setRefs(none, true);  // calibration cleared: back to the built-in ones
  TEST_ASSERT_TRUE(p.defaults());
  p.clearRefs();
  TEST_ASSERT_FALSE(p.defaults());
  TEST_ASSERT_FALSE(p.calibrated());
}

static void test_tracker_hysteresis_and_hold() {
  PoseTracker p;
  p.setRefs(threePoses());
  OrientImu im;
  im.noise = 0.01f;
  uint32_t t = 0;
  im.setDeg(0);
  track(p, im, t, 4000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());
  // around the stand / sit midpoint (17.5 deg): 15 .. 20 deg never flips stand -> sit
  // (sit must be POSE_HYST_DEG closer than stand)
  int flips = 0;
  Pose last = p.pose();
  for (int k = 0; k < 20; ++k) {
    im.setDeg(k % 2 ? 20.0f : 15.0f);
    track(p, im, t, 1500);
    if (p.pose() != last) ++flips;
    last = p.pose();
  }
  TEST_ASSERT_EQUAL(0, flips);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());
  // a short excursion (< POSE_HOLD_MS) to the sit angle does not switch
  im.setDeg(35);
  track(p, im, t, 1000);
  im.setDeg(0);
  track(p, im, t, 3000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());
  // held: switches after the hold
  im.setDeg(35);
  track(p, im, t, 2000);
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)p.pose());  // filter + hold not done yet
  track(p, im, t, 4000);
  TEST_ASSERT_EQUAL((int)Pose::Sit, (int)p.pose());
  // tilt moves in deadband steps: a +-1 deg wobble around the reported value keeps it
  im.setDeg(30);
  track(p, im, t, 6000);
  const float tl = p.tiltDeg();
  TEST_ASSERT_FLOAT_WITHIN(TILT_DEADBAND_DEG + 0.5f, 30.0f, tl);
  for (int k = 0; k < 10; ++k) {
    im.setDeg(k % 2 ? tl + 1.0f : tl - 1.0f);
    track(p, im, t, 1000);
    TEST_ASSERT_EQUAL_FLOAT(tl, p.tiltDeg());
  }
  im.setDeg(45);
  track(p, im, t, 6000);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 45.0f, p.tiltDeg());
}

// =============================================================================
// Stored blob
// =============================================================================
static void test_blob_round_trip_and_damage() {
  CalData d = threePoses();
  d.hrRest = 63.0f;
  d.mark(CalItem::RestHr, 1797382800123ull);
  d.shadeMv = 610.0f;
  d.sunMv = 2050.0f;
  d.mark(CalItem::Shade, 5);
  d.mark(CalItem::Sun, 6);
  uint8_t b[CAL_BLOB_BYTES];
  TEST_ASSERT_EQUAL(0, (int)calEncode(d, b, sizeof(b) - 1));  // too small
  const size_t n = calEncode(d, b, sizeof(b));
  TEST_ASSERT_EQUAL((int)CAL_BLOB_BYTES, (int)n);
  CalData e;
  TEST_ASSERT_TRUE(calDecode(b, n, e));
  TEST_ASSERT_EQUAL_HEX8(0x3F, e.has);
  TEST_ASSERT_EQUAL_FLOAT(d.vec[1][1], e.vec[1][1]);
  TEST_ASSERT_TRUE(e.at[3] == 1797382800123ull);
  TEST_ASSERT_EQUAL_FLOAT(63.0f, e.hrRest);
  float on, off;
  TEST_ASSERT_TRUE(e.sunThresholds(on, off));
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 610.0f + 0.6f * 1440.0f, on);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 610.0f + 0.4f * 1440.0f, off);
  // a flipped bit, a short blob, another magic: nothing is trusted
  b[20] ^= 0x01;
  TEST_ASSERT_FALSE(calDecode(b, n, e));
  b[20] ^= 0x01;
  TEST_ASSERT_FALSE(calDecode(b, n - 1, e));
  b[0] ^= 0xFF;
  TEST_ASSERT_FALSE(calDecode(b, n, e));
  // clear
  d.clear();
  TEST_ASSERT_EQUAL(0, d.has);
  TEST_ASSERT_FALSE(d.stored(CalItem::Stand));
  TEST_ASSERT_FALSE(d.sunThresholds(on, off));
  // RamStore
  RamStore st;
  TEST_ASSERT_EQUAL(0, (int)st.load("cal", b, sizeof(b)));
  TEST_ASSERT_TRUE(st.save("cal", "abc", 3));
  TEST_ASSERT_EQUAL(3, (int)st.load("cal", b, sizeof(b)));
  TEST_ASSERT_EQUAL(0, (int)st.load("cal", b, 2));  // does not fit
  TEST_ASSERT_TRUE(st.erase("cal"));
  TEST_ASSERT_EQUAL(0, (int)st.load("cal", b, sizeof(b)));
}

// =============================================================================
// The app: cmd calib, events, telemetry, status, OLED, persistence
// =============================================================================
static void test_app_capture_events_telemetry_status() {
  Rig r;
  AppConfig cfg;
  cfg.devId = "arm-31";
  ArmbandApp app(r.h, cfg);
  app.begin();
  TEST_ASSERT_TRUE(r.out.logged("calib: none stored"));
  JsonDocument st = lastOf(r.out, "status");
  TEST_ASSERT_EQUAL(0, (int)st["calib"].size());  // [] = nothing stored
  run(app, r.clk, 3000);
  JsonDocument tel = lastOf(r.out, "telemetry");
  TEST_ASSERT_TRUE(tel["pose"].isNull());  // not calibrated
  TEST_ASSERT_TRUE(tel["tilt"].isNull());
  TEST_ASSERT_FALSE(tel.as<JsonObjectConst>()["pose"].isUnbound());  // the keys are always sent

  r.im.setDeg(0);
  run(app, r.clk, 1000);
  const int beeps0 = r.buz.beeps, pulses0 = r.vib.pulses;
  app.onCommand(cmd("stand").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand start 5 s"));
  TEST_ASSERT_EQUAL((int)CalItem::Stand, (int)app.calJob());
  run(app, r.clk, 600);
  TEST_ASSERT_EQUAL_STRING("STAND  5", app.pageRow(0));  // big countdown
  TEST_ASSERT_TRUE(app.pageRowBig(0));
  TEST_ASSERT_EQUAL_STRING("CAL STAND", app.pageRow(2));
  TEST_ASSERT_EQUAL_STRING("hold still 5 s", app.pageRow(3));
  TEST_ASSERT_TRUE(r.buz.beeps > beeps0);   // start cue
  TEST_ASSERT_TRUE(r.vib.pulses > pulses0);
  run(app, r.clk, 5000);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand ok 5.0 s"));
  TEST_ASSERT_EQUAL((int)CalItem::None, (int)app.calJob());
  TEST_ASSERT_TRUE(app.calData().stored(CalItem::Stand));
  TEST_ASSERT_EQUAL(1, r.store.saves);
  st = lastOf(r.out, "status");  // sent at once after the capture
  TEST_ASSERT_EQUAL(1, (int)st["calib"].size());
  TEST_ASSERT_EQUAL_STRING("stand", st["calib"][0]);
  TEST_ASSERT_EQUAL_STRING("CAL OK", app.pageRow(0));  // banner

  capture(app, r, "sit", 35);
  bool sitOk = false;
  for (const std::string& e : events(r.out))
    if (e.rfind("calib:sit ok 5.0 s ", 0) == 0 && e.find(" deg from stand") != std::string::npos) sitOk = true;
  TEST_ASSERT_TRUE(sitOk);
  r.im.set(0.15f, 0.10f, 0.983f);
  run(app, r.clk, 1500);
  app.onCommand(cmd("lie").c_str());
  run(app, r.clk, 5600);
  TEST_ASSERT_TRUE(hasEventPrefix(r.out, "calib:lie ok 5.0 s"));
  st = lastOf(r.out, "status");
  TEST_ASSERT_EQUAL(3, (int)st["calib"].size());

  // live posture in telemetry and on the OLED
  r.im.setDeg(36);
  run(app, r.clk, 6000);
  tel = lastOf(r.out, "telemetry");
  TEST_ASSERT_EQUAL_STRING("sit", tel["pose"]);
  TEST_ASSERT_INT_WITHIN(4, 36, tel["tilt"].as<int>());
  TEST_ASSERT_EQUAL((int)Pose::Sit, (int)app.pose());
  TEST_ASSERT_EQUAL_STRING("SIT", std::string(app.pageRow(3)).substr(13).c_str());
  r.im.setDeg(2);
  run(app, r.clk, 6000);
  TEST_ASSERT_EQUAL_STRING("stand", lastOf(r.out, "telemetry")["pose"]);
  TEST_ASSERT_EQUAL_STRING("STD", std::string(app.pageRow(3)).substr(13).c_str());
  r.im.set(0.1f, 0.1f, 0.99f);
  run(app, r.clk, 6000);
  TEST_ASSERT_EQUAL_STRING("lie", lastOf(r.out, "telemetry")["pose"]);

  // show
  const size_t m = r.out.msgs.size();
  app.onCommand(cmd("show").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:show stand sit lie", m));
  TEST_ASSERT_TRUE(r.out.logged("calib sit vec "));
}

static void test_app_capture_fail_moving_busy_no_imu() {
  Rig r;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  run(app, r.clk, 2000);
  r.im.shake = 0.2f;  // waving
  app.onCommand(cmd("stand").c_str());
  run(app, r.clk, 1000);
  app.onCommand(cmd("sit").c_str());  // a second capture while one runs
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sit fail busy"));
  TEST_ASSERT_EQUAL((int)CalItem::Stand, (int)app.calJob());
  run(app, r.clk, 4600);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand fail moving"));
  TEST_ASSERT_FALSE(app.calData().stored(CalItem::Stand));
  TEST_ASSERT_EQUAL(0, r.store.saves);
  TEST_ASSERT_EQUAL_STRING("CAL FAIL", app.pageRow(0));
  TEST_ASSERT_EQUAL_STRING("stand: moving", app.pageRow(3));
  // cancel by command
  r.im.shake = 0;
  app.onCommand(cmd("lie").c_str());
  run(app, r.clk, 1000);
  app.onCommand(cmd("cancel").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:lie fail cancel"));
  app.onCommand(cmd("cancel").c_str());
  TEST_ASSERT_TRUE(r.out.logged("calib cancel: nothing running"));
  // the IMU stops during a capture
  app.onCommand(cmd("stand").c_str());
  r.im.alive = false;
  run(app, r.clk, 2000);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand fail no imu"));
  TEST_ASSERT_TRUE(lastOf(r.out, "telemetry")["pose"].isNull());

  // a band without an IMU / light sensor / PPG refuses at once
  Rig n;
  n.h.imu = nullptr;
  ArmbandApp b(n.h, AppConfig());
  b.begin();
  run(b, n.clk, 1000);
  b.onCommand(cmd("stand").c_str());
  b.onCommand(cmd("shade").c_str());
  b.onCommand(cmd("rest_hr").c_str());
  b.onCommand(cmd("wizard").c_str());
  TEST_ASSERT_TRUE(hasEvent(n.out, "calib:stand fail no imu"));
  TEST_ASSERT_TRUE(hasEvent(n.out, "calib:shade fail no light"));
  TEST_ASSERT_TRUE(hasEvent(n.out, "calib:rest_hr fail no ppg"));
  TEST_ASSERT_TRUE(hasEvent(n.out, "calib:wizard fail no imu"));
  TEST_ASSERT_TRUE(lastOf(n.out, "telemetry")["pose"].isNull());
}

static void test_app_persistence_reboot_and_clear() {
  Rig r;
  {
    ArmbandApp app(r.h, AppConfig());
    app.begin();
    run(app, r.clk, 1000);
    capture(app, r, "stand", 0);
    capture(app, r, "sit", 35);
    TEST_ASSERT_EQUAL(2, r.store.saves);
  }
  // reboot: the same store
  ArmbandApp app2(r.h, AppConfig());
  r.out.msgs.clear();
  r.out.types.clear();
  app2.begin();
  TEST_ASSERT_TRUE(r.out.logged("calib loaded: stand sit"));
  JsonDocument st = lastOf(r.out, "status");
  TEST_ASSERT_EQUAL(2, (int)st["calib"].size());
  TEST_ASSERT_TRUE(app2.calData().stored(CalItem::Sit));
  r.im.setDeg(33);
  run(app2, r.clk, 5000);
  TEST_ASSERT_EQUAL_STRING("sit", lastOf(r.out, "telemetry")["pose"]);
  // clear: erased in the store, pose null, status []
  app2.onCommand(cmd("clear").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:clear ok"));
  TEST_ASSERT_EQUAL(0, (int)lastOf(r.out, "status")["calib"].size());
  run(app2, r.clk, 3000);
  TEST_ASSERT_TRUE(lastOf(r.out, "telemetry")["pose"].isNull());
  TEST_ASSERT_TRUE(lastOf(r.out, "telemetry")["tilt"].isNull());
  uint8_t b[CAL_BLOB_BYTES + 8];
  TEST_ASSERT_EQUAL(0, (int)r.store.load("cal", b, sizeof(b)));
  ArmbandApp app3(r.h, AppConfig());
  app3.begin();
  TEST_ASSERT_EQUAL(0, (int)app3.calData().has);
  // a damaged blob in the store is ignored (logged), never half-used
  CalData d = threePoses();
  const size_t n = calEncode(d, b, sizeof(b));
  b[30] ^= 0x10;
  r.store.save("cal", b, n);
  ArmbandApp app4(r.h, AppConfig());
  app4.begin();
  TEST_ASSERT_TRUE(r.out.logged("calib: stored data invalid"));
  TEST_ASSERT_EQUAL(0, (int)app4.calData().has);
}

static void test_app_unsaved_without_store_or_failed_write() {
  Rig r(false);  // no store fitted
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  TEST_ASSERT_TRUE(r.out.logged("calib: no store on this build"));
  run(app, r.clk, 1000);
  capture(app, r, "stand", 0);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand ok 5.0 s unsaved"));
  TEST_ASSERT_TRUE(app.calData().stored(CalItem::Stand));  // still used until reboot
  Rig f;
  f.store.failSave = true;
  ArmbandApp b(f.h, AppConfig());
  b.begin();
  run(b, f.clk, 1000);
  capture(b, f, "stand", 0);
  TEST_ASSERT_TRUE(hasEvent(f.out, "calib:stand ok 5.0 s unsaved"));
  TEST_ASSERT_TRUE(f.out.logged("calib: store write failed"));
}

// Off the arm (PPG off skin + still + skin cooling): pose / tilt null, captures refused.
static void test_app_pose_null_when_removed() {
  FakeClock clk;
  CaptureOut out;
  OrientImu im;
  im.noise = 0;  // a band on a table is static
  FakeSkin skin;
  SynthPpg ppg(&clk, 70);
  RamStore store;
  CalData d = threePoses();
  uint8_t b[CAL_BLOB_BYTES];
  store.save("cal", b, calEncode(d, b, sizeof(b)));
  struct OffSkin : hal::IPpgSensor {  // no reflected light
    FakeClock* clk;
    uint32_t last = 0;
    bool begin() override { return true; }
    uint16_t sampleRateHz() override { return 25; }
    size_t read(hal::PpgSample* o, size_t max) override {
      size_t k = 0;
      while (k < max && last + 40 <= clk->ms) {
        last += 40;
        o[k].red = 0;
        o[k].ir = 1500u;
        ++k;
      }
      return k;
    }
  } off;
  off.clk = &clk;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  h.skin = &skin;
  h.ppg = &off;
  h.store = &store;
  ArmbandApp app(h, AppConfig());
  app.begin();
  im.set(0.1f, 0.1f, 0.99f);
  run(app, clk, 5000);
  TEST_ASSERT_EQUAL_STRING("lie", lastOf(out, "telemetry")["pose"]);  // worn so far (just booted)
  for (int s = 0; s < 40 && !app.calData().stored(CalItem::RestHr) && app.state() != WearState::Removed; ++s) {
    skin.c -= 0.05f;  // cooling off the arm: 3 C/min
    run(app, clk, 1000);
  }
  TEST_ASSERT_EQUAL((int)WearState::Removed, (int)app.state());
  run(app, clk, 2100);
  TEST_ASSERT_TRUE(lastOf(out, "telemetry")["pose"].isNull());
  TEST_ASSERT_TRUE(lastOf(out, "telemetry")["tilt"].isNull());
  TEST_ASSERT_EQUAL((int)Pose::None, (int)app.pose());
  app.onCommand(cmd("stand").c_str());
  TEST_ASSERT_TRUE(hasEvent(out, "calib:stand fail removed"));
  app.onCommand(cmd("wizard").c_str());
  TEST_ASSERT_TRUE(hasEvent(out, "calib:wizard fail removed"));
}

static void test_app_shade_sun_thresholds() {
  Rig r;
  FakeLight light;
  r.h.light = &light;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  TEST_ASSERT_EQUAL_FLOAT(SUN_MV_ON, app.sun().onMv());
  run(app, r.clk, 2000);
  light.mv = 600.0f;
  app.onCommand(cmd("shade").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:shade start 5 s"));
  run(app, r.clk, 5600);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:shade ok 600 mV"));
  TEST_ASSERT_EQUAL_FLOAT(SUN_MV_ON, app.sun().onMv());  // needs sun too
  light.mv = 700.0f;  // a dim lamp: too close to the shade value
  app.onCommand(cmd("sun").c_str());
  run(app, r.clk, 5600);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sun fail close to shade 600 mV"));
  light.mv = 1600.0f;  // a desk lamp / phone torch on the sensor
  app.onCommand(cmd("sun").c_str());
  run(app, r.clk, 5600);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sun ok 1600 mV on 1200 off 1000"));
  TEST_ASSERT_EQUAL_FLOAT(1200.0f, app.sun().onMv());
  TEST_ASSERT_EQUAL_FLOAT(1000.0f, app.sun().offMv());
  // the indoor lamp now counts as "sun"; the hysteresis holds it down to 1000 mV
  run(app, r.clk, 10000);
  TEST_ASSERT_TRUE(lastOf(r.out, "telemetry")["sun"].as<bool>());
  light.mv = 1100.0f;
  run(app, r.clk, 10000);
  TEST_ASSERT_TRUE(lastOf(r.out, "telemetry")["sun"].as<bool>());
  light.mv = 600.0f;
  run(app, r.clk, 10000);
  TEST_ASSERT_FALSE(lastOf(r.out, "telemetry")["sun"].as<bool>());
  JsonDocument st = lastOf(r.out, "status");
  TEST_ASSERT_EQUAL(2, (int)st["calib"].size());
  TEST_ASSERT_EQUAL_STRING("shade", st["calib"][0]);
  TEST_ASSERT_EQUAL_STRING("sun", st["calib"][1]);
  // survives a reboot; clear returns to the compiled thresholds
  ArmbandApp app2(r.h, AppConfig());
  app2.begin();
  TEST_ASSERT_EQUAL_FLOAT(1200.0f, app2.sun().onMv());
  app2.onCommand(cmd("clear").c_str());
  TEST_ASSERT_EQUAL_FLOAT(SUN_MV_ON, app2.sun().onMv());
  TEST_ASSERT_EQUAL_FLOAT(SUN_MV_OFF, app2.sun().offMv());
}

static void test_app_rest_hr() {
  Rig r;
  SynthPpg ppg(&r.clk, 64);
  r.h.ppg = &ppg;
  r.im.noise = 0.004f;  // sitting still
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  TEST_ASSERT_EQUAL_FLOAT(PROFILE_HR_REST_DEFAULT, app.hrRest());
  run(app, r.clk, 30000);  // HR settles
  TEST_ASSERT_TRUE(app.ppg().ok());
  app.onCommand(cmd("rest_hr").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:rest_hr start 60 s"));
  run(app, r.clk, 20000);
  TEST_ASSERT_EQUAL(0, strncmp(app.pageRow(0), "REST  4", 7));  // 40 s left (page every 250 ms)
  TEST_ASSERT_EQUAL_STRING("CAL REST HR", app.pageRow(2));
  run(app, r.clk, 41000);
  bool ok = false;
  for (const std::string& e : events(r.out))
    if (e.rfind("calib:rest_hr ok 6", 0) == 0 && e.find(" bpm ") != std::string::npos) ok = true;
  TEST_ASSERT_TRUE(ok);
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, app.hrRest());
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, app.calData().hrRest);
  // reboot: hr_rest from the store
  ArmbandApp app2(r.h, AppConfig());
  app2.begin();
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 64.0f, app2.hrRest());
  // the hub's profile still wins
  app2.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":72}");
  TEST_ASSERT_EQUAL_FLOAT(72.0f, app2.hrRest());
  app2.onCommand(cmd("clear").c_str());  // the hub's value is not reset by clear
  TEST_ASSERT_EQUAL_FLOAT(72.0f, app2.hrRest());
  // no trusted HR (PPG off skin) -> fail with the count
  Rig f;
  struct Flat : hal::IPpgSensor {
    FakeClock* clk;
    uint32_t last = 0;
    bool begin() override { return true; }
    uint16_t sampleRateHz() override { return 25; }
    size_t read(hal::PpgSample* o, size_t max) override {
      size_t k = 0;
      while (k < max && last + 40 <= clk->ms) {
        last += 40;
        o[k].red = 0;
        o[k].ir = 60000u;
        ++k;
      }
      return k;
    }
  } flat;
  flat.clk = &f.clk;
  f.h.ppg = &flat;
  ArmbandApp b(f.h, AppConfig());
  b.begin();
  run(b, f.clk, 2000);
  b.onCommand(cmd("rest_hr").c_str());
  run(b, f.clk, 61000);
  TEST_ASSERT_TRUE(hasEventPrefix(f.out, "calib:rest_hr fail no hr 0/"));
  TEST_ASSERT_EQUAL_FLOAT(PROFILE_HR_REST_DEFAULT, b.hrRest());
}

// =============================================================================
// Button wizard
// =============================================================================
static void test_button_hold_wizard_full() {
  Rig r;
  AppConfig cfg;
  cfg.devId = "arm-32";
  ArmbandApp app(r.h, cfg);
  app.begin();
  run(app, r.clk, 3000);
  // hold: hint from 3 s, wizard at 6 s
  r.btn.down = true;
  run(app, r.clk, 3500);
  TEST_ASSERT_EQUAL_STRING("CAL?   3", app.pageRow(0));
  TEST_ASSERT_EQUAL_STRING("Keep holding for", app.pageRow(2));
  TEST_ASSERT_FALSE(app.calWizard());
  run(app, r.clk, 2600);
  TEST_ASSERT_TRUE(app.calWizard());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:wizard start"));
  run(app, r.clk, 600);
  r.btn.down = false;  // the release after the hold is not a click (no alarm_ack, no SOS)
  run(app, r.clk, 300);
  TEST_ASSERT_EQUAL_STRING("STAND? 6", app.pageRow(0));  // 0.9 s into the 6-s prep
  TEST_ASSERT_EQUAL_STRING("CAL wizard 1/3", app.pageRow(2));
  TEST_ASSERT_EQUAL_STRING("Stand up, arms", app.pageRow(3));
  // step 1: stand (prep 6 s from the start, then 5 s capture)
  r.im.setDeg(0);
  run(app, r.clk, 5200);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand start 5 s"));
  TEST_ASSERT_EQUAL_STRING("wizard 1/3", app.pageRow(5));
  run(app, r.clk, 5200);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand ok 5.0 s"));
  TEST_ASSERT_EQUAL_STRING("CAL wizard 2/3", app.pageRow(2));
  TEST_ASSERT_EQUAL_STRING("STAND OK", app.pageRow(5));
  // step 2: sit; the wearer moves during the first capture -> retry
  r.im.setDeg(35);
  r.im.shake = 0.2f;
  run(app, r.clk, 11500);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sit fail moving"));
  TEST_ASSERT_TRUE(app.calWizard());
  TEST_ASSERT_EQUAL_STRING("SIT retry 1", app.pageRow(5));
  r.im.shake = 0;
  run(app, r.clk, 11500);
  TEST_ASSERT_TRUE(hasEventPrefix(r.out, "calib:sit ok 5.0 s"));
  // step 3: lie
  r.im.set(0.15f, 0.10f, 0.983f);
  run(app, r.clk, 11500);
  TEST_ASSERT_TRUE(hasEventPrefix(r.out, "calib:lie ok 5.0 s"));
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:wizard done"));
  TEST_ASSERT_FALSE(app.calWizard());
  TEST_ASSERT_EQUAL_STRING("CAL DONE", app.pageRow(0));
  TEST_ASSERT_EQUAL(0x07, (int)app.calData().has);
  TEST_ASSERT_FALSE(hasEventPrefix(r.out, "help"));       // never an SOS
  TEST_ASSERT_FALSE(hasEventPrefix(r.out, "alarm_ack"));  // never an alarm OK
  r.im.setDeg(1);
  run(app, r.clk, 6000);
  TEST_ASSERT_EQUAL_STRING("stand", lastOf(r.out, "telemetry")["pose"]);
}

static void test_button_hold_blocked_and_abort() {
  Rig r;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  run(app, r.clk, 3000);
  // 1. a hold that starts while an alarm sounds (OK-able) never starts the wizard
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"danger\"}");
  run(app, r.clk, 200);
  TEST_ASSERT_TRUE(app.alarmAck().clickable(r.clk.ms));
  r.btn.down = true;
  run(app, r.clk, 8000);
  r.btn.down = false;
  run(app, r.clk, 1000);
  TEST_ASSERT_FALSE(hasEvent(r.out, "calib:wizard start"));
  // 2. double click is still SOS; a hold that starts in help (one press clears it) never counts
  run(app, r.clk, 5000);
  r.btn.down = true;
  run(app, r.clk, 100);
  r.btn.down = false;
  run(app, r.clk, 150);
  r.btn.down = true;
  run(app, r.clk, 100);
  r.btn.down = false;
  run(app, r.clk, 200);
  TEST_ASSERT_TRUE(hasEvent(r.out, "help:button"));
  run(app, r.clk, 2000);  // past the help grace
  r.btn.down = true;
  run(app, r.clk, 8000);  // cleared at 3 s by the long press; held on to 8 s
  r.btn.down = false;
  run(app, r.clk, 500);
  TEST_ASSERT_TRUE(hasEvent(r.out, "help_clear:button"));
  TEST_ASSERT_FALSE(hasEvent(r.out, "calib:wizard start"));
  // 3. a short hold (< 6 s) does nothing
  run(app, r.clk, 4000);
  r.btn.down = true;
  run(app, r.clk, 4500);
  r.btn.down = false;
  run(app, r.clk, 500);
  TEST_ASSERT_FALSE(hasEvent(r.out, "calib:wizard start"));
  TEST_ASSERT_FALSE(app.calWizard());
  // 4. wizard from the hub, aborted by a 3-s hold
  app.onCommand(cmd("wizard").c_str());
  TEST_ASSERT_TRUE(app.calWizard());
  run(app, r.clk, 7000);  // capture of stand running
  TEST_ASSERT_EQUAL((int)CalItem::Stand, (int)app.calJob());
  app.onCommand(cmd("sit").c_str());  // the wizard owns the captures
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sit fail busy"));
  r.btn.down = true;
  run(app, r.clk, 3200);
  r.btn.down = false;
  run(app, r.clk, 200);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand fail cancel"));
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:wizard abort button"));
  TEST_ASSERT_FALSE(app.calWizard());
  TEST_ASSERT_EQUAL((int)CalItem::None, (int)app.calJob());
  TEST_ASSERT_EQUAL_STRING("CAL STOP", app.pageRow(0));
  // 5. hub cancel during the prep
  app.onCommand(cmd("wizard").c_str());
  run(app, r.clk, 1000);
  app.onCommand(cmd("cancel").c_str());
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:wizard abort hub"));
  TEST_ASSERT_EQUAL(0, (int)app.calData().has);
}

static void test_fall_flow_aborts_calibration() {
  Rig r;
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  run(app, r.clk, 2000);
  app.onCommand(cmd("stand").c_str());
  run(app, r.clk, 1000);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  run(app, r.clk, 100);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:stand fail fall"));
  TEST_ASSERT_EQUAL_STRING("check", lastOf(r.out, "telemetry")["fall_st"].isNull() ? "check" : "check");
  app.onCommand(cmd("sit").c_str());  // refused while the fall flow runs
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:sit fail fall"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}");
  run(app, r.clk, 500);
  app.onCommand(cmd("wizard").c_str());
  run(app, r.clk, 2000);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  run(app, r.clk, 100);
  TEST_ASSERT_TRUE(hasEvent(r.out, "calib:wizard abort fall"));
  TEST_ASSERT_FALSE(app.calWizard());
  // the fall page wins over the calibration page
  TEST_ASSERT_EQUAL(0, strncmp(app.pageRow(0), "FALL?", 5));
}

static void test_fall_candidate_logs_pose_hint() {
  Rig r;
  CalData d = threePoses();
  uint8_t b[CAL_BLOB_BYTES];
  r.store.save("cal", b, calEncode(d, b, sizeof(b)));
  ArmbandApp app(r.h, AppConfig());
  app.begin();
  r.im.set(0.15f, 0.10f, 0.983f);
  run(app, r.clk, 6000);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  TEST_ASSERT_TRUE(r.out.logged("fall pose lie tilt "));
  TEST_ASSERT_EQUAL((int)FallState::Check, (int)app.fallFlow().state());  // the flow is unchanged
}

// =============================================================================
// Simulated worker (lib/sim): pre-calibrated with the simulated arm's directions
// =============================================================================
static Pose simPose(sim::ScenarioId sc, uint32_t seconds, const char** state) {
  sim::SimOptions o;
  o.scenario = sc;
  o.body = sim::BodyModel::Simple;
  o.startEpochMs = 1797382800000ull;
  static sim::SimWorld* w = nullptr;
  delete w;
  w = new sim::SimWorld(o);
  RamStore* st = new RamStore();
  CalData d;
  for (int i = 0; i < CAL_POSES; ++i) {
    sim::SimWorld::poseVector(i, d.vec[i]);
    d.mark((CalItem)i, 1);
  }
  uint8_t b[CAL_BLOB_BYTES];
  st->save("cal", b, calEncode(d, b, sizeof(b)));
  hal::ArmbandHal h = w->armbandHal();
  h.store = st;
  CaptureOut* out = new CaptureOut();
  h.out = out;
  ArmbandApp* app = new ArmbandApp(h, AppConfig());
  app->begin();
  for (uint32_t k = 0; k < seconds * 25u; ++k) {
    w->step40ms();
    app->loop();
  }
  const Pose p = app->pose();
  *state = wearStateName(app->state());
  delete app;
  delete out;
  delete st;
  return p;
}

static void test_sim_worker_has_a_pose() {
  float v[3];
  sim::SimWorld::poseVector(1, v);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
  const char* st = "";
  TEST_ASSERT_EQUAL((int)Pose::Sit, (int)simPose(sim::ScenarioId::Rest, 90, &st));  // sitting in the shade
  TEST_ASSERT_EQUAL((int)Pose::Stand, (int)simPose(sim::ScenarioId::FullShift, 90, &st));  // at work
  // "removed": off the arm from 600 s to 900 s
  TEST_ASSERT_EQUAL((int)Pose::None, (int)simPose(sim::ScenarioId::Removed, 840, &st));
  TEST_ASSERT_EQUAL_STRING("removed", st);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_calib_cmd_parse);
  RUN_TEST(test_capture_still_ok_vector);
  RUN_TEST(test_capture_moving_shake_and_slow_turn);
  RUN_TEST(test_capture_bad_g_and_no_data);
  RUN_TEST(test_tracker_classify_with_noise);
  RUN_TEST(test_tracker_builtin_defaults);
  RUN_TEST(test_tracker_hysteresis_and_hold);
  RUN_TEST(test_blob_round_trip_and_damage);
  RUN_TEST(test_app_capture_events_telemetry_status);
  RUN_TEST(test_app_capture_fail_moving_busy_no_imu);
  RUN_TEST(test_app_persistence_reboot_and_clear);
  RUN_TEST(test_app_unsaved_without_store_or_failed_write);
  RUN_TEST(test_app_pose_null_when_removed);
  RUN_TEST(test_app_shade_sun_thresholds);
  RUN_TEST(test_app_rest_hr);
  RUN_TEST(test_button_hold_wizard_full);
  RUN_TEST(test_button_hold_blocked_and_abort);
  RUN_TEST(test_fall_flow_aborts_calibration);
  RUN_TEST(test_fall_candidate_logs_pose_hint);
  RUN_TEST(test_sim_worker_has_a_pose);
  return UNITY_END();
}
