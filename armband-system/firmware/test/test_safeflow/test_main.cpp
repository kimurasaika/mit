// test_safeflow - the teammate's SafeFlow task detector and sensor check as wired
// for the upper-arm band (lib/core/safeflow_monitor.h), and the telemetry fields.
//
// Movement traces are synthetic, in the upper-arm frame: x along the humerus,
// y forward, z lateral; arm angle th from hanging, sensor 0.15 m from the
// shoulder (tangential L th'' and centripetal L th'^2 added), body vertical
// acceleration "bounce". LIS3DH as configured: 12-bit high resolution at +-8 g
// = 4 mg per digit, white noise per axis (1.5 mg unless a test says otherwise).
#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <random>

#include "core.h"  // whole lib/core (and lib/hal) for the dependency finder
#include "safeflow_monitor.h"

using namespace core;

void setUp() {}
void tearDown() {}

namespace {

const float PI_F = 3.14159265f, ARM_L = 0.15f, G_MS2 = 9.81f;
std::mt19937 g_rng(7);

float gauss(float sd) {
  std::normal_distribution<float> d(0.f, sd);
  return d(g_rng);
}
float quant(float g, float lsb) { return lsb * roundf(g / lsb); }

typedef float (*AngleFn)(float t);   // arm angle (rad) from hanging
typedef float (*BounceFn)(float t);  // body vertical acceleration (g)

struct Trace {
  AngleFn th;
  BounceFn bounce;
};

// One 25 Hz sample of the trace at time t.
void sampleAt(const Trace& tr, float t, float noiseG, float out[3]) {
  const float h = 1e-3f;
  const float a = tr.th(t - h), b = tr.th(t), c = tr.th(t + h);
  const float thd = (c - a) / (2 * h), thdd = (c - 2 * b + a) / (h * h);
  const float bo = tr.bounce ? tr.bounce(t) : 0.f;
  const float f[3] = {(1 + bo) * cosf(b) - ARM_L * thd * thd / G_MS2, (1 + bo) * sinf(b) + ARM_L * thdd / G_MS2,
                      0.03f * bo};
  for (int i = 0; i < 3; ++i) out[i] = quant(f[i] + gauss(noiseG), 0.004f);
}

float zero(float) { return 0.f; }
float seated(float t) { return 0.6f + 0.04f * sinf(2 * PI_F * 0.5f * t); }
float walkTh(float t) { return 0.30f * sinf(2 * PI_F * 0.9f * t); }
float walkBo(float t) { return 0.25f * sinf(2 * PI_F * 1.8f * t); }
float briskTh(float t) { return 0.45f * sinf(2 * PI_F * 1.0f * t); }
float briskBo(float t) { return 0.40f * sinf(2 * PI_F * 2.0f * t); }
float jogTh(float t) { return 0.3f + 0.60f * sinf(2 * PI_F * 1.4f * t); }
float jogBo(float t) { return 1.2f * fabsf(sinf(2 * PI_F * 1.4f * t)) - 0.76f; }
// overhead reach with a straight back: up 150 deg in 1 s, hold 3 s, down 1 s, 1 s down
float reachTh(float t) {
  const float ph = fmodf(t, 6.f), up = 2.6f;
  if (ph < 1) return up * 0.5f * (1 - cosf(PI_F * ph));
  if (ph < 4) return up;
  if (ph < 5) return up * 0.5f * (1 + cosf(PI_F * (ph - 4)));
  return 0;
}
// repetitive arm work while standing (hammering)
float hammerTh(float t) { return 0.9f + 0.25f * sinf(2 * PI_F * 2.0f * t); }
float hammerBo(float t) { return 0.10f * sinf(2 * PI_F * 2.0f * t); }

struct TaskCount {
  int still, walking, fast, null_, treeBending, windows;
};

TaskCount runTask(const Trace& tr, float secs) {
  SafeflowMonitor m;
  TaskCount c = {0, 0, 0, 0, 0, 0};
  const int n = (int)(secs * 25);
  for (int i = 0; i < n; ++i) {
    float a[3];
    sampleAt(tr, i / 25.f, 0.0015f, a);
    m.pushImu(a[0], a[1], a[2], 1.0f);
    if (i >= 100 && (i - 99) % 50 == 0) {  // the detector decides every 50 samples after the first 100
      ++c.windows;
      const char* s = m.taskName();
      if (!s)
        ++c.null_;
      else if (!strcmp(s, "still"))
        ++c.still;
      else if (!strcmp(s, "walking"))
        ++c.walking;
      else if (!strcmp(s, "fast"))
        ++c.fast;
      else
        TEST_FAIL_MESSAGE("unexpected task name");
    }
  }
  return c;
}

void report(const char* name, const TaskCount& c) {
  char msg[160];
  snprintf(msg, sizeof(msg), "%s: still %d walking %d fast %d null %d of %d windows", name, c.still, c.walking,
           c.fast, c.null_, c.windows);
  TEST_MESSAGE(msg);
}

}  // namespace

static void test_task_null_for_first_4_s() {
  SafeflowMonitor m;
  for (int i = 0; i < 99; ++i) {
    m.pushImu(0, 0, 1, 1.0f);
    TEST_ASSERT_NULL(m.taskName());
  }
  m.pushImu(0, 0, 1, 1.0f);  // 100th sample: first window
  TEST_ASSERT_EQUAL_STRING("still", m.taskName());
  m.resetTask();
  TEST_ASSERT_NULL(m.taskName());
}

static void test_task_locomotion_on_upper_arm() {
  const Trace still = {zero, nullptr}, sit = {seated, nullptr}, walk = {walkTh, walkBo}, brisk = {briskTh, briskBo},
              jog = {jogTh, jogBo};
  TaskCount c = runTask(still, 120);
  report("standing still", c);
  TEST_ASSERT_TRUE(c.still >= c.windows * 95 / 100);
  c = runTask(sit, 120);
  report("seated, phone in hand", c);
  TEST_ASSERT_TRUE(c.still >= c.windows * 95 / 100);
  c = runTask(walk, 120);
  report("walking", c);
  TEST_ASSERT_TRUE(c.walking >= c.windows * 95 / 100);
  c = runTask(brisk, 120);
  report("brisk walking", c);
  TEST_ASSERT_TRUE(c.walking >= c.windows * 95 / 100);
  c = runTask(jog, 120);
  report("jogging", c);
  TEST_ASSERT_TRUE(c.fast >= c.windows * 95 / 100);
}

// The tree's "bending" is a tilt change; on the upper arm an overhead reach makes
// it. The band reports null instead of "bending".
static void test_task_reach_is_never_reported_as_bending() {
  const Trace reach = {reachTh, nullptr};
  TaskCount c = runTask(reach, 120);
  report("overhead reach, straight back", c);
  TEST_ASSERT_TRUE(c.null_ >= c.windows * 9 / 10);
}

// Known limit (documented in safeflow_monitor.h): repetitive arm work while
// standing reads as walking. If a retrained tree fixes it, change this test.
static void test_task_known_limit_arm_work_reads_walking() {
  const Trace hammer = {hammerTh, hammerBo};
  TaskCount c = runTask(hammer, 120);
  report("hammering while standing (known limit)", c);
  TEST_ASSERT_TRUE(c.walking >= c.windows / 2);
}

static void test_check_clean_2s_streams_no_flags() {
  SafeflowMonitor m;
  long flagged = 0;
  for (int i = 0; i < 900; ++i) {  // 30 min of telemetry
    const float t = i * 2.f;
    for (int k = 0; k < 50; ++k) {  // 2 s of real-looking IMU samples between messages
      float a[3];
      const Trace walk = {walkTh, walkBo};
      sampleAt(walk, t + k / 25.f, 0.0015f, a);
      m.pushImu(a[0], a[1], a[2], 1.0f);
    }
    const float hr = 72 + 6 * sinf(t / 300) + gauss(2.0f);
    const float skin = quant(34.0f + 0.3f * sinf(t / 600) + gauss(0.006f), 1 / 256.f);  // MAX30205
    const float air = 31 + 0.5f * sinf(t / 900) + gauss(0.03f);                           // DHT20
    if (m.check(hr, skin, air)) ++flagged;
  }
  TEST_ASSERT_EQUAL(0, flagged);
}

static void test_check_hr_artifacts_flagged() {
  SafeflowMonitor m;
  uint16_t seen = 0;
  for (int i = 0; i < 300; ++i) {
    float hr = 72 + gauss(2.0f);
    if (i == 100) hr *= 0.5f;   // half-rate artifact for one reading (~36 bpm, in range): spike
    if (i == 200) hr = 240.f;   // out of range
    seen |= m.check(hr, NAN, NAN);
  }
  TEST_ASSERT_TRUE(seen & safeflow::CHK_HR_SPIKE);
  TEST_ASSERT_TRUE(seen & safeflow::CHK_HR_RANGE);
  TEST_ASSERT_FALSE(seen & safeflow::CHK_HR_STUCK);
}

static void test_check_imu_frozen_after_60_s_only() {
  SafeflowMonitor m;
  const uint32_t frozenN = (uint32_t)SF_IMU_FROZEN_S * (1000u / IMU_PERIOD_MS);
  for (uint32_t i = 0; i < frozenN - 1; ++i) m.pushImu(0.012f, -0.996f, 0.084f, 1.0f);
  TEST_ASSERT_FALSE(m.check(NAN, NAN, NAN) & safeflow::CHK_IMU_STUCK);
  m.pushImu(0.012f, -0.996f, 0.084f, 1.0f);
  TEST_ASSERT_TRUE(m.check(NAN, NAN, NAN) & safeflow::CHK_IMU_STUCK);
  m.pushImu(0.016f, -0.996f, 0.084f, 1.0f);  // one digit changes: live again
  TEST_ASSERT_FALSE(m.check(NAN, NAN, NAN) & safeflow::CHK_IMU_STUCK);
}

// The teammate's |a|-every-2-s test flagged a quiet table (8 % of readings with
// 0.8 mg noise in a synthetic run). The raw-sample test must not.
static void test_check_quiet_table_not_frozen() {
  const float noises[2] = {0.0008f, 0.0006f};
  for (int k = 0; k < 2; ++k) {
    SafeflowMonitor m;
    long flagged = 0;
    for (int i = 0; i < 900; ++i) {
      for (int j = 0; j < 50; ++j) {
        const float a[3] = {quant(0.0137f + gauss(noises[k]), 0.004f), quant(-0.0021f + gauss(noises[k]), 0.004f),
                            quant(1.0062f + gauss(noises[k]), 0.004f)};
        m.pushImu(a[0], a[1], a[2], 1.0f);
      }
      if (m.check(NAN, NAN, NAN) & safeflow::CHK_IMU_STUCK) ++flagged;
    }
    TEST_ASSERT_EQUAL(0, flagged);
  }
}

static void test_telemetry_fields() {
  char buf[JSON_OUT_BUF];
  MsgHeader h{"arm-fab0", 7, 1797407326698ull, true};
  ArmTelemetry t;
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"task\":null"));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"check\":[]"));
  t.task = "walking";
  t.check = safeflow::CHK_HR_SPIKE | safeflow::CHK_IMU_STUCK;
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"task\":\"walking\""));
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"check\":[\"hr_spike\",\"imu_stuck\"]"));
}

// Same worst case as test_core's test_largest_messages_fit_json_buffer, plus the two new fields at their longest.
static void test_largest_telemetry_with_safeflow_fields_fits() {
  char buf[JSON_OUT_BUF];
  const char* longId = "arm-abcdefghijklmnopqrs";
  MsgHeader h{longId, 4294967295u, 18446744073709551615ull, true};
  ArmTelemetry t;
  t.hr = -199.95f;
  t.hrQ = 0.99f;
  t.hrOk = true;
  t.skin = t.core = -39.995f;
  t.coreVar = -9.99995f;
  t.psi = -10.05f;
  t.act = -9.9995f;
  t.actLvlKnown = true;
  t.actLvl = ActLevel::Moderate;
  t.haveAcc = true;
  t.acc[0] = t.acc[1] = t.acc[2] = -15.9995f;
  t.amb = t.globe = -39.995f;
  t.rh = -100.05f;
  t.hi = t.wbgt = t.wbgtLim = -99.95f;
  t.wbgtSrc = "local";
  t.risk = Risk::Caution;
  t.why = 0x3F;
  t.state = WearState::Working;
  t.cooling = true;
  t.batV = -9.995f;
  t.haveRssi = true;
  t.rssi = -100;
  t.sensors.ppg = t.sensors.skin = t.sensors.imu = t.sensors.amb = t.sensors.globe = true;
  t.demo = true;
  t.demoLeftS = 7200;
  t.demoSim = DEMO_SIM_HR | DEMO_SIM_SKIN | DEMO_SIM_CORE;
  t.scn[0] = DemoScn::Dehydrated;
  t.scn[1] = DemoScn::Heatstroke;
  t.scn[2] = DemoScn::Fever;
  t.nScn = 3;
  t.fallSt = "countdown";
  t.fallLeftS = 30;
  t.task = "walking";
  t.check = (uint16_t)((1u << safeflow::CHK_COUNT) - 1);  // every flag
  const size_t tl = buildArmTelemetry(buf, sizeof(buf), h, t);
  char msg[96];
  snprintf(msg, sizeof(msg), "largest telemetry with task + check %u of %u bytes", (unsigned)tl,
           (unsigned)JSON_OUT_BUF);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(tl > 0);
  TEST_ASSERT_TRUE(tl + 1 <= JSON_OUT_BUF);
  JsonDocument d;
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  TEST_ASSERT_EQUAL(safeflow::CHK_COUNT, (int)d["check"].size());
  TEST_ASSERT_EQUAL(30, d["fall_left_s"].as<int>());  // the last key survived (JSON arena not full)
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_task_null_for_first_4_s);
  RUN_TEST(test_task_locomotion_on_upper_arm);
  RUN_TEST(test_task_reach_is_never_reported_as_bending);
  RUN_TEST(test_task_known_limit_arm_work_reads_walking);
  RUN_TEST(test_check_clean_2s_streams_no_flags);
  RUN_TEST(test_check_hr_artifacts_flagged);
  RUN_TEST(test_check_imu_frozen_after_60_s_only);
  RUN_TEST(test_check_quiet_table_not_frozen);
  RUN_TEST(test_telemetry_fields);
  RUN_TEST(test_largest_telemetry_with_safeflow_fields_fits);
  return UNITY_END();
}
