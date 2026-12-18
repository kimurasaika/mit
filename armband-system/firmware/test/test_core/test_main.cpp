// Unity tests for lib/core. Run: pio test -e native
#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>
#include <vector>

#include "core.h"
#include "sensor_decode.h"
#include "sensor_pick.h"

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
  int count(const char* type, const char* needle = nullptr) const {
    int n = 0;
    for (size_t i = 0; i < msgs.size(); ++i)
      if (types[i] == type && (!needle || msgs[i].find(needle) != std::string::npos)) ++n;
    return n;
  }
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

struct FakeFan : hal::IFan {
  uint8_t pct = 0;
  void setPercent(uint8_t p) override { pct = p; }
};

// Synthetic PPG: raw reflected IR at 25 Hz with pulse DIPS (systolic + diastolic).
// Default diastolic wave: 0.32 x systolic at 0.40 s (scaled); g_diaOff >= 0 puts
// it g_diaOff seconds after the systolic peak instead, g_diaRatio x systolic.
static double g_diaRatio = 0.32, g_diaOff = -1.0;
static double pulseShape(double tau, double ibi) {
  if (tau < 0 || tau > 2.5) return 0;
  double s = ibi / 0.85;
  if (s < 0.55) s = 0.55;
  if (s > 1.1) s = 1.1;
  const double dia = g_diaOff >= 0 ? 0.16 * s + g_diaOff : 0.40 * s;
  const double a = (tau - 0.16 * s) / (0.065 * s), b = (tau - dia) / (0.11 * s);
  return exp(-a * a) + g_diaRatio * exp(-b * b);
}

struct SynthPpg {
  double bpm, ac = 0.006, dc = 70000, t = 0, beat = 0, prevBeat = -1, ibi = 1, prevIbi = 1;
  uint32_t lcg = 12345;
  explicit SynthPpg(double b) : bpm(b) {
    ibi = prevIbi = 60.0 / b;
    beat = 0;
    prevBeat = -ibi;
  }
  double noise() {  // ~uniform [-1,1]
    lcg = lcg * 1664525u + 1013904223u;
    return ((lcg >> 8) & 0xFFFF) / 32767.5 - 1.0;
  }
  // artifact: fraction of DC added this sample
  uint32_t next(double artifactFrac = 0) {
    t += 0.04;
    while (t >= beat + ibi) {
      prevBeat = beat;
      prevIbi = ibi;
      beat += ibi;
      ibi = 60.0 / bpm * (1.0 + 0.01 * noise());
    }
    const double p = pulseShape(t - beat, ibi) + pulseShape(t - prevBeat, prevIbi);
    const double v = dc * (1.0 + 0.002 * sin(2 * M_PI * 0.25 * t)) * (1.0 - ac * p) + dc * artifactFrac + 10.0 * noise();
    return (uint32_t)v;
  }
};

// =============================================================================
// heat
// =============================================================================
static void test_heat_index_nws_table() {
  // NWS heat index chart points (T F, RH %, HI F)
  const float pts[][3] = {{80, 40, 80},  {90, 40, 91},   {90, 50, 95},   {90, 60, 100},
                          {100, 40, 109}, {100, 50, 118}, {104, 40, 119}, {86, 90, 105}};
  for (const auto& p : pts) {
    const float hiC = heatIndexC(fToC(p[0]), p[1]);
    char msg[64];
    snprintf(msg, sizeof(msg), "T=%.0fF RH=%.0f", p[0], p[1]);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0f, p[2], cToF(hiC), msg);
  }
  // simple-formula branch (below 80 F): 0.5*(T + 61 + (T-68)*1.2 + RH*0.094)
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 69.05f, cToF(heatIndexC(fToC(70), 50)));
  // low-RH adjustment: RH < 13 %, 80..112 F
  const float T = 100, R = 10;
  const float reg = -42.379f + 2.04901523f * T + 10.14333127f * R - 0.22475541f * T * R - 0.00683783f * T * T -
                    0.05481717f * R * R + 0.00122874f * T * T * R + 0.00085282f * T * R * R -
                    0.00000199f * T * T * R * R;
  const float adj = ((13 - R) / 4) * sqrtf((17 - fabsf(T - 95)) / 17);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, reg - adj, cToF(heatIndexC(fToC(T), R)));
  // high-RH adjustment: RH > 85 %, 80..87 F -> larger than plain regression
  TEST_ASSERT_TRUE(cToF(heatIndexC(fToC(84), 95)) > 100.0f);
  TEST_ASSERT_TRUE(isnan(heatIndexC(NAN, 50)));
}

static void test_wet_bulb_stull() {
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 13.7f, wetBulbStullC(20.0f, 50.0f));  // Stull 2011 example
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 30.0f, wetBulbStullC(30.0f, 99.0f));  // saturated -> ~T
  TEST_ASSERT_TRUE(wetBulbStullC(35, 50) < 35 && wetBulbStullC(35, 50) > 25);
  TEST_ASSERT_TRUE(isnan(wetBulbStullC(30, NAN)));
}

static void test_wbgt_bernard() {
  const float ta = 33, rh = 60;
  const float tw = wetBulbStullC(ta, rh);
  // no radiant load (Tg = Ta), v = 1 m/s: Tnwb = Ta - 0.96 (Ta - Tpwb)
  TEST_ASSERT_FLOAT_WITHIN(0.01f, ta - 0.96f * (ta - tw), naturalWetBulbC(ta, rh, ta, 1.0f));
  // sun (Tg - Ta = 12): Tnwb = Tpwb + 0.25*12 + 0.1 - 0.2
  TEST_ASSERT_FLOAT_WITHIN(0.01f, tw + 3.0f - 0.1f, naturalWetBulbC(ta, rh, ta + 12, 1.0f));
  const float w = wbgtOutdoorC(ta, rh, ta + 12);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.7f * (tw + 2.9f) + 0.2f * (ta + 12) + 0.1f * ta, w);
  // monotonic in globe temperature (incl. the 3..4 C blend)
  float prev = -100;
  for (float d = 0; d <= 15; d += 0.25f) {
    const float x = wbgtOutdoorC(ta, rh, ta + d);
    TEST_ASSERT_TRUE(x >= prev - 1e-4f);
    prev = x;
  }
  TEST_ASSERT_TRUE(isnan(wbgtOutdoorC(ta, rh, NAN)));
  TEST_ASSERT_EQUAL_FLOAT(34.0f, wbgtLimitC(ActLevel::Light));
  TEST_ASSERT_EQUAL_FLOAT(34.0f, wbgtLimitC(ActLevel::Rest));
  TEST_ASSERT_EQUAL_FLOAT(32.0f, wbgtLimitC(ActLevel::Moderate));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, wbgtLimitC(ActLevel::Heavy));
}

// =============================================================================
// ECTemp + PSI
// =============================================================================
static void test_ectemp_constant_hr_75() {
  EcTemp k;
  TEST_ASSERT_EQUAL_FLOAT(37.1f, k.ct());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, k.var());
  for (int i = 0; i < 60; ++i) k.step(75.0f);
  // HR 75 is near the model's 37.1 C point (HR 83); the filter barely moves.
  TEST_ASSERT_FLOAT_WITHIN(0.25f, 37.1f, k.ct());
  TEST_ASSERT_TRUE(k.var() > 0.0f && k.var() < 0.01f);
}

static void test_ectemp_high_hr_raises_ct() {
  EcTemp k;
  for (int i = 0; i < 60; ++i) k.step(140.0f);
  TEST_ASSERT_TRUE(k.ct() > 38.0f);
  const float after60 = k.ct();
  for (int i = 0; i < 60; ++i) k.step(140.0f);
  TEST_ASSERT_TRUE(k.ct() > after60);
  TEST_ASSERT_TRUE(k.ct() < 39.0f);  // equilibrium for HR 140 is ~38.6 C
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 83.07f, ectempHrModel(37.1f));
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 120.09f, ectempHrModel(38.0f));
}

static void test_ectemp_no_hr_grows_variance() {
  EcTemp k;
  for (int i = 0; i < 30; ++i) k.step(100.0f);
  const float ct = k.ct(), v = k.var();
  for (int i = 0; i < 10; ++i) k.step(NAN);
  TEST_ASSERT_EQUAL_FLOAT(ct, k.ct());  // time update only
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, v + 10 * 0.022f * 0.022f, k.var());
}

static void test_psi_endpoints() {
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, psiMoran(37.1f, 70.0f, 37.1f, 70.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, psiMoran(39.5f, 180.0f, 37.1f, 70.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, psiMoran(39.5f, 70.0f, 37.1f, 70.0f));
  TEST_ASSERT_EQUAL_FLOAT(10.0f, psiMoran(40.5f, 200.0f, 37.1f, 70.0f));  // clamp
  TEST_ASSERT_EQUAL_FLOAT(0.0f, psiMoran(36.5f, 55.0f, 37.1f, 70.0f));
  TEST_ASSERT_TRUE(isnan(psiMoran(NAN, 100, 37.1f, 70)));
  TEST_ASSERT_TRUE(isnan(psiMoran(38, NAN, 37.1f, 70)));
}

// =============================================================================
// PPG heart rate
// =============================================================================
static void runHr(double bpm) {
  PpgHr d;
  SynthPpg s(bpm);
  float sumHr = 0;
  int n = 0, okN = 0;
  for (int i = 0; i < 25 * 40; ++i) {
    d.push(s.next(), 0.01f);
    if (i >= 25 * 15 && i % 25 == 0) {
      TEST_ASSERT_FALSE(isnan(d.hr()));
      sumHr += d.hr();
      ++n;
      if (d.ok()) ++okN;
    }
  }
  char msg[48];
  snprintf(msg, sizeof(msg), "target %.0f bpm", bpm);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, (float)bpm, sumHr / n, msg);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, (float)bpm, d.hr(), msg);
  TEST_ASSERT_TRUE_MESSAGE(okN >= n * 9 / 10, msg);
  TEST_ASSERT_TRUE_MESSAGE(d.quality() >= HR_Q_MIN, msg);
  TEST_ASSERT_FALSE(d.offSkin());
}
static void test_hr_60() { runHr(60); }
static void test_hr_90() { runHr(90); }
static void test_hr_150() { runHr(150); }

static void test_hr_motion_artifact_lowers_quality() {
  // Same 90 bpm pulse three ways: clean; with arm-motion artifact (1.3 + 2.1 Hz,
  // both inside the HR band, ~1 % of DC) and the IMU motion fed in; and with the
  // artifact but no IMU (quality must still fall from IBI inconsistency).
  PpgHr clean, art, artNoImu;
  SynthPpg a(90), b(90), c(90);
  float qClean = 0, qArt = 0, qNoImu = 0;
  int n = 0, okArt = 0;
  for (int i = 0; i < 25 * 60; ++i) {
    const double t = i * 0.04;
    const double m = 0.25 * sin(2 * M_PI * 1.3 * t) + 0.20 * sin(2 * M_PI * 2.1 * t + 1.0);
    clean.push(a.next(), 0.01f);
    art.push(b.next(0.012 * m), (float)fabs(m));
    artNoImu.push(c.next(0.012 * m), 0.0f);
    if (i >= 25 * 15 && i % 25 == 0) {
      qClean += clean.quality();
      qArt += art.quality();
      qNoImu += artNoImu.quality();
      if (art.ok()) ++okArt;
      ++n;
    }
  }
  qClean /= n;
  qArt /= n;
  qNoImu /= n;
  printf("# qClean=%.2f qArt=%.2f qNoImu=%.2f okArt=%d/%d\n", qClean, qArt, qNoImu, okArt, n);
  TEST_ASSERT_TRUE(qClean > 0.8f);
  TEST_ASSERT_TRUE_MESSAGE(qArt < qClean - 0.3f, "artifact + IMU motion must lower hr_q");
  TEST_ASSERT_TRUE_MESSAGE(okArt < n / 4, "hr_ok must mostly be false under motion");
  TEST_ASSERT_TRUE_MESSAGE(qNoImu < qClean - 0.2f, "artifact alone must lower hr_q (IBI consistency)");
}

static void test_hr_off_skin() {
  PpgHr d;
  SynthPpg s(80);
  for (int i = 0; i < 25 * 15; ++i) d.push(s.next(), 0);
  TEST_ASSERT_FALSE(d.offSkin());
  TEST_ASSERT_FALSE(isnan(d.hr()));
  int at = -1;
  for (int i = 0; i < 25 * 5; ++i) {
    d.push(700 + (i % 7) * 10, 0);  // nothing in front of the sensor
    if (at < 0 && d.offSkin()) at = i;
  }
  TEST_ASSERT_TRUE(d.offSkin());
  TEST_ASSERT_TRUE(at >= 0 && at < 25 * 2);  // within 2 s
  TEST_ASSERT_TRUE(isnan(d.hr()));
  TEST_ASSERT_FALSE(d.ok());
  for (int i = 0; i < 25 * 15; ++i) d.push(s.next(), 0);  // back on
  TEST_ASSERT_FALSE(d.offSkin());
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 80.0f, d.hr());
}

// =============================================================================
// motion
// =============================================================================
static hal::ImuSample imu(float ax, float ay, float az) {
  hal::ImuSample s;
  s.ax = ax;
  s.ay = ay;
  s.az = az;
  s.gx = s.gy = s.gz = 0;
  return s;
}

static void test_fall_detection() {
  Motion m;
  uint32_t t = 0;
  for (int i = 0; i < 50; ++i, t += 40) m.push(imu(1, 0, 0), t);  // standing
  for (int i = 0; i < 8; ++i, t += 40) m.push(imu(0.1f, 0, 0), t);  // free fall 320 ms
  m.push(imu(2.5f, 2.0f, 1.0f), t);  // impact |a| = 3.35 g
  t += 40;
  TEST_ASSERT_FALSE(m.takeFall());
  bool fell = false;
  for (int i = 0; i < 100; ++i, t += 40) {  // lying still 4 s
    m.push(imu(0.1f, 0.05f, 0.99f), t);
    if (m.takeFall()) fell = true;
  }
  TEST_ASSERT_TRUE(fell);

  // impact without free fall: no fall
  Motion m2;
  t = 0;
  for (int i = 0; i < 50; ++i, t += 40) m2.push(imu(1, 0, 0), t);
  m2.push(imu(3.0f, 1.0f, 0), t);
  t += 40;
  for (int i = 0; i < 100; ++i, t += 40) m2.push(imu(1, 0, 0), t);
  TEST_ASSERT_FALSE(m2.takeFall());

  // free fall + impact, but the person keeps moving: no fall
  Motion m3;
  t = 0;
  for (int i = 0; i < 8; ++i, t += 40) m3.push(imu(0.1f, 0, 0), t);
  m3.push(imu(3.0f, 1.0f, 0), t);
  t += 40;
  for (int i = 0; i < 200; ++i, t += 40) m3.push(imu(1.0f + 0.5f * (float)sin(i * 0.9), 0.2f, 0), t);
  TEST_ASSERT_FALSE(m3.takeFall());

  // a single low sample (40 ms < 60 ms) is not a free fall
  Motion m4;
  t = 0;
  for (int i = 0; i < 20; ++i, t += 40) m4.push(imu(1, 0, 0), t);
  m4.push(imu(0.1f, 0, 0), t);
  t += 40;
  m4.push(imu(3.0f, 1.0f, 0), t);
  t += 40;
  for (int i = 0; i < 100; ++i, t += 40) m4.push(imu(1, 0, 0), t);
  TEST_ASSERT_FALSE(m4.takeFall());
}

static void test_motion_act_levels_and_rest() {
  TEST_ASSERT_EQUAL(ActLevel::Rest, Motion::classify(0.01f));
  TEST_ASSERT_EQUAL(ActLevel::Light, Motion::classify(0.05f));
  TEST_ASSERT_EQUAL(ActLevel::Moderate, Motion::classify(0.15f));
  TEST_ASSERT_EQUAL(ActLevel::Heavy, Motion::classify(0.25f));
  Motion m;
  uint32_t t = 0;
  // vertical oscillation of amplitude A: ENMO = A/pi
  const float A = 0.8f;
  for (int i = 0; i < 25 * 70; ++i, t += 40) m.push(imu(1.0f + A * (float)sin(i * 0.04 * 2 * M_PI * 1.1), 0, 0), t);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, A / (float)M_PI, m.act());
  TEST_ASSERT_EQUAL(ActLevel::Heavy, m.level());
  // sit still: rest_start after >= 120 s of low motion
  bool started = false;
  uint32_t startT = 0;
  for (int i = 0; i < 25 * 150; ++i, t += 40) {
    m.push(imu(1.0f, 0, 0), t);
    if (!started && m.takeRestStart()) {
      started = true;
      startT = t;
    }
  }
  TEST_ASSERT_TRUE(started);
  TEST_ASSERT_TRUE(m.resting());
  TEST_ASSERT_TRUE(startT >= 70000u + 120000u);
  bool ended = false;
  for (int i = 0; i < 25 * 30; ++i, t += 40) {
    m.push(imu(1.0f + 0.4f * (float)sin(i * 0.3), 0, 0), t);
    if (m.takeRestEnd()) ended = true;
  }
  TEST_ASSERT_TRUE(ended);
  TEST_ASSERT_FALSE(m.resting());
}

// =============================================================================
// risk, alerts, vibration, wear state
// =============================================================================
static void test_risk_escalation_timing() {
  RiskEngine r;
  RiskInputs in;
  in.hi = 42.0f;  // warning-level heat index
  uint32_t t = 0;
  for (; t < 29000; t += 1000) {
    r.update(in, t);
    TEST_ASSERT_EQUAL(Risk::Ok, r.level());
  }
  r.update(in, 29000);
  TEST_ASSERT_EQUAL(Risk::Ok, r.level());
  r.update(in, 30000);
  TEST_ASSERT_EQUAL(Risk::Warning, r.level());
  Risk p, n;
  TEST_ASSERT_TRUE(r.takeChange(p, n));
  TEST_ASSERT_EQUAL(Risk::Ok, p);
  TEST_ASSERT_EQUAL(Risk::Warning, n);
  TEST_ASSERT_EQUAL_UINT8(WHY_HI, r.why());
  // condition gone: stays warning for 120 s, then drops
  in.hi = 25.0f;
  const uint32_t t0 = 31000;
  for (t = t0; t < t0 + 120000; t += 1000) {
    r.update(in, t);
    TEST_ASSERT_EQUAL(Risk::Warning, r.level());
  }
  r.update(in, t0 + 120000);
  TEST_ASSERT_EQUAL(Risk::Ok, r.level());
  TEST_ASSERT_EQUAL_UINT8(0, r.why());
}

static void test_risk_deescalates_to_highest_recent_level() {
  RiskEngine r;
  RiskInputs in;
  in.psi = 7.5f;  // danger
  for (uint32_t t = 0; t <= 30000; t += 1000) r.update(in, t);
  TEST_ASSERT_EQUAL(Risk::Danger, r.level());
  in.psi = 3.5f;  // caution
  uint32_t t = 31000;
  for (; t < 31000 + 120000; t += 1000) r.update(in, t);
  r.update(in, t);
  TEST_ASSERT_EQUAL(Risk::Caution, r.level());
}

static void test_risk_removed_ignores_body_and_hr_sustained() {
  RiskEngine r;
  RiskInputs in;
  in.core = 38.7f;
  in.removed = true;
  for (uint32_t t = 0; t <= 60000; t += 1000) r.update(in, t);
  TEST_ASSERT_EQUAL(Risk::Ok, r.level());
  // trusted HR >= 180 - age (ACGIH) for 180 s (+30 s hold) -> danger
  RiskEngine h;
  RiskInputs hi;
  hi.age = 30;
  hi.hrTrusted = 160;  // > 150 for age 30 (the old 0.9 x HRmax rule needed 168)
  uint32_t t = 0;
  for (; t < 180000; t += 1000) h.update(hi, t);
  TEST_ASSERT_EQUAL(Risk::Ok, h.level());
  for (; t <= 211000; t += 1000) h.update(hi, t);
  TEST_ASSERT_EQUAL(Risk::Danger, h.level());
  TEST_ASSERT_EQUAL_UINT8(WHY_HR, h.why());
  // heavy work: trusted HR only in short pauses, one high value every 20 s:
  // the 180 s run holds (no trusted low value), but 15 trusted s < 30 -> not sustained
  RiskEngine sp;
  RiskInputs spi;
  spi.age = 30;
  for (t = 0; t <= 300000; t += 1000) {
    spi.hrTrusted = (t % 20000 == 0) ? 160.0f : NAN;
    sp.update(spi, t);
  }
  TEST_ASSERT_EQUAL(Risk::Ok, sp.level());
  // ... every 5 s (60 trusted s in 5 min) -> sustained
  for (; t <= 600000; t += 1000) {
    spi.hrTrusted = (t % 5000 == 0) ? 160.0f : NAN;
    sp.update(spi, t);
  }
  TEST_ASSERT_EQUAL(Risk::Danger, sp.level());
  // one trusted value under the limit breaks the run
  RiskEngine br;
  RiskInputs bi;
  bi.age = 30;
  for (t = 0; t <= 250000; t += 1000) {
    bi.hrTrusted = (t == 120000) ? 140.0f : 160.0f;
    br.update(bi, t);
  }
  TEST_ASSERT_EQUAL(Risk::Ok, br.level());
  // skin rule needs work (not rest)
  RiskEngine s;
  RiskInputs si;
  si.skin = 37.2f;
  si.actKnown = true;
  si.act = ActLevel::Rest;
  for (t = 0; t <= 40000; t += 1000) s.update(si, t);
  TEST_ASSERT_EQUAL(Risk::Ok, s.level());
  si.act = ActLevel::Moderate;
  for (; t <= 80000; t += 1000) s.update(si, t);
  TEST_ASSERT_EQUAL(Risk::Warning, s.level());
}

static void test_alert_policy_and_vibe() {
  AlertPolicy a;
  TEST_ASSERT_EQUAL(VibePattern::Caution, a.update(Risk::Caution, false, false, 0));
  TEST_ASSERT_EQUAL(VibePattern::None, a.update(Risk::Caution, false, false, 600000));  // once only
  TEST_ASSERT_EQUAL(VibePattern::Warning, a.update(Risk::Warning, false, false, 700000));
  TEST_ASSERT_EQUAL(VibePattern::None, a.update(Risk::Warning, false, false, 700000 + 299000));
  TEST_ASSERT_EQUAL(VibePattern::Warning, a.update(Risk::Warning, false, false, 700000 + 300000));
  uint32_t t = 1100000;
  TEST_ASSERT_EQUAL(VibePattern::Danger, a.update(Risk::Danger, false, false, t));
  TEST_ASSERT_EQUAL(VibePattern::Danger, a.update(Risk::Danger, false, false, t + 60000));
  TEST_ASSERT_EQUAL(VibePattern::None, a.update(Risk::Danger, false, true, t + 120000));  // slow: 180 s
  TEST_ASSERT_EQUAL(VibePattern::Danger, a.update(Risk::Danger, false, true, t + 240000));
  TEST_ASSERT_EQUAL(VibePattern::None, a.update(Risk::Danger, true, false, t + 400000));  // removed

  VibeRunner v;
  v.start(VibePattern::Danger, 1000);  // 3 x 600 ms, gap 250 ms
  TEST_ASSERT_TRUE(v.update(1000));
  TEST_ASSERT_TRUE(v.update(1599));
  TEST_ASSERT_FALSE(v.update(1600));
  TEST_ASSERT_TRUE(v.update(1850));
  TEST_ASSERT_TRUE(v.update(1000 + 2 * 850 + 599));
  TEST_ASSERT_FALSE(v.update(1000 + 3 * 850));
  TEST_ASSERT_FALSE(v.busy());
}

static void test_wear_state() {
  WearTracker w;
  w.reset(0);
  uint32_t t = 0;
  for (; t <= 31000; t += 1000) w.update(t, true, false, 34.0f, 30.0f, false, 0);
  TEST_ASSERT_EQUAL(WearState::Working, w.state());
  // off skin but skin sensor still warm (band slipped), arm still: not removed
  for (; t <= 60000; t += 1000) w.update(t, true, true, 34.0f, 30.0f, false, 30);
  TEST_ASSERT_FALSE(w.removed());
  // skin sensor near a cooler air, but the arm keeps moving: still worn (loose band)
  for (; t <= 80000; t += 1000) w.update(t, true, true, 31.0f, 30.0f, false, 0);
  TEST_ASSERT_FALSE(w.removed());
  // ... and with no IMU evidence (stillSecs -1) it is never removed either
  for (; t <= 95000; t += 1000) w.update(t, true, true, 31.0f, 30.0f, false, -1);
  TEST_ASSERT_FALSE(w.removed());
  // device lying still + skin near the cooler air -> removed
  w.update(t, true, true, 31.0f, 30.0f, false, REMOVED_STILL_S);
  TEST_ASSERT_TRUE(w.removed());
  TEST_ASSERT_TRUE(w.takeRemoved());
  t += 1000;
  // on skin 5 s -> worn
  const uint32_t on = t;
  for (; t < on + 5000; t += 1000) {
    w.update(t, true, false, 31.0f, 30.0f, false, 0);
    TEST_ASSERT_TRUE(w.removed());
  }
  w.update(t, true, false, 31.0f, 30.0f, false, 0);
  TEST_ASSERT_EQUAL(WearState::Worn, w.state());
  TEST_ASSERT_TRUE(w.takeWorn());
  for (t += 1000; t <= on + 40000; t += 1000) w.update(t, true, false, 34.0f, 30.0f, true, 30);
  TEST_ASSERT_EQUAL(WearState::Resting, w.state());
}

// Hot air (>= skin): a loose band on a working arm must not read "removed".
// A band taken off and laid down in cooler air is found by the falling skin cue.
static void test_wear_loose_band_hot_air_and_falling_skin() {
  WearTracker w;
  w.reset(0);
  uint32_t t = 0;
  for (; t <= 40000; t += 1000) w.update(t, true, false, 35.0f, 36.5f, false, 0);
  // PPG loses contact for 5 min; skin drifts toward the hot air; arm moving
  float skin = 35.0f;
  for (; t <= 340000; t += 1000) {
    skin += 0.003f;
    w.update(t, true, true, skin, 36.5f, false, 0);
    TEST_ASSERT_FALSE(w.removed());
  }
  // worker pauses (arm still) with the band still loose: no skin cue in hot air
  for (; t <= 400000; t += 1000) {
    w.update(t, true, true, skin, 36.5f, false, 60);
    TEST_ASSERT_FALSE(w.removed());
  }
  // morning, air 30 C: band put down, still, skin falls ~1.2 C/min -> removed within 15 s
  WearTracker r;
  r.reset(0);
  for (t = 0; t <= 40000; t += 1000) r.update(t, true, false, 34.0f, 30.0f, false, 0);
  const uint32_t off = t;
  skin = 34.0f;
  for (; t <= off + 15000 && !r.removed(); t += 1000) {
    r.update(t, true, true, skin, 30.0f, false, (int)((t - off) / 1000u));
    skin -= 0.02f;
  }
  TEST_ASSERT_TRUE(r.removed());
  TEST_ASSERT_TRUE(t - off <= 15000u);
  TEST_ASSERT_TRUE(skin > 32.0f);  // found by the falling cue, before skin got near the air
}

// =============================================================================
// JSON + commands + apps
// =============================================================================
static const char* kArmFields[] = {"v",    "type",    "dev",      "role",     "seq",    "ts",   "tsync", "hr",
                                   "hr_q", "hr_ok",   "skin",     "core",     "core_var", "psi", "act",  "act_lvl", "acc",
                                   "amb",  "rh",      "hi",       "globe",    "wbgt",   "wbgt_src", "wbgt_lim",
                                   "risk", "why",     "state",    "cooling",  "bat_v",  "rssi", "sensors",
                                   "light", "sun", "sun_min", "sun_lim"};

static bool hasKey(JsonObjectConst o, const char* k) {
  for (JsonPairConst p : o)
    if (strcmp(p.key().c_str(), k) == 0) return true;
  return false;
}

static void test_telemetry_json_fields_and_nulls() {
  ArmTelemetry t;  // everything missing
  t.core = 37.62f;
  t.coreVar = 0.031f;
  t.risk = Risk::Warning;
  t.why = WHY_PSI | WHY_WBGT;
  MsgHeader h{"arm-02", 812, 1797487200000ull, true};
  char buf[JSON_OUT_BUF];
  const size_t n = buildArmTelemetry(buf, sizeof(buf), h, t);
  TEST_ASSERT_TRUE(n > 0);
  JsonDocument d;
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  for (const char* k : kArmFields) TEST_ASSERT_TRUE_MESSAGE(hasKey(d.as<JsonObjectConst>(), k), k);
  TEST_ASSERT_EQUAL(1, d["v"].as<int>());
  TEST_ASSERT_EQUAL_STRING("telemetry", d["type"]);
  TEST_ASSERT_EQUAL_STRING("armband", d["role"]);
  TEST_ASSERT_TRUE(d["ts"].as<uint64_t>() == 1797487200000ull);
  const char* nulls[] = {"hr", "skin", "psi", "act", "act_lvl", "acc", "amb", "rh", "hi", "globe", "wbgt", "wbgt_lim",
                         "bat_v", "rssi", "light", "sun", "sun_min", "sun_lim"};
  for (const char* k : nulls) TEST_ASSERT_TRUE_MESSAGE(d[k].isNull(), k);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 37.62f, d["core"].as<float>());
  TEST_ASSERT_EQUAL_STRING("none", d["wbgt_src"]);
  TEST_ASSERT_EQUAL_STRING("warning", d["risk"]);
  TEST_ASSERT_EQUAL(2, d["why"].size());
  TEST_ASSERT_EQUAL_STRING("psi", d["why"][0]);
  TEST_ASSERT_EQUAL_STRING("wbgt", d["why"][1]);
  TEST_ASSERT_FALSE(d["sensors"]["ppg"].as<bool>());
  TEST_ASSERT_FALSE(d["sensors"]["light"].as<bool>());
  TEST_ASSERT_NULL(strstr(buf, "nan"));
  TEST_ASSERT_NULL(strstr(buf, "NaN"));
}

// acc: 3 decimals in X, Y, Z order; one non-finite axis makes the whole field null.
static void test_telemetry_acc_rounding_and_nan() {
  MsgHeader h{"arm-02", 1, 1000ull, false};
  char buf[JSON_OUT_BUF];
  ArmTelemetry t;
  t.haveAcc = true;
  t.acc[0] = 0.12345f;
  t.acc[1] = -0.5f;
  t.acc[2] = 0.9996f;
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"acc\":[0.123,-0.5,1]"));
  t.acc[1] = NAN;
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_NOT_NULL(strstr(buf, "\"acc\":null"));
}

static void test_armband_app_no_sensors_sends_nulls() {
  FakeClock clk;
  CaptureOut out;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  AppConfig cfg;
  cfg.devId = "arm-09";
  cfg.isSim = true;
  ArmbandApp app(h, cfg);
  app.begin();
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"boot\""));
  TEST_ASSERT_EQUAL(1, out.count("status"));
  for (int i = 0; i < 60; ++i) {  // 2.4 s
    clk.ms += 40;
    app.loop();
  }
  TEST_ASSERT_TRUE(out.count("telemetry") >= 1);
  JsonDocument d;
  TEST_ASSERT_FALSE(deserializeJson(d, out.last("telemetry")));
  for (const char* k : kArmFields) TEST_ASSERT_TRUE_MESSAGE(hasKey(d.as<JsonObjectConst>(), k), k);
  TEST_ASSERT_TRUE(d["hr"].isNull());
  TEST_ASSERT_TRUE(d["skin"].isNull());
  TEST_ASSERT_TRUE(d["amb"].isNull());
  TEST_ASSERT_TRUE(d["wbgt"].isNull());
  TEST_ASSERT_EQUAL_STRING("arm-09", d["dev"]);
  TEST_ASSERT_FALSE(d["sensors"]["imu"].as<bool>());
  // seq increments by one per message
  JsonDocument s;
  deserializeJson(s, out.msgs[0]);
  const uint32_t s0 = s["seq"];
  deserializeJson(s, out.msgs[1]);
  TEST_ASSERT_EQUAL_UINT32(s0 + 1, s["seq"].as<uint32_t>());
}

static void test_command_parsing() {
  Command c;
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"danger\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Vibrate, c.type);
  TEST_ASSERT_TRUE(c.patternValid);
  TEST_ASSERT_EQUAL(VibePattern::Danger, c.pattern);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"boom\"}", c));
  TEST_ASSERT_FALSE(c.patternValid);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":62,\"age\":41,\"work\":\"heavy\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Profile, c.type);
  TEST_ASSERT_TRUE(c.hasHrRest && c.hasAge && c.hasWork);
  TEST_ASSERT_EQUAL_FLOAT(62, c.hrRest);
  TEST_ASSERT_EQUAL(WorkOverride::Heavy, c.work);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":true}", c));
  TEST_ASSERT_EQUAL(CmdType::Cooling, c.type);
  TEST_ASSERT_TRUE(c.hasOn && c.on);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"target\":\"arm-02\",\"on\":false}", c));
  TEST_ASSERT_EQUAL(CmdType::Cool, c.type);
  TEST_ASSERT_TRUE(c.hasOn && !c.on && c.hasTarget);
  TEST_ASSERT_EQUAL_STRING("arm-02", c.target);
  TEST_ASSERT_TRUE(parseCommand(
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":1797487200000,\"amb\":34.0,\"rh\":56.0,"
      "\"globe\":null,\"wbgt\":32.3,\"hi\":41.2}",
      c));
  TEST_ASSERT_EQUAL(CmdType::Env, c.type);
  TEST_ASSERT_TRUE(c.hasTs && c.ts == 1797487200000ull);
  TEST_ASSERT_EQUAL_FLOAT(34.0f, c.amb);
  TEST_ASSERT_TRUE(isnan(c.globe));
  TEST_ASSERT_EQUAL_STRING("robot-01", c.src);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"env\",\"src\":\"robot-01\",\"ts\":1,\"amb\":30}", c));
  TEST_ASSERT_EQUAL(CmdType::Env, c.type);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Ping, c.type);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"dance\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Unknown, c.type);
  TEST_ASSERT_EQUAL_STRING("dance", c.name);
  TEST_ASSERT_FALSE(parseCommand("{not json", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"telemetry\"}", c));
  // malformed commands are rejected with a reason, never acted on
  TEST_ASSERT_FALSE(parseCommand("{\"type\":\"cmd\",\"cmd\":\"ping\"}", c));  // no v
  TEST_ASSERT_NOT_NULL(c.err);
  TEST_ASSERT_FALSE(parseCommand("{\"v\":2,\"type\":\"cmd\",\"cmd\":\"ping\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":\"1\",\"type\":\"cmd\",\"cmd\":\"ping\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Invalid, c.type);
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":\"false\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"target\":\"arm-02\",\"on\":1}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":3}", c));
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}", c));
  TEST_ASSERT_NULL(c.err);
}

static void test_armband_app_commands() {
  FakeClock clk;
  CaptureOut out;
  FakeVib vib;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.vibrator = &vib;
  AppConfig cfg;
  cfg.devId = "arm-02";
  ArmbandApp app(h, cfg);
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":true}");
  TEST_ASSERT_TRUE(app.cooling());
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\"}");  // malformed: no "on"
  TEST_ASSERT_TRUE(app.cooling());
  TEST_ASSERT_TRUE(out.logged("bad cmd cooling"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":false}");
  TEST_ASSERT_FALSE(app.cooling());
  const int st = out.count("status");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}");
  TEST_ASSERT_EQUAL(st + 1, out.count("status"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true}");  // no target: rejected by the parser
  TEST_ASSERT_TRUE(out.logged("bad cmd cool"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"target\":\"arm-02\",\"on\":true}");  // robot-only
  TEST_ASSERT_TRUE(out.logged("unknown cmd"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":60,\"age\":50}");
  TEST_ASSERT_EQUAL_FLOAT(60, app.hrRest());
  TEST_ASSERT_EQUAL_FLOAT(50, app.age());
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"warning\"}");
  TEST_ASSERT_EQUAL(1, out.count("event", "\"detail\":\"warning\""));
  for (int i = 0; i < 50; ++i) {  // pattern plays non-blocking from loop()
    clk.ms += 20;
    app.loop();
  }
  TEST_ASSERT_EQUAL(2, vib.pulses);
  TEST_ASSERT_FALSE(vib.on);
  // site env is used for fields without an own sensor
  char env[200];
  snprintf(env, sizeof(env),
           "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":%.0f,\"amb\":34.0,\"rh\":56.0,"
           "\"globe\":50.1,\"wbgt\":32.3,\"hi\":41.2}",
           (double)(1797382800000ull + clk.ms));
  app.onCommand(env);
  for (int i = 0; i < 60; ++i) {
    clk.ms += 40;
    app.loop();
  }
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_EQUAL_FLOAT(34.0f, d["amb"].as<float>());
  TEST_ASSERT_EQUAL_FLOAT(50.1f, d["globe"].as<float>());
  TEST_ASSERT_EQUAL_STRING("site", d["wbgt_src"]);
  TEST_ASSERT_FALSE(d["wbgt"].isNull());
  // ... and expires after 120 s
  for (int i = 0; i < 125 * 25; ++i) {
    clk.ms += 40;
    app.loop();
  }
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_TRUE(d["amb"].isNull());
  TEST_ASSERT_EQUAL_STRING("none", d["wbgt_src"]);
}

static void test_robot_app_modes() {
  FakeClock clk;
  CaptureOut out;
  FakeFan fan;
  hal::RobotHal h{};
  h.clock = &clk;
  h.out = &out;
  h.fan = &fan;
  AppConfig cfg;
  cfg.devId = "robot-01";
  RobotApp r(h, cfg);
  r.begin();
  TEST_ASSERT_EQUAL(RobotMode::Idle, r.mode());
  r.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"target\":\"arm-02\",\"on\":true}");
  TEST_ASSERT_EQUAL(RobotMode::Going, r.mode());
  TEST_ASSERT_EQUAL(1, out.count("event", "\"mode\":\"going\",\"target\":\"arm-02\""));
  const uint32_t t0 = clk.ms;
  while (r.mode() == RobotMode::Going && clk.ms < t0 + 100000) {
    clk.ms += 40;
    r.loop();
  }
  TEST_ASSERT_EQUAL(RobotMode::Cooling, r.mode());
  TEST_ASSERT_UINT32_WITHIN(40, ROBOT_TRAVEL_MS, clk.ms - t0);
  TEST_ASSERT_EQUAL(100, fan.pct);
  r.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"target\":\"arm-02\",\"on\":false}");
  TEST_ASSERT_EQUAL(RobotMode::Returning, r.mode());
  TEST_ASSERT_EQUAL(0, fan.pct);
  const uint32_t t1 = clk.ms;
  while (r.mode() == RobotMode::Returning && clk.ms < t1 + 100000) {
    clk.ms += 40;
    r.loop();
  }
  TEST_ASSERT_EQUAL(RobotMode::Idle, r.mode());
  TEST_ASSERT_UINT32_WITHIN(40, ROBOT_RETURN_MS, clk.ms - t1);
  TEST_ASSERT_EQUAL(1, out.count("event", "\"mode\":\"idle\",\"target\":null"));
  TEST_ASSERT_TRUE(out.count("telemetry", "\"role\":\"robot\"") > 30);
  r.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"test\"}");
  TEST_ASSERT_TRUE(out.logged("unknown cmd vibrate"));
}


// =============================================================================
// review fixes: globe conversion, dicrotic notch, accel offset, stale sensors,
// core stale, legal 2-h WBGT
// =============================================================================
static void test_globe_small_ball_conversion() {
  // 40 mm ball 45.3 C at Ta 35.3 C, 1 m/s -> the 150 mm globe would read ~49.8 C
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 49.84f, globeStdFromSmallC(45.3f, 35.3f, 1.0f, 0.040f));
  // round trip through the mean radiant temperature
  const float tmrt = meanRadiantTempC(50.0f, 35.0f, 1.0f, 0.150f);
  const float small = globeTempForMrtC(tmrt, 35.0f, 1.0f, 0.040f);
  TEST_ASSERT_TRUE(small > 35.0f && small < 50.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 50.0f, globeStdFromSmallC(small, 35.0f, 1.0f, 0.040f));
  // the 150 mm globe itself is unchanged; missing inputs stay missing
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 47.0f, globeStdFromSmallC(47.0f, 33.0f, 1.0f, 0.150f));
  TEST_ASSERT_TRUE(isnan(globeStdFromSmallC(NAN, 33.0f)));
  TEST_ASSERT_TRUE(isnan(globeStdFromSmallC(45.0f, NAN)));
  // effect on WBGT: raw ball reads ~1.7 C low
  TEST_ASSERT_TRUE(wbgtOutdoorC(35.3f, 50.0f, globeStdFromSmallC(45.3f, 35.3f)) - wbgtOutdoorC(35.3f, 50.0f, 45.3f) > 1.2f);
}

// Strong / late diastolic wave at resting HR must not be counted as a beat.
static void runDicrotic(double bpm, double ratio, double off) {
  g_diaRatio = ratio;
  g_diaOff = off;
  PpgHr d;
  SynthPpg s(bpm);
  float sumHr = 0;
  int n = 0, badTrusted = 0;
  for (int i = 0; i < 25 * 60; ++i) {
    d.push(s.next(), 0.01f);
    if (i >= 25 * 20 && i % 25 == 0) {
      if (!isnan(d.hr())) {
        sumHr += d.hr();
        ++n;
      }
      if (d.ok() && fabsf(d.hr() - (float)bpm) > 10.0f) ++badTrusted;
    }
  }
  g_diaRatio = 0.32;
  g_diaOff = -1.0;
  char msg[64];
  snprintf(msg, sizeof(msg), "%.0f bpm, diastolic %.1f at +%.2f s", bpm, ratio, off);
  TEST_ASSERT_TRUE_MESSAGE(n > 0, msg);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, (float)bpm, sumHr / n, msg);
  TEST_ASSERT_EQUAL_MESSAGE(0, badTrusted, msg);
}
static void test_hr_strong_dicrotic_wave() {
  runDicrotic(55, 0.6, 0.33);
  runDicrotic(65, 0.7, 0.35);  // read 130 bpm before the pair merge
  runDicrotic(60, 0.7, 0.40);  // read 120 bpm before
  runDicrotic(65, 0.6, 0.40);  // read 112-130 bpm before
  runDicrotic(50, 0.9, 0.35);
  // Not covered: a diastolic peak at exactly half the IBI (e.g. +0.5 s at 60 bpm)
  // gives evenly spaced peaks that timing alone cannot tell from 120 bpm.
  runHr(150);  // fast HR unchanged
}

// Uncalibrated MPU6050: |a| at rest = 1.05 g. The reference must follow the
// still seconds so ENMO goes to ~0 and rest is still detected.
static void test_motion_accel_offset_rest() {
  Motion m;
  uint32_t t = 0;
  uint32_t lcg = 7;
  auto nz = [&]() {
    lcg = lcg * 1664525u + 1013904223u;
    return (float)(((lcg >> 8) & 0xFFFF) / 32767.5 - 1.0) * 0.004f;
  };
  // 60 s of work, then sitting still
  for (int i = 0; i < 25 * 60; ++i, t += 40)
    m.push(imu(1.03f * (1.0f + 0.5f * (float)sin(i * 0.28)) + 0.05f, 0.05f, 0.08f), t);
  bool started = false;
  for (int i = 0; i < 25 * 200; ++i, t += 40) {
    m.push(imu(1.03f + 0.05f + nz(), 0.05f + nz(), 0.08f + nz()), t);
    if (m.takeRestStart()) started = true;
  }
  TEST_ASSERT_TRUE(started);
  TEST_ASSERT_TRUE(m.resting());
  TEST_ASSERT_TRUE(m.act() < 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.084f, m.gRef());
  TEST_ASSERT_TRUE(m.stillSeconds() >= REMOVED_STILL_S);
}

struct FakePpg : hal::IPpgSensor {
  FakeClock* clk;
  SynthPpg synth{72};
  bool alive = true;
  int begins = 0;
  uint32_t lastMs = 0;
  explicit FakePpg(FakeClock* c) : clk(c) {}
  bool begin() override {
    ++begins;
    lastMs = clk->ms;
    return true;
  }
  uint16_t sampleRateHz() override { return 25; }
  size_t read(hal::PpgSample* out, size_t max) override {
    if (!alive) return 0;
    size_t k = 0;
    while (k < max && lastMs + 40 <= clk->ms) {
      lastMs += 40;
      out[k].red = 0;
      out[k].ir = synth.next();
      ++k;
    }
    return k;
  }
};

struct FakeImu : hal::IImu {
  bool alive = true;
  int i = 0;
  bool begin() override { return true; }
  bool read(hal::ImuSample& s) override {
    if (!alive) return false;
    s = imu(1.0f + 0.03f * (float)sin(++i * 0.5), 0, 0);  // light arm motion: HR stays trusted
    return true;
  }
};

// A PPG / IMU that stops delivering must not freeze hr, hr_ok or act.
static void test_armband_app_stale_fast_sensors() {
  FakeClock clk;
  CaptureOut out;
  FakePpg ppg(&clk);
  FakeImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-03";
  ArmbandApp app(h, cfg);
  app.begin();
  for (int i = 0; i < 60 * 50; ++i) {
    clk.ms += 20;
    app.loop();
  }
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(d["hr"].isNull());
  TEST_ASSERT_TRUE(d["hr_ok"].as<bool>());
  TEST_ASSERT_FALSE(d["act"].isNull());
  TEST_ASSERT_EQUAL(3, d["acc"].size());
  // FakeImu gives (1 + 0.03 sin, 0, 0): the 2 s mean keeps the axis order and sign
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, d["acc"][0].as<float>());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, d["acc"][1].as<float>());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, d["acc"][2].as<float>());
  // both sensors stop (brownout, loose wire)
  ppg.alive = false;
  im.alive = false;
  const uint32_t stop = clk.ms;
  while (!app.ppgStale() && clk.ms < stop + 5000) {
    clk.ms += 20;
    app.loop();
  }
  TEST_ASSERT_TRUE(app.ppgStale());
  TEST_ASSERT_TRUE(app.imuStale());
  TEST_ASSERT_TRUE(clk.ms - stop <= PPG_STALE_MS + 100);
  while (clk.ms < stop + PPG_STALE_MS + TELEMETRY_PERIOD_MS + 100) {
    clk.ms += 20;
    app.loop();
  }
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_TRUE(d["hr"].isNull());
  TEST_ASSERT_FALSE(d["hr_ok"].as<bool>());
  TEST_ASSERT_TRUE(d["act"].isNull());
  TEST_ASSERT_TRUE(d["acc"].isNull());  // no samples since the last telemetry
  TEST_ASSERT_TRUE(out.logged("ppg stale"));
  TEST_ASSERT_TRUE(out.logged("imu stale"));
  // begin() is retried while stale
  const int b0 = ppg.begins;
  for (int i = 0; i < 6 * 50; ++i) {
    clk.ms += 20;
    app.loop();
  }
  TEST_ASSERT_TRUE(ppg.begins > b0);
  // data back
  ppg.alive = true;
  im.alive = true;
  ppg.lastMs = clk.ms;
  for (int i = 0; i < 25 * 50; ++i) {
    clk.ms += 20;
    app.loop();
  }
  TEST_ASSERT_FALSE(app.ppgStale());
  TEST_ASSERT_FALSE(app.imuStale());
  TEST_ASSERT_TRUE(out.logged("ppg data back"));
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(d["hr"].isNull());
}

// No ECTemp observation for 10 min -> logged once; site WBGT above the limit
// for 2 h -> the legal 2-h mean is logged.
static void test_armband_app_core_stale_and_legal_wbgt() {
  FakeClock clk;
  CaptureOut out;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  AppConfig cfg;
  cfg.devId = "arm-04";
  ArmbandApp app(h, cfg);
  app.begin();
  bool staleSeen = false;
  uint32_t legalAt = 0, wlAt = 0;
  for (uint32_t k = 0; clk.ms < 130u * 60000u; ++k) {
    if (k % 300 == 0) {  // site env every 60 s (cool robot reading: hot afternoon, sun)
      char env[200];
      snprintf(env, sizeof(env),
               "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":%.0f,\"amb\":34.0,"
               "\"rh\":56.0,\"globe\":45.0,\"wbgt\":33.0,\"hi\":41.2}",
               (double)(1797382800000ull + clk.ms));
      app.onCommand(env);
    }
    clk.ms += 200;
    app.loop();
    if (!staleSeen && app.coreStale()) {
      staleSeen = true;
      TEST_ASSERT_TRUE(clk.ms >= CORE_STALE_MS && clk.ms <= CORE_STALE_MS + 61000u);
    }
    if (!legalAt && app.legalExceeded()) legalAt = clk.ms;
    if (!wlAt && app.workloadOver()) wlAt = clk.ms;
  }
  TEST_ASSERT_TRUE(staleSeen);
  TEST_ASSERT_TRUE(out.logged("core stale"));
  TEST_ASSERT_TRUE(legalAt >= 108u * 60000u);  // needs >= 90 % of the 2 h
  TEST_ASSERT_TRUE(out.logged("legal wbgt: 2-h mean"));
  TEST_ASSERT_TRUE(app.wbgt2hMean() > WBGT_LIM_MODERATE);
  // NIOSH workload rule: 1-h WBGT 33 > REL 28.3 C (moderate, no IMU), after >= 20 min of data
  TEST_ASSERT_TRUE(wlAt >= (uint32_t)RISK_WL_MIN_MIN * 60000u && wlAt <= (RISK_WL_MIN_MIN + 2u) * 60000u);
  TEST_ASSERT_TRUE(app.workloadOver());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, nioshRelC(CEST_MET_MODERATE), app.workloadLimit());
  TEST_ASSERT_TRUE(out.logged("workload: 1-h WBGT"));
}

// =============================================================================
// core estimate: heat-balance Kalman filter (CORE_EST_MODE 1)
// =============================================================================
static void test_core_kalman_process_model() {
  TEST_ASSERT_EQUAL_FLOAT(65.0f, metabolicWm2(ActLevel::Rest));
  TEST_ASSERT_EQUAL_FLOAT(100.0f, metabolicWm2(ActLevel::Light));
  TEST_ASSERT_EQUAL_FLOAT(165.0f, metabolicWm2(ActLevel::Moderate));
  TEST_ASSERT_EQUAL_FLOAT(230.0f, metabolicWm2(ActLevel::Heavy));
  // NIOSH 2016: REL = 56.7 - 11.5 log10(M W), RAL = 59.9 - 14.1 log10(M W), 1.8 m2 worker
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 28.26f, nioshRelC(165));  // 297 W
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 26.60f, nioshRelC(230));  // 414 W
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 25.03f, nioshRalC(165));
  // at or below the REL: the ISO 7933 compensable line 36.6 + 0.0036 M (+ D0), no WBGT term
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 36.6f + 0.0036f * 65.0f + CEST_SS_D0, coreSteadyStateC(65, 20, 35));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(165, 20, 35), coreSteadyStateC(165, nioshRelC(165), 35));
  // anchored to the standards (SCI-02): at WBGT = REL(M) the steady core is <= 38.0 C in every class
  const float ms[] = {65, 100, 165, 230};
  for (float mm : ms) TEST_ASSERT_TRUE(coreSteadyStateC(mm, nioshRelC(mm), 35) <= 38.0f);
  // above the REL: + KX per C
  const float hot = coreSteadyStateC(230, 29.5f, 35);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 36.6f + 0.0036f * 230.0f + CEST_SS_D0 + CEST_SS_KX * (29.5f - nioshRelC(230)),
                           hot);
  TEST_ASSERT_TRUE(hot < CEST_TSS_MAX);  // (below the saturation)
  // age term: 0 up to 55 y, capped at CEST_SS_AGE_CAP, age clamped to CEST_AGE_MAX (SCI-03)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, hot, coreSteadyStateC(230, 29.5f, 50));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(230, 29, 35) + coreAgeTermC(65), coreSteadyStateC(230, 29, 65));
  TEST_ASSERT_TRUE(coreAgeTermC(65) > 0.0f && coreAgeTermC(65) <= CEST_SS_AGE_CAP + 1e-6f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, coreAgeTermC(CEST_AGE_MAX), coreAgeTermC(90));
  // unknown metabolic rate = moderate, unknown WBGT = no heat load above the REL
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(165, 20, 35), coreSteadyStateC(NAN, NAN, 35));
  // SCI-01-R: the heat-load excess saturates: Tss never above CEST_TSS_MAX, however hot
  // (before: + KX per C without a ceiling, 41.8 C for heavy work at WBGT 35)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, CEST_TSS_MAX, coreSteadyStateC(230, 35, 35));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, CEST_TSS_MAX, coreSteadyStateC(230, 45, 68));
  TEST_ASSERT_TRUE(coreSteadyStateC(230, 35, 35) >= coreSteadyStateC(230, 33, 35));  // still monotonic
  // the heat-response gain g scales the excess only (rest in the shade is unchanged)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(65, 20, 35), coreSteadyStateC(65, 20, 35, 1.0f, 0.3f));
  {
    const float r0 = coreSteadyStateC(230, 20, 35);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, r0 + 0.5f * (coreSteadyStateC(230, 29, 35) - r0),
                             coreSteadyStateC(230, 29, 35, 1.0f, 0.5f));
  }

  // no HR: first-order approach to the steady state (tau)
  CoreKalman k;
  TEST_ASSERT_EQUAL_FLOAT(CEST_CT0, k.ct());
  CoreMinute m;
  m.metWm2 = 230;
  m.wbgt = 29.5f;
  for (int i = 0; i < 60; ++i) k.step(m);
  TEST_ASSERT_FALSE(k.lastObserved());
  TEST_ASSERT_FALSE(k.lastHrOnly());
  TEST_ASSERT_FLOAT_WITHIN(0.02f, hot + (CEST_CT0 - hot) * expf(-60.0f / CEST_TAU_MIN), k.ct());
  TEST_ASSERT_TRUE(k.ct() > 38.0f);  // heavy work 2.9 C above the REL for 1 h: warning range without any HR
  // variance: toward the process steady state (SD ~0.1 C) PLUS the unknown heat response:
  // with g not yet learned (prior SD CEST_G_SD0) the excess term E is uncertain by
  // CEST_G_SD0 x E, and the core variance tends to (CEST_G_SD0 E)^2 + vss
  const float f = expf(-1.0f / CEST_TAU_MIN);
  const float vss = CEST_Q_SD * CEST_Q_SD / (1.0f - f * f);
  const float eHot = hot - coreSteadyStateC(230, 20, 35);  // the excess term (C), g = 1
  const float vg = CEST_G_SD0 * CEST_G_SD0 * eHot * eHot;
  TEST_ASSERT_TRUE(k.var() > vss + 0.5f * vg);
  TEST_ASSERT_TRUE(k.var() < CEST_P0_SD * CEST_P0_SD + vg + vss);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, k.heatGain());  // no HR: nothing to learn g from
  // WBGT lost (SCI-08): the last value is held, never a cooler reference; after
  // CEST_WBGT_HOLD_MIN minutes with CEST_Q_UNSURE x the process variance
  const float tssHeld = k.steadyState();
  m.wbgt = NAN;
  for (int i = 0; i < CEST_WBGT_HOLD_MIN; ++i) k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(tssHeld, k.steadyState());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, k.lastQScale());
  const float v0 = k.var();
  k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(tssHeld, k.steadyState());
  TEST_ASSERT_EQUAL_FLOAT(CEST_Q_UNSURE, k.lastQScale());
  TEST_ASSERT_TRUE(k.var() > v0);
  // a WBGT from the site env (another place) or the robot cooling: uncertain heat load
  m.wbgt = 29.5f;
  k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, k.lastQScale());
  m.wbgtSite = true;
  k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(CEST_Q_UNSURE, k.lastQScale());
  // ... and only SITE_KX_FRAC of the heat load above the REL (the robot stands in the sun)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(m.metWm2, 29.5f, 35, CEST_SITE_KX_FRAC), k.steadyState());
  m.wbgtSite = false;
  m.cooling = true;
  k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(CEST_Q_COOL, k.lastQScale());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(m.metWm2, 29.5f, 35), k.steadyState());  // no benefit assumed
  TEST_ASSERT_FALSE(k.lastCalm());
  m.cooling = false;
  // rest in the shade: back down to the compensable line
  m.metWm2 = 65;
  m.wbgt = 24;
  for (int i = 0; i < 400; ++i) k.step(m);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, coreSteadyStateC(65, 24, 35), k.ct());
  // a WBGT never seen: no heat load above the REL, 4x process variance
  CoreKalman n;
  CoreMinute nm;
  nm.metWm2 = 165;
  n.step(nm);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, coreSteadyStateC(165, NAN, 35), n.steadyState());
  TEST_ASSERT_EQUAL_FLOAT(CEST_Q_UNSURE, n.lastQScale());
}

// A low-HR worker (HR / hr_rest 0.15 below the population line). Calm minutes
// (light work in the shade) teach the filter the personal offset; in heat the
// offset is held and a lasting HR excess moves the core (SCI-01, F1).
static void test_core_kalman_hr_offset_and_gating() {
  const float hrRest = 52, ofs = -0.15f;
  CoreKalman truth;  // the process model alone = "true" core of this test
  CoreKalman k;
  k.setProfile(hrRest, 30);
  EcTemp e;
  float hr = NAN;
  for (int i = 0; i < 120; ++i) {
    CoreMinute m;
    m.metWm2 = 100;
    m.wbgt = 26;
    truth.step(m);
    hr = hrRest * (CEST_HR_H0 + CEST_HR_HM * (m.metWm2 - 65) / 100 + CEST_HR_C * (truth.ct() - 37.0f) + ofs);
    m.hrMean = hr;
    m.nTrusted = 30;
    k.step(m);
    TEST_ASSERT_TRUE(k.lastObserved());
    e.step(hr);
  }
  TEST_ASSERT_TRUE(k.lastCalm());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, truth.ct(), k.ct());
  TEST_ASSERT_TRUE(k.hrOffset() < -0.09f);  // learned toward -0.15
  TEST_ASSERT_TRUE(k.var() < 0.0121f);      // SD < 0.11 C after 2 h of HR
  TEST_ASSERT_TRUE(e.ct() < truth.ct() - 0.4f);
  // same profile again: the offset is kept; a new hr_rest resets it
  const float b = k.hrOffset();
  k.setProfile(hrRest, 30);
  TEST_ASSERT_EQUAL_FLOAT(b, k.hrOffset());
  CoreKalman k2 = k;
  k2.setProfile(70, 30);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, k2.hrOffset());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, CEST_OFS_SD0 * CEST_OFS_SD0, k2.hrOffsetVar());

  // Heat the model under-reads (the body is 2 C WBGT hotter than measured, e.g.
  // heavier clothing): not calm, so b is held and HR pulls the core up.
  CoreKalman hotBody = truth, model = truth;  // hotBody = true core; model = process only
  CoreKalman kh = k;
  for (int i = 0; i < 90; ++i) {
    CoreMinute m;
    m.metWm2 = 165;
    m.wbgt = 29;  // below the saturation of the excess term
    model.step(m);
    CoreMinute mt = m;
    mt.wbgt = 31;
    hotBody.step(mt);
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * 1.0f + CEST_HR_C * (hotBody.ct() - 37.0f) + ofs);
    m.nTrusted = 30;
    kh.step(m);
    TEST_ASSERT_FALSE(kh.lastCalm());
  }
  TEST_ASSERT_EQUAL_FLOAT(b, kh.hrOffset());  // held
  const float errModel = fabsf(model.ct() - hotBody.ct());
  TEST_ASSERT_TRUE(errModel > 0.3f);
  TEST_ASSERT_TRUE(fabsf(kh.ct() - hotBody.ct()) < 0.6f * errModel);  // ~half of the error corrected in 90 min

  // a doubled HR minute (PPG locked on a harmonic) is rejected by the 5-SD gate
  CoreKalman a = k, ref = k;
  CoreMinute bad;
  bad.metWm2 = 100;
  bad.wbgt = 26;
  bad.hrMean = 2.0f * hr;
  bad.nTrusted = 30;
  a.step(bad);
  TEST_ASSERT_TRUE(a.lastRejected());
  bad.hrMean = NAN;
  ref.step(bad);
  TEST_ASSERT_EQUAL_FLOAT(ref.ct(), a.ct());
  // fewer than ECT_MIN_TRUSTED_S trusted seconds: no observation
  bad.hrMean = hr;
  bad.nTrusted = ECT_MIN_TRUSTED_S - 1;
  a.step(bad);
  TEST_ASSERT_FALSE(a.lastObserved());
  TEST_ASSERT_FALSE(a.lastRejected());
}

static void test_core_kalman_age() {
  CoreKalman young, old;
  young.setProfile(70, 35);
  old.setProfile(70, 65);
  CoreMinute m;
  m.metWm2 = 165;
  m.wbgt = 29;
  for (int i = 0; i < 90; ++i) {
    young.step(m);
    old.step(m);
  }
  // older workers sweat less and lose less heat through the skin: hotter steady state,
  // by the capped age term
  TEST_ASSERT_FLOAT_WITHIN(0.01f, coreAgeTermC(65), old.steadyState() - young.steadyState());
  TEST_ASSERT_TRUE(old.ct() > young.ct() + 0.8f * coreAgeTermC(65));
  // invalid profile values are ignored
  old.setProfile(NAN, 500);
  const float before = old.steadyState();
  old.step(m);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, before, old.steadyState());
}

// act_lvl unknown (no IMU, no hub "work"): an HR-only ECTemp step; no work level is
// invented (F2).
static void test_core_kalman_unknown_work_is_hr_only() {
  CoreKalman k;
  EcTemp e;
  CoreMinute m;  // metWm2 NAN
  m.wbgt = 33;   // hot site: must not drive the core without a work level
  for (int i = 0; i < 180; ++i) {
    m.hrMean = 75;
    m.nTrusted = 30;
    k.step(m);
    e.step(75);
    TEST_ASSERT_TRUE(k.lastHrOnly());
    TEST_ASSERT_TRUE(k.lastObserved());
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05f, e.ct(), k.ct());  // same model as ECTemp: a seated worker stays cool
  TEST_ASSERT_TRUE(k.ct() < 37.5f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, k.hrOffset());
  TEST_ASSERT_EQUAL_FLOAT(k.ct(), k.steadyState());
  // no HR either: the core stays, its variance grows (random walk)
  const float c0 = k.ct(), v0 = k.var();
  m.hrMean = NAN;
  m.nTrusted = 0;
  for (int i = 0; i < 10; ++i) k.step(m);
  TEST_ASSERT_EQUAL_FLOAT(c0, k.ct());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, v0 + 10 * ECT_GAMMA * ECT_GAMMA, k.var());
  // widen(): at least the prior after a long gap
  k.widen(CEST_P0_SD * CEST_P0_SD);
  TEST_ASSERT_TRUE(k.var() >= CEST_P0_SD * CEST_P0_SD - 1e-6f);
}

// SCI-01-R: a body that heats much less than the JOS-3-fitted model predicts (the
// "simple" body of the review: heavy work at WBGT 32-35 C, true core 38.2-38.8 C,
// the model's Tss 39.4-41.8 C), with SPARSE trusted HR (4 s per minute, as in heavy
// work). The old filter followed the model to 41 C (false danger most of the shift);
// now the saturated excess term stops at 40 C and the gain g learns the weaker heat
// response from HR (down to its floor), so the estimate stays much closer to the body.
static float simpleBodyCoreSS(float wbgt) { return 36.9f + 0.75f + 0.12f * (wbgt > 25 ? wbgt - 25 : 0.0f); }

static void test_core_kalman_divergence_sparse_hr() {
  const float hrRest = 68;
  CoreKalman k;
  k.setProfile(hrRest, 32);
  CoreKalman model = k;  // the process model alone (no HR): the old behaviour's upper bound
  float tc = 37.1f;      // "true" core: first order toward the simple body's steady state
  float maxErr = 0;
  for (int i = 0; i < 240; ++i) {
    CoreMinute m;
    m.metWm2 = 230;
    m.wbgt = 32.0f + 3.0f * (float)i / 240.0f;  // 32 -> 35 C over 4 h
    tc += (simpleBodyCoreSS(m.wbgt) - tc) * (1.0f - expf(-1.0f / 25.0f));
    model.step(m);
    // the body's HR obeys the filter's own HR model at the TRUE core (no offset)
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * (230 - 65) / 100.0f + CEST_HR_C * (tc - 37.0f));
    m.nTrusted = (i % 3 == 2) ? 0 : 4;  // sparse trusted HR, some minutes none
    k.step(m);
    if (i >= 120 && fabsf(k.ct() - tc) > maxErr) maxErr = fabsf(k.ct() - tc);
  }
  TEST_ASSERT_TRUE(model.ct() > tc + 1.0f);    // the model alone is > 1 C high
  TEST_ASSERT_TRUE(model.ct() <= CEST_TSS_MAX + 1e-3f);
  // g learns the weaker heat response once the evidence is strong (round 4: >= CEST_G_EVID_MIN
  // hot HR minutes; below 1 only then), down to CEST_G_MIN_EVID; the rest is left to HR
  TEST_ASSERT_TRUE(k.hotHrMinutes() >= CEST_G_EVID_MIN);
  TEST_ASSERT_TRUE(k.heatGain() < 0.9f);
  TEST_ASSERT_TRUE(maxErr < 0.5f);             // last 2 h: within 0.5 C (the model alone: > 1 C)
  TEST_ASSERT_TRUE(fabsf(k.ct() - tc) < 0.4f * (model.ct() - tc));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, k.hrOffset());  // b held (never calm)

  // the other way: a body that heats MORE than predicted (true rate one class higher):
  // HR pulls up and g grows, so danger is not later than with the model alone
  CoreKalman up, upModel;
  up.setProfile(hrRest, 32);
  upModel.setProfile(hrRest, 32);
  tc = 37.1f;
  int dangerAt = -1, modelDangerAt = -1;
  for (int i = 0; i < 180; ++i) {
    CoreMinute m;
    m.metWm2 = 165;  // the band sees moderate work ...
    m.wbgt = 30;
    upModel.step(m);
    const float tssTrue = coreSteadyStateC(230, 30, 32);  // ... the body does heavy work
    tc += (tssTrue - tc) * (1.0f - expf(-1.0f / CEST_TAU_MIN));
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * (230 - 65) / 100.0f + CEST_HR_C * (tc - 37.0f));
    m.nTrusted = (i % 3 == 2) ? 0 : 6;
    up.step(m);
    if (dangerAt < 0 && up.ct() >= 38.5f) dangerAt = i;
    if (modelDangerAt < 0 && upModel.ct() >= 38.5f) modelDangerAt = i;
  }
  TEST_ASSERT_TRUE(up.heatGain() > 1.0f);
  TEST_ASSERT_TRUE(dangerAt >= 0);
  TEST_ASSERT_TRUE(modelDangerAt < 0 || dangerAt <= modelDangerAt);
}

// SCI-01-R divergence rule: a lasting HR step that the model cannot explain (no heat
// load above the REL, so g has nothing to learn from), > CEST_DIV_Z SD with the same
// sign in >= CEST_DIV_K of the last CEST_DIV_N observed minutes: the next minutes run
// with CEST_Q_DIV x the process variance, so HR re-acquires the core faster.
static void test_core_kalman_divergence_rule() {
  const float hrRest = 70;
  CoreKalman k;
  k.setProfile(hrRest, 35);
  CoreMinute m;
  m.metWm2 = 165;
  m.wbgt = 22;  // below the REL: E = 0
  for (int i = 0; i < 120; ++i) {
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * 1.0f + CEST_HR_C * (k.ct() - 37.0f));
    m.nTrusted = 30;
    k.step(m);
    TEST_ASSERT_FALSE(k.lastDiverging());
  }
  const float c0 = k.ct();
  CoreKalman slow = k;  // the same filter, HR only every other minute: no divergence
  int firstDiv = -1;
  for (int i = 0; i < 10; ++i) {
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * 1.0f + CEST_HR_C * (c0 + 1.0f - 37.0f));  // +1 C
    k.step(m);
    if (firstDiv < 0 && k.lastDiverging()) {
      firstDiv = i;
      TEST_ASSERT_EQUAL_FLOAT(CEST_Q_DIV, k.lastQScale());
    }
  }
  TEST_ASSERT_TRUE(firstDiv >= CEST_DIV_K && firstDiv <= CEST_DIV_N);  // after K big minutes
  TEST_ASSERT_TRUE(k.var() > slow.var());  // the inflated process variance
  // (b is held in non-calm minutes, its uncertainty limits the pull: ~0.5 C of the 1 C in 10 min)
  TEST_ASSERT_TRUE(k.ct() > c0 + 0.3f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, k.hrOffset());  // not calm (moderate work): b held
  // a single big minute among normal ones does not count as divergence
  for (int i = 0; i < 10; ++i) {
    m.hrMean = hrRest * (CEST_HR_H0 + CEST_HR_HM * 1.0f + CEST_HR_C * (slow.ct() + (i == 3 ? 1.0f : 0.0f) - 37.0f));
    slow.step(m);
    TEST_ASSERT_FALSE(slow.lastDiverging());
  }
}

// ---- round 4 helpers ---------------------------------------------------------------
// The filter's own HR model at a given core (HR / hr_rest = H0 + HM (M-65)/100 + c (Tc-37) + ofs).
static float hrOfModel(float hrRest, float met, float tc, float ofs = 0.0f) {
  return hrRest * (CEST_HR_H0 + CEST_HR_HM * (met - 65.0f) / 100.0f + CEST_HR_C * (tc - 37.0f) + ofs);
}
// The core the danger rule uses (ArmbandApp::coreDangerEst): the filter once its g < 1 is
// established, else the higher of the filter and its g >= 1 twin.
static float dangerCore(const CoreKalman& k, const CoreKalman& up) {
  return k.heatGainEstablished() || up.ct() < k.ct() ? k.ct() : up.ct();
}

// SCI-01-R: the 5-SD gate must not reject a lasting change for ever: after
// CEST_GATE_WIDEN gated minutes in a row the core variance is widened to the prior
// and the next HR minute can pass; a single gated minute changes nothing. Round 4
// (FW-ARTIFACT): only PLAUSIBLE minutes count: a doubled HR (2.2 x) fails the
// plausibility bound and never widens the gate.
static void test_core_kalman_gate_widens() {
  CoreKalman k;
  k.setProfile(70, 35);
  CoreMinute m;
  m.metWm2 = 230;  // heavy work in the shade (WBGT below the REL: no heat-load excess)
  m.wbgt = 25;
  m.hrMean = hrOfModel(70, 230, 37.9f);
  m.nTrusted = 30;
  for (int i = 0; i < 120; ++i) k.step(m);  // settled, small variance
  TEST_ASSERT_TRUE(k.var() < 0.02f);
  CoreMinute dbl = m;
  dbl.hrMean = 2.2f * m.hrMean;  // a doubled HR: implausible, not "gated"
  for (int i = 0; i < 5; ++i) {
    k.step(dbl);
    TEST_ASSERT_TRUE(k.lastRejected());
    TEST_ASSERT_TRUE(k.lastImplausible());
    TEST_ASSERT_EQUAL_UINT8(0, k.gatedRun());
  }
  TEST_ASSERT_TRUE(k.var() < 0.02f);  // no widening
  CoreMinute bad = m;
  bad.hrMean = 1.45f * m.hrMean;  // plausible, but far outside the 5-SD gate
  k.step(bad);
  TEST_ASSERT_TRUE(k.lastRejected());
  TEST_ASSERT_FALSE(k.lastImplausible());
  TEST_ASSERT_TRUE(k.var() < 0.02f);  // one gated minute: no widening
  k.step(bad);
  TEST_ASSERT_TRUE(k.lastRejected());
  TEST_ASSERT_EQUAL_UINT8(2, k.gatedRun());
  TEST_ASSERT_TRUE(k.var() >= CEST_P0_SD * CEST_P0_SD - 1e-6f);  // widened to the prior
  k.step(m);  // back to normal: accepted, the run is reset
  TEST_ASSERT_TRUE(k.lastObserved());
  TEST_ASSERT_EQUAL_UINT8(0, k.gatedRun());
}

// FW-FIT-LOW / FW-METLO: a LOW HR in the heat that is NOT a weak heat response. Heavy work at
// WBGT 30, the body heats exactly as the model (g = 1), sparse trusted HR (4 s in 2 of 3 min),
// but its HR reads low: (a) a personal offset b = -0.10 / -0.20 not learned (no calm
// minutes), (b) the profile says hr_rest 70 while the body's is 55. Round 3 let that HR
// deficit pull g to its floor and the core under the danger line (b -0.10: 6 min, hr_rest:
// 38 min late in this test). Now g stays at 1 until the evidence is strong, the floor holds
// most of Tc (CEST_G_FLOOR_COND), and the danger rule uses the g >= 1 twin until a g < 1 is
// established. HR level alone cannot tell (b) from a body that makes less heat (met_lo), so
// the hr_rest case is still late (about 20 min; the round-2 filter, g fixed: about 7 min):
// ALGORITHMS 4.1, limit 16.
static void test_core_kalman_low_hr_in_heat_danger_guard() {
  struct Case {
    float bodyHrRest, profHrRest, ofs;
    int maxLate, maxMissed;
    float twinTol;
  };
  const Case cases[] = {{68, 68, -0.10f, 3, 3, 0.25f}, {68, 68, -0.20f, 8, 8, 0.45f}, {55, 70, 0.0f, 25, 25, 1.0f}};
  for (const Case& cs : cases) {
    CoreKalman k, up(true), truth;
    k.setProfile(cs.profHrRest, 35);
    up.setProfile(cs.profHrRest, 35);
    truth.setProfile(cs.profHrRest, 35);
    int tDanger = -1, kDanger = -1, missed = 0;
    bool gHeldEarly = true;
    for (int i = 0; i < 200; ++i) {
      CoreMinute m;
      m.metWm2 = 230;
      m.wbgt = 30;
      truth.step(m);  // the process model alone = the true core (g = 1)
      m.hrMean = hrOfModel(cs.bodyHrRest, 230, truth.ct(), cs.ofs);
      m.nTrusted = (i % 3 == 2) ? 0 : 4;
      k.step(m);
      up.step(m);
      if (k.hotHrMinutes() < CEST_G_EVID_MIN && k.heatGain() < CEST_G_MIN - 1e-4f) gHeldEarly = false;
      const float d = dangerCore(k, up);
      if (tDanger < 0 && truth.ct() >= 38.5f) tDanger = i;
      if (kDanger < 0 && d >= 38.5f) kDanger = i;
      if (truth.ct() >= 38.5f && d < 38.5f) ++missed;
      TEST_ASSERT_TRUE(up.heatGain() >= CEST_G_MIN - 1e-4f);  // the twin never below 1
    }
    TEST_ASSERT_TRUE(gHeldEarly);  // g >= 1 on weak evidence
    TEST_ASSERT_TRUE(tDanger > 0 && kDanger >= 0);
    TEST_ASSERT_TRUE(kDanger - tDanger <= cs.maxLate);
    TEST_ASSERT_TRUE(missed <= cs.maxMissed);
    if (kDanger - tDanger > cs.maxLate || missed > cs.maxMissed || fabsf(up.ct() - truth.ct()) >= cs.twinTol)
      printf("low-hr case hr_rest %.0f/%.0f ofs %.2f: late %d missed %d twin err %.2f\n", cs.bodyHrRest,
             cs.profHrRest, cs.ofs, kDanger - tDanger, missed, up.ct() - truth.ct());
    TEST_ASSERT_TRUE(fabsf(up.ct() - truth.ct()) < cs.twinTol);  // the twin stays nearer the true core
  }
}

// FW-SCI01 / FW-METLO: g < 1 needs strong evidence. A young body that heats much less than
// the model (the review's "simple" body): g stays at 1 for the first CEST_G_EVID_MIN hot HR
// minutes, then may fall to CEST_G_MIN_EVID; an older body (> CEST_G_AGE_LOCK) never gets g < 1.
static void test_core_kalman_g_needs_strong_evidence() {
  for (int old = 0; old < 2; ++old) {
    const float age = old ? 60.0f : 30.0f;
    CoreKalman k;
    k.setProfile(68, age);
    float tc = 37.1f;
    bool below1Early = false;
    for (int i = 0; i < 240; ++i) {
      CoreMinute m;
      m.metWm2 = 230;
      m.wbgt = 32.0f;
      tc += (simpleBodyCoreSS(m.wbgt) - tc) * (1.0f - expf(-1.0f / 25.0f));
      m.hrMean = hrOfModel(68, 230, tc);
      m.nTrusted = (i % 3 == 2) ? 0 : 4;
      k.step(m);
      if (k.hotHrMinutes() < CEST_G_EVID_MIN && k.heatGain() < CEST_G_MIN - 1e-4f) below1Early = true;
    }
    TEST_ASSERT_FALSE(below1Early);
    TEST_ASSERT_TRUE(k.hotHrMinutes() >= CEST_G_EVID_MIN);
    if (old) {
      TEST_ASSERT_TRUE(k.heatGain() >= CEST_G_MIN - 1e-4f);
      TEST_ASSERT_EQUAL_FLOAT(CEST_G_MIN, k.heatGainFloor());
      TEST_ASSERT_FALSE(k.heatGainEstablished());
    } else {
      TEST_ASSERT_TRUE(k.heatGain() < 0.9f);
      TEST_ASSERT_EQUAL_FLOAT(CEST_G_MIN_EVID, k.heatGainFloor());
    }
  }
  // a new hr_rest (another worker) resets the evidence
  CoreKalman k;
  k.setProfile(68, 30);
  CoreMinute m;
  m.metWm2 = 230;
  m.wbgt = 31;
  for (int i = 0; i < 40; ++i) {
    m.hrMean = hrOfModel(68, 230, k.ct());
    m.nTrusted = 30;
    k.step(m);
  }
  TEST_ASSERT_TRUE(k.hotHrMinutes() >= 30);
  k.setProfile(80, 30);
  TEST_ASSERT_EQUAL_UINT16(0, k.hotHrMinutes());
  TEST_ASSERT_EQUAL_FLOAT(1.0f, k.heatGain());
}

// FW-ARTIFACT: a PERSISTENT artifact on trusted HR (156 minutes): a doubled HR at light work
// and at rest (a diastolic peak or harmonic taken as the beat: ALGORITHMS 2 and limit 1), a
// half-rate lock and a cadence lock at 105 bpm in heavy work. Every such minute fails the
// plausibility bound, is evidence for nothing (no gate widening, no divergence, no g), and the
// core follows the heat-balance model: no false danger, no lost danger. (Round 3: doubled HR
// gave false danger once the gate had widened; the cadence lock read 2.4 C low.)
static void test_core_kalman_persistent_hr_artifact() {
  const float hrRest = 68;
  for (int kind = 0; kind < 4; ++kind) {
    const float met = kind == 0 ? 100.0f : (kind == 1 ? 65.0f : 230.0f);
    const float w = kind <= 1 ? 26.0f : 30.0f;
    CoreKalman k, up(true), truth;
    k.setProfile(hrRest, 35);
    up.setProfile(hrRest, 35);
    truth.setProfile(hrRest, 35);
    int falseDanger = 0, missed = 0, impl = 0;
    for (int i = 0; i < 196; ++i) {
      CoreMinute m;
      m.metWm2 = met;
      m.wbgt = w;
      truth.step(m);
      float hr = hrOfModel(hrRest, met, truth.ct());
      if (i >= 40) hr = kind <= 1 ? 2.0f * hr : (kind == 2 ? 0.5f * hr : 105.0f);
      m.hrMean = hr;
      m.nTrusted = 30;
      k.step(m);
      up.step(m);
      if (i >= 40) {
        TEST_ASSERT_TRUE(k.lastImplausible());
        TEST_ASSERT_TRUE(k.lastRejected());
        TEST_ASSERT_FALSE(k.lastObserved());
        TEST_ASSERT_EQUAL_UINT8(0, k.gatedRun());
        TEST_ASSERT_FALSE(k.lastDiverging());
        ++impl;
      }
      const float d = dangerCore(k, up);
      if (d >= 38.5f && truth.ct() < 38.5f) ++falseDanger;
      if (truth.ct() >= 38.5f && d < 38.5f) ++missed;
    }
    TEST_ASSERT_EQUAL(156, impl);
    TEST_ASSERT_EQUAL(0, falseDanger);
    TEST_ASSERT_EQUAL(0, missed);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, truth.ct(), k.ct());
  }
  // HR-only minutes (no work level) use the same bound
  CoreKalman h;
  CoreMinute m;
  m.hrMean = 75;
  m.nTrusted = 30;
  for (int i = 0; i < 30; ++i) h.step(m);
  const float c0 = h.ct();
  m.hrMean = 150;  // doubled
  for (int i = 0; i < 60; ++i) {
    h.step(m);
    TEST_ASSERT_TRUE(h.lastImplausible());
    TEST_ASSERT_EQUAL_UINT8(0, h.gatedRun());
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, c0, h.ct());
}

// FW-BOOT: a reboot during heavy work on a hot worker (true core 38.6 C). The start state is
// unknown: P0 SD CEST_P0_BOOT_SD, so the first HR minutes set the core (round 3: SD 0.3, the
// 37.1 C prior plus model steps, danger 8-25 min late). Danger within 2 minutes of the first
// trusted-HR minute, warning (core + SD) at once.
static void test_core_kalman_boot_hot_worker() {
  const int every[] = {1, 3, 10};
  for (int e : every) {
    CoreKalman k, up(true);
    k.setProfile(68, 35);
    up.setProfile(68, 35);
    k.widen(CEST_P0_BOOT_SD * CEST_P0_BOOT_SD);
    up.widen(CEST_P0_BOOT_SD * CEST_P0_BOOT_SD);
    float tc = 38.6f;
    int dangerAt = -1, warnAt = -1;
    for (int i = 0; i < 30; ++i) {
      CoreMinute m;
      m.metWm2 = 230;
      m.wbgt = 30;
      tc += (coreSteadyStateC(230, 30, 35) - tc) * (1.0f - expf(-1.0f / CEST_TAU_MIN));
      if (i % e == 0) {
        m.hrMean = hrOfModel(68, 230, tc);
        m.nTrusted = 30;
      }
      k.step(m);
      up.step(m);
      if (warnAt < 0 && k.ct() + sqrtf(k.var()) >= 38.0f) warnAt = i + 1;
      if (dangerAt < 0 && dangerCore(k, up) >= 38.5f) dangerAt = i + 1;
    }
    TEST_ASSERT_EQUAL(1, warnAt);
    TEST_ASSERT_TRUE(dangerAt >= 1 && dangerAt <= 2);
  }
}


// Armband without an IMU, seated, trusted HR, on a hot site (site env WBGT 33):
// no "core" reason from an invented work level (F2).
static void test_armband_app_no_imu_rest() {
  FakeClock clk;
  CaptureOut out;
  FakePpg ppg(&clk);  // 72 bpm, worker hr_rest 70 (default): seated
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  AppConfig cfg;
  cfg.devId = "arm-05";
  ArmbandApp app(h, cfg);
  app.begin();
  bool coreReason = false;
  for (uint32_t k = 0; clk.ms < 90u * 60000u; ++k) {
    if (k % 3000 == 0) {  // site env every 60 s
      char env[200];
      snprintf(env, sizeof(env),
               "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":%.0f,\"amb\":34.0,"
               "\"rh\":56.0,\"globe\":45.0,\"wbgt\":33.0,\"hi\":41.2}",
               (double)(1797382800000ull + clk.ms));
      app.onCommand(env);
    }
    clk.ms += 20;
    app.loop();
    if (app.why() & WHY_CORE) coreReason = true;
  }
  TEST_ASSERT_FALSE(coreReason);
  TEST_ASSERT_FALSE(app.coreNull());  // trusted HR: core is still estimated (HR-only)
  TEST_ASSERT_TRUE(app.coreKalman().lastHrOnly());
  TEST_ASSERT_TRUE(app.coreEst() < 37.6f);
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(d["core"].isNull());
  TEST_ASSERT_TRUE(d["act_lvl"].isNull());
}

// Armband with no sensor at all (and no site env): no trusted HR and no work
// level, so core / core_var / psi are null (F2), from the FIRST telemetry on
// (review BOOT-CORE: the band used to send the prior 37.1 C, core_var 0.09, for
// the first CORE_STALE_MS after boot), and they stay null.
static void test_armband_app_no_sensors_core_null() {
  FakeClock clk;
  CaptureOut out;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  AppConfig cfg;
  cfg.devId = "arm-06";
  ArmbandApp app(h, cfg);
  app.begin();
#if CORE_EST_MODE == 1
  TEST_ASSERT_TRUE(app.coreNull());
  TEST_ASSERT_TRUE(out.logged("core null"));
#endif
  bool coreReason = false, everNumber = false;
  int tel = 0;
  while (clk.ms < 60u * 60000u) {
    clk.ms += 200;
    app.loop();
    if (app.why() & WHY_CORE) coreReason = true;
    if (out.count("telemetry") != tel) {  // every telemetry line, the first one (t = 2 s) included
      tel = out.count("telemetry");
      JsonDocument d;
      deserializeJson(d, out.last("telemetry"));
      if (!d["core"].isNull() || !d["core_var"].isNull() || !d["psi"].isNull()) everNumber = true;
    }
  }
  TEST_ASSERT_FALSE(coreReason);
  TEST_ASSERT_TRUE(tel > 1000);
#if CORE_EST_MODE == 1
  TEST_ASSERT_FALSE(everNumber);
  TEST_ASSERT_TRUE(app.coreNull());
  TEST_ASSERT_FALSE(out.logged("core estimate"));  // never started
#endif
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
#if CORE_EST_MODE == 1
  TEST_ASSERT_TRUE(d["core"].isNull());
  TEST_ASSERT_TRUE(d["core_var"].isNull());
#endif
  TEST_ASSERT_TRUE(d["psi"].isNull());
  TEST_ASSERT_EQUAL_STRING("ok", d["risk"]);
}

// REG-REMOVED: a removed band drops body reasons at once, not after the 120 s hold.
static void test_risk_removed_drops_body_reasons_at_once() {
  RiskEngine r;
  RiskInputs in;
  in.core = 38.7f;  // danger from core
  in.coreVar = 0.01f;
  uint32_t t = 0;
  for (; t <= 31000; t += 1000) r.update(in, t);
  TEST_ASSERT_EQUAL(Risk::Danger, r.level());
  TEST_ASSERT_TRUE(r.why() & WHY_CORE);
  Risk p, n;
  r.takeChange(p, n);
  in.removed = true;  // the estimate is still passed in, but a removed band measures no body
  r.update(in, t);
  TEST_ASSERT_EQUAL(Risk::Ok, r.level());
  TEST_ASSERT_EQUAL_UINT8(0, r.why());
  TEST_ASSERT_TRUE(r.takeChange(p, n));
  TEST_ASSERT_EQUAL(Risk::Danger, p);
  TEST_ASSERT_EQUAL(Risk::Ok, n);
  // with an environment reason (heat index warning): falls to that level, why = hi only
  RiskEngine e;
  RiskInputs ei;
  ei.core = 38.7f;
  ei.coreVar = 0.01f;
  ei.hi = 42.0f;
  for (t = 0; t <= 31000; t += 1000) e.update(ei, t);
  TEST_ASSERT_EQUAL(Risk::Danger, e.level());
  TEST_ASSERT_EQUAL_UINT8(WHY_CORE, e.why());
  ei.removed = true;
  e.update(ei, t);
  TEST_ASSERT_EQUAL(Risk::Warning, e.level());
  TEST_ASSERT_EQUAL_UINT8(WHY_HI, e.why());
  for (t += 1000; t <= 200000; t += 1000) {
    e.update(ei, t);
    TEST_ASSERT_EQUAL_UINT8(0, e.why() & WHY_BODY);
    TEST_ASSERT_EQUAL(Risk::Warning, e.level());
  }
  // worn again with the core still high: danger needs the usual 30 s
  ei.removed = false;
  for (t = 201000; t < 230000; t += 1000) e.update(ei, t);
  TEST_ASSERT_EQUAL(Risk::Warning, e.level());
  for (; t <= 232000; t += 1000) e.update(ei, t);
  TEST_ASSERT_EQUAL(Risk::Danger, e.level());
}

static void test_risk_workload_rule_and_core_danger() {
  RiskEngine r;
  RiskInputs in;
  in.workload = true;  // NIOSH 1-h TWA above the REL, nothing else
  uint32_t t = 0;
  for (; t <= 31000; t += 1000) r.update(in, t);
#if RISK_WORKLOAD_RULE
  TEST_ASSERT_EQUAL(Risk::Warning, r.level());
  TEST_ASSERT_EQUAL_UINT8(WHY_WBGT, r.why());
#else
  TEST_ASSERT_EQUAL(Risk::Ok, r.level());
#endif
#if !RISK_CORE_DANGER_ON_UPPER
  // core danger needs the estimate itself >= 38.5; core + SD only lifts caution / warning
  RiskEngine c;
  RiskInputs ci;
  ci.core = 38.45f;
  ci.coreVar = 0.01f;  // core + SD = 38.55
  for (t = 0; t <= 31000; t += 1000) c.update(ci, t);
  TEST_ASSERT_EQUAL(Risk::Warning, c.level());
  TEST_ASSERT_EQUAL_UINT8(WHY_CORE, c.why());
  ci.core = 38.55f;
  for (; t <= 63000; t += 1000) c.update(ci, t);
  TEST_ASSERT_EQUAL(Risk::Danger, c.level());
#endif
}

// "cool" with on:true needs a string target of 1..23 chars (DEV_ID_MAX - 1).
static void test_cool_target_validation() {
  Command c;
  const char* bad[] = {
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":\"\"}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":7}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":null}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":\"arm-0123456789abcdefghij\"}",  // 24
  };
  for (const char* b : bad) {
    TEST_ASSERT_FALSE_MESSAGE(parseCommand(b, c), b);
    TEST_ASSERT_EQUAL(CmdType::Invalid, c.type);
    TEST_ASSERT_NOT_NULL(c.err);
  }
  TEST_ASSERT_TRUE(
      parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":\"arm-0123456789abcdefghi\"}", c));
  TEST_ASSERT_EQUAL(CmdType::Cool, c.type);
  TEST_ASSERT_TRUE(c.hasTarget);
  TEST_ASSERT_EQUAL_STRING("arm-0123456789abcdefghi", c.target);  // 23 chars, not cut
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":false}", c));  // stop: no target needed
  TEST_ASSERT_EQUAL(CmdType::Cool, c.type);
  TEST_ASSERT_FALSE(c.hasTarget);
  // the robot logs and does not move
  FakeClock clk;
  CaptureOut out;
  FakeFan fan;
  hal::RobotHal h{};
  h.clock = &clk;
  h.out = &out;
  h.fan = &fan;
  AppConfig rc;
  rc.devId = "robot-01";
  RobotApp app(h, rc);
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cool\",\"on\":true,\"target\":\"\"}");
  TEST_ASSERT_TRUE(out.logged("bad cmd cool"));
  TEST_ASSERT_TRUE(out.logged("1-23 chars"));
  TEST_ASSERT_EQUAL(RobotMode::Idle, app.mode());
}

// =============================================================================
// fall gate: putting the band on (at boot or after "removed") is no fall
// =============================================================================
struct ScriptPpg : hal::IPpgSensor {
  FakeClock* clk;
  SynthPpg synth{75};
  bool onSkin = true;
  uint32_t lastMs = 0;
  explicit ScriptPpg(FakeClock* c) : clk(c) {}
  bool begin() override {
    lastMs = clk->ms;
    return true;
  }
  uint16_t sampleRateHz() override { return 25; }
  size_t read(hal::PpgSample* out, size_t max) override {
    size_t k = 0;
    while (k < max && lastMs + 40 <= clk->ms) {
      lastMs += 40;
      const uint32_t v = synth.next();
      out[k].red = 0;
      out[k].ir = onSkin ? v : 1500u;  // off skin: no reflected light
      ++k;
    }
    return k;
  }
};

struct ScriptSkin : hal::ITempSensor {
  float c = 34.0f;
  bool begin() override { return true; }
  bool read(float& v) override {
    v = c;
    return true;
  }
};

struct ScriptImu : hal::IImu {
  bool still = false;               // band lying on a table
  std::vector<hal::ImuSample> seq;  // played first
  size_t qi = 0;
  int i = 0;
  bool begin() override { return true; }
  bool read(hal::ImuSample& s) override {
    ++i;
    if (qi < seq.size()) {
      s = seq[qi++];
      return true;
    }
    s = still ? imu(1, 0, 0) : imu(1.0f + 0.03f * (float)sin(i * 0.5), 0, 0);
    return true;
  }
  void dropImpactStill() {  // free fall 320 ms, impact 3.35 g, still 4 s: a fall pattern
    seq.clear();
    qi = 0;
    for (int k = 0; k < 8; ++k) seq.push_back(imu(0.1f, 0, 0));
    seq.push_back(imu(2.5f, 2.0f, 1.0f));
    for (int k = 0; k < 100; ++k) seq.push_back(imu(0.1f, 0.05f, 0.99f));
  }
};

static void runApp(ArmbandApp& app, FakeClock& clk, uint32_t ms) {
  const uint32_t end = clk.ms + ms;
  while (clk.ms < end) {
    clk.ms += 20;
    app.loop();
  }
}

static int countLogs(const CaptureOut& out, const char* needle) {
  int n = 0;
  for (const std::string& l : out.logs)
    if (l.find(needle) != std::string::npos) ++n;
  return n;
}

// Identical 25 Hz input through both paths, including a fall and an active alarm.
static void test_live_motion_keeps_full_reports_and_events_identical() {
  CaptureOut out[2];
  for (int mode = 0; mode < 2; ++mode) {
    FakeClock clk;
    ScriptPpg ppg(&clk);
    ScriptSkin skin;
    ScriptImu im;
    hal::ArmbandHal h{};
    h.clock = &clk;
    h.out = &out[mode];
    h.ppg = &ppg;
    h.skin = &skin;
    h.imu = &im;
    AppConfig cfg;
    cfg.motionPeriodMs = mode ? 250 : 0;
    ArmbandApp app(h, cfg);
    app.begin();
    for (clk.ms = 10; clk.ms <= 80000; clk.ms += 10) {
      if (clk.ms == 60010) im.dropImpactStill();
      app.loop();
    }
  }
  TEST_ASSERT_EQUAL(0, out[0].count("motion"));
  TEST_ASSERT_EQUAL(313, out[1].count("motion"));
  TEST_ASSERT_EQUAL(40, out[1].count("telemetry"));
  TEST_ASSERT_TRUE(out[0].count("event", "\"ev\":\"fall\"") > 0);
  size_t j = 0;
  uint32_t base = 0, seq = 0, extra = 0;
  for (size_t i = 0; i < out[1].msgs.size(); ++i) {
    JsonDocument d;
    TEST_ASSERT_FALSE(deserializeJson(d, out[1].msgs[i].c_str()));
    if (out[1].types[i] == "motion") {
      TEST_ASSERT_EQUAL_UINT32(base, d["base_seq"].as<uint32_t>());
      if (d["vitals"].is<JsonObject>()) {
        ++extra;
        TEST_ASSERT_EQUAL_UINT32(1000, (d["ts"].as<uint64_t>() - 1797382800000ull) % 2000);
        TEST_ASSERT_TRUE(d["vitals"]["hr_ok"].is<bool>());
        TEST_ASSERT_TRUE(d["vitals"]["skin"].is<float>() || d["state"] == "removed");
      }
      ++seq;
      TEST_ASSERT_EQUAL_UINT32(seq, d["seq"].as<uint32_t>());
      TEST_ASSERT_EQUAL(3, d["acc"].size());
      TEST_ASSERT_TRUE(d["hr"].isNull());
    } else {
      if (out[1].types[i] == "telemetry") base = d["seq"].as<uint32_t>();
      TEST_ASSERT_TRUE(j < out[0].msgs.size());
      TEST_ASSERT_EQUAL_STRING(out[0].msgs[j].c_str(), out[1].msgs[i].c_str());
      ++j;
    }
  }
  TEST_ASSERT_EQUAL(39, extra);
  TEST_ASSERT_EQUAL(out[0].msgs.size(), j);
}

static void test_armband_app_fall_gate_boot_and_worn() {
  FakeClock clk;
  CaptureOut out;
  ScriptPpg ppg(&clk);
  ScriptSkin skin;
  ScriptImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.skin = &skin;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-05";
  ArmbandApp app(h, cfg);
  app.begin();
  const char* kFall = "\"ev\":\"fall\"";
  // 1. strapping the band on right after boot: drop + impact + stillness
  runApp(app, clk, 2000);
  TEST_ASSERT_TRUE(app.fallGated());
  im.dropImpactStill();
  runApp(app, clk, 8000);
  TEST_ASSERT_EQUAL(0, out.count("event", kFall));
  TEST_ASSERT_EQUAL(1, countLogs(out, "fall ignored"));
  runApp(app, clk, 50000);  // t = 60 s, working
  TEST_ASSERT_FALSE(app.fallGated());
  // 2. band taken off: PPG off skin, still on a table, skin cooling 1.5 C/min
  ppg.onSkin = false;
  im.still = true;
  const uint32_t off = clk.ms;
  while (out.count("event", "\"ev\":\"removed\"") == 0 && clk.ms < off + 90000u) {
    skin.c = 34.0f - 1.5f * (float)(clk.ms - off) / 60000.0f;
    runApp(app, clk, 20);
  }
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"removed\""));
  runApp(app, clk, 30000);
  // 3. put back on: on skin for 5 s -> "worn"; the strapping looks like a fall
  ppg.onSkin = true;
  skin.c = 34.0f;
  im.still = false;
  const uint32_t on = clk.ms;
  while (out.count("event", "\"ev\":\"worn\"") == 0 && clk.ms < on + 30000u) runApp(app, clk, 20);
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"worn\""));
  const uint32_t wornAt = clk.ms;
  runApp(app, clk, 2000);
  im.dropImpactStill();
  runApp(app, clk, 8000);
  TEST_ASSERT_EQUAL(0, out.count("event", kFall));
  TEST_ASSERT_EQUAL(2, countLogs(out, "fall ignored"));
  TEST_ASSERT_TRUE(app.fallGated());
  // 4. after the gate a real fall is reported
  runApp(app, clk, FALL_GATE_AFTER_WORN_MS - (clk.ms - wornAt) + 5000u);
  TEST_ASSERT_FALSE(app.fallGated());
  im.dropImpactStill();
  runApp(app, clk, 8000);
  TEST_ASSERT_EQUAL(1, out.count("event", kFall));
}

// BOOT-CORE: with a working IMU the core is null until the first 1-min core step
// with a work level, then it is estimated (never the bare prior before that).
static void test_armband_app_core_null_until_first_body_minute() {
  FakeClock clk;
  CaptureOut out;
  FakeImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-07";
  ArmbandApp app(h, cfg);
  app.begin();
  runApp(app, clk, 2500);
  TEST_ASSERT_TRUE(out.count("telemetry") >= 1);
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
#if CORE_EST_MODE == 1
  TEST_ASSERT_TRUE(d["core"].isNull());  // no core step yet: no prior sent as an estimate
  TEST_ASSERT_TRUE(d["core_var"].isNull());
  TEST_ASSERT_TRUE(d["psi"].isNull());
  runApp(app, clk, 50000);  // t = 52.5 s: the work level is known, still before the first step
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(d["act_lvl"].isNull());
  TEST_ASSERT_TRUE(d["core"].isNull());
#endif
  runApp(app, clk, 12000);  // t = 64.5 s: the first step (60 s) had a work level
  deserializeJson(d, out.last("telemetry"));
#if CORE_EST_MODE == 1
  // Round 4 (review FW-BOOT): the work level alone carries no core information. No PPG
  // here, so core stays null until CEST_BOOT_NO_HR_MIN minutes with a work level, then the
  // model alone. Light arm motion, no WBGT: not a hot start, so the normal prior SD.
  TEST_ASSERT_TRUE(d["core"].isNull());
  runApp(app, clk, (uint32_t)(CEST_BOOT_NO_HR_MIN - 2) * 60000u);
  TEST_ASSERT_TRUE(app.coreNull());
  runApp(app, clk, 2u * 60000u);
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(app.coreNull());
  TEST_ASSERT_TRUE(out.logged("core estimate starts: 10 min of work level without trusted HR"));
  TEST_ASSERT_FALSE(out.logged("core start: work or heat"));
  TEST_ASSERT_TRUE(d["core_var"].as<float>() < 0.2f);
#endif
  TEST_ASSERT_FALSE(d["core"].isNull());
  TEST_ASSERT_FALSE(d["core_var"].isNull());
}

// FW-BOOT: with trusted HR the core starts on the first accepted HR minute.
static void test_armband_app_core_starts_on_first_hr_minute() {
#if CORE_EST_MODE == 1
  FakeClock clk;
  CaptureOut out;
  FakePpg ppg(&clk);
  FakeImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-09";
  ArmbandApp app(h, cfg);
  app.begin();
  // a reboot in the noon heat (site WBGT 33 C, above the REL of light work): a hot start
  app.onCommand(
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":1797382800000,\"amb\":34.0,"
      "\"rh\":56.0,\"globe\":45.0,\"wbgt\":33.0,\"hi\":41.2}");
  runApp(app, clk, 55000);
  TEST_ASSERT_TRUE(app.coreNull());
  runApp(app, clk, 3u * 60000u);
  TEST_ASSERT_FALSE(app.coreNull());
  TEST_ASSERT_TRUE(out.logged("core start: work or heat at the first minute"));
  TEST_ASSERT_TRUE(out.logged("core estimate starts: first trusted-HR minute"));
  TEST_ASSERT_TRUE(app.coreKalman().lastObserved() || app.coreKalman().steps() > 1);
  TEST_ASSERT_TRUE(app.coreEstVar() < 0.25f);  // the HR minute narrowed the wide boot SD
#endif
}

// REG-REMOVED: danger from the core estimate, then the band is taken off (PPG
// off skin, arm still, skin cooling): the NEXT telemetry after the "removed"
// event has no body reason and no danger (no 120 s hold of the latched "core").
static void test_armband_app_removed_drops_body_reasons() {
  FakeClock clk;
  CaptureOut out;
  ScriptPpg ppg(&clk);
  ScriptSkin skin;
  ScriptImu im;
  ppg.onSkin = false;  // loose band on a working arm: no trusted HR, worn (the arm moves)
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.skin = &skin;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-08";
  ArmbandApp app(h, cfg);
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":70,\"age\":35,\"work\":\"heavy\"}");
  // hot site, heavy work: the heat-balance estimate rises to danger without HR
  uint32_t lastEnv = 0;
  bool first = true;
  while (app.risk() != Risk::Danger && clk.ms < 120u * 60000u) {
    if (first || clk.ms - lastEnv >= 30000u) {
      char env[200];
      snprintf(env, sizeof(env),
               "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":%.0f,\"amb\":34.0,"
               "\"rh\":56.0,\"globe\":48.0,\"wbgt\":35.0,\"hi\":41.2}",
               (double)(1797382800000ull + clk.ms));
      app.onCommand(env);
      lastEnv = clk.ms;
      first = false;
    }
    runApp(app, clk, 1000);
  }
  TEST_ASSERT_EQUAL(Risk::Danger, app.risk());
  TEST_ASSERT_TRUE(app.why() & WHY_CORE);
  // take it off: still on a table, skin cooling 1.5 C/min
  im.still = true;
  const uint32_t off = clk.ms;
  while (out.count("event", "\"ev\":\"removed\"") == 0 && clk.ms < off + 90000u) {
    skin.c = 34.0f - 1.5f * (float)(clk.ms - off) / 60000.0f;
    runApp(app, clk, 20);
  }
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"removed\""));
  const int tel = out.count("telemetry");
  while (out.count("telemetry") == tel) runApp(app, clk, 20);
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_EQUAL_STRING("removed", d["state"]);
  for (JsonVariantConst w : d["why"].as<JsonArrayConst>()) {
    TEST_ASSERT_TRUE_MESSAGE(strcmp(w.as<const char*>(), "core") != 0, "core in why after removed");
    TEST_ASSERT_TRUE_MESSAGE(strcmp(w.as<const char*>(), "psi") != 0, "psi in why after removed");
    TEST_ASSERT_TRUE_MESSAGE(strcmp(w.as<const char*>(), "hr") != 0, "hr in why after removed");
    TEST_ASSERT_TRUE_MESSAGE(strcmp(w.as<const char*>(), "skin") != 0, "skin in why after removed");
  }
  TEST_ASSERT_EQUAL_STRING("warning", d["risk"]);  // WBGT 35 > 30 (heavy): environment-only level
  TEST_ASSERT_EQUAL(0, app.why() & WHY_BODY);
  TEST_ASSERT_TRUE(out.count("event", "\"prev\":\"danger\"") >= 1);  // the drop is an event at once
#if CORE_EST_MODE == 1
  // FW-REMOVED-CORE: while removed, core and core_var are null (no trusted value for the body)
  TEST_ASSERT_TRUE(d["core"].isNull());
  TEST_ASSERT_TRUE(d["core_var"].isNull());
  TEST_ASSERT_TRUE(d["psi"].isNull());
  runApp(app, clk, 5u * 60000u);  // 5 min on the table, the filter keeps predicting
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_TRUE(d["core"].isNull());
  // put back on (PPG on skin, arm moving, skin warm; HR 150, plausible for a hot worker):
  // core is back, but the core reason stays below danger until the first accepted HR minute
  im.still = false;
  skin.c = 34.0f;
  ppg.synth = SynthPpg(150);
  ppg.onSkin = true;
  const uint32_t on = clk.ms;
  while (out.count("event", "\"ev\":\"worn\"") == 0 && clk.ms < on + 60000u) runApp(app, clk, 20);
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"worn\""));
  TEST_ASSERT_TRUE(app.coreDangerHeld());
  TEST_ASSERT_TRUE(out.logged("core danger held"));
  TEST_ASSERT_TRUE(app.coreEstVar() >= CEST_P0_SD * CEST_P0_SD - 1e-6f);  // widened on the worn edge
  bool dangerCoreWhileHeld = false;
  while (app.coreDangerHeld() && clk.ms < on + 5u * 60000u) {
    runApp(app, clk, 1000);
    if (app.coreDangerHeld() && app.risk() == Risk::Danger && (app.why() & WHY_CORE)) dangerCoreWhileHeld = true;
  }
  TEST_ASSERT_FALSE(dangerCoreWhileHeld);
  TEST_ASSERT_FALSE(app.coreDangerHeld());  // the first trusted-HR minute released it
  TEST_ASSERT_TRUE(out.logged("core danger released"));
  deserializeJson(d, out.last("telemetry"));
  TEST_ASSERT_FALSE(d["core"].isNull());
#endif
}


// =============================================================================
// Kit sensor decoders (DHT20, LIS3DH) and the two-part sensor picker
// =============================================================================
void test_crc8_poly31_check_values() {
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_HEX8(0xF7, crc8Poly31(check, sizeof(check)));  // CRC-8/NRSC-5 catalogue check value
  const uint8_t beef[] = {0xBE, 0xEF};
  TEST_ASSERT_EQUAL_HEX8(0x92, crc8Poly31(beef, sizeof(beef)));    // Sensirion SHT3x datasheet example
  TEST_ASSERT_EQUAL_HEX8(0xFF, crc8Poly31(beef, 0));
}

void test_dht20_decode() {
  float t = -99, h = -99;
  // 50 %RH (raw 0x80000), 25 C (raw 0x60000); CRC computed independently in Python.
  const uint8_t f1[7] = {0x1C, 0x80, 0x00, 0x06, 0x00, 0x00, 0x4E};
  TEST_ASSERT_TRUE(dht20Decode(f1, t, h) == Dht20Result::Ok);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, h);
  // 61.3 %RH, 31.7 C (rounded to the 20-bit raw values).
  const uint8_t f2[7] = {0x1C, 0x9C, 0xED, 0x96, 0x89, 0x37, 0x38};
  TEST_ASSERT_TRUE(dht20Decode(f2, t, h) == Dht20Result::Ok);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 31.7f, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 61.3f, h);
  // Busy bit wins over everything, and leaves the outputs alone.
  uint8_t busy[7];
  memcpy(busy, f1, 7);
  busy[0] |= 0x80;
  t = h = -99;
  TEST_ASSERT_TRUE(dht20Decode(busy, t, h) == Dht20Result::Busy);
  TEST_ASSERT_EQUAL_FLOAT(-99.0f, t);
  // One flipped data bit -> CRC mismatch.
  uint8_t bad[7];
  memcpy(bad, f2, 7);
  bad[4] ^= 0x01;
  TEST_ASSERT_TRUE(dht20Decode(bad, t, h) == Dht20Result::BadCrc);
  // All-zero data with a valid CRC = -50 C: a reset / unpowered part, rejected.
  const uint8_t zero[7] = {0x1C, 0, 0, 0, 0, 0, 0x58};
  TEST_ASSERT_TRUE(dht20Decode(zero, t, h) == Dht20Result::OutOfRange);
  TEST_ASSERT_EQUAL_FLOAT(-99.0f, t);
  TEST_ASSERT_EQUAL_STRING("CRC mismatch", dht20ResultName(Dht20Result::BadCrc));
}

void test_lis3dh_hr_8g_conversion() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, lis3dhHr8gToG(0xA0, 0x0F));     // 0x0FA0 = 4000 -> 250 digits * 4 mg
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, lis3dhHr8gToG(0x60, 0xF0));    // 0xF060 = -4000
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 8.188f, lis3dhHr8gToG(0xF0, 0x7F));   // +2047 digits, full scale
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -8.192f, lis3dhHr8gToG(0x00, 0x80));  // -2048 digits
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.004f, lis3dhHr8gToG(0x10, 0x00));   // 1 digit = 4 mg
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, lis3dhHr8gToG(0x00, 0x00));
}

struct FakePartImu : hal::IImu {
  bool present = false;
  int begins = 0;
  float ax = 0;
  bool begin() override {
    ++begins;
    return present;
  }
  bool read(hal::ImuSample& s) override {
    if (!present) return false;
    s.ax = ax;
    s.ay = s.az = s.gx = s.gy = s.gz = 0;
    return true;
  }
};
struct FakePartAir : hal::IAmbientSensor {
  bool present = false;
  float t = 0;
  bool begin() override { return present; }
  bool read(float& c, float& rh) override {
    if (!present) return false;
    c = t;
    rh = 50;
    return true;
  }
};

void test_sensor_pick_first_then_second() {
  FakePartImu mpu, lis;
  mpu.ax = 1.0f;
  lis.ax = 2.0f;
  PickImu imu(mpu, "MPU6050", lis, "LIS3DH");
  hal::ImuSample s;
  TEST_ASSERT_FALSE(imu.read(s));  // before begin(): nothing chosen
  TEST_ASSERT_FALSE(imu.begin());  // neither fitted
  TEST_ASSERT_EQUAL_STRING("none", imu.name());
  lis.present = true;
  TEST_ASSERT_TRUE(imu.begin());
  TEST_ASSERT_TRUE(imu.usingSecond());
  TEST_ASSERT_EQUAL_STRING("LIS3DH", imu.name());
  TEST_ASSERT_TRUE(imu.read(s));
  TEST_ASSERT_EQUAL_FLOAT(2.0f, s.ax);
  mpu.present = true;  // both fitted: the first one wins on the next begin()
  TEST_ASSERT_TRUE(imu.begin());
  TEST_ASSERT_TRUE(imu.usingFirst());
  TEST_ASSERT_TRUE(imu.read(s));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, s.ax);
  const int lisBegins = lis.begins;
  TEST_ASSERT_TRUE(imu.begin());
  TEST_ASSERT_EQUAL_INT(lisBegins, lis.begins);  // second part not touched when the first answers
  mpu.present = lis.present = false;            // unplugged: begin() fails and read() stops
  TEST_ASSERT_FALSE(imu.begin());
  TEST_ASSERT_FALSE(imu.read(s));

  FakePartAir sht, dht;
  dht.present = true;
  dht.t = 31.5f;
  PickAmbient air(sht, "SHT31", dht, "DHT20");
  float c = 0, rh = 0;
  TEST_ASSERT_TRUE(air.begin());
  TEST_ASSERT_EQUAL_STRING("DHT20", air.name());
  TEST_ASSERT_TRUE(air.read(c, rh));
  TEST_ASSERT_EQUAL_FLOAT(31.5f, c);
}

// =============================================================================
// Demo mode (virtual worker), fall flow wiring, buzzer / button / OLED, new fields
// =============================================================================
struct FakeBuzzer : hal::IBuzzer {
  uint16_t hz = 0;
  int beeps = 0;
  std::vector<uint16_t> tones;  // tone of each beep
  void setTone(uint16_t h) override {
    if (h && !hz) {
      ++beeps;
      tones.push_back(h);
    }
    hz = h;
  }
};

struct FakeButton : hal::IButton {
  bool down = false;
  bool pressed() override { return down; }
};

struct FakeDisplay : hal::IDisplay {
  std::string rows[8];
  bool big[8] = {false, false, false, false, false, false, false, false};
  int writes = 0, clears = 0;
  bool begin() override { return true; }
  void clear() override {
    ++clears;
    for (int i = 0; i < 8; ++i) rows[i].clear();
  }
  void print(uint8_t r, const char* t) override {
    ++writes;
    if (r < 8) {
      rows[r] = t;
      big[r] = false;
    }
  }
  void printBig(uint8_t r, const char* t) override {
    ++writes;
    if (r < 8) {
      rows[r] = t;
      big[r] = true;
      if (r + 1 < 8) rows[r + 1] = "";
    }
  }
};

// "ev" or "ev:detail" of every event, in order
static std::vector<std::string> eventList(const CaptureOut& out) {
  std::vector<std::string> v;
  for (size_t i = 0; i < out.msgs.size(); ++i) {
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
  const std::vector<std::string> v = eventList(out);
  for (size_t i = from; i < v.size(); ++i)
    if (v[i] == e) return true;
  return false;
}

static bool arrayHas(JsonVariantConst a, const char* s) {
  for (JsonVariantConst x : a.as<JsonArrayConst>())
    if (strcmp(x.as<const char*>(), s) == 0) return true;
  return false;
}

static void test_demo_fall_command_parsing() {
  Command c;
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":900}", c));
  TEST_ASSERT_EQUAL((int)CmdType::Demo, (int)c.type);
  TEST_ASSERT_TRUE(c.on);
  TEST_ASSERT_TRUE(c.hasTtl);
  TEST_ASSERT_EQUAL(900, c.ttlS);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true}", c));
  TEST_ASSERT_FALSE(c.hasTtl);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":null}", c));
  TEST_ASSERT_FALSE(c.hasTtl);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":false}", c));
  TEST_ASSERT_FALSE(c.on);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":60}", c));
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":7200}", c));
  // refused: no bool "on", ttl out of 60..7200, not a whole number, a string, no "v"
  const char* bad[] = {
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\"}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":1}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":59}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":7201}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":900.5}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":\"900\"}",
      "{\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\"}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"flu\"}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":1}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\"}",
      "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"go\"}",
  };
  for (const char* b : bad) {
    TEST_ASSERT_FALSE_MESSAGE(parseCommand(b, c), b);
    TEST_ASSERT_EQUAL((int)CmdType::Invalid, (int)c.type);
    TEST_ASSERT_NOT_NULL(c.err);
  }
  const char* names[] = {"fever", "dehydrated", "heatstroke", "clear"};
  const DemoScn want[] = {DemoScn::Fever, DemoScn::Dehydrated, DemoScn::Heatstroke, DemoScn::Clear};
  for (int i = 0; i < 4; ++i) {
    char line[96];
    snprintf(line, sizeof(line), "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"%s\"}", names[i]);
    TEST_ASSERT_TRUE(parseCommand(line, c));
    TEST_ASSERT_EQUAL((int)CmdType::Scn, (int)c.type);
    TEST_ASSERT_EQUAL((int)want[i], (int)c.scn);
    TEST_ASSERT_EQUAL_STRING(names[i], demoScnName(c.scn));
  }
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}", c));
  TEST_ASSERT_EQUAL((int)CmdType::Fall, (int)c.type);
  TEST_ASSERT_EQUAL((int)FallAction::Test, (int)c.fall);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}", c));
  TEST_ASSERT_EQUAL((int)FallAction::Cancel, (int)c.fall);
}

static void test_demo_fall_io_json_fields() {
  char buf[JSON_OUT_BUF];
  MsgHeader h{"arm-02", 7, 1797487200000ull, true};
  ArmTelemetry t;
  JsonDocument d;
  // demo off, no fall: demo null, fall_st none, fall_left_s null
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  TEST_ASSERT_TRUE(strstr(buf, "\"demo\":null") != nullptr);
  TEST_ASSERT_EQUAL_STRING("none", d["fall_st"]);
  TEST_ASSERT_TRUE(strstr(buf, "\"fall_left_s\":null") != nullptr);
  // demo on with two scenarios, fall countdown
  t.demo = true;
  t.demoLeftS = 899;
  t.demoSim = DEMO_SIM_HR | DEMO_SIM_CORE;
  t.scn[0] = DemoScn::Heatstroke;
  t.scn[1] = DemoScn::Fever;
  t.nScn = 2;
  t.fallSt = "countdown";
  t.fallLeftS = 7;
  TEST_ASSERT_TRUE(buildArmTelemetry(buf, sizeof(buf), h, t) > 0);
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  TEST_ASSERT_EQUAL(899, d["demo"]["left_s"].as<int>());
  TEST_ASSERT_EQUAL(2, d["demo"]["sim"].size());
  TEST_ASSERT_EQUAL_STRING("hr", d["demo"]["sim"][0]);
  TEST_ASSERT_EQUAL_STRING("core", d["demo"]["sim"][1]);
  TEST_ASSERT_EQUAL(2, d["demo"]["scn"].size());
  TEST_ASSERT_EQUAL_STRING("heatstroke", d["demo"]["scn"][0]);  // order added
  TEST_ASSERT_EQUAL_STRING("fever", d["demo"]["scn"][1]);
  TEST_ASSERT_EQUAL_STRING("countdown", d["fall_st"]);
  TEST_ASSERT_EQUAL(7, d["fall_left_s"].as<int>());
  // status io
  StatusMsg s;
  s.hasIo = true;
  s.io.vib = false;
  s.io.buzzer = true;
  s.io.button = true;
  s.io.oled = true;
  TEST_ASSERT_TRUE(buildStatus(buf, sizeof(buf), h, s) > 0);
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  TEST_ASSERT_FALSE(d["io"]["vib"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["buzzer"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["button"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["oled"].as<bool>());
  // robot status: no io
  s.hasIo = false;
  s.armband = false;
  s.role = "robot";
  TEST_ASSERT_TRUE(buildStatus(buf, sizeof(buf), h, s) > 0);
  TEST_ASSERT_TRUE(strstr(buf, "\"io\"") == nullptr);
}

// The largest telemetry / status / event this firmware can build must fit
// JSON_OUT_BUF (the ESP32 Serial line and MQTT buffers are sized from it).
static void test_largest_messages_fit_json_buffer() {
  char buf[JSON_OUT_BUF];
  const char* longId = "arm-abcdefghijklmnopqrs";  // 23 chars = DEV_ID_MAX - 1
  TEST_ASSERT_EQUAL(DEV_ID_MAX - 1, (int)strlen(longId));
  MsgHeader h{longId, 4294967295u, 18446744073709551615ull, true};
  ArmTelemetry t;
  t.hr = -199.95f;
  t.hrQ = 0.99f;
  t.hrOk = true;
  t.skin = -39.995f;
  t.core = -39.995f;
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
  t.why = 0x7F;  // every reason, "sun" included
  t.light = 99999.0f;
  t.sun = 1;
  t.sunMin = 99999;
  t.sunLim = 99999;
  t.state = WearState::Working;
  t.cooling = true;
  t.batV = -9.995f;
  t.haveRssi = true;
  t.rssi = -100;
  t.sensors.ppg = t.sensors.skin = t.sensors.imu = t.sensors.amb = t.sensors.globe = t.sensors.light = true;
  t.demo = true;
  t.demoLeftS = 7200;
  t.demoSim = DEMO_SIM_HR | DEMO_SIM_SKIN | DEMO_SIM_CORE;
  t.scn[0] = DemoScn::Dehydrated;
  t.scn[1] = DemoScn::Heatstroke;
  t.scn[2] = DemoScn::Fever;
  t.nScn = 3;
  t.fallSt = "countdown";
  t.fallLeftS = 30;
  t.pose = "unknown";  // posture calibration (calib.h): longest pose name, widest tilt
  t.workTask = "hammer";  // work task (work_task.h): longest name
  t.tilt = 180;
  const size_t tl = buildArmTelemetry(buf, sizeof(buf), h, t);
  char msg[96];
  snprintf(msg, sizeof(msg), "largest telemetry %u of %u bytes", (unsigned)tl, (unsigned)JSON_OUT_BUF);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(tl > 0);
  TEST_ASSERT_TRUE(tl + 1 <= JSON_OUT_BUF);  // + '\n' fits the ESP32 Serial line (JSON_OUT_BUF + 24)
  JsonDocument d;
  TEST_ASSERT_FALSE(deserializeJson(d, buf));
  TEST_ASSERT_EQUAL(3, d["demo"]["scn"].size());
  StatusMsg s;
  s.uptimeS = 4294967295u;
  s.batV = -9.995f;
  s.haveRssi = true;
  s.rssi = -100;
  s.ip = "255.255.255.255";
  s.sim = true;
  s.sensors = t.sensors;
  s.hasIo = true;
  s.io.vib = s.io.buzzer = s.io.button = s.io.oled = true;
  s.hasCalib = true;
  s.calib = 0x3F;  // every calibration stored
  const size_t sl = buildStatus(buf, sizeof(buf), h, s);
  snprintf(msg, sizeof(msg), "largest status %u bytes", (unsigned)sl);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(sl > 0 && sl < JSON_OUT_BUF - 32);
  EventMsg e;
  e.ev = "risk_change";
  e.hasRisk = true;
  e.risk = Risk::Danger;
  e.prev = Risk::Warning;
  e.detail = "psi 10.0 core -39.99 why psi,core,hr,wbgt,hi,skin,sun";  // longest risk_change detail
  const size_t el = buildEvent(buf, sizeof(buf), h, e);
  TEST_ASSERT_TRUE(el > 0 && el < JSON_OUT_BUF);
}

// Board as the real kit: IMU only (no PPG, no skin sensor, no air sensor), motor + buzzer.
struct DemoRig {
  FakeClock clk;
  CaptureOut out;
  FakeImu im;
  FakeVib vib;
  FakeBuzzer buz;
  hal::ArmbandHal h{};
  DemoRig() {
    h.clock = &clk;
    h.out = &out;
    h.imu = &im;
    h.vibrator = &vib;
    h.buzzer = &buz;
  }
};

static JsonDocument lastTelemetry(const CaptureOut& out) {
  JsonDocument d;
  deserializeJson(d, out.last("telemetry"));
  return d;
}

// fever + profile work heavy -> the first vibrating level (caution) within 120 s,
// through the normal risk -> AlertPolicy -> VibeRunner path (vibrate event, motor, buzzer).
static void test_demo_fever_heavy_caution_within_120s() {
  DemoRig r;
  AppConfig cfg;
  cfg.devId = "arm-20";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 40000);
  TEST_ASSERT_EQUAL((int)Risk::Ok, (int)app.risk());
  JsonDocument d = lastTelemetry(r.out);
  TEST_ASSERT_TRUE(d["hr"].isNull());  // no PPG and no demo: no HR
  TEST_ASSERT_TRUE(d["demo"].isNull());
  const size_t ev0 = eventList(r.out).size();
  const int vib0 = r.vib.pulses;
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":900}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"work\":\"heavy\"}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"fever\"}");
  TEST_ASSERT_TRUE(hasEvent(r.out, "demo:on 900 s", ev0));
  TEST_ASSERT_TRUE(hasEvent(r.out, "scn:fever", ev0));
  const uint32_t t0 = r.clk.ms;
  uint32_t cautionAt = 0;
  while (r.clk.ms < t0 + 180000u) {
    runApp(app, r.clk, 20);
    if (!cautionAt && app.risk() >= Risk::Caution) cautionAt = r.clk.ms;
  }
  TEST_ASSERT_TRUE(cautionAt > 0);
  char msg[96];
  snprintf(msg, sizeof(msg), "fever + heavy: risk >= caution %.1f s after the command", (cautionAt - t0) / 1000.0);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(cautionAt - t0 <= 120000u);
  // the alert went through the normal path: vibrate event + motor pulses + buzzer beeps
  TEST_ASSERT_TRUE(hasEvent(r.out, "vibrate:caution", ev0) || hasEvent(r.out, "vibrate:warning", ev0) ||
                   hasEvent(r.out, "vibrate:danger", ev0));
  TEST_ASSERT_TRUE(r.vib.pulses > vib0);
  TEST_ASSERT_TRUE(r.buz.beeps > 0);
  TEST_ASSERT_EQUAL(BUZZER_FREQ_HZ, r.buz.tones[0]);
  d = lastTelemetry(r.out);
  TEST_ASSERT_FALSE(d["demo"].isNull());
  TEST_ASSERT_TRUE(arrayHas(d["demo"]["sim"], "hr"));
  TEST_ASSERT_TRUE(arrayHas(d["demo"]["sim"], "skin"));
  TEST_ASSERT_TRUE(arrayHas(d["demo"]["sim"], "core"));
  TEST_ASSERT_EQUAL_STRING("fever", d["demo"]["scn"][0]);
  TEST_ASSERT_TRUE(d["demo"]["left_s"].as<int>() <= 900 - 179);
  TEST_ASSERT_FALSE(d["hr"].isNull());
  TEST_ASSERT_TRUE(d["hr_ok"].as<bool>());
  TEST_ASSERT_FALSE(d["skin"].isNull());
  TEST_ASSERT_TRUE(d["core"].as<float>() > 38.0f);  // fever on heavy work
  TEST_ASSERT_EQUAL_STRING("heavy", d["act_lvl"]);
  // sensors.* = hardware present: the virtual values never flip them
  TEST_ASSERT_FALSE(d["sensors"]["ppg"].as<bool>());
  TEST_ASSERT_FALSE(d["sensors"]["skin"].as<bool>());
  TEST_ASSERT_TRUE(d["sensors"]["imu"].as<bool>());
  TEST_ASSERT_FALSE(r.out.logged("json overflow"));
}

// heatstroke -> the top risk level (danger) within 60 s, alert on the normal path.
static void test_demo_heatstroke_danger_within_60s() {
  DemoRig r;
  AppConfig cfg;
  cfg.devId = "arm-21";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 40000);
  const size_t ev0 = eventList(r.out).size();
  // scn alone turns demo on (default ttl)
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"heatstroke\"}");
  const std::vector<std::string> ev = eventList(r.out);
  TEST_ASSERT_EQUAL(ev0 + 2, ev.size());
  TEST_ASSERT_EQUAL_STRING("demo:on 900 s", ev[ev0].c_str());
  TEST_ASSERT_EQUAL_STRING("scn:heatstroke", ev[ev0 + 1].c_str());
  TEST_ASSERT_TRUE(app.demoOn());
  const uint32_t t0 = r.clk.ms;
  uint32_t dangerAt = 0;
  while (r.clk.ms < t0 + 90000u) {
    runApp(app, r.clk, 20);
    if (!dangerAt && app.risk() == Risk::Danger) dangerAt = r.clk.ms;
  }
  TEST_ASSERT_TRUE(dangerAt > 0);
  char msg[96];
  snprintf(msg, sizeof(msg), "heatstroke: risk danger %.1f s after the command", (dangerAt - t0) / 1000.0);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(dangerAt - t0 <= 60000u);
  TEST_ASSERT_TRUE(hasEvent(r.out, "vibrate:danger", ev0));
  TEST_ASSERT_TRUE(r.out.count("event", "\"risk\":\"danger\"") >= 1);
  TEST_ASSERT_TRUE(app.coreEst() > 39.5f);
  JsonDocument d = lastTelemetry(r.out);
  TEST_ASSERT_EQUAL_STRING("danger", d["risk"]);
  TEST_ASSERT_TRUE(arrayHas(d["why"], "core"));
}

// ttl runs out -> "demo" off timeout, fields back to real/null (hr null without PPG).
// demo off from the hub -> "off hub", scenarios cleared, simulated risk reset.
static void test_demo_ttl_off_and_hub_off() {
  DemoRig r;
  AppConfig cfg;
  cfg.devId = "arm-22";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 5000);
  const size_t ev0 = eventList(r.out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true,\"ttl_s\":60}");
  TEST_ASSERT_TRUE(hasEvent(r.out, "demo:on 60 s", ev0));
  TEST_ASSERT_EQUAL(60, app.demoLeftS(r.clk.ms));
  const uint32_t on = r.clk.ms;
  runApp(app, r.clk, 3000);
  JsonDocument d = lastTelemetry(r.out);
  TEST_ASSERT_FALSE(d["hr"].isNull());
  TEST_ASSERT_FALSE(d["core"].isNull());
  TEST_ASSERT_FALSE(d["skin"].isNull());
  TEST_ASSERT_TRUE(d["demo"]["left_s"].as<int>() <= 60 && d["demo"]["left_s"].as<int>() >= 56);
  TEST_ASSERT_EQUAL(0, d["demo"]["scn"].size());
  while (app.demoOn() && r.clk.ms < on + 70000u) runApp(app, r.clk, 20);
  TEST_ASSERT_FALSE(app.demoOn());
  TEST_ASSERT_TRUE(r.clk.ms >= on + 60000u && r.clk.ms <= on + 60100u);
  TEST_ASSERT_TRUE(hasEvent(r.out, "demo:off timeout", ev0));
  runApp(app, r.clk, 2100);
  d = lastTelemetry(r.out);
  TEST_ASSERT_TRUE(d["demo"].isNull());
  TEST_ASSERT_TRUE(d["hr"].isNull());  // no PPG: null again
  TEST_ASSERT_FALSE(d["hr_ok"].as<bool>());
  TEST_ASSERT_TRUE(d["skin"].isNull());
  TEST_ASSERT_TRUE(d["core"].isNull());  // the estimator has no 10 min of data yet
  TEST_ASSERT_TRUE(d["psi"].isNull());
  TEST_ASSERT_FALSE(d["sensors"]["ppg"].as<bool>());
  // hub off: scenarios gone, a simulated danger does not stay
  const size_t ev1 = eventList(r.out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"heatstroke\"}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"dehydrated\"}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"dehydrated\"}");  // no duplicate
  TEST_ASSERT_EQUAL(2, app.scenarioCount());
  runApp(app, r.clk, 70000);
  TEST_ASSERT_EQUAL((int)Risk::Danger, (int)app.risk());
  d = lastTelemetry(r.out);
  TEST_ASSERT_EQUAL(2, d["demo"]["scn"].size());
  TEST_ASSERT_EQUAL_STRING("heatstroke", d["demo"]["scn"][0]);
  TEST_ASSERT_EQUAL_STRING("dehydrated", d["demo"]["scn"][1]);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"clear\"}");
  TEST_ASSERT_EQUAL(0, app.scenarioCount());
  TEST_ASSERT_TRUE(app.demoOn());
  TEST_ASSERT_TRUE(hasEvent(r.out, "scn:clear", ev1));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"fever\"}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":false}");
  TEST_ASSERT_FALSE(app.demoOn());
  TEST_ASSERT_EQUAL(0, app.scenarioCount());
  TEST_ASSERT_TRUE(hasEvent(r.out, "demo:off hub", ev1));
  TEST_ASSERT_EQUAL(1, r.out.count("event", "\"detail\":\"demo off\""));  // risk_change danger -> ok
  TEST_ASSERT_EQUAL((int)Risk::Ok, (int)app.risk());
  runApp(app, r.clk, 2100);
  d = lastTelemetry(r.out);
  TEST_ASSERT_EQUAL_STRING("ok", d["risk"]);
  TEST_ASSERT_TRUE(d["hr"].isNull());
  // off again: nothing to do, no event
  const size_t ev2 = eventList(r.out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":false}");
  TEST_ASSERT_EQUAL(ev2, eventList(r.out).size());
}

// A real PPG is never replaced: demo.sim lists only what is missing; sensors.* unchanged.
static void test_demo_keeps_real_ppg() {
  FakeClock clk;
  CaptureOut out;
  FakePpg ppg(&clk);
  FakeImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-23";
  ArmbandApp app(h, cfg);
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true}");
  runApp(app, clk, 30000);
  JsonDocument d = lastTelemetry(out);
  TEST_ASSERT_EQUAL(2, d["demo"]["sim"].size());
  TEST_ASSERT_EQUAL_STRING("skin", d["demo"]["sim"][0]);
  TEST_ASSERT_EQUAL_STRING("core", d["demo"]["sim"][1]);
  TEST_ASSERT_TRUE(d["sensors"]["ppg"].as<bool>());
  TEST_ASSERT_FALSE(d["sensors"]["skin"].as<bool>());
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 72.0f, d["hr"].as<float>());  // the measured HR (synthetic 72 bpm)
}

// Fall flow through the app: fall test -> check -> countdown -> help, button short /
// long press, hub cancel, buzzer + motor, telemetry fall_st / fall_left_s, OLED page.
static void test_fall_flow_events_button_buzzer_oled() {
  FakeClock clk;
  CaptureOut out;
  ScriptImu im;
  im.still = true;  // lying still: no "moved" cancel
  FakeVib vib;
  FakeBuzzer buz;
  FakeButton btn;
  FakeDisplay disp;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  h.vibrator = &vib;
  h.buzzer = &buz;
  h.button = &btn;
  h.display = &disp;
  AppConfig cfg;
  cfg.devId = "arm-24";
  ArmbandApp app(h, cfg);
  app.begin();
  // status io
  JsonDocument d;
  deserializeJson(d, out.last("status"));
  TEST_ASSERT_TRUE(d["io"]["vib"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["buzzer"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["button"].as<bool>());
  TEST_ASSERT_TRUE(d["io"]["oled"].as<bool>());
  runApp(app, clk, 35000);
  TEST_ASSERT_EQUAL_STRING("none", lastTelemetry(out)["fall_st"]);
  TEST_ASSERT_TRUE(disp.rows[0].find("arm-24") == 0);
  TEST_ASSERT_TRUE(disp.rows[0].find("OK") != std::string::npos);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":true}");  // demo timers 5 s / 10 s
  runApp(app, clk, 1500);
  // The combined HR/core row and the activity-row DEMO marker.
  TEST_ASSERT_TRUE(disp.rows[6].find("HR ") == 0);
  TEST_ASSERT_TRUE(disp.rows[6].find(" C") != std::string::npos);
  TEST_ASSERT_TRUE(disp.rows[3].find("DEMO") != std::string::npos);
  TEST_ASSERT_EQUAL_STRING("none", lastTelemetry(out)["fall_st"]);
  TEST_ASSERT_EQUAL_STRING("still", lastTelemetry(out)["arm_motion"]);

  // 1. fall test -> "fall" demo at once, 5 s still check, 10 s countdown with beeps, help
  size_t ev0 = eventList(out).size();
  const int beeps0 = buz.beeps, vib0 = vib.pulses;
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  std::vector<std::string> ev = eventList(out);
  TEST_ASSERT_EQUAL(ev0 + 1, ev.size());
  TEST_ASSERT_EQUAL_STRING("fall:demo", ev[ev0].c_str());
  runApp(app, clk, 2100);
  d = lastTelemetry(out);
  TEST_ASSERT_EQUAL_STRING("check", d["fall_st"]);
  TEST_ASSERT_TRUE(d["fall_left_s"].as<int>() >= 3 && d["fall_left_s"].as<int>() <= 5);
  TEST_ASSERT_TRUE(disp.big[0]);
  TEST_ASSERT_TRUE(disp.rows[0].find("FALL?") == 0);
  TEST_ASSERT_EQUAL(beeps0, buz.beeps);  // silent check
  runApp(app, clk, 3500);
  TEST_ASSERT_EQUAL((int)FallState::Countdown, (int)app.fallFlow().state());
  runApp(app, clk, 2000);
  d = lastTelemetry(out);
  TEST_ASSERT_EQUAL_STRING("countdown", d["fall_st"]);
  TEST_ASSERT_TRUE(d["fall_left_s"].as<int>() >= 6 && d["fall_left_s"].as<int>() <= 10);
  TEST_ASSERT_TRUE(disp.rows[0].find("OK?") == 0);
  TEST_ASSERT_TRUE(buz.beeps >= beeps0 + 2);
  TEST_ASSERT_EQUAL(2200, buz.tones.back());  // Korn's countdown tone
  TEST_ASSERT_TRUE(vib.pulses >= vib0 + 2);   // motor in step with the beeps
  runApp(app, clk, 9000);
  TEST_ASSERT_TRUE(hasEvent(out, "help:demo", ev0));
  TEST_ASSERT_EQUAL((int)FallState::Help, (int)app.fallFlow().state());
  runApp(app, clk, 2100);
  d = lastTelemetry(out);
  TEST_ASSERT_EQUAL_STRING("help", d["fall_st"]);
  TEST_ASSERT_TRUE(d["fall_left_s"].isNull());
  TEST_ASSERT_TRUE(disp.rows[0].find("HELP!") == 0);
  TEST_ASSERT_EQUAL(3000, buz.tones.back());  // help tone
  // Past the grace interval, a single press clears help. The separate
  // FallFlow tests also exercise the 3 s hold.
  TEST_ASSERT_EQUAL_STRING("demo", d["fall_src"]);
  btn.down = true;
  runApp(app, clk, 300);
  btn.down = false;
  runApp(app, clk, 500);
  TEST_ASSERT_TRUE(hasEvent(out, "help_clear:button", ev0));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
  btn.down = false;
  runApp(app, clk, 500);
  TEST_ASSERT_EQUAL(0u, (unsigned)buz.hz);  // quiet again
  TEST_ASSERT_FALSE(vib.on);

  // 2. button short press during the check -> fall_cancel button
  ev0 = eventList(out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  runApp(app, clk, 1000);
  btn.down = true;
  runApp(app, clk, 200);
  btn.down = false;
  runApp(app, clk, 200);
  ev = eventList(out);
  TEST_ASSERT_EQUAL(ev0 + 2, ev.size());
  TEST_ASSERT_EQUAL_STRING("fall:demo", ev[ev0].c_str());
  TEST_ASSERT_EQUAL_STRING("fall_cancel:button", ev[ev0 + 1].c_str());

  // 3. button during the countdown -> fall_cancel button
  ev0 = eventList(out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  runApp(app, clk, 7000);
  TEST_ASSERT_EQUAL((int)FallState::Countdown, (int)app.fallFlow().state());
  btn.down = true;
  runApp(app, clk, 200);
  btn.down = false;
  runApp(app, clk, 200);
  TEST_ASSERT_TRUE(hasEvent(out, "fall_cancel:button", ev0));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());

  // 4. hub cancel in the check, and in help
  ev0 = eventList(out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");  // already running
  TEST_ASSERT_TRUE(out.logged("fall test ignored"));
  runApp(app, clk, 1000);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}");
  ev = eventList(out);
  TEST_ASSERT_EQUAL(ev0 + 2, ev.size());
  TEST_ASSERT_EQUAL_STRING("fall_cancel:hub", ev[ev0 + 1].c_str());
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  runApp(app, clk, 16000);
  TEST_ASSERT_EQUAL((int)FallState::Help, (int)app.fallFlow().state());
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}");
  TEST_ASSERT_TRUE(hasEvent(out, "help_clear:hub", ev0));
  const size_t ev1 = eventList(out).size();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}");  // nothing to cancel
  TEST_ASSERT_EQUAL(ev1, eventList(out).size());
  TEST_ASSERT_TRUE(out.logged("nothing to cancel"));
  runApp(app, clk, 600);
  TEST_ASSERT_TRUE(disp.rows[0].find("CLEARED") == 0);
  runApp(app, clk, 3000);  // let the 3 s acknowledgment banner expire
  TEST_ASSERT_TRUE(disp.rows[0].find("arm-24") == 0);  // normal page back
  TEST_ASSERT_FALSE(disp.big[0]);

  // 5. demo off -> field timers (15 s check)
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"demo\",\"on\":false}");
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}");
  runApp(app, clk, 100);
  TEST_ASSERT_EQUAL(15, app.fallFlow().leftS(clk.ms));
  TEST_ASSERT_FALSE(out.logged("json overflow"));
}

// A real fall on the IMU (free fall + impact + stillness) after the gate: ONE "fall"
// event from the flow (source tree / rule / tree+rule), then "fall_cancel" moved when
// the worker gets up and moves.
static void test_fall_real_imu_candidate_and_moved() {
  FakeClock clk;
  CaptureOut out;
  ScriptImu im;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  AppConfig cfg;
  cfg.devId = "arm-25";
  ArmbandApp app(h, cfg);
  app.begin();
  runApp(app, clk, 40000);
  const size_t ev0 = eventList(out).size();
  im.dropImpactStill();
  runApp(app, clk, 8000);
  std::vector<std::string> ev = eventList(out);
  int falls = 0;
  for (size_t i = ev0; i < ev.size(); ++i)
    if (ev[i] == "fall:rule" || ev[i] == "fall:tree" || ev[i] == "fall:tree+rule") ++falls;
  TEST_ASSERT_EQUAL(1, falls);
  TEST_ASSERT_EQUAL((int)FallState::Check, (int)app.fallFlow().state());
  // gets up: strong arm motion (1-s SD of |a| > 0.30 g) for > 2 s
  im.seq.clear();
  im.qi = 0;
  for (int k = 0; k < 100; ++k) im.seq.push_back(imu(k % 2 ? 1.6f : 0.6f, 0, 0));
  runApp(app, clk, 4000);
  TEST_ASSERT_TRUE(hasEvent(out, "fall_cancel:moved", ev0));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
}

// =============================================================================
// Alarm OK: a short click on the band button while an alarm sounds (alarm_ack.h)
// =============================================================================
static const char* const kVibCaution = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"caution\"}";
static const char* const kVibWarning = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"warning\"}";
static const char* const kVibDanger = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"danger\"}";
static const char* const kFallTest = "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"test\"}";

// The kit band: IMU, motor, buzzer, button, OLED (no PPG / skin / air: risk stays ok
// unless demo mode simulates a worker).
struct AckRig {
  FakeClock clk;
  CaptureOut out;
  FakeImu im;
  FakeVib vib;
  FakeBuzzer buz;
  FakeButton btn;
  FakeDisplay disp;
  hal::ArmbandHal h{};
  AckRig() {
    h.clock = &clk;
    h.out = &out;
    h.imu = &im;
    h.vibrator = &vib;
    h.buzzer = &buz;
    h.button = &btn;
    h.display = &disp;
  }
  void click(ArmbandApp& app, uint32_t holdMs = 100) {  // held holdMs, then 200 ms released
    btn.down = true;
    runApp(app, clk, holdMs);
    btn.down = false;
    runApp(app, clk, 200);
  }
};

// events ev (with detail, when given) among the messages from index `from` on
static int countEv(const CaptureOut& out, const char* ev, const char* detail, size_t from = 0) {
  std::string needle = std::string("\"ev\":\"") + ev + "\"";
  if (detail) needle += std::string(",\"detail\":\"") + detail + "\"";
  int n = 0;
  for (size_t i = from; i < out.msgs.size(); ++i)
    if (out.types[i] == "event" && out.msgs[i].find(needle) != std::string::npos) ++n;
  return n;
}

static int eventsSince(const CaptureOut& out, size_t from) {
  int n = 0;
  for (size_t i = from; i < out.msgs.size(); ++i)
    if (out.types[i] == "event") ++n;
  return n;
}

// FakeClock time (ms) of each event ev:detail from message index `from` on (ts = epoch base + ms)
static std::vector<uint32_t> eventTimes(const CaptureOut& out, const char* ev, const char* detail, size_t from) {
  std::vector<uint32_t> t;
  for (size_t i = from; i < out.msgs.size(); ++i) {
    if (out.types[i] != "event") continue;
    JsonDocument d;
    deserializeJson(d, out.msgs[i]);
    if (strcmp(d["ev"] | "", ev) != 0 || strcmp(d["detail"] | "", detail) != 0) continue;
    t.push_back((uint32_t)(d["ts"].as<uint64_t>() - 1797382800000ull));
  }
  return t;
}

// AlarmAck on plain numbers: the click window, the risk ack (same / lower muted, higher at
// once, ok ends it, the re-alert timer), the hub hold-off, and the two sources apart.
static void test_alarm_ack_rules() {
  const uint32_t t0 = 1000000;
  bool muted = false;
  VibePattern p = VibePattern::None;
  // click: while the pattern sounds and up to ACK_CLICK_WINDOW_MS after; once; no alarm = nothing
  {
    AlarmAck a;
    TEST_ASSERT_FALSE(a.clickable(t0));
    TEST_ASSERT_FALSE(a.click(t0, p));
    a.played(VibePattern::Caution, AlarmSrc::Risk, t0);
    const uint32_t len = AlarmAck::lengthMs(VibePattern::Caution);
    TEST_ASSERT_EQUAL_UINT32(VIB_CAUTION_N * (VIB_CAUTION_ON_MS + VIB_GAP_MS), len);
    TEST_ASSERT_EQUAL_UINT32(VIB_DANGER_N * (VIB_DANGER_ON_MS + VIB_GAP_MS), AlarmAck::lengthMs(VibePattern::Danger));
    TEST_ASSERT_TRUE(a.clickable(t0 + len + ACK_CLICK_WINDOW_MS - 1));
    TEST_ASSERT_FALSE(a.clickable(t0 + len + ACK_CLICK_WINDOW_MS));
    TEST_ASSERT_FALSE(a.click(t0 + len + ACK_CLICK_WINDOW_MS, p));  // too late
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
    a.played(VibePattern::Danger, AlarmSrc::Risk, t0 + 10000);
    TEST_ASSERT_TRUE(a.click(t0 + 10100, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)p);
    TEST_ASSERT_FALSE(a.clickable(t0 + 10200));
    TEST_ASSERT_FALSE(a.click(t0 + 10300, p));  // the same alarm again: nothing
  }
  // risk ack warning: warning / caution muted, danger sounds at once and ends the ack
  {
    AlarmAck a;
    a.played(VibePattern::Warning, AlarmSrc::Risk, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 500, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Warning, (int)a.riskAck());
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.hubAck(t0 + 500));
    TEST_ASSERT_EQUAL((int)VibePattern::None,
                      (int)a.risk(Risk::Warning, false, VibePattern::Warning, t0 + 60000, muted));
    TEST_ASSERT_TRUE(muted);
    TEST_ASSERT_EQUAL((int)VibePattern::None,
                      (int)a.risk(Risk::Caution, false, VibePattern::Caution, t0 + 61000, muted));
    TEST_ASSERT_TRUE(muted);
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.risk(Risk::Warning, false, VibePattern::None, t0 + 62000, muted));
    TEST_ASSERT_FALSE(muted);
    TEST_ASSERT_EQUAL((int)VibePattern::Danger,
                      (int)a.risk(Risk::Danger, false, VibePattern::Danger, t0 + 63000, muted));
    TEST_ASSERT_FALSE(muted);
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
    TEST_ASSERT_EQUAL((int)VibePattern::Danger,
                      (int)a.risk(Risk::Danger, false, VibePattern::Danger, t0 + 123000, muted));
  }
  // re-alert timer: danger OK'd, AlertPolicy's 60-s repeats muted for ACK_REALERT_MS, then
  // the danger sounds at once (not a second earlier) because the risk is still there
  {
    AlarmAck a;
    a.played(VibePattern::Danger, AlarmSrc::Risk, t0);
    const uint32_t ackAt = t0 + 1000;
    TEST_ASSERT_TRUE(a.click(ackAt, p));
    int mutedN = 0, sounded = 0;
    uint32_t firstAt = 0;
    for (uint32_t t = ackAt + 1000; t <= ackAt + ACK_REALERT_MS + 30000; t += 1000) {
      const VibePattern dec = (t - t0) % VIB_DANGER_REPEAT_MS == 0 ? VibePattern::Danger : VibePattern::None;
      const VibePattern out = a.risk(Risk::Danger, false, dec, t, muted);
      if (muted) ++mutedN;
      if (out != VibePattern::None) {
        ++sounded;
        if (!firstAt) firstAt = t;
        TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)out);
      }
    }
    TEST_ASSERT_EQUAL_INT((int)(ACK_REALERT_MS / VIB_DANGER_REPEAT_MS), mutedN);
    TEST_ASSERT_EQUAL_UINT32(ackAt + ACK_REALERT_MS, firstAt);
    TEST_ASSERT_EQUAL_INT(1, sounded);  // the re-alert; the policy's next repeat is later
  }
  // caution never repeats: nothing muted, nothing again; ok ends the ack; removed at the end: quiet
  {
    AlarmAck a;
    a.played(VibePattern::Caution, AlarmSrc::Risk, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 500, p));
    for (uint32_t t = t0 + 1000; t <= t0 + ACK_REALERT_MS + 5000; t += 1000)
      TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.risk(Risk::Caution, false, VibePattern::None, t, muted));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
    a.played(VibePattern::Caution, AlarmSrc::Risk, t0 + 400000);
    TEST_ASSERT_TRUE(a.click(t0 + 400100, p));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.risk(Risk::Ok, false, VibePattern::None, t0 + 410000, muted));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
    TEST_ASSERT_EQUAL((int)VibePattern::Caution,
                      (int)a.risk(Risk::Caution, false, VibePattern::Caution, t0 + 420000, muted));
    TEST_ASSERT_FALSE(muted);  // a new rise after ok is a new alarm
    a.played(VibePattern::Warning, AlarmSrc::Risk, t0 + 500000);
    TEST_ASSERT_TRUE(a.click(t0 + 500100, p));
    a.risk(Risk::Warning, false, VibePattern::Warning, t0 + 600000, muted);
    TEST_ASSERT_TRUE(muted);
    TEST_ASSERT_EQUAL((int)VibePattern::None,
                      (int)a.risk(Risk::Warning, true, VibePattern::None, t0 + 500100 + ACK_REALERT_MS, muted));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
  }
  // hub ack danger (proximity STOP re-sent every 4 s): nothing is above danger, so it is
  // quiet only ACK_HUB_HOLDOFF_DANGER_MS (about one re-send), then sounds
  {
    TEST_ASSERT_TRUE(ACK_HUB_HOLDOFF_DANGER_MS < ACK_HUB_HOLDOFF_MS);
    TEST_ASSERT_EQUAL_UINT32(ACK_HUB_HOLDOFF_DANGER_MS, AlarmAck::hubHoldoffMs(3));
    TEST_ASSERT_EQUAL_UINT32(ACK_HUB_HOLDOFF_MS, AlarmAck::hubHoldoffMs(2));
    AlarmAck a;
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0);
    const uint32_t ackAt = t0 + 1000;
    TEST_ASSERT_TRUE(a.click(ackAt, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)a.hubAck(ackAt));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
    uint32_t firstAt = 0;
    int quiet = 0;
    for (uint32_t t = t0 + 4000; t < ackAt + ACK_HUB_HOLDOFF_DANGER_MS + 8000 && !firstAt; t += 4000) {
      if (a.allowHub(VibePattern::Danger, t))
        firstAt = t;
      else
        ++quiet;
    }
    TEST_ASSERT_EQUAL_INT(1, quiet);  // one STOP re-send
    TEST_ASSERT_TRUE(firstAt >= ackAt + ACK_HUB_HOLDOFF_DANGER_MS);
    TEST_ASSERT_TRUE(firstAt < ackAt + ACK_HUB_HOLDOFF_DANGER_MS + 4000);
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0 + 40000);
    TEST_ASSERT_TRUE(a.click(t0 + 40500, p));
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Warning, t0 + 41000));
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Caution, t0 + 41000));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Test, t0 + 41000));  // test is never muted
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Danger, t0 + 40500 + ACK_HUB_HOLDOFF_DANGER_MS - 1));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Danger, t0 + 40500 + ACK_HUB_HOLDOFF_DANGER_MS));
  }
  // hub ack warning (SLOW): quiet ACK_HUB_HOLDOFF_MS (the short danger hold-off is not used)
  {
    AlarmAck a;
    a.played(VibePattern::Warning, AlarmSrc::Hub, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 300, p));
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Warning, t0 + 300 + ACK_HUB_HOLDOFF_DANGER_MS));
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Warning, t0 + 300 + ACK_HUB_HOLDOFF_MS - 1));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Warning, t0 + 300 + ACK_HUB_HOLDOFF_MS));
  }
  // hub ack warning (SLOW): a STOP (danger) sounds at once and ends the ack
  {
    AlarmAck a;
    a.played(VibePattern::Warning, AlarmSrc::Hub, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 300, p));
    TEST_ASSERT_FALSE(a.allowHub(VibePattern::Warning, t0 + 4000));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Danger, t0 + 5000));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.hubAck(t0 + 5000));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Warning, t0 + 9000));
  }
  // stale state is dropped by the 1-s risk() call: after millis() wraps (2^32 ms) an old
  // unclicked alarm is not clickable again and an old hub ack mutes nothing
  {
    AlarmAck a;
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0);
    const uint32_t end = t0 + AlarmAck::lengthMs(VibePattern::Danger) + ACK_CLICK_WINDOW_MS;
    a.risk(Risk::Ok, false, VibePattern::None, end - 1, muted);
    TEST_ASSERT_TRUE(a.clickable(end - 1));  // not yet run out: kept
    a.risk(Risk::Ok, false, VibePattern::None, end, muted);
    TEST_ASSERT_FALSE(a.clickable((uint32_t)(t0 + 0x100000000ull + 100)));
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 200, p));
    a.risk(Risk::Ok, false, VibePattern::None, t0 + 200 + ACK_HUB_HOLDOFF_DANGER_MS, muted);
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.hubAck((uint32_t)(t0 + 0x100000000ull + 1000)));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Danger, (uint32_t)(t0 + 0x100000000ull + 1000)));
  }
  // a heat OK never mutes a hub STOP, a proximity OK never mutes a heat danger; an OK'd
  // test buzz mutes nothing
  {
    AlarmAck a;
    a.played(VibePattern::Danger, AlarmSrc::Risk, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 200, p));
    TEST_ASSERT_TRUE(a.allowHub(VibePattern::Danger, t0 + 1000));
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0 + 1000);
    TEST_ASSERT_TRUE(a.click(t0 + 1200, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)a.riskAck());
    a.reset();
    a.played(VibePattern::Danger, AlarmSrc::Hub, t0);
    TEST_ASSERT_TRUE(a.click(t0 + 200, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Danger,
                      (int)a.risk(Risk::Danger, false, VibePattern::Danger, t0 + 1000, muted));
    TEST_ASSERT_FALSE(muted);
    a.played(VibePattern::Test, AlarmSrc::Hub, t0 + 2000);
    TEST_ASSERT_TRUE(a.click(t0 + 2100, p));
    TEST_ASSERT_EQUAL((int)VibePattern::Test, (int)p);
    TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)a.hubAck(t0 + 2100));
    TEST_ASSERT_EQUAL((int)VibePattern::None, (int)a.riskAck());
  }
}

// Hub "vibrate" in fall state none (the Sandbox's proximity STOP = danger, re-sent ~4 s):
// OLED "Button: OK" while it can be OK'd; a short click turns motor + buzzer off in the
// loop pass that handles it and sends alarm_ack danger; re-sends of the same / a lower
// level are muted for ACK_HUB_HOLDOFF_DANGER_MS (after a SLOW OK: ACK_HUB_HOLDOFF_MS),
// then sound; a higher level sounds at once.
// With no alarm, a click does nothing (no event).
static void test_alarm_ack_hub_vibrate_click() {
  AckRig r;
  AppConfig cfg;
  cfg.devId = "arm-40";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 35000);
  TEST_ASSERT_EQUAL((int)Risk::Ok, (int)app.risk());
  TEST_ASSERT_EQUAL_STRING("Air --.-C  --%", r.disp.rows[1].c_str());
  // no alarm yet: a click does nothing
  size_t m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(0, eventsSince(r.out, m));
  // the STOP buzz: motor + buzzer on, "Button: OK"
  m = r.out.msgs.size();
  app.onCommand(kVibDanger);
  const uint32_t t1 = r.clk.ms;
  TEST_ASSERT_EQUAL(1, countEv(r.out, "vibrate", "danger", m));
  runApp(app, r.clk, 400);
  TEST_ASSERT_TRUE(r.vib.on);
  TEST_ASSERT_EQUAL_UINT16(BUZZER_FREQ_HZ, r.buz.hz);
  TEST_ASSERT_EQUAL_STRING("Button: OK", r.disp.rows[1].c_str());
  // click inside the first 600 ms pulse
  m = r.out.msgs.size();
  r.btn.down = true;
  runApp(app, r.clk, 100);
  r.btn.down = false;
  uint32_t ackAt = 0;
  for (int k = 0; k < 10 && !ackAt; ++k) {
    runApp(app, r.clk, 20);
    if (countEv(r.out, "alarm_ack", nullptr, m)) ackAt = r.clk.ms;
  }
  TEST_ASSERT_TRUE(ackAt > 0);
  TEST_ASSERT_TRUE(ackAt - t1 < VIB_DANGER_ON_MS);  // the pulse was still on
  TEST_ASSERT_EQUAL(1, countEv(r.out, "alarm_ack", "danger", m));
  TEST_ASSERT_EQUAL(1, eventsSince(r.out, m));
  TEST_ASSERT_FALSE(r.vib.on);  // off in the same pass
  TEST_ASSERT_EQUAL_UINT16(0, r.buz.hz);
  TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)app.alarmAck().hubAck(r.clk.ms));
  TEST_ASSERT_EQUAL((int)VibePattern::None, (int)app.alarmAck().riskAck());
  // the rest of the pattern does not come back; the OLED line goes; a second click: nothing
  const int pulses0 = r.vib.pulses, beeps0 = r.buz.beeps;
  runApp(app, r.clk, 3000);
  TEST_ASSERT_EQUAL(pulses0, r.vib.pulses);
  TEST_ASSERT_EQUAL(beeps0, r.buz.beeps);
  TEST_ASSERT_EQUAL_STRING("", r.disp.rows[1].c_str());  // large alarm acknowledgment banner
  m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(0, eventsSince(r.out, m));
  // STOP re-sent every 4 s: muted while the OK is younger than ACK_HUB_HOLDOFF_DANGER_MS
  // (one re-send), then it sounds
  m = r.out.msgs.size();
  uint32_t againAt = 0;
  int quiet = 0, pulsesBefore = -1;
  for (int k = 1; k <= 12 && !againAt; ++k) {
    const uint32_t at = t1 + 4000u * (uint32_t)k;
    if (at > r.clk.ms) runApp(app, r.clk, at - r.clk.ms);
    pulsesBefore = r.vib.pulses;
    const int n = countEv(r.out, "vibrate", "danger", m);
    app.onCommand(kVibDanger);
    if (countEv(r.out, "vibrate", "danger", m) > n)
      againAt = r.clk.ms;
    else
      ++quiet;
  }
  TEST_ASSERT_TRUE(againAt > 0);
  TEST_ASSERT_EQUAL_INT(1, quiet);
  TEST_ASSERT_EQUAL(pulses0, pulsesBefore);  // motor quiet the whole hold-off
  TEST_ASSERT_TRUE(againAt - ackAt >= ACK_HUB_HOLDOFF_DANGER_MS);
  TEST_ASSERT_TRUE(againAt - ackAt < ACK_HUB_HOLDOFF_DANGER_MS + 4000);  // at most one re-send late
  TEST_ASSERT_TRUE(r.out.logged("vibrate danger muted: wearer OK'd danger"));
  runApp(app, r.clk, 300);
  TEST_ASSERT_TRUE(r.vib.on);
  // SLOW (warning) OK'd: the next SLOW is muted, a STOP (danger) sounds at once
  runApp(app, r.clk, 4000);
  app.onCommand(kVibWarning);
  runApp(app, r.clk, 200);
  m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "alarm_ack", "warning", m));
  runApp(app, r.clk, 1000);
  app.onCommand(kVibWarning);
  TEST_ASSERT_EQUAL(0, countEv(r.out, "vibrate", "warning", m));
  app.onCommand(kVibDanger);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "vibrate", "danger", m));
  runApp(app, r.clk, 100);
  TEST_ASSERT_TRUE(r.vib.on);
  TEST_ASSERT_EQUAL((int)VibePattern::None, (int)app.alarmAck().hubAck(r.clk.ms));
  // all quiet again (pattern over, click window over): a click does nothing
  runApp(app, r.clk, AlarmAck::lengthMs(VibePattern::Danger) + ACK_CLICK_WINDOW_MS + 100);
  m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(0, eventsSince(r.out, m));
  // caution = one 200 ms pulse: a click 2 s after it ended still OKs it ...
  app.onCommand(kVibCaution);
  runApp(app, r.clk, AlarmAck::lengthMs(VibePattern::Caution) + 2000);
  m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "alarm_ack", "caution", m));
  // ... a click after the window does nothing
  runApp(app, r.clk, ACK_HUB_HOLDOFF_MS + 1000);
  m = r.out.msgs.size();
  app.onCommand(kVibCaution);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "vibrate", "caution", m));
  runApp(app, r.clk, AlarmAck::lengthMs(VibePattern::Caution) + ACK_CLICK_WINDOW_MS + 100);
  m = r.out.msgs.size();
  r.click(app);
  TEST_ASSERT_EQUAL(0, eventsSince(r.out, m));
  TEST_ASSERT_FALSE(r.out.logged("json overflow"));
}

// The fall flow keeps its button rules while an alarm sounds too: in check and in the
// countdown a click cancels the fall ("fall_cancel" button) and is no alarm OK; in help
// (OLED "Press button") one short click clears help ("help_clear" button) and is no
// alarm OK; the >= 3 s hold clears it too and its release is no click.
static void test_alarm_ack_fall_states_keep_button_rules() {
  AckRig r;
  AppConfig cfg;
  cfg.devId = "arm-41";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 35000);
  // check
  size_t m = r.out.msgs.size();
  app.onCommand(kFallTest);
  app.onCommand(kVibDanger);
  runApp(app, r.clk, 300);
  TEST_ASSERT_EQUAL((int)FallState::Check, (int)app.fallFlow().state());
  r.click(app);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "fall_cancel", "button", m));
  TEST_ASSERT_EQUAL(0, countEv(r.out, "alarm_ack", nullptr, m));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
  TEST_ASSERT_EQUAL((int)VibePattern::None, (int)app.alarmAck().hubAck(r.clk.ms));
  // countdown (field timers: 15 s check)
  runApp(app, r.clk, 6000);
  m = r.out.msgs.size();
  app.onCommand(kFallTest);
  runApp(app, r.clk, FALL_FLOW_CHECK_MS + 500);
  TEST_ASSERT_EQUAL((int)FallState::Countdown, (int)app.fallFlow().state());
  app.onCommand(kVibDanger);
  runApp(app, r.clk, 300);
  r.click(app);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "fall_cancel", "button", m));
  TEST_ASSERT_EQUAL(0, countEv(r.out, "alarm_ack", nullptr, m));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
  // help
  runApp(app, r.clk, 6000);
  m = r.out.msgs.size();
  app.onCommand(kFallTest);
  runApp(app, r.clk, FALL_FLOW_CHECK_MS + FALL_FLOW_COUNTDOWN_MS + 500);
  TEST_ASSERT_EQUAL((int)FallState::Help, (int)app.fallFlow().state());
  TEST_ASSERT_EQUAL(1, countEv(r.out, "help", "demo", m));
  app.onCommand(kVibDanger);
  runApp(app, r.clk, 300);
  TEST_ASSERT_TRUE(r.disp.rows[0].find("HELP!") == 0);
  TEST_ASSERT_EQUAL_STRING("Press button", r.disp.rows[3].c_str());
  runApp(app, r.clk, 1500);  // past FALL_FLOW_HELP_GRACE_MS
  r.click(app);  // one short click clears help
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
  TEST_ASSERT_EQUAL(0, countEv(r.out, "alarm_ack", nullptr, m));
  TEST_ASSERT_EQUAL(1, countEv(r.out, "help_clear", "button", m));
  // help again: the >= 3 s hold clears it too
  runApp(app, r.clk, 6000);
  m = r.out.msgs.size();
  app.onCommand(kFallTest);
  runApp(app, r.clk, FALL_FLOW_CHECK_MS + FALL_FLOW_COUNTDOWN_MS + 500);
  TEST_ASSERT_EQUAL((int)FallState::Help, (int)app.fallFlow().state());
  r.btn.down = true;
  runApp(app, r.clk, 3200);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "help_clear", "button", m));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)app.fallFlow().state());
  r.btn.down = false;
  runApp(app, r.clk, 300);
  TEST_ASSERT_EQUAL(0, countEv(r.out, "alarm_ack", nullptr, m));
}

// Risk alarm (demo heatstroke -> danger; AlertPolicy repeats it): a click while the danger
// pattern sounds OKs it; the repeats are muted for ACK_REALERT_MS; then the danger sounds
// again at the next 1-s tick because the risk is still there.
static void test_alarm_ack_risk_realert_after_ack_time() {
  AckRig r;
  AppConfig cfg;
  cfg.devId = "arm-42";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 40000);
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"scn\",\"name\":\"heatstroke\"}");
  size_t m = r.out.msgs.size();
  const uint32_t guard = r.clk.ms + 120000;
  while (countEv(r.out, "vibrate", "danger", m) == 0 && r.clk.ms < guard) runApp(app, r.clk, 20);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "vibrate", "danger", m));
  TEST_ASSERT_EQUAL((int)Risk::Danger, (int)app.risk());
  runApp(app, r.clk, 200);
  TEST_ASSERT_TRUE(r.vib.on);
  TEST_ASSERT_EQUAL_STRING("Button: OK", r.disp.rows[1].c_str());
  m = r.out.msgs.size();
  r.btn.down = true;
  runApp(app, r.clk, 100);
  r.btn.down = false;
  uint32_t ackAt = 0;
  for (int k = 0; k < 10 && !ackAt; ++k) {
    runApp(app, r.clk, 20);
    if (countEv(r.out, "alarm_ack", nullptr, m)) ackAt = r.clk.ms;
  }
  TEST_ASSERT_TRUE(ackAt > 0);
  TEST_ASSERT_EQUAL(1, countEv(r.out, "alarm_ack", "danger", m));
  TEST_ASSERT_FALSE(r.vib.on);
  TEST_ASSERT_EQUAL_UINT16(0, r.buz.hz);
  TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)app.alarmAck().riskAck());
  // muted until ACK_REALERT_MS after the OK (the danger repeat is every 60 s, 180 s at rest)
  const int pulses0 = r.vib.pulses;
  m = r.out.msgs.size();
  runApp(app, r.clk, ackAt + ACK_REALERT_MS - 20 - r.clk.ms);
  TEST_ASSERT_EQUAL(0, countEv(r.out, "vibrate", nullptr, m));
  TEST_ASSERT_EQUAL(pulses0, r.vib.pulses);
  TEST_ASSERT_EQUAL((int)Risk::Danger, (int)app.risk());
  TEST_ASSERT_TRUE(r.out.logged("alert danger muted: wearer OK'd danger"));
  // ... then the danger again, at once
  runApp(app, r.clk, LOGIC_PERIOD_MS + 100);
  const std::vector<uint32_t> at = eventTimes(r.out, "vibrate", "danger", m);
  TEST_ASSERT_EQUAL(1, (int)at.size());
  TEST_ASSERT_TRUE(at[0] >= ackAt + ACK_REALERT_MS);
  TEST_ASSERT_TRUE(at[0] <= ackAt + ACK_REALERT_MS + LOGIC_PERIOD_MS);
  TEST_ASSERT_TRUE(r.vib.pulses > pulses0);
  TEST_ASSERT_EQUAL((int)VibePattern::None, (int)app.alarmAck().riskAck());
}

// An OK belongs to one wearing session: core danger OK'd, then the band is taken off.
// Risk falls to the environment-only warning (not ok), but the ack is reset at
// "removed" (no "Button: OK" for the stopped alarm), so when the band is worn again and
// the core danger comes back before ACK_REALERT_MS, it sounds at once (not muted).
static void test_alarm_ack_reset_when_removed() {
  FakeClock clk;
  CaptureOut out;
  ScriptPpg ppg(&clk);
  ScriptSkin skin;
  ScriptImu im;
  FakeVib vib;
  FakeButton btn;
  ppg.onSkin = false;  // loose band on a working arm: no trusted HR, worn (the arm moves)
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.ppg = &ppg;
  h.skin = &skin;
  h.imu = &im;
  h.vibrator = &vib;
  h.button = &btn;
  AppConfig cfg;
  cfg.devId = "arm-43";
  ArmbandApp app(h, cfg);
  app.begin();
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":70,\"age\":35,\"work\":\"heavy\"}");
  // hot site, heavy work: the heat-balance estimate rises to danger without HR (as REG-REMOVED)
  uint32_t lastEnv = 0;
  bool first = true;
  auto env = [&]() {
    if (first || clk.ms - lastEnv >= 30000u) {
      char e[200];
      snprintf(e, sizeof(e),
               "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"robot-01\",\"ts\":%.0f,\"amb\":34.0,"
               "\"rh\":56.0,\"globe\":48.0,\"wbgt\":35.0,\"hi\":41.2}",
               (double)(1797382800000ull + clk.ms));
      app.onCommand(e);
      lastEnv = clk.ms;
      first = false;
    }
  };
  while (app.risk() != Risk::Danger && clk.ms < 120u * 60000u) {
    env();
    runApp(app, clk, 1000);
  }
  TEST_ASSERT_EQUAL(Risk::Danger, app.risk());
  TEST_ASSERT_TRUE(out.count("event", "\"ev\":\"vibrate\",\"detail\":\"danger\"") >= 1);
  // OK while the danger pattern sounds
  TEST_ASSERT_TRUE(app.alarmAck().clickable(clk.ms));
  size_t m = out.msgs.size();
  btn.down = true;
  runApp(app, clk, 100);
  btn.down = false;
  runApp(app, clk, 200);
  const uint32_t ackAt = clk.ms;
  TEST_ASSERT_EQUAL(1, countEv(out, "alarm_ack", "danger", m));
  TEST_ASSERT_EQUAL((int)VibePattern::Danger, (int)app.alarmAck().riskAck());
  // take it off: still on a table, skin cooling 1.5 C/min
  im.still = true;
  const uint32_t off = clk.ms;
  while (out.count("event", "\"ev\":\"removed\"") == 0 && clk.ms < off + 90000u) {
    env();
    skin.c = 34.0f - 1.5f * (float)(clk.ms - off) / 60000.0f;
    runApp(app, clk, 20);
  }
  TEST_ASSERT_EQUAL(1, out.count("event", "\"ev\":\"removed\""));
  runApp(app, clk, 2000);
  TEST_ASSERT_EQUAL((int)Risk::Warning, (int)app.risk());  // environment only: not ok
  TEST_ASSERT_EQUAL((int)VibePattern::None, (int)app.alarmAck().riskAck());
  TEST_ASSERT_FALSE(app.alarmAck().clickable(clk.ms));
  m = out.msgs.size();
  btn.down = true;  // handling the band: no OK, no event
  runApp(app, clk, 100);
  btn.down = false;
  runApp(app, clk, 200);
  TEST_ASSERT_EQUAL(0, countEv(out, "alarm_ack", nullptr, m));
  // put back on (PPG on skin, arm moving, skin warm, HR 150): core danger comes back
  im.still = false;
  skin.c = 34.0f;
  ppg.synth = SynthPpg(150);
  ppg.onSkin = true;
  m = out.msgs.size();
  while (app.risk() != Risk::Danger && clk.ms < ackAt + ACK_REALERT_MS) {
    env();
    runApp(app, clk, 20);
  }
  TEST_ASSERT_EQUAL(1, countEv(out, "worn", nullptr, m));
  TEST_ASSERT_EQUAL((int)Risk::Danger, (int)app.risk());
  TEST_ASSERT_TRUE(clk.ms < ackAt + ACK_REALERT_MS);  // inside the old ack's 5 min
  TEST_ASSERT_EQUAL(1, countEv(out, "vibrate", "danger", m));  // sounded at once
  TEST_ASSERT_FALSE(out.logged("alert danger muted"));
}

// The virtual worker reuses the simulator's simple body: its steady states are the
// simulator's (core 36.9 + M + K * heat), HR = hr_rest + work term + ECTemp slope.
static void test_virtual_worker_steady_states() {
  VwInputs in;
  in.hrRest = 68;
  in.age = 32;
  VirtualWorker vw;
  vw.reset(in);
  const float wbgt = wbgtOutdoorC(30.0f, 60.0f, 31.0f);
  const float heat = wbgt > 25.0f ? wbgt - 25.0f : 0.0f;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 36.9f + 0.10f + 0.03f * heat, vw.core());
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 68.0f, vw.hr());
  // heavy: core toward the heavy steady state, HR up by the work term + ECTemp slope
  in.work = ActLevel::Heavy;
  for (int i = 0; i < 1200; ++i) vw.step(in, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 36.9f + 0.75f + 0.12f * heat, vw.core());
  const float hrHeavy = vw.hr();
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 68.0f + 30.0f + ectempHrModel(vw.core()) - ectempHrModel(37.0f), hrHeavy);
  // dehydrated: +0.3 C core, +20 bpm on top of the HR that follows core
  in.dehydrated = true;
  for (int i = 0; i < 1200; ++i) vw.step(in, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 36.9f + 0.75f + 0.12f * heat + 0.3f, vw.core());
  TEST_ASSERT_TRUE(vw.hr() > hrHeavy + 20.0f);
  // heatstroke: toward 40.5 C fast; HR capped at 208 - 0.7 age
  in.heatstroke = true;
  for (int i = 0; i < 30; ++i) vw.step(in, 1.0f);
  TEST_ASSERT_TRUE(vw.core() > 39.5f);
  for (int i = 0; i < 300; ++i) vw.step(in, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 40.5f, vw.core());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, hrMaxTanaka(32), vw.hr());
}

// =============================================================================
// Sun exposure (sun_exposure.h): minutes in hot sun from the light sensor
// =============================================================================
static float sunFull(int k) { return (k % 4 == 0) ? 600.0f : 2150.0f; }  // arm faces away 1 s in 4
static float sunShade(int) { return 600.0f; }
static float sunMixed(int k) { return k < 20 ? 2150.0f : 600.0f; }       // 1/3 of the minute in sun

// Starts the minute clock at ms 0 (no reading). The second that ends a minute (every 60 s)
// already belongs to the next minute, so each block's first minute holds one second of the
// block before: harmless for the 50 % / 20 % fractions.
static void sunStart(SunExposure& s, uint32_t& ms) {
  ms = 0;
  s.update(NAN, false, NAN, false, ActLevel::Rest, ms);
}

// Feeds `minutes` minutes; the minute ends on the first second of the next one, so after
// sunFeed(n) exactly n more minutes are complete.
static void sunFeed(SunExposure& s, uint32_t& ms, int minutes, float (*mv)(int), float hi, bool actKnown,
                    ActLevel act, bool removed = false) {
  for (int m = 0; m < minutes; ++m)
    for (int k = 0; k < 60; ++k) {
      ms += 1000;
      s.update(removed ? NAN : mv(k), removed, hi, actKnown, act, ms);
    }
}

static void test_sun_limits_table() {
  int c, w;
  SunExposure::limits(true, ActLevel::Rest, 38.0f, c, w);
  TEST_ASSERT_EQUAL(45, c);
  TEST_ASSERT_EQUAL(60, w);
  SunExposure::limits(true, ActLevel::Light, 38.0f, c, w);
  TEST_ASSERT_EQUAL(45, c);
  TEST_ASSERT_EQUAL(60, w);
  SunExposure::limits(true, ActLevel::Moderate, 38.0f, c, w);
  TEST_ASSERT_EQUAL(30, c);
  TEST_ASSERT_EQUAL(45, w);
  SunExposure::limits(false, ActLevel::Rest, 38.0f, c, w);  // unknown work level -> moderate
  TEST_ASSERT_EQUAL(30, c);
  TEST_ASSERT_EQUAL(45, w);
  SunExposure::limits(true, ActLevel::Heavy, NAN, c, w);
  TEST_ASSERT_EQUAL(15, c);
  TEST_ASSERT_EQUAL(30, w);
  SunExposure::limits(true, ActLevel::Heavy, 45.0f, c, w);  // heat index >= 42: one row stricter
  TEST_ASSERT_EQUAL(10, c);
  TEST_ASSERT_EQUAL(20, w);
  SunExposure::limits(true, ActLevel::Light, 45.0f, c, w);
  TEST_ASSERT_EQUAL(30, c);
  TEST_ASSERT_EQUAL(45, w);
}

// Moderate work in hot sun: caution at 30 min, warning (break) at 45 min, one break edge per
// sun streak, and 15 shade minutes in a row clear it.
static void test_sun_counts_warns_and_resets_after_shade() {
  SunExposure s;
  uint32_t ms;
  sunStart(s, ms);
  sunFeed(s, ms, 29, sunFull, 38.0f, true, ActLevel::Moderate);
  TEST_ASSERT_TRUE(s.haveLight());
  TEST_ASSERT_TRUE(s.bright());  // the 9-s median ignores the arm turned away 1 s in 4
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 2150.0f, s.lightMv());
  TEST_ASSERT_EQUAL(29, s.minutes());
  TEST_ASSERT_EQUAL(0, s.level());
  sunFeed(s, ms, 1, sunFull, 38.0f, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(30, s.minutes());
  TEST_ASSERT_EQUAL(1, s.level());
  int m = 0;
  TEST_ASSERT_FALSE(s.takeBreak(m));
  sunFeed(s, ms, 15, sunFull, 38.0f, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(45, s.minutes());
  TEST_ASSERT_EQUAL(2, s.level());
  TEST_ASSERT_TRUE(s.takeBreak(m));
  TEST_ASSERT_EQUAL(45, m);
  TEST_ASSERT_FALSE(s.takeBreak(m));
  // lighter work raises the limits (warning at 60), heavier again: no second break edge
  sunFeed(s, ms, 1, sunFull, 38.0f, true, ActLevel::Light);
  TEST_ASSERT_EQUAL(46, s.minutes());
  TEST_ASSERT_EQUAL(1, s.level());
  sunFeed(s, ms, 1, sunFull, 38.0f, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(2, s.level());
  TEST_ASSERT_FALSE(s.takeBreak(m));
  // 14 shade minutes: not yet a break
  sunFeed(s, ms, 14, sunShade, 36.0f, true, ActLevel::Rest);
  TEST_ASSERT_FALSE(s.bright());
  TEST_ASSERT_EQUAL(47, s.minutes());
  TEST_ASSERT_EQUAL(14, s.shadeStreak());
  TEST_ASSERT_FALSE(s.takeReset(m));
  // the 15th: break credited
  sunFeed(s, ms, 1, sunShade, 36.0f, true, ActLevel::Rest);
  TEST_ASSERT_EQUAL(0, s.minutes());
  TEST_ASSERT_EQUAL(0, s.level());
  TEST_ASSERT_TRUE(s.takeReset(m));
  TEST_ASSERT_EQUAL(47, m);
  // a new streak may warn again
  sunFeed(s, ms, 45, sunFull, 38.0f, true, ActLevel::Moderate);
  TEST_ASSERT_TRUE(s.takeBreak(m));
}

// Not hot -> no count; no heat index -> counts (safety first); mixed sun and shade is not a
// break; a removed band pauses everything (no count, the shade streak kept).
static void test_sun_hot_gate_mixed_and_removed() {
  SunExposure s;
  uint32_t ms;
  sunStart(s, ms);
  sunFeed(s, ms, 10, sunFull, NAN, true, ActLevel::Moderate);  // no heat index known: counts
  TEST_ASSERT_EQUAL(10, s.minutes());
  sunFeed(s, ms, 10, sunFull, 30.0f, true, ActLevel::Moderate);  // heat index 30 < 33: not hot
  TEST_ASSERT_EQUAL(10, s.minutes());
  sunFeed(s, ms, 10, sunShade, NAN, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(10, s.shadeStreak());
  sunFeed(s, ms, 1, sunMixed, NAN, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(0, s.shadeStreak());
  TEST_ASSERT_EQUAL(10, s.minutes());
  sunFeed(s, ms, 14, sunShade, NAN, true, ActLevel::Moderate);
  TEST_ASSERT_EQUAL(14, s.shadeStreak());
  sunFeed(s, ms, 20, sunFull, NAN, true, ActLevel::Moderate, true);  // band off: skipped
  TEST_ASSERT_EQUAL(10, s.minutes());
  TEST_ASSERT_EQUAL(14, s.shadeStreak());
  int m;
  TEST_ASSERT_FALSE(s.takeReset(m));
  sunFeed(s, ms, 1, sunShade, NAN, true, ActLevel::Moderate);
  TEST_ASSERT_TRUE(s.takeReset(m));
  TEST_ASSERT_EQUAL(10, m);
  TEST_ASSERT_EQUAL(0, s.minutes());
}

struct FakeLight : hal::ILightSensor {
  float mv = 600.0f;
  bool begin() override { return true; }
  bool read(float& v) override {
    v = mv;
    return true;
  }
};

// The whole path on the app: light sensor + air sensor (heat index ~38 C) + moderate work.
// 45+ min in the sun -> risk warning with why "sun", sun_break event, telemetry light / sun /
// sun_min, OLED "SHADE 15 MIN NOW"; 15 min shade -> sun_reset, "sun" leaves why.
static void test_armband_app_sun_exposure_break() {
  FakeClock clk;
  CaptureOut out;
  FakeImu im;
  FakeVib vib;
  FakePartAir air;
  air.present = true;
  air.t = 33.0f;  // 33 C, 50 %RH -> heat index ~38 C: hot, below the 42 C extreme row
  FakeLight light;
  FakeDisplay disp;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  h.vibrator = &vib;
  h.ambient = &air;
  h.light = &light;
  h.display = &disp;
  AppConfig cfg;
  cfg.devId = "arm-21";
  ArmbandApp app(h, cfg);
  app.begin();
  TEST_ASSERT_TRUE(app.sensors().light);
  TEST_ASSERT_TRUE(hasEvent(out, "boot:fw " FW_VERSION " sensors imu amb light"));
  TEST_ASSERT_EQUAL(1, out.count("status", "\"light\":true"));
  app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"work\":\"moderate\"}");
  light.mv = 2150.0f;
  runApp(app, clk, 47u * 60000u);
  TEST_ASSERT_EQUAL((int)Risk::Warning, (int)app.risk());
  TEST_ASSERT_TRUE(app.why() & WHY_SUN);
  bool brk = false;
  for (const std::string& e : eventList(out))
    if (e.rfind("sun_break:sun 45 min hi ", 0) == 0 && e.find(" moderate") != std::string::npos) brk = true;
  TEST_ASSERT_TRUE(brk);
  JsonDocument d = lastTelemetry(out);
  TEST_ASSERT_EQUAL(2150, d["light"].as<int>());
  TEST_ASSERT_TRUE(d["sun"].as<bool>());
  TEST_ASSERT_TRUE(d["sun_min"].as<int>() >= 45);
  TEST_ASSERT_EQUAL(45, d["sun_lim"].as<int>());  // moderate work, heat index < 42
  TEST_ASSERT_TRUE(d["sensors"]["light"].as<bool>());
  TEST_ASSERT_TRUE(arrayHas(d["why"], "sun"));
  TEST_ASSERT_EQUAL_STRING("SHADE 15 MIN NOW", app.pageRow(4));
  // shade: after 15 minutes the break is credited and "sun" leaves the reasons
  light.mv = 600.0f;
  const size_t ev0 = eventList(out).size();
  runApp(app, clk, 19u * 60000u);
  bool reset = false;
  const std::vector<std::string> ev = eventList(out);
  for (size_t i = ev0; i < ev.size(); ++i)
    if (ev[i].rfind("sun_reset:shade 15 min after sun ", 0) == 0) reset = true;
  TEST_ASSERT_TRUE(reset);
  TEST_ASSERT_EQUAL(0, app.sun().minutes());
  TEST_ASSERT_FALSE(app.why() & WHY_SUN);
  TEST_ASSERT_TRUE(app.why() & WHY_HI);  // the heat index (>= 33 C) alone stays at caution
  d = lastTelemetry(out);
  TEST_ASSERT_FALSE(d["sun"].as<bool>());
  TEST_ASSERT_EQUAL(0, d["sun_min"].as<int>());
  TEST_ASSERT_EQUAL(45, d["sun_lim"].as<int>());
  TEST_ASSERT_EQUAL_STRING("Sun   0/45 min", app.pageRow(4));
}

// No light sensor: light / sun / sun_min null, sensors.light false, no OLED sun row.
static void test_armband_app_no_light_sensor_nulls() {
  DemoRig r;
  AppConfig cfg;
  cfg.devId = "arm-22";
  ArmbandApp app(r.h, cfg);
  app.begin();
  runApp(app, r.clk, 5000);
  JsonDocument d = lastTelemetry(r.out);
  TEST_ASSERT_TRUE(d["light"].isNull());
  TEST_ASSERT_TRUE(d["sun"].isNull());
  TEST_ASSERT_TRUE(d["sun_min"].isNull());
  TEST_ASSERT_TRUE(d["sun_lim"].isNull());
  TEST_ASSERT_FALSE(d["sensors"]["light"].as<bool>());
  TEST_ASSERT_FALSE(app.sensors().light);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_live_motion_keeps_full_reports_and_events_identical);
  RUN_TEST(test_heat_index_nws_table);
  RUN_TEST(test_wet_bulb_stull);
  RUN_TEST(test_wbgt_bernard);
  RUN_TEST(test_ectemp_constant_hr_75);
  RUN_TEST(test_ectemp_high_hr_raises_ct);
  RUN_TEST(test_ectemp_no_hr_grows_variance);
  RUN_TEST(test_psi_endpoints);
  RUN_TEST(test_hr_60);
  RUN_TEST(test_hr_90);
  RUN_TEST(test_hr_150);
  RUN_TEST(test_hr_motion_artifact_lowers_quality);
  RUN_TEST(test_hr_off_skin);
  RUN_TEST(test_fall_detection);
  RUN_TEST(test_motion_act_levels_and_rest);
  RUN_TEST(test_risk_escalation_timing);
  RUN_TEST(test_risk_deescalates_to_highest_recent_level);
  RUN_TEST(test_risk_removed_ignores_body_and_hr_sustained);
  RUN_TEST(test_alert_policy_and_vibe);
  RUN_TEST(test_wear_state);
  RUN_TEST(test_telemetry_json_fields_and_nulls);
  RUN_TEST(test_telemetry_acc_rounding_and_nan);
  RUN_TEST(test_armband_app_no_sensors_sends_nulls);
  RUN_TEST(test_command_parsing);
  RUN_TEST(test_armband_app_commands);
  RUN_TEST(test_robot_app_modes);
  RUN_TEST(test_wear_loose_band_hot_air_and_falling_skin);
  RUN_TEST(test_globe_small_ball_conversion);
  RUN_TEST(test_hr_strong_dicrotic_wave);
  RUN_TEST(test_motion_accel_offset_rest);
  RUN_TEST(test_armband_app_stale_fast_sensors);
  RUN_TEST(test_armband_app_core_stale_and_legal_wbgt);
  RUN_TEST(test_core_kalman_process_model);
  RUN_TEST(test_core_kalman_hr_offset_and_gating);
  RUN_TEST(test_core_kalman_age);
  RUN_TEST(test_core_kalman_unknown_work_is_hr_only);
  RUN_TEST(test_core_kalman_divergence_sparse_hr);
  RUN_TEST(test_core_kalman_divergence_rule);
  RUN_TEST(test_core_kalman_gate_widens);
  RUN_TEST(test_core_kalman_low_hr_in_heat_danger_guard);
  RUN_TEST(test_core_kalman_g_needs_strong_evidence);
  RUN_TEST(test_core_kalman_persistent_hr_artifact);
  RUN_TEST(test_core_kalman_boot_hot_worker);
  RUN_TEST(test_armband_app_no_imu_rest);
  RUN_TEST(test_armband_app_no_sensors_core_null);
  RUN_TEST(test_armband_app_core_null_until_first_body_minute);
  RUN_TEST(test_armband_app_core_starts_on_first_hr_minute);
  RUN_TEST(test_armband_app_removed_drops_body_reasons);
  RUN_TEST(test_risk_removed_drops_body_reasons_at_once);
  RUN_TEST(test_risk_workload_rule_and_core_danger);
  RUN_TEST(test_cool_target_validation);
  RUN_TEST(test_armband_app_fall_gate_boot_and_worn);
  RUN_TEST(test_crc8_poly31_check_values);
  RUN_TEST(test_dht20_decode);
  RUN_TEST(test_lis3dh_hr_8g_conversion);
  RUN_TEST(test_sensor_pick_first_then_second);
  RUN_TEST(test_demo_fall_command_parsing);
  RUN_TEST(test_demo_fall_io_json_fields);
  RUN_TEST(test_largest_messages_fit_json_buffer);
  RUN_TEST(test_sun_limits_table);
  RUN_TEST(test_sun_counts_warns_and_resets_after_shade);
  RUN_TEST(test_sun_hot_gate_mixed_and_removed);
  RUN_TEST(test_armband_app_sun_exposure_break);
  RUN_TEST(test_armband_app_no_light_sensor_nulls);
  RUN_TEST(test_virtual_worker_steady_states);
  RUN_TEST(test_demo_fever_heavy_caution_within_120s);
  RUN_TEST(test_demo_heatstroke_danger_within_60s);
  RUN_TEST(test_demo_ttl_off_and_hub_off);
  RUN_TEST(test_demo_keeps_real_ppg);
  RUN_TEST(test_fall_flow_events_button_buzzer_oled);
  RUN_TEST(test_fall_real_imu_candidate_and_moved);
  RUN_TEST(test_alarm_ack_rules);
  RUN_TEST(test_alarm_ack_hub_vibrate_click);
  RUN_TEST(test_alarm_ack_fall_states_keep_button_rules);
  RUN_TEST(test_alarm_ack_risk_realert_after_ack_time);
  RUN_TEST(test_alarm_ack_reset_when_removed);
  return UNITY_END();
}
