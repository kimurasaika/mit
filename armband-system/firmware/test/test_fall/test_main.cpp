// Unity tests for the fall detector port: Korn's decision tree
// (lib/core/fall_tree.h + fall_tree_model.h) and his alarm flow
// (lib/core/fall_flow.h), next to our threshold rule (core::Motion, motion.h)
// on the same samples. Run: pio test -e native   (-v prints the survey table)
//
// 1. Feature math on a hand-computed window, peak-search anchoring.
// 2. Survey: synthetic 25 Hz traces in g (device frame as the simulator: x up
//    the hanging upper arm, y forward, z out of the band face). Falls and daily
//    activities (ADL) that must not be falls. Each trace goes through a bare
//    FallTree (every verdict), a Motion (rule edges) and a FallFlow (which
//    candidate starts the flow). The trace parameters are physical guesses
//    written down before the first run (see each generator) and were NOT tuned
//    to make the tree pass: the asserts pin the observed results, and the
//    wrong ones are marked KNOWN LIMIT (also in the fall test report).
//    Plus the PC simulator's own worker (lib/sim SimWorld): a full shift of
//    work (hammering, carrying, band removal) and its scheduled fall.
// 3. FallFlow: timers, cancel paths, button, hub, gate, trigger.
// 4. ArmbandApp wiring: one fall = one flow after a cancel (the threshold rule's
//    late edge), and the PC simulator as the hub runs it (sim_main: SimWorld +
//    ArmbandApp, the simulated worker on the band button).
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>
#include <vector>

#include "armband_app.h"
#include "fall_flow.h"
#include "fall_tree.h"
#include "motion.h"
#include "sim_rng.h"
#include "sim_world.h"

using namespace core;

void setUp() {}
void tearDown() {}

namespace {

const float kPi = 3.14159265f;
const float kDt = 0.04f;        // s per sample (25 Hz = IMU_PERIOD_MS)
const float kArmL = 0.18f;      // m, shoulder to band (as lib/sim)
const float kG0 = 9.80665f;
const float kClipHi = 8.188f;   // LIS3DH +-8 g, 12-bit HR: +2047 digits * 4 mg
const float kClipLo = -8.192f;  //                          -2048 digits * 4 mg

// ---------------------------------------------------------------- vectors ---
struct V3 {
  float x, y, z;
};
V3 v3(float x, float y, float z) {
  V3 v = {x, y, z};
  return v;
}
V3 add(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
V3 mul(V3 a, float k) { return v3(a.x * k, a.y * k, a.z * k); }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float norm(V3 a) { return sqrtf(dot(a, a)); }
V3 unit(V3 a) { return mul(a, 1.0f / norm(a)); }
V3 slerp(V3 a, V3 b, float f) {
  a = unit(a);
  b = unit(b);
  const float c = fmaxf(-1.0f, fminf(1.0f, dot(a, b)));
  const float om = acosf(c);
  if (om < 1e-4f) return a;
  const float s = sinf(om);
  return add(mul(a, sinf((1.0f - f) * om) / s), mul(b, sinf(f * om) / s));
}

const V3 kHang = {1, 0, 0};  // standing, upper arm hanging: gravity reaction along +x

// ------------------------------------------------------------- generator ---
// Builds a trace sample by sample. put() adds sensor noise and clips each axis
// like our LIS3DH at +-8 g (clip = false: the +-16 g reference of Korn's sketch).
class Gen {
 public:
  explicit Gen(uint64_t seed, bool clip = true) : rng_(seed), clip_(clip) {}
  std::vector<V3> s;
  float noise = 0.01f;  // g RMS per axis

  float t() const { return (float)s.size() * kDt; }
  float gauss() { return (float)rng_.gauss(); }
  float uni(float a, float b) { return (float)rng_.range(a, b); }

  void put(V3 f) {
    V3 v = v3(f.x + noise * gauss(), f.y + noise * gauss(), f.z + noise * gauss());
    if (clip_) {
      v.x = fmaxf(kClipLo, fminf(kClipHi, v.x));
      v.y = fmaxf(kClipLo, fminf(kClipHi, v.y));
      v.z = fmaxf(kClipLo, fminf(kClipHi, v.z));
    }
    s.push_back(v);
  }

  // Standing / sitting / lying still: gravity along `up` with a slow 1-3 deg sway.
  void still(V3 up, float secs, float sway = 0.03f) {
    const int n = (int)(secs * 25.0f + 0.5f);
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      put(unit(add(up, v3(0, sway * sinf(2 * kPi * 0.31f * tt), sway * sinf(2 * kPi * 0.19f * tt + 1.0f)))));
    }
  }

  // Arm pendulum (the simulator's model, lib/sim/sim_world.cpp subStep10ms):
  // swing theta0 sin(2 pi f t) in the x-y plane, body bounce `bounce` g at 2f,
  // tangential + centripetal acceleration at 0.18 m from the shoulder, plus a
  // heel-strike transient of heelMin..heelMax g (one sample) at every step.
  void swing(float secs, float theta0, float f, float bounce, float heelMin, float heelMax) {
    const int n = (int)(secs * 25.0f + 0.5f);
    const float om = 2 * kPi * f;
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      const float phi = om * tt;
      const float th = theta0 * sinf(phi);
      const float thd = theta0 * om * cosf(phi);
      const float thdd = -theta0 * om * om * sinf(phi);
      const float av = bounce * sinf(2 * phi);
      const float at = kArmL * thdd / kG0, ac = kArmL * thd * thd / kG0;
      // one heel strike per step (two per swing cycle), when 2*phi crosses 0 mod 2 pi
      const float stepPh = fmodf(2 * phi, 2 * kPi);
      const float heel = stepPh < 2 * kPi * 2 * f * kDt ? uni(heelMin, heelMax) : 0.0f;
      put(v3(cosf(th) * (1 + av + heel) + ac, sinf(th) * (1 + av + heel) + at, 0.08f * bounce * sinf(2 * phi + 1.3f)));
    }
  }

  // Running in place: 2.6 steps/s; flight 35 % of each step (0.15 g), stance =
  // half-sine of 2.3 g (mean over a step = 1 g); arm swing 0.6 rad at 1.3 Hz.
  void runInPlace(float secs) {
    const int n = (int)(secs * 25.0f + 0.5f);
    const float f = 1.3f, om = 2 * kPi * f, theta0 = 0.6f;
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      const float phi = om * tt;
      const float th = theta0 * sinf(phi);
      const float thd = theta0 * om * cosf(phi), thdd = -theta0 * om * om * sinf(phi);
      const float p = fmodf(tt * 2.6f, 1.0f);
      const float vert = p < 0.35f ? 0.15f : 2.3f * sinf(kPi * (p - 0.35f) / 0.65f);
      const float at = kArmL * thdd / kG0, ac = kArmL * thd * thd / kG0;
      put(v3(cosf(th) * vert + ac, sinf(th) * vert + at, 0.05f * gauss()));
    }
  }

  // A fall from posture `from` to lying with gravity along `to`:
  //   losing balance 0.32 s (|a| 1 -> 0.8, 20 % of the rotation),
  //   falling 0.40 s at |a| ~ dip (to 75 % of the rotation),
  //   impact: peak g along the final up vector tilted 20 % back, then 0.45 peak,
  //   settling 0.6 s (decaying 6 Hz oscillation, 0.5 g).
  void fall(V3 from, V3 to, float dip, float peak) {
    for (int i = 0; i < 8; ++i) {
      const float f = i / 8.0f;
      put(mul(slerp(from, to, 0.2f * f), 1.0f - 0.2f * f));
    }
    for (int i = 0; i < 10; ++i) {
      const float f = i / 10.0f;
      put(mul(slerp(from, to, 0.2f + 0.55f * f), fmaxf(0.0f, dip + 0.04f * gauss())));
    }
    put(mul(slerp(to, from, 0.2f), peak));
    put(mul(unit(to), 0.45f * peak));
    for (int i = 0; i < 15; ++i) {
      const float tt = i * kDt;
      const float osc = 0.5f * expf(-tt / 0.15f) * sinf(2 * kPi * 6.0f * tt);
      put(add(mul(unit(to), 1.0f + osc), v3(0.1f * osc, 0.1f * osc, 0)));
    }
  }

  // Sitting down hard: lowering 0.4 s (|a| 1 -> dip, trunk lean to `to`),
  // seat impact `impact` g then 1.4 g, settling 0.4 s.
  void sitHard(V3 from, V3 to, float dip, float impact) {
    for (int i = 0; i < 10; ++i) {
      const float f = i / 10.0f;
      put(mul(slerp(from, to, 0.8f * f), 1.0f - (1.0f - dip) * fminf(1.0f, f * 2.5f)));
    }
    put(mul(unit(to), impact));
    put(mul(unit(to), 1.4f));
    for (int i = 0; i < 10; ++i) {
      const float tt = i * kDt;
      put(mul(unit(to), 1.0f + 0.25f * expf(-tt / 0.12f) * sinf(2 * kPi * 5.0f * tt)));
    }
  }

  // Slow posture change from `from` to `to` over secs with gentle |a| ripple.
  void turn(V3 from, V3 to, float secs, float ripple) {
    const int n = (int)(secs * 25.0f + 0.5f);
    for (int i = 0; i < n; ++i) {
      const float f = 0.5f - 0.5f * cosf(kPi * (i + 1) / (float)n);
      put(mul(slerp(from, to, f), 1.0f + ripple * sinf(2 * kPi * 1.5f * t())));
    }
  }

  // Arm raise forward to horizontal (90 deg, cosine profile over riseS), hold,
  // lower, rest; pendulum accelerations at 0.18 m.
  void armRaise(float riseS, float holdS, float restS) {
    const float A = kPi / 2;
    auto seg = [&](float secs, int dir) {
      const int n = (int)(secs * 25.0f + 0.5f);
      const float w = kPi / secs;
      for (int i = 0; i < n; ++i) {
        const float tt = i * kDt;
        const float c = cosf(w * tt), sn = sinf(w * tt);
        float th = 0.5f * A * (1 - c), thd = 0.5f * A * w * sn, thdd = 0.5f * A * w * w * c;
        if (dir < 0) {
          th = A - th;
          thd = -thd;
          thdd = -thdd;
        }
        const float at = kArmL * thdd / kG0, ac = kArmL * thd * thd / kG0;
        put(v3(cosf(th) + ac, sinf(th) + at, 0));
      }
    };
    seg(riseS, +1);
    still(v3(0, 1, 0), holdS, 0.02f);
    seg(riseS, -1);
    still(kHang, restS, 0.02f);
  }

  // Hammering: the simulator's hammer swing (0.35 rad at 2 Hz, bounce 0.15 g)
  // with a strike of 3-4 g (one sample, along the swing) at the bottom of each swing.
  void hammer(float secs) {
    const int n = (int)(secs * 25.0f + 0.5f);
    const float f = 2.0f, om = 2 * kPi * f, theta0 = 0.35f;
    float lastStrike = -1;
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      const float phi = om * tt;
      const float th = theta0 * sinf(phi);
      const float thd = theta0 * om * cosf(phi), thdd = -theta0 * om * om * sinf(phi);
      const float av = 0.15f * sinf(2 * phi);
      const float at = kArmL * thdd / kG0, ac = kArmL * thd * thd / kG0;
      float jolt = 0;
      const float ph = fmodf(phi, 2 * kPi);
      if (ph >= 1.5f * kPi && tt - lastStrike > 0.3f) {
        jolt = uni(3.0f, 4.0f);
        lastStrike = tt;
      }
      put(v3(cosf(th) * (1 + av) + ac, sinf(th) * (1 + av) + at + jolt, 0.02f * gauss()));
    }
  }

  // Clapping: 3 claps/s, upper arm small swing (0.15 rad at 3 Hz), a 3-3.5 g
  // spike (one sample, across the band) at each clap.
  void clap(float secs) {
    const int n = (int)(secs * 25.0f + 0.5f);
    const float f = 3.0f, om = 2 * kPi * f, theta0 = 0.15f;
    float lastClap = -1;
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      const float phi = om * tt;
      const float th = theta0 * sinf(phi);
      const float thd = theta0 * om * cosf(phi), thdd = -theta0 * om * om * sinf(phi);
      const float at = kArmL * thdd / kG0, ac = kArmL * thd * thd / kG0;
      float spike = 0;
      if (fmodf(phi, 2 * kPi) >= kPi && tt - lastClap > 0.2f) {
        spike = uni(3.0f, 3.5f);
        lastClap = tt;
      }
      put(v3(cosf(th) + ac, sinf(th) + at, spike));
    }
  }

  // The band handled in the hand (the simulator's put-on / take-off motion).
  void handle(V3 up, float secs) {
    const int n = (int)(secs * 25.0f + 0.5f);
    for (int i = 0; i < n; ++i) {
      const float tt = t();
      put(add(unit(up), v3(0.35f * sinf(2 * kPi * 1.7f * tt), 0.30f * sinf(2 * kPi * 2.3f * tt + 0.7f),
                           0.20f * sinf(2 * kPi * 1.1f * tt + 1.9f))));
    }
  }

  // One counter-movement jump: dip 0.3 s (0.75 g), push-off 0.12 s (1.9 g),
  // flight 0.4 s (0.12 g), landing 4.0 g then 2.4 g, absorbing 0.3 s (1.2 g),
  // arm tilting up to 20 deg and back.
  void jump() {
    const V3 tilt = v3(cosf(0.35f), sinf(0.35f), 0);
    for (int i = 0; i < 8; ++i) put(mul(slerp(kHang, tilt, i / 8.0f), 0.75f));
    for (int i = 0; i < 3; ++i) put(mul(tilt, 1.9f));
    for (int i = 0; i < 10; ++i) put(mul(slerp(tilt, kHang, i / 10.0f), 0.12f));
    put(mul(kHang, 4.0f));
    put(mul(kHang, 2.4f));
    for (int i = 0; i < 7; ++i) put(mul(kHang, 1.2f));
  }

 private:
  sim::Rng rng_;
  bool clip_;
};

// Lying directions after a fall (~80-85 deg from hanging), see Gen::fall.
const V3 kProne = {0.15f, -0.20f, 0.97f};
const V3 kSupine = {0.10f, 0.20f, -0.97f};
const V3 kSide = {0.20f, 0.97f, 0.10f};
const V3 kSitLean = {0.966f, 0.259f, 0};  // 15 deg trunk lean

hal::ImuSample imu(const V3& v) {
  hal::ImuSample s;
  s.ax = v.x;
  s.ay = v.y;
  s.az = v.z;
  s.gx = s.gy = s.gz = 0;
  return s;
}

// ---------------------------------------------------------------- traces ---
struct Trace {
  const char* name;
  bool fall;
  std::vector<V3> s;
};

std::vector<Trace> makeTraces() {
  std::vector<Trace> out;
  auto addT = [&](const char* name, bool fall, Gen& g) {
    Trace t;
    t.name = name;
    t.fall = fall;
    t.s = g.s;
    out.push_back(t);
  };
  {  // forward fall from standing: dip 0.25 g, 4.5 g, prone
    Gen g(11);
    g.still(kHang, 10);
    g.fall(kHang, kProne, 0.25f, 4.5f);
    g.still(kProne, 25, 0.01f);
    addT("fall_forward", true, g);
  }
  {  // backward fall: dip 0.30 g, 3.5 g (buttocks / back first), supine
    Gen g(12);
    g.still(kHang, 10);
    g.fall(kHang, kSupine, 0.30f, 3.5f);
    g.still(kSupine, 25, 0.01f);
    addT("fall_backward", true, g);
  }
  {  // sideways fall onto the arm: less free fall (0.45 g), 5.5 g
    Gen g(13);
    g.still(kHang, 10);
    g.fall(kHang, kSide, 0.45f, 5.5f);
    g.still(kSide, 25, 0.01f);
    addT("fall_sideways", true, g);
  }
  {  // hard forward fall, 11 g true peak: our +-8 g LIS3DH clips it
    Gen g(14);
    g.still(kHang, 10);
    g.fall(kHang, kProne, 0.20f, 11.0f);
    g.still(kProne, 25, 0.01f);
    addT("fall_hard_clipped_8g", true, g);
  }
  {  // same trace at +-16 g (Korn's range), for comparison only
    Gen g(14, false);
    g.still(kHang, 10);
    g.fall(kHang, kProne, 0.20f, 11.0f);
    g.still(kProne, 25, 0.01f);
    addT("ref_hard_unclipped_16g", true, g);
  }
  {  // trip while walking: walking 10 s, forward fall (dip 0.35, 4 g), prone
    Gen g(15);
    g.noise = 0.02f;
    g.swing(10, 0.35f, 0.9f, 0.25f, 0.20f, 0.45f);
    g.noise = 0.01f;
    g.fall(kHang, kProne, 0.35f, 4.0f);
    g.still(kProne, 25, 0.01f);
    addT("fall_trip_walking", true, g);
  }
  {  // walking 2 min with arm swing (20 deg at 0.9 Hz, bounce 0.25 g, heel 0.2-0.45 g)
    Gen g(21);
    g.noise = 0.02f;
    g.swing(120, 0.35f, 0.9f, 0.25f, 0.20f, 0.45f);
    addT("adl_walk_2min", false, g);
  }
  {  // running in place 30 s, then standing still
    Gen g(22);
    g.still(kHang, 6);
    g.runInPlace(30);
    g.still(kHang, 10);
    addT("adl_run_in_place", false, g);
  }
  {  // sitting down hard: dip 0.6 g, seat impact 2.0 g, 15 deg lean, sitting still
    Gen g(23);
    g.still(kHang, 10);
    g.sitHard(kHang, kSitLean, 0.6f, 2.0f);
    g.still(kSitLean, 25);
    addT("adl_sit_down_hard", false, g);
  }
  {  // lying down slowly: sit gently, then lie down over 4 s, lie still
    Gen g(24);
    g.still(kHang, 10);
    g.turn(kHang, kSitLean, 1.5f, 0.08f);
    g.still(kSitLean, 3);
    g.turn(kSitLean, kSupine, 4.0f, 0.06f);
    g.still(kSupine, 25, 0.01f);
    addT("adl_lie_down_slowly", false, g);
  }
  {  // arm raise / lower x10 (90 deg in 1 s, hold 0.6 s, lower 1 s, rest 1 s)
    Gen g(25);
    g.still(kHang, 6);
    for (int i = 0; i < 10; ++i) g.armRaise(1.0f, 0.6f, 1.0f);
    g.still(kHang, 10);
    addT("adl_arm_raise_lower", false, g);
  }
  {  // hammering 30 s (3-4 g strikes, 2 Hz), then standing
    Gen g(26);
    g.still(kHang, 6);
    g.hammer(30);
    g.still(kHang, 10);
    addT("adl_hammering", false, g);
  }
  {  // clapping 20 s (3-3.5 g spikes, 3/s), then standing
    Gen g(27);
    g.still(kHang, 6);
    g.clap(20);
    g.still(kHang, 10);
    addT("adl_clapping", false, g);
  }
  {  // band dropped 5 cm onto a table: handled, held 1 s, 0.1 s free fall, 4 g, flat
    Gen g(28);
    const V3 held = v3(0.5f, 0, 0.866f);  // 30 deg from flat
    g.still(kHang, 6);
    g.handle(held, 6);
    g.still(held, 1, 0.02f);
    g.put(mul(unit(held), 0.03f));
    g.put(mul(unit(held), 0.03f));
    g.put(mul(unit(held), 0.40f));
    g.put(v3(0, 0, 4.0f));
    g.put(v3(0, 0, 1.6f));
    g.noise = 0.004f;
    g.still(v3(0, 0, 1), 25, 0.0f);
    addT("adl_band_drop_5cm", false, g);
  }
  {  // five jumps, 1.5 s apart, then standing still
    Gen g(29);
    g.still(kHang, 8);
    for (int i = 0; i < 5; ++i) {
      g.jump();
      g.still(kHang, 1.5f);
    }
    g.still(kHang, 20);
    addT("adl_jumping_x5", false, g);
  }
  {  // one jump, then standing still
    Gen g(30);
    g.still(kHang, 8);
    g.jump();
    g.still(kHang, 25);
    addT("adl_single_jump", false, g);
  }
  {  // standing still, the arm knocks a wall once (3 g, one sample), still again
    Gen g(31);
    g.still(kHang, 10);
    g.put(v3(1.0f, 0, 3.0f));
    g.still(kHang, 25);
    addT("adl_knock_while_still", false, g);
  }
  return out;
}

// ---------------------------------------------------------------- survey ---
struct Survey {
  int windows = 0, treeFalls = 0, ruleFalls = 0;
  float treeAtS = -1, ruleAtS = -1;  // first tree "fall" verdict / first rule edge
  FallTreeResult shown;  // the first "fall" window, else the window with the highest peak
  bool haveShown = false;
  FallSrc flowSrc = FallSrc::None;  // the first candidate the FallFlow started
  float flowAtS = -1;
  const char* flowEnd = "-";        // how that first flow ended: help | moved | (still running)
  int candidates = 0;               // every candidate over the trace (demo timers, no button)
  float maxMag = 0;
};

Survey survey(const std::vector<V3>& s) {
  Survey r;
  FallTree tree;
  Motion m;
  FallFlow flow;
  uint32_t t = 1000;
  for (size_t i = 0; i < s.size(); ++i, t += 40) {
    const V3& v = s[i];
    const float ts = (float)(t - 1000) / 1000.0f;
    r.maxMag = fmaxf(r.maxMag, norm(v));
    FallTreeResult res;
    if (tree.push(v.x, v.y, v.z, res)) {
      ++r.windows;
      if (res.isFall && ++r.treeFalls == 1) r.treeAtS = ts;
      const bool firstFall = res.isFall && (!r.haveShown || !r.shown.isFall);
      if (firstFall || !r.haveShown || (!r.shown.isFall && res.features[0] > r.shown.features[0])) {
        r.shown = res;
        r.haveShown = true;
      }
    }
    m.push(imu(v), t);
    const bool rule = m.takeFall();
    if (rule && ++r.ruleFalls == 1) r.ruleAtS = ts;
    flow.pushSample(t, v.x, v.y, v.z, rule, false);
    flow.tick(t, true);
    FallSrc src;
    FallBy by;
    if (flow.takeCandidate(src)) {
      ++r.candidates;
      if (r.flowSrc == FallSrc::None) {
        r.flowSrc = src;
        r.flowAtS = ts;
        r.flowEnd = "running";
      }
    }
    if (flow.takeCancelled(by) && strcmp(r.flowEnd, "running") == 0) r.flowEnd = fallByName(by);
    if (flow.takeHelp(src) && strcmp(r.flowEnd, "running") == 0) r.flowEnd = "help";
  }
  return r;
}

void printSurveyHeader() {
  printf("\n%-24s %-4s %5s | %4s %4s %6s %4s %6s | %-9s %6s %-7s | %6s %6s %6s %6s %6s %6s\n", "trace", "kind",
         "max_g", "win", "tree", "tree_s", "rule", "rule_s", "flow", "at_s", "end", "peak", "min", "drop", "std",
         "post", "turn");
}

void printSurvey(const char* name, const char* kind, const Survey& r) {
  printf("%-24s %-4s %5.2f | %4d %4d %6.1f %4d %6.1f | %-9s %6.1f %-7s |", name, kind, r.maxMag, r.windows,
         r.treeFalls, r.treeAtS, r.ruleFalls, r.ruleAtS, r.flowSrc == FallSrc::None ? "-" : fallSrcName(r.flowSrc),
         r.flowAtS, r.flowEnd);
  if (r.haveShown) {
    const float* f = r.shown.features;
    printf(" %6.2f %6.2f %6.2f %6.3f %6.3f %6.1f%s\n", f[0], f[1], f[2], f[3], f[4], f[5],
           r.shown.isFall ? "  FALL" : "");
  } else {
    printf("   (no window: |a| never reached 1.8 g)\n");
  }
}

const Trace* findTrace(const std::vector<Trace>& ts, const char* name) {
  for (const Trace& t : ts)
    if (strcmp(t.name, name) == 0) return &t;
  return nullptr;
}

// Expected survey results, pinned from the first run (see the file header).
struct Expect {
  const char* name;
  bool tree;     // at least one tree "fall" verdict
  bool rule;     // at least one rule edge
  FallSrc flow;  // first candidate the flow starts (None = no candidate)
  const char* note;
};
const Expect kExpect[] = {
    {"fall_forward", true, true, FallSrc::TreeRule, ""},
    {"fall_backward", true, true, FallSrc::TreeRule, ""},
    {"fall_sideways", true, false, FallSrc::Tree, "rule misses: free fall only 0.45 g (rule needs < 0.35 g)"},
    {"fall_hard_clipped_8g", false, true, FallSrc::Rule, "tree misses: hard impact, std_g 0.70 > 0.543"},
    {"ref_hard_unclipped_16g", false, true, FallSrc::Rule, "tree misses: std_g 0.78 > 0.543"},
    {"fall_trip_walking", true, true, FallSrc::Tree, "rule edge comes after the tree's verdict"},
    {"adl_walk_2min", false, false, FallSrc::None, ""},
    {"adl_run_in_place", false, false, FallSrc::None, ""},
    {"adl_sit_down_hard", true, false, FallSrc::Tree, "KNOWN LIMIT: tree false alarm"},
    {"adl_lie_down_slowly", false, false, FallSrc::None, ""},
    {"adl_arm_raise_lower", false, false, FallSrc::None, ""},
    {"adl_hammering", false, false, FallSrc::None, ""},
    {"adl_clapping", false, false, FallSrc::None, ""},
    {"adl_band_drop_5cm", true, true, FallSrc::TreeRule, "KNOWN LIMIT: both fire (band off the arm)"},
    {"adl_jumping_x5", false, true, FallSrc::Rule, "KNOWN LIMIT: rule false alarm after the last jump"},
    {"adl_single_jump", false, true, FallSrc::Rule, "KNOWN LIMIT: rule false alarm"},
    {"adl_knock_while_still", true, false, FallSrc::Tree, "KNOWN LIMIT: tree false alarm"},
};

}  // namespace

// =============================================================================
// 1. FallTree math
// =============================================================================
// Still at 1 g along x, one 3 g sample: every feature by hand.
//   window = 199 samples of 1 g + the 3 g peak at index 100
//   mean = 1.01, var = (199 + 9) / 200 - 1.01^2 = 0.0199 -> std 0.141067
//   min before = 1, drop = 2, post std = 0, orientation 0 deg
//   tree: drop > 1.309 -> turn <= 16.4 -> post <= 0.217 -> std <= 0.408 -> fall
void test_tree_features_by_hand() {
  FallTree tree;
  FallTreeResult r;
  int verdicts = 0;
  for (int i = 0; i < 150; ++i) TEST_ASSERT_FALSE(tree.push(1, 0, 0, r));
  TEST_ASSERT_FALSE(tree.push(3, 0, 0, r));  // sample 150 triggers
  TEST_ASSERT_TRUE(tree.tracking());
  for (int i = 0; i < 99; ++i)
    if (tree.push(1, 0, 0, r)) ++verdicts;
  TEST_ASSERT_EQUAL_INT(1, verdicts);  // verdict on the 99th sample after the peak (window complete)
  TEST_ASSERT_FALSE(tree.tracking());
  TEST_ASSERT_EQUAL_UINT32(150, r.peakSample);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, r.features[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, r.features[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, r.features[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.141067f, r.features[3]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, r.features[4]);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, r.features[5]);
  TEST_ASSERT_TRUE(r.isFall);
}

// Orientation change and post-impact SD: 90 deg turn, noisy lying.
void test_tree_orientation_feature() {
  FallTree tree;
  FallTreeResult r;
  for (int i = 0; i < 150; ++i) tree.push(1, 0, 0, r);
  tree.push(0, 0, 4, r);
  bool got = false;
  for (int i = 0; i < 99 && !got; ++i) got = tree.push(0, 0, 1, r);
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, r.features[5]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, r.features[0]);
}

// No trigger in the first 4 s after reset (needs PRE samples of history).
void test_tree_needs_history() {
  FallTree tree;
  FallTreeResult r;
  for (int i = 0; i < 99; ++i) tree.push(1, 0, 0, r);
  tree.push(5, 0, 0, r);  // sample 99 < PRE
  TEST_ASSERT_FALSE(tree.tracking());
  tree.push(5, 0, 0, r);  // sample 100
  TEST_ASSERT_TRUE(tree.tracking());
}

// Port fix: the peak search is anchored on the trigger. Peaks 1.9 g (trigger),
// 2.0 g at +8 samples, 2.1 g at +16 (> 0.5 s after the trigger): the window is
// centred on the 2.0 g peak. The sketch would have moved on to 2.1 g.
void test_tree_peak_search_anchored_on_trigger() {
  FallTree tree;
  FallTreeResult r;
  for (int i = 0; i < 120; ++i) tree.push(1, 0, 0, r);
  tree.push(1.9f, 0, 0, r);  // sample 120 = trigger
  for (int i = 0; i < 7; ++i) tree.push(1, 0, 0, r);
  tree.push(2.0f, 0, 0, r);  // sample 128
  for (int i = 0; i < 7; ++i) tree.push(1, 0, 0, r);
  tree.push(2.1f, 0, 0, r);  // sample 136
  bool got = false;
  for (int i = 0; i < 200 && !got; ++i) got = tree.push(1, 0, 0, r);
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_EQUAL_UINT32(128, r.peakSample);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, r.features[0]);
}

void test_tree_recent_std() {
  FallTree tree;
  FallTreeResult r;
  for (int i = 0; i < 30; ++i) tree.push(1, 0, 0, r);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, tree.recentStd(25));
  for (int i = 0; i < 25; ++i) tree.push(i % 2 ? 1.5f : 0.5f, 0, 0, r);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, tree.recentStd(25));
}

// =============================================================================
// 2. Survey: synthetic traces + the simulator's worker
// =============================================================================
void test_survey_traces() {
  const std::vector<Trace> ts = makeTraces();
  printSurveyHeader();
  for (const Trace& t : ts) printSurvey(t.name, t.fall ? "FALL" : "ADL", survey(t.s));
  printf("\n");

  // Pinned results (see kExpect notes; KNOWN LIMIT rows are wrong answers we keep visible).
  for (const Expect& e : kExpect) {
    const Trace* t = findTrace(ts, e.name);
    TEST_ASSERT_NOT_NULL_MESSAGE(t, e.name);
    const Survey r = survey(t->s);
    char msg[160];
    snprintf(msg, sizeof(msg), "%s: tree %d rule %d flow %s", e.name, r.treeFalls, r.ruleFalls,
             r.flowSrc == FallSrc::None ? "-" : fallSrcName(r.flowSrc));
    TEST_ASSERT_EQUAL_MESSAGE(e.tree, r.treeFalls > 0, msg);
    TEST_ASSERT_EQUAL_MESSAGE(e.rule, r.ruleFalls > 0, msg);
    TEST_ASSERT_EQUAL_MESSAGE((int)e.flow, (int)r.flowSrc, msg);
  }
  TEST_ASSERT_EQUAL_INT((int)(sizeof(kExpect) / sizeof(kExpect[0])), (int)ts.size());

  // Every real fall starts the flow (tree or rule); the clipped trace too.
  for (const Trace& t : ts)
    if (t.fall) TEST_ASSERT_TRUE_MESSAGE(survey(t.s).flowSrc != FallSrc::None, t.name);
}

// The PC simulator's worker (lib/sim SimWorld, same arm model the hub demo uses).
struct SimSurvey {
  int windows = 0, treeFalls = 0, ruleFalls = 0;
  std::vector<double> treeFallAt, ruleFallAt;  // local hours
  // A FallFlow on the same samples (field timers 15 s / 30 s, nobody presses the button).
  int candidates = 0, moved = 0, helps = 0;
  std::vector<std::string> flowLog;
};

static std::string hms(double h) {
  char b[16];
  snprintf(b, sizeof(b), "%02d:%02d:%02d", (int)h, (int)(h * 60) % 60, (int)(h * 3600) % 60);
  return b;
}

static SimSurvey simRun(sim::ScenarioId sc, const char* startIso, double hours, sim::BodyModel body) {
  sim::SimOptions o;
  o.scenario = sc;
  o.body = body;
  TEST_ASSERT_TRUE(sim::parseIsoTime(startIso, o.startEpochMs, o.tzOffsetMin));
  sim::SimWorld* w = new sim::SimWorld(o);
  FallTree tree;
  Motion m;
  FallFlow flow;
  SimSurvey r;
  const long steps = (long)(hours * 3600.0 * 25.0);
  for (long i = 0; i < steps; ++i) {
    w->step40ms();
    hal::ImuSample s;
    if (!w->imuSample(s)) continue;
    FallTreeResult res;
    const double hr = w->localSec() / 3600.0;
    const uint32_t now = (uint32_t)w->simMs();
    if (tree.push(s.ax, s.ay, s.az, res)) {
      ++r.windows;
      if (res.isFall) {
        ++r.treeFalls;
        r.treeFallAt.push_back(hr);
      }
    }
    m.push(s, now);
    const bool rule = m.takeFall();
    if (rule) {
      ++r.ruleFalls;
      r.ruleFallAt.push_back(hr);
    }
    flow.pushSample(now, s.ax, s.ay, s.az, rule, false);
    flow.tick(now, false);
    FallSrc src;
    FallBy by;
    if (flow.takeCandidate(src)) {
      ++r.candidates;
      r.flowLog.push_back(hms(hr) + " fall " + fallSrcName(src));
    }
    if (flow.takeCancelled(by)) {
      if (by == FallBy::Moved) ++r.moved;
      r.flowLog.push_back(hms(hr) + " fall_cancel " + fallByName(by));
    }
    if (flow.takeHelp(src)) {
      ++r.helps;
      r.flowLog.push_back(hms(hr) + " help " + fallSrcName(src));
      flow.hubCancel(now);  // supervisor clears it; keep surveying
      flow.takeHelpCleared(by);
    }
  }
  delete w;
  return r;
}

static void printSim(const char* name, const SimSurvey& r) {
  printf("%-34s windows %5d  tree falls %3d  rule falls %3d | flow: candidates %d, moved %d, help %d\n", name,
         r.windows, r.treeFalls, r.ruleFalls, r.candidates, r.moved, r.helps);
  for (double h : r.treeFallAt) printf("    tree fall at %s\n", hms(h).c_str());
  for (double h : r.ruleFallAt) printf("    rule fall at %s\n", hms(h).c_str());
  for (const std::string& l : r.flowLog) printf("    flow %s\n", l.c_str());
}

void test_survey_simulator_worker() {
  // shade_light: light work, the scheduled fall at 10:15:00, lying 45 s, then sitting.
  const SimSurvey f = simRun(sim::ScenarioId::ShadeLight, "2026-12-16T10:10:00+07:00", 10.0 / 60.0,
                             sim::BodyModel::Simple);
  // full_shift (JOS-3 schedule): moderate work, heavy carrying, 20 min hammering,
  // band removed 09:40-09:50 (handled at both ends), 08:00-17:00.
  const SimSurvey s = simRun(sim::ScenarioId::FullShift, "2026-12-16T08:00:00+07:00", 9.0, sim::BodyModel::Jos3);
  printf("\n");
  printSim("sim shade_light 10:10-10:20 (fall)", f);
  printSim("sim full_shift 08:00-17:00 (ADL)", s);
  printf("\n");

  // The simulator's fall (free fall 0.4 s, 3.6 g, arm horizontal): both detect it, at 10:15.
  TEST_ASSERT_EQUAL_INT(1, f.treeFalls);
  TEST_ASSERT_EQUAL_INT(1, f.ruleFalls);
  TEST_ASSERT_TRUE(f.treeFallAt[0] > 10.25 && f.treeFallAt[0] < 10.27);
  TEST_ASSERT_EQUAL_INT(1, f.candidates);
  TEST_ASSERT_EQUAL_INT(1, f.helps);
  // A 9 h shift of simulated work, pinned counts (see the report). KNOWN LIMIT:
  // in the 10:00-10:20 hammering block the tree calls 6 strikes a fall (2.7 g
  // peak, no posture change, |a| SD 0.03-0.12 g in the 2 s after it); the rule
  // calls none. With field timers the flow cancels 5 as "moved" within 3-6 s;
  // one ends in help: the simulated hammering's 1-s SD of |a| stays at
  // 0.29 g, just under the 0.30 g "moving" threshold (nobody presses the button).
  TEST_ASSERT_EQUAL_INT(605, s.windows);
  TEST_ASSERT_EQUAL_INT(6, s.treeFalls);
  TEST_ASSERT_EQUAL_INT(0, s.ruleFalls);
  TEST_ASSERT_EQUAL_INT(6, s.candidates);
  TEST_ASSERT_EQUAL_INT(5, s.moved);
  TEST_ASSERT_EQUAL_INT(1, s.helps);
  for (double h : s.treeFallAt) TEST_ASSERT_TRUE(h >= 10.0 && h < 10.34);
}

// =============================================================================
// 3. FallFlow
// =============================================================================
namespace {
// Drives a FallFlow at 25 Hz as the app will: every IMU sample also goes
// through Motion (the rule edge), the button is polled every 10 ms.
struct Rig {
  FallFlow flow;
  Motion motion;
  uint32_t t = 100000;
  bool demo = true;
  bool pressed = false;
  bool gated = false;
  int candidates = 0, cancels = 0, helps = 0, clears = 0;
  FallSrc lastSrc = FallSrc::None, helpSrc = FallSrc::None;
  FallBy lastCancel = FallBy::None, lastClear = FallBy::None;
  int beepsOnEdges = 0;  // beep starts in the countdown / in help
  int helpBeeps = 0;
  bool lastBuzz = false;

  void drain() {
    FallSrc s;
    FallBy b;
    if (flow.takeCandidate(s)) {
      ++candidates;
      lastSrc = s;
    }
    if (flow.takeCancelled(b)) {
      ++cancels;
      lastCancel = b;
    }
    if (flow.takeHelp(s)) {
      ++helps;
      helpSrc = s;
    }
    if (flow.takeHelpCleared(b)) {
      ++clears;
      lastClear = b;
    }
  }
  // One 40 ms IMU period: 4 button polls + ticks, then the sample.
  // forceRule: a rule edge on this sample regardless of Motion (source tests).
  void step(V3 a, bool forceRule = false) {
    for (int k = 0; k < 4; ++k) {
      t += 10;
      flow.button(t, pressed);
      flow.tick(t, demo);
      const bool b = flow.buzzerOn(t);
      if (b && !lastBuzz) {
        if (flow.state() == FallState::Countdown) ++beepsOnEdges;
        if (flow.state() == FallState::Help) ++helpBeeps;
      }
      lastBuzz = b;
      drain();
    }
    motion.push(imu(a), t);
    const bool rule = motion.takeFall() || forceRule;
    flow.pushSample(t, a.x, a.y, a.z, rule, gated);
    drain();
  }
  void stillFor(float secs, V3 up = kHang) {
    for (int i = 0; i < (int)(secs * 25 + 0.5f); ++i) step(up);
  }
  void moveFor(float secs) {  // strong movement: |a| 0.4 / 1.6 g alternating (1-s SD 0.6 g)
    for (int i = 0; i < (int)(secs * 25 + 0.5f); ++i) step(mul(kHang, i % 2 ? 1.6f : 0.4f));
  }
  void feed(const std::vector<V3>& s, size_t from, size_t to) {
    for (size_t i = from; i < to && i < s.size(); ++i) step(s[i]);
  }
};

std::vector<V3> forwardFall() {
  Gen g(11);
  g.still(kHang, 10);
  g.fall(kHang, kProne, 0.25f, 4.5f);
  g.still(kProne, 60, 0.01f);
  return g.s;
}
}  // namespace

// Full path with demo timers: fall -> check 5 s -> countdown 10 s -> help.
void test_flow_full_path_demo_timers() {
  Rig r;
  const std::vector<V3> s = forwardFall();
  size_t i = 0;
  for (; i < s.size() && r.flow.state() == FallState::None; ++i) r.step(s[i]);
  TEST_ASSERT_EQUAL(FallState::Check, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.candidates);
  TEST_ASSERT_EQUAL(FallSrc::TreeRule, r.lastSrc);
  TEST_ASSERT_EQUAL_STRING("check", fallStateName(r.flow.state()));
  TEST_ASSERT_EQUAL_INT(5, r.flow.leftS(r.t));
  TEST_ASSERT_FALSE(r.flow.buzzerOn(r.t));
  const uint32_t checkAt = r.t;
  // still check: 5 s, silent
  while (r.flow.state() == FallState::Check) r.step(s[i++]);
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  TEST_ASSERT_UINT32_WITHIN(50, 5000, r.t - checkAt);
  TEST_ASSERT_EQUAL_INT(1, r.beepsOnEdges);  // silent check; the countdown's first beep starts on entry
  TEST_ASSERT_EQUAL_INT(10, r.flow.leftS(r.t));
  TEST_ASSERT_EQUAL_UINT16(2200, r.flow.buzzerHz());
  const uint32_t cdAt = r.t;
  int left5 = -2;
  while (r.flow.state() == FallState::Countdown) {
    r.step(s[i++]);
    if (r.t - cdAt == 5000) left5 = r.flow.leftS(r.t);
  }
  TEST_ASSERT_EQUAL_INT(5, left5);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_UINT32_WITHIN(50, 10000, r.t - cdAt);
  TEST_ASSERT_EQUAL_INT(10, r.beepsOnEdges);  // one beep per second of the countdown
  TEST_ASSERT_EQUAL_INT(1, r.helps);
  TEST_ASSERT_EQUAL(FallSrc::TreeRule, r.helpSrc);
  TEST_ASSERT_EQUAL_INT(-1, r.flow.leftS(r.t));
  TEST_ASSERT_EQUAL_UINT16(3000, r.flow.buzzerHz());
  // help: 600 ms beep + motor every 3 s (first on entry), until cleared
  const uint32_t helpAt = r.t;
  int vibeOnMs = 0;
  for (int k = 0; k < 8 * 25; ++k) {
    r.step(s[i++]);
    if (r.flow.vibeOn(r.t)) vibeOnMs += 40;
  }
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_EQUAL_INT(3, r.helpBeeps);  // at 0, 3 and 6 s
  TEST_ASSERT_INT_WITHIN(120, 3 * 600, vibeOnMs);
  TEST_ASSERT_TRUE(r.t - helpAt >= 8000);
  TEST_ASSERT_EQUAL_INT(0, r.cancels);
  TEST_ASSERT_EQUAL_INT(1, r.candidates);  // lying still: no second candidate
}

// Field timers: 15 s check, 30 s countdown (demo off).
void test_flow_field_timers() {
  Rig r;
  r.demo = false;
  r.stillFor(5);
  TEST_ASSERT_TRUE(r.flow.trigger(r.t, FallSrc::Demo));
  const uint32_t t0 = r.t;
  TEST_ASSERT_EQUAL_INT(15, r.flow.leftS(r.t));
  while (r.flow.state() == FallState::Check) r.step(kProne);
  TEST_ASSERT_UINT32_WITHIN(20, 15000, r.t - t0);
  TEST_ASSERT_EQUAL_INT(30, r.flow.leftS(r.t));
  const uint32_t t1 = r.t;
  while (r.flow.state() == FallState::Countdown) r.step(kProne);
  TEST_ASSERT_UINT32_WITHIN(20, 30000, r.t - t1);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_EQUAL(FallSrc::Demo, r.helpSrc);
  TEST_ASSERT_EQUAL_INT(30, r.beepsOnEdges);
  TEST_ASSERT_EQUAL_INT(1, r.helpBeeps);
}

// Getting up during the check: moving >= 2 s -> cancelled "moved"; 1.5 s of
// movement is not enough.
void test_flow_moved_cancel() {
  Rig r;
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.moveFor(1.5f);
  r.stillFor(1);
  TEST_ASSERT_EQUAL(FallState::Check, r.flow.state());
  r.moveFor(2.5f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.cancels);
  TEST_ASSERT_EQUAL(FallBy::Moved, r.lastCancel);
  TEST_ASSERT_EQUAL_STRING("moved", fallByName(r.lastCancel));
  TEST_ASSERT_EQUAL_INT(0, r.helps);
  // movement during the countdown does not cancel (only the button does)
  Rig q;
  q.stillFor(5);
  q.flow.trigger(q.t, FallSrc::Demo);
  q.stillFor(5.2f);
  TEST_ASSERT_EQUAL(FallState::Countdown, q.flow.state());
  q.moveFor(4);
  TEST_ASSERT_EQUAL(FallState::Countdown, q.flow.state());
}

// The forward fall, then the worker gets up and walks (the walking model of
// the survey). Records whether ordinary walking counts as "moving" (1-s SD of
// |a| > 0.30 g): see the report.
void test_flow_fall_then_walk() {
  Rig r;
  const std::vector<V3> s = forwardFall();
  size_t i = 0;
  for (; i < s.size() && r.flow.state() == FallState::None; ++i) r.step(s[i]);
  TEST_ASSERT_EQUAL(FallState::Check, r.flow.state());
  Gen g(41);
  g.noise = 0.02f;
  g.swing(5, 0.35f, 0.9f, 0.25f, 0.20f, 0.45f);
  r.feed(g.s, 0, g.s.size());
  printf("fall then walking 5 s: state %s, cancels %d, 1-s SD while walking %.3f g\n",
         fallStateName(r.flow.state()), r.cancels, r.flow.tree().recentStd(25));
  // KNOWN LIMIT: walking at the upper arm (SD ~0.2 g) is below the 0.30 g
  // "moving" threshold, so the flow goes on to the countdown.
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  TEST_ASSERT_EQUAL_INT(0, r.cancels);
}

// Button: short press cancels in check and in countdown; glitches are ignored.
void test_flow_button_cancel() {
  Rig r;
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  // a 20 ms glitch is not a press (debounce > 30 ms)
  r.pressed = true;
  r.flow.button(r.t + 5, true);
  r.flow.button(r.t + 25, false);
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::Check, r.flow.state());
  // 200 ms press in check -> cancelled on release
  r.pressed = true;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::Check, r.flow.state());
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastCancel);

  // in the countdown
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(6);
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  r.pressed = true;
  r.stillFor(0.3f);
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(2, r.cancels);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastCancel);
  TEST_ASSERT_FALSE(r.flow.buzzerOn(r.t));
  TEST_ASSERT_EQUAL_INT(0, r.helps);
}

// Help: one short press clears it (team decision 2026-12-17); a >= 3 s hold clears it too
// (fires while held) and its release is no short press.
void test_flow_long_press_clears_help() {
  Rig r;
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(15.5f);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.stillFor(2.0f);  // past FALL_FLOW_HELP_GRACE_MS (a press right after help starts is ignored)
  r.pressed = true;
  r.stillFor(0.4f);
  r.pressed = false;
  r.stillFor(0.4f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastClear);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(15.5f);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.clears = 0;
  r.pressed = true;
  r.stillFor(3.2f);  // fires while still held
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastClear);
  r.pressed = false;
  r.stillFor(0.4f);  // the release is not a short press
  TEST_ASSERT_EQUAL_INT(0, r.cancels);
}

// Double click in state none = manual help ("help" "button"); the first click is
// still the alarm OK; two clicks too far apart are two OKs, no help; one press clears help.
void test_flow_double_click_help() {
  Rig r;
  r.stillFor(5);
  auto click = [&](float downS, float upS) { r.pressed = true; r.stillFor(downS); r.pressed = false; r.stillFor(upS); };
  click(0.15f, 0.2f);
  TEST_ASSERT_TRUE(r.flow.takeClick());
  click(0.15f, 0.2f);  // released ~350 ms after the first release
  TEST_ASSERT_FALSE(r.flow.takeClick());
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.helps);
  TEST_ASSERT_EQUAL(FallSrc::Button, r.helpSrc);
  TEST_ASSERT_EQUAL_STRING("button", fallSrcName(FallSrc::Button));
  TEST_ASSERT_EQUAL_UINT16(3000, r.flow.buzzerHz());
  click(0.15f, 0.2f);  // a press inside the 1.5 s help grace is ignored (panic triple click)
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.stillFor(1.5f);
  click(0.15f, 0.2f);  // one press clears help
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_FALSE(r.flow.takeClick());
  r.stillFor(1.0f);
  // two clicks 1.5 s apart: two OKs, no help
  click(0.15f, 1.5f);
  TEST_ASSERT_TRUE(r.flow.takeClick());
  click(0.15f, 0.3f);
  TEST_ASSERT_TRUE(r.flow.takeClick());
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.helps);
}

// takeClick (the app's alarm OK): only a short press in state none. In check /
// countdown a press cancels (no click); in help a short press does nothing (no
// click, help stays: only the >= 3 s hold clears it); a long press, the release
// after it and a 20 ms glitch are no click.
void test_flow_click_only_in_none() {
  Rig r;
  r.stillFor(5);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // none: 200 ms press -> one click, on the release
  r.pressed = true;
  r.stillFor(0.2f);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_TRUE(r.flow.takeClick());
  TEST_ASSERT_FALSE(r.flow.takeClick());  // an edge: once
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  // a 20 ms glitch is no press
  r.flow.button(r.t + 5, true);
  r.flow.button(r.t + 25, false);
  r.stillFor(0.2f);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // none: a 3.2 s hold is no click, nor its release
  r.pressed = true;
  r.stillFor(3.2f);
  r.pressed = false;
  r.stillFor(0.3f);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  // check: the press cancels the fall, no click
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(1);
  r.pressed = true;
  r.stillFor(0.2f);
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.cancels);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastCancel);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // countdown: the same
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(6);
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  r.pressed = true;
  r.stillFor(0.2f);
  r.pressed = false;
  r.stillFor(0.2f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(2, r.cancels);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // help: a short press clears help, no click
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(15.5f);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.stillFor(2.0f);  // past the help grace
  r.pressed = true;
  r.stillFor(0.2f);
  r.pressed = false;
  r.stillFor(0.4f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // help: the >= 3 s hold clears it too ("button"); its release is no click
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(15.5f);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.pressed = true;
  r.stillFor(3.2f);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(2, r.clears);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastClear);
  TEST_ASSERT_EQUAL_STRING("button", fallByName(r.lastClear));
  r.pressed = false;
  r.stillFor(0.4f);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  // back in none: a click again
  r.pressed = true;
  r.stillFor(0.1f);
  r.pressed = false;
  r.stillFor(0.1f);
  TEST_ASSERT_TRUE(r.flow.takeClick());
  TEST_ASSERT_EQUAL_INT(2, r.cancels);
  TEST_ASSERT_EQUAL_INT(2, r.clears);  // one short and one long press above
}

// A press already down when help starts (the downed worker lying on the button since
// the countdown) never clears help, however long it is held, and its release is no
// short press / click; only a fresh >= 3 s hold in help clears it.
void test_flow_press_held_into_help() {
  Rig r;
  r.stillFor(5);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(14.0f);
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  r.pressed = true;  // 1 s before help
  r.stillFor(5.0f);  // held 5 s, 4 s of it in help
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.helps);
  TEST_ASSERT_EQUAL_INT(0, r.clears);
  TEST_ASSERT_EQUAL_INT(0, r.cancels);
  r.pressed = false;
  r.stillFor(0.4f);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_FALSE(r.flow.takeClick());
  r.pressed = true;
  r.stillFor(2.88f);  // a fresh hold, short of 3 s
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  r.stillFor(0.32f);  // 3.2 s
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_EQUAL(FallBy::Button, r.lastClear);
  r.pressed = false;
  r.stillFor(0.4f);
  TEST_ASSERT_FALSE(r.flow.takeClick());
  TEST_ASSERT_EQUAL_INT(0, r.cancels);
}

// Hub cancel: check / countdown -> fall_cancel hub; help -> help_clear hub; none -> false.
void test_flow_hub_cancel_and_clear() {
  Rig r;
  r.stillFor(5);
  TEST_ASSERT_FALSE(r.flow.hubCancel(r.t));
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(1);
  TEST_ASSERT_TRUE(r.flow.hubCancel(r.t));
  r.drain();
  TEST_ASSERT_EQUAL(FallBy::Hub, r.lastCancel);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(7);
  TEST_ASSERT_EQUAL(FallState::Countdown, r.flow.state());
  TEST_ASSERT_TRUE(r.flow.hubCancel(r.t));
  r.drain();
  TEST_ASSERT_EQUAL_INT(2, r.cancels);
  r.flow.trigger(r.t, FallSrc::Demo);
  r.stillFor(16);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_TRUE(r.flow.hubCancel(r.t));
  r.drain();
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_EQUAL(FallBy::Hub, r.lastClear);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  TEST_ASSERT_FALSE(r.flow.buzzerOn(r.t));
  TEST_ASSERT_EQUAL_UINT16(0, r.flow.buzzerHz());
}

// Gate: a fall while gated starts nothing, even when the tree's verdict comes
// after the gate ended. The same fall ungated does.
void test_flow_gate() {
  const std::vector<V3> s = forwardFall();
  const size_t impact = 10 * 25 + 18;  // index of the impact sample in forwardFall()
  Rig r;
  r.gated = true;
  r.feed(s, 0, impact + 25);  // gate ends 1 s after the impact, verdict comes at +4 s
  r.gated = false;
  r.feed(s, impact + 25, impact + 25 * 20);
  TEST_ASSERT_EQUAL_INT(0, r.candidates);
  TEST_ASSERT_EQUAL(FallState::None, r.flow.state());
  Rig q;
  q.feed(s, 0, impact + 25 * 20);
  TEST_ASSERT_EQUAL_INT(1, q.candidates);
  TEST_ASSERT_EQUAL(FallSrc::TreeRule, q.lastSrc);
}

// trigger(): starts the flow as "demo" (not gated); no re-trigger while active;
// detected falls are ignored while a flow runs.
void test_flow_trigger_and_no_retrigger() {
  Rig r;
  r.gated = true;
  r.stillFor(2);
  TEST_ASSERT_TRUE(r.flow.trigger(r.t, FallSrc::Demo));
  r.drain();
  TEST_ASSERT_EQUAL(FallSrc::Demo, r.lastSrc);
  TEST_ASSERT_EQUAL_STRING("demo", fallSrcName(r.lastSrc));
  r.gated = false;
  r.stillFor(1);
  TEST_ASSERT_FALSE(r.flow.trigger(r.t, FallSrc::Demo));
  r.stillFor(5);
  TEST_ASSERT_FALSE(r.flow.trigger(r.t, FallSrc::Demo));  // countdown
  // a real fall during the flow: no second candidate
  const std::vector<V3> s = forwardFall();
  r.feed(s, 0, s.size() / 2);
  TEST_ASSERT_EQUAL(FallState::Help, r.flow.state());
  TEST_ASSERT_FALSE(r.flow.trigger(r.t, FallSrc::Demo));  // help
  TEST_ASSERT_EQUAL_INT(1, r.candidates);
  TEST_ASSERT_EQUAL_INT(1, r.helps);
  // after clearing, the tree needs 4 s of history before a new candidate
  r.flow.hubCancel(r.t);
  r.drain();
  TEST_ASSERT_EQUAL_INT(1, r.clears);
  TEST_ASSERT_TRUE(r.flow.trigger(r.t, FallSrc::Demo));
  r.drain();
  TEST_ASSERT_EQUAL_INT(2, r.candidates);
}

// Rule-only and rule-first sources: the rule edge waits for an open tree window.
void test_flow_rule_sources() {
  // rule edge with no tree window open -> "rule" at once
  Rig r;
  r.stillFor(5);
  r.step(kHang, true);
  TEST_ASSERT_EQUAL_INT(1, r.candidates);
  TEST_ASSERT_EQUAL(FallSrc::Rule, r.lastSrc);
  TEST_ASSERT_EQUAL_STRING("rule", fallSrcName(r.lastSrc));
  // rule edge while the tree fills a window whose verdict is "not a fall"
  // (impact in the middle of strong movement): "rule" when the verdict comes
  Rig q;
  q.stillFor(5);
  q.step(mul(kHang, 3.0f));  // tree trigger
  q.moveFor(1);
  q.step(kHang, true);  // rule edge while tracking
  TEST_ASSERT_EQUAL_INT(0, q.candidates);
  TEST_ASSERT_TRUE(q.flow.tree().tracking());
  q.moveFor(3.5f);
  TEST_ASSERT_EQUAL_INT(1, q.candidates);
  TEST_ASSERT_EQUAL(FallSrc::Rule, q.lastSrc);
  // a rule edge while gated is dropped
  Rig g;
  g.gated = true;
  g.stillFor(5);
  g.step(kHang, true);
  g.gated = false;
  g.stillFor(6);
  TEST_ASSERT_EQUAL_INT(0, g.candidates);
}

void test_flow_names() {
  TEST_ASSERT_EQUAL_STRING("none", fallStateName(FallState::None));
  TEST_ASSERT_EQUAL_STRING("countdown", fallStateName(FallState::Countdown));
  TEST_ASSERT_EQUAL_STRING("help", fallStateName(FallState::Help));
  TEST_ASSERT_EQUAL_STRING("tree", fallSrcName(FallSrc::Tree));
  TEST_ASSERT_EQUAL_STRING("tree+rule", fallSrcName(FallSrc::TreeRule));
  TEST_ASSERT_EQUAL_STRING("button", fallByName(FallBy::Button));
  TEST_ASSERT_EQUAL_STRING("hub", fallByName(FallBy::Hub));
}

// =============================================================================
// 4. ArmbandApp wiring
// =============================================================================
namespace {

struct AppClock : hal::IClock {
  uint32_t ms = 0;
  uint32_t millis() override { return ms; }
  bool epochValid() override { return true; }
  uint64_t epochMs() override { return 1797382800000ull + ms; }
};

std::string jsonStr(const char* json, const char* key) {
  const std::string j(json), k = std::string("\"") + key + "\":\"";
  size_t p = j.find(k);
  if (p == std::string::npos) return "";
  p += k.size();
  return j.substr(p, j.find('"', p) - p);
}

// The app's events as "ev:detail", with the time they were sent (s).
struct EventLog : hal::IOutput {
  std::vector<std::string> ev;
  std::vector<double> at;
  const AppClock* clk = nullptr;     // trace runs: app time
  const sim::SimWorld* w = nullptr;  // simulator runs: local time of day
  void publish(const char* type, const char* json) override {
    if (strcmp(type, "event") != 0) return;
    const std::string d = jsonStr(json, "detail");
    ev.push_back(jsonStr(json, "ev") + (d.empty() ? "" : ":" + d));
    at.push_back(w ? w->localSec() : clk ? clk->ms / 1000.0 : 0.0);
  }
  void log(const char*) override {}
  int count(const char* prefix) const {  // events starting with prefix ("fall:" = every fall)
    int n = 0;
    for (const std::string& e : ev)
      if (e.compare(0, strlen(prefix), prefix) == 0) ++n;
    return n;
  }
  int index(const char* prefix, int from = 0) const {
    for (size_t i = (size_t)from; i < ev.size(); ++i)
      if (ev[i].compare(0, strlen(prefix), prefix) == 0) return (int)i;
    return -1;
  }
  void print(const char* title, double t0 = 0) const {
    printf("  %s:", title);
    for (size_t i = 0; i < ev.size(); ++i)
      if (ev[i].compare(0, 4, "fall") == 0 || ev[i].compare(0, 4, "help") == 0)
        printf(" %s@%.2f", ev[i].c_str(), at[i] - t0);
    printf("\n");
  }
};

// Plays a trace (25 Hz) after standing still; the last sample repeats at the end.
struct TraceImu : hal::IImu {
  const std::vector<V3>* tr = nullptr;
  size_t i = 0;
  bool begin() override { return true; }
  bool read(hal::ImuSample& s) override {
    if (!tr || tr->empty()) {
      s = imu(kHang);
    } else {
      s = imu((*tr)[i < tr->size() ? i : tr->size() - 1]);
      if (i < tr->size()) ++i;
    }
    return true;
  }
};

struct TestButton : hal::IButton {
  bool down = false;
  bool pressed() override { return down; }
};

// fall_trip_walking, then the worker shifts on the ground for 2.8 s (a 1.25 g bump
// every 0.4 s), so the threshold rule's stillness starts late: through the app the
// tree starts the flow (14.68 s into the trace) and the rule's edge for the same
// impact comes ~0.8 s later. The flow is cancelled right after the "fall" event,
// by the hub or by the button; the same fall must not start a second flow
// ("fall" -> "fall_cancel" -> "fall" rule).
// how: 0 = hub "fall" "cancel" at once, 1 = button short press (100 ms) at once.
EventLog runTripCancel(int how) {
  static std::vector<Trace> ts = makeTraces();
  const Trace* trip = findTrace(ts, "fall_trip_walking");
  TEST_ASSERT_NOT_NULL(trip);
  static Trace shifted = *trip;
  size_t imp = 0;
  for (size_t k = 0; k < shifted.s.size(); ++k)
    if (norm(shifted.s[k]) > norm(shifted.s[imp])) imp = k;
  for (size_t k = imp + 10; k < shifted.s.size() && (k - imp) * kDt <= 2.8f; k += 10)
    shifted.s[k] = mul(trip->s[k], 1.25f);
  const Trace* tr = &shifted;
  AppClock clk;
  EventLog out;
  out.clk = &clk;
  TraceImu im;
  TestButton btn;
  hal::ArmbandHal h{};
  h.clock = &clk;
  h.out = &out;
  h.imu = &im;
  h.button = &btn;
  AppConfig cfg;
  cfg.devId = "arm-31";
  ArmbandApp app(h, cfg);
  app.begin();
  while (clk.ms < 32000) {  // standing still past the 30 s boot gate
    clk.ms += 20;
    app.loop();
  }
  im.tr = &tr->s;
  const uint32_t end = clk.ms + (uint32_t)(tr->s.size() * 40) + 15000;
  uint32_t releaseAt = 0;
  bool cancelled = false;
  while (clk.ms < end) {
    clk.ms += 20;
    app.loop();
    if (!cancelled && out.count("fall:") == 1) {
      cancelled = true;
      if (how == 0) {
        app.onCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"fall\",\"action\":\"cancel\"}");
      } else {
        btn.down = true;
        releaseAt = clk.ms + 100;
      }
    }
    if (btn.down && clk.ms >= releaseAt) btn.down = false;
  }
  TEST_ASSERT_TRUE(cancelled);
  return out;
}

}  // namespace

void test_app_no_second_flow_after_cancel() {
  const EventLog hub = runTripCancel(0);
  const EventLog btn = runTripCancel(1);
  printf("\n");
  hub.print("trip + hub cancel", 32.0);
  btn.print("trip + button", 32.0);
  TEST_ASSERT_EQUAL_INT(1, hub.count("fall:"));
  TEST_ASSERT_EQUAL_INT(1, hub.count("fall_cancel:hub"));
  TEST_ASSERT_EQUAL_INT(0, hub.count("help"));
  TEST_ASSERT_EQUAL_INT(1, btn.count("fall:"));
  TEST_ASSERT_EQUAL_INT(1, btn.count("fall_cancel:button"));
  TEST_ASSERT_EQUAL_INT(0, btn.count("help"));
}

namespace {

// sim_main's armband: SimWorld's virtual band + ArmbandApp, events captured.
struct SimApp {
  sim::SimWorld* w;
  EventLog out;
  ArmbandApp* app;
  SimApp(sim::ScenarioId sc, const char* dev, const char* startIso, sim::BodyModel body) {
    sim::SimOptions o;
    o.scenario = sc;
    o.dev = dev;
    o.body = body;
    TEST_ASSERT_TRUE(sim::parseIsoTime(startIso, o.startEpochMs, o.tzOffsetMin));
    w = new sim::SimWorld(o);
    out.w = w;
    hal::ArmbandHal h = w->armbandHal();
    h.out = &out;
    AppConfig cfg;
    cfg.devId = dev;
    cfg.isSim = true;
    app = new ArmbandApp(h, cfg);
    w->watchFall(&app->fallFlow());
    app->begin();
  }
  ~SimApp() {
    delete app;
    delete w;
  }
  void runHours(double h) {
    const long steps = (long)(h * 3600.0 * 25.0);
    for (long i = 0; i < steps; ++i) {
      w->step40ms();
      app->loop();
    }
  }
  void print(const char* title) const {
    printf("  %s:\n", title);
    for (size_t i = 0; i < out.ev.size(); ++i)
      if (out.ev[i].compare(0, 4, "fall") == 0 || out.ev[i].compare(0, 4, "help") == 0)
        printf("    %s %s\n", hms(out.at[i] / 3600.0).c_str(), out.ev[i].c_str());
  }
};

}  // namespace

// The hub's default --sim (arm-02 full_shift, arm-03 shade_light) with the band
// button pressed by the simulated worker: a false fall alarm while working is
// cancelled ("fall_cancel" moved / button); the scheduled fall (lying 46 s) still
// runs check -> countdown -> help, and the worker clears help once up again.
// Without the button both bands stayed in "help" for the rest of the run.
void test_sim_worker_answers_fall_flow() {
  SimApp f(sim::ScenarioId::ShadeLight, "arm-03", "2026-12-16T10:10:00+07:00", sim::BodyModel::Simple);
  f.runHours(10.0 / 60.0);
  SimApp s(sim::ScenarioId::FullShift, "arm-02", "2026-12-16T08:00:00+07:00", sim::BodyModel::Jos3);
  s.runHours(2.5);
  printf("\n");
  f.print("sim shade_light 10:10-10:20 + app (arm-03)");
  s.print("sim full_shift 08:00-10:30 + app (arm-02)");

  // shade_light: one flow, help after the 15 s + 30 s timers, cleared by the button.
  TEST_ASSERT_EQUAL_INT(1, f.out.count("fall:"));
  TEST_ASSERT_EQUAL_INT(0, f.out.count("fall_cancel"));
  const int help = f.out.index("help:");
  TEST_ASSERT_TRUE(help >= 0);
  const int clear = f.out.index("help_clear:button", help);
  TEST_ASSERT_TRUE(clear > help);
  TEST_ASSERT_TRUE(f.out.at[clear] - f.out.at[help] >= 2.0);  // help shown, then answered
  TEST_ASSERT_TRUE(f.out.at[clear] - f.out.at[help] < 10.0);
  TEST_ASSERT_EQUAL((int)FallState::None, (int)f.app->fallFlow().state());

  // full_shift: every false alarm is cancelled, none reaches help, flow idle at the end.
  const int falls = s.out.count("fall:");
  TEST_ASSERT_TRUE(falls >= 1);
  TEST_ASSERT_EQUAL_INT(falls, s.out.count("fall_cancel:"));
  TEST_ASSERT_TRUE(s.out.count("fall_cancel:button") >= 1);  // the button path in the simulator
  TEST_ASSERT_EQUAL_INT(0, s.out.count("help"));
  TEST_ASSERT_EQUAL((int)FallState::None, (int)s.app->fallFlow().state());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_tree_features_by_hand);
  RUN_TEST(test_tree_orientation_feature);
  RUN_TEST(test_tree_needs_history);
  RUN_TEST(test_tree_peak_search_anchored_on_trigger);
  RUN_TEST(test_tree_recent_std);
  RUN_TEST(test_survey_traces);
  RUN_TEST(test_survey_simulator_worker);
  RUN_TEST(test_flow_full_path_demo_timers);
  RUN_TEST(test_flow_field_timers);
  RUN_TEST(test_flow_moved_cancel);
  RUN_TEST(test_flow_fall_then_walk);
  RUN_TEST(test_flow_button_cancel);
  RUN_TEST(test_flow_long_press_clears_help);
  RUN_TEST(test_flow_click_only_in_none);
  RUN_TEST(test_flow_double_click_help);
  RUN_TEST(test_flow_press_held_into_help);
  RUN_TEST(test_flow_hub_cancel_and_clear);
  RUN_TEST(test_flow_gate);
  RUN_TEST(test_flow_trigger_and_no_retrigger);
  RUN_TEST(test_flow_rule_sources);
  RUN_TEST(test_flow_names);
  RUN_TEST(test_app_no_second_flow_after_cancel);
  RUN_TEST(test_sim_worker_answers_fall_flow);
  return UNITY_END();
}
