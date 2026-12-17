// Unity tests for lib/sim: the JOS-3 port copy (lib/sim/jos3) against
// pythermalcomfort 4.8.1 reference numbers, and the simulator's body / HR layer
// (lib/sim/sim_body). Run: pio test -e native
//
// Reference numbers: pythermalcomfort 4.8.1 JOS3 (numpy 2.5.5), unrounded
// (captured like the port's own comparison, scratch jos3port/ref_run.py +
// ref_tests.py, 2026-12-15). The port matches to ~1e-12; the tolerances here
// (1e-6 C) only allow for compiler / FPU differences.
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "jos3/jos3.h"
#include "sim_body.h"
#include "sim_world.h"

using namespace sim;

void setUp() {}
void tearDown() {}

namespace {
const double kTolC = 1e-6;   // temperatures, C
const double kTolRel = 1e-8; // flows, relative

void near(double expected, double actual, double tol, const char* what) {
  char msg[96];
  snprintf(msg, sizeof(msg), "%s: expected %.12f got %.12f", what, expected, actual);
  TEST_ASSERT_TRUE_MESSAGE(fabs(expected - actual) <= tol, msg);
}
void nearRel(double expected, double actual, double rel, const char* what) {
  near(expected, actual, fabs(expected) * rel, what);
}

const double kTrHot = 66.800004329123;  // ISO 7726 Annex B: globe 50 C, air 35 C, 0.5 m/s, D 0.15 m

void inputsB(jos3::Jos3& m) {  // port scenario b: hot sun, par 4
  m.setTdb(35.0);
  m.setTr(kTrHot);
  m.setRh(50.0);
  m.setV(0.5);
  m.setClo(0.6);
  m.setPar(4.0);
}

BodyInputs moderateSun(double par) {  // noon sun at the simulator default wind
  BodyInputs in;
  in.ta = 35.0;
  in.rh = 50.0;
  in.tr = jos3::meanRadiantFromGlobe(49.6, 35.0, 0.5);
  in.v = 0.5;
  in.clo = 0.6;
  in.par = par;
  in.posture = 0;
  return in;
}
}  // namespace

// ---- 1. the port copy -----------------------------------------------------------
void test_port_mrt_from_globe() {
  near(kTrHot, jos3::meanRadiantFromGlobe(50.0, 35.0, 0.5), 1e-9, "forced regime");
  near(66.038673826143, jos3::meanRadiantFromGlobe(49.6, 35.0, 0.5), 1e-9, "sim noon sun");
  near(37.373361506179, jos3::meanRadiantFromGlobe(36.0, 35.0, 0.5), 1e-9, "sim shade");
  near(70.598580207992, jos3::meanRadiantFromGlobe(55.0, 30.0, 0.1), 1e-9, "natural regime");
}

void test_port_default_body_hot_sun_60min() {
  jos3::Jos3* m = new jos3::Jos3();  // ~124 KB: not on the stack
  TEST_ASSERT_TRUE(m->valid());
  inputsB(*m);
  for (int i = 0; i < 60; ++i) TEST_ASSERT_TRUE(m->step(60.0));
  near(39.051323198107, m->pelvisCoreTemp(), kTolC, "pelvis core");
  near(38.207015583765, m->skinTemp(jos3::LEFT_SHOULDER), kTolC, "left upper-arm skin");
  near(38.448034507842, m->meanSkinTemp(), kTolC, "mean skin");
  nearRel(952.3833585998, m->cardiacOutput(), kTolRel, "cardiac output L/h");
  nearRel(1.565220238404e-01, m->waterLossRate(), kTolRel, "water loss g/s");
  nearRel(461.8848361701, m->waterLossTotal(), kTolRel, "water loss total g");
  delete m;
}

void test_port_female_hot_sun_30min() {
  jos3::Jos3* m = new jos3::Jos3(1.60, 55.0, 28.0, 45.0, jos3::SEX_FEMALE);
  TEST_ASSERT_TRUE(m->valid());
  inputsB(*m);
  for (int i = 0; i < 30; ++i) TEST_ASSERT_TRUE(m->step(60.0));
  near(38.249600198527, m->pelvisCoreTemp(), kTolC, "pelvis core");
  near(37.246893020154, m->skinTemp(jos3::LEFT_SHOULDER), kTolC, "left upper-arm skin");
  nearRel(646.5426525261, m->cardiacOutput(), kTolRel, "cardiac output L/h");
  nearRel(165.1689626049, m->waterLossTotal(), kTolRel, "water loss total g");
  delete m;
}

void test_port_rejects_bad_input() {
  jos3::Jos3* m = new jos3::Jos3();
  inputsB(*m);
  TEST_ASSERT_TRUE(m->step(60.0));
  const double core = m->pelvisCoreTemp();
  m->setRh(NAN);
  TEST_ASSERT_FALSE(m->step(60.0));
  near(core, m->pelvisCoreTemp(), 0.0, "state kept");
  delete m;
  jos3::Jos3* bad = new jos3::Jos3(1.70, 10.0, 18.0, 32.0, jos3::SEX_MALE);  // weight < 20 kg
  TEST_ASSERT_FALSE(bad->valid());
  delete bad;
}

// ---- 2. body profile, ISO classes, SV0 calibration --------------------------------
void test_body_iso_classes_and_par() {
  TEST_ASSERT_EQUAL_FLOAT(65.0f, (float)isoMetabolicWm2(MetClass::Resting));
  TEST_ASSERT_EQUAL_FLOAT(100.0f, (float)isoMetabolicWm2(MetClass::Low));
  TEST_ASSERT_EQUAL_FLOAT(165.0f, (float)isoMetabolicWm2(MetClass::Moderate));
  TEST_ASSERT_EQUAL_FLOAT(230.0f, (float)isoMetabolicWm2(MetClass::High));
  TEST_ASSERT_EQUAL_FLOAT(290.0f, (float)isoMetabolicWm2(MetClass::VeryHigh));
  BodyProfile p;  // simulator default: male, 32 y, 1.70 m, 65 kg, 18 %
  Jos3Body b(p);
  TEST_ASSERT_TRUE(b.valid());
  near(44.666723048844, b.bmrWm2(), 1e-9, "BMR W/m2");
  near(1.749504299085, b.bsaM2(), 1e-9, "BSA");
  near(1.455222043688, b.parFor(MetClass::Resting), 1e-9, "par resting");
  near(3.694025187824, b.parFor(MetClass::Moderate), 1e-9, "par moderate");
  near(5.149247231513, b.parFor(MetClass::High), 1e-9, "par high");
  // SV0 point: seated rest at 26 C, RH 50, v 0.1, clo 0.6, 120 min (Python: 314.2401515082 L/h)
  near(314.2401515082 / 60.0, b.coRestLmin(), 1e-8, "CO at the SV0 point L/min");
  near(314.2401515082 / 60.0 * 1000.0 / 68.0, b.sv0(), 1e-6, "SV0 mL");
  near(208.0 - 0.7 * 32.0, b.hrMax(), 1e-12, "HRmax Tanaka");
}

void test_body_rest_hr_equals_hr_rest() {
  const double rests[3] = {55.0, 68.0, 80.0};
  for (int i = 0; i < 3; ++i) {
    BodyProfile p;
    p.hrRest = rests[i];
    Jos3Body b(p);
    BodyInputs n;  // the calibration conditions
    n.ta = n.tr = 26.0;
    n.rh = 50.0;
    n.v = 0.1;
    n.clo = 0.6;
    n.par = b.parFor(MetClass::Resting);
    n.posture = 1;
    b.precondition(n, 120);
    near(rests[i], b.hrBase(), 0.01, "HR at seated neutral rest");
    TEST_ASSERT_FALSE(b.hrCapped());
    near(0.0, b.waterLossPct(), 1e-12, "no deficit after precondition");
  }
}

// ---- 3. HR layer: SV rise + plateau, cap, dehydration ------------------------------
void test_hr_sv_rises_and_plateaus() {
  BodyProfile p;
  Jos3Body b(p);
  const double sv0 = b.strokeVolume(b.parFor(MetClass::Resting), 0);
  const double svLow = b.strokeVolume(b.parFor(MetClass::Low), 0);
  const double svMod = b.strokeVolume(b.parFor(MetClass::Moderate), 0);
  const double svHigh = b.strokeVolume(b.parFor(MetClass::High), 0);
  const double svVh = b.strokeVolume(b.parFor(MetClass::VeryHigh), 0);
  near(b.sv0(), sv0, 1e-9, "SV at rest = SV0");
  TEST_ASSERT_TRUE(svLow > sv0 && svMod > svLow && svHigh > svMod && svVh > svHigh);
  TEST_ASSERT_TRUE(svHigh / sv0 > 1.20 && svHigh / sv0 < 1.30);    // most of the 30 % rise
  TEST_ASSERT_TRUE((svVh - svHigh) / sv0 < 0.04);                   // plateau
  TEST_ASSERT_TRUE(b.strokeVolume(20.0, 0) / sv0 < 1.30 + 1e-9);   // never above SV0 x 1.3
}

void test_hr_capped_at_hrmax() {
  BodyProfile p;
  p.age = 60;  // HRmax 166
  p.hrRest = 80;
  Jos3Body b(p);
  near(166.0, b.hrMax(), 1e-12, "HRmax");
  BodyInputs in = moderateSun(b.parFor(MetClass::VeryHigh));
  b.precondition(in, 1);
  for (int i = 0; i < 90; ++i) {
    b.stepMinute(in);
    b.advance(60.0);
  }
  TEST_ASSERT_TRUE(b.hrDemand() > b.hrMax());
  TEST_ASSERT_TRUE(b.hrCapped());
  near(b.hrMax(), b.hrBase(), 1e-12, "HR clamped to HRmax");
}

void test_hr_dehydration_raises_hr() {
  BodyProfile p;
  Jos3Body b(p);
  const double par = b.parFor(MetClass::Moderate);
  // SV / (1 + 0.025 D): 2 % body mass -> HR x 1.05 at the same cardiac output
  near(1.05, b.strokeVolume(par, 0.0) / b.strokeVolume(par, 2.0), 1e-12, "SV ratio at 2 %");
  // Same work and weather, one worker drinks in the breaks and one does not.
  // JOS-3 has no hydration term, so the thermal states stay identical and only
  // the HR differs.
  Jos3Body wet(p), dry(p);
  BodyInputs work = moderateSun(par);
  BodyInputs rest = work;
  rest.tr = jos3::meanRadiantFromGlobe(36.0, 35.0, 0.5);
  rest.par = b.parFor(MetClass::Resting);
  rest.posture = 1;
  wet.precondition(rest, 30);
  dry.precondition(rest, 30);
  for (int k = 0; k < 150; ++k) {
    const bool br = (k % 50) >= 40;  // 40 min work, 10 min break
    BodyInputs a = br ? rest : work, b2 = a;
    a.drinking = br;
    b2.drinking = false;
    wet.stepMinute(a);
    dry.stepMinute(b2);
    wet.advance(60.0);
    dry.advance(60.0);
  }
  near(wet.coreC(), dry.coreC(), 1e-12, "same core");
  near(wet.coLmin(), dry.coLmin(), 1e-12, "same cardiac output");
  TEST_ASSERT_TRUE(dry.waterLossPct() > wet.waterLossPct() + 0.3);
  TEST_ASSERT_TRUE(dry.hrDemand() > wet.hrDemand() + 1.0);
  // drinking: at most 60 % of the gross loss, at most 1.2 L/h
  TEST_ASSERT_TRUE(wet.drunkG() <= 0.60 * wet.grossWaterLossG() + 1e-9);
  TEST_ASSERT_TRUE(wet.drunkG() <= 3 * 10 * 20.0 + 1e-9);  // 3 breaks x 10 min x 20 g/min
  TEST_ASSERT_TRUE(wet.drunkG() > 0);
  near(0.0, dry.drunkG(), 0.0, "no drinking");
}

// ---- 4. Jos3Body plumbing: one JOS-3 step per minute, interpolation, cooling --------
void test_body_matches_reference_sun_then_robot_cooling() {
  BodyProfile p;
  Jos3Body b(p);
  BodyInputs sun = moderateSun(3.694025187824);
  b.precondition(sun, 30);  // 30 JOS-3 steps from the constructor state, like Python
  near(37.934043340767, b.coreC(), kTolC, "core after 30 min moderate work in the sun");
  near(36.773025796519, b.armSkinC(), kTolC, "upper-arm skin");
  // Robot: shade (MRT of the 150 mm globe at Ta + 1) + fan 2.5 m/s, worker keeps working.
  BodyInputs cool = sun;
  cool.tr = jos3::meanRadiantFromGlobe(36.0, 35.0, 0.5);
  cool.v = 2.5;
  double before = 0, after = 0;
  for (int i = 0; i < 30; ++i) {
    TEST_ASSERT_TRUE(b.due());
    b.stepMinute(cool);
    if (i == 29) {
      before = b.coreC();  // phase 0: still the start-of-minute state
      b.advance(30.0);
      TEST_ASSERT_FALSE(b.due());
      const double mid = b.coreC();
      b.advance(30.0);
      after = b.coreC();
      near(0.5 * (before + after), mid, 1e-12, "linear interpolation inside the minute");
    } else {
      b.advance(60.0);
    }
  }
  near(37.998606238745, after, kTolC, "core after 30 min of robot cooling");
  near(35.185051366258, b.armSkinC(), kTolC, "upper-arm skin after cooling");
  // Without the robot (Python sun60): 38.696614050538 C -> cooling effect ~ -0.70 C.
  TEST_ASSERT_TRUE(38.696614050538 - after > 0.6);
}

// ---- 5. SimWorld wiring ----------------------------------------------------------
void test_world_inputs_and_cooling() {
  SimOptions o;  // defaults: --body jos3, full_shift, 08:00 start
  TEST_ASSERT_TRUE(parseIsoTime("2026-12-16T11:00:00+07:00", o.startEpochMs, o.tzOffsetMin));
  SimWorld* w = new SimWorld(o);
  TEST_ASSERT_NOT_NULL(w->body());
  TEST_ASSERT_TRUE(w->bodyValid());
  Activity a;
  a.work = Work::Moderate;
  a.sun = true;
  const BodyInputs s = w->bodyInputs(a);
  near(0.5, s.v, 1e-6, "baseline wind");
  near(0.6, s.clo, 1e-6, "workwear clo");
  TEST_ASSERT_EQUAL_INT(0, s.posture);
  TEST_ASSERT_FALSE(s.drinking);
  near(w->body()->parFor(MetClass::Moderate), s.par, 1e-12, "moderate -> ISO moderate");
  TEST_ASSERT_TRUE(s.tr > s.ta + 15.0);  // late-morning sun
  w->setCooling(true);
  const BodyInputs c = w->bodyInputs(a);
  near(2.5, c.v, 1e-6, "fan at the worker");
  near(s.tr, c.tr, 1e-9, "default robot = fan only: same MRT (no canopy)");
  near(s.ta, c.ta, 1e-12, "no mist: same air");
  a.hammer = true;
  near(w->body()->parFor(MetClass::High), w->bodyInputs(a).par, 1e-12, "hammering -> ISO high");
  a.hammer = false;
  Activity r;
  r.work = Work::Rest;
  const BodyInputs ri = w->bodyInputs(r);
  TEST_ASSERT_EQUAL_INT(1, ri.posture);
  TEST_ASSERT_TRUE(ri.drinking);
  const double shadeMrt = jos3::meanRadiantFromGlobe(ri.ta + 1.0, ri.ta, 0.5);
  near(shadeMrt, ri.tr, 1e-9, "shade MRT (150 mm globe at Ta + 1, 0.5 m/s reference)");
  delete w;

  // --wind changes convection only, not the radiant field (SCI-04)
  SimOptions ow = o;
  ow.windMs = 1.5f;
  w = new SimWorld(ow);
  const BodyInputs sw = w->bodyInputs(a);
  near(1.5, sw.v, 1e-6, "--wind");
  near(s.tr, sw.tr, 1e-9, "MRT independent of --wind");
  delete w;

  // --robot-shade: a canopy lowers the worker's MRT by at most 18 K, never below shade (SCI-05)
  SimOptions os = o;
  os.robotShade = true;
  w = new SimWorld(os);
  w->setCooling(true);
  const BodyInputs cs = w->bodyInputs(a);
  const double want = s.tr - 18.0 > shadeMrt ? s.tr - 18.0 : shadeMrt;
  near(want, cs.tr, 1e-6, "canopy MRT");
  near(2.5, cs.v, 1e-6, "fan with the canopy");
  delete w;

  // --met-shift / --met-scale: the true metabolic rate while working; rest unchanged (SCI-06)
  SimOptions om = o;
  om.metShift = 1;
  om.metScale = 1.25f;
  w = new SimWorld(om);
  near(w->body()->parFor(MetClass::High) * 1.25, w->bodyInputs(a).par, 1e-9, "moderate arm motion, high + 25 %");
  near(w->body()->parFor(MetClass::Resting), w->bodyInputs(r).par, 1e-12, "rest unchanged");
  delete w;

  o.mist = true;
  w = new SimWorld(o);
  w->setCooling(true);
  const BodyInputs m = w->bodyInputs(a);
  TEST_ASSERT_TRUE(m.ta < c.ta - 1.0 && m.rh > c.rh);  // mist: cooler, more humid air
  delete w;
}

void test_world_truth_and_simple_body() {
  SimOptions o;
  o.hrRest = 60.0f;
  SimWorld* w = new SimWorld(o);
  for (int i = 0; i < 25 * 600; ++i) w->step40ms();  // 10 min of the shift
  const Truth t = w->truth();
  TEST_ASSERT_TRUE(t.jos3);
  near(w->body()->coreC(), t.core, 1e-12, "truth core = JOS-3 pelvis core");
  near(w->body()->armSkinC(), t.skin, 1e-12, "truth skin = JOS-3 upper-arm skin");
  TEST_ASSERT_TRUE(t.hr >= 0.8 * 60.0 && t.hr <= w->body()->hrMax());
  TEST_ASSERT_TRUE(fabs(t.hr - w->body()->hrBase()) < 25.0);  // burst swing + noise only
  TEST_ASSERT_TRUE(t.waterLossPct >= 0 && t.waterLossPct < 1.0);
  TEST_ASSERT_TRUE(t.coLmin > 4.0 && t.coLmin < 30.0);
  delete w;

  // --hr-offset (round 4, core_eval robustness): the body's HR moves by F x hr_rest, the body
  // itself (core) is unchanged. The PPG draws from the same RNG per beat, so the HR noise
  // (OU, SD 2 bpm) differs between the runs: +-7 bpm
  for (int sgn = -1; sgn <= 1; sgn += 2) {
    SimOptions oo = o;
    oo.hrOffset = 0.2f * (float)sgn;
    SimWorld* a = new SimWorld(o);
    SimWorld* b = new SimWorld(oo);
    for (int i = 0; i < 25 * 600; ++i) {
      a->step40ms();
      b->step40ms();
    }
    near(a->truth().core, b->truth().core, 1e-9, "--hr-offset leaves the body alone");
    near(a->truth().hr + 0.2 * sgn * 60.0, b->truth().hr, 7.0, "--hr-offset F x hr_rest");
    delete a;
    delete b;
  }

  o.body = BodyModel::Simple;
  w = new SimWorld(o);
  TEST_ASSERT_NULL(w->body());
  w->step40ms();
  const Truth s = w->truth();
  TEST_ASSERT_FALSE(s.jos3);
  TEST_ASSERT_TRUE(s.waterLossPct != s.waterLossPct);  // NAN
  TEST_ASSERT_FALSE(s.hrCapped);
  delete w;
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_port_mrt_from_globe);
  RUN_TEST(test_port_default_body_hot_sun_60min);
  RUN_TEST(test_port_female_hot_sun_30min);
  RUN_TEST(test_port_rejects_bad_input);
  RUN_TEST(test_body_iso_classes_and_par);
  RUN_TEST(test_body_rest_hr_equals_hr_rest);
  RUN_TEST(test_hr_sv_rises_and_plateaus);
  RUN_TEST(test_hr_capped_at_hrmax);
  RUN_TEST(test_hr_dehydration_raises_hr);
  RUN_TEST(test_body_matches_reference_sun_then_robot_cooling);
  RUN_TEST(test_world_inputs_and_cooling);
  RUN_TEST(test_world_truth_and_simple_body);
  return UNITY_END();
}
