#include "sim_world.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "heat.h"
#include "jos3/jos3.h"
#include "simple_body.h"

namespace sim {

namespace {
const double kPi = 3.141592653589793;
const double kTwoPi = 6.283185307179586;
const double kG0 = 9.80665;
const double kArmL = 0.18;         // m, shoulder joint to the armband
const double kArtPerG = 0.004;     // PPG artifact: fraction of DC per g of arm acceleration
const double kPpgNoise = 12.0;     // counts RMS per 100 Hz sub-sample
const double kImuNoiseG = 0.004;   // accel noise RMS, g
const double kAccLsb = 1.0 / 4096.0;   // +-8 g range
const double kGyroLsb = 1.0 / 65.5;    // +-500 deg/s range
const double kSkinLsb = 0.00390625;    // MAX30205
const double kGlobeLsb = 0.0625;       // DS18B20 12-bit
const double kGlobeStartC = 27.0;      // the ball starts at an indoor temperature (boot warm-up)
const double kStdGlobeD = 0.150;       // m

struct WorkParams {
  double theta0;    // arm swing amplitude, rad
  double fSwing;    // swing frequency, Hz
  double bounce;    // vertical body acceleration amplitude, g (at 2x fSwing)
  double burstMin, burstMax, pauseMin, pauseMax;  // s
};
// rest, light, moderate, heavy (upper-arm ENMO lands in the config.h bands)
const WorkParams kWork[4] = {
    {0.00, 0.80, 0.00, 5, 5, 5, 5},
    {0.30, 0.80, 0.14, 20, 45, 4, 12},
    {0.45, 0.70, 0.42, 15, 35, 5, 14},
    {0.60, 0.55, 1.00, 18, 40, 5, 11},
};
const WorkParams kHammer = {0.35, 2.0, 0.15, 20, 40, 2, 5};
const double kPauseTheta = 0.08, kPauseBounce = 0.03;
const double kSitFlexRad = 0.61;   // upper arm leans ~35 deg forward while sitting (hands on the thighs)
const double kSitFlexTauS = 1.5;   // sitting down / standing up
const double kLieG[3] = {0.15, 0.10, 0.983};  // lying on the ground after a fall: arm horizontal

// Physiology constants of --body simple (see sim_world.h): lib/core/simple_body.h, shared
// with the band's demo-mode virtual worker.
using core::simple_body::kHrWork;

// JOS-3 body (see docs/SIMULATOR.md).
const double kShadeGlobeExcess = 1.0;  // C, 150 mm globe in the shade (same as the sensor model)
// The weather's 150 mm globe temperature is defined as the reading in this air
// speed [est: the default sheltered-site air at body height]. The mean radiant
// temperature (MRT) of a place is derived from it ONCE at this speed; the body
// and every small ball then see that MRT in their own air (ISO 7726: air speed
// only enters when converting a globe reading taken in that air).
const double kGlobeRefWindMs = 0.5;
// --robot-shade: a canopy lowers the worker's MRT by at most this much (a white
// parasol lowered MRT by up to 18.3 K in full sun; ground and diffuse radiation
// stay), never below the shade value [paper: Japanese parasol field study, see
// docs/SIMULATOR.md section 7].
const double kRobotShadeDropK = 18.0;
// Within-minute HR swing with work bursts / pauses (JOS-3 sees the minute-mean
// metabolic rate): zero-mean, amplitude in bpm per work level [est], filtered
// with the same 25 s up / 40 s down time constants as the simple model.
const double kHrSwing[4] = {0.0, 6.0, 10.0, 14.0};
const double kMistEff = 0.5;    // mist cools the air by 50 % of the wet-bulb depression [est]
const double kPsychHpaK = 0.66; // psychrometer constant at sea level, hPa/K
const double kSkinContactC = -0.2;  // MAX30205 in the case vs the skin below it [est]

MetClass metClassFor(Work w) {
  switch (w) {
    case Work::Rest: return MetClass::Resting;
    case Work::Light: return MetClass::Low;
    case Work::Moderate: return MetClass::Moderate;
    case Work::Heavy: return MetClass::High;
  }
  return MetClass::Resting;
}

double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
double quant(double x, double lsb) { return floor(x / lsb + 0.5) * lsb; }
double esat(double t) { return 6.112 * exp(17.67 * t / (t + 243.5)); }

// Mist: evaporating water cools the air toward the wet bulb at constant wet-bulb
// temperature: Ta drops by dT, vapour pressure rises by gamma * dT.
void mistAir(double& ta, double& rh) {
  const double twb = core::wetBulbStullC((float)ta, (float)rh);
  if (!(twb == twb) || twb >= ta) return;
  const double dT = kMistEff * (ta - twb);
  const double e = rh / 100.0 * esat(ta) + kPsychHpaK * dT;
  ta -= dT;
  rh = clampd(100.0 * e / esat(ta), 0.0, 98.0);
}

double burstFraction(const WorkParams& P) {
  const double b = 0.5 * (P.burstMin + P.burstMax), p = 0.5 * (P.pauseMin + P.pauseMax);
  return b + p > 0 ? b / (b + p) : 1.0;
}

uint32_t hashStr(const char* s) {
  uint32_t h = 2166136261u;
  while (s && *s) {
    h ^= (uint8_t)*s++;
    h *= 16777619u;
  }
  return h;
}
}  // namespace

// ------------------------------------------------------------ devices -------
uint32_t SimClock::millis() { return (uint32_t)w_->simMs(); }
uint64_t SimClock::epochMs() { return w_->epochMs(); }

bool SimPpg::begin() { return true; }
void SimPpg::push(const hal::PpgSample& s) {
  fifo_[(head_ + count_) % 32] = s;
  if (count_ < 32)
    ++count_;
  else
    head_ = (head_ + 1) % 32;  // overflow: drop the oldest, like the MAX30102 FIFO
}
size_t SimPpg::read(hal::PpgSample* out, size_t max) {
  size_t n = 0;
  while (count_ > 0 && n < max) {
    out[n++] = fifo_[head_];
    head_ = (head_ + 1) % 32;
    --count_;
  }
  return n;
}

bool SimSkin::begin() { return true; }
bool SimSkin::read(float& c) {
  c = w_->skinSensorC();
  return true;
}

bool SimImu::begin() { return true; }
bool SimImu::read(hal::ImuSample& out) { return w_->imuSample(out); }

bool SimAmbient::begin() { return true; }
bool SimAmbient::read(float& c, float& rh) {
  w_->ambientSensor(c, rh);
  return true;
}

bool SimLight::read(float& mv) {
  mv = w_->lightSensorMv();
  return true;
}

bool SimGlobe::begin() { return true; }
void SimGlobe::request() {
  pending_ = true;
  reqMs_ = w_->simMs();
}
bool SimGlobe::poll(float& c) {
  if (!pending_ || w_->simMs() - reqMs_ < 750) return false;
  pending_ = false;
  c = w_->globeSensorC();
  return true;
}

void SimVibrator::set(bool on) {
  if (on && !on_) ++pulses_;
  on_ = on;
}

bool SimPower::batteryVolts(float& v) {
  if (w_->options().robot) return false;  // robot: no divider in the contract example
  v = w_->batteryV();
  return true;
}

// A failed flush means nobody reads stdout any more (hub or sim_to_mqtt killed,
// pipe closed). The main loop then exits instead of running the whole shift as
// an orphan that keeps program.exe locked.
void SimOutput::check() {
  if (fflush(stdout) != 0 || ferror(stdout)) broken_ = true;
}

void SimOutput::publish(const char* type, const char* json) {
  if (broken_) return;
  const SimOptions& o = w_->options();
  if (o.truth && !o.robot && strcmp(type, "telemetry") == 0) {
    const size_t n = strlen(json);
    if (n >= 2 && json[n - 1] == '}') {
      const Truth t = w_->truth();
      fwrite(json, 1, n - 1, stdout);
      printf(",\"_truth\":{\"hr\":%.1f,\"core\":%.2f,\"skin\":%.2f", t.hr, t.core, t.skin);
      if (t.jos3)
        printf(",\"water_loss_pct\":%.2f,\"co_lmin\":%.2f,\"hr_capped\":%s}}\n", t.waterLossPct, t.coLmin,
               t.hrCapped ? "true" : "false");
      else
        printf(",\"water_loss_pct\":null,\"co_lmin\":null,\"hr_capped\":false}}\n");
      check();
      return;
    }
  }
  fputs(json, stdout);
  fputc('\n', stdout);
  check();
}

void SimOutput::log(const char* text) {
  if (broken_) return;
  printf("# %s\n", text);
  check();
}

// ------------------------------------------------------------ world ---------
SimWorld::SimWorld(const SimOptions& o)
    : opt_(o),
      body_(nullptr),
      burstMod_(0),
      weather_(o.seed),
      scenario_(o.scenario, o.body == BodyModel::Simple),
      rng_((uint64_t)o.seed * 1000003ull + hashStr(o.dev)),
      simMs_(0),
      cooling_(false),
      clock_(this),
      ppg_(this),
      skin_(this),
      imu_(this),
      amb_(this),
      globe_(this),
      light_(this),
      power_(this),
      out_(this),
      btn_(this),
      fallWatch_(nullptr),
      btnSt_(core::FallState::None),
      btnFlowDown_(false),
      btnWaitS_(0),
      btnHoldS_(0),
      btnDown_(false) {
  person_.hrRest = opt_.hrRest;
  if (opt_.randomPerson) {
    // One virtual person per seed (independent of the device id and the day's noise).
    Rng pr((uint64_t)o.seed * 7919ull + 17ull);
    person_.hrRest = pr.range(55.0, 85.0);
    person_.kHrPerC = pr.range(25.0, 40.0);
    person_.workScale = pr.range(0.6, 1.4);
    person_.mScale = pr.range(0.7, 1.3);
    person_.kScale = pr.range(0.7, 1.3);
    opt_.hrRest = (float)person_.hrRest;
  }
  prof_.female = opt_.female;
  prof_.age = opt_.age;
  prof_.heightM = opt_.heightM;
  prof_.weightKg = opt_.weightKg;
  prof_.fatPct = opt_.fatPct;
  prof_.hrRest = opt_.hrRest;
  if (opt_.randomPerson && opt_.body == BodyModel::Jos3) {
    // One body per seed (own stream, so --person random keeps the simple model's draws).
    Rng br((uint64_t)o.seed * 104729ull + 31ull);
    prof_.female = br.uniform() < 0.5;
    prof_.age = br.range(20.0, 60.0);
    prof_.heightM = clampd((prof_.female ? 1.58 : 1.70) + 0.06 * br.gauss(), 1.45, 1.90);
    const double bmi = br.range(19.0, 30.0);
    prof_.weightKg = bmi * prof_.heightM * prof_.heightM;
    // Deurenberg P et al. Br J Nutr 1991;65:105-114 (adults): BF% = 1.2 BMI + 0.23 age - 10.8 sex - 5.4
    prof_.fatPct = clampd(1.2 * bmi + 0.23 * prof_.age - 10.8 * (prof_.female ? 0.0 : 1.0) - 5.4, 5.0, 45.0);
    prof_.hrRest = person_.hrRest;  // same 55-85 draw as above
    opt_.age = (float)prof_.age;
    opt_.female = prof_.female;
    opt_.heightM = (float)prof_.heightM;
    opt_.weightKg = (float)prof_.weightKg;
    opt_.fatPct = (float)prof_.fatPct;
  }
  wx_ = weather_.at(localSec());
  const Activity a = scenario_.at(localSec(), 0);
  sunNow_ = opt_.robot ? true : (a.sun && a.worn);
  tgSun150_ = wx_.ta + wx_.globeExcess;
  tgWorker150_ = a.sun ? tgSun150_ : wx_.ta + 1.0;
  globeSensor_ = kGlobeStartC;  // carried out from indoors: warms up over ~15 min

  tc_ = 37.0;
  weff_ = 0;
  hrNoise_ = 0;
  hr_ = person_.hrRest;
  workNow_ = a.work;
  lyingAfterFall_ = false;
  const double tgBody = a.sun ? wx_.ta + wx_.globeExcess : wx_.ta + 1.0;
  tsk_ = 33.2 + 0.30 * (wx_.ta - 30.0) + 0.07 * (tgBody - wx_.ta) + 0.45 * (tc_ - 37.0);
  if (opt_.body == BodyModel::Jos3 && !opt_.robot) {
    body_ = new Jos3Body(prof_);
    if (body_->valid()) {
      // Start state: 60 min sitting at rest in the shade at the start-time weather
      // (arrived at the site, before the shift).
      Activity pre;
      pre.work = Work::Rest;
      pre.sun = false;
      body_->precondition(bodyInputs(pre), 60);
      tc_ = body_->coreC();
      tsk_ = body_->armSkinC();
    }
  }

  burst_ = true;
  sitFlex_ = 0;
  phaseLeft_ = 8.0;
  theta0_ = theta0Target_ = 0;
  fSwing_ = 0.8;
  bounce_ = bounceTarget_ = 0;
  phi_ = phiB_ = 0;
  fidgetLeft_ = 0;
  fidgetIn_ = rng_.range(10, 40);
  hammerPhase_ = 0;
  fallT_ = -1;
  fallDone_ = false;
  handleLeft_ = 0;
  wornPrev_ = a.worn;
  contact_ = a.worn ? 1.0 : 0.0;

  for (int i = 0; i < 3; ++i) lpf_[i] = 0;
  lpf_[0] = a.worn ? 1.0 : 0.0;
  lpf_[2] = a.worn ? 0.0 : 1.0;
  gyroZ_ = 0;
  artLp_ = artDc_ = 0;
  memset(&imuOut_, 0, sizeof(imuOut_));
  imuValid_ = false;
  ppgAccIr_ = ppgAccRed_ = 0;
  ppgSub_ = 0;
  skinSensor_ = a.worn ? tsk_ + kSkinContactC : wx_.ta + 0.3;

  tSec_ = 0;
  hr_ = person_.hrRest;
  curIbi_ = prevIbi_ = 60.0 / hr_;
  curBeatT_ = 0;
  prevBeatT_ = -curIbi_;
  nextBeatT_ = curIbi_;
  respPhase_ = rng_.range(0, kTwoPi);
  dcDrift_ = 0;
  dc0_ = 55000.0 + 30000.0 * rng_.uniform();
  acBase_ = 0.0050 + 0.0015 * rng_.uniform();
}

SimWorld::~SimWorld() { delete body_; }

// MRT at the worker: the place's radiant field, independent of the air speed.
double SimWorld::workerMrtC(const WeatherSample& w, bool sun) const {
  const double shade = jos3::meanRadiantFromGlobe(w.ta + kShadeGlobeExcess, w.ta, kGlobeRefWindMs, kStdGlobeD);
  if (!sun) return shade;
  const double full = jos3::meanRadiantFromGlobe(w.ta + w.globeExcess, w.ta, kGlobeRefWindMs, kStdGlobeD);
  if (robotShade()) return full - kRobotShadeDropK > shade ? full - kRobotShadeDropK : shade;
  return full;
}

BodyInputs SimWorld::bodyInputs(const Activity& a) const {
  BodyInputs in;
  const WeatherSample w = weather_.at(localSec() + 30.0);  // mid-minute weather
  in.ta = w.ta;
  in.rh = w.rh;
  in.tr = workerMrtC(w, a.sun);
  in.v = robotFan() ? opt_.fanMs : opt_.windMs;
  if (robotFan() && opt_.mist) mistAir(in.ta, in.rh);
  in.clo = opt_.clo;
  int wk = (int)a.work;
  if (a.hammer && wk < (int)Work::Heavy) wk = (int)Work::Heavy;  // sledgehammer work: ISO "high"
  // The firmware only sees the arm motion of the work level. --met-shift /
  // --met-scale make the TRUE metabolic rate differ while working (carrying with
  // little arm swing, arm-heavy light work, work efficiency); rest is unchanged.
  int cls = (int)metClassFor((Work)wk);
  double scale = 1.0;
  if (wk != (int)Work::Rest) {
    cls += opt_.metShift;
    if (cls < (int)MetClass::Resting) cls = (int)MetClass::Resting;
    if (cls > (int)MetClass::VeryHigh) cls = (int)MetClass::VeryHigh;
    scale = opt_.metScale;
  }
  in.par = body_ ? body_->parFor((MetClass)cls) * scale : 1.0;
  if (in.par < 1.0) in.par = 1.0;
  in.posture = lyingAfterFall_ ? 2 : (wk == (int)Work::Rest ? 1 : 0);
  in.drinking = wk == (int)Work::Rest && !lyingAfterFall_;
  return in;
}

Activity SimWorld::activity() const {
  Activity a = scenario_.at(localSec(), simMs_ / 1000.0);
  if (cooling_ && opt_.coolingRest && !opt_.robot) {  // stops and rests in the shade by the robot
    a.work = Work::Rest;
    a.hammer = false;
    a.sun = false;
  }
  return a;
}

// Equilibrium of the black ball (GLOBE_DIAMETER_M, ISO 7726 forced convection) for
// the MRT it sees, in its own air: armband worn = the worker's MRT and air (fan
// while cooled); armband removed = shade, site air; robot = sun, site air.
double SimWorld::ballTargetC(const Activity& a) const {
  double mrt, v = opt_.windMs;
  if (opt_.robot) {
    mrt = workerMrtC(wx_, true);  // no body: robotShade() is false, full sun
  } else if (a.worn) {
    mrt = workerMrtC(wx_, a.sun);
    if (robotFan()) v = opt_.fanMs;
  } else {
    mrt = workerMrtC(wx_, false);
  }
  return core::globeTempForMrtC((float)mrt, (float)wx_.ta, (float)v, GLOBE_DIAMETER_M);
}

double SimWorld::localSec() const {
  const double s = (double)(opt_.startEpochMs + simMs_) / 1000.0 + opt_.tzOffsetMin * 60.0;
  double t = fmod(s, 86400.0);
  if (t < 0) t += 86400.0;
  return t;
}

hal::ArmbandHal SimWorld::armbandHal() {
  hal::ArmbandHal h;
  h.clock = &clock_;
  h.ppg = opt_.hasPpg ? &ppg_ : nullptr;
  h.skin = opt_.hasSkin ? &skin_ : nullptr;
  h.imu = opt_.hasImu ? &imu_ : nullptr;
  h.ambient = opt_.hasAmb ? &amb_ : nullptr;
  h.globe = opt_.hasGlobe ? &globe_ : nullptr;
  h.light = opt_.hasLight ? &light_ : nullptr;
  h.vibrator = &vib_;
  h.power = &power_;
  h.out = &out_;
  h.buzzer = &buz_;      // virtual buzzer (fall countdown / help beeps, risk alerts)
  h.button = &btn_;      // virtual button, pressed by the simulated worker (watchFall)
  h.display = nullptr;   // no OLED on the PC
  return h;
}

hal::RobotHal SimWorld::robotHal() {
  hal::RobotHal h;
  h.clock = &clock_;
  h.ambient = opt_.hasAmb ? &amb_ : nullptr;
  h.globe = opt_.hasGlobe ? &globe_ : nullptr;
  h.fan = &fan_;
  h.power = &power_;
  h.out = &out_;
  return h;
}

Truth SimWorld::truth() const {
  Truth t;
  t.hr = hr_;
  t.core = tc_;
  t.skin = tsk_;
  t.ta = wx_.ta;
  t.rh = wx_.rh;
  t.tgWorker = tgWorker150_;
  t.wbgtWorker = core::wbgtOutdoorC((float)wx_.ta, (float)wx_.rh, (float)tgWorker150_);
  const Activity a = activity();
  t.worn = a.worn;
  t.sun = a.sun && !robotShade();
  t.cooling = cooling_;
  t.work = workNow_;
  t.jos3 = body_ != nullptr;
  t.waterLossPct = body_ ? body_->waterLossPct() : NAN;
  t.coLmin = body_ ? body_->coLmin() : NAN;
  t.hrCapped = body_ ? body_->hrCapped() : false;
  return t;
}

float SimWorld::batteryV() const {
  const double h = simMs_ / 3600000.0;
  return (float)clampd(4.15 - 0.07 * h, 3.5, 4.2);
}

float SimWorld::skinSensorC() {
  return (float)quant(skinSensor_ + 0.01 * rng_.gauss(), kSkinLsb);
}

bool SimWorld::imuSample(hal::ImuSample& s) {
  if (!imuValid_) return false;
  s = imuOut_;
  return true;
}

void SimWorld::poseVector(int pose, float out[3]) {
  double v[3] = {1.0, 0.0, 0.0};  // standing: upper arm hanging, gravity along +x
  if (pose == 1) {
    v[0] = cos(kSitFlexRad);
    v[1] = sin(kSitFlexRad);
  } else if (pose == 2) {
    for (int k = 0; k < 3; ++k) v[k] = kLieG[k];
  }
  const double n = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  for (int k = 0; k < 3; ++k) out[k] = (float)(v[k] / n);
}

// Grove light sensor (relative mV, saturates near 2.2 V like the real LM358 output on
// 3V3). In the sun: 400 + 3500 x solar shape x cloud mV, capped at 2180 (saturated
// from mid-morning); one second in four the arm faces away (shade value), so the
// firmware's 9-s median and 50 % minute rule are exercised. Shade / removed band:
// 250 + 900 x solar shape. Noise +-30 mV. Hash-based: never draws from rng_, so the
// other sensors' sequences (and every validation run) are unchanged.
float SimWorld::lightSensorMv() const {
  const double sh = Weather::sunShape(localSec() / 3600.0);
  const int64_t sec = (int64_t)(simMs_ / 1000u);
  const uint32_t seed = opt_.seed * 2654435761u + 17u;
  const double shade = 250.0 + 900.0 * sh;
  double mv = shade;
  if (sunNow_ && hashSigned(seed, sec) > -0.5) {  // ~75 % of the seconds facing the sun
    mv = 400.0 + 3500.0 * sh * wx_.cloud;
    if (mv > 2180.0) mv = 2180.0;
  }
  mv += 30.0 * hashSigned(seed ^ 0x5bd1e995u, sec);
  return (float)(mv < 0.0 ? 0.0 : mv);
}

void SimWorld::ambientSensor(float& c, float& rh) {
  const Activity a = activity();
  double bias;
  if (opt_.robot)
    bias = 0.20;
  else
    bias = (a.worn && a.sun && !robotShade()) ? 0.35 + opt_.ambBiasSun : 0.15;
  const double t = wx_.ta + bias + 0.03 * rng_.gauss();
  double h = wx_.rh * esat(wx_.ta) / esat(t) + 0.3 * rng_.gauss();
  h = clampd(h, 0.0, 100.0);
  c = (float)quant(t, 0.01);
  rh = (float)quant(h, 0.01);
}

void SimWorld::step40ms() {
  const double dt = 0.040;
  Activity a = activity();

  // Scheduled fall (one per run).
  const double fl = scenario_.fallLocalSec();
  if (!opt_.robot && fl >= 0 && !fallDone_ && fallT_ < 0) {
    const double ls = localSec();
    if (ls >= fl && ls < fl + 1.0) fallT_ = 0;
  }
  lyingAfterFall_ = fallT_ >= 0;
  if (lyingAfterFall_) {
    a.work = Work::Rest;
    a.hammer = false;
  }

  updateEnvironment(dt);
  if (!opt_.robot) {
    // the armband's SHT31 follows the arm (shade when removed or under the robot's canopy)
    sunNow_ = a.sun && a.worn && !robotShade();
    updatePhysiology(dt, a);
    updateMotionPlan(dt, a);
    for (int i = 0; i < 4; ++i) subStep10ms(a);
    double target = a.worn ? tsk_ + kSkinContactC : wx_.ta + 0.3;
    if (a.worn && a.loose) target = 0.5 * (tsk_ + kSkinContactC) + 0.5 * (wx_.ta + 0.3);  // lifted off the skin
    const double tau = a.worn ? 40.0 : 60.0;
    skinSensor_ += (target - skinSensor_) * dt / tau;
    updateButton(dt, a);
  }
  simMs_ += 40;
}

bool SimButton::pressed() { return w_->buttonDown(); }

// The simulated worker at the band button (the expansion board's user button). With
// the band on and not lying after the scheduled fall, the worker answers the band's
// fall flow kBtnReactS after a stage starts: a short press in check / countdown
// ("I'm OK" -> fall_cancel button), a hold longer than the 3 s long press in help
// (help_clear button), again every kBtnReactS while the flow runs. Never answered:
// - check / countdown of a flow that started while the worker lay after the fall
//   (a real fall: the worker is down), so check -> countdown -> help plays out;
//   once up again the worker clears the help;
// - a hub "fall test" (src demo): it stands for a worker who is down, the hub clears it.
void SimWorld::updateButton(double dt, const Activity& a) {
  const double kBtnReactS = 2.0, kBtnShortS = 0.3, kBtnLongS = 3.5;
  const core::FallState st = fallWatch_ ? fallWatch_->state() : core::FallState::None;
  if (st != btnSt_) {
    if (btnSt_ == core::FallState::None) btnFlowDown_ = lyingAfterFall_;  // a new flow
    btnSt_ = st;
    btnWaitS_ = 0;  // a new stage: the worker notices it first
  }
  if (btnHoldS_ > 0) {  // press in progress
    btnHoldS_ -= dt;
    btnDown_ = btnHoldS_ > 0;
    return;
  }
  btnDown_ = false;
  const bool help = st == core::FallState::Help;
  const bool answer = st != core::FallState::None && fallWatch_->src() != core::FallSrc::Demo && a.worn &&
                      !lyingAfterFall_ && (help || !btnFlowDown_);
  if (!answer) {
    btnWaitS_ = 0;
    return;
  }
  btnWaitS_ += dt;
  if (btnWaitS_ < kBtnReactS) return;
  btnWaitS_ = 0;
  btnHoldS_ = help ? kBtnLongS : kBtnShortS;
  btnDown_ = true;
}

void SimWorld::updateEnvironment(double dt) {
  wx_ = weather_.at(localSec());
  const double ex = wx_.globeExcess;
  tgSun150_ += (wx_.ta + ex - tgSun150_) * dt / 600.0;  // 150 mm globe, ~20 min to equilibrium
  const Activity a = activity();
  // 150 mm globe at the worker in the reference air (truth only): radiant load on the body, instant
  if (a.sun && robotShade())
    tgWorker150_ = core::globeTempForMrtC((float)workerMrtC(wx_, true), (float)wx_.ta, (float)kGlobeRefWindMs,
                                          (float)kStdGlobeD);
  else
    tgWorker150_ = a.sun ? wx_.ta + ex : wx_.ta + kShadeGlobeExcess;
  const double target = ballTargetC(a);
  globeSensor_ += (target - globeSensor_) * dt / 240.0;  // small ball: tau 4 min
}

void SimWorld::updatePhysiology(double dt, const Activity& a) {
  int w = (int)a.work;
  if (a.hammer && w < (int)Work::Moderate) w = (int)Work::Moderate;
  workNow_ = (Work)w;
  if (body_) {
    updatePhysiologyJos3(dt, a, w);
    return;
  }
  const double tgBody = a.sun ? wx_.ta + wx_.globeExcess : wx_.ta + core::simple_body::kShadeGlobeExcessC;
  const double wbgt = core::wbgtOutdoorC((float)wx_.ta, (float)wx_.rh, (float)tgBody);
  const double cool = cooling_ ? (double)opt_.coolingEffect : 0.0;
  const double tss = core::simple_body::coreSteadyC(w, wbgt, cool, person_.mScale, person_.kScale);
  const double tau = core::simple_body::kCoreTauS;
  tc_ += (tss - tc_) * dt / tau;

  const double effort = (a.hammer || burst_) ? 1.0 : 0.55;
  double wt = kHrWork[w] * effort;
  if (a.hammer && wt < kHrWork[(int)Work::Heavy]) wt = kHrWork[(int)Work::Heavy];
  if (lyingAfterFall_) wt = 0;
  wt *= person_.workScale;
  weff_ += (wt - weff_) * dt / (wt > weff_ ? core::simple_body::kHrUpTauS : core::simple_body::kHrDownTauS);
  hrNoise_ += -hrNoise_ * dt / 120.0 + 2.0 * sqrt(2.0 * dt / 120.0) * rng_.gauss();
  double hr = person_.hrRest + weff_ + person_.kHrPerC * (tc_ - 37.0) - 4.0 * cool + hrNoise_ +
              (double)opt_.hrOffset * person_.hrRest;
  hr_ = clampd(hr, person_.hrRest * (1.0 + (double)opt_.hrOffset) - 8.0, 200.0);

  const double tskSS = core::simple_body::skinSteadyC(w, wx_.ta, tgBody, tc_, cool);
  tsk_ += (tskSS - tsk_) * dt / core::simple_body::kSkinTauS;
}

void SimWorld::updatePhysiologyJos3(double dt, const Activity& a, int w) {
  if (body_->due()) body_->stepMinute(bodyInputs(a));
  body_->advance(dt);
  tc_ = body_->coreC();
  tsk_ = body_->armSkinC();

  // Burst / pause swing around the minute HR (zero mean over a work period).
  const bool working = (a.work != Work::Rest || a.hammer) && !lyingAfterFall_;
  double target = 0;
  if (working) {
    const WorkParams& P = a.hammer ? kHammer : kWork[(int)a.work];
    const double amp = kHrSwing[a.hammer ? (int)Work::Heavy : w];
    const double fb = burstFraction(P);
    target = burst_ ? amp * (1.0 - fb) : -amp * fb;
  }
  burstMod_ += (target - burstMod_) * dt / (target > burstMod_ ? 25.0 : 40.0);
  hrNoise_ += -hrNoise_ * dt / 120.0 + 2.0 * sqrt(2.0 * dt / 120.0) * rng_.gauss();
  const double hr = body_->hrBase() + burstMod_ + hrNoise_ + (double)opt_.hrOffset * prof_.hrRest;
  hr_ = clampd(hr, 0.8 * prof_.hrRest * (1.0 + (double)opt_.hrOffset), body_->hrMax());
}

void SimWorld::updateMotionPlan(double dt, const Activity& a) {
  const bool working = (a.work != Work::Rest || a.hammer) && !lyingAfterFall_;
  const WorkParams& P = a.hammer ? kHammer : kWork[(int)a.work];
  phaseLeft_ -= dt;
  if (phaseLeft_ <= 0) {
    if (working) {
      burst_ = !burst_;
      phaseLeft_ = burst_ ? rng_.range(P.burstMin, P.burstMax) : rng_.range(P.pauseMin, P.pauseMax);
    } else {
      burst_ = false;
      phaseLeft_ = 5.0;
    }
  }
  if (working && burst_) {
    theta0Target_ = P.theta0;
    bounceTarget_ = P.bounce;
    fSwing_ = P.fSwing;
  } else if (working) {
    theta0Target_ = kPauseTheta;
    bounceTarget_ = kPauseBounce;
    fSwing_ = 0.8;
  } else {
    // resting: still, with a small fidget every 20-60 s
    fidgetIn_ -= dt;
    if (fidgetIn_ <= 0) {
      fidgetLeft_ = 1.5;
      fidgetIn_ = rng_.range(20, 60);
    }
    if (fidgetLeft_ > 0 && !lyingAfterFall_) {
      fidgetLeft_ -= dt;
      theta0Target_ = 0.12;
      bounceTarget_ = 0.05;
      fSwing_ = 1.0;
    } else {
      theta0Target_ = 0;
      bounceTarget_ = 0;
    }
  }
  const double k = dt / 0.5 > 1 ? 1 : dt / 0.5;
  theta0_ += (theta0Target_ - theta0_) * k;
  // sitting in a break: the upper arm leans forward (hands on the thighs)
  const double sitTarget = (!working && !lyingAfterFall_ && a.worn) ? kSitFlexRad : 0.0;
  sitFlex_ += (sitTarget - sitFlex_) * (dt / kSitFlexTauS > 1 ? 1 : dt / kSitFlexTauS);
  bounce_ += (bounceTarget_ - bounce_) * k;
  if (a.worn != wornPrev_) {
    handleLeft_ = 2.0;  // taking off / putting on: the band is handled
    wornPrev_ = a.worn;
  }
}

double SimWorld::pulseShape(double tau, double ibi) const {
  if (tau < 0 || tau > 2.5) return 0;
  const double s = clampd(ibi / 0.85, 0.55, 1.1);
  const double a = (tau - 0.16 * s) / (0.065 * s);
  const double dia = opt_.diaOffsetS >= 0 ? 0.16 * s + opt_.diaOffsetS : 0.40 * s;
  const double b = (tau - dia) / (0.11 * s);
  return exp(-a * a) + opt_.diaRatio * exp(-b * b);
}

void SimWorld::subStep10ms(const Activity& a) {
  const double h = 0.010;
  tSec_ += h;

  // ---- arm kinematics (specific force in the device frame, g) -------------
  phi_ += kTwoPi * fSwing_ * h;
  phiB_ += kTwoPi * 2.0 * fSwing_ * h;
  if (phi_ > kTwoPi) phi_ -= kTwoPi;
  if (phiB_ > kTwoPi) phiB_ -= kTwoPi;
  const double om = kTwoPi * fSwing_;
  const double th = sitFlex_ + theta0_ * sin(phi_);
  const double thd = theta0_ * om * cos(phi_);
  const double thdd = -theta0_ * om * om * sin(phi_);
  const double ux = cos(th), uy = sin(th);
  const double av = bounce_ * sin(phiB_);
  const double at = kArmL * thdd / kG0;
  const double ac = kArmL * thd * thd / kG0;
  double jolt = 0;
  if (a.hammer && burst_ && !lyingAfterFall_) {
    // strike: 40 ms half-sine of 2.2 g at the bottom of each swing
    const double strikeLen = kTwoPi * fSwing_ * 0.040;
    const double ph = phi_ - 1.5 * kPi;
    if (ph >= 0 && ph < strikeLen) jolt = 2.2 * sin(kPi * ph / strikeLen);
  }
  double fx = ux * (1.0 + av) + ac;
  double fy = uy * (1.0 + av) + at + jolt;
  double fz = 0.08 * bounce_ * sin(phiB_ + 1.3);
  double gz = thd * 57.29578;
  double drive = 0.8 * av + 0.5 * at + jolt;

  if (!a.worn) {  // lying flat on a table / bench
    fx = 0;
    fy = 0;
    fz = 1.0;
    gz = 0;
    drive = 0;
  }
  if (handleLeft_ > 0) {
    handleLeft_ -= h;
    fx += 0.35 * sin(kTwoPi * 1.7 * tSec_);
    fy += 0.30 * sin(kTwoPi * 2.3 * tSec_ + 0.7);
    fz += 0.20 * sin(kTwoPi * 1.1 * tSec_ + 1.9);
    gz += 60.0 * sin(kTwoPi * 1.3 * tSec_);
    drive += 0.4 * sin(kTwoPi * 1.7 * tSec_);
  }
  if (fallT_ >= 0) {
    fallT_ += h;
    const double ft = fallT_;
    if (ft < 0.40) {  // free fall
      fx = 0.12 * ux;
      fy = 0.12 * uy;
      fz = 0.0;
      gz = 150.0;
    } else if (ft < 0.50) {  // impact
      fx = 2.0;
      fy = 2.6;
      fz = 1.4;
      gz = -200.0;
    } else {  // lying on the ground, arm horizontal
      const double lx = kLieG[0], ly = kLieG[1], lz = kLieG[2];
      const double osc = ft < 1.2 ? 0.6 * exp(-(ft - 0.5) / 0.15) * sin(kTwoPi * 6.0 * ft) : 0.0;
      fx = lx + osc;
      fy = ly + 0.5 * osc;
      fz = lz + 0.3 * osc;
      gz = 20.0 * osc;
    }
    drive = sqrt(fx * fx + fy * fy + fz * fz) - 1.0;
    if (ft >= 46.0) {
      fallT_ = -1;
      fallDone_ = true;
      lyingAfterFall_ = false;
    }
  }

  // MPU6050 DLPF (~21 Hz), 1st order at 100 Hz.
  const double al = 0.733;
  lpf_[0] += al * (fx - lpf_[0]);
  lpf_[1] += al * (fy - lpf_[1]);
  lpf_[2] += al * (fz - lpf_[2]);
  gyroZ_ += al * (gz - gyroZ_);

  // PPG motion artifact: band-limited arm acceleration (+ slow pressure shift).
  artLp_ += 0.27 * (drive - artLp_);
  artDc_ += 0.031 * (drive - artDc_);

  // ---- beats + PPG ---------------------------------------------------------
  while (tSec_ >= nextBeatT_) {
    prevBeatT_ = curBeatT_;
    prevIbi_ = curIbi_;
    curBeatT_ = nextBeatT_;
    const double rsaA = 0.035 * clampd(1.0 - (hr_ - person_.hrRest) / 50.0, 0.15, 1.0);
    double ibi = 60.0 / hr_ * (1.0 + rsaA * sin(respPhase_) + 0.010 * rng_.gauss());
    ibi = clampd(ibi, 0.28, 2.2);
    curIbi_ = ibi;
    nextBeatT_ = curBeatT_ + ibi;
  }
  const double fResp = 0.25 + 0.05 * (double)(int)workNow_;
  respPhase_ += kTwoPi * fResp * h;
  if (respPhase_ > kTwoPi) respPhase_ -= kTwoPi;
  const double p = pulseShape(tSec_ - curBeatT_, curIbi_) + pulseShape(tSec_ - prevBeatT_, prevIbi_);
  dcDrift_ += -dcDrift_ * h / 60.0 + 0.004 * sqrt(2.0 * h / 60.0) * rng_.gauss();
  const double dc = dc0_ * (1.0 + 0.003 * sin(respPhase_ + 0.5) + dcDrift_ + 0.002 * artDc_);
  const double acf = clampd(acBase_ * (1.0 + 0.12 * (tsk_ - 34.0)), 0.003, 0.010);
  double ir = dc * (1.0 - acf * p) - dc * kArtPerG * artLp_ + kPpgNoise * rng_.gauss();
  double red = 0.6 * dc * (1.0 - 0.55 * acf * p) - 0.6 * dc * kArtPerG * artLp_ + 10.0 * rng_.gauss();
  const double ctarget = (a.worn && !a.loose) ? 1.0 : 0.0;
  contact_ += (ctarget - contact_) * (h / 0.15 > 1 ? 1 : h / 0.15);
  ir = contact_ * ir + (1.0 - contact_) * (700.0 + 25.0 * rng_.gauss());
  red = contact_ * red + (1.0 - contact_) * (400.0 + 20.0 * rng_.gauss());
  ppgAccIr_ += ir;
  ppgAccRed_ += red;

  // ---- decimate to 25 Hz (MAX30102 4x averaging; IMU sampled at 25 Hz) -----
  if (++ppgSub_ >= 4) {
    hal::PpgSample s;
    s.ir = (uint32_t)clampd(floor(ppgAccIr_ / 4.0 + 0.5), 0, 262143);
    s.red = (uint32_t)clampd(floor(ppgAccRed_ / 4.0 + 0.5), 0, 262143);
    ppg_.push(s);
    ppgAccIr_ = ppgAccRed_ = 0;
    ppgSub_ = 0;

    const double g = opt_.accGain;  // calibration error of an uncalibrated MPU6050 (option)
    imuOut_.ax = (float)quant(g * lpf_[0] + opt_.accOffset[0] + kImuNoiseG * rng_.gauss(), kAccLsb);
    imuOut_.ay = (float)quant(g * lpf_[1] + opt_.accOffset[1] + kImuNoiseG * rng_.gauss(), kAccLsb);
    imuOut_.az = (float)quant(g * lpf_[2] + opt_.accOffset[2] + kImuNoiseG * rng_.gauss(), kAccLsb);
    imuOut_.gx = (float)quant(0.05 * rng_.gauss(), kGyroLsb);
    imuOut_.gy = (float)quant(0.05 * rng_.gauss(), kGyroLsb);
    imuOut_.gz = (float)quant(gyroZ_ + 0.05 * rng_.gauss(), kGyroLsb);
    imuValid_ = true;
  }
}

// ------------------------------------------------------------ time ----------
static int64_t daysFromCivil(int64_t y, unsigned m, unsigned d) {
  // Howard Hinnant's algorithm (proleptic Gregorian).
  y -= m <= 2;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int64_t)doe - 719468;
}

bool parseIsoTime(const char* s, uint64_t& epochMs, int& tzOffsetMin) {
  int Y, M, D, h, m, sec;
  int n = 0;
  if (!s || sscanf(s, "%4d-%2d-%2dT%2d:%2d:%2d%n", &Y, &M, &D, &h, &m, &sec, &n) != 6) return false;
  if (M < 1 || M > 12 || D < 1 || D > 31 || h > 23 || m > 59 || sec > 60) return false;
  const char* p = s + n;
  if (*p == '.') {
    ++p;
    while (*p >= '0' && *p <= '9') ++p;
  }
  int tz = 7 * 60;  // default: Bangkok
  if (*p == 'Z') {
    tz = 0;
  } else if (*p == '+' || *p == '-') {
    int th = 0, tm = 0;
    if (sscanf(p + 1, "%2d:%2d", &th, &tm) < 1) return false;
    tz = th * 60 + tm;
    if (*p == '-') tz = -tz;
  }
  const int64_t days = daysFromCivil(Y, (unsigned)M, (unsigned)D);
  const int64_t local = days * 86400 + h * 3600 + m * 60 + sec;
  const int64_t utc = local - (int64_t)tz * 60;
  epochMs = (uint64_t)utc * 1000ull;
  tzOffsetMin = tz;
  return true;
}

}  // namespace sim
