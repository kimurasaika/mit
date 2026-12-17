// sim_world.h - virtual sensors (implementing hal.h) driven by a worker
// physiology model, arm kinematics and the shared weather timeline.
// Native only (lib_ignore = sim in every ESP32 env).
//
// Two body models (--body). Both are independent of the ECTemp equation.
//
// --body jos3 (default): JOS-3 thermoregulation (sim_body.h, docs/SIMULATOR.md)
//   stepped every 60 s of simulated time and interpolated for the 40 ms loop.
//   Inputs each minute: Ta, RH (weather), the mean radiant temperature (MRT)
//   of the place (sun or shade; derived once from the weather's 150 mm globe
//   at the fixed reference air speed kGlobeRefWindMs = 0.5 m/s, so --wind and
//   --fan-speed change only convection and evaporation), air speed --wind
//   (0.5 m/s), --clo 0.6, standing at work / sitting in breaks, par from the
//   ISO 8996 class of the work level (rest/light/moderate/heavy = resting/low/
//   moderate/high; --met-scale / --met-shift change the true rate while working,
//   the IMU stays the same). Truth: core = pelvis core, skin = left upper-arm
//   skin (under the band), HR = cardiac output / stroke volume (+ the
//   burst/pause swing and the OU noise below), clamped to 208 - 0.7 age.
//   The "cooling" command = the robot's fan (--fan-speed 2.5 m/s at the worker)
//   + optional --mist; with --robot-shade also a canopy (partial shade: the
//   worker's MRT drops by at most 18 K, never below the shade value). No core offsets.
//   --person random draws a body profile per --seed (sex, age, height, BMI,
//   fat, hr_rest).
//
// --body simple: the original first-order model below, with the original
// full_shift schedule (heavy work in the sun all day):
//   core   : first order toward a steady state, tau 25 min
//            Tc_ss = 36.9 + M[work] + K[work]*max(WBGT_worker - 25, 0) - C*cooling
//            M = {0.10, 0.35, 0.55, 0.75} C, K = {0.03, 0.06, 0.09, 0.12} C/C
//            (rest, light, moderate, heavy). Steady core rises with metabolic
//            rate (Nielsen 1938; Lind 1963) and, above the prescriptive zone,
//            with the environment. C = --cooling-effect (default 0.2 C, a fan /
//            air-cooling ASSUMPTION; fans give small or no benefit at Ta 35 C,
//            Ravanelli et al. JAMA 2015). --cooling-rest: the worker also stops
//            and rests in the shade while cooled.
//   HR     : hr_rest + W(t) + k_HR bpm per C of core rise above 37.0 - 4*C*cooling
//            + slow noise (OU, SD 2 bpm, tau 120 s). W(t) follows the work
//            term {0, 12, 22, 30} bpm (x0.55 during pauses) with tau 25 s up /
//            40 s down. k_HR = 33 bpm/C, the classic cardiovascular drift in heat.
//   person : default = the reference worker above (hr_rest from --hr-rest).
//            --person random draws one per --seed: hr_rest 55-85, k_HR 25-40,
//            work term x0.6-1.4, M and K x0.7-1.3 (between-person spread, so the
//            core error is not tuned to the ECTemp population curve).
//   skin   : first order (tau 4 min) toward
//            33.2 + 0.30(Ta-30) + 0.07(Tg-Ta) + 0.45(Tc-37) - sweat[work] - 1.5*C*cooling
//   beats  : IBI = 60/HR * (1 + RSA + jitter); RSA 3.5 % at rest, smaller at high HR.
// Sensors:
//   PPG    : 100 Hz internal, 4x averaged to 25 Hz like the MAX30102.
//            IR = DC (55k-85k counts, upper arm) * (1 - AC * pulse) - artifact + noise
//            pulse = systolic + diastolic Gaussians (pulse = DIP in reflected IR),
//            diastolic 0.32 x systolic at +0.24 s (--diastolic R,S: R x at +S s),
//            AC 0.3-1 % of DC (more when skin is warm), respiration wander 0.3 %,
//            artifact = DC * 0.4 % per g of arm acceleration (lies in the HR band),
//            off skin (removed or loose band): DC collapses to ~700 counts.
//   IMU    : upper arm hanging, x axis up the arm. Gravity rotates with the arm
//            swing; sitting in breaks (Work::Rest) the upper arm leans forward
//            kSitFlexRad (35 deg, hands on the thighs), ramped with tau 1.5 s, so
//            the band's posture calibration sees stand / sit / lie (lying after a
//            fall: arm horizontal); linear acceleration from swing (tangential + centripetal),
//            body bounce and hammer jolts; 1st-order 21 Hz DLPF then 25 Hz;
//            noise 4 mg; quantised to 1/4096 g. Device lies flat when removed.
//            --acc-offset X,Y,Z (g) and --acc-gain G add MPU6050 calibration
//            error (datasheet: zero-g +-50 mg X/Y, +-80 mg Z, gain +-3 %).
//   skin T : MAX30205 under the case: skin - 0.2 C, relaxes to ambient when
//            removed (tau 60 s), halfway to ambient when loose, quantised 0.00390625 C.
//   SHT31  : air + 0.15 C (shade) / +0.35 C (sun) body/radiation error, plus
//            --amb-bias C in the sun (an unshielded SHT31 on a TPU band against
//            hot skin can read 2-4 C high); RH corrected for that error
//            (vapour pressure kept), quantised 0.01.
//   globe  : DS18B20 in a small black ball (GLOBE_DIAMETER_M): tau 4 min toward
//            the ISO 7726 equilibrium of that diameter for the MRT the ball sees
//            (worn: the worker's; removed: shade; robot: sun) at the ball's own
//            air speed (armband: --wind, or --fan-speed while cooled; robot:
//            --wind). The firmware converts it assuming WBGT_WIND_ASSUMED_MS
//            (1 m/s), so a different air speed is a real conversion error, as on
//            a site. Starts at an indoor 27 C, so the boot warm-up is exercised.
//            Quantised 0.0625 C, 750 ms conversion.
#pragma once
#include <stdint.h>

#include "fall_flow.h"
#include "hal.h"
#include "sim_body.h"
#include "sim_rng.h"
#include "sim_scenario.h"
#include "sim_weather.h"

namespace sim {

enum class BodyModel : uint8_t { Jos3, Simple };

struct SimOptions {
  bool robot = false;
  const char* dev = "arm-02";
  ScenarioId scenario = ScenarioId::FullShift;
  uint64_t startEpochMs = 0;
  int tzOffsetMin = 7 * 60;
  uint32_t seed = 1;
  bool hasPpg = true, hasSkin = true, hasImu = true, hasAmb = true, hasGlobe = true;
  bool hasLight = false;         // Grove light sensor (sun exposure): opt-in, --sensors ...,light
  float hrRest = 68.0f;
  float age = 32.0f;
  bool truth = false;
  bool randomPerson = false;     // --person random
  float coolingEffect = 0.2f;    // --cooling-effect C: drop of the steady-state core while cooled
  bool coolingRest = false;      // --cooling-rest: worker rests in the shade while cooled
  float accOffset[3] = {0, 0, 0};  // --acc-offset X,Y,Z (g)
  float accGain = 1.0f;          // --acc-gain G
  float diaRatio = 0.32f;        // --diastolic R,S: diastolic / systolic ratio ...
  float diaOffsetS = -1.0f;      // ... and delay after the systolic peak (s); < 0 = default shape
  float ambBiasSun = 0.0f;       // --amb-bias C: extra armband SHT31 error in the sun
  // ---- body model (--body jos3 only, except hrRest/age above) ----
  BodyModel body = BodyModel::Jos3;  // --body jos3|simple
  bool female = false;           // --sex m|f
  float heightM = 1.70f;         // --height m
  float weightKg = 65.0f;        // --weight kg
  float fatPct = 18.0f;          // --fat %
  float windMs = 0.5f;           // --wind m/s: air speed at the worker (outdoor baseline)
  float fanMs = 2.5f;            // --fan-speed m/s: air speed at the worker while the robot cools
  bool mist = false;             // --mist: the robot also mists the air at the worker
  bool robotShade = false;       // --robot-shade: the robot also shades the worker (canopy, partial)
  float clo = 0.6f;              // --clo: clothing insulation (workwear)
  float metScale = 1.0f;         // --met-scale: true metabolic rate x this while working (IMU unchanged)
  int metShift = 0;              // --met-shift: true ISO class = the work level's class + N while working
  // ---- HR / profile robustness (both bodies; the band's own HR model is not changed) ----
  float hrOffset = 0.0f;         // --hr-offset F: the body's HR + F x hr_rest (bpm) at all times: a
                                 //   personal HR offset the band must learn (fitness, beta blockers)
  float profileHrRest = 0.0f;    // --profile-hr-rest N: hr_rest sent to the band in "profile" (bpm);
                                 //   0 = the body's own hr_rest (a wrong or default profile otherwise)
};

// The virtual worker's physiology parameters (see the header comment).
struct Person {
  double hrRest = 68.0, kHrPerC = 33.0, workScale = 1.0, mScale = 1.0, kScale = 1.0;
};

struct Truth {
  double hr, core, skin, wbgtWorker, ta, rh, tgWorker;
  bool worn, sun, cooling;
  Work work;
  // JOS-3 body only (NAN / false with --body simple)
  bool jos3;
  double waterLossPct;  // net water deficit, % body mass
  double coLmin;        // JOS-3 cardiac output, L/min
  bool hrCapped;        // cardiovascular demand (CO / SV) above HRmax
};

class SimWorld;

// ---- virtual devices ---------------------------------------------------------
class SimClock : public hal::IClock {
 public:
  explicit SimClock(SimWorld* w) : w_(w) {}
  uint32_t millis() override;
  bool epochValid() override { return true; }
  uint64_t epochMs() override;

 private:
  SimWorld* w_;
};

class SimPpg : public hal::IPpgSensor {
 public:
  explicit SimPpg(SimWorld* w) : w_(w) {}
  bool begin() override;
  uint16_t sampleRateHz() override { return 25; }
  size_t read(hal::PpgSample* out, size_t max) override;
  void push(const hal::PpgSample& s);

 private:
  SimWorld* w_;
  hal::PpgSample fifo_[32];
  int head_ = 0, count_ = 0;
};

class SimSkin : public hal::ITempSensor {
 public:
  explicit SimSkin(SimWorld* w) : w_(w) {}
  bool begin() override;
  bool read(float& c) override;

 private:
  SimWorld* w_;
};

class SimImu : public hal::IImu {
 public:
  explicit SimImu(SimWorld* w) : w_(w) {}
  bool begin() override;
  bool read(hal::ImuSample& out) override;

 private:
  SimWorld* w_;
};

class SimAmbient : public hal::IAmbientSensor {
 public:
  explicit SimAmbient(SimWorld* w) : w_(w) {}
  bool begin() override;
  bool read(float& c, float& rh) override;

 private:
  SimWorld* w_;
};

class SimGlobe : public hal::IGlobeSensor {
 public:
  explicit SimGlobe(SimWorld* w) : w_(w) {}
  bool begin() override;
  void request() override;
  bool poll(float& c) override;

 private:
  SimWorld* w_;
  bool pending_ = false;
  uint64_t reqMs_ = 0;
};

// Grove Light Sensor v1.2 on the band: relative mV (see SimWorld::lightSensorMv).
class SimLight : public hal::ILightSensor {
 public:
  explicit SimLight(SimWorld* w) : w_(w) {}
  bool begin() override { return true; }
  bool read(float& mv) override;

 private:
  SimWorld* w_;
};

class SimVibrator : public hal::IVibrator {
 public:
  void set(bool on) override;
  bool on() const { return on_; }
  uint32_t pulses() const { return pulses_; }

 private:
  bool on_ = false;
  uint32_t pulses_ = 0;
};

// Virtual passive buzzer (status io.buzzer true in the simulator): records the tone.
class SimBuzzer : public hal::IBuzzer {
 public:
  void setTone(uint16_t hz) override {
    if (hz && !hz_) ++beeps_;
    hz_ = hz;
  }
  uint16_t hz() const { return hz_; }
  uint32_t beeps() const { return beeps_; }

 private:
  uint16_t hz_ = 0;
  uint32_t beeps_ = 0;
};

// Virtual band button (status io.button true in the simulator), pressed by the
// simulated worker (SimWorld::updateButton) when watchFall() gave it the app's flow.
class SimButton : public hal::IButton {
 public:
  explicit SimButton(SimWorld* w) : w_(w) {}
  bool pressed() override;

 private:
  SimWorld* w_;
};

class SimFan : public hal::IFan {
 public:
  void setPercent(uint8_t pct) override { pct_ = pct; }
  uint8_t pct() const { return pct_; }

 private:
  uint8_t pct_ = 0;
};

class SimPower : public hal::IPower {
 public:
  explicit SimPower(SimWorld* w) : w_(w) {}
  bool batteryVolts(float& v) override;
  bool rssi(int& dbm) override { (void)dbm; return false; }  // simulator: null

 private:
  SimWorld* w_;
};

// stdout output: one JSON object per line, "# " logs, flushed every line.
// With truth enabled, armband telemetry gets
// "_truth":{"hr","core","skin","water_loss_pct","co_lmin","hr_capped"}
// (water_loss_pct / co_lmin are null and hr_capped false with --body simple).
class SimOutput : public hal::IOutput {
 public:
  explicit SimOutput(SimWorld* w) : w_(w) {}
  void publish(const char* type, const char* json) override;
  void log(const char* text) override;
  // true once a write to stdout failed (reader gone: pipe closed / process killed)
  bool broken() const { return broken_; }

 private:
  void check();
  SimWorld* w_;
  bool broken_ = false;
};

// ---- the world --------------------------------------------------------------
class SimWorld {
 public:
  explicit SimWorld(const SimOptions& o);
  ~SimWorld();
  SimWorld(const SimWorld&) = delete;
  SimWorld& operator=(const SimWorld&) = delete;
  void step40ms();  // advance simulated time by 40 ms and produce sensor data

  hal::ArmbandHal armbandHal();
  hal::RobotHal robotHal();

  uint64_t simMs() const { return simMs_; }
  uint64_t epochMs() const { return opt_.startEpochMs + simMs_; }
  double localSec() const;
  void setCooling(bool on) { cooling_ = on; }
  bool cooling() const { return cooling_; }
  const SimOptions& options() const { return opt_; }
  Truth truth() const;
  uint8_t fanPct() const { return fan_.pct(); }
  const SimVibrator& vibrator() const { return vib_; }
  const SimBuzzer& buzzer() const { return buz_; }
  // The armband app's fall flow (sim_main), so the simulated worker can answer it
  // with the band button. nullptr (default) = nobody presses.
  void watchFall(const core::FallFlow* f) { fallWatch_ = f; }
  bool buttonDown() const { return btnDown_; }
  const Person& person() const { return person_; }
  bool outputBroken() const { return out_.broken(); }
  // JOS-3 body (nullptr with --body simple and for the robot role).
  const Jos3Body* body() const { return body_; }
  const BodyProfile& bodyProfile() const { return prof_; }
  bool bodyValid() const { return !body_ || body_->valid(); }
  // Inputs JOS-3 gets for the minute starting now (for tests and logs).
  BodyInputs bodyInputs(const Activity& a) const;

  // sensor values (used by the virtual devices)
  float skinSensorC();
  bool imuSample(hal::ImuSample& s);
  // Unit gravity directions of the simulated arm (device axes) for the band's posture
  // calibration: 0 stand, 1 sit, 2 lie (what a calib stand / sit / lie would capture).
  static void poseVector(int pose, float out[3]);
  void ambientSensor(float& c, float& rh);
  float globeSensorC() const { return (float)globeSensor_; }
  float lightSensorMv() const;
  float batteryV() const;

 private:
  void updateEnvironment(double dt);
  void updatePhysiology(double dt, const Activity& a);
  void updateMotionPlan(double dt, const Activity& a);
  void subStep10ms(const Activity& a);
  void updateButton(double dt, const Activity& a);
  double pulseShape(double tau, double ibi) const;
  Activity activity() const;  // scenario + overrides (cooling rest)
  double ballTargetC(const Activity& a) const;  // small-ball equilibrium for what the ball sees now
  void updatePhysiologyJos3(double dt, const Activity& a, int w);
  // JOS-3 only: while cooled the robot's fan blows at the worker; its canopy
  // shades the worker only with --robot-shade.
  bool robotFan() const { return body_ != nullptr && cooling_; }
  bool robotShade() const { return robotFan() && opt_.robotShade; }
  double workerMrtC(const WeatherSample& w, bool sun) const;  // MRT at the worker (C)

  SimOptions opt_;
  Person person_;
  BodyProfile prof_;
  Jos3Body* body_;
  double burstMod_;      // JOS-3: zero-mean HR swing with work bursts / pauses, bpm
  Weather weather_;
  Scenario scenario_;
  Rng rng_;
  uint64_t simMs_;
  bool cooling_;

  // environment state
  WeatherSample wx_;
  double tgSun150_, tgWorker150_, globeSensor_;
  bool sunNow_;

  // physiology state
  double tc_, tsk_, hr_, weff_, hrNoise_;
  Work workNow_;
  bool lyingAfterFall_;

  // motion plan
  bool burst_;
  double phaseLeft_;     // s left in the current burst/pause
  double theta0_, theta0Target_, fSwing_, bounce_, bounceTarget_;
  double sitFlex_;       // rad, forward lean of the upper arm while sitting (0 standing)
  double phi_, phiB_;
  double fidgetLeft_, fidgetIn_;
  double hammerPhase_;
  double fallT_;         // s since fall start, <0 = no fall in progress
  bool fallDone_;
  double handleLeft_;    // s of handling motion (put on / take off)
  bool wornPrev_;
  double contact_;       // 0 = off skin, 1 = on skin (ramped)

  // signals
  double lpf_[3];        // IMU DLPF state (accel)
  double gyroZ_;
  double artLp_, artDc_;
  hal::ImuSample imuOut_;
  bool imuValid_;
  double ppgAccIr_, ppgAccRed_;
  int ppgSub_;
  double skinSensor_;

  // beats
  double tSec_;          // simulated seconds since start (double)
  double curBeatT_, prevBeatT_, nextBeatT_, curIbi_, prevIbi_;
  double respPhase_, dcDrift_;
  double dc0_, acBase_;

  SimClock clock_;
  SimPpg ppg_;
  SimSkin skin_;
  SimImu imu_;
  SimAmbient amb_;
  SimGlobe globe_;
  SimLight light_;
  SimVibrator vib_;
  SimBuzzer buz_;
  SimFan fan_;
  SimPower power_;
  SimOutput out_;
  SimButton btn_;

  // simulated worker at the band button (updateButton)
  const core::FallFlow* fallWatch_;
  core::FallState btnSt_;  // fall state seen at the last step
  bool btnFlowDown_;       // the running flow started while the worker lay after the fall
  double btnWaitS_;        // s since the worker could answer the current stage
  double btnHoldS_;        // s left of the press in progress
  bool btnDown_;
};

// ISO-8601 "2026-12-16T08:00:00+07:00" (also "Z" or no offset = +07:00).
bool parseIsoTime(const char* s, uint64_t& epochMs, int& tzOffsetMin);

}  // namespace sim
