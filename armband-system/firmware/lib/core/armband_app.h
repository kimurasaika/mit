// armband_app.h - the armband application (same code on ESP32 and PC sim).
//
// Talks only to hal::ArmbandHal. Call begin() once, then loop() at >= 25 Hz;
// it schedules itself from hal.clock->millis(). Commands (one JSON line each)
// go to onCommand(). Messages leave through hal.out->publish(type, json).
#pragma once
#include <stdint.h>

#include "alarm_ack.h"
#include "calib.h"
#include "arm_motion.h"
#include "work_task.h"
#include "config.h"
#include "core_est.h"
#include "core_types.h"
#include "fall_flow.h"
#include "hal.h"
#include "json_io.h"
#include "motion.h"
#include "physio.h"
#include "ppg_hr.h"
#include "risk.h"
#include "safeflow_monitor.h"
#include "sun_exposure.h"
#include "virtual_worker.h"
#include "wear_state.h"

namespace core {

struct AppConfig {
  const char* devId = "arm-00";                    // "arm-02"
  const char* fw = FW_VERSION;                     // "0.1.0"
  bool isSim = false;                              // status.sim
  uint32_t telemetryPeriodMs = TELEMETRY_PERIOD_MS;  // default 2000
  uint32_t motionPeriodMs = 0;  // opt-in dashboard stream, independent of the telemetry clock
  uint32_t statusPeriodMs = STATUS_PERIOD_MS;        // default 30000
};

// Site environment received from the hub (cmd "env" / MQTT site/env).
struct SiteEnv {
  bool have = false;
  uint32_t rxMs = 0;
  bool hasTs = false;
  uint64_t ts = 0;
  float amb = NAN, rh = NAN, globe = NAN, wbgt = NAN, hi = NAN;
};

class ArmbandApp {
 public:
  ArmbandApp(const hal::ArmbandHal& hal, const AppConfig& cfg);
  void begin();                          // probe sensors (begin() each), send boot event + status
  void loop();                           // call often; schedules itself from hal.clock->millis()
  void onCommand(const char* jsonLine);  // one command (MQTT payload or Serial/stdin line)
  bool cooling() const { return cooling_; }  // last "cooling" command state

  // Read-only views (tests, simulator, debug). Not part of the message contract.
  const PpgHr& ppg() const { return ppg_; }
  const Motion& motion() const { return motion_; }
  const EcTemp& ectemp() const { return ect_; }           // Buller ECTemp (CORE_EST_MODE 0)
  const CoreKalman& coreKalman() const { return kal_; }   // heat-balance filter (CORE_EST_MODE 1)
  const CoreKalman& coreKalmanUp() const { return kalUp_; }  // its twin with g >= 1 (danger guard)
  float coreEst() const;                                  // the telemetry "core" (either mode; NAN = null)
  float coreEstVar() const;                               // the telemetry "core_var"
  // The core the danger rule uses (mode 1; NAN = null): the filter's core once its g < 1 is
  // established, else the higher of the filter and its g >= 1 twin (review FW-METLO).
  float coreDangerEst() const;
  bool coreDangerHeld() const { return coreDangerHold_; }  // re-worn, no accepted HR minute yet
  bool workloadOver() const { return wlOver_; }           // NIOSH 1-h TWA WBGT > REL(1-h TWA M)
  float workloadTwaWbgt() const { return wlTwaW_; }       // NAN until RISK_WL_MIN_MIN minutes
  float workloadLimit() const { return wlLim_; }          // REL (or RAL) for the 1-h TWA M
  bool fallGated() const { return fallGated_; }           // fall candidates ignored (boot / put on)
  const FallFlow& fallFlow() const { return fall_; }      // fall check / countdown / help
  const AlarmAck& alarmAck() const { return ack_; }       // the wearer's alarm OK (button click)
  // demo mode (cmd "demo" / "scn"): the built-in virtual worker
  bool demoOn() const { return demoOn_; }
  int demoLeftS(uint32_t nowMs) const;                    // seconds until demo turns off, 0 when off
  uint8_t demoSim() const;                                // DEMO_SIM_* bits filled while demo is on
  const VirtualWorker& virtualWorker() const { return vw_; }
  bool hasScenario(DemoScn s) const;
  uint8_t scenarioCount() const { return nScn_; }
  // OLED page as composed (16 chars a row; rows covered by a big row are ""), for tests
  const char* pageRow(int r) const { return (r >= 0 && r < kRows) ? page_[r] : ""; }
  bool pageRowBig(int r) const { return r >= 0 && r < kRows && pageBig_[r]; }
  Risk risk() const { return risk_.level(); }
  uint8_t why() const { return risk_.why(); }
  WearState state() const { return wear_.state(); }
  float psi() const { return psi_; }
  float wbgt() const { return wbgt_; }
  float heatIndex() const { return hi_; }
  float globeStd() const { return globeStd_; }        // ball reading converted to the 150 mm globe
  bool wbgtSettling() const { return wbgtSettling_; }  // globe warming up (15 min after boot / reconnect)
  bool coreStale() const { return coreStale_; }        // no accepted HR minute for CORE_STALE_MS
  bool coreNull() const { return coreNull_; }          // mode 1: no trusted HR and no work level for
                                                       // CORE_STALE_MS, or none yet since boot
                                                       // -> core / core_var / psi null
  float wbgt2hMean() const { return wbgt2hMean_; }     // rolling 2-h mean of 1-min WBGT, NAN until ~2 h
  bool legalExceeded() const { return legalExceeded_; }
  bool ppgStale() const { return ppgStale_; }
  bool imuStale() const { return imuStale_; }
  float hrRest() const { return hrRest_; }
  float age() const { return age_; }
  uint32_t seq() const { return seq_; }
  const SensorFlags& sensors() const { return sens_; }
  const SunExposure& sun() const { return sun_; }   // hot-sun minutes (light sensor)
  // calibration (calib.h, armband_calib.cpp): cmd "calib", the button wizard, posture
  const CalData& calData() const { return cal_; }
  Pose pose() const;                                // telemetry "pose" (None = null)
  float tilt() const;                               // telemetry "tilt" in degrees (NAN = null)
  const PoseTracker& poseTracker() const { return pose_; }
  CalItem calJob() const { return calJob_; }        // capture running (None = idle)
  bool calWizard() const { return wizOn_; }         // guided STAND -> SIT -> LIE running
  // work task (work_task.h, armband_work.cpp): hammer / carry, and the raw IMU recording
  WorkTask workTask() const;                        // telemetry "work_task" (None = null)
  const WorkTaskDetector& workDetector() const { return wt_; }
  bool imuRec() const { return recOn_; }            // cmd imu_rec: raw samples on USB Serial
  const PosMotion& posMotion() const { return posm_; }

 private:
  void tick(uint32_t now);
  void watchFastSensors(uint32_t now);
  void updateLegalWbgt(uint32_t now);
  void stepCore(uint32_t now);
  void updateWorkload(float metMin, float wbgtMin);
  int workClassNow() const;  // 0 light/rest, 1 moderate, 2 heavy, -1 unknown
  void fuseEnv(uint32_t now);
  bool siteFresh(uint32_t now) const;
  float skinNow(uint32_t now) const;
  void playPattern(VibePattern p, uint32_t now, AlarmSrc src);
  void onClick(uint32_t now);
  void fallSample(uint32_t now, const hal::ImuSample& s);
  void fallEvents();
  void driveOutputs(uint32_t now);
  void demoStart(uint32_t now, int ttlS);
  void demoStop(uint32_t now, const char* why);
  void addScenario(uint32_t now, DemoScn s);
  VwInputs vwInputs() const;
  float skinOut(uint32_t now) const;  // real skin, or the virtual worker's while demo fills it
  void composePage(uint32_t now);
  void flushDisplay();
  void sunEvents();
  void sendTelemetry(uint32_t now);
  void fillMotion(ArmTelemetry& t, uint32_t now);
  void fillVitals(ArmTelemetry& t, uint32_t now);
  void sendMotion(uint32_t now);
  void sendStatus(uint32_t now);
  void sendEvent(const EventMsg& e);
  void sendSimpleEvent(const char* ev, const char* detail);
  MsgHeader header(uint32_t sequence);
  void publish(const char* type, size_t len);
  void log(const char* text);

  hal::ArmbandHal hal_;
  AppConfig cfg_;
  char devId_[DEV_ID_MAX];
  SensorFlags sens_;

  PpgHr ppg_;
  Motion motion_;
  UpperArmDetector armMotion_;
  SafeflowMonitor sf_;  // SafeFlow task + sensor check (telemetry "task" / "check")
  EcTemp ect_;
  CoreKalman kal_;
  CoreKalman kalUp_{true};  // the same filter with g >= 1 always (danger guard, mode 1)
  RiskEngine risk_;
  AlertPolicy alert_;
  VibeRunner vibe_;
  WearTracker wear_;
  FallFlow fall_;
  AlarmAck ack_;
  VirtualWorker vw_;
  SunExposure sun_;

  uint32_t seq_;
  uint32_t bootMs_, lastImuMs_, lastSkinMs_, lastAmbMs_, lastGlobeReqMs_, lastTickMs_, lastEctMs_,
      lastTelMs_, lastStatusMs_;
  bool started_, globePending_, motorOn_;
  uint16_t buzHz_;  // tone now on the buzzer, 0 = silent
  float lastDyn_;
  float accSum_[3];  // raw IMU X/Y/Z (g) summed since the last telemetry, for "acc"
  uint32_t accN_;
  uint32_t lastMotionMs_, motionSeq_, baseSeq_;
  uint16_t lastCheck_;
  bool vitalsPending_ = false;
  float motionAcc_[3];
  uint32_t motionN_;
  // fast-sensor watchdog: a PPG/IMU that stops delivering must not freeze trusted values
  float ppgFs_;
  uint32_t lastPpgSampleMs_, lastImuOkMs_, lastPpgRetryMs_, lastImuRetryMs_;
  bool ppgStale_, imuStale_;

  float skin_, amb_, rh_, globe_;
  uint32_t skinAt_, ambAt_, globeAt_;
  bool haveSkin_, haveAmb_, haveGlobe_;
  SiteEnv site_;

  float minuteSum_;
  uint16_t minuteN_;
  // per-minute inputs of the core estimate and the workload rule
  float metMinSum_, wbgtCoreSum_;
  uint16_t metMinN_, wbgtCoreN_;
  uint16_t siteMinN_, coolMinN_;  // seconds of the minute with site WBGT / with the cooling flag
  // NIOSH workload rule: ring of 1-min means (metabolic rate W/m2, WBGT C)
  float wlMet_[RISK_WL_WINDOW_MIN];
  float wlW_[RISK_WL_WINDOW_MIN];
  int wlHead_, wlCount_;
  bool wlOver_;
  float wlTwaW_, wlLim_;
  // fall gate after boot / "worn"
  uint32_t wornAtMs_;
  bool haveWornAt_, fallGated_;
  uint32_t lastObsMs_, lastActMs_;
  bool coreStale_, coreNull_;
  bool coreHaveData_;  // an accepted HR minute, or CEST_BOOT_NO_HR_MIN minutes with a work level, since boot
  bool coreShown_;     // core was non-null at least once since boot (log wording only)
  bool coreStartHr_;   // core started on an accepted HR minute (else on the model alone; log wording)
  uint16_t bootWorkMin_;  // minutes with a work level since boot, before the core started
  bool bootWide_;         // the start SD has been chosen (wide when booting into work or heat)
  bool coreDangerHold_;   // re-worn: core danger waits for the first accepted HR minute (FW-REMOVED-CORE)
  uint16_t holdMin_;      // minutes worn under that hold (released after CEST_BOOT_NO_HR_MIN: model only)
  bool coreTwinDanger_;   // the danger rule is on the g >= 1 twin only (log edge)
  float lastTrustedHr_;
  uint32_t lastTrustedMs_;
  bool haveTrusted_;
  // demo mode
  bool demoOn_;
  uint32_t demoUntilMs_;
  DemoScn scn_[DEMO_SCN_MAX];
  uint8_t nScn_;
  // OLED page (16 x 8 text): composed every DISPLAY_PERIOD_MS, written one changed row per loop
  static const int kRows = 8;
  char page_[kRows][17], shown_[kRows][17];
  bool pageBig_[kRows], shownBig_[kRows], shownValid_[kRows];
  uint32_t lastPageMs_;
  // OLED feedback after a button action (judges / wearer see what the press did)
  char flash_[9], flashSub_[17];
  bool flashOn_;
  uint32_t flashAt_;
  void flash(uint32_t now, const char* big, const char* sub);

  float hrRest_, age_;
  WorkOverride work_;
  bool cooling_;

  // per-second results
  float psi_, hi_, wbgt_, wbgtLim_, envAmb_, envRh_, envGlobe_, globeStd_;
  bool globeWasFresh_, wbgtSettling_;
  uint32_t globeSettleStart_;
  // Thai regulation: WBGT averaged over 2 h (rolling mean of 1-min means)
  float wbgtMinSum_, clsMinSum_;
  uint16_t wbgtMinN_, clsMinN_;
  float wbgt2h_[WBGT_LEGAL_WINDOW_MIN];
  float cls2h_[WBGT_LEGAL_WINDOW_MIN];  // work class per minute: 0 light/rest, 1 moderate, 2 heavy
  int wbgt2hHead_, wbgt2hCount_;
  float wbgt2hMean_;
  bool legalExceeded_;
  const char* wbgtSrc_;
  bool wbgtFromSite_;
  bool actKnown_;
  ActLevel actLvl_;

  // ---- calibration (armband_calib.cpp) ----
  void calBegin(uint32_t now);                         // load the store, apply hr_rest / sun thresholds
  void calImu(const hal::ImuSample& s, uint32_t now);  // every IMU sample
  void calButton(uint32_t now, bool pressed);          // every loop: hold = wizard / abort
  void calLoop(uint32_t now);                          // every loop: capture end, wizard steps
  void calTick(uint32_t now, bool hrOk, float hr, float lightMv, bool removed);  // 1 Hz
  void calCommand(CalItem it, uint32_t now);
  bool calStart(CalItem it, uint32_t now);
  void calFinish(uint32_t now);
  void calFail(uint32_t now, const char* why);   // the running capture failed / was aborted
  void calStepDone(uint32_t now, bool ok, const char* why);  // wizard follow-up of a capture
  void wizStart(uint32_t now);
  void wizStop(uint32_t now, const char* detail);  // "done" or "abort <why>" / "fail <item> <why>"
  bool calSave();
  void calApply();
  bool calPage(uint32_t now);  // OLED page of a capture / the wizard; true = page composed
  void calEvent(const char* detail);
  void calFallHint();          // log the pose at a fall candidate (report only)
  // ---- work task + raw IMU recording (armband_work.cpp) ----
  void workImu(float ax, float ay, float az, uint32_t now);  // every calibrated IMU sample
  void workTick(uint32_t now);                               // 1 Hz: recording timeout
  void recCommand(bool on, int ttlS, uint32_t now);          // cmd imu_rec
  void posCommand(float x, float y, uint32_t now);                    // cmd pos (tag distance, work_task.h)
  const char* actTag() const;  // OLED activity row end: HAM / BOX / STD / SIT / LIE / ?, nullptr = none
  WorkTaskDetector wt_;
  PosMotion posm_;                      // cmd pos: is the wearer walking somewhere?
  int8_t posPrev_ = -1;                 // last logged moving state
  WorkTask workPrev_ = WorkTask::None;  // last logged task
  uint32_t workLastMs_ = 0;             // last sample (a gap restarts the window)
  bool recOn_ = false;
  uint32_t recAt_ = 0, recMs_ = 0;
  // (in-class initializers: the constructor in armband_app.cpp stays as it was)
  CalData cal_;
  PoseTracker pose_;
  PoseCapture cap_;
  CueRunner cue_;
  CalItem calJob_ = CalItem::None;
  uint32_t calJobAt_ = 0, calJobMs_ = 0;
  float calHr_[64] = {};  // trusted HR seconds of a rest_hr capture
  uint16_t calHrN_ = 0, calHrSecs_ = 0;
  float calMv_[16] = {};  // light seconds of a shade / sun capture
  uint8_t calMvN_ = 0;
  bool hrRestFromCal_ = false;  // hrRest_ came from the stored rest_hr (cleared with it)
  bool wizOn_ = false, wizPrep_ = false;
  uint8_t wizStep_ = 0, wizTries_ = 0;
  uint32_t wizAt_ = 0;
  char wizLast_[17] = {};  // OLED: result of the previous wizard step
  bool holdOn_ = false, holdOk_ = false, holdUsed_ = false;  // button down / press started eligible / acted
  uint32_t holdAt_ = 0;

  char buf_[JSON_OUT_BUF];
};

}  // namespace core
