#include "armband_app.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "heat.h"

// OLED page refresh (the page is composed this often; one changed row is written per loop pass)
#ifndef DISPLAY_FLASH_MS
#define DISPLAY_FLASH_MS 3000UL  // how long a button-action banner stays on the OLED
#endif
#ifndef DISPLAY_PERIOD_MS
#define DISPLAY_PERIOD_MS 250UL
#endif
// Risk alerts (VibeRunner patterns) also sound on the buzzer: the expansion-board
// build has no motor, so the buzzer is its only alert. 0 = buzzer for the fall flow only.
#ifndef BUZZER_RISK_ALERTS
#define BUZZER_RISK_ALERTS 1
#endif
#ifndef BUZZER_FREQ_HZ
#define BUZZER_FREQ_HZ 2700
#endif

namespace core {

static void fmtNum(char* out, size_t n, float x, int dec) {
  if (isNum(x))
    snprintf(out, n, "%.*f", dec, (double)x);
  else
    snprintf(out, n, "null");
}

ArmbandApp::ArmbandApp(const hal::ArmbandHal& hal, const AppConfig& cfg) : hal_(hal), cfg_(cfg) {
  strncpy(devId_, cfg.devId ? cfg.devId : "arm-00", sizeof(devId_) - 1);
  devId_[sizeof(devId_) - 1] = 0;
  cfg_.devId = devId_;
  if (!cfg_.fw) cfg_.fw = FW_VERSION;
  if (cfg_.telemetryPeriodMs == 0) cfg_.telemetryPeriodMs = TELEMETRY_PERIOD_MS;
  if (cfg_.statusPeriodMs == 0) cfg_.statusPeriodMs = STATUS_PERIOD_MS;
  seq_ = 0;
  bootMs_ = lastImuMs_ = lastSkinMs_ = lastAmbMs_ = lastGlobeReqMs_ = lastTickMs_ = lastEctMs_ =
      lastTelMs_ = lastStatusMs_ = 0;
  started_ = globePending_ = motorOn_ = false;
  buzHz_ = 0;
  demoOn_ = false;
  demoUntilMs_ = 0;
  for (int i = 0; i < DEMO_SCN_MAX; ++i) scn_[i] = DemoScn::None;
  nScn_ = 0;
  for (int r = 0; r < kRows; ++r) {
    page_[r][0] = shown_[r][0] = 0;
    pageBig_[r] = shownBig_[r] = shownValid_[r] = false;
  }
  lastPageMs_ = 0;
  lastDyn_ = 0;
  accSum_[0] = accSum_[1] = accSum_[2] = 0;
  accN_ = 0;
  ppgFs_ = (float)PPG_FS_HZ;
  lastPpgSampleMs_ = lastImuOkMs_ = lastPpgRetryMs_ = lastImuRetryMs_ = 0;
  ppgStale_ = imuStale_ = false;
  lastObsMs_ = lastActMs_ = 0;
  coreStale_ = false;
  coreNull_ = CORE_EST_MODE == 1;  // mode 1: null until the first minute with body data
  coreHaveData_ = coreShown_ = coreStartHr_ = false;
  bootWorkMin_ = holdMin_ = 0;
  bootWide_ = false;
  coreDangerHold_ = coreTwinDanger_ = false;
  globeStd_ = NAN;
  globeWasFresh_ = wbgtSettling_ = false;
  globeSettleStart_ = 0;
  wbgtMinSum_ = clsMinSum_ = 0;
  wbgtMinN_ = clsMinN_ = 0;
  for (int i = 0; i < WBGT_LEGAL_WINDOW_MIN; ++i) wbgt2h_[i] = cls2h_[i] = NAN;
  wbgt2hHead_ = wbgt2hCount_ = 0;
  wbgt2hMean_ = NAN;
  legalExceeded_ = false;
  skin_ = amb_ = rh_ = globe_ = NAN;
  skinAt_ = ambAt_ = globeAt_ = 0;
  haveSkin_ = haveAmb_ = haveGlobe_ = false;
  minuteSum_ = 0;
  minuteN_ = 0;
  metMinSum_ = wbgtCoreSum_ = 0;
  metMinN_ = wbgtCoreN_ = siteMinN_ = coolMinN_ = 0;
  for (int i = 0; i < RISK_WL_WINDOW_MIN; ++i) wlMet_[i] = wlW_[i] = NAN;
  wlHead_ = wlCount_ = 0;
  wlOver_ = false;
  wlTwaW_ = wlLim_ = NAN;
  wornAtMs_ = 0;
  haveWornAt_ = fallGated_ = false;
  lastTrustedHr_ = NAN;
  lastTrustedMs_ = 0;
  haveTrusted_ = false;
  hrRest_ = PROFILE_HR_REST_DEFAULT;
  age_ = PROFILE_AGE_DEFAULT;
  work_ = WorkOverride::Auto;
  cooling_ = false;
  psi_ = hi_ = wbgt_ = envAmb_ = envRh_ = envGlobe_ = NAN;
  wbgtLim_ = WBGT_LIM_MODERATE;
  wbgtSrc_ = "none";
  wbgtFromSite_ = false;
  actKnown_ = false;
  actLvl_ = ActLevel::Rest;
  buf_[0] = 0;
}

void ArmbandApp::begin() {
  if (!hal_.clock || !hal_.out) return;
  const uint32_t now = hal_.clock->millis();
  bootMs_ = now;
  sens_.ppg = hal_.ppg && hal_.ppg->begin();
  sens_.skin = hal_.skin && hal_.skin->begin();
  sens_.imu = hal_.imu && hal_.imu->begin();
  sens_.amb = hal_.ambient && hal_.ambient->begin();
  sens_.globe = hal_.globe && hal_.globe->begin();
  sens_.light = hal_.light && hal_.light->begin();
  ppgFs_ = sens_.ppg && hal_.ppg->sampleRateHz() ? (float)hal_.ppg->sampleRateHz() : (float)PPG_FS_HZ;
  ppg_.reset(ppgFs_);
  motion_.reset();
  sf_.reset();
  armMotion_.reset();
  ect_.reset();
  kal_.reset();
  kal_.setProfile(hrRest_, age_);
  kalUp_.reset();
  kalUp_.setProfile(hrRest_, age_);
  bootWide_ = false;  // the start SD is chosen on the first minute with a work level (stepCore)
  risk_.reset();
  alert_.reset();
  vibe_.stop();
  wear_.reset(now);
  fall_.reset();
  ack_.reset();
  sun_.reset();
  calBegin(now);  // stored calibration: posture references, hr_rest, sun thresholds
  if (hal_.vibrator) hal_.vibrator->set(false);
  buzHz_ = 0;
  if (hal_.buzzer) hal_.buzzer->setTone(0);
  demoOn_ = false;
  nScn_ = 0;
  for (int r = 0; r < kRows; ++r) shownValid_[r] = false;
  if (hal_.display) hal_.display->clear();
  lastPageMs_ = now - DISPLAY_PERIOD_MS;  // first page on the first loop
  flashOn_ = false;
  flash_[0] = flashSub_[0] = 0;
  lastImuMs_ = lastSkinMs_ = lastAmbMs_ = lastTickMs_ = lastEctMs_ = lastTelMs_ = lastStatusMs_ = now;
  lastMotionMs_ = now;
  motionSeq_ = baseSeq_ = motionN_ = lastCheck_ = 0;
  motionAcc_[0] = motionAcc_[1] = motionAcc_[2] = 0;
  lastPpgSampleMs_ = lastImuOkMs_ = lastPpgRetryMs_ = lastImuRetryMs_ = now;
  ppgStale_ = imuStale_ = false;
  lastObsMs_ = lastActMs_ = now;
  // Mode 1: core, core_var and psi are null until the first accepted trusted-HR minute
  // (the work level alone says nothing about this body's core: review FW-BOOT), or
  // CEST_BOOT_NO_HR_MIN minutes with a work level and no HR (then the model alone, with
  // its wide SD). DATA-CONTRACT: missing = null, never the 37.1 C prior as an estimate.
  coreHaveData_ = coreShown_ = coreStartHr_ = false;
  bootWorkMin_ = 0;
  coreDangerHold_ = coreTwinDanger_ = false;
  coreNull_ = CORE_EST_MODE == 1;
  lastSkinMs_ = now - SKIN_PERIOD_MS;  // read slow sensors on the first loop
  lastAmbMs_ = now - AMB_PERIOD_MS;
  if (sens_.globe) {
    hal_.globe->request();
    globePending_ = true;
    lastGlobeReqMs_ = now;
  }
  started_ = true;

  char detail[96];
  snprintf(detail, sizeof(detail), "fw %s sensors%s%s%s%s%s%s", cfg_.fw, sens_.ppg ? " ppg" : "",
           sens_.skin ? " skin" : "", sens_.imu ? " imu" : "", sens_.amb ? " amb" : "",
           sens_.globe ? " globe" : "", sens_.light ? " light" : "");
  sendSimpleEvent("boot", detail);
  sendStatus(now);
#if CORE_EST_MODE == 1
  log("core null: no work level or trusted HR yet (core, core_var, psi null)");
#endif
}

void ArmbandApp::loop() {
  if (!started_) return;
  const uint32_t now = hal_.clock->millis();

  // IMU first (25 Hz), so the PPG samples below see fresh motion.
  if (sens_.imu && now - lastImuMs_ >= IMU_PERIOD_MS) {
    lastImuMs_ = (now - lastImuMs_ > 4 * IMU_PERIOD_MS) ? now : lastImuMs_ + IMU_PERIOD_MS;
    hal::ImuSample s;
    if (hal_.imu->read(s)) {
      lastDyn_ = motion_.push(s, now);
      fallSample(now, s);  // every 25 Hz sample: Korn's fall tree + the threshold rule
      calImu(s, now);      // posture filter + a running stand / sit / lie capture
      sf_.pushImu(s.ax, s.ay, s.az, motion_.gRef());  // SafeFlow task window + frozen-IMU check
      lastImuOkMs_ = now;
      accSum_[0] += s.ax;
      accSum_[1] += s.ay;
      accSum_[2] += s.az;
      ++accN_;
      if (cfg_.motionPeriodMs) {
        motionAcc_[0] += s.ax;
        motionAcc_[1] += s.ay;
        motionAcc_[2] += s.az;
        ++motionN_;
      }
    }
  }

  // PPG: drain the FIFO.
  if (sens_.ppg) {
    hal::PpgSample b[8];
    for (int it = 0; it < 8; ++it) {
      const size_t k = hal_.ppg->read(b, 8);
      if (k > 0) lastPpgSampleMs_ = now;
      for (size_t i = 0; i < k; ++i) ppg_.push(b[i].ir, sens_.imu ? lastDyn_ : 0.0f);
      if (k < 8) break;
    }
  }
  watchFastSensors(now);

  // Slow sensors.
  if (sens_.skin && now - lastSkinMs_ >= SKIN_PERIOD_MS) {
    lastSkinMs_ = now;
    float c;
    if (hal_.skin->read(c) && isNum(c)) {
      skin_ = c;
      skinAt_ = now;
      haveSkin_ = true;
    }
  }
  if (sens_.amb && now - lastAmbMs_ >= AMB_PERIOD_MS) {
    lastAmbMs_ = now;
    float t, h;
    if (hal_.ambient->read(t, h) && isNum(t) && isNum(h)) {
      amb_ = t;
      rh_ = h;
      ambAt_ = now;
      haveAmb_ = true;
    }
  }
  if (sens_.globe) {
    float c;
    if (globePending_ && hal_.globe->poll(c)) {
      globePending_ = false;
      if (isNum(c)) {
        globe_ = c;
        globeAt_ = now;
        haveGlobe_ = true;
      }
    }
    if ((!globePending_ && now - lastGlobeReqMs_ >= GLOBE_PERIOD_MS) ||
        (globePending_ && now - lastGlobeReqMs_ > 5000u)) {
      hal_.globe->request();
      globePending_ = true;
      lastGlobeReqMs_ = now;
    }
  }

  // Fall flow: button every loop (debounce, long press), check / countdown timers.
  if (hal_.button) {
    const bool down = hal_.button->pressed();
    fall_.button(now, down);
    calButton(now, down);  // hold 6 s with no alarm / fall flow = calibration wizard
  }
  if (fall_.takeClick()) onClick(now);  // short click in fall state none: alarm OK
  fall_.tick(now, demoOn_);
  fallEvents();
  calLoop(now);  // calibration capture end, wizard steps
  if (demoOn_ && (int32_t)(now - demoUntilMs_) >= 0) demoStop(now, "off timeout");

  // Once per second: state, core temperature, risk, alerts.
  if (now - lastTickMs_ >= LOGIC_PERIOD_MS) {
    lastTickMs_ = (now - lastTickMs_ > 5 * LOGIC_PERIOD_MS) ? now : lastTickMs_ + LOGIC_PERIOD_MS;
    tick(now);
  }

  // Motor + buzzer (non-blocking): risk patterns and the fall flow's beeps.
  driveOutputs(now);

  if (hal_.display) {
    if (now - lastPageMs_ >= DISPLAY_PERIOD_MS) {
      lastPageMs_ = now;
      composePage(now);
    }
    flushDisplay();
  }

  if (now - lastTelMs_ >= cfg_.telemetryPeriodMs) {
    lastTelMs_ = (now - lastTelMs_ > 3 * cfg_.telemetryPeriodMs) ? now : lastTelMs_ + cfg_.telemetryPeriodMs;
    sendTelemetry(now);
  }
  if (cfg_.motionPeriodMs && now - lastMotionMs_ >= cfg_.motionPeriodMs) {
    lastMotionMs_ = now;  // skip missed frames, never queue a catch-up burst
    if (baseSeq_ && sens_.imu) sendMotion(now);
    motionAcc_[0] = motionAcc_[1] = motionAcc_[2] = 0;
    motionN_ = 0;
  }
  if (now - lastStatusMs_ >= cfg_.statusPeriodMs) {
    lastStatusMs_ = (now - lastStatusMs_ > 3 * cfg_.statusPeriodMs) ? now : lastStatusMs_ + cfg_.statusPeriodMs;
    sendStatus(now);
  }
}

// A PPG or IMU that stops delivering (brownout reset from motor / Wi-Fi current,
// loose wire, I2C NACK) would leave hr / hr_ok / act frozen at their last values.
// After PPG_STALE_MS / IMU_STALE_MS without data the estimators are reset (hr and
// act become null) and the sensor's begin() is retried every SENSOR_RETRY_MS.
void ArmbandApp::watchFastSensors(uint32_t now) {
  if (sens_.ppg) {
    if (ppgStale_ && now - lastPpgSampleMs_ <= PPG_STALE_MS) {
      ppgStale_ = false;
      log("ppg data back");
    } else if (!ppgStale_ && now - lastPpgSampleMs_ > PPG_STALE_MS) {
      ppgStale_ = true;
      ppg_.reset(ppgFs_);
      lastPpgRetryMs_ = now;
      log("ppg stale: no samples, hr null; retrying begin()");
    } else if (ppgStale_ && now - lastPpgRetryMs_ >= SENSOR_RETRY_MS) {
      lastPpgRetryMs_ = now;
      if (hal_.ppg->begin()) log("ppg begin() ok");
    }
  }
  if (sens_.imu) {
    if (imuStale_ && now - lastImuOkMs_ <= IMU_STALE_MS) {
      imuStale_ = false;
      log("imu data back");
    } else if (!imuStale_ && now - lastImuOkMs_ > IMU_STALE_MS) {
      imuStale_ = true;
      motion_.reset();
      sf_.resetTask();
      armMotion_.reset();
      pose_.reset();  // pose / tilt null until samples return
      lastDyn_ = 0;
      lastImuRetryMs_ = now;
      log("imu stale: no samples, act null; retrying begin()");
    } else if (imuStale_ && now - lastImuRetryMs_ >= SENSOR_RETRY_MS) {
      lastImuRetryMs_ = now;
      if (hal_.imu->begin()) log("imu begin() ok");
    }
  }
}

float ArmbandApp::skinNow(uint32_t now) const {
  if (!sens_.skin || !haveSkin_ || now - skinAt_ > SENSOR_STALE_MS) return NAN;
  return skin_;
}

// Telemetry / risk skin: the sensor's, or the virtual worker's while demo fills it.
// The wear tracker always gets the real one (skinNow).
float ArmbandApp::skinOut(uint32_t now) const {
  if (demoOn_ && !sens_.skin) return vw_.skin();
  return skinNow(now);
}

bool ArmbandApp::siteFresh(uint32_t now) const {
  if (!site_.have) return false;
  if (now - site_.rxMs >= SITE_ENV_MAX_AGE_MS) return false;
  if (site_.hasTs && hal_.clock->epochValid()) {
    const int64_t age = (int64_t)hal_.clock->epochMs() - (int64_t)site_.ts;
    const int64_t lim = (int64_t)SITE_ENV_MAX_AGE_MS;
    if (age >= lim || age <= -lim) return false;
  }
  return true;
}

void ArmbandApp::fuseEnv(uint32_t now) {
  const bool ownAmbFresh = sens_.amb && haveAmb_ && now - ambAt_ <= SENSOR_STALE_MS;
  const bool ownGlobeFresh = sens_.globe && haveGlobe_ && now - globeAt_ <= SENSOR_STALE_MS;
  const bool site = siteFresh(now);
  // Site values only for fields that have no sensor of their own.
  bool usedSite = false;
  if (sens_.amb) {
    envAmb_ = ownAmbFresh ? amb_ : NAN;
    envRh_ = ownAmbFresh ? rh_ : NAN;
  } else {
    envAmb_ = site ? site_.amb : NAN;
    envRh_ = site ? site_.rh : NAN;
    usedSite = usedSite || isNum(envAmb_);
  }
  if (sens_.globe) {
    envGlobe_ = ownGlobeFresh ? globe_ : NAN;
  } else {
    envGlobe_ = site ? site_.globe : NAN;
    usedSite = usedSite || isNum(envGlobe_);
  }
  hi_ = heatIndexC(envAmb_, envRh_);
  if (!isNum(hi_) && !sens_.amb && site) hi_ = site_.hi;
  // The ball is smaller than the 150 mm WBGT globe: convert (ISO 7726) before WBGT.
  // Telemetry "globe" stays the raw ball reading.
  globeStd_ = globeStdFromSmallC(envGlobe_, envAmb_);
  wbgt_ = wbgtOutdoorC(envAmb_, envRh_, globeStd_);
  // The ball needs ~10-15 min to warm from indoor temperature: WBGT reads low
  // ("settling") for GLOBE_SETTLE_MS after boot or after the own globe reconnects.
  if (sens_.globe) {
    if (ownGlobeFresh && !globeWasFresh_) globeSettleStart_ = now;  // first value after boot / reconnect
    globeWasFresh_ = ownGlobeFresh;
  }
  const bool settlingNow = sens_.globe && ownGlobeFresh && now - globeSettleStart_ < GLOBE_SETTLE_MS;
  if (settlingNow != wbgtSettling_) {
    wbgtSettling_ = settlingNow;
    log(settlingNow ? "wbgt settling: globe warming up (15 min), wbgt may read low" : "wbgt settled");
  }
  if (isNum(wbgt_)) {
    wbgtSrc_ = usedSite ? "site" : "local";
  } else if (site && isNum(site_.wbgt) && (!sens_.amb || !sens_.globe)) {
    wbgt_ = site_.wbgt;
    wbgtSrc_ = "site";
  } else {
    wbgtSrc_ = "none";
  }
  wbgtFromSite_ = isNum(wbgt_) && wbgtSrc_[0] == 's';
}

void ArmbandApp::tick(uint32_t now) {
  const bool removed = wear_.removed();
  const bool hrOk = sens_.ppg && !removed && ppg_.ok();
  const float hr = ppg_.hr();
  if (hrOk) {
    minuteSum_ += hr;
    ++minuteN_;
    lastTrustedHr_ = hr;
    lastTrustedMs_ = now;
    haveTrusted_ = true;
  }
  bool minuteDone = false;
  if (now - lastEctMs_ >= ECTEMP_STEP_MS) {
    lastEctMs_ += ECTEMP_STEP_MS;
    minuteDone = true;
    stepCore(now);
  }
  const bool stale = now - lastObsMs_ > CORE_STALE_MS;
  if (stale != coreStale_) {
    coreStale_ = stale;
#if CORE_EST_MODE == 1
    log(stale ? "core stale: no trusted-HR observation for 10 min (core follows the heat-balance model)"
              : "core observed again");
#else
    log(stale ? "core stale: no ECTemp observation for 10 min (core is a prior, core_var grows)"
              : "core observed again");
#endif
  }

  fuseEnv(now);
  if (isNum(wbgt_)) {
    wbgtMinSum_ += wbgt_;
    ++wbgtMinN_;
  }
  const int cls = workClassNow();
  if (cls >= 0) {
    clsMinSum_ += (float)cls;
    ++clsMinN_;
  }
  if (minuteDone) updateLegalWbgt(now);

  // Work level from the IMU. While the band is off (lying on a table) keep the
  // last level seen on the arm: the worker is probably still working.
  if (!wear_.removed()) {
    actKnown_ = sens_.imu && motion_.valid();
    actLvl_ = motion_.level();
  }
  if (work_ != WorkOverride::Auto) {
    actKnown_ = true;
    actLvl_ = work_ == WorkOverride::Light ? ActLevel::Light
                                           : (work_ == WorkOverride::Moderate ? ActLevel::Moderate : ActLevel::Heavy);
  }
  // Demo: the virtual worker follows this second's work level, air and scenarios.
  if (demoOn_) vw_.step(vwInputs(), (float)LOGIC_PERIOD_MS / 1000.0f);

  const float skin = skinNow(now);
  const int stillSecs = (sens_.imu && !imuStale_) ? motion_.stillSeconds() : -1;
  wear_.update(now, sens_.ppg, ppg_.offSkin(), skin, envAmb_, motion_.resting(), stillSecs);
  if (wear_.takeRemoved()) {
    vibe_.stop();
    ack_.reset();  // an OK belongs to one wearing session; no "Button: OK" for a stopped alarm
    sendSimpleEvent("removed", nullptr);
  }
  if (wear_.takeWorn()) {
    ack_.reset();  // a new wearing session: an OK given while off the arm mutes nothing
    motion_.resetRest();
    motion_.resetFall();  // a drop + impact while the band was handled must not complete later
    sf_.resetTask();
    armMotion_.reset();
    wornAtMs_ = now;
    haveWornAt_ = true;
    sendSimpleEvent("worn", nullptr);
#if CORE_EST_MODE == 1
    // Re-worn (review FW-REMOVED-CORE): while off the arm the core was predicted from
    // the held work level and an off-arm WBGT, with no HR. Widen it to the prior and
    // keep the core reason below danger until the first accepted HR minute (caution /
    // warning on core + SD stay).
    kal_.widen(CEST_P0_SD * CEST_P0_SD);
    kalUp_.widen(CEST_P0_SD * CEST_P0_SD);
    holdMin_ = 0;
    if (coreHaveData_ && !coreDangerHold_) {
      coreDangerHold_ = true;
      log("core danger held: band put back on, waiting for the first trusted-HR minute");
    }
#endif
  }
  const bool nowRemoved = wear_.removed();
  const bool rs = motion_.takeRestStart();
  const bool re = motion_.takeRestEnd();
  // Fall candidates are handled per IMU sample (fallSample); the gate is kept current here too.
  fallGated_ = now - bootMs_ < FALL_GATE_AFTER_BOOT_MS || (haveWornAt_ && now - wornAtMs_ < FALL_GATE_AFTER_WORN_MS);
  if (!nowRemoved) {
    if (rs) sendSimpleEvent("rest_start", nullptr);
    if (re) sendSimpleEvent("rest_end", nullptr);
  }

  // Demo: the virtual worker's HR stands in for a missing PPG (PSI + risk only; the core
  // estimator is never fed virtual HR, so it is clean when demo ends).
  const bool vHr = demoOn_ && !nowRemoved && (demoSim() & DEMO_SIM_HR);
  float hrPsi = NAN;
  if (hrOk)
    hrPsi = hr;
  else if (vHr)
    hrPsi = vw_.hr();
  else if (haveTrusted_ && now - lastTrustedMs_ <= HR_TRUST_HOLD_MS)
    hrPsi = lastTrustedHr_;
  psi_ = nowRemoved ? NAN : psiMoran(coreEst(), hrPsi, PSI_TC0, hrRest_);
  wbgtLim_ = wbgtLimitC(actKnown_ ? actLvl_ : ActLevel::Moderate);

  // Per-second inputs of the next core step and of the workload rule.
  if (actKnown_) {
    metMinSum_ += metabolicWm2(actLvl_);
    ++metMinN_;
    lastActMs_ = now;
  }
  if (isNum(wbgt_)) {
    wbgtCoreSum_ += wbgt_;
    ++wbgtCoreN_;
    if (wbgtFromSite_) ++siteMinN_;
  }
  if (cooling_) ++coolMinN_;
#if CORE_EST_MODE == 1
  // No trusted HR and no work level for CORE_STALE_MS, or none yet since boot:
  // nothing about this body is measured, so core is null (never a number built
  // from defaults alone). The variance is widened to the prior so the estimate
  // re-converges when data return.
  const bool nullNow =
      !coreHaveData_ || (now - lastObsMs_ > CORE_STALE_MS && now - lastActMs_ > CORE_STALE_MS);
  if (nullNow != coreNull_) {
    coreNull_ = nullNow;
    if (nullNow) {
      kal_.widen(CEST_P0_SD * CEST_P0_SD);
      kalUp_.widen(CEST_P0_SD * CEST_P0_SD);
    }
    log(nullNow ? "core null: no trusted HR and no work level for 10 min (core, core_var, psi null)"
                : (coreShown_ ? "core estimate back"
                              : (coreStartHr_ ? "core estimate starts: first trusted-HR minute"
                                              : "core estimate starts: 10 min of work level without trusted HR "
                                                "(heat-balance model only, wide SD)")));
    if (!nullNow) coreShown_ = true;
    psi_ = nowRemoved ? NAN : psiMoran(coreEst(), hrPsi, PSI_TC0, hrRest_);
  }
#endif

  // Sun exposure (light sensor): hot-sun minutes since the last shade break -> reason "sun".
  float mv = NAN;
  if (sens_.light) {
    if (!nowRemoved && !hal_.light->read(mv)) mv = NAN;
    sun_.update(mv, nowRemoved, hi_, actKnown_, actLvl_, now);
    sunEvents();
  }
  calTick(now, hrOk, hr, mv, nowRemoved);  // pose class + tilt, rest_hr / shade / sun captures

  RiskInputs in;
  in.psi = psi_;
  in.core = coreEst();
  in.coreVar = coreEstVar();
#if CORE_EST_MODE == 1
  in.coreDanger = coreDangerEst();
  in.coreDangerHold = coreDangerHold_ && !demoOn_;
  {
    // log edge: core danger raised by the g >= 1 twin only (the shown core is below the line)
    const bool twinOnly = !coreDangerHold_ && in.coreDanger >= RISK_CORE_DANGER && !(in.core >= RISK_CORE_DANGER);
    if (twinOnly != coreTwinDanger_) {
      coreTwinDanger_ = twinOnly;
      if (twinOnly) {
        char t[120];
        snprintf(t, sizeof(t), "core danger on the g>=1 twin: core %.2f, twin %.2f (g %.2f, SD %.2f, %u hot HR min)",
                 (double)kal_.ct(), (double)kalUp_.ct(), (double)kal_.heatGain(),
                 (double)sqrtf(kal_.heatGainVar()), (unsigned)kal_.hotHrMinutes());
        log(t);
      }
    }
  }
#endif
  in.workload = wlOver_;
  in.sun = sens_.light ? sun_.level() : 0;
  in.hrTrusted = hrOk ? hr : (vHr ? vw_.hr() : NAN);
  in.wbgt = wbgt_;
  in.wbgtLim = wbgtLim_;
  in.hi = hi_;
  in.skin = skinOut(now);
  in.actKnown = actKnown_;
  in.act = actLvl_;
  in.removed = nowRemoved;
  in.age = age_;
  risk_.update(in, now);

  Risk prev, cur;
  if (risk_.takeChange(prev, cur)) {
    char p[12], c[12], why[48], detail[96];
    fmtNum(p, sizeof(p), psi_, 1);
    fmtNum(c, sizeof(c), coreEst(), 2);
    whyToText(risk_.why(), why, sizeof(why));
    snprintf(detail, sizeof(detail), "psi %s core %s why %s", p, c, why[0] ? why : "-");
    EventMsg e;
    e.ev = "risk_change";
    e.hasRisk = true;
    e.risk = cur;
    e.prev = prev;
    e.detail = detail;
    sendEvent(e);
  }

  const bool slow = cooling_ || wear_.state() == WearState::Resting;
  const VibePattern decided = alert_.update(risk_.level(), nowRemoved, slow, now);
  // The wearer's OK (alarm_ack.h): the same or a lower level stays quiet for
  // ACK_REALERT_MS; then a muted repeat sounds again if the risk is still there.
  bool muted = false;
  const VibePattern vp = ack_.risk(risk_.level(), nowRemoved, decided, now, muted);
  if (muted) {
    char t[64];
    snprintf(t, sizeof(t), "alert %s muted: wearer OK'd %s", vibePatternName(decided),
             vibePatternName(ack_.riskAck()));
    log(t);
  }
  if (vp != VibePattern::None) playPattern(vp, now, AlarmSrc::Risk);
}

// While the band is off the arm there is no trusted value for this body: core and
// core_var are null, as hr and psi (DATA-CONTRACT; review FW-REMOVED-CORE). The filter
// keeps running (the held work level) and is widened when the band is put back on.
float ArmbandApp::coreEst() const {
  if (wear_.removed()) return NAN;
  if (demoOn_) return vw_.core();  // demo: the virtual worker's core (telemetry demo.sim lists "core")
#if CORE_EST_MODE == 1
  return coreNull_ ? NAN : kal_.ct();
#else
  return ect_.ct();
#endif
}

float ArmbandApp::coreEstVar() const {
  if (wear_.removed()) return NAN;
  if (demoOn_) return DEMO_CORE_VAR;
#if CORE_EST_MODE == 1
  return coreNull_ ? NAN : kal_.var();
#else
  return ect_.var();
#endif
}

float ArmbandApp::coreDangerEst() const {
  if (demoOn_) return wear_.removed() ? NAN : vw_.core();
#if CORE_EST_MODE == 1
  if (wear_.removed() || coreNull_) return NAN;
  const float c = kal_.ct();
  if (kal_.heatGainEstablished()) return c;
  const float u = kalUp_.ct();
  return u > c ? u : c;
#else
  return NAN;
#endif
}

// One minute of core estimation (both estimators run; CORE_EST_MODE picks the
// one that is sent and used), then the workload rule.
void ArmbandApp::stepCore(uint32_t now) {
  // Trusted HR comes mostly from short pauses in work: a minute with fewer than
  // ECT_MIN_TRUSTED_S trusted seconds is no observation, 3-14 s get less weight.
  const bool obs = minuteN_ >= ECT_MIN_TRUSTED_S;
  const float hrMean = obs ? minuteSum_ / minuteN_ : NAN;
  const float rScale = minuteN_ ? (float)ECT_FULL_TRUSTED_S / (float)minuteN_ : 1.0f;
  ect_.step(hrMean, rScale);
  const float metMin = metMinN_ ? metMinSum_ / metMinN_ : NAN;
  const float wbgtMin = wbgtCoreN_ ? wbgtCoreSum_ / wbgtCoreN_ : NAN;
  // The start state is unknown (review FW-BOOT). Booting into work or heat (a reboot can
  // happen mid-shift on a hot worker): a wide core SD, so the first HR minutes set the core
  // and core + SD warns until they come. Booting at rest or light work at or below the REL:
  // the normal prior (CEST_P0_SD), so a resting worker's HR level does not move the core
  // (a wide start let an older worker's HR offset lift the core by up to 1 C at rest).
  if (!coreHaveData_ && !bootWide_ && isNum(metMin)) {
    bootWide_ = true;
    if (metMin > CEST_MET_LIGHT + 1.0f || (isNum(wbgtMin) && wbgtMin > nioshRelC(metMin))) {
      kal_.widen(CEST_P0_BOOT_SD * CEST_P0_BOOT_SD);
      kalUp_.widen(CEST_P0_BOOT_SD * CEST_P0_BOOT_SD);
      char t[96];
      snprintf(t, sizeof(t), "core start: work or heat at the first minute, start SD %.1f C", (double)CEST_P0_BOOT_SD);
      log(t);
    }
  }
  CoreMinute cm;
  cm.metWm2 = metMin;  // NAN: no work level all minute (no IMU, no hub "work") -> HR-only step
  cm.wbgt = wbgtMin;
  cm.wbgtSite = siteMinN_ > 0;
  cm.cooling = coolMinN_ > 0;
  cm.hrMean = hrMean;
  cm.nTrusted = minuteN_;
  kal_.step(cm);
  kalUp_.step(cm);
  if (kal_.lastObserved()) {
    if (!coreHaveData_) coreStartHr_ = true;
    coreHaveData_ = true;  // the first accepted HR minute
    if (coreDangerHold_) {
      coreDangerHold_ = false;
      log("core danger released: first trusted-HR minute after the band was put back on");
    }
  } else if (coreDangerHold_ && !wear_.removed() && ++holdMin_ >= CEST_BOOT_NO_HR_MIN) {
    // no accepted HR for as long as after boot: the heat-balance model alone decides again
    coreDangerHold_ = false;
    log("core danger released: 10 min worn without a trusted-HR minute (heat-balance model only)");
  } else if (isNum(metMin) && !coreHaveData_) {
    if (bootWorkMin_ < 0xFFFF) ++bootWorkMin_;
    if (bootWorkMin_ >= CEST_BOOT_NO_HR_MIN) coreHaveData_ = true;  // model only, wide SD
  }
#if CORE_EST_MODE == 1
  if (kal_.lastObserved()) lastObsMs_ = now;
#else
  if (obs) lastObsMs_ = now;
#endif
  minuteSum_ = 0;
  minuteN_ = 0;
  metMinSum_ = wbgtCoreSum_ = 0;
  metMinN_ = wbgtCoreN_ = siteMinN_ = coolMinN_ = 0;
  updateWorkload(metMin, wbgtMin);
}

// NIOSH (2016, Pub. 2016-106) workload rule: the 1-h time-weighted WBGT
// above the REL for the 1-h time-weighted metabolic rate = heat stress above
// the recommended limit -> risk reason "wbgt" at least warning. Independent of
// HR and of the core model. Unknown metabolic rate = moderate (as the Thai limit).
void ArmbandApp::updateWorkload(float metMin, float wbgtMin) {
  wlMet_[wlHead_] = isNum(metMin) ? metMin : CEST_MET_MODERATE;
  wlW_[wlHead_] = wbgtMin;
  wlHead_ = (wlHead_ + 1) % RISK_WL_WINDOW_MIN;
  if (wlCount_ < RISK_WL_WINDOW_MIN) ++wlCount_;
  float sw = 0, sm = 0;
  int n = 0;
  for (int i = 0; i < wlCount_; ++i) {
    if (!isNum(wlW_[i])) continue;
    sw += wlW_[i];
    sm += wlMet_[i];
    ++n;
  }
  const bool prev = wlOver_;
  if (n >= RISK_WL_MIN_MIN) {
    wlTwaW_ = sw / n;
    const float m = sm / n;
    wlLim_ = RISK_WL_USE_RAL ? nioshRalC(m) : nioshRelC(m);
    wlOver_ = wlTwaW_ > wlLim_;
  } else {
    wlTwaW_ = wlLim_ = NAN;
    wlOver_ = false;
  }
  if (RISK_WORKLOAD_RULE && wlOver_ != prev) {
    char msg[112];
    snprintf(msg, sizeof(msg), "workload: 1-h WBGT %.1f C %s the NIOSH %s %.1f C", (double)wlTwaW_,
             wlOver_ ? "exceeds" : "is back under", RISK_WL_USE_RAL ? "RAL" : "REL", (double)wlLim_);
    log(msg);
  }
}

int ArmbandApp::workClassNow() const {
  if (work_ != WorkOverride::Auto)
    return work_ == WorkOverride::Light ? 0 : (work_ == WorkOverride::Moderate ? 1 : 2);
  if (!actKnown_) return -1;
  return actLvl_ == ActLevel::Heavy ? 2 : (actLvl_ == ActLevel::Moderate ? 1 : 0);
}

// Thai Ministerial Regulation 2016 (art. 1): the heat level is the WBGT averaged
// over the 2 hours of normal work with the highest WBGT. The per-second "wbgt"
// risk reason compares the instantaneous value (early warning); this keeps a
// rolling 2-h mean of 1-min means and logs when it exceeds the limit of the
// work class over the same 2 h (hub profile "work", else the mean act_lvl,
// rest counted as light; ENMO -> kcal/h is [est]; unknown -> moderate).
void ArmbandApp::updateLegalWbgt(uint32_t now) {
  (void)now;
  wbgt2h_[wbgt2hHead_] = wbgtMinN_ ? wbgtMinSum_ / wbgtMinN_ : NAN;
  cls2h_[wbgt2hHead_] = clsMinN_ ? clsMinSum_ / clsMinN_ : NAN;
  wbgt2hHead_ = (wbgt2hHead_ + 1) % WBGT_LEGAL_WINDOW_MIN;
  if (wbgt2hCount_ < WBGT_LEGAL_WINDOW_MIN) ++wbgt2hCount_;
  wbgtMinSum_ = clsMinSum_ = 0;
  wbgtMinN_ = clsMinN_ = 0;
  float sum = 0, csum = 0;
  int n = 0, cn = 0;
  for (int i = 0; i < wbgt2hCount_; ++i) {
    if (isNum(wbgt2h_[i])) {
      sum += wbgt2h_[i];
      ++n;
    }
    if (isNum(cls2h_[i])) {
      csum += cls2h_[i];
      ++cn;
    }
  }
  wbgt2hMean_ = (n * 10 >= WBGT_LEGAL_WINDOW_MIN * 9) ? sum / n : NAN;  // >= 90 % of 2 h with data
  const float c = cn ? csum / cn : 1.0f;
  const ActLevel cls = c >= 1.5f ? ActLevel::Heavy : (c >= 0.5f ? ActLevel::Moderate : ActLevel::Light);
  const float lim = wbgtLimitC(cls);
  const bool exceeded = isNum(wbgt2hMean_) && wbgt2hMean_ > lim;
  if (exceeded != legalExceeded_) {
    legalExceeded_ = exceeded;
    char msg[112];
    snprintf(msg, sizeof(msg), "legal wbgt: 2-h mean %.1f C %s the %.0f C limit (%s work)", (double)wbgt2hMean_,
             exceeded ? "exceeds" : "is back under", (double)lim, actLevelName(cls));
    log(msg);
  }
}

// sun_break: hot-sun minutes reached the warning limit (go to the shade).
// sun_reset: SUN_RESET_SHADE_MIN shade minutes in a row cleared them (a break).
void ArmbandApp::sunEvents() {
  int m;
  if (sun_.takeBreak(m)) {
    char hi[12], d[64];
    fmtNum(hi, sizeof(hi), sun_.lastHi(), 1);
    snprintf(d, sizeof(d), "sun %d min hi %s %s", m, hi,
             actKnown_ ? actLevelName(actLvl_) : "unknown");
    sendSimpleEvent("sun_break", d);
    log(d);
  }
  if (sun_.takeReset(m)) {
    char d[64];
    snprintf(d, sizeof(d), "shade %d min after sun %d min", SUN_RESET_SHADE_MIN, m);
    sendSimpleEvent("sun_reset", d);
  }
}

void ArmbandApp::playPattern(VibePattern p, uint32_t now, AlarmSrc src) {
  if (p == VibePattern::None) return;
  vibe_.start(p, now);
  if (hal_.vibrator || (hal_.buzzer && BUZZER_RISK_ALERTS)) {
    sendSimpleEvent("vibrate", vibePatternName(p));
    ack_.played(p, src, now);  // it sounds: a click OKs it
  }
}

// Short click in fall state none (FallFlow::takeClick; check / countdown / help keep
// their own button rules). An alarm sounding, or ended < ACK_CLICK_WINDOW_MS ago:
// motor + buzzer off at once (driveOutputs in this loop pass), event "alarm_ack".
// No alarm: nothing, no event.
void ArmbandApp::onClick(uint32_t now) {
  VibePattern p = VibePattern::None;
  if (!ack_.click(now, p)) return;
  vibe_.stop();
  sendSimpleEvent("alarm_ack", vibePatternName(p));
  flash(now, "ALARM OK", "Alarm stopped");
}

void ArmbandApp::flash(uint32_t now, const char* big, const char* sub) {
  snprintf(flash_, sizeof(flash_), "%s", big);
  snprintf(flashSub_, sizeof(flashSub_), "%s", sub);
  flashOn_ = true;
  flashAt_ = now;
  lastPageMs_ = now - DISPLAY_PERIOD_MS;  // show it on this loop pass
}

// One IMU sample into the fall flow. Putting the band on looks like a fall (drop,
// impact, stillness): candidates are ignored for FALL_GATE_AFTER_BOOT_MS after boot,
// FALL_GATE_AFTER_WORN_MS after "worn", and while the band is off the arm.
void ArmbandApp::fallSample(uint32_t now, const hal::ImuSample& s) {
  fallGated_ = now - bootMs_ < FALL_GATE_AFTER_BOOT_MS || (haveWornAt_ && now - wornAtMs_ < FALL_GATE_AFTER_WORN_MS);
  const bool removed = wear_.removed();
  const bool rule = motion_.takeFall();
  if (rule && !removed && fallGated_) log("fall ignored: band just booted or put on (fall gate)");
  fall_.pushSample(now, s.ax, s.ay, s.az, rule, fallGated_ || removed);
}

// FallFlow edges -> CONTRACT events (fall, fall_cancel, help, help_clear) + tree log.
void ArmbandApp::fallEvents() {
  FallTreeResult r;
  if (fall_.takeTreeVerdict(r)) {
    char t[128];
    snprintf(t, sizeof(t), "fall tree: %s peak %.2f g min %.2f drop %.2f std %.3f post %.3f turn %.0f deg",
             r.isFall ? "FALL" : "not a fall", (double)r.features[0], (double)r.features[1], (double)r.features[2],
             (double)r.features[3], (double)r.features[4], (double)r.features[5]);
    log(t);
  }
  FallSrc src;
  FallBy by;
  if (fall_.takeCandidate(src)) {
    sendSimpleEvent("fall", fallSrcName(src));
    calFallHint();  // "# fall pose lie tilt 84" (report only: the flow does not use it)
  }
  // A flow that ends drops the threshold rule's half-done impact too (the flow
  // already resets the tree): the rule can fire up to ~8 s after the impact, so
  // without this the same fall would start a second flow right after "I'm OK".
  // Called in the same loop pass as the cancel (no IMU sample in between).
  if (fall_.takeCancelled(by)) {
    motion_.resetFall();
    sendSimpleEvent("fall_cancel", fallByName(by));
    if (by == FallBy::Button) flash(hal_.clock->millis(), "I'M OK", "Fall cancelled");
    else if (by == FallBy::Hub) flash(hal_.clock->millis(), "CANCEL", "Cancelled by hub");
  }
  if (fall_.takeHelp(src)) sendSimpleEvent("help", fallSrcName(src));
  if (fall_.takeHelpCleared(by)) {
    motion_.resetFall();
    sendSimpleEvent("help_clear", fallByName(by));
    flash(hal_.clock->millis(), "CLEARED", by == FallBy::Hub ? "Cleared by hub" : "Help cleared");
  }
}

// Motor = risk pattern OR fall-flow pulses. Buzzer = fall-flow beeps (their own
// tones), else the risk pattern at BUZZER_FREQ_HZ (BUZZER_RISK_ALERTS).
void ArmbandApp::driveOutputs(uint32_t now) {
  const bool vibe = vibe_.update(now);
  const bool cue = cue_.on(now);  // calibration start / ok / fail pulses
  const bool motor = vibe || fall_.vibeOn(now) || cue;
  if (motor != motorOn_) {
    motorOn_ = motor;
    if (hal_.vibrator) hal_.vibrator->set(motor);
  }
  uint16_t hz = 0;
  if (fall_.buzzerOn(now))
    hz = fall_.buzzerHz();
  else if (cue)
    hz = cue_.hz();
  else if (vibe && BUZZER_RISK_ALERTS)
    hz = (uint16_t)BUZZER_FREQ_HZ;
  if (hz != buzHz_) {
    buzHz_ = hz;
    if (hal_.buzzer) hal_.buzzer->setTone(hz);
  }
}

// ---- demo mode ------------------------------------------------------------------
uint8_t ArmbandApp::demoSim() const {
  if (!demoOn_) return 0;
  uint8_t b = DEMO_SIM_CORE;
  if (!sens_.ppg) b |= DEMO_SIM_HR;
  if (!sens_.skin) b |= DEMO_SIM_SKIN;
  return b;
}

int ArmbandApp::demoLeftS(uint32_t now) const {
  if (!demoOn_) return 0;
  const int32_t ms = (int32_t)(demoUntilMs_ - now);
  return ms <= 0 ? 0 : (int)((ms + 999) / 1000);
}

bool ArmbandApp::hasScenario(DemoScn s) const {
  for (int i = 0; i < nScn_; ++i)
    if (scn_[i] == s) return true;
  return false;
}

VwInputs ArmbandApp::vwInputs() const {
  VwInputs in;
  in.work = actKnown_ ? actLvl_ : ActLevel::Rest;
  in.amb = envAmb_;
  in.rh = envRh_;
  in.wbgt = wbgt_;
  in.hrRest = hrRest_;
  in.age = age_;
  in.cooling = cooling_;
  in.fever = hasScenario(DemoScn::Fever);
  in.dehydrated = hasScenario(DemoScn::Dehydrated);
  in.heatstroke = hasScenario(DemoScn::Heatstroke);
  return in;
}

void ArmbandApp::demoStart(uint32_t now, int ttlS) {
  if (ttlS < DEMO_TTL_MIN_S || ttlS > DEMO_TTL_MAX_S) ttlS = DEMO_TTL_DEFAULT_S;
  if (!demoOn_) {
    demoOn_ = true;
    nScn_ = 0;
    vw_.reset(vwInputs());  // steady state of the current work level and air, no scenario
  }
  demoUntilMs_ = now + (uint32_t)ttlS * 1000u;  // "on" again while on = new ttl, scenarios kept
  char d[24];
  snprintf(d, sizeof(d), "on %d s", ttlS);
  sendSimpleEvent("demo", d);
}

// why = "off hub" | "off timeout". The simulated risk must not outlive the demo: the
// risk engine and alert policy restart from the real data (risk_change to ok, detail
// "demo off", when the level was above ok).
void ArmbandApp::demoStop(uint32_t now, const char* why) {
  (void)now;
  nScn_ = 0;
  if (!demoOn_) {
    log("demo already off");
    return;
  }
  demoOn_ = false;
  sendSimpleEvent("demo", why);
  const Risk prev = risk_.level();
  risk_.reset();
  alert_.reset();
  vibe_.stop();
  ack_.reset();  // an OK given to a simulated alarm must not mute a real one
  psi_ = NAN;  // recomputed from real data at the next tick
  if (prev != Risk::Ok) {
    EventMsg e;
    e.ev = "risk_change";
    e.hasRisk = true;
    e.risk = Risk::Ok;
    e.prev = prev;
    e.detail = "demo off";
    sendEvent(e);
  }
}

void ArmbandApp::addScenario(uint32_t now, DemoScn s) {
  if (!demoOn_) demoStart(now, DEMO_TTL_DEFAULT_S);
  if (s == DemoScn::Clear)
    nScn_ = 0;
  else if (!hasScenario(s) && nScn_ < DEMO_SCN_MAX)
    scn_[nScn_++] = s;
  sendSimpleEvent("scn", demoScnName(s));
}

// ---- OLED page (16 x 8 characters) -----------------------------------------------
namespace {
void rowf(char* dst, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(dst, 17, fmt, ap);
  va_end(ap);
}
const char* riskUpper(Risk r) {
  switch (r) {
    case Risk::Caution: return "CAUTION";
    case Risk::Warning: return "WARNING";
    case Risk::Danger: return "DANGER";
    default: return "OK";
  }
}
const char* scnShort(DemoScn s) {
  switch (s) {
    case DemoScn::Fever: return "FEV";
    case DemoScn::Dehydrated: return "DEH";
    case DemoScn::Heatstroke: return "HEAT";
    default: return "";
  }
}
}  // namespace

// Normal page: dev + risk, core, HR (SIM = from the virtual worker), PSI + work, DEMO
// time left + scenarios. Fall flow: big "FALL?" / "OK?" / "HELP!" with seconds, what to
// do, and dev + risk at the bottom.
void ArmbandApp::composePage(uint32_t now) {
  for (int r = 0; r < kRows; ++r) {
    page_[r][0] = 0;
    pageBig_[r] = false;
  }
  char head[17];
  rowf(head, "%-8.8s %7s", devId_, riskUpper(risk_.level()));
  char demo[17] = "";
  if (demoOn_) {
    const int left = demoLeftS(now);
    rowf(demo, "DEMO %3d:%02d", left / 60, left % 60);
  }
  const FallState fs = fall_.state();
  if (fs != FallState::None) {
    flashOn_ = false;
    const int left = fall_.leftS(now);
    pageBig_[0] = true;
    if (fs == FallState::Check) {
      rowf(page_[0], "FALL?%3d", left < 0 ? 0 : left);
      rowf(page_[2], "Stay still if");
      rowf(page_[3], "you need help.");
      rowf(page_[4], "Button: cancel");
    } else if (fs == FallState::Countdown) {
      rowf(page_[0], "OK?%5d", left < 0 ? 0 : left);
      rowf(page_[2], "Are you OK?");
      rowf(page_[3], "Press button");
      rowf(page_[4], "to cancel.");
    } else {
      rowf(page_[0], "HELP!");
      rowf(page_[2], fall_.src() == FallSrc::Button ? "SOS: 2 clicks" : "Help alert sent");
      rowf(page_[3], "Press button");
      rowf(page_[4], "to clear.");
    }
    rowf(page_[6], "%s", demo);
    rowf(page_[7], "%s", head);
    return;
  }
  if (calPage(now)) {  // calibration capture / wizard (armband_calib.cpp)
    rowf(page_[7], "%s", head);
    return;
  }
  if (flashOn_ && (int32_t)(now - flashAt_) < (int32_t)DISPLAY_FLASH_MS) {  // banner after a button action
    pageBig_[0] = true;
    rowf(page_[0], "%s", flash_);
    rowf(page_[3], "%s", flashSub_);
    rowf(page_[6], "%s", demo);
    rowf(page_[7], "%s", head);
    return;
  }
  flashOn_ = false;
  const uint8_t sim = demoSim();
  const bool removed = wear_.removed();
  rowf(page_[0], "%s", head);
  // Normal page = the sensors this band really has (air DHT20, IMU, light); body values when fitted or SIM.
  if (ack_.clickable(now))
    rowf(page_[1], "Button: OK");  // an alarm sounds: a click OKs it
  else if (isNum(amb_))
    rowf(page_[1], "Air %4.1fC %3.0f%%", (double)amb_, isNum(rh_) ? (double)rh_ : 0.0);
  else
    rowf(page_[1], "Air --.-C  --%%");
  if (isNum(hi_))
    rowf(page_[2], "Heat idx %5.1fC", (double)hi_);
  else
    rowf(page_[2], "Heat idx  --.-C");
  rowf(page_[3], "Act %-8s", actKnown_ && !removed ? actLevelName(actLvl_) : "--");
  const char* tag = actTag();  // work task or calibrated posture at the row end: "Act heavy    HAM"
  if (tag) rowf(page_[3], "Act %-8.8s %3.3s", actKnown_ && !removed ? actLevelName(actLvl_) : "--",
                tag);
  if (sens_.light && !removed) {
    if (sun_.level() >= 2)
      rowf(page_[4], "SHADE %d MIN NOW", SUN_RESET_SHADE_MIN);
    else
      rowf(page_[4], "Sun %3d/%d min", sun_.minutes(), sun_.warnMin());
  }
  const float c = coreEst();
  float hr = NAN;
  if (sens_.ppg && !removed && ppg_.ok())
    hr = ppg_.hr();
  else if ((sim & DEMO_SIM_HR) && !removed)
    hr = vw_.hr();
  char hrs[5], cs[6];
  if (isNum(hr)) snprintf(hrs, sizeof(hrs), "%3.0f", (double)hr); else snprintf(hrs, sizeof(hrs), "---");
  if (isNum(c)) snprintf(cs, sizeof(cs), "%4.1f", (double)c); else snprintf(cs, sizeof(cs), "--.-");
  const float sk = skinOut(now);
  char sks[6];
  if (isNum(sk)) snprintf(sks, sizeof(sks), "%4.1f", (double)sk); else snprintf(sks, sizeof(sks), "--.-");
  rowf(page_[5], "Skin %sC%s", sks, (sim & DEMO_SIM_SKIN) ? " SIM" : "");          // thermistor / MAX30205
  rowf(page_[6], "HR %s C%s%s", hrs, cs, (sim & (DEMO_SIM_HR | DEMO_SIM_CORE)) ? " SIM" : "");
  if (demo[0]) rowf(page_[3], "Act %-6.6s %s", actKnown_ && !removed ? actLevelName(actLvl_) : "--", "DEMO");
  char sc[17] = "";
  size_t len = 0;
  for (int i = 0; i < nScn_; ++i) {
    const int w = snprintf(sc + len, sizeof(sc) - len, "%s%s", len ? " " : "", scnShort(scn_[i]));
    if (w < 0 || (size_t)w >= sizeof(sc) - len) break;
    len += (size_t)w;
  }
  rowf(page_[7], "%s", nScn_ > 0 ? sc : "1=OK 2=SOS");
}

// Writes at most ONE changed row per call (each row is a few ms of I2C), so the
// 25 Hz IMU read is never held up by a whole-screen redraw.
void ArmbandApp::flushDisplay() {
  for (int r = 0; r < kRows; ++r) {
    if (r > 0 && pageBig_[r - 1]) continue;  // covered by the big row above
    if (shownValid_[r] && shownBig_[r] == pageBig_[r] && strcmp(shown_[r], page_[r]) == 0) continue;
    if (pageBig_[r]) {
      hal_.display->printBig((uint8_t)r, page_[r]);
      if (r + 1 < kRows) {  // the lower half of the big glyphs now fills row r + 1
        shown_[r + 1][0] = '\x01';
        shown_[r + 1][1] = 0;
        shownBig_[r + 1] = false;
        shownValid_[r + 1] = true;
      }
    } else {
      hal_.display->print((uint8_t)r, page_[r]);
    }
    memcpy(shown_[r], page_[r], sizeof(shown_[r]));
    shownBig_[r] = pageBig_[r];
    shownValid_[r] = true;
    return;
  }
}

void ArmbandApp::onCommand(const char* line) {
  if (!started_) return;
  const uint32_t now = hal_.clock->millis();
  Command c;
  char msg[96];
  if (!parseCommand(line, c)) {
    snprintf(msg, sizeof(msg), "bad cmd%s%s: %s", c.name[0] ? " " : "", c.name, c.err ? c.err : "rejected");
    log(msg);
    return;
  }
  switch (c.type) {
    case CmdType::Vibrate:
      if (!c.patternValid) {
        log("bad vibrate pattern");
        return;
      }
      // The wearer OK'd a hub alarm < ACK_HUB_HOLDOFF_MS (danger: ACK_HUB_HOLDOFF_DANGER_MS)
      // ago: the same or a lower level stays quiet.
      if (!ack_.allowHub(c.pattern, now)) {
        snprintf(msg, sizeof(msg), "vibrate %s muted: wearer OK'd %s", vibePatternName(c.pattern),
                 vibePatternName(ack_.hubAck(now)));
        log(msg);
        return;
      }
      playPattern(c.pattern, now, AlarmSrc::Hub);
      return;
    case CmdType::Profile:
      if (c.hasHrRest && c.hrRest >= 30 && c.hrRest <= 120) {
        hrRest_ = c.hrRest;
        hrRestFromCal_ = false;  // the hub's value wins over a stored rest_hr until the next reboot
      }
      if (c.hasAge && c.age >= 10 && c.age <= 100) age_ = c.age;
      if (c.hasWork) work_ = c.work;
      kal_.setProfile(hrRest_, age_);
      kalUp_.setProfile(hrRest_, age_);
      snprintf(msg, sizeof(msg), "profile hr_rest=%.0f age=%.0f work=%s", (double)hrRest_, (double)age_,
               work_ == WorkOverride::Auto ? "auto"
                                           : actLevelName(work_ == WorkOverride::Light ? ActLevel::Light
                                                          : work_ == WorkOverride::Moderate ? ActLevel::Moderate
                                                                                            : ActLevel::Heavy));
      log(msg);
      return;
    case CmdType::Cooling:
      if (c.hasOn) cooling_ = c.on;
      snprintf(msg, sizeof(msg), "cooling %s", cooling_ ? "on" : "off");
      log(msg);
      return;
    case CmdType::Env:
      site_.have = true;
      site_.rxMs = now;
      site_.hasTs = c.hasTs;
      site_.ts = c.ts;
      site_.amb = c.amb;
      site_.rh = c.rh;
      site_.globe = c.globe;
      site_.wbgt = c.wbgt;
      site_.hi = c.hi;
      return;
    case CmdType::Ping:
      sendStatus(now);
      return;
    case CmdType::Demo:
      if (c.on)
        demoStart(now, c.hasTtl ? c.ttlS : DEMO_TTL_DEFAULT_S);
      else
        demoStop(now, "off hub");
      return;
    case CmdType::Scn:
      addScenario(now, c.scn);
      return;
    case CmdType::Calib:
      calCommand(c.cal, now);
      return;
    case CmdType::ImuRec:
      recCommand(c.on, c.hasTtl ? c.ttlS : 0, now);
      return;
    case CmdType::Pos:
      if (isfinite(c.posX)) posCommand(c.posX, c.posY, now);
      else posCommand(c.dist, 0.0f, now);
      return;
    case CmdType::Fall:
      if (c.fall == FallAction::Test) {
        if (!fall_.trigger(now, FallSrc::Demo)) log("fall test ignored: a fall check is already running");
      } else if (!fall_.hubCancel(now)) {
        log("fall cancel: nothing to cancel");
      }
      fallEvents();  // the event now, not on the next loop pass
      return;
    default:
      snprintf(msg, sizeof(msg), "unknown cmd %s", c.name);
      log(msg);
      return;
  }
}

MsgHeader ArmbandApp::header(uint32_t sequence) {
  MsgHeader h;
  h.dev = devId_;
  h.seq = sequence;
  h.tsync = hal_.clock->epochValid();
  h.ts = h.tsync ? hal_.clock->epochMs() : (uint64_t)hal_.clock->millis();
  return h;
}

void ArmbandApp::publish(const char* type, size_t len) {
  if (len == 0) {
    log("json overflow");
    return;
  }
  hal_.out->publish(type, buf_);
}

void ArmbandApp::log(const char* text) {
  if (hal_.out) hal_.out->log(text);
}

void ArmbandApp::sendEvent(const EventMsg& e) {
  const MsgHeader h = header(++seq_);
  publish("event", buildEvent(buf_, sizeof(buf_), h, e));
}

void ArmbandApp::sendSimpleEvent(const char* ev, const char* detail) {
  EventMsg e;
  e.ev = ev;
  e.detail = detail;
  sendEvent(e);
}

void ArmbandApp::fillVitals(ArmTelemetry& t, uint32_t now) {
  const bool removed = wear_.removed();
  if (sens_.ppg && !removed) {
    t.hr = ppg_.hr();
    t.hrQ = ppg_.quality();
    t.hrOk = ppg_.ok();
  } else if (!removed && (demoSim() & DEMO_SIM_HR)) {
    t.hr = vw_.hr();  // virtual worker (demo.sim lists "hr")
    t.hrQ = 1.0f;
    t.hrOk = true;
  }
  t.skin = removed ? NAN : skinOut(now);
}

void ArmbandApp::sendTelemetry(uint32_t now) {
  const bool removed = wear_.removed();
  ArmTelemetry t;
  fillVitals(t, now);
  t.core = coreEst();
  t.coreVar = coreEstVar();
  t.psi = psi_;
  if (!removed && sens_.imu) t.act = motion_.act();
  t.actLvlKnown = actKnown_ && !removed;
  t.actLvl = actLvl_;
  // Raw X/Y/Z for a live check of the accelerometer; sent while removed too (orientation on the table).
  if (accN_ > 0) {
    t.haveAcc = true;
    for (int i = 0; i < 3; ++i) t.acc[i] = accSum_[i] / (float)accN_;
  }
  accSum_[0] = accSum_[1] = accSum_[2] = 0;
  accN_ = 0;
  t.amb = envAmb_;
  t.rh = envRh_;
  t.hi = hi_;
  t.globe = envGlobe_;
  t.wbgt = wbgt_;
  t.wbgtSrc = wbgtSrc_;
  t.wbgtLim = wbgtLim_;
  if (sens_.light) {
    t.sunMin = sun_.minutes();
    t.sunLim = sun_.warnMin();
    if (!removed && sun_.haveLight()) {
      t.light = sun_.lightMv();
      t.sun = sun_.bright() ? 1 : 0;
    }
  }
  t.risk = risk_.level();
  t.why = risk_.why();
  t.state = wear_.state();
  t.cooling = cooling_;
  float v;
  if (hal_.power && hal_.power->batteryVolts(v)) t.batV = v;
  int r;
  if (hal_.power && hal_.power->rssi(r)) {
    t.haveRssi = true;
    t.rssi = r;
  }
  t.sensors = sens_;  // hardware present; simulated fields are listed in demo.sim
  if (demoOn_) {
    t.demo = true;
    t.demoLeftS = demoLeftS(now);
    t.demoSim = demoSim();
    t.nScn = nScn_;
    for (int i = 0; i < nScn_; ++i) t.scn[i] = scn_[i];
  }
  // Diagnostics are stateful. Keep their original 2 s cadence and IMU accumulator.
  t.check = sf_.check((sens_.ppg && !removed && ppg_.ok()) ? ppg_.hr() : NAN, removed ? NAN : skinNow(now),
                      sens_.amb ? envAmb_ : NAN);
  lastCheck_ = t.check;
  fillMotion(t, now);
  t.posMoving = posm_.moving(now);  // the distance stays on the band (privacy: no location)
  const MsgHeader h = header(++seq_);
  baseSeq_ = h.seq;
  vitalsPending_ = !demoOn_ && cfg_.telemetryPeriodMs > SKIN_PERIOD_MS;
  publish("telemetry", buildArmTelemetry(buf_, sizeof(buf_), h, t));
}

void ArmbandApp::fillMotion(ArmTelemetry& t, uint32_t now) {
  const bool removed = wear_.removed();
  t.fallSt = fallStateName(fall_.state());
  t.fallLeftS = fall_.leftS(now);
  // SafeFlow task + sensor check (safeflow_monitor.h): real sensor values only, never the demo worker.
  if (!removed && sens_.imu && !imuStale_) t.task = sf_.taskName();
  if (!removed && sens_.imu && !imuStale_ && !(t.check & safeflow::CHK_IMU_STUCK))
    t.armMotion = fall_.impactOnly() ? "impact" :
                  fall_.possible(now) ? "possible_fall" : armMotion_.label(pose_, now);
  if (fall_.active()) t.fallSource = fallSrcName(fall_.src());
  t.pose = poseName(pose());  // calibrated posture (calib.h), null when not calibrated / removed / no IMU
  const float tl = tilt();
  t.tilt = isNum(tl) ? (int)lroundf(tl) : -1;
  t.workTask = workTaskName(workTask());  // hammer / carry (work_task.h), null otherwise
}

void ArmbandApp::sendMotion(uint32_t now) {
  ArmTelemetry t;
  t.state = wear_.state();
  t.check = lastCheck_;
  fillMotion(t, now);
  if (motionN_) {
    t.haveAcc = true;
    for (int i = 0; i < 3; ++i) t.acc[i] = motionAcc_[i] / (float)motionN_;
  } else {
    t.armMotion = t.pose = t.task = t.workTask = nullptr;
    t.tilt = -1;
  }
  // Attach one extra live reading between full reports. The 1 Hz skin read,
  // 2 s diagnostic checks and alarm/dispatch logic all keep their own clocks.
  const bool vitals = vitalsPending_ && !demoOn_ && now - lastTelMs_ >= SKIN_PERIOD_MS;
  if (vitals) {
    fillVitals(t, now);
    vitalsPending_ = false;
  }
  t.posMoving = posm_.moving(now);
  // A dropped preview must not appear as lost telemetry or a lost alarm.
  const MsgHeader h = header(++motionSeq_);
  publish("motion", buildMotion(buf_, sizeof(buf_), h, baseSeq_, t, vitals));
}

void ArmbandApp::sendStatus(uint32_t now) {
  StatusMsg s;
  s.role = "armband";
  s.fw = cfg_.fw;
  s.uptimeS = (now - bootMs_) / 1000u;
  s.armband = true;
  s.sensors = sens_;
  float v;
  if (hal_.power && hal_.power->batteryVolts(v)) s.batV = v;
  int r;
  if (hal_.power && hal_.power->rssi(r)) {
    s.haveRssi = true;
    s.rssi = r;
  }
  s.ip = nullptr;  // hal.h has no IP getter (see docs/ALGORITHMS.md, known gaps)
  s.sim = cfg_.isSim;
  s.hasIo = true;
  s.io.vib = hal_.vibrator != nullptr;
  s.io.buzzer = hal_.buzzer != nullptr;
  s.io.button = hal_.button != nullptr;
  s.io.oled = hal_.display != nullptr;  // the main only passes a panel that answered on 0x3C
  s.hasCalib = true;  // names of the stored calibrations (calib.h)
  s.calib = cal_.has;
  const MsgHeader h = header(++seq_);
  publish("status", buildStatus(buf_, sizeof(buf_), h, s));
}

}  // namespace core
