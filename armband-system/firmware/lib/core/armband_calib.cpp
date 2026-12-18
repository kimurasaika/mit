// armband_calib.cpp - ArmbandApp's calibration: cmd "calib", the button wizard,
// posture (pose / tilt) and the rest_hr / shade / sun captures. The algorithms are in
// calib.h; this file wires them to the IMU, PPG, light sensor, store, button, motor,
// buzzer, OLED and the events. docs/ALGORITHMS.md section 17, docs/CALIBRATION.md.
//
// Who owns the button (no clash with the existing gestures):
//   short press = alarm OK / cancel, double click = SOS (fires on the 2nd click, so a
//   multi-click gesture would raise SOS), hold >= 3 s = clear help / cancel a check.
//   A hold in fall state "none" does nothing in the fall flow, so a hold of CAL_HOLD_MS
//   (6 s) that STARTED with no fall flow, no alarm sounding / just stopped, band worn and
//   an IMU, starts the wizard. A hold that started in "help" (clearing it) never counts.
//   During a capture or the wizard, a hold of CAL_ABORT_HOLD_MS (3 s) aborts it; a
//   double click still raises SOS, and any fall flow aborts the calibration.
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "armband_app.h"

#ifndef DISPLAY_PERIOD_MS
#define DISPLAY_PERIOD_MS 250UL  // as armband_app.cpp: OLED page period
#endif

namespace core {

namespace {
const char kCalKey[] = "cal";
const CalItem kWizSteps[CAL_POSES] = {CalItem::Stand, CalItem::Sit, CalItem::Lie};

// cues: count x on ms, off ms, tone (motor pulses with the tone)
void cueStart(CueRunner& c, uint32_t now) { c.start(now, 1, 150, 0, 2700); }
void cueReady(CueRunner& c, uint32_t now) { c.start(now, 2, 80, 120, 2000); }
void cueOk(CueRunner& c, uint32_t now) { c.start(now, 2, 100, 100, 3200); }
void cueDone(CueRunner& c, uint32_t now) { c.start(now, 3, 100, 100, 3200); }
void cueFail(CueRunner& c, uint32_t now) { c.start(now, 1, 600, 0, 700); }

float medianOf(const float* v, int n) {
  float s[64];
  if (n <= 0) return NAN;
  if (n > 64) n = 64;
  for (int i = 0; i < n; ++i) s[i] = v[i];
  for (int i = 1; i < n; ++i) {  // insertion sort: n <= 64
    const float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      --j;
    }
    s[j + 1] = x;
  }
  return (n & 1) ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

const char* bigName(CalItem it) {
  switch (it) {
    case CalItem::Stand: return "STAND";
    case CalItem::Sit: return "SIT";
    case CalItem::Lie: return "LIE";
    case CalItem::RestHr: return "REST";
    case CalItem::Shade: return "SHADE";
    case CalItem::Sun: return "SUN";
    default: return "CAL";
  }
}

void prow(char* dst, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(dst, 17, fmt, ap);
  va_end(ap);
}
}  // namespace

Pose ArmbandApp::pose() const {
  if (!sens_.imu || imuStale_ || wear_.removed() || !pose_.calibrated()) return Pose::None;
  const Pose p = pose_.pose();
  // walking with a box holds the upper arm like sitting with the hands on the thighs:
  // the work task's steps say the wearer is up (work_task.h)
  if (p == Pose::Sit && wt_.task() == WorkTask::Carry) return Pose::Stand;
  return p;
}

float ArmbandApp::tilt() const {
  if (!sens_.imu || imuStale_ || wear_.removed()) return NAN;
  return pose_.tiltDeg();
}

void ArmbandApp::calEvent(const char* detail) { sendSimpleEvent("calib", detail); }

void ArmbandApp::calBegin(uint32_t now) {
  (void)now;
  calJob_ = CalItem::None;
  wizOn_ = wizPrep_ = false;
  holdOn_ = holdOk_ = holdUsed_ = false;
  cue_.stop();
  pose_.reset();
  wt_.reset();
  workPrev_ = WorkTask::None;
  workLastMs_ = 0;
  recOn_ = false;
  cal_.clear();
  if (hal_.store) {
    uint8_t b[CAL_BLOB_BYTES + 8];
    const size_t n = hal_.store->load(kCalKey, b, sizeof(b));
    if (n > 0 && !calDecode(b, n, cal_)) {
      cal_.clear();
      log("calib: stored data invalid (other layout or damaged), ignored");
    }
  }
  calApply();
  if (cal_.stored(CalItem::RestHr)) {
    hrRest_ = cal_.hrRest;
    hrRestFromCal_ = true;
    kal_.setProfile(hrRest_, age_);
    kalUp_.setProfile(hrRest_, age_);
  }
  if (cal_.has) {
    char t[96];
    int len = snprintf(t, sizeof(t), "calib loaded:");
    for (int i = 0; i < CAL_STORED && len > 0 && len < (int)sizeof(t); ++i)
      if (cal_.stored((CalItem)i)) len += snprintf(t + len, sizeof(t) - len, " %s", calItemName((CalItem)i));
    log(t);
  } else if (!hal_.store) {
    log("calib: no store on this build, calibration kept in RAM until reboot");
  } else {
    log(pose_.defaults() ? "calib: none stored, posture from the built-in kit band references (calibrate for this wearer)"
                         : "calib: none stored (pose null until stand / sit / lie are captured)");
  }
  if (pose_.defaults() && (cal_.has || !hal_.store))
    log("calib: posture from the built-in kit band references (calibrate for this wearer)");
}

// Posture references + sun thresholds from cal_ (hr_rest is applied only at boot and
// by a rest_hr capture, so a later hub "profile" keeps its value).
void ArmbandApp::calApply() {
  pose_.setRefs(cal_, POSE_DEFAULT_REFS != 0);
  // carry needs a stand reference: the wearer's, else the built-in one (POSE_DEFAULT_REFS)
  wt_.setStandRef(cal_.stored(CalItem::Stand) ? cal_.vec[0] : pose_.defaults() ? POSE_DEFAULT_VEC[0] : nullptr);
  float on, off;
  if (cal_.sunThresholds(on, off))
    sun_.setThresholds(on, off);
  else
    sun_.setThresholds(SUN_MV_ON, SUN_MV_OFF);
}

bool ArmbandApp::calSave() {
  if (!hal_.store) return false;
  if (!cal_.has) return hal_.store->erase(kCalKey);
  uint8_t b[CAL_BLOB_BYTES];
  const size_t n = calEncode(cal_, b, sizeof(b));
  return n > 0 && hal_.store->save(kCalKey, b, n);
}

void ArmbandApp::calImu(const hal::ImuSample& s, uint32_t now) {
  const float ax = (s.ax - ACC_OFFSET_X_G) / ACC_GAIN_X;
  const float ay = (s.ay - ACC_OFFSET_Y_G) / ACC_GAIN_Y;
  const float az = (s.az - ACC_OFFSET_Z_G) / ACC_GAIN_Z;
  pose_.push(ax, ay, az, now);
  armMotion_.push(ax, ay, az, now);
  if (calIsPose(calJob_)) cap_.push(ax, ay, az, now);
  workImu(ax, ay, az, now);  // hammer / carry window + the raw recording (armband_work.cpp)
}

void ArmbandApp::calTick(uint32_t now, bool hrOk, float hr, float lightMv, bool removed) {
  (void)removed;
  pose_.update(now);
  workTick(now);
  if (calJob_ == CalItem::RestHr) {
    ++calHrSecs_;
    if (hrOk && isNum(hr) && calHrN_ < (uint16_t)(sizeof(calHr_) / sizeof(calHr_[0]))) calHr_[calHrN_++] = hr;
  } else if ((calJob_ == CalItem::Shade || calJob_ == CalItem::Sun) && isNum(lightMv) &&
             calMvN_ < (uint8_t)(sizeof(calMv_) / sizeof(calMv_[0]))) {
    calMv_[calMvN_++] = lightMv;
  }
}

void ArmbandApp::calCommand(CalItem it, uint32_t now) {
  char d[96];
  switch (it) {
    case CalItem::Stand:
    case CalItem::Sit:
    case CalItem::Lie:
    case CalItem::RestHr:
    case CalItem::Shade:
    case CalItem::Sun:
      if (wizOn_) {  // the wizard owns the captures until it ends (cmd calib cancel stops it)
        snprintf(d, sizeof(d), "%s fail busy", calItemName(it));
        calEvent(d);
        return;
      }
      calStart(it, now);
      return;
    case CalItem::Clear: {
      if (wizOn_) wizStop(now, "abort hub");
      if (calJob_ != CalItem::None) calFail(now, "cancel");
      cal_.clear();
      const bool saved = calSave();
      calApply();
      if (hrRestFromCal_) {  // back to the default; a hub "profile" sets it again
        hrRestFromCal_ = false;
        hrRest_ = PROFILE_HR_REST_DEFAULT;
        kal_.setProfile(hrRest_, age_);
        kalUp_.setProfile(hrRest_, age_);
      }
      calEvent(saved || !hal_.store ? "clear ok" : "clear ok unsaved");
      flash(now, "CAL CLR", "calibration off");
      sendStatus(now);
      return;
    }
    case CalItem::Show: {
      int len = snprintf(d, sizeof(d), "show");
      for (int i = 0; i < CAL_STORED && len > 0 && len < (int)sizeof(d); ++i)
        if (cal_.stored((CalItem)i)) len += snprintf(d + len, sizeof(d) - len, " %s", calItemName((CalItem)i));
      if (!cal_.has) snprintf(d, sizeof(d), "show none");
      calEvent(d);
      // details for the Serial / hub log
      char t[112];
      for (int i = 0; i < CAL_POSES; ++i) {
        if (!cal_.stored((CalItem)i)) continue;
        snprintf(t, sizeof(t), "calib %s vec %.3f %.3f %.3f at %lu s angle now %.0f deg", calItemName((CalItem)i),
                 (double)cal_.vec[i][0], (double)cal_.vec[i][1], (double)cal_.vec[i][2],
                 (unsigned long)(cal_.at[i] / 1000u), (double)pose_.angleDeg(i));
        log(t);
      }
      if (pose_.defaults())
        for (int i = 0; i < CAL_POSES; ++i) {
          snprintf(t, sizeof(t), "calib %s built-in vec %.3f %.3f %.3f angle now %.0f deg", calItemName((CalItem)i),
                   (double)POSE_DEFAULT_VEC[i][0], (double)POSE_DEFAULT_VEC[i][1], (double)POSE_DEFAULT_VEC[i][2],
                   (double)pose_.angleDeg(i));
          log(t);
        }
      float on, off;
      const bool th = cal_.sunThresholds(on, off);
      snprintf(t, sizeof(t), "calib hr_rest %.0f (%s) shade %.0f sun %.0f mV, sun timer on %.0f off %.0f mV",
               (double)hrRest_, hrRestFromCal_ ? "calibrated" : "profile/default", (double)cal_.shadeMv,
               (double)cal_.sunMv, (double)(th ? on : sun_.onMv()), (double)(th ? off : sun_.offMv()));
      log(t);
      return;
    }
    case CalItem::Wizard:
      wizStart(now);
      return;
    case CalItem::Cancel:
      if (wizOn_)
        wizStop(now, "abort hub");
      else if (calJob_ != CalItem::None)
        calFail(now, "cancel");
      else
        log("calib cancel: nothing running");
      return;
    default:
      return;
  }
}

bool ArmbandApp::calStart(CalItem it, uint32_t now) {
  const char* why = nullptr;
  if (calJob_ != CalItem::None)
    why = "busy";
  else if (fall_.active())
    why = "fall";
  else if (wear_.removed())
    why = "removed";
  else if (calIsPose(it) && (!sens_.imu || imuStale_))
    why = "no imu";
  else if ((it == CalItem::Shade || it == CalItem::Sun) && !sens_.light)
    why = "no light";
  else if (it == CalItem::RestHr && !sens_.ppg)
    why = "no ppg";
  char d[64];
  if (why) {
    snprintf(d, sizeof(d), "%s fail %s", calItemName(it), why);
    calEvent(d);
    cueFail(cue_, now);
    return false;
  }
  calJob_ = it;
  calJobAt_ = now;
  calJobMs_ = it == CalItem::RestHr ? CAL_REST_HR_MS : (calIsPose(it) ? CAL_POSE_MS : CAL_LIGHT_MS);
  if (calIsPose(it)) cap_.start(now, calJobMs_);
  calHrN_ = calHrSecs_ = 0;
  calMvN_ = 0;
  cueStart(cue_, now);
  snprintf(d, sizeof(d), "%s start %u s", calItemName(it), (unsigned)(calJobMs_ / 1000u));
  calEvent(d);
  lastPageMs_ = now - DISPLAY_PERIOD_MS;  // the capture page on this loop pass
  return true;
}

void ArmbandApp::calLoop(uint32_t now) {
  if (calJob_ != CalItem::None) {
    if (fall_.active())
      calFail(now, "fall");
    else if (wear_.removed())
      calFail(now, "removed");
    else if (calIsPose(calJob_) && imuStale_)
      calFail(now, "no imu");
    else if (now - calJobAt_ >= calJobMs_)
      calFinish(now);
  }
  if (!wizOn_) return;
  if (fall_.active()) {
    wizStop(now, "abort fall");
  } else if (wear_.removed()) {
    wizStop(now, "abort removed");
  } else if (wizPrep_ && calJob_ == CalItem::None && now - wizAt_ >= CAL_WIZ_PREP_MS) {
    wizPrep_ = false;
    // fall / removed are handled above: a refused start here means no IMU samples
    if (!calStart(kWizSteps[wizStep_], now)) calStepDone(now, false, "no imu");
  }
}

void ArmbandApp::calFinish(uint32_t now) {
  const CalItem it = calJob_;
  calJob_ = CalItem::None;
  const char* nm = calItemName(it);
  const uint64_t at = hal_.clock->epochValid() ? hal_.clock->epochMs() : 0;
  char d[96], why[32];
  why[0] = 0;
  int len = 0;
  if (calIsPose(it)) {
    float v[3], secs;
    const PoseCapture::Result r = cap_.finish(v, secs);
    if (r != PoseCapture::Ok) {
      snprintf(why, sizeof(why), "%s", PoseCapture::resultName(r));
    } else {
      const int i = (int)it;
      for (int k = 0; k < 3; ++k) cal_.vec[i][k] = v[k];
      cal_.mark(it, at);
      len = snprintf(d, sizeof(d), "%s ok %.1f s", nm, (double)secs);
      if (it != CalItem::Stand && cal_.stored(CalItem::Stand))
        len += snprintf(d + len, sizeof(d) - len, " %.0f deg from stand", (double)vecAngleDeg(v, cal_.vec[0]));
      int close = -1;
      float closeA = 0;
      for (int j = 0; j < CAL_POSES; ++j) {
        if (j == i || !cal_.stored((CalItem)j)) continue;
        const float a = vecAngleDeg(v, cal_.vec[j]);
        if (a < CAL_POSE_SEP_WARN_DEG && (close < 0 || a < closeA)) {
          close = j;
          closeA = a;
        }
      }
      if (close >= 0 && len > 0 && len < (int)sizeof(d))
        len += snprintf(d + len, sizeof(d) - len, " close to %s %.0f deg", calItemName((CalItem)close),
                        (double)closeA);
      char t[80];
      snprintf(t, sizeof(t), "calib %s vec %.3f %.3f %.3f", nm, (double)v[0], (double)v[1], (double)v[2]);
      log(t);
      if (close >= 0) log("calib warning: two poses are almost the same arm angle; posture may mix them up");
    }
  } else if (it == CalItem::RestHr) {
    const float med = medianOf(calHr_, calHrN_);
    if (calHrN_ < CAL_REST_HR_MIN_S) {
      snprintf(why, sizeof(why), "no hr %u/%u s", (unsigned)calHrN_, (unsigned)calHrSecs_);
    } else if (!(med >= 30.0f && med <= 120.0f)) {
      snprintf(why, sizeof(why), "hr range %.0f bpm", (double)med);
    } else {
      cal_.hrRest = med;
      cal_.mark(it, at);
      hrRest_ = med;
      hrRestFromCal_ = true;
      kal_.setProfile(hrRest_, age_);
      kalUp_.setProfile(hrRest_, age_);
      len = snprintf(d, sizeof(d), "rest_hr ok %.0f bpm %u/%u s", (double)med, (unsigned)calHrN_,
                     (unsigned)calHrSecs_);
    }
  } else {  // shade / sun
    const float med = medianOf(calMv_, calMvN_);
    const bool sun = it == CalItem::Sun;
    const float other = sun ? cal_.shadeMv : cal_.sunMv;
    const bool haveOther = cal_.stored(sun ? CalItem::Shade : CalItem::Sun);
    if (calMvN_ < 3) {
      snprintf(why, sizeof(why), "no light");
    } else if (haveOther && (sun ? med - other : other - med) < CAL_SUN_MIN_GAP_MV) {
      snprintf(why, sizeof(why), "close to %s %.0f mV", sun ? "shade" : "sun", (double)other);
    } else {
      if (sun)
        cal_.sunMv = med;
      else
        cal_.shadeMv = med;
      cal_.mark(it, at);
      len = snprintf(d, sizeof(d), "%s ok %.0f mV", nm, (double)med);
      float on, off;
      if (cal_.sunThresholds(on, off) && len > 0 && len < (int)sizeof(d))
        len += snprintf(d + len, sizeof(d) - len, " on %.0f off %.0f", (double)on, (double)off);
    }
  }
  if (why[0]) {
    snprintf(d, sizeof(d), "%s fail %s", nm, why);
    calEvent(d);
    cueFail(cue_, now);
    char sub[17];
    snprintf(sub, sizeof(sub), "%s: %s", nm, why);
    flash(now, "CAL FAIL", sub);
    calStepDone(now, false, why);
    return;
  }
  calApply();
  if (!calSave() && len > 0 && len < (int)sizeof(d)) {
    snprintf(d + len, sizeof(d) - len, " unsaved");
    if (hal_.store) log("calib: store write failed, kept in RAM until reboot");
  }
  calEvent(d);
  cueOk(cue_, now);
  char sub[17];
  snprintf(sub, sizeof(sub), "%s saved", nm);
  flash(now, "CAL OK", sub);
  sendStatus(now);  // "calib" list on the dashboards at once
  calStepDone(now, true, nullptr);
}

void ArmbandApp::calFail(uint32_t now, const char* why) {
  const CalItem it = calJob_;
  if (it == CalItem::None) return;
  calJob_ = CalItem::None;
  char d[64];
  snprintf(d, sizeof(d), "%s fail %s", calItemName(it), why);
  calEvent(d);
  cueFail(cue_, now);
  char sub[17];
  snprintf(sub, sizeof(sub), "%s: %s", calItemName(it), why);
  flash(now, "CAL FAIL", sub);
  calStepDone(now, false, why);
}

// Wizard follow-up of one capture: next step, a retry, or the end.
void ArmbandApp::calStepDone(uint32_t now, bool ok, const char* why) {
  if (!wizOn_) return;
  const CalItem it = kWizSteps[wizStep_];
  if (ok) {
    prow(wizLast_, "%s OK", bigName(it));
    wizTries_ = 0;
    if (++wizStep_ >= CAL_POSES) {
      wizStop(now, "done");
      return;
    }
    wizPrep_ = true;
    wizAt_ = now;
    return;
  }
  if (why && (strcmp(why, "fall") == 0 || strcmp(why, "removed") == 0 || strcmp(why, "cancel") == 0)) {
    char d[32];
    snprintf(d, sizeof(d), "abort %s", why);
    wizStop(now, d);
    return;
  }
  if (++wizTries_ > CAL_WIZ_RETRIES) {
    char d[48];
    snprintf(d, sizeof(d), "fail %s %s", calItemName(it), why ? why : "");
    wizStop(now, d);
    return;
  }
  prow(wizLast_, "%s retry %u", bigName(it), (unsigned)wizTries_);
  wizPrep_ = true;
  wizAt_ = now;
}

void ArmbandApp::wizStart(uint32_t now) {
  const char* why = nullptr;
  if (wizOn_)
    why = "busy";
  else if (calJob_ != CalItem::None)
    why = "busy";
  else if (fall_.active())
    why = "fall";
  else if (wear_.removed())
    why = "removed";
  else if (!sens_.imu || imuStale_)
    why = "no imu";
  if (why) {
    char d[32];
    snprintf(d, sizeof(d), "wizard fail %s", why);
    calEvent(d);
    cueFail(cue_, now);
    return;
  }
  wizOn_ = wizPrep_ = true;
  wizStep_ = wizTries_ = 0;
  wizAt_ = now;
  wizLast_[0] = 0;
  cueReady(cue_, now);
  calEvent("wizard start");
  lastPageMs_ = now - DISPLAY_PERIOD_MS;
}

void ArmbandApp::wizStop(uint32_t now, const char* detail) {
  if (!wizOn_) return;
  wizOn_ = wizPrep_ = false;
  if (calJob_ != CalItem::None) calFail(now, "cancel");  // wizOn_ is false: no step follow-up
  char d[64];
  snprintf(d, sizeof(d), "wizard %s", detail);
  calEvent(d);
  if (strcmp(detail, "done") == 0) {
    cueDone(cue_, now);
    flash(now, "CAL DONE", "stand sit lie");
  } else {
    cueFail(cue_, now);
    char sub[17];
    prow(sub, "%s", detail);
    flash(now, "CAL STOP", sub);
  }
}

void ArmbandApp::calButton(uint32_t now, bool down) {
  const bool busy = calJob_ != CalItem::None || wizOn_;
  if (down && !holdOn_) {  // a press starts
    holdAt_ = now;
    holdUsed_ = false;
    holdOk_ = busy || (fall_.state() == FallState::None && !ack_.clickable(now) && !wear_.removed() &&
                       sens_.imu && !imuStale_);
  }
  holdOn_ = down;
  if (!down || holdUsed_ || !holdOk_) return;
  const uint32_t held = now - holdAt_;
  if (busy) {
    if (held >= CAL_ABORT_HOLD_MS) {
      holdUsed_ = true;
      if (wizOn_)
        wizStop(now, "abort button");
      else
        calFail(now, "cancel");
    }
    return;
  }
  // a fall flow (SOS) or an alarm that starts during the hold ends the gesture
  if (fall_.active() || ack_.clickable(now) || wear_.removed()) {
    holdOk_ = false;
    return;
  }
  if (held >= CAL_HOLD_MS) {
    holdUsed_ = true;
    wizStart(now);
  }
}

void ArmbandApp::calFallHint() {
  if (!pose_.calibrated()) return;
  const char* pn = poseName(pose());
  const float t = tilt();
  char s[64];
  snprintf(s, sizeof(s), "fall pose %s tilt %.0f (hint only)", pn ? pn : "null", isNum(t) ? (double)t : -1.0);
  log(s);
}

bool ArmbandApp::calPage(uint32_t now) {
  if (calJob_ != CalItem::None) {
    const uint32_t el = now - calJobAt_;
    const unsigned left = el >= calJobMs_ ? 0u : (unsigned)((calJobMs_ - el + 999u) / 1000u);
    pageBig_[0] = true;
    prow(page_[0], "%-5.5s%3u", bigName(calJob_), left);
    prow(page_[2], "CAL %s", calJob_ == CalItem::RestHr ? "REST HR" : bigName(calJob_));
    if (calIsPose(calJob_)) {
      prow(page_[3], "hold still %u s", (unsigned)(calJobMs_ / 1000u));
    } else if (calJob_ == CalItem::RestHr) {
      prow(page_[3], "sit still, relax");
      prow(page_[4], "trusted HR %3u s", (unsigned)calHrN_);
    } else {
      prow(page_[3], calJob_ == CalItem::Sun ? "lamp on sensor" : "shade the sensor");
    }
    if (wizOn_) prow(page_[5], "wizard %u/%d", (unsigned)wizStep_ + 1u, CAL_POSES);
    prow(page_[6], "Hold 3 s = stop");
    return true;
  }
  if (wizOn_ && wizPrep_) {
    const uint32_t el = now - wizAt_;
    const unsigned left = el >= CAL_WIZ_PREP_MS ? 0u : (unsigned)((CAL_WIZ_PREP_MS - el + 999u) / 1000u);
    const CalItem it = kWizSteps[wizStep_];
    char nm[8];
    snprintf(nm, sizeof(nm), "%s?", bigName(it));
    pageBig_[0] = true;
    prow(page_[0], "%-6.6s%2u", nm, left);
    prow(page_[2], "CAL wizard %u/%d", (unsigned)wizStep_ + 1u, CAL_POSES);
    if (it == CalItem::Stand) {
      prow(page_[3], "Stand up, arms");
      prow(page_[4], "relaxed at side");
    } else if (it == CalItem::Sit) {
      prow(page_[3], "Sit, hands on");
      prow(page_[4], "your thighs");
    } else {
      prow(page_[3], "Lie on your back");
      prow(page_[4], "arms at sides");
    }
    prow(page_[5], "%s", wizLast_);
    prow(page_[6], "Hold 3 s = stop");
    return true;
  }
  if (holdOn_ && holdOk_ && !holdUsed_ && now - holdAt_ >= CAL_HOLD_HINT_MS) {
    const uint32_t el = now - holdAt_;
    const unsigned left = el >= CAL_HOLD_MS ? 0u : (unsigned)((CAL_HOLD_MS - el + 999u) / 1000u);
    pageBig_[0] = true;
    prow(page_[0], "CAL?%4u", left);
    prow(page_[2], "Keep holding for");
    prow(page_[3], "calibration");
    prow(page_[4], "Release = cancel");
    return true;
  }
  return false;
}

}  // namespace core
