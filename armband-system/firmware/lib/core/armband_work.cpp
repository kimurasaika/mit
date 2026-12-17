// armband_work.cpp - ArmbandApp's rule-based work task (hammer / carry, work_task.h) and
// the raw IMU recording for tuning it (cmd imu_rec).
//
// imu_rec streams the calibrated 25 Hz samples as log lines, "# imu <ms> <x> <y> <z>"
// (mg), plus one "# wt ..." line per judged window with the detector's features. Log
// lines go to USB Serial only (EspOutput::log, the simulator's stdout); they are never
// published, so the raw IMU stream still never reaches MQTT. It turns itself off after
// ttl_s (default IMU_REC_TTL_DEFAULT_S). hub/tools/imu_record.py records and labels it.
// docs/ALGORITHMS.md section 18.
#include <math.h>
#include <stdio.h>

#include "armband_app.h"

namespace core {

WorkTask ArmbandApp::workTask() const {
  if (!sens_.imu || imuStale_ || wear_.removed()) return WorkTask::None;
  return wt_.task();
}

void ArmbandApp::workImu(float ax, float ay, float az, uint32_t now) {
  if (workLastMs_ && now - workLastMs_ > IMU_STALE_MS) wt_.reset();  // a gap: the window restarts
  workLastMs_ = now;
  char t[128];
  if (recOn_) {
    snprintf(t, sizeof(t), "imu %lu %ld %ld %ld", (unsigned long)now, lroundf(ax * 1000.0f), lroundf(ay * 1000.0f),
             lroundf(az * 1000.0f));
    log(t);
  }
  wt_.setMoving(posm_.moving(now));
  if (!wt_.push(ax, ay, az)) return;
  const WorkFeatures& f = wt_.features();
  if (recOn_) {
    const char* rn = workTaskName(wt_.raw());
    const char* cn = workTaskName(wt_.task());
    char tl[8];
    if (isfinite(f.tiltDeg))
      snprintf(tl, sizeof(tl), "%.0f", (double)f.tiltDeg);
    else
      snprintf(tl, sizeof(tl), "-");
    snprintf(t, sizeof(t), "wt %lu %s %s r %.2f j %.3f d %.2f s %.2f %.2f a %.2f %.2f w %.1f t %s g %.2f m %d",
             (unsigned long)now, rn ? rn : "-", cn ? cn : "-", (double)f.magRange, (double)f.jerk, (double)f.dynRms,
             (double)f.stepAc, (double)f.stepHz, (double)f.armAc, (double)f.armHz, (double)f.swingDeg, tl,
             (double)f.gait, (int)f.moving);
    log(t);
  }
  if (wt_.task() != workPrev_) {
    workPrev_ = wt_.task();
    const char* n = workTaskName(workPrev_);
    snprintf(t, sizeof(t), "work_task %s (arm %.2f @ %.1f Hz, jerk %.2f g, swing %.0f deg, gait %.2f, moving %d)",
             n ? n : "none", (double)f.armAc, (double)f.armHz, (double)f.jerk, (double)f.swingDeg, (double)f.gait,
             (int)f.moving);
    log(t);
  }
}

void ArmbandApp::workTick(uint32_t now) {
  if (recOn_ && now - recAt_ >= recMs_) {
    recOn_ = false;
    sendSimpleEvent("imu_rec", "off timeout");
  }
}

void ArmbandApp::posCommand(float d, uint32_t now) {
  posm_.push(d, now);
  const int8_t m = posm_.moving(now);
  if (m == posPrev_) return;
  posPrev_ = m;
  char t[96];
  const float s = posm_.spread(now);
  snprintf(t, sizeof(t), "pos: %s (tag %.1f m, spread %.1f m in %lu s)", m == 1 ? "moving" : m == 0 ? "staying" : "unknown",
           (double)d, isfinite(s) ? (double)s : 0.0, (unsigned long)(POS_WIN_MS / 1000));
  log(t);
}

void ArmbandApp::recCommand(bool on, int ttlS, uint32_t now) {
  if (on) {
    if (!sens_.imu) {
      log("imu_rec: no IMU on this band");
      return;
    }
    const int s = ttlS > 0 ? ttlS : IMU_REC_TTL_DEFAULT_S;
    recOn_ = true;
    recAt_ = now;
    recMs_ = (uint32_t)s * 1000u;
    char d[32];
    snprintf(d, sizeof(d), "on %d s", s);
    sendSimpleEvent("imu_rec", d);
    log("imu_rec: lines 'imu <ms> <x> <y> <z>' (mg, 25 Hz) and 'wt ...' (features) on USB Serial only");
  } else if (recOn_) {
    recOn_ = false;
    sendSimpleEvent("imu_rec", "off hub");
  } else {
    log("imu_rec off: not recording");
  }
}

const char* ArmbandApp::actTag() const {
  switch (workTask()) {
    case WorkTask::Hammer: return "HAM";
    case WorkTask::Carry: return "BOX";
    default: break;
  }
  const char* pn = poseName(pose());  // calibrated posture: "Act light    SIT"
  if (!pn) return nullptr;
  return pn[0] == 'u' ? "?" : (pn[0] == 's' ? (pn[1] == 't' ? "STD" : "SIT") : "LIE");
}

}  // namespace core
