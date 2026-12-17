#include "robot_app.h"

#include <stdio.h>
#include <string.h>

#include "heat.h"

namespace core {

RobotApp::RobotApp(const hal::RobotHal& hal, const AppConfig& cfg) : hal_(hal), cfg_(cfg) {
  strncpy(devId_, cfg.devId ? cfg.devId : "robot-00", sizeof(devId_) - 1);
  devId_[sizeof(devId_) - 1] = 0;
  cfg_.devId = devId_;
  if (!cfg_.fw) cfg_.fw = FW_VERSION;
  if (cfg_.telemetryPeriodMs == 0) cfg_.telemetryPeriodMs = TELEMETRY_PERIOD_MS;
  if (cfg_.statusPeriodMs == 0) cfg_.statusPeriodMs = STATUS_PERIOD_MS;
  started_ = sensAmb_ = sensGlobe_ = globePending_ = false;
  seq_ = bootMs_ = lastAmbMs_ = lastGlobeReqMs_ = lastTelMs_ = lastStatusMs_ = modeSince_ = 0;
  amb_ = rh_ = globe_ = hi_ = wbgt_ = NAN;
  ambAt_ = globeAt_ = 0;
  haveAmb_ = haveGlobe_ = false;
  globeWasFresh_ = wbgtSettling_ = false;
  globeSettleStart_ = 0;
  mode_ = RobotMode::Idle;
  target_[0] = 0;
  fan_ = 0;
  nav_ = nullptr;
  navCtx_ = nullptr;
  buf_[0] = 0;
}

void RobotApp::begin() {
  if (!hal_.clock || !hal_.out) return;
  const uint32_t now = hal_.clock->millis();
  bootMs_ = now;
  sensAmb_ = hal_.ambient && hal_.ambient->begin();
  sensGlobe_ = hal_.globe && hal_.globe->begin();
  if (hal_.fan) hal_.fan->setPercent(0);
  fan_ = 0;
  mode_ = RobotMode::Idle;
  modeSince_ = now;
  lastTelMs_ = lastStatusMs_ = now;
  lastAmbMs_ = now - AMB_PERIOD_MS;
  if (sensGlobe_) {
    hal_.globe->request();
    globePending_ = true;
    lastGlobeReqMs_ = now;
  }
  started_ = true;

  char detail[64];
  snprintf(detail, sizeof(detail), "fw %s sensors%s%s", cfg_.fw, sensAmb_ ? " amb" : "",
           sensGlobe_ ? " globe" : "");
  EventMsg e;
  e.ev = "boot";
  e.detail = detail;
  const MsgHeader h = header();
  publish("event", buildEvent(buf_, sizeof(buf_), h, e));
  sendStatus(now);
}

void RobotApp::loop() {
  if (!started_) return;
  const uint32_t now = hal_.clock->millis();

  if (sensAmb_ && now - lastAmbMs_ >= AMB_PERIOD_MS) {
    lastAmbMs_ = now;
    float t, h;
    if (hal_.ambient->read(t, h) && isNum(t) && isNum(h)) {
      amb_ = t;
      rh_ = h;
      ambAt_ = now;
      haveAmb_ = true;
    }
  }
  if (sensGlobe_) {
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

  // Mode machine.
  const uint32_t el = now - modeSince_;
  if (mode_ == RobotMode::Going) {
    const bool arrived = nav_ ? nav_(mode_, target_, el, navCtx_) : el >= ROBOT_TRAVEL_MS;
    if (arrived) setMode(RobotMode::Cooling, now);
  } else if (mode_ == RobotMode::Returning) {
    const bool arrived = nav_ ? nav_(mode_, target_, el, navCtx_) : el >= ROBOT_RETURN_MS;
    if (arrived) {
      setMode(RobotMode::Idle, now);
    }
  }

  if (now - lastTelMs_ >= cfg_.telemetryPeriodMs) {
    lastTelMs_ = (now - lastTelMs_ > 3 * cfg_.telemetryPeriodMs) ? now : lastTelMs_ + cfg_.telemetryPeriodMs;
    sendTelemetry(now);
  }
  if (now - lastStatusMs_ >= cfg_.statusPeriodMs) {
    lastStatusMs_ = (now - lastStatusMs_ > 3 * cfg_.statusPeriodMs) ? now : lastStatusMs_ + cfg_.statusPeriodMs;
    sendStatus(now);
  }
}

void RobotApp::setMode(RobotMode m, uint32_t now) {
  mode_ = m;
  modeSince_ = now;
  if (m == RobotMode::Idle) target_[0] = 0;
  fan_ = (m == RobotMode::Cooling) ? (uint8_t)ROBOT_FAN_COOL_PCT : 0;
  if (hal_.fan) hal_.fan->setPercent(fan_);
  EventMsg e;
  e.ev = "robot_mode";
  e.hasMode = true;
  e.mode = m;
  e.target = target_[0] ? target_ : nullptr;
  const MsgHeader h = header();
  publish("event", buildEvent(buf_, sizeof(buf_), h, e));
}

void RobotApp::onCommand(const char* line) {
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
    case CmdType::Cool: {
      if (!c.hasOn) {
        log("cool needs \"on\"");
        return;
      }
      if (c.on) {
        const char* tgt = c.hasTarget ? c.target : "";
        const bool sameTarget = strcmp(tgt, target_) == 0;
        if ((mode_ == RobotMode::Going || mode_ == RobotMode::Cooling) && sameTarget) {
          snprintf(msg, sizeof(msg), "already %s for %s", robotModeName(mode_), tgt[0] ? tgt : "-");
          log(msg);
          return;
        }
        strncpy(target_, tgt, sizeof(target_) - 1);
        target_[sizeof(target_) - 1] = 0;
        setMode(RobotMode::Going, now);
      } else {
        if (mode_ == RobotMode::Going || mode_ == RobotMode::Cooling) {
          setMode(RobotMode::Returning, now);
        } else {
          snprintf(msg, sizeof(msg), "cool off ignored in mode %s", robotModeName(mode_));
          log(msg);
        }
      }
      return;
    }
    case CmdType::Ping:
      sendStatus(now);
      return;
    default:
      snprintf(msg, sizeof(msg), "unknown cmd %s", c.name);
      log(msg);
      return;
  }
}

MsgHeader RobotApp::header() {
  MsgHeader h;
  h.dev = devId_;
  h.seq = ++seq_;
  h.tsync = hal_.clock->epochValid();
  h.ts = h.tsync ? hal_.clock->epochMs() : (uint64_t)hal_.clock->millis();
  return h;
}

void RobotApp::publish(const char* type, size_t len) {
  if (len == 0) {
    log("json overflow");
    return;
  }
  hal_.out->publish(type, buf_);
}

void RobotApp::log(const char* text) {
  if (hal_.out) hal_.out->log(text);
}

void RobotApp::sendTelemetry(uint32_t now) {
  RobotTelemetry t;
  const bool ambOk = sensAmb_ && haveAmb_ && now - ambAt_ <= SENSOR_STALE_MS;
  const bool globeOk = sensGlobe_ && haveGlobe_ && now - globeAt_ <= SENSOR_STALE_MS;
  t.amb = ambOk ? amb_ : NAN;
  t.rh = ambOk ? rh_ : NAN;
  t.globe = globeOk ? globe_ : NAN;
  hi_ = heatIndexC(t.amb, t.rh);
  wbgt_ = wbgtOutdoorC(t.amb, t.rh, globeStdFromSmallC(t.globe, t.amb));
  // Ball warm-up after boot / reconnect: WBGT reads low for GLOBE_SETTLE_MS.
  if (globeOk && !globeWasFresh_) globeSettleStart_ = now;
  globeWasFresh_ = globeOk;
  const bool settling = globeOk && now - globeSettleStart_ < GLOBE_SETTLE_MS;
  if (settling != wbgtSettling_) {
    wbgtSettling_ = settling;
    log(settling ? "wbgt settling: globe warming up (15 min), wbgt may read low" : "wbgt settled");
  }
  t.hi = hi_;
  t.wbgt = wbgt_;
  t.mode = mode_;
  t.target = target_[0] ? target_ : nullptr;
  t.fan = fan_;
  float v;
  if (hal_.power && hal_.power->batteryVolts(v)) t.batV = v;
  int r;
  if (hal_.power && hal_.power->rssi(r)) {
    t.haveRssi = true;
    t.rssi = r;
  }
  t.sensAmb = sensAmb_;
  t.sensGlobe = sensGlobe_;
  const MsgHeader h = header();
  publish("telemetry", buildRobotTelemetry(buf_, sizeof(buf_), h, t));
}

void RobotApp::sendStatus(uint32_t now) {
  StatusMsg s;
  s.role = "robot";
  s.fw = cfg_.fw;
  s.uptimeS = (now - bootMs_) / 1000u;
  s.armband = false;
  s.sensors.amb = sensAmb_;
  s.sensors.globe = sensGlobe_;
  float v;
  if (hal_.power && hal_.power->batteryVolts(v)) s.batV = v;
  int r;
  if (hal_.power && hal_.power->rssi(r)) {
    s.haveRssi = true;
    s.rssi = r;
  }
  s.ip = nullptr;
  s.sim = cfg_.isSim;
  const MsgHeader h = header();
  publish("status", buildStatus(buf_, sizeof(buf_), h, s));
}

}  // namespace core
