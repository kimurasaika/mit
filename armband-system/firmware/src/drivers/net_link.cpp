#include "net_link.h"

#include <PubSubClient.h>
#include <WiFi.h>
#include <errno.h>
#include <freertos/semphr.h>
#include <lwip/sockets.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_clock.h"
#include "net_config.h"
#include "secrets_cfg.h"

namespace drv {

namespace {

// Fixed-size queue items, stored in static memory (xQueueCreateStatic).
struct TxItem {
  char type[12];
  uint8_t retain;
  uint16_t len;
  uint32_t at;  // millis() when loop() queued it: a held event keeps its age and its place in order
  char json[JSON_OUT_BUF];
};
const size_t LOG_LINE = NetLink::kLogLine;

StaticQueue_t g_txQs, g_rxQs, g_logQs;
uint8_t g_txStore[NET_TXQ_DEPTH * sizeof(TxItem)];
uint8_t g_rxStore[NET_RXQ_DEPTH * CMD_LINE_MAX];
uint8_t g_logStore[6 * LOG_LINE];

// Owned by the network task only.
WiFiClient g_tcp;
PubSubClient g_mqtt(g_tcp);
TxItem g_tx;               // task-side scratch (keeps 1 KB off the task stack)
char g_rx[CMD_LINE_MAX];   // task-side scratch for the MQTT callback
NetLink* g_self = nullptr;
portMUX_TYPE g_ipMux = portMUX_INITIALIZER_UNLOCKED;  // guards ip_ and hostLive_ / portLive_ / srcLive_

const uint32_t NET_TASK_STACK = 8192;  // bytes (ESP-IDF counts stack in bytes)
const uint32_t NET_TASK_PERIOD_MS = 10;
// Several Wi-Fi networks: move on to the next one after this long without a
// link, or sooner (WIFI_FAIL_DWELL_MS) once the driver reports "no such
// network" / "auth failed". One network: the old retry with backoff.
const uint32_t WIFI_JOIN_MS = WIFI_RETRY_MIN_MS;
const uint32_t WIFI_FAIL_DWELL_MS = 5000;
const uint32_t BEACON_RETRY_MS = 5000;  // socket open failed: try again after this

// "event" messages held while MQTT is down (or while txQ is full): loop() adds
// (enqueue), the network task adds (queued / unconfirmed at the loss) and
// publishes. Kept in stamp order (HeldRing::insert). Guarded by g_heldMux; held
// only for copies, never across a network call.
netcfg::HeldRing<NET_HOLD_EVENTS, JSON_OUT_BUF> g_held;
StaticSemaphore_t g_heldMuxBuf;
SemaphoreHandle_t g_heldMux = nullptr;
// Events published on this session but not yet seen back from the broker on
// <root>/<dev>/event. QoS 0 publish() is true once lwIP has the bytes, so on a
// half-open link (out of range, PC gone) an event can die in the socket before
// the loss is seen. At the loss these go back to g_held and are sent again
// after the reconnect. Task only (publish paths and onMessage run in the task).
netcfg::HeldRing<NET_HOLD_EVENTS, JSON_OUT_BUF> g_unacked;
char g_pub[JSON_OUT_BUF];  // task-side scratch for held / unconfirmed events
// No echo for this long while connected: the broker does not send a client's
// own messages back (or refused the subscription), so tracking stops for this
// session. Longer than the worst loss detection (2 x keepalive + a blocked write).
const uint32_t ECHO_WAIT_MS = 4UL * MQTT_KEEPALIVE_S * 1000UL;
char g_beacon[160];            // task-side UDP receive buffer (beacons are ~45 bytes)

bool due(uint32_t now, uint32_t at) { return (int32_t)(now - at) >= 0; }

}  // namespace

NetLink::NetLink()
    : enabled_(false),
      wantEnv_(false),
      echoSub_(false),
      mqttUp_(false),
      wifiUp_(false),
      connectedFlag_(false),
      rssi_(0),
      clock_(nullptr),
      wifiKickAt_(0),
      wifiBackoff_(WIFI_RETRY_MIN_MS),
      mqttNextAt_(0),
      mqttBackoff_(MQTT_RETRY_MIN_MS),
      rssiAt_(0),
      echoWaitFrom_(0),
      dropped_(0),
      txQ_(nullptr),
      rxQ_(nullptr),
      logQ_(nullptr),
      task_(nullptr),
      nCands_(0),
      cand_(0),
      joinFail_(false),
      serverSet_(false),
      udp_(-1),
      beaconRetryAt_(0),
      portLive_(0),
      srcLive_(netcfg::SRC_NONE) {
  devId_[0] = ip_[0] = evTopic_[0] = 0;
  inLine_[0] = 0;
  hostLive_[0] = 0;
  cfg_.clear();
}

void NetLink::begin(const char* devId, bool wantSiteEnv, EspClock* clock) {
  snprintf(devId_, sizeof(devId_), "%s", devId);
  wantEnv_ = wantSiteEnv;
  clock_ = clock;
#if defined(SAFEDOR_NO_WIFI)
  enabled_ = false;
  return;
#else
  // Saved networks (NVS) first, newest first; the compiled one last.
  cfg_ = savedNetConfig();
  nCands_ = netcfg::candidates(cfg_, WIFI_SSID, WIFI_PASS, cands_, netcfg::kMaxCandidates);
  enabled_ = nCands_ > 0;
  if (!enabled_) return;

  txQ_ = xQueueCreateStatic(NET_TXQ_DEPTH, sizeof(TxItem), g_txStore, &g_txQs);
  rxQ_ = xQueueCreateStatic(NET_RXQ_DEPTH, CMD_LINE_MAX, g_rxStore, &g_rxQs);
  logQ_ = xQueueCreateStatic(6, LOG_LINE, g_logStore, &g_logQs);
  g_heldMux = xSemaphoreCreateMutexStatic(&g_heldMuxBuf);

  snprintf(willTopic_, sizeof(willTopic_), "%s/%s/status", TOPIC_ROOT, devId_);
  snprintf(willMsg_, sizeof(willMsg_), "{\"v\":%d,\"type\":\"status\",\"dev\":\"%s\",\"online\":false}",
           CONTRACT_VERSION, devId_);
  snprintf(cmdTopic_, sizeof(cmdTopic_), "%s/%s/cmd", TOPIC_ROOT, devId_);
  snprintf(envTopic_, sizeof(envTopic_), "%s/site/env", TOPIC_ROOT);
  snprintf(evTopic_, sizeof(evTopic_), "%s/%s/event", TOPIC_ROOT, devId_);

  g_self = this;
  g_mqtt.setBufferSize(MQTT_BUFFER_BYTES);  // heap, once, here in begin()
  g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  g_mqtt.setSocketTimeout(MQTT_SOCKET_TIMEOUT_S);
  g_mqtt.setCallback(onMessage);
  hosts_.init(cfg_.host, cfg_.port, MQTT_HOST, MQTT_PORT);  // fixed (NVS) > compiled > beacon
  useHost(millis(), false);

  // Same priority as loopTask: while this task waits on the network (select /
  // vTaskDelay) loop() runs; while both are ready they share the CPU per tick.
  xTaskCreate(taskEntry, "net", NET_TASK_STACK, this, 1, &task_);
#endif
}

void NetLink::taskEntry(void* arg) { static_cast<NetLink*>(arg)->run(); }

void NetLink::netLog(const char* fmt, ...) {
  if (!logQ_) return;
  char line[LOG_LINE];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  xQueueSend(logQ_, line, 0);  // full: drop (logs are best effort)
}

void NetLink::setLinkState(bool wifiUp, bool mqttUp) {
  if (!mqttUp && mqttUp_) {
    mqttUp_ = false;   // loop() holds events from now on
    stashTx();         // queued events are held; other queued messages would be stale after a reconnect
    requeueUnacked();  // sent but never confirmed: they may have died with the session
  }
  wifiUp_ = wifiUp;
  mqttUp_ = mqttUp;
}

// Task only. Empties txQ: "event" messages go to the held ring (in stamp
// order), the rest is dropped.
void NetLink::stashTx() {
  for (int i = 0; i < NET_TXQ_DEPTH + 2; ++i) {
    if (xQueueReceive(txQ_, &g_tx, 0) != pdTRUE) break;
    if (strcmp(g_tx.type, "event") == 0) holdEvent(g_tx.json, g_tx.len, g_tx.at);
  }
}

// Task only, at the loss. Events sent on the lost session that the broker never
// echoed go back to the held ring (with their own stamps) and are sent again
// after the next connect. A copy can then reach the hub twice (the broker got
// it, the echo died with the link): rare, and better than a lost fall alarm.
void NetLink::requeueUnacked() {
  int n = 0;
  size_t len = 0;
  uint32_t at = 0;
  while (g_unacked.pop(g_pub, sizeof(g_pub), len, at, millis(), NET_HOLD_MAX_MS)) {
    holdEvent(g_pub, len, at);
    ++n;
  }
  g_unacked.clear();
  echoSub_ = false;
  if (n) netLog("mqtt: %d sent event(s) not confirmed, held for the next connect", n);
}

// Task only. A published event waits in g_unacked for its echo.
void NetLink::trackSent(const char* json, size_t len, uint32_t at) {
  if (!echoSub_) return;
  if (g_unacked.empty()) echoWaitFrom_ = millis();
  g_unacked.push(json, len, at);  // full (8 in flight): the oldest is taken as delivered
}

// Task only. A publish failed (stalled or dead TCP session). Close the socket
// now: more writes into it would each block ~10 s (WiFiClient select retries)
// while loop() fills txQ, and a DISCONNECT packet would block the same way.
// run() then sees the loss (held / unconfirmed events kept) and reconnects.
void NetLink::linkBroken() {
  netLog("mqtt publish failed, closing the session");
  g_tcp.stop();
}

// loop() or task. at: when it was produced (millis). Kept in stamp order, so an
// event put back after a failed publish is again the oldest.
void NetLink::holdEvent(const char* json, size_t len, uint32_t at) {
  if (!g_heldMux) return;
  xSemaphoreTake(g_heldMux, portMAX_DELAY);
  const uint32_t before = g_held.dropped();
  g_held.insert(json, len, at);
  const bool lost = g_held.dropped() != before;
  xSemaphoreGive(g_heldMux);
  if (lost) ++dropped_;
}

// Task only, MQTT connected: held events in stamp order (all, or only those
// produced before `before`), ahead of anything newer. Older than
// NET_HOLD_MAX_MS: dropped. Returns the number sent. A failed publish: the
// event is held again, failed = true, nothing more is sent (see linkBroken()).
int NetLink::publishHeld(bool all, uint32_t before, bool& failed) {
  int sent = 0;
  for (int i = 0; i < NET_HOLD_EVENTS + 4; ++i) {  // bounded: loop() may add while we send
    size_t len = 0;
    uint32_t at = 0;
    xSemaphoreTake(g_heldMux, portMAX_DELAY);
    const uint32_t now = millis();  // read under the lock: no held stamp is newer
    const uint32_t d0 = g_held.dropped();
    bool got = all || (g_held.frontAt(at, now, NET_HOLD_MAX_MS) && (int32_t)(at - before) < 0);
    if (got) got = g_held.pop(g_pub, sizeof(g_pub), len, at, now, NET_HOLD_MAX_MS);
    const uint32_t expired = g_held.dropped() - d0;
    xSemaphoreGive(g_heldMux);
    if (expired) {
      dropped_ += expired;
      netLog("mqtt dropped %u held event(s) older than %lu s", (unsigned)expired,
             (unsigned long)(NET_HOLD_MAX_MS / 1000));
    }
    if (!got) break;
    if (!g_mqtt.publish(evTopic_, (const uint8_t*)g_pub, len, false)) {
      holdEvent(g_pub, len, at);  // kept for the next connect
      failed = true;
      break;
    }
    trackSent(g_pub, len, at);
    ++sent;
  }
  return sent;
}

// Task only (and begin()). Points PubSubClient at the chosen host and publishes
// it for live(). soon: try it now with the shortest backoff.
void NetLink::useHost(uint32_t now, bool soon) {
  const char* h = hosts_.host();
  const uint16_t p = hosts_.port();
  if (h[0]) {
    IPAddress a;
    if (a.fromString(h))
      g_mqtt.setServer(a, p);  // copied
    else
      g_mqtt.setServer(h, p);  // pointer kept: the NVS / compiled name, fixed after begin()
    serverSet_ = true;
  }
  const size_t hl = strnlen(h, sizeof(hostLive_) - 1);
  portENTER_CRITICAL(&g_ipMux);  // copy only
  memcpy(hostLive_, h, hl);
  hostLive_[hl] = 0;
  portLive_ = h[0] ? p : 0;
  srcLive_ = hosts_.src();
  portEXIT_CRITICAL(&g_ipMux);
  if (soon) {
    mqttNextAt_ = now;
    mqttBackoff_ = MQTT_RETRY_MIN_MS;
  }
}

// Task only, Wi-Fi up, MQTT down, auto mode: read hub beacons (non-blocking).
// The socket is opened here and closed once MQTT is up or Wi-Fi is lost.
void NetLink::beaconPoll(uint32_t now) {
  if (udp_ < 0) {
    if (!due(now, beaconRetryAt_)) return;
    beaconRetryAt_ = now + BEACON_RETRY_MS;
    const int s = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) {
      netLog("beacon socket failed (errno %d)", errno);
      return;
    }
    int one = 1;
    lwip_setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(NET_BEACON_PORT);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (lwip_bind(s, (struct sockaddr*)&a, sizeof(a)) < 0) {
      netLog("beacon udp %d bind failed (errno %d)", NET_BEACON_PORT, errno);
      lwip_close(s);
      return;
    }
    udp_ = s;
    netLog("listening for hub beacon on udp %d", NET_BEACON_PORT);
  }
  for (int i = 0; i < 4; ++i) {
    struct sockaddr_in from;
    socklen_t fl = sizeof(from);
    const int n = lwip_recvfrom(udp_, g_beacon, sizeof(g_beacon), MSG_DONTWAIT, (struct sockaddr*)&from, &fl);
    if (n <= 0) break;
    uint16_t port = 0;
    if (!netcfg::parseBeacon(g_beacon, (size_t)n, TOPIC_ROOT, port)) continue;
    const uint32_t ip = ntohl(from.sin_addr.s_addr);
    char ipStr[16];
    snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", (unsigned)(ip >> 24) & 255u, (unsigned)(ip >> 16) & 255u,
             (unsigned)(ip >> 8) & 255u, (unsigned)ip & 255u);
    if (hosts_.onBeacon(ipStr, port)) {
      netLog("hub beacon: mqtt host now %s:%u (beacon)", ipStr, (unsigned)port);
      useHost(now, true);
    }
  }
}

void NetLink::beaconClose() {
  if (udp_ < 0) return;
  lwip_close(udp_);
  udp_ = -1;
  beaconRetryAt_ = 0;
}

void NetLink::startWifi(int cand, uint32_t now) {
  cand_ = cand;
  joinFail_ = false;
  wifiKickAt_ = now;
  WiFi.begin(cands_[cand].ssid, cands_[cand].pass);
  if (nCands_ > 1)
    netLog("wifi connecting to \"%s\" (%d/%d)", cands_[cand].ssid, cand + 1, nCands_);
  else
    netLog("wifi connecting to \"%s\"", cands_[cand].ssid);
}

// Task only, no Wi-Fi link.
void NetLink::wifiRetry(uint32_t now) {
  const wl_status_t st = WiFi.status();
  if (st == WL_NO_SSID_AVAIL || st == WL_CONNECT_FAILED) joinFail_ = true;  // sticky: auto-reconnect resets it
  const uint32_t dwell = now - wifiKickAt_;
  if (nCands_ > 1) {
    if (dwell >= WIFI_JOIN_MS || (joinFail_ && dwell >= WIFI_FAIL_DWELL_MS)) {
      netLog("wifi \"%s\" not joined (status %d)", cands_[cand_].ssid, (int)st);
      WiFi.disconnect();
      startWifi((cand_ + 1) % nCands_, now);
    }
    return;
  }
  // One network: auto-reconnect usually brings the link back; if not, restart
  // the join with a growing pause (15 s, 30 s, ... 120 s).
  if (dwell >= wifiBackoff_) {
    netLog("wifi retry (status %d), next in %lu s", (int)st, (unsigned long)(wifiBackoff_ * 2 / 1000));
    WiFi.disconnect();
    WiFi.begin(cands_[0].ssid, cands_[0].pass);
    wifiKickAt_ = now;
    wifiBackoff_ = wifiBackoff_ * 2 > WIFI_RETRY_MAX_MS ? WIFI_RETRY_MAX_MS : wifiBackoff_ * 2;
  }
}

void NetLink::live(Live& out) {
  portENTER_CRITICAL(&g_ipMux);  // copy only
  memcpy(out.host, hostLive_, sizeof(out.host));
  memcpy(out.ip, ip_, sizeof(out.ip));
  out.port = portLive_;
  const netcfg::HostSrc src = srcLive_;
  portEXIT_CRITICAL(&g_ipMux);
  out.host[sizeof(out.host) - 1] = 0;
  out.ip[sizeof(out.ip) - 1] = 0;
  out.src = netcfg::srcName(src);
  out.wifiUp = enabled_ && wifiUp_;
  out.mqttUp = enabled_ && mqttUp_;
  if (!out.wifiUp) out.ip[0] = 0;
}

void NetLink::run() {
  WiFi.persistent(false);  // do not write credentials to flash on every boot
  WiFi.setHostname(devId_);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  netLog("wifi networks: %d saved%s, mqtt %s", cfg_.count(), cands_[nCands_ - 1].slot < 0 ? " + build" : "",
         cfg_.host[0] ? cfg_.host : "auto");
  startWifi(0, millis());

  for (;;) {
    const uint32_t now = millis();
    const bool up = WiFi.status() == WL_CONNECTED;
    if (up && !wifiUp_) {
      const IPAddress a = WiFi.localIP();
      char tmp[sizeof(ip_)];
      snprintf(tmp, sizeof(tmp), "%u.%u.%u.%u", a[0], a[1], a[2], a[3]);
      portENTER_CRITICAL(&g_ipMux);  // copy only: no library calls inside a critical section
      memcpy(ip_, tmp, sizeof(ip_));
      portEXIT_CRITICAL(&g_ipMux);
      netLog("wifi up ip %u.%u.%u.%u rssi %d", a[0], a[1], a[2], a[3], (int)WiFi.RSSI());
      if (clock_) clock_->startNtp();
      wifiBackoff_ = WIFI_RETRY_MIN_MS;
      mqttNextAt_ = now;
      mqttBackoff_ = MQTT_RETRY_MIN_MS;
      hosts_.onWifiUp();  // new link: compiled host first again, old beacon forgotten
      useHost(now, false);
      if (hosts_.src() == netcfg::SRC_NONE) netLog("mqtt host: none yet, waiting for the hub beacon");
      setLinkState(true, false);
    } else if (!up && wifiUp_) {
      netLog("wifi lost");
      // Drop the dead TCP session now. No DISCONNECT packet: it cannot get out,
      // its write can block ~10 s on a full socket, and the broker should
      // publish the Last Will (offline) anyway.
      if (serverSet_) g_tcp.stop();
      beaconClose();
      portENTER_CRITICAL(&g_ipMux);
      ip_[0] = 0;
      portEXIT_CRITICAL(&g_ipMux);
      wifiKickAt_ = now;
      joinFail_ = false;
      setLinkState(false, false);
    }

    if (!up) {
      wifiRetry(now);
    } else {
      if (now - rssiAt_ >= 1000u) {
        rssiAt_ = now;
        rssi_ = WiFi.RSSI();
      }
      if (!g_mqtt.connected()) {
        if (mqttUp_) {
          netLog("mqtt lost (state %d)", g_mqtt.state());
          setLinkState(true, false);
          mqttNextAt_ = now + mqttBackoff_;
        }
        if (hosts_.wantsBeacon()) beaconPoll(now);
        if (hosts_.src() != netcfg::SRC_NONE && due(now, mqttNextAt_)) tryMqtt(now);
      } else {
        // keepalive + incoming -> onMessage(); false = it just closed the session
        // (keepalive timeout): the loss is handled next round, txQ is stashed then.
        if (g_mqtt.loop()) drainTx();
        if (echoSub_ && !g_unacked.empty() && (int32_t)(millis() - echoWaitFrom_) > (int32_t)ECHO_WAIT_MS) {
          netLog("mqtt: broker sends no echo, %u event(s) taken as sent, no tracking until reconnect",
                 (unsigned)g_unacked.size());
          g_unacked.clear();
          echoSub_ = false;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(NET_TASK_PERIOD_MS));
  }
}

void NetLink::tryMqtt(uint32_t now) {
  const char* user = MQTT_USER[0] ? MQTT_USER : nullptr;
  const char* pass = MQTT_PASS[0] ? MQTT_PASS : nullptr;
  // Blocks this task (TCP connect + CONNACK, up to a few s); loop() keeps running.
  const bool ok = g_mqtt.connect(devId_, user, pass, willTopic_, 1, true, willMsg_, true);
  const uint32_t after = millis();
  if (!ok) {
    netLog("mqtt %s:%d connect failed (state %d), retry in %lu s", hosts_.host(), (int)hosts_.port(),
           g_mqtt.state(), (unsigned long)(mqttBackoff_ / 1000));
    mqttNextAt_ = after + mqttBackoff_;
    mqttBackoff_ = mqttBackoff_ * 2 > MQTT_RETRY_MAX_MS ? MQTT_RETRY_MAX_MS : mqttBackoff_ * 2;
    if (hosts_.onConnectFail()) {  // compiled host failed twice and a beacon is known
      netLog("mqtt host now %s:%u (%s)", hosts_.host(), (unsigned)hosts_.port(), netcfg::srcName(hosts_.src()));
      useHost(after, true);
    }
    return;
  }
  (void)now;
  hosts_.onConnectOk();
  bool sub = g_mqtt.subscribe(cmdTopic_, 1);
  if (wantEnv_) sub = g_mqtt.subscribe(envTopic_, 1) && sub;
  // Our own events come back on this topic: each echo confirms delivery (g_unacked).
  echoSub_ = g_mqtt.subscribe(evTopic_, 0);
  mqttBackoff_ = MQTT_RETRY_MIN_MS;
  beaconClose();
  stashTx();  // a message queued in the race with the loss: events held, rest dropped
  bool failed = false;
  const int held = publishHeld(true, 0, failed);  // events from the outage first, in order
  setLinkState(true, true);
  connectedFlag_ = true;
  netLog("mqtt connected %s:%d as %s%s", hosts_.host(), (int)hosts_.port(), devId_,
         sub && echoSub_ ? "" : " (subscribe failed)");
  if (held > 0) netLog("mqtt sent %d held event(s)", held);
  if (failed) linkBroken();  // run() sees the loss next round
}

// Task only, MQTT connected. txQ in order; a held event produced before a
// queued message goes before it. The first failed publish closes the session
// (linkBroken): an event is held again, anything else dropped.
void NetLink::drainTx() {
  bool failed = false;
  for (int i = 0; i < NET_TXQ_DEPTH && !failed; ++i) {
    if (xQueueReceive(txQ_, &g_tx, 0) != pdTRUE) break;
    const bool ev = strcmp(g_tx.type, "event") == 0;
    // A blocked Wi-Fi write can leave an old preview in the queue.
    if (strcmp(g_tx.type, "motion") == 0 && millis() - g_tx.at >= 250u) continue;
    publishHeld(false, g_tx.at, failed);
    if (!failed) {
      snprintf(topic_, sizeof(topic_), "%s/%s/%s", TOPIC_ROOT, devId_, g_tx.type);
      failed = !g_mqtt.publish(topic_, (const uint8_t*)g_tx.json, g_tx.len, g_tx.retain != 0);
      if (!failed && ev) trackSent(g_tx.json, g_tx.len, g_tx.at);
    }
    if (failed) {
      if (ev)
        holdEvent(g_tx.json, g_tx.len, g_tx.at);  // kept for the next connect
      else
        ++dropped_;
    }
  }
  // The rest of the held events (held just before mqttUp_ was set, or while
  // txQ was full) once nothing older waits in txQ.
  if (!failed && uxQueueMessagesWaiting(txQ_) == 0) publishHeld(true, 0, failed);
  if (failed) linkBroken();
}

// MQTT callback: runs inside g_mqtt.loop() in the network task. Copies the
// payload into rxQ for loop(). A site/env payload is a contract "env" message
// ({"v":1,"type":"env",...}); core::parseCommand() treats it as cmd "env", so
// it is passed on as it is. Our own event topic is the delivery receipt for
// g_unacked and never goes to the app.
void NetLink::onMessage(char* topic, uint8_t* payload, unsigned int len) {
  NetLink* self = g_self;
  if (!self || !self->rxQ_) return;
  if (strcmp(topic, self->evTopic_) == 0) {
    if (g_unacked.ackThrough(payload, len)) self->echoWaitFrom_ = millis();  // progress: restart the wait
    return;
  }
  if (len >= sizeof(g_rx)) {
    self->netLog("mqtt message on %s too long (%u bytes), dropped", topic, len);
    return;
  }
  memcpy(g_rx, payload, len);
  g_rx[len] = 0;
  if (xQueueSend(self->rxQ_, g_rx, 0) != pdTRUE) self->netLog("command queue full, dropped");
}

bool NetLink::enqueue(const char* type, const char* json, size_t len, bool retain) {
  if (!enabled_ || !txQ_) return false;
  if (len >= JSON_OUT_BUF) {
    ++dropped_;
    return false;
  }
  if (!mqttUp_) {
    // MQTT down: an event is held for the next connect; telemetry / status
    // would be stale by then (the app sends a fresh status after a connect).
    if (strcmp(type, "event") != 0) return false;
    holdEvent(json, len, millis());
    return true;
  }
  // Drop the optional preview if anything else is waiting. Keep space for
  // normal reports, status, and alarms even while the network task stalls.
  if (strcmp(type, "motion") == 0 && uxQueueMessagesWaiting(txQ_) != 0) return false;
  static TxItem item;  // loop() side scratch (keeps 1 KB off the loop stack)
  snprintf(item.type, sizeof(item.type), "%s", type);
  item.retain = retain ? 1 : 0;
  item.len = (uint16_t)len;
  item.at = millis();
  memcpy(item.json, json, len);
  item.json[len] = 0;
  if (xQueueSend(txQ_, &item, 0) != pdTRUE) {
    // Full: the task is stuck writing into a stalled link (each write can block
    // ~10 s before the loss is seen). An event is held, never lost.
    if (strcmp(type, "event") == 0) {
      holdEvent(json, len, item.at);
      return true;
    }
    ++dropped_;
    return false;
  }
  return true;
}

bool NetLink::takeConnected() {
  if (!connectedFlag_) return false;
  connectedFlag_ = false;
  return true;
}

bool NetLink::takeLog(char* out, size_t n) {
  if (!logQ_ || n < LOG_LINE) return false;
  return xQueueReceive(logQ_, out, 0) == pdTRUE;
}

bool NetLink::rssi(int& dbm) {
  if (!enabled_ || !wifiUp_) return false;
  dbm = rssi_;
  return true;
}

bool NetLink::ip(char* out, size_t n) {
  if (!enabled_ || !wifiUp_ || n == 0) return false;
  char tmp[sizeof(ip_)];
  portENTER_CRITICAL(&g_ipMux);
  memcpy(tmp, ip_, sizeof(tmp));
  portEXIT_CRITICAL(&g_ipMux);
  tmp[sizeof(tmp) - 1] = 0;
  snprintf(out, n, "%s", tmp);
  return out[0] != 0;
}

}  // namespace drv
