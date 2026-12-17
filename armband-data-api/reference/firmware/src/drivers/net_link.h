// net_link.h - Wi-Fi + MQTT (PubSubClient) in its own FreeRTOS task.
//
// Why a task: PubSubClient::connect() and a TCP connect to an unreachable
// broker block for seconds, but the MAX30102 FIFO only holds 1.28 s of samples.
// So the network task owns WiFi + PubSubClient, and loop() only touches
// fixed-size queues (no heap after begin()):
//   loop() --enqueue(type, json)--> txQ --> task publishes <root>/<dev>/<type>
//   task (MQTT callback) --> rxQ --pollInbound(fn)--> loop() --> app.onCommand
//   task status / errors --> logQ --takeLog()--> loop() prints "# ..." on Serial
// Only loop() prints on Serial, so JSON lines are never interleaved.
//
// MQTT session: client id = device id, Last Will = retained
// {"v":1,"type":"status","dev":"<dev>","online":false} on <root>/<dev>/status.
// After every (re)connect takeConnected() returns true once; the main loop then
// sends a ping to the app, which publishes a fresh retained online status.
// Subscribes <root>/<dev>/cmd, (armband) <root>/site/env and <root>/<dev>/event
// (delivery receipts only, never passed to the app).
//
// Runtime network settings (lib/netcfg, NVS via net_config.*): Wi-Fi tries the
// saved networks newest first, then the compiled WIFI_SSID. MQTT host order:
// fixed (NVS) host > compiled MQTT_HOST > hub beacon (UDP NET_BEACON_PORT, read
// only while MQTT is down, auto mode only). "event" messages produced while
// MQTT is down (or while txQ is full) are held (NET_HOLD_EVENTS, oldest dropped
// first, none older than NET_HOLD_MAX_MS) and published in order right after
// the next connect, before anything newer. QoS 0 gives no delivery receipt, so
// the band also subscribes <root>/<dev>/event: a sent event counts as
// delivered once the broker sends it back; one still unconfirmed when the
// session dies is held and sent again (a rare duplicate beats a lost fall).
// A failed publish closes the session at once (no 10 s blocked writes).
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "config.h"
#include "netcfg.h"

namespace drv {

class EspClock;

class NetLink {
 public:
  NetLink();
  // Starts the task if Wi-Fi is configured (secrets.h or a saved network).
  // wantSiteEnv: armband.
  void begin(const char* devId, bool wantSiteEnv, EspClock* clock);
  bool enabled() const { return enabled_; }  // false = Serial-only build / no SSID
  bool mqttUp() const { return mqttUp_; }

  // Link state for "net_show" (copied, any task).
  struct Live {
    char host[netcfg::kHostMax + 1];  // MQTT host in use, "" = none known
    uint16_t port;
    const char* src;                  // "nvs" / "build" / "beacon" / ""
    bool wifiUp, mqttUp;
    char ip[16];                      // "" = no link
  };
  void live(Live& out);

  // ---- called from loop() only ----
  // Queue one message for MQTT. While MQTT is down or the queue is full an
  // "event" is held for the task (returns true); anything else is dropped
  // (returns false) then. Serial output is separate (EspOutput).
  bool enqueue(const char* type, const char* json, size_t len, bool retain);
  // Calls fn(line) for each received command / env payload.
  template <typename F>
  void pollInbound(F fn) {
    if (!rxQ_) return;
    for (int i = 0; i < NET_RXQ_DEPTH; ++i) {
      if (xQueueReceive(rxQ_, inLine_, 0) != pdTRUE) break;
      fn((const char*)inLine_);
    }
  }
  static const size_t kLogLine = 96;    // takeLog() buffer size
  bool takeConnected();                 // true once after each MQTT connect
  bool takeLog(char* out, size_t n);    // next network log line (out >= kLogLine bytes)
  bool rssi(int& dbm);                  // cached by the task, false = no link
  bool ip(char* out, size_t n);         // "192.168.1.23", false = no link
  uint32_t dropped() const { return dropped_; }

 private:
  static void taskEntry(void* arg);
  static void onMessage(char* topic, uint8_t* payload, unsigned int len);
  void run();
  void tryMqtt(uint32_t now);
  void drainTx();
  void setLinkState(bool wifiUp, bool mqttUp);
  void netLog(const char* fmt, ...);
  void startWifi(int cand, uint32_t now);
  void wifiRetry(uint32_t now);
  void useHost(uint32_t now, bool soon);
  void beaconPoll(uint32_t now);
  void beaconClose();
  void stashTx();
  void requeueUnacked();
  void trackSent(const char* json, size_t len, uint32_t at);
  void linkBroken();
  int publishHeld(bool all, uint32_t before, bool& failed);
  void holdEvent(const char* json, size_t len, uint32_t at);

  bool enabled_, wantEnv_, echoSub_;  // echoSub_: task only, own event topic subscribed this session
  volatile bool mqttUp_, wifiUp_, connectedFlag_;
  volatile int rssi_;
  char devId_[DEV_ID_MAX];
  char ip_[16];
  char willTopic_[64], willMsg_[96], cmdTopic_[64], envTopic_[64], evTopic_[64], topic_[64];
  EspClock* clock_;
  uint32_t wifiKickAt_, wifiBackoff_, mqttNextAt_, mqttBackoff_, rssiAt_, echoWaitFrom_;
  volatile uint32_t dropped_;
  QueueHandle_t txQ_, rxQ_, logQ_;
  TaskHandle_t task_;
  char inLine_[CMD_LINE_MAX];  // loop() side scratch for pollInbound
  // Runtime network settings: copied at begin(), then owned by the task.
  netcfg::Config cfg_;
  netcfg::Candidate cands_[netcfg::kMaxCandidates];  // Wi-Fi try order
  int nCands_, cand_;
  bool joinFail_, serverSet_;
  netcfg::HostChooser hosts_;
  int udp_;  // beacon socket, -1 = closed
  uint32_t beaconRetryAt_;
  char hostLive_[netcfg::kHostMax + 1];  // for live(): guarded like ip_
  uint16_t portLive_;
  netcfg::HostSrc srcLive_;
};

}  // namespace drv
