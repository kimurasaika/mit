// netcfg.h - runtime network settings for the band and the robot (pure logic:
// no Arduino, no FreeRTOS, no heap; ArduinoJson parses into a static arena).
//
// Lets a band join a new venue's Wi-Fi without reflashing:
//   - up to 3 saved Wi-Fi networks (NVS, src/drivers/net_config.*) tried newest
//     first, then the compiled WIFI_SSID (include/secrets.h) as the last fallback
//   - MQTT host "auto" (default) or a fixed host; host order: fixed (NVS) host >
//     compiled MQTT_HOST > hub beacon. In auto, a beacon replaces a compiled
//     host that failed >= 2 connects in a row, or is used when no host is known.
//   - config commands: JSON lines on USB Serial ONLY (never from MQTT: a network
//     peer must not redirect the band). Replies are log lines "# netcfg ...".
//   - hub beacon: UDP broadcast "SAFEFLOW-HUB 1 mqtt=<port> root=<root>" on
//     NET_BEACON_PORT; the band uses the packet's source IP.
//   - HeldRing: "event" messages produced while MQTT is down are held (oldest
//     dropped first, none older than NET_HOLD_MAX_MS) and published in order
//     after the next connect; so are events sent on a session that died before
//     the broker echoed them back (src/drivers/net_link.cpp).
//
// Reply lines (text after "# ", the firmware log prefix):
//   netcfg ok wifi_add slot=<0..2> ssid="<ssid>"[ dropped="<oldest ssid>"]
//   netcfg ok wifi_del slot=<0..2> ssid="<ssid>"
//   netcfg ok wifi_clear removed=<n>
//   netcfg ok mqtt_set host=auto|<host> port=<port>
//   netcfg ok net_reset restarting
//   netcfg show wifi0="<ssid>"|- wifi1=... wifi2=... build="<ssid>"|- mqtt=auto|<host>
//               port=<port> now=<host>:<port>(nvs|build|beacon)|- wifi=up|down mqtt=up|down ip=<ip>|-
//   netcfg err <cmd> <reason>
// SSIDs are printed in double quotes with \" and \\ escaped, control bytes as '?'.
// A Wi-Fi password is never printed, logged or published.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef NET_HOLD_EVENTS
#define NET_HOLD_EVENTS 8         // "event" messages held while MQTT is down
#endif
#ifndef NET_HOLD_MAX_MS
#define NET_HOLD_MAX_MS 600000UL  // a held event older than this is dropped, not sent (no stale fall alarm hours later)
#endif
#ifndef NET_BEACON_PORT
#define NET_BEACON_PORT 47883     // UDP port of the hub discovery beacon
#endif

namespace netcfg {

const int kSlots = 3;
const size_t kSsidMax = 32;      // bytes (802.11 limit)
const size_t kPassMax = 64;      // WPA2: 8..63 chars, or 64 hex digits
const size_t kHostMax = 63;
const uint16_t kDefaultPort = 1883;
const size_t kReplyMax = 640;    // reply buffer for every reply (net_show is the longest)
const int kBuildFailsForBeacon = 2;

// ---------------------------------------------------------------- config ----
struct WifiSlot {
  char ssid[kSsidMax + 1];  // "" = free slot
  char pass[kPassMax + 1];  // "" = open network
  uint32_t stamp;           // larger = added later (try order: newest first)
};

struct Config {
  WifiSlot wifi[kSlots];
  char host[kHostMax + 1];  // "" = auto
  uint16_t port;            // for the fixed host
  void clear();
  bool autoHost() const { return host[0] == 0; }
  int count() const;
  uint32_t nextStamp() const;  // newest stamp + 1
};

// nullptr = valid, else a reason token (used in "netcfg err <cmd> <reason>").
const char* checkSsid(const char* s);
const char* checkPass(const char* s);
const char* checkHost(const char* s);
// After loading from NVS: drops invalid slots / host, port 0 -> 1883.
void sanitize(Config& c);

// Same ssid: replaced in place (new password, becomes the newest). Else the
// first free slot; all full: the oldest slot is replaced and its ssid copied to
// evicted (else evicted = ""). Returns the slot, -1 if ssid / pass are invalid.
int addWifi(Config& c, const char* ssid, const char* pass, char* evicted, size_t evictedN);
int delWifi(Config& c, const char* ssid);  // slot removed, -1 = not saved
int clearWifi(Config& c);                  // number of slots removed

// Wi-Fi try order: saved networks newest first, then the compiled network
// (skipped when empty or an exact ssid + password copy of a saved one).
struct Candidate {
  const char* ssid;
  const char* pass;
  int slot;  // -1 = compiled (secrets.h)
};
const int kMaxCandidates = kSlots + 1;
int candidates(const Config& c, const char* buildSsid, const char* buildPass, Candidate* out, int max);

// --------------------------------------------------------------- commands ---
enum CmdKind { CMD_NONE = 0, CMD_SHOW, CMD_WIFI_ADD, CMD_WIFI_DEL, CMD_WIFI_CLEAR, CMD_MQTT_SET, CMD_RESET };

struct Command {
  CmdKind kind;
  const char* name;  // "net_show", "wifi_add", ... (static string)
  const char* err;   // nullptr = valid, else reason token
  char ssid[kSsidMax + 1];
  char pass[kPassMax + 1];
  char host[kHostMax + 1];  // mqtt_set: "" = auto
  uint16_t port;            // mqtt_set: 1883 when not given
};

// false: not a config command (give the line to the app). true: c.kind and
// c.name are set; c.err != nullptr when the command is invalid.
// A line is a config command when its "cmd" is one of the six names; other
// keys ("v", "type", ...) are ignored.
bool parseCommand(const char* line, Command& c);

// Live link state for net_show (strings never null; "" = none).
struct LinkInfo {
  const char* buildSsid;  // compiled WIFI_SSID
  const char* host;       // MQTT host in use
  uint16_t port;
  const char* src;        // "nvs" / "build" / "beacon"
  bool wifiUp, mqttUp;
  const char* ip;
};

struct Outcome {
  bool ok;       // false: reply is an "err" line, cfg unchanged
  bool save;     // cfg changed: store it (on failure send errReply(c, "nvs_failed"))
  bool restart;  // net_reset: restart after the reply is out
};
// Applies a parsed command to cfg and writes the reply (without "# ") to out.
Outcome apply(Config& cfg, const Command& c, const LinkInfo& li, char* out, size_t n);
void errReply(const char* cmd, const char* reason, char* out, size_t n);
void formatShow(const Config& cfg, const LinkInfo& li, char* out, size_t n);

// ----------------------------------------------------------------- beacon ---
// true for "SAFEFLOW-HUB 1 mqtt=<port> root=<root>" (tokens in any order, other
// tokens ignored, trailing CR/LF/space allowed) whose root equals `root`.
bool parseBeacon(const char* data, size_t len, const char* root, uint16_t& port);

// ------------------------------------------------------------ host choice ---
enum HostSrc { SRC_NONE = 0, SRC_NVS, SRC_BUILD, SRC_BEACON };
const char* srcName(HostSrc s);  // "nvs" / "build" / "beacon" / ""

class HostChooser {
 public:
  HostChooser();
  // nvsHost "" = auto. Strings are copied.
  void init(const char* nvsHost, uint16_t nvsPort, const char* buildHost, uint16_t buildPort);
  HostSrc src() const { return src_; }
  const char* host() const;  // "" when src() == SRC_NONE; stays valid until the next call
  uint16_t port() const;
  bool wantsBeacon() const { return nvsHost_[0] == 0; }  // auto mode only
  void onWifiUp();      // new link: forget the beacon, give the compiled host a fresh chance
  void onConnectOk();
  bool onConnectFail();  // true when the host to use changed
  // A valid beacon from ip (dotted quad) and port. true when the host to use changed.
  bool onBeacon(const char* ip, uint16_t port);

 private:
  void pick();
  char nvsHost_[kHostMax + 1], buildHost_[kHostMax + 1], beaconIp_[16];
  uint16_t nvsPort_, buildPort_, beaconPort_;
  int buildFails_;
  HostSrc src_;
};

// ------------------------------------------------------------ held events ---
// Fixed ring of JSON messages. Not thread-safe: the caller locks.
template <size_t Cap, size_t MaxLen>
class HeldRing {
 public:
  HeldRing() : head_(0), count_(0), dropped_(0) {}
  // Copies json (len < MaxLen), stamped with `at` (ms clock). Full: the oldest
  // entry is dropped first. false = too long (not stored, counted as dropped).
  bool push(const char* json, size_t len, uint32_t at) {
    if (!json || len >= MaxLen) {
      ++dropped_;
      return false;
    }
    if (count_ == Cap) {
      head_ = (head_ + 1) % Cap;
      --count_;
      ++dropped_;
    }
    set(items_[(head_ + count_) % Cap], json, len, at);
    ++count_;
    return true;
  }
  // Puts an entry back as the oldest (its publish failed). Full: it is the
  // oldest, so it is the one dropped.
  bool pushFront(const char* json, size_t len, uint32_t at) {
    if (!json || len >= MaxLen || count_ == Cap) {
      ++dropped_;
      return false;
    }
    head_ = (head_ + Cap - 1) % Cap;
    set(items_[head_], json, len, at);
    ++count_;
    return true;
  }
  // Puts an entry in stamp order (wrap-safe; after every entry with the same or
  // an older stamp), so events held from several places (loop(), the queue,
  // sent but unconfirmed) still go out oldest first. Use it instead of push /
  // pushFront when stamps can arrive out of order. Full: the oldest entry is
  // dropped (the new one, when it is the oldest: then false).
  bool insert(const char* json, size_t len, uint32_t at) {
    if (!json || len >= MaxLen) {
      ++dropped_;
      return false;
    }
    size_t k = count_;  // new position: after the last entry that is not newer
    while (k > 0 && (int32_t)(items_[(head_ + k - 1) % Cap].at - at) > 0) --k;
    if (count_ == Cap) {
      ++dropped_;
      if (k == 0) return false;
      head_ = (head_ + 1) % Cap;
      --count_;
      --k;
    }
    for (size_t i = count_; i > k; --i) {
      const Item& from = items_[(head_ + i - 1) % Cap];
      set(items_[(head_ + i) % Cap], from.json, from.len, from.at);
    }
    set(items_[(head_ + k) % Cap], json, len, at);
    ++count_;
    return true;
  }
  // Entries older than maxAgeMs at `now` are dropped (counted), then the
  // oldest entry's stamp. false = empty.
  bool frontAt(uint32_t& at, uint32_t now, uint32_t maxAgeMs) {
    dropStale(now, maxAgeMs);
    if (count_ == 0) return false;
    at = items_[head_].at;
    return true;
  }
  // Delivery receipt: the first entry equal to data[0..len) and every entry
  // older than it are removed (the broker sends a client's own messages back in
  // publish order). false = no entry matches, nothing removed.
  bool ackThrough(const void* data, size_t len) {
    if (!data) return false;
    for (size_t k = 0; k < count_; ++k) {
      const Item& it = items_[(head_ + k) % Cap];
      if (it.len == len && memcmp(it.json, data, len) == 0) {
        head_ = (head_ + k + 1) % Cap;
        count_ -= k + 1;
        return true;
      }
    }
    return false;
  }
  // Oldest entry -> out (NUL-terminated) and its stamp. Entries older than
  // maxAgeMs at `now` are dropped first (counted). false = empty or out too small.
  bool pop(char* out, size_t n, size_t& len, uint32_t& at, uint32_t now, uint32_t maxAgeMs) {
    dropStale(now, maxAgeMs);
    if (count_ == 0) return false;
    const Item& it = items_[head_];
    if (!out || n <= it.len) return false;
    memcpy(out, it.json, it.len + 1u);
    len = it.len;
    at = it.at;
    head_ = (head_ + 1) % Cap;
    --count_;
    return true;
  }
  size_t size() const { return count_; }
  bool empty() const { return count_ == 0; }
  uint32_t dropped() const { return dropped_; }
  void clear() { head_ = count_ = 0; }

 private:
  struct Item {
    uint32_t at;
    uint16_t len;
    char json[MaxLen];
  };
  static void set(Item& it, const char* json, size_t len, uint32_t at) {
    memcpy(it.json, json, len);
    it.json[len] = 0;
    it.len = (uint16_t)len;
    it.at = at;
  }
  void dropStale(uint32_t now, uint32_t maxAgeMs) {
    while (count_ > 0 && now - items_[head_].at > maxAgeMs) {
      head_ = (head_ + 1) % Cap;
      --count_;
      ++dropped_;
    }
  }
  Item items_[Cap];
  size_t head_, count_;
  uint32_t dropped_;
};

}  // namespace netcfg
