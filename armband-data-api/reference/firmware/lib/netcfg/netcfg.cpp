#include "netcfg.h"

#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

namespace netcfg {

namespace {

// ---------------------------------------------------------------- arena -----
// Bump allocator over a static buffer (same idea as lib/core's): command
// parsing never touches the heap. Reset before each parse.
class Arena : public ArduinoJson::Allocator {
 public:
  Arena() : used_(0), last_(nullptr) {}
  void reset() {
    used_ = 0;
    last_ = nullptr;
  }
  void* allocate(size_t size) override {
    const size_t sz = align(size);
    if (used_ + kHdr + sz > sizeof(buf_)) return nullptr;
    uint8_t* p = buf_ + used_ + kHdr;
    memcpy(p - kHdr, &sz, sizeof(sz));
    used_ += kHdr + sz;
    last_ = p;
    return p;
  }
  void deallocate(void* ptr) override {
    if (ptr && ptr == last_) {
      used_ = (size_t)((uint8_t*)ptr - buf_) - kHdr;
      last_ = nullptr;
    }
  }
  void* reallocate(void* ptr, size_t newSize) override {
    if (!ptr) return allocate(newSize);
    const size_t sz = align(newSize);
    size_t old;
    memcpy(&old, (uint8_t*)ptr - kHdr, sizeof(old));
    if (ptr == last_) {
      const size_t start = (size_t)((uint8_t*)ptr - buf_);
      if (start + sz > sizeof(buf_)) return nullptr;
      memcpy((uint8_t*)ptr - kHdr, &sz, sizeof(sz));
      used_ = start + sz;
      return ptr;
    }
    if (sz <= old) return ptr;
    void* q = allocate(newSize);
    if (!q) return nullptr;
    memcpy(q, ptr, old);
    return q;
  }

 private:
  static const size_t kHdr = 8;
  static size_t align(size_t n) { return (n + 7u) & ~(size_t)7u; }
  alignas(8) uint8_t buf_[2048];  // a full-length wifi_add needs < 1.3 KB (test_netcfg)
  size_t used_;
  void* last_;
};

Arena g_arena;

const char* const kNames[] = {"net_show", "wifi_add", "wifi_del", "wifi_clear", "mqtt_set", "net_reset"};
const CmdKind kKinds[] = {CMD_SHOW, CMD_WIFI_ADD, CMD_WIFI_DEL, CMD_WIFI_CLEAR, CMD_MQTT_SET, CMD_RESET};
const int kNameCount = 6;

void copyStr(char* dst, size_t n, const char* src) {
  if (!n) return;
  size_t i = 0;
  if (src)
    for (; i + 1 < n && src[i]; ++i) dst[i] = src[i];
  dst[i] = 0;
}

bool isCtl(unsigned char ch) { return ch < 0x20 || ch == 0x7f; }
bool isHex(char ch) { return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F'); }

// Cheap pre-check without parsing: the value of a "cmd" key, if it is one of
// the config command names. A match inside another string only costs a parse.
const char* scanName(const char* line) {
  if (!line) return nullptr;
  for (const char* p = strstr(line, "\"cmd\""); p; p = strstr(p + 5, "\"cmd\"")) {
    const char* q = p + 5;
    while (*q == ' ' || *q == '\t') ++q;
    if (*q != ':') continue;
    ++q;
    while (*q == ' ' || *q == '\t') ++q;
    if (*q != '"') continue;
    ++q;
    for (int i = 0; i < kNameCount; ++i) {
      const size_t l = strlen(kNames[i]);
      if (strncmp(q, kNames[i], l) == 0 && q[l] == '"') return kNames[i];
    }
  }
  return nullptr;
}

unsigned hexVal(char ch) {
  return ch <= '9' ? (unsigned)(ch - '0') : (unsigned)((ch | 0x20) - 'a' + 10);
}

// true when the raw JSON text has a \uD800-\uDBFF escape not followed at once
// by a \uDC00-\uDFFF escape, or a low one without a high one before it.
// ArduinoJson drops such a lone surrogate without an error, so a config value
// would change silently ("A\ud800" saved as "A").
bool loneSurrogate(const char* s) {
  bool high = false;  // the previous token was a high-surrogate escape
  for (const char* p = s; *p;) {
    if (*p != '\\') {
      if (high) return true;
      ++p;
      continue;
    }
    if (p[1] == 'u' && isHex(p[2]) && isHex(p[3]) && isHex(p[4]) && isHex(p[5])) {
      const unsigned v = (hexVal(p[2]) << 12) | (hexVal(p[3]) << 8) | (hexVal(p[4]) << 4) | hexVal(p[5]);
      const bool hi = v >= 0xD800u && v <= 0xDBFFu;
      const bool lo = v >= 0xDC00u && v <= 0xDFFFu;
      if (lo != high) return true;  // low without high, or high not followed by low
      high = hi;
      p += 6;
      continue;
    }
    if (high) return true;
    p += p[1] ? 2 : 1;  // \\ \" \n ...: the escaped char is not an escape start
  }
  return high;
}

// A string value as text: nullptr when it holds a NUL (\u0000 in the JSON),
// which would cut the C string and change the value without an error.
const char* wholeStr(JsonVariantConst v) {
  const JsonString s = v.as<JsonString>();
  if (!s.c_str() || strlen(s.c_str()) != s.size()) return nullptr;
  return s.c_str();
}

// Appends text to out[n] at *pos (always NUL-terminated, cut when full).
void put(char* out, size_t n, size_t* pos, const char* s) {
  while (*s && *pos + 1 < n) out[(*pos)++] = *s++;
  out[*pos] = 0;
}

void putf(char* out, size_t n, size_t* pos, const char* fmt, unsigned v) {
  char tmp[64];
  snprintf(tmp, sizeof(tmp), fmt, v);
  put(out, n, pos, tmp);
}

// "ssid" with \" and \\ escaped and control bytes as '?'; UTF-8 bytes as they are.
void putQuoted(char* out, size_t n, size_t* pos, const char* s) {
  put(out, n, pos, "\"");
  for (; *s; ++s) {
    const unsigned char ch = (unsigned char)*s;
    char esc[3] = {0, 0, 0};
    if (ch == '"' || ch == '\\') {
      esc[0] = '\\';
      esc[1] = (char)ch;
    } else {
      esc[0] = isCtl(ch) ? '?' : (char)ch;
    }
    put(out, n, pos, esc);
  }
  put(out, n, pos, "\"");
}

void putSsidOrDash(char* out, size_t n, size_t* pos, const char* s) {
  if (s && s[0])
    putQuoted(out, n, pos, s);
  else
    put(out, n, pos, "-");
}

}  // namespace

// ---------------------------------------------------------------- config ----
void Config::clear() {
  memset(this, 0, sizeof(*this));
  port = kDefaultPort;
}

int Config::count() const {
  int k = 0;
  for (int i = 0; i < kSlots; ++i)
    if (wifi[i].ssid[0]) ++k;
  return k;
}

uint32_t Config::nextStamp() const {
  uint32_t m = 0;
  for (int i = 0; i < kSlots; ++i)
    if (wifi[i].ssid[0] && wifi[i].stamp > m) m = wifi[i].stamp;
  return m + 1;
}

const char* checkSsid(const char* s) {
  if (!s || !s[0]) return "empty_ssid";
  const size_t l = strlen(s);
  if (l > kSsidMax) return "ssid_too_long";
  for (size_t i = 0; i < l; ++i)
    if (isCtl((unsigned char)s[i])) return "bad_ssid";
  return nullptr;
}

const char* checkPass(const char* s) {
  if (!s) return "missing_pass";
  const size_t l = strlen(s);
  if (l == 0) return nullptr;  // open network
  if (l > kPassMax) return "pass_too_long";
  if (l < 8) return "pass_too_short";
  for (size_t i = 0; i < l; ++i) {
    if (isCtl((unsigned char)s[i])) return "bad_pass";
    if (l == kPassMax && !isHex(s[i])) return "bad_pass";  // 64 chars = raw PSK in hex
  }
  return nullptr;
}

const char* checkHost(const char* s) {
  if (!s || !s[0]) return "missing_host";
  const size_t l = strlen(s);
  if (l > kHostMax) return "host_too_long";
  for (size_t i = 0; i < l; ++i) {
    const char ch = s[i];
    const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '.' ||
                    ch == '-' || ch == '_';
    if (!ok) return "bad_host";
  }
  if (s[0] == '.' || s[0] == '-' || s[l - 1] == '.' || s[l - 1] == '-') return "bad_host";
  return nullptr;
}

void sanitize(Config& c) {
  for (int i = 0; i < kSlots; ++i) {
    WifiSlot& w = c.wifi[i];
    w.ssid[kSsidMax] = 0;
    w.pass[kPassMax] = 0;
    if (checkSsid(w.ssid) || checkPass(w.pass)) memset(&w, 0, sizeof(w));
  }
  c.host[kHostMax] = 0;
  if (c.host[0] && checkHost(c.host)) c.host[0] = 0;
  if (c.port == 0) c.port = kDefaultPort;
}

int addWifi(Config& c, const char* ssid, const char* pass, char* evicted, size_t evictedN) {
  if (evicted && evictedN) evicted[0] = 0;
  if (checkSsid(ssid) || checkPass(pass)) return -1;
  const uint32_t stamp = c.nextStamp();
  int slot = -1;
  for (int i = 0; i < kSlots && slot < 0; ++i)
    if (strcmp(c.wifi[i].ssid, ssid) == 0) slot = i;
  for (int i = 0; i < kSlots && slot < 0; ++i)
    if (!c.wifi[i].ssid[0]) slot = i;
  if (slot < 0) {
    slot = 0;
    for (int i = 1; i < kSlots; ++i)
      if (c.wifi[i].stamp < c.wifi[slot].stamp) slot = i;
    if (evicted) copyStr(evicted, evictedN, c.wifi[slot].ssid);
  }
  WifiSlot& w = c.wifi[slot];
  memset(&w, 0, sizeof(w));
  copyStr(w.ssid, sizeof(w.ssid), ssid);
  copyStr(w.pass, sizeof(w.pass), pass);
  w.stamp = stamp;
  return slot;
}

int delWifi(Config& c, const char* ssid) {
  if (!ssid || !ssid[0]) return -1;
  for (int i = 0; i < kSlots; ++i) {
    if (strcmp(c.wifi[i].ssid, ssid) == 0) {
      memset(&c.wifi[i], 0, sizeof(c.wifi[i]));
      return i;
    }
  }
  return -1;
}

int clearWifi(Config& c) {
  const int n = c.count();
  memset(c.wifi, 0, sizeof(c.wifi));
  return n;
}

int candidates(const Config& c, const char* buildSsid, const char* buildPass, Candidate* out, int max) {
  int n = 0;
  bool used[kSlots] = {false, false, false};
  for (int k = 0; k < kSlots && n < max; ++k) {
    int best = -1;
    for (int i = 0; i < kSlots; ++i) {
      if (used[i] || !c.wifi[i].ssid[0]) continue;
      if (best < 0 || c.wifi[i].stamp > c.wifi[best].stamp) best = i;
    }
    if (best < 0) break;
    used[best] = true;
    out[n].ssid = c.wifi[best].ssid;
    out[n].pass = c.wifi[best].pass;
    out[n].slot = best;
    ++n;
  }
  if (buildSsid && buildSsid[0] && n < max) {
    const char* bp = buildPass ? buildPass : "";
    bool dup = false;
    for (int i = 0; i < n; ++i)
      if (strcmp(out[i].ssid, buildSsid) == 0 && strcmp(out[i].pass, bp) == 0) dup = true;
    if (!dup) {
      out[n].ssid = buildSsid;
      out[n].pass = bp;
      out[n].slot = -1;
      ++n;
    }
  }
  return n;
}

// --------------------------------------------------------------- commands ---
bool parseCommand(const char* line, Command& c) {
  memset(&c, 0, sizeof(c));
  c.port = kDefaultPort;
  const char* name = scanName(line);
  if (!name) return false;
  for (int i = 0; i < kNameCount; ++i)
    if (kNames[i] == name) c.kind = kKinds[i];
  c.name = name;

  g_arena.reset();
  JsonDocument doc(&g_arena);
  const DeserializationError err = deserializeJson(doc, line);
  if (err == DeserializationError::NoMemory) {
    c.err = "too_long";
    return true;
  }
  if (err || !doc.is<JsonObject>()) {
    c.err = "bad_json";
    return true;
  }
  JsonObjectConst o = doc.as<JsonObjectConst>();
  const char* cmd = o["cmd"].is<const char*>() ? o["cmd"].as<const char*>() : "";
  if (strcmp(cmd, name) != 0) {  // the pre-check matched text inside another value
    memset(&c, 0, sizeof(c));
    return false;
  }
  if (loneSurrogate(line)) {
    c.err = "bad_json";
    return true;
  }

  switch (c.kind) {
    case CMD_WIFI_ADD:
    case CMD_WIFI_DEL: {
      if (!o["ssid"].is<const char*>()) {
        c.err = "missing_ssid";
        return true;
      }
      const char* ssid = wholeStr(o["ssid"]);
      if (!ssid) {
        c.err = "bad_ssid";
        return true;
      }
      if ((c.err = checkSsid(ssid)) != nullptr) return true;
      copyStr(c.ssid, sizeof(c.ssid), ssid);
      if (c.kind == CMD_WIFI_DEL) return true;
      if (!o["pass"].is<const char*>()) {
        c.err = "missing_pass";
        return true;
      }
      const char* pass = wholeStr(o["pass"]);
      if (!pass) {
        c.err = "bad_pass";
        return true;
      }
      if ((c.err = checkPass(pass)) != nullptr) return true;
      copyStr(c.pass, sizeof(c.pass), pass);
      return true;
    }
    case CMD_MQTT_SET: {
      if (!o["host"].is<const char*>()) {
        c.err = "missing_host";
        return true;
      }
      const char* host = wholeStr(o["host"]);
      if (!host) {
        c.err = "bad_host";
        return true;
      }
      if (strcmp(host, "auto") != 0) {
        if ((c.err = checkHost(host)) != nullptr) return true;
        copyStr(c.host, sizeof(c.host), host);
      }
      if (!o["port"].isNull()) {
        const long p = o["port"].is<long>() ? o["port"].as<long>() : -1;
        if (p < 1 || p > 65535) {
          c.err = "bad_port";
          return true;
        }
        c.port = (uint16_t)p;
      }
      return true;
    }
    default:
      return true;
  }
}

void errReply(const char* cmd, const char* reason, char* out, size_t n) {
  snprintf(out, n, "netcfg err %s %s", cmd ? cmd : "?", reason ? reason : "failed");
}

void formatShow(const Config& cfg, const LinkInfo& li, char* out, size_t n) {
  size_t pos = 0;
  if (!n) return;
  out[0] = 0;
  put(out, n, &pos, "netcfg show");
  for (int i = 0; i < kSlots; ++i) {
    putf(out, n, &pos, " wifi%u=", (unsigned)i);
    putSsidOrDash(out, n, &pos, cfg.wifi[i].ssid);
  }
  put(out, n, &pos, " build=");
  putSsidOrDash(out, n, &pos, li.buildSsid);
  put(out, n, &pos, " mqtt=");
  put(out, n, &pos, cfg.host[0] ? cfg.host : "auto");
  putf(out, n, &pos, " port=%u", cfg.port);
  put(out, n, &pos, " now=");
  if (li.host && li.host[0]) {
    put(out, n, &pos, li.host);
    putf(out, n, &pos, ":%u", li.port);
    put(out, n, &pos, "(");
    put(out, n, &pos, li.src ? li.src : "");
    put(out, n, &pos, ")");
  } else {
    put(out, n, &pos, "-");
  }
  put(out, n, &pos, li.wifiUp ? " wifi=up" : " wifi=down");
  put(out, n, &pos, li.mqttUp ? " mqtt=up" : " mqtt=down");
  put(out, n, &pos, " ip=");
  put(out, n, &pos, li.ip && li.ip[0] ? li.ip : "-");
}

Outcome apply(Config& cfg, const Command& c, const LinkInfo& li, char* out, size_t n) {
  Outcome r = {false, false, false};
  size_t pos = 0;
  if (!n) return r;
  out[0] = 0;
  if (c.err) {
    errReply(c.name, c.err, out, n);
    return r;
  }
  switch (c.kind) {
    case CMD_SHOW:
      formatShow(cfg, li, out, n);
      r.ok = true;
      return r;
    case CMD_WIFI_ADD: {
      char evicted[kSsidMax + 1];
      const int slot = addWifi(cfg, c.ssid, c.pass, evicted, sizeof(evicted));
      if (slot < 0) {
        errReply(c.name, "bad_ssid", out, n);
        return r;
      }
      put(out, n, &pos, "netcfg ok wifi_add");
      putf(out, n, &pos, " slot=%u ssid=", (unsigned)slot);
      putQuoted(out, n, &pos, c.ssid);
      if (evicted[0]) {
        put(out, n, &pos, " dropped=");
        putQuoted(out, n, &pos, evicted);
      }
      r.ok = r.save = true;
      return r;
    }
    case CMD_WIFI_DEL: {
      const int slot = delWifi(cfg, c.ssid);
      if (slot < 0) {
        errReply(c.name, "not_found", out, n);
        return r;
      }
      put(out, n, &pos, "netcfg ok wifi_del");
      putf(out, n, &pos, " slot=%u ssid=", (unsigned)slot);
      putQuoted(out, n, &pos, c.ssid);
      r.ok = r.save = true;
      return r;
    }
    case CMD_WIFI_CLEAR:
      putf(out, n, &pos, "netcfg ok wifi_clear removed=%u", (unsigned)clearWifi(cfg));
      r.ok = r.save = true;
      return r;
    case CMD_MQTT_SET:
      copyStr(cfg.host, sizeof(cfg.host), c.host);
      cfg.port = c.port ? c.port : kDefaultPort;
      put(out, n, &pos, "netcfg ok mqtt_set host=");
      put(out, n, &pos, cfg.host[0] ? cfg.host : "auto");
      putf(out, n, &pos, " port=%u", cfg.port);
      r.ok = r.save = true;
      return r;
    case CMD_RESET:
      put(out, n, &pos, "netcfg ok net_reset restarting");
      r.ok = r.restart = true;
      return r;
    default:
      errReply(c.name, "unknown_cmd", out, n);
      return r;
  }
}

// ----------------------------------------------------------------- beacon ---
bool parseBeacon(const char* data, size_t len, const char* root, uint16_t& port) {
  static const char kHead[] = "SAFEFLOW-HUB 1 ";
  char buf[160];
  if (!data || !root || len >= sizeof(buf)) return false;
  memcpy(buf, data, len);
  buf[len] = 0;
  if (strlen(buf) != len) return false;  // embedded NUL
  while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n' || buf[len - 1] == ' ')) buf[--len] = 0;
  if (strncmp(buf, kHead, sizeof(kHead) - 1) != 0) return false;
  long p = -1;
  bool rootOk = false;
  char* next = buf + sizeof(kHead) - 1;
  while (*next) {
    char* tok = next;
    while (*next && *next != ' ') ++next;
    if (*next) *next++ = 0;  // cut the token; the next one starts after the space
    if (!*tok) continue;
    if (strncmp(tok, "mqtt=", 5) == 0) {
      const char* d = tok + 5;
      long v = 0;
      if (!*d || strlen(d) > 5) return false;
      for (; *d; ++d) {
        if (*d < '0' || *d > '9') return false;
        v = v * 10 + (*d - '0');
      }
      p = v;
    } else if (strncmp(tok, "root=", 5) == 0) {
      rootOk = strcmp(tok + 5, root) == 0;
      if (!rootOk) return false;
    }
  }
  if (!rootOk || p < 1 || p > 65535) return false;
  port = (uint16_t)p;
  return true;
}

// ------------------------------------------------------------ host choice ---
const char* srcName(HostSrc s) {
  switch (s) {
    case SRC_NVS:
      return "nvs";
    case SRC_BUILD:
      return "build";
    case SRC_BEACON:
      return "beacon";
    default:
      return "";
  }
}

HostChooser::HostChooser()
    : nvsPort_(kDefaultPort), buildPort_(kDefaultPort), beaconPort_(kDefaultPort), buildFails_(0), src_(SRC_NONE) {
  nvsHost_[0] = buildHost_[0] = beaconIp_[0] = 0;
}

void HostChooser::init(const char* nvsHost, uint16_t nvsPort, const char* buildHost, uint16_t buildPort) {
  copyStr(nvsHost_, sizeof(nvsHost_), nvsHost);
  copyStr(buildHost_, sizeof(buildHost_), buildHost);
  nvsPort_ = nvsPort ? nvsPort : kDefaultPort;
  buildPort_ = buildPort ? buildPort : kDefaultPort;
  beaconIp_[0] = 0;
  beaconPort_ = kDefaultPort;
  buildFails_ = 0;
  pick();
}

void HostChooser::pick() {
  if (nvsHost_[0])
    src_ = SRC_NVS;
  else if (buildHost_[0] && (buildFails_ < kBuildFailsForBeacon || !beaconIp_[0]))
    src_ = SRC_BUILD;
  else if (beaconIp_[0])
    src_ = SRC_BEACON;
  else
    src_ = SRC_NONE;
}

const char* HostChooser::host() const {
  switch (src_) {
    case SRC_NVS:
      return nvsHost_;
    case SRC_BUILD:
      return buildHost_;
    case SRC_BEACON:
      return beaconIp_;
    default:
      return "";
  }
}

uint16_t HostChooser::port() const {
  switch (src_) {
    case SRC_NVS:
      return nvsPort_;
    case SRC_BUILD:
      return buildPort_;
    case SRC_BEACON:
      return beaconPort_;
    default:
      return 0;
  }
}

void HostChooser::onWifiUp() {
  beaconIp_[0] = 0;
  buildFails_ = 0;
  pick();
}

void HostChooser::onConnectOk() {
  if (src_ == SRC_BUILD) buildFails_ = 0;
}

bool HostChooser::onConnectFail() {
  const HostSrc before = src_;
  if (src_ == SRC_BUILD && buildFails_ < 1000) ++buildFails_;
  pick();
  return src_ != before;
}

bool HostChooser::onBeacon(const char* ip, uint16_t port) {
  if (!wantsBeacon() || !ip || !ip[0] || strlen(ip) >= sizeof(beaconIp_) || port == 0) return false;
  const HostSrc before = src_;
  const bool same = strcmp(ip, beaconIp_) == 0 && port == beaconPort_;
  copyStr(beaconIp_, sizeof(beaconIp_), ip);
  beaconPort_ = port;
  pick();
  return src_ == SRC_BEACON && (before != SRC_BEACON || !same);
}

}  // namespace netcfg
