// test_netcfg - runtime network config (lib/netcfg): saved Wi-Fi slots and try
// order, USB config commands and their reply lines, hub beacon parsing, MQTT
// host choice, and the ring that holds events while MQTT is down.
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "netcfg.h"

using namespace netcfg;

void setUp() {}
void tearDown() {}

namespace {

LinkInfo noLink() {
  LinkInfo li;
  li.buildSsid = "";
  li.host = "";
  li.port = 0;
  li.src = "";
  li.wifiUp = li.mqttUp = false;
  li.ip = "";
  return li;
}

// Parses + applies one line, returns the reply text.
Outcome run(Config& cfg, const char* line, char* reply, const LinkInfo& li) {
  Command c;
  TEST_ASSERT_TRUE_MESSAGE(parseCommand(line, c), line);
  return apply(cfg, c, li, reply, kReplyMax);
}

Outcome run(Config& cfg, const char* line, char* reply) { return run(cfg, line, reply, noLink()); }

}  // namespace

// ---------------------------------------------------------------- config ----
void test_add_fills_slots_then_replaces_oldest() {
  Config c;
  c.clear();
  char ev[40];
  TEST_ASSERT_EQUAL(0, addWifi(c, "A", "password1", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL(1, addWifi(c, "B", "", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL(2, addWifi(c, "C", "password3", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL_STRING("", ev);
  TEST_ASSERT_EQUAL(3, c.count());
  // same ssid: same slot, new password, becomes the newest
  TEST_ASSERT_EQUAL(0, addWifi(c, "A", "password9", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL_STRING("password9", c.wifi[0].pass);
  TEST_ASSERT_EQUAL_STRING("", ev);
  // full: the oldest (B) goes
  TEST_ASSERT_EQUAL(1, addWifi(c, "D", "password4", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL_STRING("B", ev);
  TEST_ASSERT_EQUAL_STRING("D", c.wifi[1].ssid);
  TEST_ASSERT_EQUAL(-1, addWifi(c, "", "password4", ev, sizeof(ev)));
  TEST_ASSERT_EQUAL(-1, addWifi(c, "E", "short", ev, sizeof(ev)));
}

void test_del_and_clear() {
  Config c;
  c.clear();
  addWifi(c, "A", "", nullptr, 0);
  addWifi(c, "B", "", nullptr, 0);
  TEST_ASSERT_EQUAL(-1, delWifi(c, "Z"));
  TEST_ASSERT_EQUAL(0, delWifi(c, "A"));
  TEST_ASSERT_EQUAL(1, c.count());
  TEST_ASSERT_EQUAL(0, addWifi(c, "C", "", nullptr, 0));  // first free slot
  TEST_ASSERT_EQUAL(2, clearWifi(c));
  TEST_ASSERT_EQUAL(0, c.count());
}

void test_candidates_newest_first_then_build() {
  Config c;
  c.clear();
  addWifi(c, "Old", "password1", nullptr, 0);
  addWifi(c, "Mid", "password2", nullptr, 0);
  addWifi(c, "New", "password3", nullptr, 0);
  addWifi(c, "Old", "password1", nullptr, 0);  // re-added: now the newest
  Candidate cand[kMaxCandidates];
  int n = candidates(c, "Build", "buildpass", cand, kMaxCandidates);
  TEST_ASSERT_EQUAL(4, n);
  TEST_ASSERT_EQUAL_STRING("Old", cand[0].ssid);
  TEST_ASSERT_EQUAL_STRING("New", cand[1].ssid);
  TEST_ASSERT_EQUAL_STRING("Mid", cand[2].ssid);
  TEST_ASSERT_EQUAL_STRING("Build", cand[3].ssid);
  TEST_ASSERT_EQUAL(-1, cand[3].slot);
  // compiled network = exact copy of a saved one: tried once
  n = candidates(c, "Mid", "password2", cand, kMaxCandidates);
  TEST_ASSERT_EQUAL(3, n);
  // same ssid, other password: both kept (saved first)
  n = candidates(c, "Mid", "other-pass", cand, kMaxCandidates);
  TEST_ASSERT_EQUAL(4, n);
  // nothing saved, nothing compiled
  Config e;
  e.clear();
  TEST_ASSERT_EQUAL(0, candidates(e, "", "", cand, kMaxCandidates));
  TEST_ASSERT_EQUAL(1, candidates(e, "Build", "", cand, kMaxCandidates));
}

void test_sanitize_drops_bad_values() {
  Config c;
  c.clear();
  strcpy(c.wifi[0].ssid, "Good");
  strcpy(c.wifi[0].pass, "password1");
  strcpy(c.wifi[1].ssid, "Bad");
  strcpy(c.wifi[1].pass, "short");
  c.wifi[2].ssid[0] = 0x01;
  strcpy(c.host, "bad host");
  c.port = 0;
  sanitize(c);
  TEST_ASSERT_EQUAL_STRING("Good", c.wifi[0].ssid);
  TEST_ASSERT_EQUAL_STRING("", c.wifi[1].ssid);
  TEST_ASSERT_EQUAL_STRING("", c.wifi[2].ssid);
  TEST_ASSERT_EQUAL_STRING("", c.host);
  TEST_ASSERT_EQUAL(1883, c.port);
}

void test_checks() {
  TEST_ASSERT_NULL(checkPass(""));
  TEST_ASSERT_NULL(checkPass("12345678"));
  TEST_ASSERT_EQUAL_STRING("pass_too_short", checkPass("1234567"));
  char hex[65];
  memset(hex, 'a', 64);
  hex[64] = 0;
  TEST_ASSERT_NULL(checkPass(hex));
  hex[3] = 'z';
  TEST_ASSERT_EQUAL_STRING("bad_pass", checkPass(hex));
  char longp[70];
  memset(longp, 'a', 65);
  longp[65] = 0;
  TEST_ASSERT_EQUAL_STRING("pass_too_long", checkPass(longp));
  TEST_ASSERT_EQUAL_STRING("ssid_too_long", checkSsid("123456789012345678901234567890123"));
  TEST_ASSERT_NULL(checkSsid("12345678901234567890123456789012"));
  TEST_ASSERT_NULL(checkSsid("\xe0\xb8\x97\xe0\xb8\xb2\xe0\xb8\xa3\xe0\xb9\x8c"));  // Thai UTF-8
  TEST_ASSERT_EQUAL_STRING("bad_ssid", checkSsid("a\tb"));
  TEST_ASSERT_NULL(checkHost("172.20.10.11"));
  TEST_ASSERT_NULL(checkHost("my-pc.local"));
  TEST_ASSERT_EQUAL_STRING("bad_host", checkHost("1.2.3.4:1883"));
  TEST_ASSERT_EQUAL_STRING("bad_host", checkHost("tcp://x"));
  TEST_ASSERT_EQUAL_STRING("missing_host", checkHost(""));
}

// --------------------------------------------------------------- commands ---
void test_not_config_lines_go_to_app() {
  Command c;
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"env\",\"ta_c\":31}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"cmd\":\"wifi_addx\"}", c));
  TEST_ASSERT_FALSE(parseCommand("not json", c));
  TEST_ASSERT_FALSE(parseCommand("", c));
  TEST_ASSERT_FALSE(parseCommand(nullptr, c));
  // a config name inside another value is not a config command
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"pattern\":\"\\\"cmd\\\":\\\"net_show\\\"\"}", c));
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"x\":{\"cmd\":\"net_show\"}}", c));
  TEST_ASSERT_EQUAL(CMD_NONE, c.kind);
}

void test_parse_commands() {
  Command c;
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"net_show\"}", c));
  TEST_ASSERT_EQUAL(CMD_SHOW, c.kind);
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_TRUE(parseCommand("{ \"cmd\" : \"wifi_add\", \"ssid\":\"Tart\", \"pass\":\"secret123\" }", c));
  TEST_ASSERT_EQUAL(CMD_WIFI_ADD, c.kind);
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("Tart", c.ssid);
  TEST_ASSERT_EQUAL_STRING("secret123", c.pass);
  TEST_ASSERT_TRUE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"wifi_clear\"}", c));
  TEST_ASSERT_EQUAL(CMD_WIFI_CLEAR, c.kind);
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"mqtt_set\",\"host\":\"auto\"}", c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("", c.host);
  TEST_ASSERT_EQUAL(1883, c.port);
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"mqtt_set\",\"host\":\"172.20.10.11\",\"port\":1884}", c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("172.20.10.11", c.host);
  TEST_ASSERT_EQUAL(1884, c.port);
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"net_reset\"}", c));
  TEST_ASSERT_EQUAL(CMD_RESET, c.kind);
}

void test_parse_longest_command_fits_arena() {
  char ssid[33], pass[65], line[300];
  memset(ssid, 'S', 32);
  ssid[32] = 0;
  memset(pass, 'a', 64);  // 64 hex digits
  pass[64] = 0;
  snprintf(line, sizeof(line), "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"wifi_add\",\"ssid\":\"%s\",\"pass\":\"%s\"}", ssid,
           pass);
  Command c;
  TEST_ASSERT_TRUE(parseCommand(line, c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING(ssid, c.ssid);
  TEST_ASSERT_EQUAL_STRING(pass, c.pass);
  // a config command padded far beyond any real one stays a config command
  // (valid or "too_long"), never passed on to the app
  char big[520];
  int n = snprintf(big, sizeof(big), "{\"cmd\":\"net_show\"");
  for (int i = 0; n < 480; ++i) n += snprintf(big + n, sizeof(big) - n, ",\"k%d\":\"x%dxxxxxxxxxxxxxxx\"", i, i);
  snprintf(big + n, sizeof(big) - n, "}");
  TEST_ASSERT_TRUE(parseCommand(big, c));
  TEST_ASSERT_EQUAL(CMD_SHOW, c.kind);
}

void test_parse_errors() {
  struct {
    const char* line;
    const char* err;
  } cases[] = {
      {"{\"cmd\":\"wifi_add\",\"pass\":\"secret123\"}", "missing_ssid"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\"}", "missing_pass"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"\",\"pass\":\"\"}", "empty_ssid"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\",\"pass\":\"1234\"}", "pass_too_short"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":42,\"pass\":\"\"}", "missing_ssid"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"123456789012345678901234567890123\",\"pass\":\"\"}", "ssid_too_long"},
      {"{\"cmd\":\"wifi_del\"}", "missing_ssid"},
      {"{\"cmd\":\"mqtt_set\"}", "missing_host"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"a b\"}", "bad_host"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"1.2.3.4\",\"port\":0}", "bad_port"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"1.2.3.4\",\"port\":70000}", "bad_port"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"1.2.3.4\",\"port\":\"1883\"}", "bad_port"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"1.2.3.4\",\"port\":18.5}", "bad_port"},
      {"{\"cmd\":\"net_show\"", "bad_json"},
      // \u0000 would cut the value (saved as "" = open network / "Ta"), a lone
      // surrogate is dropped by the parser: never saved as something else
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\",\"pass\":\"\\u0000goodpass\"}", "bad_pass"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"Ta\\u0000rt\",\"pass\":\"\"}", "bad_ssid"},
      {"{\"cmd\":\"wifi_del\",\"ssid\":\"Ta\\u0000rt\"}", "bad_ssid"},
      {"{\"cmd\":\"mqtt_set\",\"host\":\"1.2.3.4\\u0000x\"}", "bad_host"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"A\\ud800\",\"pass\":\"\"}", "bad_json"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"A\\ud800B\",\"pass\":\"\"}", "bad_json"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"A\\udc00\",\"pass\":\"\"}", "bad_json"},
      {"{\"cmd\":\"wifi_add\",\"ssid\":\"A\\ud800\\u0041\",\"pass\":\"\"}", "bad_json"},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    Command c;
    TEST_ASSERT_TRUE_MESSAGE(parseCommand(cases[i].line, c), cases[i].line);
    TEST_ASSERT_NOT_NULL_MESSAGE(c.err, cases[i].line);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(cases[i].err, c.err, cases[i].line);
  }
}

void test_parse_escapes_kept() {
  Command c;
  // a valid surrogate pair (U+1F600) is one UTF-8 character
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"wifi_add\",\"ssid\":\"A\\ud83d\\ude00\",\"pass\":\"\"}", c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("A\xf0\x9f\x98\x80", c.ssid);
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"wifi_add\",\"ssid\":\"\\u0054art\",\"pass\":\"\"}", c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("Tart", c.ssid);
  // an escaped backslash: "\\ud800" is the text \ud800, not an escape
  TEST_ASSERT_TRUE(parseCommand("{\"cmd\":\"wifi_add\",\"ssid\":\"\\\\ud800\",\"pass\":\"\"}", c));
  TEST_ASSERT_NULL(c.err);
  TEST_ASSERT_EQUAL_STRING("\\ud800", c.ssid);
  // a lone surrogate in a non-config line still goes to the app
  TEST_ASSERT_FALSE(parseCommand("{\"v\":1,\"type\":\"cmd\",\"cmd\":\"vibrate\",\"x\":\"\\ud800\"}", c));
}

void test_replies_never_contain_password() {
  Config cfg;
  cfg.clear();
  char reply[kReplyMax];
  Outcome o = run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\",\"pass\":\"topsecret99\"}", reply);
  TEST_ASSERT_TRUE(o.ok);
  TEST_ASSERT_TRUE(o.save);
  TEST_ASSERT_FALSE(o.restart);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_add slot=0 ssid=\"Tart\"", reply);
  TEST_ASSERT_NULL(strstr(reply, "topsecret99"));
  run(cfg, "{\"cmd\":\"net_show\"}", reply);
  TEST_ASSERT_NULL(strstr(reply, "topsecret99"));
  // an invalid password is not echoed either
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\",\"pass\":\"abc\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg err wifi_add pass_too_short", reply);
}

void test_reply_lines() {
  Config cfg;
  cfg.clear();
  char reply[kReplyMax];
  Outcome o = run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"A\",\"pass\":\"\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_add slot=0 ssid=\"A\"", reply);
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"B\",\"pass\":\"\"}", reply);
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"C\",\"pass\":\"\"}", reply);
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"D\",\"pass\":\"\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_add slot=0 ssid=\"D\" dropped=\"A\"", reply);
  o = run(cfg, "{\"cmd\":\"wifi_del\",\"ssid\":\"C\"}", reply);
  TEST_ASSERT_TRUE(o.save);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_del slot=2 ssid=\"C\"", reply);
  o = run(cfg, "{\"cmd\":\"wifi_del\",\"ssid\":\"C\"}", reply);
  TEST_ASSERT_FALSE(o.ok);
  TEST_ASSERT_FALSE(o.save);
  TEST_ASSERT_EQUAL_STRING("netcfg err wifi_del not_found", reply);
  run(cfg, "{\"cmd\":\"mqtt_set\",\"host\":\"172.20.10.11\",\"port\":1883}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok mqtt_set host=172.20.10.11 port=1883", reply);
  TEST_ASSERT_EQUAL_STRING("172.20.10.11", cfg.host);
  run(cfg, "{\"cmd\":\"mqtt_set\",\"host\":\"auto\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok mqtt_set host=auto port=1883", reply);
  TEST_ASSERT_TRUE(cfg.autoHost());
  o = run(cfg, "{\"cmd\":\"wifi_clear\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_clear removed=2", reply);
  o = run(cfg, "{\"cmd\":\"net_reset\"}", reply);
  TEST_ASSERT_TRUE(o.restart);
  TEST_ASSERT_FALSE(o.save);
  TEST_ASSERT_EQUAL_STRING("netcfg ok net_reset restarting", reply);
  o = run(cfg, "{\"cmd\":\"mqtt_set\",\"host\":\"x y\"}", reply);
  TEST_ASSERT_FALSE(o.ok);
  TEST_ASSERT_EQUAL_STRING("netcfg err mqtt_set bad_host", reply);
}

void test_show_line() {
  Config cfg;
  cfg.clear();
  char reply[kReplyMax];
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"Tart\",\"pass\":\"password1\"}", reply);
  LinkInfo li = noLink();
  li.buildSsid = "Tart";
  li.host = "172.20.10.11";
  li.port = 1883;
  li.src = "beacon";
  li.wifiUp = li.mqttUp = true;
  li.ip = "172.20.10.2";
  Outcome o = run(cfg, "{\"cmd\":\"net_show\"}", reply, li);
  TEST_ASSERT_TRUE(o.ok);
  TEST_ASSERT_FALSE(o.save);
  TEST_ASSERT_EQUAL_STRING(
      "netcfg show wifi0=\"Tart\" wifi1=- wifi2=- build=\"Tart\" mqtt=auto port=1883 "
      "now=172.20.10.11:1883(beacon) wifi=up mqtt=up ip=172.20.10.2",
      reply);
  Config empty;
  empty.clear();
  formatShow(empty, noLink(), reply, sizeof(reply));
  TEST_ASSERT_EQUAL_STRING(
      "netcfg show wifi0=- wifi1=- wifi2=- build=- mqtt=auto port=1883 now=- wifi=down mqtt=down ip=-", reply);
}

void test_show_escapes_quotes() {
  Config cfg;
  cfg.clear();
  char reply[kReplyMax];
  run(cfg, "{\"cmd\":\"wifi_add\",\"ssid\":\"a\\\"b\\\\c\",\"pass\":\"\"}", reply);
  TEST_ASSERT_EQUAL_STRING("netcfg ok wifi_add slot=0 ssid=\"a\\\"b\\\\c\"", reply);
}

void test_show_longest_fits() {
  Config cfg;
  cfg.clear();
  char ssid[33];
  memset(ssid, '"', 32);  // worst case: every byte escaped
  ssid[32] = 0;
  for (int i = 0; i < kSlots; ++i) {
    strcpy(cfg.wifi[i].ssid, ssid);
    cfg.wifi[i].ssid[0] = (char)('a' + i);
  }
  memset(cfg.host, 'h', kHostMax);
  cfg.host[kHostMax] = 0;
  cfg.port = 65535;
  LinkInfo li = noLink();
  li.buildSsid = ssid;
  li.host = cfg.host;
  li.port = 65535;
  li.src = "beacon";
  li.ip = "255.255.255.255";
  char reply[kReplyMax];
  formatShow(cfg, li, reply, sizeof(reply));
  TEST_ASSERT_TRUE(strlen(reply) < kReplyMax - 1);
  TEST_ASSERT_NOT_NULL(strstr(reply, " ip=255.255.255.255"));
}

// ----------------------------------------------------------------- beacon ---
void test_beacon() {
  uint16_t port = 0;
  const char* ok = "SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1";
  TEST_ASSERT_TRUE(parseBeacon(ok, strlen(ok), "safedor/v1", port));
  TEST_ASSERT_EQUAL(1883, port);
  const char* crlf = "SAFEFLOW-HUB 1 root=safedor/v1 mqtt=1884 extra=1\r\n";
  TEST_ASSERT_TRUE(parseBeacon(crlf, strlen(crlf), "safedor/v1", port));
  TEST_ASSERT_EQUAL(1884, port);
  const char* bad[] = {
      "SAFEFLOW-HUB 2 mqtt=1883 root=safedor/v1",  // other version
      "SAFEFLOW-HUB 1 mqtt=1883 root=other/v1",    // other root
      "SAFEFLOW-HUB 1 mqtt=1883",                  // no root
      "SAFEFLOW-HUB 1 root=safedor/v1",            // no port
      "SAFEFLOW-HUB 1 mqtt=0 root=safedor/v1",
      "SAFEFLOW-HUB 1 mqtt=65536 root=safedor/v1",
      "SAFEFLOW-HUB 1 mqtt=18x3 root=safedor/v1",
      "safeflow-hub 1 mqtt=1883 root=safedor/v1",
      "SAFEFLOW-HUB 1mqtt=1883 root=safedor/v1",
      "",
  };
  for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
    TEST_ASSERT_FALSE_MESSAGE(parseBeacon(bad[i], strlen(bad[i]), "safedor/v1", port), bad[i]);
  const char nul[] = "SAFEFLOW-HUB 1 mqtt=1883\0 root=safedor/v1";
  TEST_ASSERT_FALSE(parseBeacon(nul, sizeof(nul) - 1, "safedor/v1", port));
  char big[400];
  memset(big, ' ', sizeof(big));
  memcpy(big, ok, strlen(ok));
  TEST_ASSERT_FALSE(parseBeacon(big, sizeof(big), "safedor/v1", port));
}

// ------------------------------------------------------------ host choice ---
void test_host_fixed_nvs_wins() {
  HostChooser h;
  h.init("10.0.0.5", 1884, "192.168.43.10", 1883);
  TEST_ASSERT_EQUAL(SRC_NVS, h.src());
  TEST_ASSERT_EQUAL_STRING("10.0.0.5", h.host());
  TEST_ASSERT_EQUAL(1884, h.port());
  TEST_ASSERT_FALSE(h.wantsBeacon());
  TEST_ASSERT_FALSE(h.onBeacon("172.20.10.11", 1883));
  TEST_ASSERT_FALSE(h.onConnectFail());
  TEST_ASSERT_FALSE(h.onConnectFail());
  TEST_ASSERT_EQUAL(SRC_NVS, h.src());
}

void test_host_build_then_beacon_after_two_fails() {
  HostChooser h;
  h.init("", 1883, "192.168.43.10", 1883);
  TEST_ASSERT_EQUAL(SRC_BUILD, h.src());
  TEST_ASSERT_TRUE(h.wantsBeacon());
  TEST_ASSERT_FALSE(h.onBeacon("172.20.10.11", 1885));  // compiled host not failed yet
  TEST_ASSERT_EQUAL(SRC_BUILD, h.src());
  TEST_ASSERT_FALSE(h.onConnectFail());  // 1 fail
  TEST_ASSERT_TRUE(h.onConnectFail());   // 2 fails in a row -> beacon
  TEST_ASSERT_EQUAL(SRC_BEACON, h.src());
  TEST_ASSERT_EQUAL_STRING("172.20.10.11", h.host());
  TEST_ASSERT_EQUAL(1885, h.port());
  TEST_ASSERT_FALSE(h.onBeacon("172.20.10.11", 1885));  // same beacon: no change
  TEST_ASSERT_TRUE(h.onBeacon("172.20.10.12", 1885));   // PC moved
  TEST_ASSERT_EQUAL_STRING("172.20.10.12", h.host());
  TEST_ASSERT_FALSE(h.onConnectFail());  // beacon host failing: keep it
  // new Wi-Fi link: compiled host first again, beacon forgotten
  h.onWifiUp();
  TEST_ASSERT_EQUAL(SRC_BUILD, h.src());
}

void test_host_fail_count_resets_on_success() {
  HostChooser h;
  h.init("", 1883, "192.168.43.10", 1883);
  h.onConnectFail();
  h.onConnectOk();
  TEST_ASSERT_FALSE(h.onConnectFail());  // only 1 in a row
  TEST_ASSERT_FALSE(h.onBeacon("172.20.10.11", 1883));
  TEST_ASSERT_EQUAL(SRC_BUILD, h.src());
  TEST_ASSERT_TRUE(h.onConnectFail());
  TEST_ASSERT_EQUAL(SRC_BEACON, h.src());
}

void test_host_build_keeps_trying_without_beacon() {
  HostChooser h;
  h.init("", 1883, "192.168.43.10", 1883);
  for (int i = 0; i < 5; ++i) TEST_ASSERT_FALSE(h.onConnectFail());
  TEST_ASSERT_EQUAL(SRC_BUILD, h.src());
  TEST_ASSERT_TRUE(h.onBeacon("172.20.10.11", 1883));  // already failed >= 2: beacon wins at once
  TEST_ASSERT_EQUAL(SRC_BEACON, h.src());
}

void test_host_none_until_beacon() {
  HostChooser h;
  h.init("", 1883, "", 1883);
  TEST_ASSERT_EQUAL(SRC_NONE, h.src());
  TEST_ASSERT_EQUAL_STRING("", h.host());
  TEST_ASSERT_TRUE(h.onBeacon("172.20.10.11", 1883));
  TEST_ASSERT_EQUAL(SRC_BEACON, h.src());
  TEST_ASSERT_EQUAL_STRING("beacon", srcName(h.src()));
  h.onWifiUp();
  TEST_ASSERT_EQUAL(SRC_NONE, h.src());
}

// ------------------------------------------------------------ held events ---
const uint32_t kAge = 600000;  // NET_HOLD_MAX_MS

void test_ring_order_and_overflow() {
  static HeldRing<8, 64> r;  // NET_HOLD_EVENTS = 8
  char buf[64];
  size_t len = 0;
  uint32_t at = 0;
  TEST_ASSERT_TRUE(r.empty());
  TEST_ASSERT_FALSE(r.pop(buf, sizeof(buf), len, at, 0, kAge));
  for (int i = 0; i < 11; ++i) {
    char m[16];
    const int n = snprintf(m, sizeof(m), "{\"seq\":%d}", i);
    TEST_ASSERT_TRUE(r.push(m, (size_t)n, 1000u + (uint32_t)i));
  }
  TEST_ASSERT_EQUAL(8, (int)r.size());
  TEST_ASSERT_EQUAL(3, (int)r.dropped());  // 0, 1, 2 dropped (oldest first)
  for (int i = 3; i < 11; ++i) {
    char want[16];
    snprintf(want, sizeof(want), "{\"seq\":%d}", i);
    TEST_ASSERT_TRUE(r.pop(buf, sizeof(buf), len, at, 5000, kAge));
    TEST_ASSERT_EQUAL_STRING(want, buf);
    TEST_ASSERT_EQUAL(strlen(want), len);
    TEST_ASSERT_EQUAL_UINT32(1000u + (uint32_t)i, at);
  }
  TEST_ASSERT_TRUE(r.empty());
}

void test_ring_push_front_and_limits() {
  static HeldRing<3, 16> r;
  char buf[16];
  size_t len = 0;
  uint32_t at = 0;
  r.push("b", 1, 10);
  r.push("c", 1, 20);
  TEST_ASSERT_TRUE(r.pushFront("a", 1, 5));  // a failed publish goes back first
  TEST_ASSERT_FALSE(r.pushFront("z", 1, 1));  // full: the returned (oldest) one is dropped
  TEST_ASSERT_EQUAL(1, (int)r.dropped());
  r.pop(buf, sizeof(buf), len, at, 30, kAge);
  TEST_ASSERT_EQUAL_STRING("a", buf);
  TEST_ASSERT_EQUAL_UINT32(5, at);
  r.pop(buf, sizeof(buf), len, at, 30, kAge);
  TEST_ASSERT_EQUAL_STRING("b", buf);
  TEST_ASSERT_FALSE(r.push("0123456789abcdef", 16, 30));  // >= MaxLen: refused
  TEST_ASSERT_EQUAL(1, (int)r.size());
  char tiny[1];
  TEST_ASSERT_FALSE(r.pop(tiny, sizeof(tiny), len, at, 30, kAge));  // out too small: kept
  TEST_ASSERT_EQUAL(1, (int)r.size());
  r.clear();
  TEST_ASSERT_TRUE(r.empty());
}

void test_ring_drops_stale_events() {
  static HeldRing<8, 32> r;
  char buf[32];
  size_t len = 0;
  uint32_t at = 0;
  const uint32_t t0 = 0xFFFFF000u;  // millis() wraps during the outage
  r.push("old1", 4, t0);
  r.push("old2", 4, t0 + 2);
  r.push("new", 3, t0 + kAge);
  const uint32_t now = t0 + kAge + 5;  // old1 / old2 are older than kAge, new is 5 ms old
  TEST_ASSERT_TRUE(r.pop(buf, sizeof(buf), len, at, now, kAge));
  TEST_ASSERT_EQUAL_STRING("new", buf);
  TEST_ASSERT_EQUAL(2, (int)r.dropped());
  TEST_ASSERT_TRUE(r.empty());
  r.push("x", 1, now);
  TEST_ASSERT_FALSE(r.pop(buf, sizeof(buf), len, at, now + kAge + 1, kAge));  // all stale
  TEST_ASSERT_TRUE(r.empty());
  TEST_ASSERT_EQUAL(3, (int)r.dropped());
}

void test_ring_insert_keeps_stamp_order() {
  static HeldRing<4, 16> r;
  char buf[16];
  size_t len = 0;
  uint32_t at = 0;
  const uint32_t t0 = 0xFFFFFFF0u;  // millis() wraps in between
  TEST_ASSERT_TRUE(r.insert("c", 1, t0 + 30));
  TEST_ASSERT_TRUE(r.insert("a", 1, t0 + 10));   // older: goes first
  TEST_ASSERT_TRUE(r.insert("b", 1, t0 + 20));   // in between
  TEST_ASSERT_TRUE(r.insert("c2", 2, t0 + 30));  // same stamp: after the earlier one
  TEST_ASSERT_FALSE(r.insert("z", 1, t0));       // full and the oldest: it is the one dropped
  TEST_ASSERT_EQUAL(1, (int)r.dropped());
  TEST_ASSERT_TRUE(r.insert("d", 1, t0 + 40));   // full: the oldest ("a") is dropped
  TEST_ASSERT_EQUAL(2, (int)r.dropped());
  TEST_ASSERT_TRUE(r.frontAt(at, t0 + 50, kAge));
  TEST_ASSERT_EQUAL_UINT32(t0 + 20, at);
  const char* want[] = {"b", "c", "c2", "d"};
  for (int i = 0; i < 4; ++i) {
    TEST_ASSERT_TRUE(r.pop(buf, sizeof(buf), len, at, t0 + 50, kAge));
    TEST_ASSERT_EQUAL_STRING(want[i], buf);
  }
  TEST_ASSERT_FALSE(r.frontAt(at, t0 + 50, kAge));
  r.insert("old", 3, 0);
  TEST_ASSERT_FALSE(r.frontAt(at, kAge + 1, kAge));  // stale: dropped by frontAt too
  TEST_ASSERT_TRUE(r.empty());
}

void test_ring_ack_through() {
  static HeldRing<4, 16> r;
  r.push("e1", 2, 1);
  r.push("e2", 2, 2);
  r.push("e3", 2, 3);
  TEST_ASSERT_FALSE(r.ackThrough("xx", 2));  // not ours (retained / other client): nothing removed
  TEST_ASSERT_FALSE(r.ackThrough("e", 1));
  TEST_ASSERT_FALSE(r.ackThrough(nullptr, 0));
  TEST_ASSERT_EQUAL(3, (int)r.size());
  TEST_ASSERT_TRUE(r.ackThrough("e2", 2));  // e2 back: e1 (sent before it) is delivered too
  TEST_ASSERT_EQUAL(1, (int)r.size());
  TEST_ASSERT_TRUE(r.ackThrough("e3", 2));
  TEST_ASSERT_TRUE(r.empty());
  TEST_ASSERT_EQUAL(0, (int)r.dropped());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_add_fills_slots_then_replaces_oldest);
  RUN_TEST(test_del_and_clear);
  RUN_TEST(test_candidates_newest_first_then_build);
  RUN_TEST(test_sanitize_drops_bad_values);
  RUN_TEST(test_checks);
  RUN_TEST(test_not_config_lines_go_to_app);
  RUN_TEST(test_parse_commands);
  RUN_TEST(test_parse_longest_command_fits_arena);
  RUN_TEST(test_parse_errors);
  RUN_TEST(test_parse_escapes_kept);
  RUN_TEST(test_replies_never_contain_password);
  RUN_TEST(test_reply_lines);
  RUN_TEST(test_show_line);
  RUN_TEST(test_show_escapes_quotes);
  RUN_TEST(test_show_longest_fits);
  RUN_TEST(test_beacon);
  RUN_TEST(test_host_fixed_nvs_wins);
  RUN_TEST(test_host_build_then_beacon_after_two_fails);
  RUN_TEST(test_host_fail_count_resets_on_success);
  RUN_TEST(test_host_build_keeps_trying_without_beacon);
  RUN_TEST(test_host_none_until_beacon);
  RUN_TEST(test_ring_order_and_overflow);
  RUN_TEST(test_ring_push_front_and_limits);
  RUN_TEST(test_ring_drops_stale_events);
  RUN_TEST(test_ring_insert_keeps_stamp_order);
  RUN_TEST(test_ring_ack_through);
  return UNITY_END();
}
