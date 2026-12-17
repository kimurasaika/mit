#include "net_config.h"

#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>
#include <string.h>

#include "net_link.h"
#include "secrets_cfg.h"

namespace drv {

namespace {

// One NVS blob (written atomically by NVS): magic + the whole config. Another
// magic or size (other firmware layout) reads as "nothing saved".
const char kNamespace[] = "safeflow_net";
const char kKey[] = "cfg";
const uint32_t kMagic = 0x314E4653u;  // "SFN1"

struct Blob {
  uint32_t magic;
  netcfg::Config cfg;
};

Blob g_blob;            // NVS read / write buffer
netcfg::Config g_saved;  // what NVS holds
netcfg::Config g_next;   // command scratch (copied to g_saved once stored)
netcfg::Command g_cmd;
char g_reply[netcfg::kReplyMax];
bool g_loaded = false;

#if !defined(SAFEDOR_NO_WIFI)
// Raw NVS API, not Preferences: Preferences logs an "[E] nvs_open failed:
// NOT_FOUND" line (and "nvs_get_blob len fail") on the USB port that carries
// the JSON lines on every boot of a board that never saved anything.
// (nvs_flash_init already ran in initArduino.)
void loadNvs(netcfg::Config& c) {
  c.clear();
  nvs_handle_t h;
  if (nvs_open(kNamespace, NVS_READONLY, &h) != ESP_OK) return;  // namespace not created yet: nothing saved
  size_t n = sizeof(g_blob);
  if (nvs_get_blob(h, kKey, &g_blob, &n) == ESP_OK && n == sizeof(g_blob) && g_blob.magic == kMagic) {
    c = g_blob.cfg;
    netcfg::sanitize(c);
  }
  nvs_close(h);
  memset(&g_blob, 0, sizeof(g_blob));
}

bool storeNvs(const netcfg::Config& c) {
  Preferences p;
  if (!p.begin(kNamespace, false)) return false;
  g_blob.magic = kMagic;
  g_blob.cfg = c;
  const bool ok = p.putBytes(kKey, &g_blob, sizeof(g_blob)) == sizeof(g_blob);
  p.end();
  memset(&g_blob, 0, sizeof(g_blob));
  return ok;
}
#endif

}  // namespace

const netcfg::Config& savedNetConfig() {
  if (!g_loaded) {
    g_loaded = true;
#if defined(SAFEDOR_NO_WIFI)
    g_saved.clear();
#else
    loadNvs(g_saved);
#endif
  }
  return g_saved;
}

bool netConfigCommand(const char* line, NetLink& net, hal::IOutput& out) {
  if (!netcfg::parseCommand(line, g_cmd)) return false;
#if defined(SAFEDOR_NO_WIFI)
  (void)net;
  netcfg::errReply(g_cmd.name, "no_wifi_build", g_reply, sizeof(g_reply));
  out.log(g_reply);
  memset(&g_cmd, 0, sizeof(g_cmd));
  return true;
#else
  NetLink::Live live;
  net.live(live);
  netcfg::LinkInfo li;
  li.buildSsid = WIFI_SSID;
  li.host = live.host;
  li.port = live.port;
  li.src = live.src;
  li.wifiUp = live.wifiUp;
  li.mqttUp = live.mqttUp;
  li.ip = live.ip;

  g_next = savedNetConfig();
  const netcfg::Outcome o = netcfg::apply(g_next, g_cmd, li, g_reply, sizeof(g_reply));
  if (o.save) {
    if (storeNvs(g_next))
      g_saved = g_next;
    else
      netcfg::errReply(g_cmd.name, "nvs_failed", g_reply, sizeof(g_reply));
  }
  memset(&g_cmd, 0, sizeof(g_cmd));  // no password copy left behind
  memset(&g_next, 0, sizeof(g_next));
  out.log(g_reply);
  if (o.restart) {
    Serial.flush();  // the reply line out before the restart
    delay(100);
    ESP.restart();
  }
  return true;
#endif
}

}  // namespace drv
