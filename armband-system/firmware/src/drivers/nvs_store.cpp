#include "nvs_store.h"

#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>

namespace drv {

size_t NvsStore::load(const char* key, void* buf, size_t max) {
  nvs_handle_t h;
  if (nvs_open(ns_, NVS_READONLY, &h) != ESP_OK) return 0;  // namespace not created yet: nothing saved
  size_t n = 0;
  size_t got = 0;
  if (nvs_get_blob(h, key, nullptr, &n) == ESP_OK && n > 0 && n <= max) {
    if (nvs_get_blob(h, key, buf, &n) == ESP_OK) got = n;
  }
  nvs_close(h);
  return got;
}

bool NvsStore::save(const char* key, const void* buf, size_t len) {
  Preferences p;
  if (!p.begin(ns_, false)) return false;
  const bool ok = p.putBytes(key, buf, len) == len;
  p.end();
  return ok;
}

bool NvsStore::erase(const char* key) {
  nvs_handle_t h;
  if (nvs_open(ns_, NVS_READONLY, &h) != ESP_OK) return true;  // never saved: nothing to erase
  size_t n = 0;
  const bool present = nvs_get_blob(h, key, nullptr, &n) == ESP_OK;
  nvs_close(h);
  if (!present) return true;
  Preferences p;
  if (!p.begin(ns_, false)) return false;
  const bool ok = p.remove(key);
  p.end();
  return ok;
}

}  // namespace drv
