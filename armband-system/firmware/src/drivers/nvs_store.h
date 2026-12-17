// nvs_store.h - hal::IStore on the ESP32's NVS flash (calibration blobs).
//
// One namespace (default "safeflow_cal", next to the Wi-Fi list in "safeflow_net").
// load() uses the raw NVS API so a board that never saved anything prints no
// "[E] nvs_open failed: NOT_FOUND" line on the USB port that carries the JSON lines
// (same reason as net_config.cpp); save() / erase() use Preferences. NVS writes are
// atomic per key and take a few ms: called only when a calibration step ends.
#pragma once
#include <stddef.h>

#include "hal.h"

namespace drv {

class NvsStore : public hal::IStore {
 public:
  explicit NvsStore(const char* ns = "safeflow_cal") : ns_(ns) {}
  size_t load(const char* key, void* buf, size_t max) override;
  bool save(const char* key, const void* buf, size_t len) override;
  bool erase(const char* key) override;

 private:
  const char* ns_;
};

}  // namespace drv
