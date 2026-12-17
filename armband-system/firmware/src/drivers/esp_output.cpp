#include "esp_output.h"

#include <stdio.h>
#include <string.h>

#include "net_link.h"

namespace drv {

size_t EspOutput::patchIp(const char* json, size_t len) {
  char ip[16];
  if (!net_ || !net_->ip(ip, sizeof(ip))) return 0;
  static const char kNull[] = "\"ip\":null";
  const char* at = strstr(json, kNull);
  if (!at) return 0;
  (void)len;
  const int head = (int)(at - json);
  const int n = snprintf(buf_, sizeof(buf_), "%.*s\"ip\":\"%s\"%s", head, json, ip, at + sizeof(kNull) - 1);
  if (n <= 0 || (size_t)n >= sizeof(buf_)) return 0;
  return (size_t)n;
}

void EspOutput::publish(const char* type, const char* json) {
  if (!json) return;
  size_t len = strlen(json);
  const bool status = strcmp(type, "status") == 0;
  if (status) {
    const size_t n = patchIp(json, len);
    if (n) {
      json = buf_;
      len = n;
    }
  }
  serialLine(json, len);
  if (net_) net_->enqueue(type, json, len, status);
}

void EspOutput::serialLine(const char* json, size_t len) {
  // One write call per line, so a full TX buffer drops whole lines, never halves.
  if (len + 1 > sizeof(line_)) return;
  memcpy(line_, json, len);
  line_[len] = '\n';
  s_.write((const uint8_t*)line_, len + 1);
}

void EspOutput::log(const char* text) {
  const int n = snprintf(line_, sizeof(line_), "# %s\n", text);
  if (n > 0) s_.write((const uint8_t*)line_, (size_t)n < sizeof(line_) ? (size_t)n : sizeof(line_) - 1);
}

}  // namespace drv
