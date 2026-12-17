// serial_lines.h - non-blocking line reader for the USB Serial port.
// Commands from the hub arrive as one JSON object per line.
#pragma once
#include <Arduino.h>

#include "config.h"

namespace drv {

class SerialLines {
 public:
  SerialLines() : len_(0), overflow_(false) {}

  // Calls fn(line) for every complete line that starts with '{'. Reads at most
  // 256 bytes per call so a flood cannot stall loop(). Never blocks.
  template <typename F>
  void poll(Stream& s, F fn) {
    for (int i = 0; i < 256 && s.available() > 0; ++i) {
      const int c = s.read();
      if (c < 0) break;
      if (c == '\n' || c == '\r') {
        if (len_ > 0 && !overflow_) {
          buf_[len_] = 0;
          const char* p = buf_;
          while (*p == ' ' || *p == '\t') ++p;
          if (*p == '{') fn(p);
        }
        len_ = 0;
        overflow_ = false;
      } else if (len_ < sizeof(buf_) - 1) {
        buf_[len_++] = (char)c;
      } else {
        overflow_ = true;  // line too long: dropped up to the next newline
      }
    }
  }

 private:
  char buf_[CMD_LINE_MAX];
  size_t len_;
  bool overflow_;
};

}  // namespace drv
