// board.h - shared ESP32 start-up helpers for the three mains.
#pragma once
#include <Arduino.h>

namespace drv {

// USB Serial (USB Serial/JTAG CDC on the XIAO C3/S3) at 115200, with buffers
// large enough for a few telemetry lines. txTimeoutMs bounds how long one write
// may wait when the PC is not reading (a band must not stall on Serial).
// waitForHostMs: wait up to this long for a terminal so boot lines are seen.
void serialBegin(uint32_t waitForHostMs, uint32_t txTimeoutMs);
// I2C on the PINS of config.h at I2C_CLOCK_HZ, 20 ms bus timeout.
void i2cBegin();
// "# ..." banner: firmware, board, device id, pins, network mode.
void printBanner(const char* role, const char* devId, bool netEnabled);

}  // namespace drv
