// device_id.h - device id: DEVICE_ID (per-env build flag) if it starts with
// "<prefix>-", else "<prefix>-" + the last 2 bytes of the Wi-Fi MAC in hex,
// e.g. "arm-3fa2". A DEVICE_ID of another role is ignored (logged on Serial).
#pragma once
#include <stddef.h>

namespace drv {

void makeDeviceId(const char* prefix, char* out, size_t n);

}  // namespace drv
