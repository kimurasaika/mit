#include "safeflow_monitor.h"

#include <math.h>

namespace core {

void SafeflowMonitor::reset() {
  task_.reset();
  chk_.reset();
  last_[0] = last_[1] = last_[2] = 0;
  haveLast_ = false;
  same_ = 0;
}

void SafeflowMonitor::resetTask() { task_.reset(); }

void SafeflowMonitor::pushImu(float ax, float ay, float az, float gRef) {
  if (haveLast_ && ax == last_[0] && ay == last_[1] && az == last_[2]) {
    if (same_ < 0xFFFFFFF0u) ++same_;
  } else {
    same_ = 0;
  }
  last_[0] = ax;
  last_[1] = ay;
  last_[2] = az;
  haveLast_ = true;

  // Same calibration as core::Motion, then |a| scaled to the still band's 1 g.
  const float g = (gRef > 0.5f && gRef < 1.5f) ? gRef : 1.0f;
  task_.push((ax - ACC_OFFSET_X_G) / ACC_GAIN_X / g, (ay - ACC_OFFSET_Y_G) / ACC_GAIN_Y / g,
             (az - ACC_OFFSET_Z_G) / ACC_GAIN_Z / g);
}

const char* SafeflowMonitor::taskName() const {
  const int t = task_.task();
  if (t == safeflow::TaskBending) return nullptr;  // upper arm: arm raised, not a trunk bend
  return safeflow::taskName(t);
}

uint16_t SafeflowMonitor::check(float hrTrusted, float skin, float air) {
  uint16_t f = chk_.update(hrTrusted, skin, air, NAN);  // the IMU test is ours (raw samples)
  const uint32_t frozenN = (uint32_t)SF_IMU_FROZEN_S * (1000u / IMU_PERIOD_MS);
  if (haveLast_ && same_ + 1 >= frozenN) f |= safeflow::CHK_IMU_STUCK;
  return f;
}

}  // namespace core
