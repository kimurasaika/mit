// sensor_pick.h - use whichever of two parts is fitted, behind one HAL interface.
//
// The armband supports two motion sensors (MPU6050 board, or the Grove LIS3DHTR
// accelerometer in the organizer kit) and two air sensors (SHT31, or the Grove
// DHT20). The firmware cannot know which one the team plugged in, so these
// wrappers try the first part, then the second, every time begin() is called
// (ArmbandApp calls imu->begin() again after the IMU goes stale).
// Header-only, no Arduino: the PC tests use it with fakes.
#pragma once
#include "hal.h"

namespace core {

class PickImu : public hal::IImu {
 public:
  PickImu(hal::IImu& first, const char* firstName, hal::IImu& second, const char* secondName)
      : a_(first), b_(second), aName_(firstName), bName_(secondName), cur_(nullptr), curName_("none") {}
  bool begin() override {
    cur_ = nullptr;
    curName_ = "none";
    if (a_.begin()) {
      cur_ = &a_;
      curName_ = aName_;
    } else if (b_.begin()) {
      cur_ = &b_;
      curName_ = bName_;
    }
    return cur_ != nullptr;
  }
  bool read(hal::ImuSample& out) override { return cur_ != nullptr && cur_->read(out); }
  const char* name() const { return curName_; }       // part found by the last begin(), or "none"
  bool usingFirst() const { return cur_ == &a_; }
  bool usingSecond() const { return cur_ == &b_; }

 private:
  hal::IImu& a_;
  hal::IImu& b_;
  const char* aName_;
  const char* bName_;
  hal::IImu* cur_;
  const char* curName_;
};

class PickAmbient : public hal::IAmbientSensor {
 public:
  PickAmbient(hal::IAmbientSensor& first, const char* firstName, hal::IAmbientSensor& second, const char* secondName)
      : a_(first), b_(second), aName_(firstName), bName_(secondName), cur_(nullptr), curName_("none") {}
  bool begin() override {
    cur_ = nullptr;
    curName_ = "none";
    if (a_.begin()) {
      cur_ = &a_;
      curName_ = aName_;
    } else if (b_.begin()) {
      cur_ = &b_;
      curName_ = bName_;
    }
    return cur_ != nullptr;
  }
  bool read(float& celsius, float& rh) override { return cur_ != nullptr && cur_->read(celsius, rh); }
  const char* name() const { return curName_; }
  bool usingFirst() const { return cur_ == &a_; }
  bool usingSecond() const { return cur_ == &b_; }

 private:
  hal::IAmbientSensor& a_;
  hal::IAmbientSensor& b_;
  const char* aName_;
  const char* bName_;
  hal::IAmbientSensor* cur_;
  const char* curName_;
};

}  // namespace core
