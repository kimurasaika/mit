// max30102_ppg.h - MAX30102 PPG (SparkFun MAX3010x library).
//
// Red + IR, 100 Hz sample rate with 4x on-chip averaging = 25 samples/s,
// LED pulse width 411 us (18-bit ADC), ADC full scale 16384 nA, LED current
// PPG_LED_AMPLITUDE (config.h). The chip FIFO holds 32 samples (1.28 s).
//
// read() hands out samples from a 64-sample ring that pull() fills from the
// chip FIFO at most every PPG_POLL_MS: the FIFO pointers are read once and
// exactly the pending samples are burst-read (the SparkFun library is used for
// setup only). Nothing is lost unless the FIFO itself overflowed (counted in
// lost()). If WR_PTR stops moving for 200 ms (brownout reset, NACK) the part is
// re-configured, at most once per second (reinits()).
#pragma once
#include <MAX30105.h>
#include <Wire.h>

#include "hal.h"

namespace drv {

class Max30102Ppg : public hal::IPpgSensor {
 public:
  explicit Max30102Ppg(TwoWire& w)
      : w_(w), ok_(false), head_(0), tail_(0), lastPoll_(0), lastWrChange_(0), lastReinit_(0), lastWr_(0xFF),
        lost_(0), total_(0), reinits_(0), last_{0, 0} {}
  bool begin() override;
  uint16_t sampleRateHz() override;
  size_t read(hal::PpgSample* out, size_t max) override;

  // bring-up / debug
  uint32_t lost() const { return lost_; }    // samples lost to FIFO overflow
  uint32_t total() const { return total_; }  // samples received since begin()
  hal::PpgSample last() const { return last_; }
  uint32_t reinits() const { return reinits_; }  // re-configurations after a stuck FIFO
  float dieTempC();                          // blocking (~30 ms), bring-up only

 private:
  bool configure();
  void checkStuck(uint32_t now);
  void pull();
  void burstRead(uint8_t n);
  void push(uint32_t red, uint32_t ir);
  TwoWire& w_;
  MAX30105 dev_;
  bool ok_;
  static const uint8_t kRing = 64;
  hal::PpgSample ring_[kRing];
  uint8_t head_, tail_;
  uint32_t lastPoll_, lastWrChange_, lastReinit_;
  uint8_t lastWr_;
  uint32_t lost_, total_, reinits_;
  hal::PpgSample last_;
};

}  // namespace drv
