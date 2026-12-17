#include "max30102_ppg.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"

namespace drv {

namespace {
const uint8_t ADDR = 0x57;          // MAX30102 7-bit address (fixed)
const uint8_t REG_FIFO_WR_PTR = 0x04;  // then 0x05 OVF_COUNTER, 0x06 FIFO_RD_PTR
const uint8_t REG_FIFO_DATA = 0x07;
const uint8_t BYTES_PER_SAMPLE = 6; // red 3 + IR 3 (LED mode 2)
const uint32_t STUCK_MS = 200;      // WR_PTR unchanged this long (5 samples) = part reset / hung
const uint32_t REINIT_EVERY_MS = 1000;
}  // namespace

bool Max30102Ppg::begin() {
  ok_ = false;
  head_ = tail_ = 0;
  lost_ = total_ = 0;
  reinits_ = 0;
  if (!configure()) return false;
  ok_ = true;
  return true;
}

// Part setup without touching the sample ring or the counters (also used to
// recover a part that stopped sampling, e.g. after a brownout reset).
bool Max30102Ppg::configure() {
  // begin() checks the part id (0x15) and sets the I2C clock.
  if (!dev_.begin(w_, I2C_CLOCK_HZ, ADDR)) return false;
  // setup(powerLevel, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange):
  // soft reset, FIFO averaging + rollover, LED mode 2 (red + IR), rates, clears the FIFO.
  dev_.setup(PPG_LED_AMPLITUDE, PPG_SAMPLE_AVG, 2, PPG_SAMPLE_RATE, PPG_PULSE_WIDTH_US, PPG_ADC_RANGE_NA);
  dev_.setPulseAmplitudeRed(PPG_LED_RED_AMPLITUDE);
  dev_.setPulseAmplitudeIR(PPG_LED_AMPLITUDE);
  dev_.clearFIFO();
  lastPoll_ = lastWrChange_ = lastReinit_ = millis();
  lastWr_ = 0xFF;
  return true;
}

uint16_t Max30102Ppg::sampleRateHz() { return (uint16_t)(PPG_SAMPLE_RATE / PPG_SAMPLE_AVG); }

void Max30102Ppg::push(uint32_t red, uint32_t ir) {
  const uint8_t next = (uint8_t)((head_ + 1) % kRing);
  if (next == tail_) {  // app not reading: drop the oldest
    tail_ = (uint8_t)((tail_ + 1) % kRing);
    ++lost_;
  }
  ring_[head_].red = red;
  ring_[head_].ir = ir;
  head_ = next;
  last_.red = red;
  last_.ir = ir;
  ++total_;
}

void Max30102Ppg::burstRead(uint8_t n) {
  // Same transfer as SparkFun check(), but straight into our 64-sample ring.
  const uint8_t perChunk = 120 / BYTES_PER_SAMPLE;  // stays inside the Wire buffer (128)
  while (n > 0) {
    const uint8_t k = n > perChunk ? perChunk : n;
    w_.beginTransmission(ADDR);
    w_.write(REG_FIFO_DATA);
    if (w_.endTransmission(false) != 0) return;
    const uint8_t want = (uint8_t)(k * BYTES_PER_SAMPLE);
    if (w_.requestFrom(ADDR, want) != want) {
      while (w_.available()) w_.read();
      return;
    }
    for (uint8_t i = 0; i < k; ++i) {
      uint8_t b[BYTES_PER_SAMPLE];
      for (uint8_t j = 0; j < BYTES_PER_SAMPLE; ++j) b[j] = (uint8_t)w_.read();  // MSB first
      const uint32_t red = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
      const uint32_t ir = ((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5];
      push(red & 0x3FFFF, ir & 0x3FFFF);  // 18-bit ADC
    }
    n = (uint8_t)(n - k);
  }
}

// A part that browned out comes back in shutdown/reset defaults and stops
// sampling: WR_PTR freezes. A part that NACKs looks the same. Either way the
// read() stream stops; after STUCK_MS the part is re-configured (at most once
// per REINIT_EVERY_MS). The app also nulls hr after PPG_STALE_MS without data.
void Max30102Ppg::checkStuck(uint32_t now) {
  if (now - lastWrChange_ < STUCK_MS || now - lastReinit_ < REINIT_EVERY_MS) return;
  lastReinit_ = now;
  ++reinits_;
  if (configure()) lastWrChange_ = millis();
}

void Max30102Ppg::pull() {
  const uint32_t now = millis();
  // WR_PTR, OVF_COUNTER, RD_PTR in one 3-byte read.
  uint8_t p[3];
  w_.beginTransmission(ADDR);
  w_.write(REG_FIFO_WR_PTR);
  if (w_.endTransmission(false) != 0) {
    checkStuck(now);
    return;
  }
  if (w_.requestFrom(ADDR, (uint8_t)3) != 3) {
    while (w_.available()) w_.read();
    checkStuck(now);
    return;
  }
  for (int i = 0; i < 3; ++i) p[i] = (uint8_t)w_.read();
  const uint8_t wr = p[0] & 0x1F, ovf = p[1] & 0x1F, rd = p[2] & 0x1F;
  if (wr != lastWr_ || ovf > 0) {
    lastWr_ = wr;
    lastWrChange_ = now;
  } else {
    checkStuck(now);
  }
  uint8_t pending = (uint8_t)((wr - rd) & 0x1F);
  if (ovf > 0) {
    lost_ += ovf;               // FIFO overflowed: these samples are gone
    if (pending == 0) pending = 32;  // full FIFO: WR_PTR == RD_PTR
  }
  if (pending == 0) return;
  // Always read exactly the samples counted above. (SparkFun check() re-reads
  // the pointers and keeps only 4 samples in its own ring, so mixing it with
  // this count could drop or duplicate samples.)
  burstRead(pending);
}

size_t Max30102Ppg::read(hal::PpgSample* out, size_t max) {
  if (!ok_ || !out || max == 0) return 0;
  const uint32_t now = millis();
  if (head_ == tail_ && now - lastPoll_ >= PPG_POLL_MS) {
    lastPoll_ = now;
    pull();
  }
  size_t k = 0;
  while (k < max && tail_ != head_) {
    out[k++] = ring_[tail_];
    tail_ = (uint8_t)((tail_ + 1) % kRing);
  }
  return k;
}

float Max30102Ppg::dieTempC() { return ok_ ? dev_.readTemperature() : NAN; }

}  // namespace drv
