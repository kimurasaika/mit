// hal.h - the ONE seam between the device logic and the hardware.
//
// Real ESP32 drivers (src/drivers/*) and PC virtual sensors (lib/sim/*) both
// implement these interfaces. lib/core (ArmbandApp, RobotApp and all algorithms)
// only ever talks to these interfaces, so the exact same logic runs on the
// XIAO ESP32-C3 and on the PC simulator.
//
// Rules: C++14, no Arduino headers, no exceptions, no heap allocation after begin().
// Units: degrees C, %RH, g (acceleration), deg/s (gyro), raw ADC counts (PPG).
// A sensor that is missing returns false from begin(); the app then sends null.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace hal {

// ---- time ------------------------------------------------------------------
class IClock {
 public:
  virtual ~IClock() {}
  virtual uint32_t millis() = 0;      // monotonic ms since boot (wraps after 49 days)
  virtual bool epochValid() = 0;      // true when epochMs() is real wall time
  virtual uint64_t epochMs() = 0;     // epoch ms if valid, else millis()
};

// ---- MAX30102: PPG ------------------------------------------------------------
// Configured for 25 effective samples/s (100 Hz sample rate, 4x averaging),
// LED pulse width 411 us, 18-bit ADC. read() drains the FIFO.
struct PpgSample {
  uint32_t red;
  uint32_t ir;
};
class IPpgSensor {
 public:
  virtual ~IPpgSensor() {}
  virtual bool begin() = 0;
  virtual uint16_t sampleRateHz() = 0;                  // effective rate, 25
  virtual size_t read(PpgSample* out, size_t max) = 0;  // returns samples copied
};

// ---- MAX30205: skin temperature --------------------------------------------
class ITempSensor {
 public:
  virtual ~ITempSensor() {}
  virtual bool begin() = 0;
  virtual bool read(float& celsius) = 0;  // false = no fresh valid reading
};

// ---- motion: MPU6050 or LIS3DH ----------------------------------------------
// +-8 g, read at the PPG rate (25 Hz). MPU6050: +-500 deg/s, DLPF ~21 Hz.
// LIS3DH (kit Grove accelerometer): 100 Hz, ~11 Hz bandwidth, no gyro (gx/gy/gz = 0).
struct ImuSample {
  float ax, ay, az;  // g
  float gx, gy, gz;  // deg/s
};
class IImu {
 public:
  virtual ~IImu() {}
  virtual bool begin() = 0;
  virtual bool read(ImuSample& out) = 0;
};

// ---- air temperature + humidity: SHT31 or DHT20 ------------------------------
class IAmbientSensor {
 public:
  virtual ~IAmbientSensor() {}
  virtual bool begin() = 0;
  virtual bool read(float& celsius, float& rh) = 0;
};

// ---- DS18B20 in the black globe ---------------------------------------------
// Non-blocking: request() starts a 12-bit conversion (750 ms); poll() returns
// true once, with the value, when the conversion is done.
class IGlobeSensor {
 public:
  virtual ~IGlobeSensor() {}
  virtual bool begin() = 0;
  virtual void request() = 0;
  virtual bool poll(float& celsius) = 0;
};

// ---- Grove Light Sensor v1.2 (analog) -----------------------------------------
// A RELATIVE light level: mV at the ADC pin (brighter = higher), not lux. It
// saturates in direct sun. Read once a second for the sun-exposure rule.
class ILightSensor {
 public:
  virtual ~ILightSensor() {}
  virtual bool begin() = 0;           // false = not fitted
  virtual bool read(float& mv) = 0;   // false = no reading
};

// ---- coin vibration motor (through a transistor) / robot fan ------------------
class IVibrator {
 public:
  virtual ~IVibrator() {}
  virtual void set(bool on) = 0;
};
class IFan {
 public:
  virtual ~IFan() {}
  virtual void setPercent(uint8_t pct) = 0;  // 0..100
};

// ---- battery + radio --------------------------------------------------------------
class IPower {
 public:
  virtual ~IPower() {}
  virtual bool batteryVolts(float& v) = 0;  // false = no divider fitted
  virtual bool rssi(int& dbm) = 0;          // false = no Wi-Fi link
};

// ---- output: where messages go ---------------------------------------------------
// type = "telemetry" | "event" | "status". json = one complete JSON object,
// no newline. ESP32: Serial line + MQTT <root>/<dev>/<type>. PC sim: stdout line.
class IOutput {
 public:
  virtual ~IOutput() {}
  virtual void publish(const char* type, const char* json) = 0;
  virtual void log(const char* text) = 0;  // human log, printed as "# text"
};

// ---- user interface: XIAO expansion board buzzer, button, OLED ----------------
// Optional (nullptr = not fitted / not found). The ESP32 main calls each driver's
// own begin() before it puts the pointer into ArmbandHal, so the app uses them
// directly (IDisplay::begin() may be called again: it re-inits the panel).

// Passive buzzer. setTone() starts a 50 % square wave and returns at once; the
// tone stays until the next setTone(). The caller times beeps (non-blocking).
class IBuzzer {
 public:
  virtual ~IBuzzer() {}
  virtual void setTone(uint16_t hz) = 0;  // 0 = silent
  void off() { setTone(0); }
};

// Push button. pressed() = DEBOUNCED level: true while held down. It samples the
// pin on every call, so call it every loop (>= ~50 Hz) to see short presses;
// edges (click, long press) are the caller's job.
class IButton {
 public:
  virtual ~IButton() {}
  virtual bool pressed() = 0;
};

// Text display on a U8x8 grid: 16 columns x 8 rows of 8x8 px characters
// (128x64 SSD1306). Calls block on I2C: print() ~4 ms per row, clear() ~25 ms
// at 400 kHz, so redraw on change, not every loop.
class IDisplay {
 public:
  enum { kCols = 16, kRows = 8 };
  virtual ~IDisplay() {}
  virtual bool begin() = 0;  // false = no display answered
  virtual void clear() = 0;
  // Row 0..7, text cut at 16 chars, rest of the row blanked; printable ASCII only
  // (others shown as '?').
  virtual void print(uint8_t row, const char* text) = 0;
  // Big text, 2x2 cells (16x16 px): covers rows `row` and `row + 1` (row 0..6),
  // 8 chars max, rest blanked. ~7 ms. Default: plain print() (fakes / PC sim).
  virtual void printBig(uint8_t row, const char* text) { print(row, text); }
};

// ---- persistent storage (calibration) --------------------------------------------
// Small named blobs that survive a reboot. ESP32: NVS (Preferences namespace
// "safeflow_cal", drivers/nvs_store.*); PC simulator: RAM or a file; tests: RAM.
// Writes are rare (a calibration step), never in the 25 Hz path.
class IStore {
 public:
  virtual ~IStore() {}
  // Copies the blob into buf; returns its size, 0 = nothing stored (or it does not fit in max).
  virtual size_t load(const char* key, void* buf, size_t max) = 0;
  virtual bool save(const char* key, const void* buf, size_t len) = 0;  // false = not written
  virtual bool erase(const char* key) = 0;                              // true also when absent
};

// Everything one armband has. Any sensor pointer may be nullptr (not fitted).
struct ArmbandHal {
  IClock* clock;
  IPpgSensor* ppg;
  ITempSensor* skin;
  IImu* imu;
  IAmbientSensor* ambient;
  IGlobeSensor* globe;
  IVibrator* vibrator;
  IPower* power;
  IOutput* out;
  // Last on purpose, with defaults: every existing ArmbandHal{...} / h{} keeps
  // compiling and gets nullptr here.
  IBuzzer* buzzer = nullptr;
  IButton* button = nullptr;
  IDisplay* display = nullptr;
  ILightSensor* light = nullptr;  // Grove light sensor (sun exposure), nullptr = not fitted
  IStore* store = nullptr;        // calibration storage, nullptr = calibration kept in RAM only
};

// Everything the cooling robot has.
struct RobotHal {
  IClock* clock;
  IAmbientSensor* ambient;
  IGlobeSensor* globe;
  IFan* fan;
  IPower* power;
  IOutput* out;
};

}  // namespace hal
