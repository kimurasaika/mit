// calib.h - posture calibration and the band's quick demo calibrations [est].
//
// The kit band's LIS3DHTR sits on the upper arm. Standing with the arms relaxed the
// upper arm hangs (gravity along the arm); sitting with the hands on the thighs or a
// desk the upper arm leans forward; lying, the upper arm is horizontal. One arm
// accelerometer cannot see the trunk, so posture is read as "which of THIS wearer's
// calibrated arm orientations is the arm in now":
//
//   capture  cmd calib stand|sit|lie (or the button wizard): CAL_POSE_MS (5 s) of IMU
//            samples (ACC_OFFSET/GAIN applied, as motion.h). Refused as "moving" when
//            the SD of |a| > CAL_STILL_SD_G or a 1-s mean points > CAL_STILL_DEG away
//            from the 5-s mean; "bad g" when the mean |a| is outside CAL_G_MIN..MAX;
//            "no imu" with < 80 % of the expected samples. Else the unit mean vector
//            is the reference of that pose (stored with its epoch time).
//   track    gravity = 1st-order low-pass of the samples (tau POSE_LPF_TAU_MS).
//            Once a second: angle to every stored reference; the nearest one within
//            POSE_MATCH_MAX_DEG is the candidate, else "unknown". Hysteresis: leaving
//            the current pose needs another one POSE_HYST_DEG closer, or the current
//            one POSE_HYST_DEG beyond the limit; a new candidate must hold POSE_HOLD_MS.
//   tilt     angle between the low-passed gravity and the stand reference (arm raise /
//            lean), reported in whole degrees, changed only by >= TILT_DEADBAND_DEG.
//   built-in POSE_DEFAULT_REFS=1 (kit band envs): with NO stand / sit / lie stored, the
//            tracker uses POSE_DEFAULT_VEC, the references of the kit band arm-fab0
//            (wizard 2026-12-17), with the same nearest-reference rule. Any stored pose
//            turns them off (the wearer's own calibration, all or nothing).
//   rest_hr  CAL_REST_HR_MS (60 s) sitting still: the median of the trusted HR seconds
//            (>= CAL_REST_HR_MIN_S of them) becomes the profile hr_rest.
//   shade / sun  CAL_LIGHT_MS (5 s) median light mV each; with both, the sun timer's
//            thresholds become on = shade + 60 % of the gap, off = shade + 40 %
//            (gap >= CAL_SUN_MIN_GAP_MV), so "sun" works with a lamp indoors.
//
// Pure logic, no hardware: ArmbandApp feeds it (armband_calib.cpp). Everything is
// stored as one blob (calEncode / calDecode) in hal::IStore key "cal".
// docs/ALGORITHMS.md section 17, docs/CALIBRATION.md.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "core_types.h"
#include "hal.h"

// ---- capture -------------------------------------------------------------------
#ifndef CAL_POSE_MS
#define CAL_POSE_MS 5000UL          // stand / sit / lie capture
#endif
#ifndef CAL_LIGHT_MS
#define CAL_LIGHT_MS 5000UL         // shade / sun capture
#endif
#ifndef CAL_REST_HR_MS
#define CAL_REST_HR_MS 60000UL      // rest_hr capture
#endif
#ifndef CAL_STILL_SD_G
#define CAL_STILL_SD_G 0.05f        // SD of |a| over the capture above this = moving
#endif
#ifndef CAL_STILL_DEG
#define CAL_STILL_DEG 10.0f         // a 1-s mean this far from the capture mean = moving (slow turn)
#endif
#ifndef CAL_G_MIN
#define CAL_G_MIN 0.75f             // mean |a| outside these = "bad g" (wrong range / broken axis)
#endif
#ifndef CAL_G_MAX
#define CAL_G_MAX 1.25f
#endif
#ifndef CAL_POSE_SEP_WARN_DEG
#define CAL_POSE_SEP_WARN_DEG 12.0f // a new pose this close to another stored one: warn ("close to")
#endif
#ifndef CAL_REST_HR_MIN_S
#define CAL_REST_HR_MIN_S 15        // trusted HR seconds needed in the rest_hr capture
#endif
#ifndef CAL_SUN_MIN_GAP_MV
#define CAL_SUN_MIN_GAP_MV 200.0f   // sun reference must be this much brighter than shade
#endif
// ---- tracking --------------------------------------------------------------------
#ifndef POSE_LPF_TAU_MS
#define POSE_LPF_TAU_MS 1000.0f     // gravity low-pass time constant
#endif
#ifndef POSE_MATCH_MAX_DEG
#define POSE_MATCH_MAX_DEG 35.0f    // nearest reference farther than this = unknown
#endif
#ifndef POSE_HYST_DEG
#define POSE_HYST_DEG 5.0f          // hysteresis between poses and at the limit
#endif
#ifndef POSE_HOLD_MS
#define POSE_HOLD_MS 2000UL         // a new pose must hold this long
#endif
#ifndef TILT_DEADBAND_DEG
#define TILT_DEADBAND_DEG 3.0f      // reported tilt moves in steps of at least this
#endif
#ifndef POSE_DEFAULT_REFS
#define POSE_DEFAULT_REFS 0         // 1 = POSE_DEFAULT_VEC when no pose is calibrated (kit envs)
#endif
// Built-in posture references [est]: unit gravity vectors (sensor axes) of the kit band
// arm-fab0 on the upper arm, from its calibration wizard on 2026-12-17 (hub telemetry
// acc during the 5-s captures). sit is 22 deg and lie 84 deg from stand. Valid for the
// kit band worn like that (LIS3DHTR y axis up the arm); another mounting: calibrate.
static const float POSE_DEFAULT_VEC[3][3] = {
    {-0.075f, 0.995f, 0.068f},  // stand: arms relaxed, the upper arm hangs (gravity up +y)
    {-0.321f, 0.884f, 0.340f},  // sit: hands on the thighs, the upper arm 22 deg forward
    {-0.992f, 0.020f, 0.127f},  // lie: on the back, the upper arm level (gravity along -x)
};
// ---- button wizard (armband_calib.cpp) ---------------------------------------------
#ifndef CAL_HOLD_MS
#define CAL_HOLD_MS 6000UL          // hold the button this long (no alarm, no fall flow) = wizard
#endif
#ifndef CAL_HOLD_HINT_MS
#define CAL_HOLD_HINT_MS 3000UL     // OLED "keep holding" hint from here
#endif
#ifndef CAL_ABORT_HOLD_MS
#define CAL_ABORT_HOLD_MS 3000UL    // hold this long during a capture / the wizard = abort
#endif
#ifndef CAL_WIZ_PREP_MS
#define CAL_WIZ_PREP_MS 6000UL      // wizard: time to take the pose before its capture
#endif
#ifndef CAL_WIZ_RETRIES
#define CAL_WIZ_RETRIES 2           // wizard: retries of a failed step before it gives up
#endif

namespace core {

// cmd calib "pose" values. Stand..Sun are stored; the rest are actions.
enum class CalItem : uint8_t { Stand = 0, Sit, Lie, RestHr, Shade, Sun, Clear, Show, Wizard, Cancel, None };
static const int CAL_POSES = 3;   // Stand, Sit, Lie
static const int CAL_STORED = 6;  // Stand .. Sun
const char* calItemName(CalItem it);  // stand sit lie rest_hr shade sun clear show wizard cancel ("" None)
bool parseCalItem(const char* s, CalItem& out);
inline bool calIsPose(CalItem it) { return (uint8_t)it < (uint8_t)CAL_POSES; }
inline bool calIsStored(CalItem it) { return (uint8_t)it < (uint8_t)CAL_STORED; }

// telemetry "pose": None -> null (not calibrated, removed, no IMU)
enum class Pose : uint8_t { None = 0, Stand, Sit, Lie, Unknown };
const char* poseName(Pose p);  // stand | sit | lie | unknown; nullptr for None
inline Pose poseOf(int refIndex) { return (Pose)(refIndex + 1); }  // 0 stand, 1 sit, 2 lie

float vecAngleDeg(const float a[3], const float b[3]);  // NAN if either is ~0

// Everything that is calibrated (one blob in hal::IStore, key "cal").
struct CalData {
  uint8_t has;                  // bit i = CalItem i (Stand .. Sun) stored
  float vec[CAL_POSES][3];      // unit gravity vectors, sensor axes after ACC_OFFSET / GAIN
  uint64_t at[CAL_STORED];      // epoch ms of each capture, 0 = clock not synced
  float hrRest;                 // rest_hr (bpm)
  float shadeMv, sunMv;         // light references (mV)
  CalData() { clear(); }
  void clear();
  bool stored(CalItem it) const { return calIsStored(it) && (has & (1u << (uint8_t)it)); }
  void mark(CalItem it, uint64_t atMs);
  // Sun timer thresholds from shade + sun (both stored and far enough apart).
  bool sunThresholds(float& onMv, float& offMv) const;
};
static const size_t CAL_BLOB_BYTES = 4 + 2 + 2 + 4 + CAL_POSES * 3 * 4 + CAL_STORED * 8 + 3 * 4 + 4;
size_t calEncode(const CalData& d, uint8_t* out, size_t n);  // bytes written, 0 if n is too small
bool calDecode(const uint8_t* in, size_t n, CalData& d);    // magic, version, size and CRC checked

// One stillness capture of the gravity vector.
class PoseCapture {
 public:
  enum Result : uint8_t { Ok = 0, Moving, BadG, NoData };
  PoseCapture() { start(0, CAL_POSE_MS); }
  void start(uint32_t nowMs, uint32_t durMs);
  void push(float ax, float ay, float az, uint32_t nowMs);  // calibrated g, every IMU sample
  bool done(uint32_t nowMs) const { return nowMs - t0_ >= dur_; }
  uint32_t leftS(uint32_t nowMs) const;  // whole seconds left (rounded up)
  Result finish(float vec[3], float& secs) const;
  static const char* resultName(Result r);  // ok | moving | bad g | no imu

 private:
  static const int kBins = 16;
  uint32_t t0_, dur_, first_, last_;
  uint32_t n_;
  float s_[3], sm_, smm_;
  float bin_[kBins][3];
  uint16_t binN_[kBins];
};

// Low-passed gravity -> nearest calibrated pose (with hysteresis) and tilt.
class PoseTracker {
 public:
  PoseTracker() { clearRefs(); }
  void clearRefs();
  // References from d (keeps the filter state). useDefaults and no pose stored in d =
  // POSE_DEFAULT_VEC for all three (defaults() true).
  void setRefs(const CalData& d, bool useDefaults = false);
  bool defaults() const { return defaults_; }
  void reset();                    // filter and pose state (refs kept)
  void push(float ax, float ay, float az, uint32_t nowMs);  // calibrated g, every IMU sample
  void update(uint32_t nowMs);     // classification + tilt (call ~1 Hz)
  bool calibrated() const { return nRef_ > 0; }
  Pose pose() const { return nRef_ ? cur_ : Pose::None; }
  float tiltDeg() const { return tilt_; }             // NAN without a stand reference / filter
  float angleDeg(int refIndex) const;                 // to reference 0..2 now, NAN if not stored
  bool haveG() const { return gInit_; }
  const float* gravity() const { return g_; }

 private:
  bool hasRef_[CAL_POSES];
  float ref_[CAL_POSES][3];
  int nRef_;
  bool defaults_ = false;
  float g_[3];
  bool gInit_;
  uint32_t lastT_;
  Pose cur_, cand_;
  uint32_t candSince_;
  float tilt_;
};

// Short beep + motor cues of the calibration (start, ready, ok, fail). Non-blocking.
class CueRunner {
 public:
  CueRunner() { stop(); }
  void stop() { count_ = 0; }
  void start(uint32_t nowMs, uint8_t count, uint16_t onMs, uint16_t offMs, uint16_t hz);
  bool on(uint32_t nowMs) const;
  uint16_t hz() const { return hz_; }

 private:
  uint32_t t0_;
  uint8_t count_;
  uint16_t onMs_, offMs_, hz_;
};

// RAM store (tests, PC simulator): a few keys, CAL_BLOB_BYTES each at most.
class RamStore : public hal::IStore {
 public:
  RamStore() : saves(0), failSave(false) { for (int i = 0; i < kKeys; ++i) key_[i][0] = 0; }
  size_t load(const char* key, void* buf, size_t max) override;
  bool save(const char* key, const void* buf, size_t len) override;
  bool erase(const char* key) override;
  int saves;      // successful save() calls (tests)
  bool failSave;  // tests: make save() fail

 private:
  static const int kKeys = 2;
  static const size_t kMax = 128;
  char key_[kKeys][16];
  uint8_t data_[kKeys][kMax];
  size_t len_[kKeys];
};

}  // namespace core
