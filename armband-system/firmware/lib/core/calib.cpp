#include "calib.h"

#include <math.h>
#include <string.h>

namespace core {

namespace {
const char* const kItemNames[] = {"stand", "sit", "lie", "rest_hr", "shade", "sun",
                                  "clear", "show", "wizard", "cancel"};
const uint32_t kMagic = 0x31434653u;  // "SFC1"
const uint16_t kVersion = 1;
const float kRadToDeg = 57.2957795f;

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// Little-endian field writers (ESP32 and x86 are both little-endian; memcpy keeps it simple).
struct Writer {
  uint8_t* p;
  size_t at;
  template <typename T>
  void put(const T& v) {
    memcpy(p + at, &v, sizeof(T));
    at += sizeof(T);
  }
};
struct Reader {
  const uint8_t* p;
  size_t at;
  template <typename T>
  T get() {
    T v;
    memcpy(&v, p + at, sizeof(T));
    at += sizeof(T);
    return v;
  }
};

float norm3(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
}  // namespace

const char* calItemName(CalItem it) {
  const uint8_t i = (uint8_t)it;
  return i < sizeof(kItemNames) / sizeof(kItemNames[0]) ? kItemNames[i] : "";
}

bool parseCalItem(const char* s, CalItem& out) {
  if (!s) return false;
  for (uint8_t i = 0; i < sizeof(kItemNames) / sizeof(kItemNames[0]); ++i) {
    if (strcmp(s, kItemNames[i]) == 0) {
      out = (CalItem)i;
      return true;
    }
  }
  return false;
}

const char* poseName(Pose p) {
  switch (p) {
    case Pose::Stand: return "stand";
    case Pose::Sit: return "sit";
    case Pose::Lie: return "lie";
    case Pose::Unknown: return "unknown";
    case Pose::None: break;
  }
  return nullptr;
}

float vecAngleDeg(const float a[3], const float b[3]) {
  const float na = norm3(a), nb = norm3(b);
  if (!(na > 1e-6f) || !(nb > 1e-6f)) return NAN;
  float c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
  c = clampf(c, -1.0f, 1.0f);
  return acosf(c) * kRadToDeg;
}

// ---------------------------------------------------------------- CalData ----
void CalData::clear() {
  has = 0;
  for (int i = 0; i < CAL_POSES; ++i) vec[i][0] = vec[i][1] = vec[i][2] = 0;
  for (int i = 0; i < CAL_STORED; ++i) at[i] = 0;
  hrRest = shadeMv = sunMv = NAN;
}

void CalData::mark(CalItem it, uint64_t atMs) {
  if (!calIsStored(it)) return;
  has |= (uint8_t)(1u << (uint8_t)it);
  at[(uint8_t)it] = atMs;
}

bool CalData::sunThresholds(float& onMv, float& offMv) const {
  if (!stored(CalItem::Shade) || !stored(CalItem::Sun)) return false;
  const float gap = sunMv - shadeMv;
  if (!isNum(gap) || gap < CAL_SUN_MIN_GAP_MV) return false;
  onMv = shadeMv + 0.6f * gap;
  offMv = shadeMv + 0.4f * gap;
  return true;
}

size_t calEncode(const CalData& d, uint8_t* out, size_t n) {
  if (!out || n < CAL_BLOB_BYTES) return 0;
  Writer w{out, 0};
  w.put(kMagic);
  w.put(kVersion);
  w.put((uint16_t)CAL_BLOB_BYTES);
  const uint8_t pad[4] = {d.has, 0, 0, 0};
  for (int i = 0; i < 4; ++i) w.put(pad[i]);
  for (int i = 0; i < CAL_POSES; ++i)
    for (int k = 0; k < 3; ++k) w.put(d.vec[i][k]);
  for (int i = 0; i < CAL_STORED; ++i) w.put(d.at[i]);
  w.put(d.hrRest);
  w.put(d.shadeMv);
  w.put(d.sunMv);
  w.put(crc32(out, w.at));
  return w.at;
}

bool calDecode(const uint8_t* in, size_t n, CalData& d) {
  if (!in || n != CAL_BLOB_BYTES) return false;
  Reader r{in, 0};
  if (r.get<uint32_t>() != kMagic) return false;
  if (r.get<uint16_t>() != kVersion) return false;
  if (r.get<uint16_t>() != (uint16_t)CAL_BLOB_BYTES) return false;
  uint32_t crc;
  memcpy(&crc, in + CAL_BLOB_BYTES - 4, 4);
  if (crc != crc32(in, CAL_BLOB_BYTES - 4)) return false;
  CalData t;
  t.has = r.get<uint8_t>() & (uint8_t)((1u << CAL_STORED) - 1u);
  r.at += 3;
  for (int i = 0; i < CAL_POSES; ++i)
    for (int k = 0; k < 3; ++k) t.vec[i][k] = r.get<float>();
  for (int i = 0; i < CAL_STORED; ++i) t.at[i] = r.get<uint64_t>();
  t.hrRest = r.get<float>();
  t.shadeMv = r.get<float>();
  t.sunMv = r.get<float>();
  // a stored item must carry a usable value (a corrupt but CRC-valid blob is not trusted)
  for (int i = 0; i < CAL_POSES; ++i) {
    const float nv = norm3(t.vec[i]);
    if (t.stored((CalItem)i) && !(nv > 0.9f && nv < 1.1f)) t.has &= (uint8_t)~(1u << i);
  }
  if (t.stored(CalItem::RestHr) && !(t.hrRest >= 30.0f && t.hrRest <= 120.0f))
    t.has &= (uint8_t)~(1u << (uint8_t)CalItem::RestHr);
  if (t.stored(CalItem::Shade) && !isNum(t.shadeMv)) t.has &= (uint8_t)~(1u << (uint8_t)CalItem::Shade);
  if (t.stored(CalItem::Sun) && !isNum(t.sunMv)) t.has &= (uint8_t)~(1u << (uint8_t)CalItem::Sun);
  d = t;
  return true;
}

// ------------------------------------------------------------ PoseCapture ----
void PoseCapture::start(uint32_t now, uint32_t durMs) {
  t0_ = now;
  dur_ = durMs ? durMs : CAL_POSE_MS;
  first_ = last_ = now;
  n_ = 0;
  s_[0] = s_[1] = s_[2] = sm_ = smm_ = 0;
  for (int b = 0; b < kBins; ++b) {
    bin_[b][0] = bin_[b][1] = bin_[b][2] = 0;
    binN_[b] = 0;
  }
}

void PoseCapture::push(float ax, float ay, float az, uint32_t now) {
  if (now - t0_ >= dur_) return;  // capture window closed
  if (n_ == 0) first_ = now;
  last_ = now;
  ++n_;
  s_[0] += ax;
  s_[1] += ay;
  s_[2] += az;
  const float m = sqrtf(ax * ax + ay * ay + az * az);
  sm_ += m;
  smm_ += m * m;
  uint32_t b = (now - t0_) / 1000u;
  if (b >= (uint32_t)kBins) b = kBins - 1;
  bin_[b][0] += ax;
  bin_[b][1] += ay;
  bin_[b][2] += az;
  if (binN_[b] < 0xFFFF) ++binN_[b];
}

uint32_t PoseCapture::leftS(uint32_t now) const {
  const uint32_t el = now - t0_;
  return el >= dur_ ? 0 : (dur_ - el + 999u) / 1000u;
}

PoseCapture::Result PoseCapture::finish(float vec[3], float& secs) const {
  vec[0] = vec[1] = vec[2] = 0;
  secs = n_ ? (float)(last_ - first_ + IMU_PERIOD_MS) / 1000.0f : 0.0f;
  const uint32_t expected = dur_ / IMU_PERIOD_MS;
  if (n_ == 0 || n_ * 10u < expected * 8u) return NoData;
  const float mean[3] = {s_[0] / n_, s_[1] / n_, s_[2] / n_};
  const float mAvg = sm_ / n_;
  float var = smm_ / n_ - mAvg * mAvg;
  if (var < 0) var = 0;
  if (mAvg < CAL_G_MIN || mAvg > CAL_G_MAX) return BadG;
  if (sqrtf(var) > CAL_STILL_SD_G) return Moving;
  for (int b = 0; b < kBins; ++b) {
    if (binN_[b] < 5) continue;
    const float bm[3] = {bin_[b][0] / binN_[b], bin_[b][1] / binN_[b], bin_[b][2] / binN_[b]};
    const float a = vecAngleDeg(bm, mean);
    if (!(a <= CAL_STILL_DEG)) return Moving;
  }
  const float nm = norm3(mean);
  if (nm < CAL_G_MIN) return Moving;  // |a| fine but the direction wandered within seconds
  for (int k = 0; k < 3; ++k) vec[k] = mean[k] / nm;
  return Ok;
}

const char* PoseCapture::resultName(Result r) {
  switch (r) {
    case Ok: return "ok";
    case Moving: return "moving";
    case BadG: return "bad g";
    case NoData: return "no imu";
  }
  return "";
}

// ------------------------------------------------------------ PoseTracker ----
void PoseTracker::clearRefs() {
  for (int i = 0; i < CAL_POSES; ++i) {
    hasRef_[i] = false;
    ref_[i][0] = ref_[i][1] = ref_[i][2] = 0;
  }
  nRef_ = 0;
  defaults_ = false;
  reset();
}

void PoseTracker::setRefs(const CalData& d, bool useDefaults) {
  bool any = false;
  for (int i = 0; i < CAL_POSES; ++i) any = any || d.stored((CalItem)i);
  defaults_ = useDefaults && !any;  // the wearer's own references always win, all or nothing
  nRef_ = 0;
  for (int i = 0; i < CAL_POSES; ++i) {
    hasRef_[i] = defaults_ || d.stored((CalItem)i);
    for (int k = 0; k < 3; ++k) ref_[i][k] = defaults_ ? POSE_DEFAULT_VEC[i][k] : d.vec[i][k];
    if (hasRef_[i]) ++nRef_;
  }
  // a pose whose reference is gone cannot stay current
  if (cur_ != Pose::Unknown && cur_ != Pose::None && !hasRef_[(int)cur_ - 1]) cur_ = Pose::Unknown;
  cand_ = cur_;
  if (!hasRef_[0]) tilt_ = NAN;
}

void PoseTracker::reset() {
  g_[0] = g_[1] = g_[2] = 0;
  gInit_ = false;
  lastT_ = 0;
  cur_ = cand_ = Pose::Unknown;
  candSince_ = 0;
  tilt_ = NAN;
}

void PoseTracker::push(float ax, float ay, float az, uint32_t now) {
  if (!gInit_) {
    g_[0] = ax;
    g_[1] = ay;
    g_[2] = az;
    gInit_ = true;
    lastT_ = now;
    return;
  }
  uint32_t dt = now - lastT_;
  lastT_ = now;
  if (dt > 200u) dt = 200u;  // a gap in the samples: no huge step
  const float a = (float)dt / (POSE_LPF_TAU_MS + (float)dt);
  g_[0] += a * (ax - g_[0]);
  g_[1] += a * (ay - g_[1]);
  g_[2] += a * (az - g_[2]);
}

float PoseTracker::angleDeg(int i) const {
  if (i < 0 || i >= CAL_POSES || !hasRef_[i] || !gInit_) return NAN;
  return vecAngleDeg(g_, ref_[i]);
}

void PoseTracker::update(uint32_t now) {
  if (nRef_ == 0 || !gInit_ || norm3(g_) < 0.5f) {  // no refs, no samples, or the filter sees no 1 g
    if (nRef_ == 0 || !gInit_) tilt_ = NAN;
    return;
  }
  // tilt from the stand reference, moved in deadband steps
  if (hasRef_[0]) {
    const float t = vecAngleDeg(g_, ref_[0]);
    if (isNum(t) && (!isNum(tilt_) || fabsf(t - tilt_) >= TILT_DEADBAND_DEG)) tilt_ = t;
  } else {
    tilt_ = NAN;
  }
  float ang[CAL_POSES];
  int best = -1;
  for (int i = 0; i < CAL_POSES; ++i) {
    ang[i] = hasRef_[i] ? vecAngleDeg(g_, ref_[i]) : NAN;
    if (isNum(ang[i]) && (best < 0 || ang[i] < ang[best])) best = i;
  }
  if (best < 0) return;
  Pose target;
  const int ci = (cur_ == Pose::Stand || cur_ == Pose::Sit || cur_ == Pose::Lie) ? (int)cur_ - 1 : -1;
  if (ci >= 0 && hasRef_[ci]) {
    const float aCur = ang[ci];
    if (best != ci && ang[best] <= POSE_MATCH_MAX_DEG && ang[best] + POSE_HYST_DEG < aCur)
      target = poseOf(best);  // another pose clearly closer
    else if (aCur > POSE_MATCH_MAX_DEG + POSE_HYST_DEG)
      target = ang[best] <= POSE_MATCH_MAX_DEG ? poseOf(best) : Pose::Unknown;
    else
      target = cur_;
  } else {
    target = ang[best] <= POSE_MATCH_MAX_DEG ? poseOf(best) : Pose::Unknown;
  }
  if (target == cur_) {
    cand_ = cur_;
  } else if (target != cand_) {
    cand_ = target;
    candSince_ = now;
  } else if (now - candSince_ >= POSE_HOLD_MS) {
    cur_ = target;
  }
}

// -------------------------------------------------------------- CueRunner ----
void CueRunner::start(uint32_t now, uint8_t count, uint16_t onMs, uint16_t offMs, uint16_t hz) {
  t0_ = now;
  count_ = count;
  onMs_ = onMs;
  offMs_ = offMs;
  hz_ = hz;
}

bool CueRunner::on(uint32_t now) const {
  if (!count_) return false;
  const uint32_t period = (uint32_t)onMs_ + offMs_;
  const uint32_t el = now - t0_;
  if (el >= period * count_) return false;
  return el % period < onMs_;
}

// --------------------------------------------------------------- RamStore ----
size_t RamStore::load(const char* key, void* buf, size_t max) {
  for (int i = 0; i < kKeys; ++i) {
    if (key_[i][0] && strcmp(key_[i], key) == 0) {
      if (len_[i] > max) return 0;
      memcpy(buf, data_[i], len_[i]);
      return len_[i];
    }
  }
  return 0;
}

bool RamStore::save(const char* key, const void* buf, size_t len) {
  if (failSave || !key || strlen(key) >= sizeof(key_[0]) || len > kMax) return false;
  int slot = -1;
  for (int i = 0; i < kKeys && slot < 0; ++i)
    if (key_[i][0] && strcmp(key_[i], key) == 0) slot = i;
  for (int i = 0; i < kKeys && slot < 0; ++i)
    if (!key_[i][0]) slot = i;
  if (slot < 0) return false;
  strncpy(key_[slot], key, sizeof(key_[slot]) - 1);
  key_[slot][sizeof(key_[slot]) - 1] = 0;
  memcpy(data_[slot], buf, len);
  len_[slot] = len;
  ++saves;
  return true;
}

bool RamStore::erase(const char* key) {
  for (int i = 0; i < kKeys; ++i)
    if (key_[i][0] && strcmp(key_[i], key) == 0) key_[i][0] = 0;
  return true;
}

}  // namespace core
