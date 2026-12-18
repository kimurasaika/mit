#include "motion.h"

#include <math.h>

namespace core {

// ---------------------------------------------------------------- fall ------
void FallDetector::reset() {
  st_ = Idle;
  inFree_ = false;
  freeStart_ = freeEnd_ = impactT_ = stillStart_ = lastT_ = 0;
  period_ = IMU_PERIOD_MS;
  freeEnded_ = stillRun_ = haveLast_ = false;
}

bool FallDetector::push(float mag, uint32_t t) {
  if (haveLast_) {
    const uint32_t dt = t - lastT_;
    if (dt > 3 * IMU_PERIOD_MS) reset();
    else if (dt > 0) period_ = dt;
  }
  lastT_ = t;
  haveLast_ = true;

  switch (st_) {
    case Idle:
      if (mag < FALL_FREE_G) {
        if (!inFree_) {
          inFree_ = true;
          freeStart_ = t;
        }
        // duration covered by the low samples (each sample stands for one period)
        if (t - freeStart_ + period_ >= FALL_FREE_MS) {
          st_ = Free;
          freeEnded_ = false;
        }
      } else {
        inFree_ = false;
      }
      return false;

    case Free:
      if (mag > FALL_IMPACT_G) {
        st_ = Impact;
        impactT_ = t;
        stillRun_ = false;
        return false;
      }
      if (mag >= FALL_FREE_G) {
        if (!freeEnded_) {
          freeEnded_ = true;
          freeEnd_ = t;
        }
        if (t - freeEnd_ > FALL_IMPACT_WINDOW_MS) {
          st_ = Idle;
          inFree_ = false;
        }
      }
      return false;

    case Impact: {
      const bool still = fabsf(mag - 1.0f) < FALL_STILL_DEV_G;
      if (still) {
        if (!stillRun_) {
          stillRun_ = true;
          stillStart_ = t;
        }
        if (t - stillStart_ + period_ >= FALL_STILL_MS) {
          st_ = Idle;
          inFree_ = false;
          return true;
        }
      } else {
        stillRun_ = false;
      }
      if (!stillRun_ && t - impactT_ > FALL_STILL_TIMEOUT_MS) {
        st_ = Idle;
        inFree_ = false;
      }
      return false;
    }
  }
  return false;
}

// -------------------------------------------------------------- motion ------
void Motion::reset() {
  gMag_ = 1.0f;
  gInit_ = false;
  gStillN_ = 0;
  lastMag_ = NAN;
  secDevSum_ = secDevSq_ = 0;
  stillSecs_ = 0;
  curSec_ = 0;
  haveSec_ = false;
  secSum_ = 0;
  secCnt_ = 0;
  binCount_ = binHead_ = 0;
  act_ = NAN;
  actLvlMean_ = NAN;
  level_ = ActLevel::Rest;
  resting_ = false;
  lowSecs_ = highSecs_ = 0;
  restStartEdge_ = restEndEdge_ = fallEdge_ = false;
  fall_.reset();
}

void Motion::resetRest() {
  resting_ = false;
  restEndEdge_ = false;
  lowSecs_ = highSecs_ = 0;
  restStartEdge_ = false;
}

ActLevel Motion::classify(float e) {
  if (!isNum(e) || e < ACT_REST_MAX_G) return ActLevel::Rest;
  if (e < ACT_LIGHT_MAX_G) return ActLevel::Light;
  if (e < ACT_MODERATE_MAX_G) return ActLevel::Moderate;
  return ActLevel::Heavy;
}

float Motion::push(const hal::ImuSample& s, uint32_t tMs) {
  const float ax = (s.ax - ACC_OFFSET_X_G) / ACC_GAIN_X;
  const float ay = (s.ay - ACC_OFFSET_Y_G) / ACC_GAIN_Y;
  const float az = (s.az - ACC_OFFSET_Z_G) / ACC_GAIN_Z;
  const float mag = sqrtf(ax * ax + ay * ay + az * az);
  lastMag_ = mag;
  if (!gInit_) {
    gMag_ = (mag > 0.7f && mag < 1.3f) ? mag : 1.0f;  // refined by the first still seconds
    gInit_ = true;
  }
  const float magN = mag / gMag_;

  // ENMO per sample into 1-s bins keyed by the sample time.
  const float enmo = magN > 1.0f ? magN - 1.0f : 0.0f;
  const uint32_t sec = tMs / 1000u;
  if (!haveSec_) {
    curSec_ = sec;
    haveSec_ = true;
  }
  if (sec != curSec_) {
    closeSecond();
    curSec_ = sec;
  }
  secSum_ += enmo;
  const float dev = mag - gMag_;
  secDevSum_ += dev;
  secDevSq_ += dev * dev;
  ++secCnt_;

  if (fall_.push(magN, tMs)) fallEdge_ = true;

  return fabsf(magN - 1.0f);
}

void Motion::closeSecond() {
  if (secCnt_ == 0) return;
  const float secEnmo = secSum_ / secCnt_;
  bins_[binHead_] = secEnmo;
  binHead_ = (binHead_ + 1) % ACT_LEVEL_WINDOW_S;
  if (binCount_ < ACT_LEVEL_WINDOW_S) ++binCount_;

  // Stillness of this second and the |a| reference (calibration).
  const float meanDev = secDevSum_ / secCnt_;
  float var = secDevSq_ / secCnt_ - meanDev * meanDev;
  if (var < 0) var = 0;
  const float sd = sqrtf(var);
  if (secCnt_ >= 5 && sd < ACC_STILL_SD_G) {
    const float secMag = gMag_ + meanDev;
    if (secMag > 0.7f && secMag < 1.3f) {
      if (gStillN_ < ACC_GREF_TAU_S) ++gStillN_;
      gMag_ += (secMag - gMag_) / (float)gStillN_;  // running mean, then EMA (tau ACC_GREF_TAU_S still s)
    }
  }
  const bool stillSec = secCnt_ >= 5 && sd < REMOVED_STILL_SD_G && secEnmo < REMOVED_STILL_ENMO_G;
  if (stillSec) {
    if (stillSecs_ < 30000) ++stillSecs_;
  } else {
    stillSecs_ = 0;
  }
  secSum_ = 0;
  secCnt_ = 0;
  secDevSum_ = secDevSq_ = 0;

  // act = mean of the last ACT_WINDOW_S bins; level = mean of all (<= 60 s)
  float s10 = 0, sAll = 0;
  int n10 = 0;
  for (int k = 0; k < binCount_; ++k) {
    const float v = bins_[(binHead_ + ACT_LEVEL_WINDOW_S - 1 - k) % ACT_LEVEL_WINDOW_S];
    if (k < ACT_WINDOW_S) {
      s10 += v;
      ++n10;
    }
    sAll += v;
  }
  if (n10 >= 3) {
    act_ = s10 / n10;
    actLvlMean_ = sAll / binCount_;
    level_ = classify(actLvlMean_);
  }

  // Rest detection, once per second.
  if (!isNum(act_)) return;
  if (!resting_) {
    if (act_ < ACT_REST_MAX_G) {
      if (lowSecs_ < 65000) ++lowSecs_;
      if (lowSecs_ >= REST_MIN_S) {
        resting_ = true;
        restStartEdge_ = true;
        highSecs_ = 0;
      }
    } else {
      lowSecs_ = 0;
    }
  } else {
    if (act_ > REST_END_G) {
      if (highSecs_ < 65000) ++highSecs_;
      if (highSecs_ >= REST_END_S) {
        resting_ = false;
        restEndEdge_ = true;
        lowSecs_ = 0;
      }
    } else {
      highSecs_ = 0;
    }
  }
}

}  // namespace core
