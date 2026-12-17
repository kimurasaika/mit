#include "core_est.h"

#include <math.h>

#include "physio.h"

namespace core {

float metabolicWm2(ActLevel a) {
  switch (a) {
    case ActLevel::Rest: return CEST_MET_REST;
    case ActLevel::Light: return CEST_MET_LIGHT;
    case ActLevel::Moderate: return CEST_MET_MODERATE;
    case ActLevel::Heavy: return CEST_MET_HEAVY;
  }
  return CEST_MET_MODERATE;
}

static float metW(float metWm2) {
  float w = (isNum(metWm2) ? metWm2 : CEST_MET_MODERATE) * CEST_BSA_M2;
  return w < 50.0f ? 50.0f : w;
}

float nioshRelC(float metWm2) { return 56.7f - 11.5f * log10f(metW(metWm2)); }
float nioshRalC(float metWm2) { return 59.9f - 14.1f * log10f(metW(metWm2)); }

// Years above CEST_AGE_REF / 10, with the age clamped to the fitted range.
static float ageX(float age) {
  if (!isNum(age) || age <= CEST_AGE_REF) return 0.0f;
  const float a = age > CEST_AGE_MAX ? CEST_AGE_MAX : age;
  return (a - CEST_AGE_REF) / 10.0f;
}

float coreAgeTermC(float age) {
  if (!isNum(age) || age <= CEST_SS_AGE_REF) return 0.0f;
  float t = CEST_SS_KAGE * ((age > CEST_AGE_MAX ? CEST_AGE_MAX : age) - CEST_SS_AGE_REF) / 10.0f;
  if (t < 0.0f) t = 0.0f;
  return t > CEST_SS_AGE_CAP ? CEST_SS_AGE_CAP : t;
}

// Heat load above the NIOSH REL (C of core at g = 1): KX x frac x max(0, WBGT - REL(M)).
static float excessC(float m, float wbgt, float kxFrac) {
  if (!isNum(wbgt)) return 0.0f;
  const float over = wbgt - nioshRelC(m);  // heat load above the NIOSH prescriptive zone
  return over > 0.0f ? kxFrac * CEST_SS_KX * over : 0.0f;
}

// The excess term saturates (SCI-01-R): at the population gain g = 1 it never lifts Tss
// above CEST_TSS_MAX. The saturation acts on the regressor, not on g E, so g keeps a
// gradient (and can still be learned from HR) when the heat load is far above the REL.
static float saturatedExcessC(float m, float wbgt, float age, float kxFrac, float* restOut) {
  const float rest = CEST_PRESC_A + CEST_PRESC_B * m + CEST_SS_D0 + coreAgeTermC(age);  // ISO 7933 (+ D0) + age
  const float room = CEST_TSS_MAX > rest ? CEST_TSS_MAX - rest : 0.0f;
  float e = excessC(m, wbgt, kxFrac);
  if (e > room) e = room;
  if (restOut) *restOut = rest;
  return e;
}

float coreSteadyStateC(float metWm2, float wbgt, float age, float kxFrac, float gain) {
  const float m = isNum(metWm2) ? metWm2 : CEST_MET_MODERATE;
  float rest;
  const float e = saturatedExcessC(m, wbgt, age, kxFrac, &rest);
  return rest + (gain > 0.0f ? gain : 0.0f) * e;
}

void CoreKalman::reset(float ct0) {
  t_ = ct0;
  b_ = 0.0f;
  g_ = 1.0f;
  p00_ = CEST_P0_SD * CEST_P0_SD;
  p01_ = p02_ = p12_ = 0.0f;
  p11_ = CEST_OFS_SD0 * CEST_OFS_SD0;
  p22_ = CEST_G_SD0 * CEST_G_SD0;
  hrRest_ = PROFILE_HR_REST_DEFAULT;
  age_ = PROFILE_AGE_DEFAULT;
  lastW_ = NAN;
  wAgeMin_ = 0xFFFF;
  tss_ = ct0;
  alpha_ = 1.0f - expf(-1.0f / CEST_TAU_MIN);
  lastQ_ = 1.0f;
  obsBig_ = obsPos_ = obsN_ = 0;
  gatedRun_ = 0;
  nHot_ = 0;
  lastObs_ = lastRej_ = lastCalm_ = lastHrOnly_ = lastDiv_ = lastImpl_ = false;
  steps_ = 0;
}

// The gain g and its evidence back to the prior (another worker, or reset).
void CoreKalman::resetGain() {
  g_ = 1.0f;
  p02_ = p12_ = 0.0f;
  p22_ = CEST_G_SD0 * CEST_G_SD0;
  nHot_ = 0;
}

// Round 4 (review FW-FIT-LOW / FW-METLO / FW-SCI01): g < 1 (a body that heats less than
// the population model) needs strong evidence, because a low HR in the heat has other
// causes: the HR offset b not learned yet, a wrong or default hr_rest, the blunted HR of
// an older body, a true work rate below the class mean. Older workers (age above
// CEST_G_AGE_LOCK) never get g < 1: their heat loss is weaker, not stronger, and their
// low HR is exactly what pulled g down in round 3.
float CoreKalman::heatGainFloor() const {
  if (gUpOnly_) return CEST_G_MIN;
  if (isNum(age_) && age_ > CEST_G_AGE_LOCK) return CEST_G_MIN;
  return nHot_ >= CEST_G_EVID_MIN ? CEST_G_MIN_EVID : CEST_G_MIN;
}

bool CoreKalman::heatGainEstablished() const {
  return !gUpOnly_ && nHot_ >= CEST_G_EVID_MIN && p22_ <= CEST_G_DANGER_SD * CEST_G_DANGER_SD;
}

void CoreKalman::setProfile(float hrRest, float age) {
  if (isNum(hrRest) && hrRest >= 30.0f && hrRest <= 120.0f) {
    if (fabsf(hrRest - hrRest_) > 0.5f) {  // the offset (and the gain learned with it) belong to the old
      b_ = 0.0f;                           // scale, probably another worker: back to the priors
      p01_ = 0.0f;
      p11_ = CEST_OFS_SD0 * CEST_OFS_SD0;
      resetGain();
      obsBig_ = obsPos_ = obsN_ = 0;
    }
    hrRest_ = hrRest;
  }
  if (isNum(age) && age >= 10.0f && age <= 100.0f) age_ = age;
}

void CoreKalman::widen(float minVar) {
  if (p00_ < minVar) {
    p01_ = p02_ = 0.0f;  // the old core correlations are meaningless after a long gap
    p00_ = minVar;
  }
}

// HR plausibility (review FW-ARTIFACT), innovation in HR / hr_rest units, slope c (per C), core
// variance v (C^2, without the unlearned heat response): implausible below -(LO + band) or
// above HI + band, band = CEST_HR_PLAUS_Z c SD(core). Asymmetric: a real HR far ABOVE the
// prediction (a hotter body than modelled, a work class too low) must pass for danger safety;
// a doubled HR is +1 or more. A minute far BELOW is rejected sooner: rejecting it only keeps
// the core on the heat-balance model (the no-HR behaviour), never lower.
bool CoreKalman::hrPlausible(float innov, float c, float v) {
  const float band = CEST_HR_PLAUS_Z * c * sqrtf(v > 0.0f ? v : 0.0f);
  return innov <= CEST_HR_PLAUS_HI + band && innov >= -(CEST_HR_PLAUS_LO + band);
}

// Divergence (review SCI-01-R): the heat-load prediction keeps disagreeing with HR.
bool CoreKalman::diverging() const {
  const uint8_t mask = (uint8_t)((1u << CEST_DIV_N) - 1u);
  if (obsN_ < CEST_DIV_K) return false;
  int pos = 0, neg = 0;
  for (int i = 0; i < CEST_DIV_N; ++i) {
    if (!((obsBig_ & mask) >> i & 1u)) continue;
    if ((obsPos_ >> i) & 1u)
      ++pos;
    else
      ++neg;
  }
  return pos >= CEST_DIV_K || neg >= CEST_DIV_K;
}

void CoreKalman::noteInnovation(bool positive, bool big) {
  obsBig_ = (uint8_t)((obsBig_ << 1) | (big ? 1u : 0u));
  obsPos_ = (uint8_t)((obsPos_ << 1) | (positive ? 1u : 0u));
  if (obsN_ < 8) ++obsN_;
}

// A gated (rejected, but plausible) HR minute. Two in a row: widen the core variance to
// the prior, so a lasting HR change is not rejected for ever (the gate must not reject the
// very evidence that the prediction diverged). Implausible minutes never come here.
void CoreKalman::gated() {
  lastRej_ = true;
  if (gatedRun_ < 255) ++gatedRun_;
  if (gatedRun_ >= CEST_GATE_WIDEN) widen(CEST_P0_SD * CEST_P0_SD);
}

// act_lvl unknown: the heat-balance model has no metabolic rate, so this minute
// is an ECTemp step on Tc (Buller 2013: random walk, population HR curve). The
// offset b and the gain g are held (they belong to the HR / hr_rest model).
void CoreKalman::stepHrOnly(const CoreMinute& in) {
  lastHrOnly_ = true;
  lastCalm_ = false;
  lastQ_ = 1.0f;
  tss_ = t_;
  p00_ += ECT_GAMMA * ECT_GAMMA;
  p11_ += CEST_OFS_Q_SD * CEST_OFS_Q_SD;
  p22_ += CEST_G_Q_SD * CEST_G_Q_SD;
  if (isNum(in.hrMean) && in.nTrusted >= ECT_MIN_TRUSTED_S) {
    const float c = 2.0f * ECT_B2 * t_ + ECT_B1;  // d HR / d Tc at the prior
    const float wScale = in.nTrusted >= ECT_FULL_TRUSTED_S ? 1.0f : (float)ECT_FULL_TRUSTED_S / (float)in.nTrusted;
    const float r = ECT_SIGMA * ECT_SIGMA * wScale;
    const float s = c * c * p00_ + r;
    const float hPred = ectempHrModel(t_);
    const float innov = in.hrMean - hPred;
    // plausibility (FW-ARTIFACT): Buller's curve is a population curve (83 bpm at 37.1 C), so
    // here only a ratio bound: a doubled HR or a half-rate lock, never a low resting HR
    if (hPred > 20.0f && (in.hrMean > CEST_HRONLY_PLAUS_HI * hPred || in.hrMean < CEST_HRONLY_PLAUS_LO * hPred)) {
      lastRej_ = true;
      lastImpl_ = true;
    } else if (s > 0 && innov * innov <= CEST_GATE_SD * CEST_GATE_SD * s) {
      const float k0 = p00_ * c / s;  // H = [c, 0, 0]: only Tc is observed
      t_ += k0 * innov;
      p00_ *= 1.0f - k0 * c;
      p01_ *= 1.0f - k0 * c;
      p02_ *= 1.0f - k0 * c;
      gatedRun_ = 0;
      lastObs_ = true;
    } else {
      gated();
    }
  }
}

void CoreKalman::step(const CoreMinute& in) {
  lastObs_ = lastRej_ = lastCalm_ = lastHrOnly_ = lastDiv_ = lastImpl_ = false;
  // ---- heat load ----------------------------------------------------------------
  // WBGT this minute, else the last known value (held: never a lower guess such as
  // a reference WBGT, which reads cool on a hot site). Uncertain heat load gets
  // CEST_Q_UNSURE x the process variance, so trusted HR has more weight.
  float qScale = 1.0f;
  float w = in.wbgt;
  if (isNum(w)) {
    lastW_ = w;
    wAgeMin_ = 0;
  } else {
    if (wAgeMin_ < 0xFFFF) ++wAgeMin_;
    w = lastW_;  // NAN if never seen: no heat load above the REL is assumed
    if (!isNum(w) || wAgeMin_ > CEST_WBGT_HOLD_MIN) qScale = CEST_Q_UNSURE;
  }
  // Another place's WBGT (the robot's, in the sun while the worker may be in the shade):
  // only part of the heat load above the REL is applied, and the process variance is raised
  // so trusted HR carries more weight. Cooling of unknown size: no benefit is assumed in the
  // heat load, but the process variance is raised so HR can pull the core down.
  float kxFrac = 1.0f;
  if (in.wbgtSite) {
    qScale = CEST_Q_UNSURE;
    kxFrac = CEST_SITE_KX_FRAC;
  }
  if (in.cooling) qScale = CEST_Q_COOL > qScale ? CEST_Q_COOL : qScale;
  // The prediction kept disagreeing with HR (same sign, > CEST_DIV_Z SD, in >= K of the
  // last N observed minutes): raise the process variance so HR re-acquires.
  if (diverging()) {
    lastDiv_ = true;
    if (CEST_Q_DIV > qScale) qScale = CEST_Q_DIV;
  }

  if (!isNum(in.metWm2)) {
    stepHrOnly(in);
  } else {
    const float m = in.metWm2;
    lastQ_ = qScale;

    // ---- time update: first-order approach to the steady state ------------------
    // Tss = rest + g E, E = the saturated excess term; d Tss / d g = E.
    float rest;
    const float e = saturatedExcessC(m, w, age_, kxFrac, &rest);
    tss_ = rest + g_ * e;
    const float f = 1.0f - alpha_;
    const float ae = alpha_ * e;
    t_ = f * t_ + alpha_ * tss_;
    // P = F P F' + Q,  F = [[f, 0, ae], [0, 1, 0], [0, 0, 1]]
    const float n00 = f * f * p00_ + 2.0f * f * ae * p02_ + ae * ae * p22_ + qScale * CEST_Q_SD * CEST_Q_SD;
    const float n01 = f * p01_ + ae * p12_;
    const float n02 = f * p02_ + ae * p22_;
    p00_ = n00;
    p01_ = n01;
    p02_ = n02;
    p11_ += CEST_OFS_Q_SD * CEST_OFS_Q_SD;
    p22_ += CEST_G_Q_SD * CEST_G_Q_SD;

    // Calm minute: low work in a compensable environment measured by the band itself,
    // near steady state. Only then is a lasting HR residual taken as the person's offset.
    lastCalm_ = m <= CEST_CALM_MET_MAX && qScale <= 1.0f && isNum(w) && w <= nioshRelC(m) &&
                fabsf(t_ - tss_) <= CEST_CALM_DEV_C;

    // ---- measurement update: trusted HR / hr_rest ------------------------------------
    if (isNum(in.hrMean) && in.nTrusted >= ECT_MIN_TRUSTED_S && hrRest_ > 1.0f) {
      float c = CEST_HR_C + CEST_HR_CAGE * ageX(age_);
      if (c < CEST_HR_C_MIN) c = CEST_HR_C_MIN;
      const float y = in.hrMean / hrRest_;
      const float h = CEST_HR_H0 + CEST_HR_HM * (m - CEST_MET_REST) / 100.0f + c * (t_ - 37.0f) + b_;
      const float wScale = in.nTrusted >= ECT_FULL_TRUSTED_S ? 1.0f : (float)ECT_FULL_TRUSTED_S / (float)in.nTrusted;
      const float r = CEST_HR_SD * CEST_HR_SD * wScale;
      // H = [c, 1, 0]; PH' and S = H P H' + R
      const float ph0 = c * p00_ + p01_;
      const float ph1 = c * p01_ + p11_;
      const float ph2 = c * p02_ + p12_;
      const float s = c * ph0 + ph1 + r;
      const float innov = y - h;
      // Plausibility (review FW-ARTIFACT): a doubled HR (PPG on a harmonic, or a diastolic
      // peak taken as a beat) or a half-rate / cadence lock is far outside any HR this body
      // can have at the predicted state. Such a minute is rejected and is evidence for
      // nothing: it never counts toward gate widening or divergence. (The 5-SD gate alone
      // does not stop them while g is unlearned: S then contains (SD(g) E)^2.) The core's
      // own uncertainty (without the unlearned g) widens the bound: after boot or re-wear
      // a large real difference passes.
      const float q00g = p22_ > 1e-8f ? p00_ - p02_ * p02_ / p22_ : p00_;
      const bool implausible = !hrPlausible(innov, c, q00g);
      if (implausible) {
        lastRej_ = true;
        lastImpl_ = true;
      } else {
        if (s > 0) noteInnovation(innov > 0.0f, innov * innov > CEST_DIV_Z * CEST_DIV_Z * s);
      }
      if (!implausible && s > 0 && innov * innov <= CEST_GATE_SD * CEST_GATE_SD * s) {
        // Gain K = P H' / S. In a calm minute all three states learn (optimal gain);
        // otherwise b is held (Schmidt / "consider" update: K1 = 0, P11 unchanged).
        float k0 = ph0 / s, k1 = lastCalm_ ? ph1 / s : 0.0f, k2 = ph2 / s;
        // g at its floor and this minute would push it lower (round 4, FW-FIT-LOW): the floor
        // holds g, and the unlearned heat response should not pull Tc down either. The gain is
        // computed from the covariance with the part CEST_G_FLOOR_COND of g's variance taken
        // out (1 = conditioned on g, Tc and b move by their own uncertainty only; 0 = round 3).
        // The Joseph form below keeps the covariance honest for this gain.
        if (CEST_G_FLOOR_COND > 0.0f && g_ <= heatGainFloor() + 1e-4f && k2 * innov < 0.0f && p22_ > 1e-8f) {
          const float fr = CEST_G_FLOOR_COND / p22_;  // the part of the g variance that is left out
          const float q00 = p00_ - fr * p02_ * p02_, q01 = p01_ - fr * p02_ * p12_, q11 = p11_ - fr * p12_ * p12_;
          const float qh0 = c * q00 + q01, qh1 = c * q01 + q11;
          const float sc = c * qh0 + qh1 + r;
          if (sc > 0) {
            k0 = qh0 / sc;
            k1 = lastCalm_ ? qh1 / sc : 0.0f;
            k2 = 0.0f;
          }
        }
        t_ += k0 * innov;
        b_ += k1 * innov;
        g_ += k2 * innov;
        // Joseph form P = A P A' + K R K', A = I - K H (valid for the non-optimal gain too)
        const float P[3][3] = {{p00_, p01_, p02_}, {p01_, p11_, p12_}, {p02_, p12_, p22_}};
        const float A[3][3] = {{1.0f - k0 * c, -k0, 0.0f}, {-k1 * c, 1.0f - k1, 0.0f}, {-k2 * c, -k2, 1.0f}};
        const float K[3] = {k0, k1, k2};
        float AP[3][3];
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) AP[i][j] = A[i][0] * P[0][j] + A[i][1] * P[1][j] + A[i][2] * P[2][j];
        float N[3][3];
        for (int i = 0; i < 3; ++i)
          for (int j = i; j < 3; ++j)
            N[i][j] = AP[i][0] * A[j][0] + AP[i][1] * A[j][1] + AP[i][2] * A[j][2] + K[i] * K[j] * r;
        p00_ = N[0][0];
        p01_ = N[0][1];
        p02_ = N[0][2];
        p11_ = N[1][1];
        p12_ = N[1][2];
        p22_ = N[2][2];
        gatedRun_ = 0;
        lastObs_ = true;
        if (e > CEST_G_EVID_E_MIN && nHot_ < 0xFFFF) ++nHot_;  // evidence about g (heat load above the REL)
      } else if (!implausible) {
        gated();
      }
    }
  }
  guards();
  ++steps_;
}

void CoreKalman::guards() {
  if (p00_ < 1e-6f) p00_ = 1e-6f;
  if (p11_ < 1e-8f) p11_ = 1e-8f;
  if (p22_ < 1e-8f) p22_ = 1e-8f;
  const float l01 = sqrtf(p00_ * p11_), l02 = sqrtf(p00_ * p22_), l12 = sqrtf(p11_ * p22_);
  p01_ = clampf(p01_, -l01, l01);
  p02_ = clampf(p02_, -l02, l02);
  p12_ = clampf(p12_, -l12, l12);
  b_ = clampf(b_, -CEST_OFS_MAX, CEST_OFS_MAX);
  g_ = clampf(g_, heatGainFloor(), CEST_G_MAX);
  t_ = clampf(t_, 34.0f, 43.0f);
}

}  // namespace core
