#include "sim_body.h"

#include <math.h>

#include "jos3/jos3.h"

namespace sim {

namespace {
// ISO 8996:2004 Annex A, Table A.2: mean metabolic rate of each class, W/m2 (docs/SIMULATOR.md 3.5).
const double kIsoWm2[5] = {65.0, 100.0, 165.0, 230.0, 290.0};
const char* const kIsoName[5] = {"resting", "low", "moderate", "high", "very_high"};

jos3::Posture toPosture(int p) {
  if (p == 1) return jos3::POSTURE_SITTING;
  if (p == 2) return jos3::POSTURE_LYING;
  return jos3::POSTURE_STANDING;
}

void applyInputs(jos3::Jos3& m, const BodyInputs& in) {
  m.setTdb(in.ta);
  m.setTr(in.tr);
  m.setRh(in.rh);
  m.setV(in.v);
  m.setClo(in.clo);
  m.setPar(in.par < 1.0 ? 1.0 : in.par);
  m.setPosture(toPosture(in.posture));
}
}  // namespace

double isoMetabolicWm2(MetClass c) { return kIsoWm2[(int)c]; }
const char* metClassName(MetClass c) { return kIsoName[(int)c]; }

Jos3Body::Jos3Body(const BodyProfile& p, const HrModelParams& hp)
    : prof_(p),
      hp_(hp),
      m_(nullptr),
      valid_(false),
      hrMax_(0),
      sv0_(0),
      coRest_(0),
      bmrWm2_(0),
      bmrW_(0),
      bsa_(0),
      parRest_(1),
      phase_(60.0),
      core0_(37), core1_(37), skin0_(34), skin1_(34), msk0_(34), msk1_(34),
      hrd0_(p.hrRest), hrd1_(p.hrRest), co0_(0), co1_(0), wl0_(0), wl1_(0),
      def0_(0), def1_(0), gross1_(0), drunk_(0), minutes_(0) {
  m_ = new jos3::Jos3(p.heightM, p.weightKg, p.fatPct, p.age, p.female ? jos3::SEX_FEMALE : jos3::SEX_MALE);
  valid_ = m_->valid();
  // Tanaka H, Monahan KD, Seals DR. J Am Coll Cardiol 2001;37:153-156.
  hrMax_ = 208.0 - 0.7 * p.age;
  if (!valid_) return;
  bmrWm2_ = m_->bmrWm2();
  bmrW_ = m_->bmrW();
  bsa_ = m_->bsaTotal();
  parRest_ = parFor(MetClass::Resting);

  // SV0: the cardiac output of this body at seated rest in neutral conditions,
  // divided by its resting HR. A separate model so the worker's state is untouched.
  jos3::Jos3* cal = new jos3::Jos3(p.heightM, p.weightKg, p.fatPct, p.age,
                                   p.female ? jos3::SEX_FEMALE : jos3::SEX_MALE);
  BodyInputs n;
  n.ta = n.tr = hp_.neutralTo;
  n.rh = 50.0;
  n.v = 0.1;
  n.clo = 0.6;
  n.par = parRest_;
  n.posture = 1;
  applyInputs(*cal, n);
  for (int i = 0; i < hp_.calibMin; ++i) cal->step(60.0);
  coRest_ = cal->cardiacOutput() / 60.0;
  delete cal;
  sv0_ = coRest_ * 1000.0 / prof_.hrRest;
}

Jos3Body::~Jos3Body() { delete m_; }

const char* Jos3Body::error() const { return m_ ? m_->error() : "no model"; }

double Jos3Body::parFor(MetClass c) const {
  if (bmrWm2_ <= 0) return 1.0;
  const double par = isoMetabolicWm2(c) / bmrWm2_;
  return par < 1.0 ? 1.0 : par;
}

double Jos3Body::strokeVolume(double par, double deficitPct) const {
  const double x = par - parRest_;
  const double rise = x > 0 ? hp_.svRise * (1.0 - exp(-x / hp_.svPar)) : 0.0;
  const double d = deficitPct > 0 ? deficitPct : 0.0;
  return sv0_ * (1.0 + rise) / (1.0 + hp_.svDehyd * d);
}

void Jos3Body::precondition(const BodyInputs& in, int minutes) {
  if (!valid_) return;
  applyInputs(*m_, in);
  for (int i = 0; i < minutes; ++i) m_->step(60.0);
  core0_ = core1_ = m_->pelvisCoreTemp();
  skin0_ = skin1_ = m_->skinTemp(jos3::LEFT_SHOULDER);
  msk0_ = msk1_ = m_->meanSkinTemp();
  co0_ = co1_ = m_->cardiacOutput() / 60.0;
  wl0_ = wl1_ = m_->waterLossRate() * 3.6;  // g/s -> L/h
  hrd0_ = hrd1_ = co1_ * 1000.0 / strokeVolume(in.par, 0.0);
  def0_ = def1_ = gross1_ = drunk_ = 0.0;
  minutes_ = 0;
  phase_ = 60.0;  // the first stepMinute() is due at once
}

void Jos3Body::stepMinute(const BodyInputs& in) {
  phase_ = phase_ >= 60.0 ? phase_ - 60.0 : 0.0;
  if (phase_ > 60.0) phase_ = 0.0;
  if (!valid_) return;
  core0_ = core1_;
  skin0_ = skin1_;
  msk0_ = msk1_;
  hrd0_ = hrd1_;
  co0_ = co1_;
  wl0_ = wl1_;
  def0_ = def1_;
  applyInputs(*m_, in);
  if (!m_->step(60.0)) return;  // refused (non-finite input): hold the last state
  core1_ = m_->pelvisCoreTemp();
  skin1_ = m_->skinTemp(jos3::LEFT_SHOULDER);
  msk1_ = m_->meanSkinTemp();
  co1_ = m_->cardiacOutput() / 60.0;
  wl1_ = m_->waterLossRate() * 3.6;
  gross1_ += m_->waterLossRate() * 60.0;
  if (in.drinking) {
    double want = hp_.replaceFrac * gross1_ - drunk_;
    const double maxG = hp_.drinkLh * 1000.0 / 60.0;  // g per minute
    if (want > maxG) want = maxG;
    if (want > 0) drunk_ += want;
  }
  def1_ = gross1_ - drunk_;
  const double dPct = 0.5 * (def0_ + def1_) / (prof_.weightKg * 1000.0) * 100.0;
  hrd1_ = co1_ * 1000.0 / strokeVolume(in.par, dPct);
  minutes_ += 1;
}

double Jos3Body::frac() const {
  const double f = phase_ / 60.0;
  return f < 0 ? 0 : (f > 1 ? 1 : f);
}

double Jos3Body::coreC() const { return lerp(core0_, core1_); }
double Jos3Body::armSkinC() const { return lerp(skin0_, skin1_); }
double Jos3Body::meanSkinC() const { return lerp(msk0_, msk1_); }
double Jos3Body::hrDemand() const { return lerp(hrd0_, hrd1_); }
double Jos3Body::hrBase() const {
  const double d = hrDemand();
  return d > hrMax_ ? hrMax_ : d;
}
double Jos3Body::coLmin() const { return lerp(co0_, co1_); }
double Jos3Body::waterLossPct() const { return lerp(def0_, def1_) / (prof_.weightKg * 1000.0) * 100.0; }
double Jos3Body::sweatLh() const { return lerp(wl0_, wl1_); }

}  // namespace sim
