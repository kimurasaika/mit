// sim_body.h - the virtual worker's thermal body for the simulator: JOS-3
// (lib/sim/jos3/, a C++ port of pythermalcomfort 4.8.1, MIT) plus our own
// heart-rate layer on top of its cardiac output. Native only.
//
// Every number here and its source: docs/SIMULATOR.md.
//
//   * JOS-3 is stepped once per simulated minute (dtime 60 s). Temperatures
//     are linearly interpolated inside the minute (from the state at the start
//     of the minute to the state the step computed for its end); the HR demand
//     is interpolated from the previous minute's value to this minute's value,
//     which gives a ~1 min on/off ramp, close to the HR kinetics at work onset.
//   * Truth: core = JOS-3 pelvis core (rectal proxy); skin under the armband =
//     left upper-arm skin (JOS-3 segment LEFT_SHOULDER; JOS-3 "arm" is the forearm).
//   * HR demand = cardiac output / stroke volume:
//       SV = SV0 * (1 + kSvRise * (1 - exp(-(par - parRest) / kSvPar))) / (1 + kSvDehyd * D)
//     SV0 is calibrated per body so HR = hr_rest at seated rest in neutral
//     conditions; D = net water deficit, % of body mass (JOS-3 water loss minus
//     what the worker drank). HR = min(demand, HRmax = 208 - 0.7 age);
//     hrCapped() says the demand is above HRmax (JOS-3 has no cardiac limit).
//   * Drinking: in a rest break the worker drinks (absorbed at <= kDrinkLh)
//     until kReplaceFrac of the gross water loss is replaced.
#pragma once
#include <stdint.h>

namespace jos3 {
class Jos3;
}

namespace sim {

// Body profile (CLI: --sex --age --height --weight --fat --hr-rest).
struct BodyProfile {
  bool female = false;
  double age = 32.0;       // years
  double heightM = 1.70;   // m
  double weightKg = 65.0;  // kg
  double fatPct = 18.0;    // % body fat
  double hrRest = 68.0;    // bpm, seated rest in neutral conditions
};

// ISO 8996 metabolic rate classes (Annex A, mean value of each class).
enum class MetClass : uint8_t { Resting = 0, Low = 1, Moderate = 2, High = 3, VeryHigh = 4 };
double isoMetabolicWm2(MetClass c);  // 65, 100, 165, 230, 290 W/m2
const char* metClassName(MetClass c);

// What the body is exposed to / does during the next JOS-3 minute.
struct BodyInputs {
  double ta = 30.0;    // air temperature at the worker, C
  double rh = 60.0;    // relative humidity, %
  double tr = 30.0;    // mean radiant temperature, C
  double v = 0.5;      // air speed, m/s
  double clo = 0.6;    // clothing insulation, clo (whole body)
  double par = 1.4;    // physical activity ratio = metabolic rate / BMR
  int posture = 0;     // 0 standing, 1 sitting, 2 lying (jos3::Posture)
  bool drinking = false;  // in a break: the worker may drink
};

// Constants of the HR layer and the drinking model (see docs/SIMULATOR.md).
struct HrModelParams {
  double svRise = 0.30;      // SV rise from rest to the plateau (fraction of SV0)
  double svPar = 2.0;        // par above rest for 63 % of that rise (86 % at the ISO high class)
  double svDehyd = 0.025;    // SV / (1 + svDehyd * D): ~3-5 bpm per % body mass at HR 120-200
  double replaceFrac = 0.60; // drinking replaces 60 % of the gross water loss
  double drinkLh = 1.2;      // max absorbed drinking rate, L/h
  double neutralTo = 26.0;   // SV0 calibration: operative temperature, C (RH 50 %, v 0.1, clo 0.6, sitting)
  int calibMin = 120;        // SV0 calibration: minutes to steady state
};

class Jos3Body {
 public:
  explicit Jos3Body(const BodyProfile& p, const HrModelParams& hp = HrModelParams());
  ~Jos3Body();
  bool valid() const { return valid_; }
  const char* error() const;

  // Start state: `minutes` JOS-3 steps under `in` (e.g. sitting in the shade
  // before the shift). Resets the water balance and the interpolation.
  void precondition(const BodyInputs& in, int minutes);

  // true when the next JOS-3 minute must be computed (call stepMinute()).
  bool due() const { return phase_ >= 60.0; }
  void stepMinute(const BodyInputs& in);
  void advance(double dtS) { phase_ += dtS; }

  // ---- truth, interpolated inside the current minute ----
  double coreC() const;         // pelvis core, C
  double armSkinC() const;      // left upper-arm skin, C
  double meanSkinC() const;     // mean skin, C
  double hrDemand() const;      // CO / SV, bpm (no HRmax clamp)
  double hrBase() const;        // min(hrDemand, hrMax), bpm
  bool hrCapped() const { return hrDemand() > hrMax_; }
  double coLmin() const;        // JOS-3 cardiac output, L/min
  double waterLossPct() const;  // net water deficit, % body mass (loss - drunk)
  double sweatLh() const;       // JOS-3 water loss rate (skin evaporation + respiration), L/h

  // ---- body constants ----
  double hrMax() const { return hrMax_; }
  double sv0() const { return sv0_; }          // mL, seated rest
  double coRestLmin() const { return coRest_; }  // L/min, the SV0 calibration point
  double bmrWm2() const { return bmrWm2_; }
  double bmrW() const { return bmrW_; }
  double bsaM2() const { return bsa_; }
  double parFor(MetClass c) const;             // ISO class W/m2 / BMR W/m2 (>= 1)
  double strokeVolume(double par, double deficitPct) const;  // mL
  const BodyProfile& profile() const { return prof_; }

  // ---- totals since precondition() ----
  double grossWaterLossG() const { return gross1_; }
  double drunkG() const { return drunk_; }
  double minutes() const { return minutes_; }

 private:
  double frac() const;
  double lerp(double a, double b) const { return a + (b - a) * frac(); }

  BodyProfile prof_;
  HrModelParams hp_;
  jos3::Jos3* m_;
  bool valid_;
  double hrMax_, sv0_, coRest_, bmrWm2_, bmrW_, bsa_, parRest_;
  double phase_;  // s since the last step
  // interpolation endpoints
  double core0_, core1_, skin0_, skin1_, msk0_, msk1_;
  double hrd0_, hrd1_, co0_, co1_, wl0_, wl1_;
  double def0_, def1_;   // net deficit at the start / end of the minute, g
  double gross1_, drunk_;
  double minutes_;
};

}  // namespace sim
