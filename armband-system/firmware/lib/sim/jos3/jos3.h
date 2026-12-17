/*
 * JOS-3 human thermoregulation model -- C++14 port.
 *
 * This file is a C++ port of the JOS-3 implementation shipped in
 * pythermalcomfort 4.8.1 (PyPI wheel pythermalcomfort-4.8.1-py2.py3-none-any.whl):
 *   pythermalcomfort/models/jos3.py
 *   pythermalcomfort/jos3_functions/{construction,matrix,thermoregulation,parameters}.py
 *   pythermalcomfort/models/_pmv_ppd_optimized.py, models/pmv_ppd_iso.py
 *   pythermalcomfort/psychrometrics/antoine.py, utilities.py (body_surface_area)
 * Model: Y. Takahashi, A. Nomoto, S. Yoda, R. Hisayama, M. Ogata, Y. Ozeki,
 * S. Tanabe, "Thermoregulation model JOS-3 with new open source code",
 * Energy and Buildings 231 (2021) 110575, doi:10.1016/j.enbuild.2020.110575.
 * Original JOS-3 code: TanabeLab/JOS-3 (MIT License).
 *
 * ---------------------------------------------------------------------------
 * pythermalcomfort license (the ported source):
 *
 * MIT License
 *
 * Copyright (c) 2019 Federico Tartarini
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 * ---------------------------------------------------------------------------
 * The JOS-3 model code in pythermalcomfort derives from TanabeLab/JOS-3
 * (github.com/TanabeLab/JOS-3, master 3c74ee2a, 2023-10-29), license:
 *
 * MIT License
 *
 * Copyright (c) 2020 Yoshito Takahashi
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * C++ port: C++14 (g++ -std=gnu++14 -O2 -Wall, MinGW GCC 6.3 OK; add
 * -msse2 -mfpmath=sse on 32-bit x86 for numpy-identical sums), double
 * precision, no exceptions, no external libraries. The implicit heat-balance
 * step solves the 85x85 system with Gaussian elimination + partial pivoting
 * instead of numpy.linalg.inv; everything else follows the Python operation
 * order (including numpy's pairwise summation) so results match to ~1e-12.
 */
#ifndef JOS3_H_
#define JOS3_H_

namespace jos3 {

const int kNumSegments = 17;  // body segments
const int kNumNodes = 85;     // thermal nodes (1 central blood + segment layers)
const int kNumLimbs = 12;     // segments with a superficial vein (index 5..16)

// Segment order and names exactly as pythermalcomfort JOS3BodyParts.
// NOTE: in JOS-3 "shoulder" is the UPPER ARM and "arm" is the FOREARM.
extern const char* const kSegmentNames[kNumSegments];

enum Segment {
  HEAD = 0, NECK, CHEST, BACK, PELVIS,
  LEFT_SHOULDER, LEFT_ARM, LEFT_HAND,
  RIGHT_SHOULDER, RIGHT_ARM, RIGHT_HAND,
  LEFT_THIGH, LEFT_LEG, LEFT_FOOT,
  RIGHT_THIGH, RIGHT_LEG, RIGHT_FOOT
};

enum Sex { SEX_MALE = 0, SEX_FEMALE = 1 };
enum Posture { POSTURE_STANDING = 0, POSTURE_SITTING = 1, POSTURE_LYING = 2 };
// "harris-benedict" (default), "harris-benedict_origin", "japanese" (== "ganpule")
enum BmrEquation { BMR_HARRIS_BENEDICT = 0, BMR_HARRIS_BENEDICT_ORIGIN = 1, BMR_JAPANESE = 2 };
// "dubois" (default), "takahira", "fujimoto", "kurazumi"
enum BsaEquation { BSA_DUBOIS = 0, BSA_TAKAHIRA = 1, BSA_FUJIMOTO = 2, BSA_KURAZUMI = 3 };

// Body parameters; defaults = pythermalcomfort Default class.
struct BodyParams {
  double height;       // [m]          default 1.72
  double weight;       // [kg]         default 74.43
  double fat;          // [%]          default 15
  double age;          // [years]      default 20
  Sex sex;             //              default male
  double ci;           // [L/min/m2]   default 2.59 (cardiac index)
  BmrEquation bmr_equation;  //        default harris-benedict
  BsaEquation bsa_equation;  //        default dubois
  BodyParams()
      : height(1.72), weight(74.43), fat(15.0), age(20.0), sex(SEX_MALE),
        ci(2.59), bmr_equation(BMR_HARRIS_BENEDICT), bsa_equation(BSA_DUBOIS) {}
};

// JOS3.options (Python dict). Defaults match the Python constructor.
struct Options {
  bool nonshivering_thermogenesis;  // default true
  bool cold_acclimated;             // default false
  bool shivering_threshold;         // default false (Asaka 2016 threshold)
  double limit_dshiv_dt;            // [W/s] 0 = off (Python False); Python True == 0.0077
  bool bat_positive;                // default false
  Options()
      : nonshivering_thermogenesis(true), cold_acclimated(false),
        shivering_threshold(false), limit_dshiv_dt(0.0), bat_positive(false) {}
};

// Everything pythermalcomfort puts in one JOS3Output record, NOT rounded.
// As in Python: temperatures are the state AFTER the step; heat flows,
// blood flows, sweat etc. were computed from the state at the START of the
// step (they are the rates used to advance it).
struct StepOutput {
  double simulation_time;              // [s] elapsed (0 for the constructor record)
  double dt;                           // [s]
  double t_skin_mean;                  // [degC]
  double t_skin[kNumSegments];         // [degC]
  double t_core[kNumSegments];         // [degC]
  double w_mean;                       // [-] mean skin wettedness
  double w[kNumSegments];              // [-] skin wettedness
  double weight_loss_by_evap_and_res;  // [g/s] water loss (skin evap + respiration)
  double cardiac_output;               // [L/h]
  double q_thermogenesis_total;        // [W] total metabolic heat production
  double q_res;                        // [W] respiratory heat loss (sens + latent)
  double q_res_sensible;               // [W]
  double q_res_latent;                 // [W]
  double q_skin2env[kNumSegments];          // [W] total skin heat loss
  double q_skin2env_sensible[kNumSegments]; // [W]
  double q_skin2env_latent[kNumSegments];   // [W] (== e_skin)
  double t_core_set[kNumSegments];     // [degC] set point used this step
  double t_skin_set[kNumSegments];     // [degC]
  double t_cb;                         // [degC] central blood
  double t_artery[kNumSegments];       // [degC]
  double t_vein[kNumSegments];         // [degC]
  double t_superficial_vein[kNumLimbs];// [degC] limbs only (segments 5..16)
  double t_muscle[2];                  // [degC] head, pelvis
  double t_fat[2];                     // [degC] head, pelvis
  double to[kNumSegments];             // [degC] operative temperature
  double r_t[kNumSegments];            // [m2.K/W]
  double r_et[kNumSegments];           // [m2.kPa/W]
  double e_skin[kNumSegments];         // [W] evaporative loss (sweat + diffusion)
  double e_max[kNumSegments];          // [W]
  double e_sweat[kNumSegments];        // [W] evaporative loss by sweating only
  double bf_core[kNumSegments];        // [L/h]
  double bf_muscle[kNumSegments];      // [L/h] (non-zero only head, pelvis)
  double bf_fat[kNumSegments];         // [L/h] (non-zero only head, pelvis)
  double bf_skin[kNumSegments];        // [L/h]
  double bf_ava_hand;                  // [L/h] one hand
  double bf_ava_foot;                  // [L/h] one foot
  double q_bmr_core[kNumSegments];     // [W]
  double q_bmr_muscle[kNumSegments];   // [W]
  double q_bmr_fat[kNumSegments];      // [W]
  double q_bmr_skin[kNumSegments];     // [W]
  double q_work[kNumSegments];         // [W]
  double q_shiv[kNumSegments];         // [W]
  double q_nst[kNumSegments];          // [W]
  double q_thermogenesis_core[kNumSegments];   // [W]
  double q_thermogenesis_muscle[kNumSegments]; // [W]
  double q_thermogenesis_fat[kNumSegments];    // [W]
  double q_thermogenesis_skin[kNumSegments];   // [W]
};

class Jos3 {
 public:
  // Same defaults as pythermalcomfort JOS3(). The constructor runs the
  // set-point reset (PMV=0 search + 10 passive steady steps), like Python.
  Jos3();
  explicit Jos3(const BodyParams& body);
  Jos3(double height, double weight, double fat, double age, Sex sex,
       double ci = 2.59, BmrEquation bmr = BMR_HARRIS_BENEDICT,
       BsaEquation bsa = BSA_DUBOIS);

  // Python raises ValueError for out-of-range body parameters
  // (height 0.5..3 m, weight 20..200 kg, age 5..100, fat 1..90 %).
  // Here: valid() is false, error() says why, step() refuses to run.
  bool valid() const { return valid_; }
  const char* error() const { return error_; }

  // ---- Inputs (whole body = same value on all 17 segments, or per segment) ----
  void setTdb(double t);                          // air temperature [degC]
  void setTdb(const double t[kNumSegments]);
  void setTr(double t);                           // mean radiant temperature [degC]
  void setTr(const double t[kNumSegments]);
  void setTo(double t);                           // Python `to` setter: tdb = tr = t
  void setTo(const double t[kNumSegments]);
  void setRh(double rh);                          // relative humidity [%]
  void setRh(const double rh[kNumSegments]);
  void setV(double v);                            // air speed [m/s]
  void setV(const double v[kNumSegments]);
  void setClo(double clo);                        // clothing insulation [clo]
  void setClo(const double clo[kNumSegments]);
  void setIclo(double i);                         // vapour permeation eff. [-] (Python _iclo, default 0.45)
  void setIclo(const double i[kNumSegments]);
  void setPar(double par);                        // physical activity ratio [-] (>= 1)
  void setPosture(Posture p);
  // Python string semantics: "standing"; "sitting"/"sedentary"; "lying"/"supine"
  // (case-insensitive). Unknown string: posture unchanged, returns false.
  bool setPosture(const char* name);
  // Manual hc / hr override (Python model._hc / model._hr). nullptr clears it.
  void setHcOverride(const double hc[kNumSegments]);
  void setHrOverride(const double hr[kNumSegments]);
  // External heat gain per node [W] (Python ex_q).
  void setExtraHeat(int node, double watts);
  Options& options() { return options_; }
  const Options& options() const { return options_; }

  // ---- Simulation ----
  // One JOS3.simulate(times=1, dtime) step. Returns false and leaves the
  // state untouched (temperatures, last(), time, water loss, shivering memory)
  // if the model is invalid, any input or dtime is NaN/Inf, par < 1, the
  // linear solve fails, or the new temperatures are not finite. (Python has
  // no such check: a NaN input there turns every node into NaN for good.)
  bool step(double dtime_s = 60.0);

  // ---- State getters (current state, i.e. after the last step) ----
  double coreTemp(int seg) const;                 // [degC]
  double skinTemp(int seg) const;                 // [degC]
  void coreTemps(double out[kNumSegments]) const;
  void skinTemps(double out[kNumSegments]) const;
  double pelvisCoreTemp() const { return coreTemp(PELVIS); }  // rectal proxy / true core
  double meanSkinTemp() const;                    // [degC] BSA-weighted (standard body weights)
  double centralBloodTemp() const;                // [degC] t_cb
  double arteryTemp(int seg) const;
  double veinTemp(int seg) const;
  double superficialVeinTemp(int seg) const;      // seg 5..16, NaN otherwise
  double muscleTemp(int seg) const;               // HEAD or PELVIS only, NaN otherwise
  double fatTemp(int seg) const;                  // HEAD or PELVIS only, NaN otherwise
  const double* bodyTemps() const { return t_body_; }  // all 85 nodes
  void setBodyTemps(const double t[kNumNodes]);
  void setCoreTemps(double t);                    // Python t_core setter
  void setSkinTemps(double t);                    // Python t_skin setter
  double coreSetPoint(int seg) const { return cr_set_point_[seg]; }
  double skinSetPoint(int seg) const { return sk_set_point_[seg]; }
  double bsa(int seg) const { return bsa_[seg]; } // [m2]
  double bsaTotal() const;                        // [m2]
  double bmrWm2() const;                          // Python JOS3.bmr [W/m2]
  double bmrW() const;                            // basal metabolic rate [W]
  double simulationTime() const { return time_s_; }  // [s]

  // ---- Last-step outputs (rates computed for the last step) ----
  const StepOutput& last() const { return out_; }
  double cardiacOutput() const { return out_.cardiac_output; }          // [L/h]
  double metabolicRate() const { return out_.q_thermogenesis_total; }   // [W]
  double evapHeatLossSkin() const;     // [W] sum e_skin (sweat + diffusion)
  double sweatEvapHeatLoss() const;    // [W] sum e_sweat
  double sweatRate() const;            // [g/s] sum e_sweat / 2418
  double waterLossRate() const { return out_.weight_loss_by_evap_and_res; }  // [g/s]
  double waterLossTotal() const { return water_loss_g_; }  // [g] sum of rate*dt over step() calls (not in Python)

  static const char* segmentName(int seg);

 private:
  void init(const BodyParams& body);
  void resetSetPoint();
  bool run(double dtime, bool passive);
  double pmvZeroOperativeTemp(double v, double rh, double met, double clo) const;

  // body
  BodyParams body_;
  bool valid_;
  char error_[96];
  double bsa_rate_;
  double bsa_[kNumSegments];
  double bfb_rate_;
  double cdt_[kNumNodes * kNumNodes];  // conductance [W/K]
  double cap_[kNumNodes];              // capacity [J/K]
  // node indices
  int idx_artery_[kNumSegments], idx_vein_[kNumSegments], idx_sfvein_[kNumSegments];
  int idx_core_[kNumSegments], idx_muscle_[kNumSegments], idx_fat_[kNumSegments];
  int idx_skin_[kNumSegments];
  // state
  double cr_set_point_[kNumSegments];
  double sk_set_point_[kNumSegments];
  double t_body_[kNumNodes];
  // inputs
  double tdb_[kNumSegments], tr_[kNumSegments], rh_[kNumSegments], v_[kNumSegments];
  double clo_[kNumSegments], iclo_[kNumSegments];
  double par_;
  Posture posture_;
  bool hc_override_, hr_override_;
  double hc_manual_[kNumSegments], hr_manual_[kNumSegments];
  double ex_q_[kNumNodes];
  Options options_;
  bool ava_zero_;
  double pre_shiv_;   // Python module global PRE_SHIV (per instance here)
  double time_s_;
  double water_loss_g_;
  StepOutput out_;
  // scratch for the linear system (kept off the stack)
  double a_[kNumNodes * kNumNodes];
};

// Mean radiant temperature from a globe thermometer, ISO 7726:1998 Annex B.
// Uses the larger of the natural (1.4 (|tg-ta|/D)^0.25) and forced
// (6.3 va^0.6 / D^0.4) globe convection coefficients:
//   forced:  Tr = [(tg+273)^4 + 1.1e8 va^0.6/(eps D^0.4) (tg-ta)]^(1/4) - 273
//   natural: Tr = [(tg+273)^4 + 0.25e8/eps (|tg-ta|/D)^0.25 (tg-ta)]^(1/4) - 273
// Forced wins above roughly 0.15-0.2 m/s for a 0.15 m globe.
// tg, ta [degC], v [m/s], D [m], emissivity [-].
double meanRadiantFromGlobe(double tg, double ta, double v, double D = 0.15,
                            double emissivity = 0.95);

}  // namespace jos3

#endif  // JOS3_H_
