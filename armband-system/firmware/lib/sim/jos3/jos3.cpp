/*
 * JOS-3 human thermoregulation model -- C++14 port of pythermalcomfort 4.8.1
 * (models/jos3.py + jos3_functions/ construction, matrix, thermoregulation, parameters). See jos3.h for the full
 * MIT copyright and permission notices of pythermalcomfort
 * (Copyright (c) 2019 Federico Tartarini) and TanabeLab/JOS-3
 * (Copyright (c) 2020 Yoshito Takahashi), which apply to this file.
 *
 * MIT License (pythermalcomfort) -- Copyright (c) 2019 Federico Tartarini
 * MIT License (JOS-3)            -- Copyright (c) 2020 Yoshito Takahashi
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * C++ port of pythermalcomfort 4.8.1 (PyPI wheel, sha of source not
 * published; files listed in jos3.h). Operation order follows the Python
 * code line by line; numpy .sum()/np.average use numpy's pairwise sum.
 */
#include "jos3.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace jos3 {

const char* const kSegmentNames[kNumSegments] = {
    "head",           "neck",      "chest",     "back",      "pelvis",
    "left_shoulder",  "left_arm",  "left_hand", "right_shoulder",
    "right_arm",      "right_hand", "left_thigh", "left_leg", "left_foot",
    "right_thigh",    "right_leg", "right_foot"};

namespace {

const int N = kNumSegments;
const int NN = kNumNodes;

// parameters.py Default
const double kDefaultWeight = 74.43;
const double kBloodFlowRate = 290.0;  // [L/h]
const double kLocalBsa[N] = {0.110, 0.029, 0.175, 0.161, 0.221, 0.096,
                             0.063, 0.050, 0.096, 0.063, 0.050, 0.209,
                             0.112, 0.056, 0.209, 0.112, 0.056};
const double kMetToWm2 = 58.15;     // utilities.met_to_w_m2
const double kMathE = 2.718281828459045;  // Python math.e

// numpy pairwise summation (numpy/_core/src/umath/loops_utils.h.src,
// pairwise_sum_DOUBLE) for a contiguous float64 array, as used by
// ndarray.sum() / np.add.reduce (initial value 0).
double npSum(const double* a, int n) {
  if (n < 8) {
    double res = 0.0;
    for (int i = 0; i < n; ++i) res += a[i];
    return res;
  } else if (n <= 128) {
    double r[8];
    for (int j = 0; j < 8; ++j) r[j] = a[j];
    int i;
    for (i = 8; i < n - (n % 8); i += 8) {
      for (int j = 0; j < 8; ++j) r[j] += a[i + j];
    }
    double res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i) res += a[i];
    return res;
  } else {
    int n2 = n / 2;
    n2 -= n2 % 8;
    return npSum(a, n2) + npSum(a + n2, n - n2);
  }
}

// np.average(a, weights=w) == (a*w).sum() / w.sum()
double npAverage(const double* a, const double* w, int n) {
  double prod[NN];
  for (int i = 0; i < n; ++i) prod[i] = a[i] * w[i];
  return npSum(prod, n) / npSum(w, n);
}

// np.round(x, 2) == rint(x * 100) / 100 (round half to even)
double npRound2(double x) { return std::rint(x * 100.0) / 100.0; }

// psychrometrics.antoine: saturated vapour pressure [kPa]
double antoine(double t) { return std::pow(kMathE, 16.6536 - 4030.183 / (t + 235.0)); }

// utilities.body_surface_area [m2]
double bodySurfaceArea(double weight, double height, BsaEquation eq) {
  switch (eq) {
    case BSA_TAKAHIRA: return 0.2042 * std::pow(weight, 0.425) * std::pow(height, 0.725);
    case BSA_FUJIMOTO: return 0.1882 * std::pow(weight, 0.444) * std::pow(height, 0.663);
    case BSA_KURAZUMI: return 0.2440 * std::pow(weight, 0.383) * std::pow(height, 0.693);
    case BSA_DUBOIS:
    default: return 0.202 * std::pow(weight, 0.425) * std::pow(height, 0.725);
  }
}

// thermoregulation.basal_met [W]
double basalMet(double height, double weight, double age, Sex sex, BmrEquation eq) {
  double bmr;
  if (eq == BMR_HARRIS_BENEDICT) {
    if (sex == SEX_MALE) bmr = 88.362 + 13.397 * weight + 500.3 * height - 5.677 * age;
    else bmr = 447.593 + 9.247 * weight + 479.9 * height - 4.330 * age;
  } else if (eq == BMR_HARRIS_BENEDICT_ORIGIN) {
    if (sex == SEX_MALE) bmr = 66.4730 + 13.7516 * weight + 500.33 * height - 6.7550 * age;
    else bmr = 655.0955 + 9.5634 * weight + 184.96 * height - 4.6756 * age;
  } else {  // japanese / ganpule (Ganpule et al., 2007)
    if (sex == SEX_MALE) bmr = 0.0481 * weight + 2.34 * height - 0.0138 * age - 0.4235;
    else bmr = 0.0481 * weight + 2.34 * height - 0.0138 * age - 0.9708;
    bmr *= 1000 / 4.186;
  }
  bmr *= 0.048;  // [kcal/day] to [W]
  const double min_bmr_in_w = 68;
  if (min_bmr_in_w > bmr) bmr = min_bmr_in_w;  // Python max(bmr, 68)
  return bmr;
}

// _pmv_ppd_optimized (numba, ISO 7730:2025 Annex D initial guess).
// x**4 with an integer literal is compiled by numba as (x*x)*(x*x).
inline double pow4(double x) { double s = x * x; return s * s; }

double pmvIso(double tdb, double tr, double vr, double rh, double met, double clo) {
  const double wme = 0.0;
  double pa = rh * 10 * std::exp(16.6536 - 4030.183 / (tdb + 235));
  double icl = 0.155 * clo;
  double m = met * kMetToWm2;
  double w = wme * kMetToWm2;
  double mw = m - w;
  double f_cl = (icl <= 0.078) ? 1 + 1.29 * icl : 1.05 + 0.645 * icl;
  double hcf = 12.1 * std::sqrt(vr);
  double hc = hcf;
  double taa = tdb + 273;
  double tra = tr + 273;
  double t_cla = taa + (35.5 - tdb) / (3.5 * (6.45 * icl + 0.1));
  double p1 = icl * f_cl;
  double p2 = p1 * 3.96;
  double p3 = p1 * 100;
  double p4 = p1 * taa;
  double p5 = (308.7 - 0.028 * mw) + (p2 * pow4(tra / 100.0));
  double xn = t_cla / 100;
  double xf = t_cla / 50;
  const double eps = 0.00015;
  int n = 0;
  while (std::fabs(xn - xf) > eps) {
    xf = (xf + xn) / 2;
    double hcn = 2.38 * std::pow(std::fabs(100.0 * xf - taa), 0.25);
    hc = (hcf > hcn) ? hcf : hcn;  // Python max(hcn, hcf)
    xn = (p5 + p4 * hc - p2 * pow4(xf)) / (100 + p3 * hc);
    ++n;
    if (n > 150) return NAN;  // Python raises StopIteration
  }
  double tcl = 100 * xn - 273;
  double hl1 = 3.05 * 0.001 * (5733 - (6.99 * mw) - pa);
  double hl2 = (mw > kMetToWm2) ? 0.42 * (mw - kMetToWm2) : 0;
  double hl3 = 1.7 * 0.00001 * m * (5867 - pa);
  double hl4 = 0.0014 * m * (34 - tdb);
  double hl5 = 3.96 * f_cl * (pow4(xn) - pow4(tra / 100.0));
  double hl6 = f_cl * hc * (tcl - tdb);
  double ts = 0.303 * std::exp(-0.036 * m) + 0.028;
  return ts * (mw - hl1 - hl2 - hl3 - hl4 - hl5 - hl6);
}

// ---- thermoregulation.py coefficient tables ----
const double kHcNatStanding[N] = {4.48, 4.48, 2.97, 2.91, 2.85, 3.61, 3.55, 3.67, 3.61,
                                  3.55, 3.67, 2.80, 2.04, 2.04, 2.80, 2.04, 2.04};
const double kHcNatSitting[N] = {4.75, 4.75, 3.12, 2.48, 1.84, 3.76, 3.62, 2.06, 3.76,
                                 3.62, 2.06, 2.98, 2.98, 2.62, 2.98, 2.98, 2.62};
const double kHcNatLyingA[N] = {1.105, 1.105, 1.211, 1.211, 1.211, 0.913, 2.081, 2.178, 0.913,
                                2.081, 2.178, 0.945, 0.385, 0.200, 0.945, 0.385, 0.200};
const double kHcNatLyingB[N] = {0.345, 0.345, 0.046, 0.046, 0.046, 0.373, 0.850, 0.297, 0.373,
                                0.850, 0.297, 0.447, 0.580, 0.966, 0.447, 0.580, 0.966};
const double kHcForcedA[N] = {15.0, 15.0, 11.0, 17.0, 13.0, 17.0, 17.0, 20.0, 17.0,
                              17.0, 20.0, 14.0, 15.8, 15.1, 14.0, 15.8, 15.1};
const double kHcForcedB[N] = {0.62, 0.62, 0.67, 0.49, 0.60, 0.59, 0.61, 0.60, 0.59,
                              0.61, 0.60, 0.61, 0.74, 0.62, 0.61, 0.74, 0.62};
const double kHrStanding[N] = {4.89, 4.89, 4.32, 4.09, 4.32, 4.55, 4.43, 4.21, 4.55,
                               4.43, 4.21, 4.77, 5.34, 6.14, 4.77, 5.34, 6.14};
const double kHrSitting[N] = {4.96, 4.96, 3.99, 4.64, 4.21, 4.96, 4.21, 4.74, 4.96,
                              4.21, 4.74, 4.10, 4.74, 6.36, 4.10, 4.74, 6.36};
const double kHrLying[N] = {5.475, 5.475, 3.463, 3.463, 3.463, 4.249, 4.835, 4.119, 4.249,
                            4.835, 4.119, 4.440, 5.547, 6.085, 4.440, 5.547, 6.085};
const double kReceptor[N] = {0.0549, 0.0146, 0.1492, 0.1321, 0.2122, 0.0227, 0.0117, 0.0923, 0.0227,
                             0.0117, 0.0923, 0.0501, 0.0251, 0.0167, 0.0501, 0.0251, 0.0167};
const double kSkinSweat[N] = {0.064, 0.017, 0.146, 0.129, 0.206, 0.051, 0.026, 0.0155, 0.051,
                              0.026, 0.0155, 0.073, 0.036, 0.0175, 0.073, 0.036, 0.0175};
const double kSdSweatOld[N] = {0.69, 0.69, 0.59, 0.52, 0.40, 0.75, 0.75, 0.75, 0.75,
                               0.75, 0.75, 0.40, 0.40, 0.40, 0.40, 0.40, 0.40};
const double kBfbSk[N] = {1.754, 0.325, 1.967, 1.475, 2.272, 0.91, 0.508, 1.114, 0.91,
                          0.508, 1.114, 1.456, 0.651, 0.934, 1.456, 0.651, 0.934};
const double kSkinDilat[N] = {0.0692, 0.0992, 0.0580, 0.0679, 0.0707, 0.0400, 0.0373, 0.0632, 0.0400,
                              0.0373, 0.0632, 0.0736, 0.0411, 0.0623, 0.0736, 0.0411, 0.0623};
const double kSkinStric[N] = {0.0213, 0.0213, 0.0638, 0.0638, 0.0638, 0.0213, 0.0213, 0.1489, 0.0213,
                              0.0213, 0.1489, 0.0213, 0.0213, 0.1489, 0.0213, 0.0213, 0.1489};
const double kSdDilatOld[N] = {0.91, 0.91, 0.47, 0.47, 0.31, 0.47, 0.47, 0.47, 0.47,
                               0.47, 0.47, 0.31, 0.31, 0.31, 0.31, 0.31, 0.31};
const double kMbfCr[N] = {0.19551, 0.00324, 0.28689, 0.25677, 0.09509, 0.01435, 0.00409, 0.00106, 0.01435,
                          0.00409, 0.00106, 0.01557, 0.00422, 0.00250, 0.01557, 0.00422, 0.00250};
const double kMbfMs[N] = {0.00252, 0.0, 0.0, 0.0, 0.04804, 0.0, 0.0, 0.0, 0.0,
                          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const double kMbfFat[N] = {0.00127, 0.0, 0.0, 0.0, 0.00950, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const double kMbfSk[N] = {0.00152, 0.00033, 0.00211, 0.00187, 0.00300, 0.00059, 0.00031, 0.00059, 0.00059,
                          0.00031, 0.00059, 0.00144, 0.00027, 0.00118, 0.00144, 0.00027, 0.00118};
const double kWorkf[N] = {0, 0, 0.091, 0.08, 0.129, 0.0262, 0.0139, 0.005, 0.0262,
                          0.0139, 0.005, 0.2010, 0.0990, 0.005, 0.2010, 0.0990, 0.005};
const double kShivf[N] = {0.0339, 0.0436, 0.27394, 0.24102, 0.38754, 0.00243, 0.00137, 0.0002, 0.00243,
                          0.00137, 0.0002, 0.0039, 0.00175, 0.00035, 0.0039, 0.00175, 0.00035};
const double kNstf[N] = {0.000, 0.190, 0.000, 0.190, 0.190, 0.215, 0.000, 0.000, 0.215,
                         0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000};
const double kBfbCore[N] = {35.251, 15.240, 89.214, 87.663, 18.686, 1.808, 0.940, 0.217, 1.808,
                            0.940, 0.217, 1.406, 0.164, 0.080, 1.406, 0.164, 0.080};
const double kBfbMuscle[N] = {0.682, 0.0, 0.0, 0.0, 12.614, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const double kBfbFat[N] = {0.265, 0.0, 0.0, 0.0, 2.219, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

// ---- construction.py tables ----
const double kCdtCrSk[5][N] = {
    {1.341, 0.930, 1.879, 1.729, 2.370, 1.557, 1.018, 2.210, 1.557, 1.018, 2.210, 2.565, 1.378, 3.404, 2.565, 1.378, 3.404},
    {1.311, 0.909, 1.785, 1.643, 2.251, 1.501, 0.982, 2.183, 1.501, 0.982, 2.183, 2.468, 1.326, 3.370, 2.468, 1.326, 3.370},
    {1.282, 0.889, 1.698, 1.563, 2.142, 1.448, 0.947, 2.156, 1.448, 0.947, 2.156, 2.375, 1.276, 3.337, 2.375, 1.276, 3.337},
    {1.255, 0.870, 1.618, 1.488, 2.040, 1.396, 0.913, 2.130, 1.396, 0.913, 2.130, 2.285, 1.227, 3.304, 2.285, 1.227, 3.304},
    {1.227, 0.852, 1.542, 1.419, 1.945, 1.346, 0.880, 1.945, 1.346, 0.880, 1.945, 2.198, 1.181, 3.271, 2.198, 1.181, 3.271}};
const double kCdtVesCr[N] = {0, 0, 0, 0, 0, 0.586, 0.383, 1.534, 0.586, 0.383, 1.534, 0.810, 0.435, 1.816, 0.810, 0.435, 1.816};
const double kCdtSfvSk[N] = {0, 0, 0, 0, 0, 57.735, 37.768, 16.634, 57.735, 37.768, 16.634, 102.012, 54.784, 24.277, 102.012, 54.784, 24.277};
const double kCdtArtVein[N] = {0, 0, 0, 0, 0, 0.537, 0.351, 0.762, 0.537, 0.351, 0.762, 0.826, 0.444, 0.992, 0.826, 0.444, 0.992};
const double kCapArt[N] = {0.096, 0.025, 0.12, 0.111, 0.265, 0.0186, 0.0091, 0.0044, 0.0186, 0.0091, 0.0044, 0.0813, 0.04, 0.0103, 0.0813, 0.04, 0.0103};
const double kCapVein[N] = {0.321, 0.085, 0.424, 0.39, 0.832, 0.046, 0.024, 0.01, 0.046, 0.024, 0.01, 0.207, 0.1, 0.024, 0.207, 0.1, 0.024};
const double kCapSfv[N] = {0, 0, 0, 0, 0, 0.025, 0.015, 0.011, 0.025, 0.015, 0.011, 0.074, 0.05, 0.021, 0.074, 0.05, 0.021};
const double kCapCr[N] = {1.7229, 0.564, 10.2975, 9.3935, 4.488, 1.6994, 1.1209, 0.1536, 1.6994, 1.1209, 0.1536, 5.3117, 2.867, 0.2097, 5.3117, 2.867, 0.2097};
const double kCapMs[N] = {0.305, 0.0, 0.0, 0.0, 7.409, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const double kCapFat[N] = {0.203, 0.0, 0.0, 0.0, 1.947, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const double kCapSk[N] = {0.1885, 0.058, 0.441, 0.406, 0.556, 0.126, 0.084, 0.088, 0.126, 0.084, 0.088, 0.334, 0.169, 0.107, 0.334, 0.169, 0.107};

// error_signals -> (warm, cold)
void errorSignals(const double err_sk[N], double* wrms, double* clds) {
  double wrm[N], cld[N];
  for (int i = 0; i < N; ++i) {
    double e = err_sk[i];
    wrm[i] = (e > 0 ? e : 0.0) * kReceptor[i];      // np.maximum(err_sk, 0) * receptor
    cld[i] = (e < 0 ? e : 0.0) * -kReceptor[i];     // np.minimum(err_sk, 0) * -receptor
  }
  *wrms = npSum(wrm, N);
  *clds = npSum(cld, N);
}

// True if all n values are finite (no NaN / +-Inf).
bool allFinite(const double* a, int n) {
  for (int i = 0; i < n; ++i)
    if (!std::isfinite(a[i])) return false;
  return true;
}

// Dense solve A x = b, Gaussian elimination with partial pivoting.
// A (n x n, row major) is destroyed; b is overwritten with x.
bool solveDense(double* A, double* b, int n) {
  for (int k = 0; k < n; ++k) {
    int p = k;
    double maxv = std::fabs(A[k * n + k]);
    for (int i = k + 1; i < n; ++i) {
      double v = std::fabs(A[i * n + k]);
      if (v > maxv) { maxv = v; p = i; }
    }
    if (!(maxv > 0.0)) return false;
    if (p != k) {
      for (int j = k; j < n; ++j) {
        double t = A[k * n + j]; A[k * n + j] = A[p * n + j]; A[p * n + j] = t;
      }
      double t = b[k]; b[k] = b[p]; b[p] = t;
    }
    const double piv = A[k * n + k];
    const double* rowk = A + k * n;
    for (int i = k + 1; i < n; ++i) {
      double* rowi = A + i * n;
      if (rowi[k] == 0.0) continue;
      const double f = rowi[k] / piv;
      rowi[k] = 0.0;
      for (int j = k + 1; j < n; ++j) rowi[j] -= f * rowk[j];
      b[i] -= f * b[k];
    }
  }
  for (int i = n - 1; i >= 0; --i) {
    double s = b[i];
    const double* rowi = A + i * n;
    for (int j = i + 1; j < n; ++j) s -= rowi[j] * b[j];
    b[i] = s / rowi[i];
  }
  return true;
}

bool ieq(const char* a, const char* b) {
  for (;; ++a, ++b) {
    char ca = *a, cb = *b;
    if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca - 'A' + 'a');
    if (cb >= 'A' && cb <= 'Z') cb = static_cast<char>(cb - 'A' + 'a');
    if (ca != cb) return false;
    if (ca == '\0') return true;
  }
}

}  // namespace

// ===========================================================================
// Construction
// ===========================================================================
Jos3::Jos3() { init(BodyParams()); }

Jos3::Jos3(const BodyParams& body) { init(body); }

Jos3::Jos3(double height, double weight, double fat, double age, Sex sex, double ci,
           BmrEquation bmr, BsaEquation bsa) {
  BodyParams b;
  b.height = height; b.weight = weight; b.fat = fat; b.age = age; b.sex = sex;
  b.ci = ci; b.bmr_equation = bmr; b.bsa_equation = bsa;
  init(b);
}

const char* Jos3::segmentName(int seg) {
  return (seg >= 0 && seg < N) ? kSegmentNames[seg] : "";
}

void Jos3::init(const BodyParams& body) {
  std::memset(this->error_, 0, sizeof(error_));
  body_ = body;
  valid_ = true;
  // construction.validate_body_parameters
  if (!(0.5 <= body.height && body.height <= 3.0)) {
    std::snprintf(error_, sizeof(error_), "Height must be in the range [0.5, 3.0] meters.");
    valid_ = false;
  } else if (!(20.0 <= body.weight && body.weight <= 200.0)) {
    std::snprintf(error_, sizeof(error_), "Weight must be in the range [20.0, 200.0] kilograms.");
    valid_ = false;
  } else if (!(5 <= body.age && body.age <= 100)) {
    std::snprintf(error_, sizeof(error_), "Age must be in the range [5, 100] years.");
    valid_ = false;
  } else if (!(1 <= body.fat && body.fat <= 90)) {
    std::snprintf(error_, sizeof(error_), "Body fat percentage must be in the range [1, 90].");
    valid_ = false;
  }

  // matrix.index_order: CB = 0, then per segment artery, vein, sfvein, core,
  // muscle, fat, skin (only existing layers).
  {
    int c = 1;
    for (int i = 0; i < N; ++i) {
      const bool hasMsFat = (i == HEAD || i == PELVIS);
      const bool limb = (i >= 5);
      idx_artery_[i] = c++;
      idx_vein_[i] = c++;
      idx_sfvein_[i] = limb ? c++ : -1;
      idx_core_[i] = c++;
      idx_muscle_[i] = hasMsFat ? c++ : -1;
      idx_fat_[i] = hasMsFat ? c++ : -1;
      idx_skin_[i] = c++;
    }
  }

  const double sumLocalBsa = npSum(kLocalBsa, N);
  // construction.bsa_rate / local_bsa
  bsa_rate_ = bodySurfaceArea(body.weight, body.height, body.bsa_equation) / sumLocalBsa;
  for (int i = 0; i < N; ++i) bsa_[i] = kLocalBsa[i] * bsa_rate_;

  // construction.bfb_rate
  {
    double ci = body.ci;
    ci *= 60;
    if (body.age < 50) ci *= 1;
    else if (body.age < 60) ci *= 0.85;
    else if (body.age < 70) ci *= 0.75;
    else ci *= 0.7;
    double bfb_all = ci * bsa_rate_ * sumLocalBsa;
    bfb_rate_ = bfb_all / kBloodFlowRate;
  }

  const double wr = body.weight / kDefaultWeight;  // construction.weight_rate

  // construction.conductance
  {
    int row;
    if (body.fat < 12.5) row = 0;
    else if (body.fat < 17.5) row = 1;
    else if (body.fat < 22.5) row = 2;
    else if (body.fat < 27.5) row = 3;
    else row = 4;
    double cr_sk[N], cr_ms[N], ms_fat[N], fat_sk[N], ves_cr[N], sfv_sk[N], art_vein[N];
    for (int i = 0; i < N; ++i) {
      cr_sk[i] = kCdtCrSk[row][i];
      cr_ms[i] = 0; ms_fat[i] = 0; fat_sk[i] = 0;
      ves_cr[i] = kCdtVesCr[i]; sfv_sk[i] = kCdtSfvSk[i]; art_vein[i] = kCdtArtVein[i];
    }
    cr_ms[0] = 1.601; ms_fat[0] = 13.222; fat_sk[0] = 16.008;
    cr_ms[4] = 3.0813; ms_fat[4] = 10.3738; fat_sk[4] = 41.4954;
    const double bsar = bsa_rate_;
    const double k_sphere = wr / bsar;          // head, neck
    const double k_cyl = (bsar * bsar) / wr;    // others: bsar**2 / wr
    for (int i = 0; i < N; ++i) {
      const double k = (i < 2) ? k_sphere : k_cyl;
      cr_sk[i] *= k; cr_ms[i] *= k; ms_fat[i] *= k; fat_sk[i] *= k;
      ves_cr[i] *= k; sfv_sk[i] *= k; art_vein[i] *= k;
    }
    for (int i = 0; i < NN * NN; ++i) cdt_[i] = 0.0;
    // cdt_whole + cdt_whole.T: every pair is set once, so mirror it.
#define JOS3_SETC(a, b, val) do { cdt_[(a) * NN + (b)] = (val); cdt_[(b) * NN + (a)] = (val); } while (0)
    for (int i = 0; i < N; ++i) {
      JOS3_SETC(idx_artery_[i], idx_vein_[i], art_vein[i]);
      JOS3_SETC(idx_artery_[i], idx_core_[i], ves_cr[i]);
      JOS3_SETC(idx_vein_[i], idx_core_[i], ves_cr[i]);
      if (i >= 5) JOS3_SETC(idx_sfvein_[i], idx_skin_[i], sfv_sk[i]);
      if (idx_muscle_[i] >= 0) {
        JOS3_SETC(idx_core_[i], idx_muscle_[i], cr_ms[i]);
        JOS3_SETC(idx_muscle_[i], idx_fat_[i], ms_fat[i]);
        JOS3_SETC(idx_fat_[i], idx_skin_[i], fat_sk[i]);
      } else {
        JOS3_SETC(idx_core_[i], idx_skin_[i], cr_sk[i]);
      }
    }
#undef JOS3_SETC
  }

  // construction.capacity
  {
    const double bfbr = bfb_rate_;
    for (int i = 0; i < NN; ++i) cap_[i] = 0.0;
    cap_[0] = 1.999 * bfbr;
    for (int i = 0; i < N; ++i) {
      cap_[idx_artery_[i]] = kCapArt[i] * bfbr;
      cap_[idx_vein_[i]] = kCapVein[i] * bfbr;
      cap_[idx_core_[i]] = kCapCr[i] * wr;
      cap_[idx_skin_[i]] = kCapSk[i] * wr;
      if (i >= 5) cap_[idx_sfvein_[i]] = kCapSfv[i] * bfbr;
      if (idx_muscle_[i] >= 0) {
        cap_[idx_muscle_[i]] = kCapMs[i] * wr;
        cap_[idx_fat_[i]] = kCapFat[i] * wr;
      }
    }
    for (int i = 0; i < NN; ++i) cap_[i] *= 3600;
  }

  for (int i = 0; i < N; ++i) {
    cr_set_point_[i] = 37.0;
    sk_set_point_[i] = 34.0;
    tdb_[i] = 28.8; tr_[i] = 28.8; rh_[i] = 50.0; v_[i] = 0.1;
    clo_[i] = 0.0; iclo_[i] = 0.45;
    hc_manual_[i] = 0.0; hr_manual_[i] = 0.0;
  }
  for (int i = 0; i < NN; ++i) { t_body_[i] = 36.0; ex_q_[i] = 0.0; }
  par_ = 1.25;
  posture_ = POSTURE_STANDING;
  hc_override_ = false;
  hr_override_ = false;
  options_ = Options();
  ava_zero_ = false;
  pre_shiv_ = 0.0;
  time_s_ = 0.0;
  water_loss_g_ = 0.0;
  std::memset(&out_, 0, sizeof(out_));

  if (valid_) resetSetPoint();
}

// JOS3._calculate_operative_temp_when_pmv_is_zero
double Jos3::pmvZeroOperativeTemp(double v, double rh, double met, double clo) const {
  const double initial_to = 28;
  const double tolerance = 0.001;
  const int max_iterations = 100;
  double adjustment_factor = 3;
  const double retry_adjustment_factor = adjustment_factor * 200;
  const int retry_attempts = 100;
  double to = initial_to;
  for (int it = 0; it < max_iterations; ++it) {
    double pmv = npRound2(pmvIso(to, to, v, rh, met, clo));
    if (std::isnan(pmv)) {
      for (int r = 0; r < retry_attempts; ++r) {
        adjustment_factor = retry_adjustment_factor;
        to = initial_to;
        pmv = npRound2(pmvIso(to, to, v, rh, met, clo));
        if (std::fabs(pmv) < tolerance) return to;
        to = to - pmv / adjustment_factor;
      }
      return to;
    }
    if (std::fabs(pmv) < tolerance) return to;
    to = to - pmv / adjustment_factor;
  }
  return to;
}

// JOS3._reset_setpt
void Jos3::resetSetPoint() {
  const double par = 1.25;
  const double met = bmrWm2() * par / kMetToWm2;
  const double rh = 50, v = 0.1, clo = 0;
  setTo(pmvZeroOperativeTemp(v, rh, met, clo));
  setRh(rh);
  setV(v);
  setClo(clo);
  setPar(par);
  ava_zero_ = true;
  for (int k = 0; k < 10; ++k) run(60000, true);
  for (int i = 0; i < N; ++i) {
    cr_set_point_[i] = t_body_[idx_core_[i]];
    sk_set_point_[i] = t_body_[idx_skin_[i]];
  }
  ava_zero_ = false;
}

// ===========================================================================
// Inputs
// ===========================================================================
static void fill17(double* dst, double v) { for (int i = 0; i < kNumSegments; ++i) dst[i] = v; }
static void copy17(double* dst, const double* src) { for (int i = 0; i < kNumSegments; ++i) dst[i] = src[i]; }

void Jos3::setTdb(double t) { fill17(tdb_, t); }
void Jos3::setTdb(const double t[kNumSegments]) { copy17(tdb_, t); }
void Jos3::setTr(double t) { fill17(tr_, t); }
void Jos3::setTr(const double t[kNumSegments]) { copy17(tr_, t); }
void Jos3::setTo(double t) { fill17(tdb_, t); fill17(tr_, t); }
void Jos3::setTo(const double t[kNumSegments]) { copy17(tdb_, t); copy17(tr_, t); }
void Jos3::setRh(double rh) { fill17(rh_, rh); }
void Jos3::setRh(const double rh[kNumSegments]) { copy17(rh_, rh); }
void Jos3::setV(double v) { fill17(v_, v); }
void Jos3::setV(const double v[kNumSegments]) { copy17(v_, v); }
void Jos3::setClo(double clo) { fill17(clo_, clo); }
void Jos3::setClo(const double clo[kNumSegments]) { copy17(clo_, clo); }
void Jos3::setIclo(double i) { fill17(iclo_, i); }
void Jos3::setIclo(const double i[kNumSegments]) { copy17(iclo_, i); }
void Jos3::setPar(double par) { par_ = par; }
void Jos3::setPosture(Posture p) {
  if (p == POSTURE_SITTING || p == POSTURE_LYING) posture_ = p;
  else posture_ = POSTURE_STANDING;
}
bool Jos3::setPosture(const char* name) {
  if (!name) return false;
  if (ieq(name, "standing")) { posture_ = POSTURE_STANDING; return true; }
  if (ieq(name, "sitting") || ieq(name, "sedentary")) { posture_ = POSTURE_SITTING; return true; }
  if (ieq(name, "lying") || ieq(name, "supine")) { posture_ = POSTURE_LYING; return true; }
  return false;  // Python leaves the posture unchanged for an unknown string
}
void Jos3::setHcOverride(const double hc[kNumSegments]) {
  hc_override_ = (hc != nullptr);
  if (hc) copy17(hc_manual_, hc);
}
void Jos3::setHrOverride(const double hr[kNumSegments]) {
  hr_override_ = (hr != nullptr);
  if (hr) copy17(hr_manual_, hr);
}
void Jos3::setExtraHeat(int node, double watts) {
  if (node >= 0 && node < NN) ex_q_[node] = watts;
}

// ===========================================================================
// State getters
// ===========================================================================
double Jos3::coreTemp(int seg) const { return (seg >= 0 && seg < N) ? t_body_[idx_core_[seg]] : NAN; }
double Jos3::skinTemp(int seg) const { return (seg >= 0 && seg < N) ? t_body_[idx_skin_[seg]] : NAN; }
void Jos3::coreTemps(double out[kNumSegments]) const { for (int i = 0; i < N; ++i) out[i] = t_body_[idx_core_[i]]; }
void Jos3::skinTemps(double out[kNumSegments]) const { for (int i = 0; i < N; ++i) out[i] = t_body_[idx_skin_[i]]; }
double Jos3::meanSkinTemp() const {
  double tsk[N];
  skinTemps(tsk);
  return npAverage(tsk, kLocalBsa, N);
}
double Jos3::centralBloodTemp() const { return t_body_[0]; }
double Jos3::arteryTemp(int seg) const { return (seg >= 0 && seg < N) ? t_body_[idx_artery_[seg]] : NAN; }
double Jos3::veinTemp(int seg) const { return (seg >= 0 && seg < N) ? t_body_[idx_vein_[seg]] : NAN; }
double Jos3::superficialVeinTemp(int seg) const {
  return (seg >= 5 && seg < N) ? t_body_[idx_sfvein_[seg]] : NAN;
}
double Jos3::muscleTemp(int seg) const {
  return (seg == HEAD || seg == PELVIS) ? t_body_[idx_muscle_[seg]] : NAN;
}
double Jos3::fatTemp(int seg) const {
  return (seg == HEAD || seg == PELVIS) ? t_body_[idx_fat_[seg]] : NAN;
}
void Jos3::setBodyTemps(const double t[kNumNodes]) { for (int i = 0; i < NN; ++i) t_body_[i] = t[i]; }
void Jos3::setCoreTemps(double t) { for (int i = 0; i < N; ++i) t_body_[idx_core_[i]] = t; }
void Jos3::setSkinTemps(double t) { for (int i = 0; i < N; ++i) t_body_[idx_skin_[i]] = t; }
double Jos3::bsaTotal() const { return npSum(bsa_, N); }
double Jos3::bmrW() const {
  return basalMet(body_.height, body_.weight, body_.age, body_.sex, body_.bmr_equation);
}
double Jos3::bmrWm2() const { return bmrW() / npSum(bsa_, N); }
double Jos3::evapHeatLossSkin() const { return npSum(out_.e_skin, N); }
double Jos3::sweatEvapHeatLoss() const { return npSum(out_.e_sweat, N); }
double Jos3::sweatRate() const { return npSum(out_.e_sweat, N) / 2418.0; }

// ===========================================================================
// Simulation
// ===========================================================================
bool Jos3::step(double dtime_s) {
  if (!valid_) return false;
  // Not in Python (NaN would propagate into every node): refuse non-finite
  // inputs so one bad sensor value cannot poison the state.
  if (!std::isfinite(dtime_s) || !std::isfinite(par_)) return false;
  if (!allFinite(tdb_, N) || !allFinite(tr_, N) || !allFinite(rh_, N) ||
      !allFinite(v_, N) || !allFinite(clo_, N) || !allFinite(iclo_, N) ||
      !allFinite(ex_q_, NN))
    return false;
  if (hc_override_ && !allFinite(hc_manual_, N)) return false;
  if (hr_override_ && !allFinite(hr_manual_, N)) return false;
  if (par_ < 1) return false;  // Python local_q_work raises "par must be 1 or more"
  const double t_prev = time_s_;
  time_s_ += dtime_s;          // simulate(): time += dtime, then _run
  if (!run(dtime_s, false)) { time_s_ = t_prev; return false; }
  water_loss_g_ += out_.weight_loss_by_evap_and_res * dtime_s;
  return true;
}

// JOS3._run
bool Jos3::run(double dtime, bool passive) {
  // State (t_body_, pre_shiv_, out_) is committed only at the end, and only
  // if the new node temperatures are all finite.
  double pre_shiv_next = pre_shiv_;
  double tcr[N], tsk[N];
  coreTemps(tcr);
  skinTemps(tsk);

  // ---- convective / radiative coefficients (conv_coef, fixed_hc, rad_coef, fixed_hr)
  double hc[N], hr[N];
  {
    double hc_raw[N], hr_raw[N];
    for (int i = 0; i < N; ++i) {
      double nat;
      if (posture_ == POSTURE_SITTING) nat = kHcNatSitting[i];
      else if (posture_ == POSTURE_LYING)
        nat = kHcNatLyingA[i] * std::pow(std::fabs(tdb_[i] - tsk[i]), kHcNatLyingB[i]);
      else nat = kHcNatStanding[i];
      double forced = kHcForcedA[i] * std::pow(v_[i], kHcForcedB[i]);
      hc_raw[i] = (v_[i] < 0.2) ? nat : forced;
      hr_raw[i] = (posture_ == POSTURE_SITTING) ? kHrSitting[i]
                : (posture_ == POSTURE_LYING) ? kHrLying[i] : kHrStanding[i];
    }
    const double mean_hc = npAverage(hc_raw, kLocalBsa, N);
    const double mean_va = npAverage(v_, kLocalBsa, N);
    double mean_hc_whole = 8.600001 * std::pow(mean_va, 0.53);
    if (!(mean_hc_whole > 3)) mean_hc_whole = 3;  // max(3, x)
    const double mean_hr = npAverage(hr_raw, kLocalBsa, N);
    for (int i = 0; i < N; ++i) {
      hc[i] = hc_raw[i] * mean_hc_whole / mean_hc;
      hr[i] = hr_raw[i] * 4.7 / mean_hr;
    }
  }
  if (hc_override_) copy17(hc, hc_manual_);
  if (hr_override_) copy17(hr, hr_manual_);

  // ---- operative temp, dry_r, wet_r
  double to[N], r_t[N], r_et[N];
  for (int i = 0; i < N; ++i) {
    to[i] = (hc[i] * tdb_[i] + hr[i] * tr_[i]) / (hc[i] + hr[i]);
    const double clo = clo_[i];
    const double fcl = (clo < 0.5) ? clo * 0.2 + 1 : clo * 0.1 + 1.05;
    const double r_a = 1 / (hc[i] + hr[i]);
    const double r_cl = 0.155 * clo;
    r_t[i] = r_a / fcl + r_cl;
    const double r_ea = 1 / (16.5 * hc[i]);
    const double r_ecl = r_cl / (16.5 * iclo_[i]);
    r_et[i] = r_ea / fcl + r_ecl;
  }

  // ---- set points and error signals
  double setpt_cr[N], setpt_sk[N], err_cr[N], err_sk[N];
  for (int i = 0; i < N; ++i) {
    setpt_cr[i] = passive ? tcr[i] : cr_set_point_[i];
    setpt_sk[i] = passive ? tsk[i] : sk_set_point_[i];
    err_cr[i] = tcr[i] - setpt_cr[i];
    err_sk[i] = tsk[i] - setpt_sk[i];
  }
  double wrms, clds;
  errorSignals(err_sk, &wrms, &clds);
  const double bsar = bsa_rate_;
  const double age = body_.age;

  // ---- evaporation
  double wet[N], e_sk[N], e_max[N], e_sweat[N];
  {
    double sig_sweat = (371.2 * err_cr[0]) + (33.64 * (wrms - clds));
    if (0 > sig_sweat) sig_sweat = 0;   // Python max(sig_sweat, 0)
    sig_sweat *= bsar;
    for (int i = 0; i < N; ++i) {
      const double bsa_i = kLocalBsa[i] * bsar;
      const double p_a = antoine(tdb_[i]) * rh_[i] / 100;
      const double p_sk_s = antoine(tsk[i]);
      double em = (p_sk_s - p_a) / r_et[i] * bsa_i;
      if (em == 0) em = 0.001;
      e_max[i] = em;
      const double sd = (age < 60) ? 1.0 : kSdSweatOld[i];
      double es = kSkinSweat[i] * sig_sweat * sd * std::pow(2.0, err_sk[i] / 10);
      double w = 0.06 + 0.94 * (es / em);
      if (w > 1) w = 1;  // np.minimum(wet, 1)
      wet[i] = w;
      e_sk[i] = w * em;
      e_sweat[i] = (w - 0.06) / 0.94 * em;
    }
  }

  // ---- skin blood flow
  double bf_skin[N];
  {
    double sig_dilat = (100.5 * err_cr[0]) + (6.4 * (wrms - clds));
    double sig_stric = (-10.8 * err_cr[0]) + (-10.8 * (wrms - clds));
    if (0 > sig_dilat) sig_dilat = 0;
    if (0 > sig_stric) sig_stric = 0;
    for (int i = 0; i < N; ++i) {
      const double sd_dilat = (age < 60) ? 1.0 : kSdDilatOld[i];
      const double sd_stric = 1.0;
      double b = (1 + kSkinDilat[i] * sd_dilat * sig_dilat) /
                 (1 + kSkinStric[i] * sd_stric * sig_stric) * kBfbSk[i] *
                 std::pow(2.0, err_sk[i] / 6);
      bf_skin[i] = b * bfb_rate_;
    }
  }

  // ---- AVA blood flow
  double bf_ava_hand, bf_ava_foot;
  {
    static const double cap_bcr[3] = {10.2975, 9.3935, 4.488};
    const double err_bcr = npAverage(err_cr + 2, cap_bcr, 3);
    const double err_msk = npAverage(err_sk, kLocalBsa, N);
    double sh = 0.265 * (err_msk + 0.43) + 0.953 * (err_bcr + 0.1905) + 0.9126;
    double sf = 0.265 * (err_msk - 0.997) + 0.953 * (err_bcr + 0.0095) + 0.9126;
    if (1 < sh) sh = 1;  // min(sig, 1)
    if (0 > sh) sh = 0;  // max(sig, 0)
    if (1 < sf) sf = 1;
    if (0 > sf) sf = 0;
    bf_ava_hand = 1.71 * bfb_rate_ * sh;
    bf_ava_foot = 2.16 * bfb_rate_ * sf;
    if (ava_zero_ && passive) { bf_ava_hand = 0; bf_ava_foot = 0; }
  }

  // ---- shivering
  double q_shiv[N];
  {
    double sig_shiv = 24.36 * clds * (-err_cr[0]);
    if (0 > sig_shiv) sig_shiv = 0;
    // `if options:` is always true for the non-empty Python dict
    if (options_.shivering_threshold) {
      const double tskm = npAverage(tsk, kLocalBsa, N);
      double thres;
      if (tskm < 31) thres = 36.6;
      else if (body_.sex == SEX_MALE) thres = -0.2436 * tskm + 44.10;
      else thres = -0.2250 * tskm + 43.05;
      if (thres < tcr[0]) sig_shiv = 0;
    }
    if (options_.limit_dshiv_dt != 0.0) {
      const double dshiv = sig_shiv - pre_shiv_;
      const double limit_dshiv = options_.limit_dshiv_dt * dtime;
      if (dshiv > limit_dshiv) sig_shiv = limit_dshiv + pre_shiv_;
      else if (dshiv < -limit_dshiv) sig_shiv = -limit_dshiv + pre_shiv_;
    }
    pre_shiv_next = sig_shiv;
    double sd_shiv;
    if (age < 30) sd_shiv = 1.0;
    else if (age < 40) sd_shiv = 0.97514;
    else if (age < 50) sd_shiv = 0.95028;
    else if (age < 60) sd_shiv = 0.92818;
    else if (age < 70) sd_shiv = 0.90055;
    else if (age < 80) sd_shiv = 0.86188;
    else sd_shiv = 0.82597;
    for (int i = 0; i < N; ++i) q_shiv[i] = kShivf[i] * bsar * sd_shiv * sig_shiv;
  }

  // ---- non-shivering thermogenesis
  double q_nst[N];
  if (options_.nonshivering_thermogenesis) {
    const double bmi = body_.weight / (body_.height * body_.height);
    double bat = std::pow(10.0, -0.10502 * bmi + 2.7708);
    if (age < 30) bat *= 1.61;
    else if (age < 40) bat *= 1.00;
    else bat *= 0.80;
    if (options_.cold_acclimated) bat += 3.46;
    if (!options_.bat_positive) {
      if (age < 30) bat *= 44.0 / 83;
      else if (age < 40) bat *= 15.0 / 38;
      else if (age < 50) bat *= 7.0 / 26;
      else if (age < 60) bat *= 1.0 / 8;
      else bat *= 0;
    }
    const double thres = (1.80 * bat + 2.43) + 5.62;
    double sig_nst = 2.8 * clds;
    if (thres < sig_nst) sig_nst = thres;  // min(sig_nst, thres)
    for (int i = 0; i < N; ++i) q_nst[i] = bsar * kNstf[i] * sig_nst;
  } else {
    for (int i = 0; i < N; ++i) q_nst[i] = 0.0;
  }

  // ---- thermogenesis
  const double mbase_all = bmrW();
  double q_bmr_cr[N], q_bmr_ms[N], q_bmr_fat[N], q_bmr_sk[N];
  for (int i = 0; i < N; ++i) {
    q_bmr_cr[i] = kMbfCr[i] * mbase_all;
    q_bmr_ms[i] = kMbfMs[i] * mbase_all;
    q_bmr_fat[i] = kMbfFat[i] * mbase_all;
    q_bmr_sk[i] = kMbfSk[i] * mbase_all;
  }
  double q_bmr_total = 0;  // builtin sum([m.sum() for m in q_bmr_local])
  q_bmr_total += npSum(q_bmr_cr, N);
  q_bmr_total += npSum(q_bmr_ms, N);
  q_bmr_total += npSum(q_bmr_fat, N);
  q_bmr_total += npSum(q_bmr_sk, N);

  double q_work[N];
  {
    const double q_work_all = (par_ - 1) * q_bmr_total;
    for (int i = 0; i < N; ++i) q_work[i] = q_work_all * kWorkf[i];
  }

  // sum_m
  double qt_cr[N], qt_ms[N], qt_fat[N], qt_sk[N];
  for (int i = 0; i < N; ++i) {
    qt_cr[i] = q_bmr_cr[i]; qt_ms[i] = q_bmr_ms[i]; qt_fat[i] = q_bmr_fat[i]; qt_sk[i] = q_bmr_sk[i];
    if (idx_muscle_[i] >= 0) qt_ms[i] += q_work[i] + q_shiv[i];
    else qt_cr[i] += q_work[i] + q_shiv[i];
  }
  for (int i = 0; i < N; ++i) qt_cr[i] += q_nst[i];
  const double q_thermogenesis_total =
      npSum(qt_cr, N) + npSum(qt_ms, N) + npSum(qt_fat, N) + npSum(qt_sk, N);

  // cr_ms_fat_blood_flow
  double bf_core[N], bf_muscle[N], bf_fat[N];
  for (int i = 0; i < N; ++i) {
    bf_core[i] = kBfbCore[i] * bfb_rate_;
    bf_muscle[i] = kBfbMuscle[i] * bfb_rate_;
    bf_fat[i] = kBfbFat[i] * bfb_rate_;
    if (idx_muscle_[i] >= 0) bf_muscle[i] += (q_work[i] + q_shiv[i]) / 1.163;
    else bf_core[i] += (q_work[i] + q_shiv[i]) / 1.163;
  }

  // respiration (uses segment 0 air)
  const double p_a0 = antoine(tdb_[0]) * rh_[0] / 100;
  const double res_sh = 0.0014 * q_thermogenesis_total * (34 - tdb_[0]);
  const double res_lh = 0.0173 * q_thermogenesis_total * (5.87 - p_a0);

  double shl_sk[N];
  for (int i = 0; i < N; ++i) shl_sk[i] = (tsk[i] - to[i]) / r_t[i] * bsa_[i];

  // sum_bf
  double co = 0;
  co += npSum(bf_core, N);
  co += npSum(bf_muscle, N);
  co += npSum(bf_fat, N);
  co += npSum(bf_skin, N);
  co += 2 * bf_ava_hand;
  co += 2 * bf_ava_foot;

  double wlesk[N];
  for (int i = 0; i < N; ++i) wlesk[i] = (e_sweat[i] + 0.06 * e_max[i]) / 2418;
  const double wleres = res_lh / 2418;

  // ---- matrix: vessel_blood_flow
  double bf_art[N], bf_vein[N];
  {
    double xbf[N];
    for (int i = 0; i < N; ++i) xbf[i] = bf_core[i] + bf_muscle[i] + bf_fat[i] + bf_skin[i];
    const double sum11_17 = npSum(xbf + 11, 6);
    bf_art[0] = xbf[0]; bf_vein[0] = xbf[0];
    bf_art[1] = xbf[1] + xbf[0]; bf_vein[1] = xbf[1] + xbf[0];
    bf_art[2] = xbf[2]; bf_vein[2] = xbf[2];
    bf_art[3] = xbf[3]; bf_vein[3] = xbf[3];
    bf_art[4] = xbf[4] + sum11_17 + 2 * bf_ava_foot;
    bf_vein[4] = xbf[4] + sum11_17 + 2 * bf_ava_foot;
    bf_art[5] = npSum(xbf + 5, 3) + bf_ava_hand; bf_vein[5] = npSum(xbf + 5, 3);
    bf_art[6] = npSum(xbf + 6, 2) + bf_ava_hand; bf_vein[6] = npSum(xbf + 6, 2);
    bf_art[7] = xbf[7] + bf_ava_hand; bf_vein[7] = xbf[7];
    bf_art[8] = npSum(xbf + 8, 3) + bf_ava_hand; bf_vein[8] = npSum(xbf + 8, 3);
    bf_art[9] = npSum(xbf + 9, 2) + bf_ava_hand; bf_vein[9] = npSum(xbf + 9, 2);
    bf_art[10] = xbf[10] + bf_ava_hand; bf_vein[10] = xbf[10];
    bf_art[11] = npSum(xbf + 11, 3) + bf_ava_foot; bf_vein[11] = npSum(xbf + 11, 3);
    bf_art[12] = npSum(xbf + 12, 2) + bf_ava_foot; bf_vein[12] = npSum(xbf + 12, 2);
    bf_art[13] = xbf[13] + bf_ava_foot; bf_vein[13] = xbf[13];
    bf_art[14] = npSum(xbf + 14, 3) + bf_ava_foot; bf_vein[14] = npSum(xbf + 14, 3);
    bf_art[15] = npSum(xbf + 15, 2) + bf_ava_foot; bf_vein[15] = npSum(xbf + 15, 2);
    bf_art[16] = xbf[16] + bf_ava_foot; bf_vein[16] = xbf[16];
  }

  // ---- matrix A: arr_bf (local_arr + whole_body) + conduction, scaled
  double* A = a_;
  for (int i = 0; i < NN * NN; ++i) A[i] = 0.0;
  // local_arr: A[row=down][col=up] = 1.067 * flow (assignment, no overlap)
  for (int i = 0; i < N; ++i) {
    const int art = idx_artery_[i], vein = idx_vein_[i], cr = idx_core_[i], sk = idx_skin_[i];
    A[cr * NN + art] = 1.067 * bf_core[i];
    A[sk * NN + art] = 1.067 * bf_skin[i];
    A[vein * NN + cr] = 1.067 * bf_core[i];
    A[vein * NN + sk] = 1.067 * bf_skin[i];
    if (idx_muscle_[i] >= 0) {
      A[idx_muscle_[i] * NN + art] = 1.067 * bf_muscle[i];
      A[vein * NN + idx_muscle_[i]] = 1.067 * bf_muscle[i];
    }
    if (idx_fat_[i] >= 0) {
      A[idx_fat_[i] * NN + art] = 1.067 * bf_fat[i];
      A[vein * NN + idx_fat_[i]] = 1.067 * bf_fat[i];
    }
    if (i == 7 || i == 10) A[idx_sfvein_[i] * NN + art] = 1.067 * bf_ava_hand;
    if (i == 13 || i == 16) A[idx_sfvein_[i] * NN + art] = 1.067 * bf_ava_foot;
  }
  // whole_body: flow(up, down, bf) adds 1.067*bf at [down, up]
  {
#define JOS3_FLOW(up, down, bf) (A[(down) * NN + (up)] += 1.067 * (bf))
    const int CB = 0;
    const int head = idx_artery_[HEAD], neck = idx_artery_[NECK], chest = idx_artery_[CHEST];
    const int back = idx_artery_[BACK], pelvis = idx_artery_[PELVIS];
    const int lsh = idx_artery_[LEFT_SHOULDER], lar = idx_artery_[LEFT_ARM], lha = idx_artery_[LEFT_HAND];
    const int rsh = idx_artery_[RIGHT_SHOULDER], rar = idx_artery_[RIGHT_ARM], rha = idx_artery_[RIGHT_HAND];
    const int lth = idx_artery_[LEFT_THIGH], lle = idx_artery_[LEFT_LEG], lfo = idx_artery_[LEFT_FOOT];
    const int rth = idx_artery_[RIGHT_THIGH], rle = idx_artery_[RIGHT_LEG], rfo = idx_artery_[RIGHT_FOOT];
    JOS3_FLOW(CB, neck, bf_art[1]);
    JOS3_FLOW(neck, head, bf_art[0]);
    JOS3_FLOW(head + 1, neck + 1, bf_vein[0]);
    JOS3_FLOW(neck + 1, CB, bf_vein[1]);
    JOS3_FLOW(CB, chest, bf_art[2]);
    JOS3_FLOW(chest + 1, CB, bf_vein[2]);
    JOS3_FLOW(CB, back, bf_art[3]);
    JOS3_FLOW(back + 1, CB, bf_vein[3]);
    JOS3_FLOW(CB, pelvis, bf_art[4]);
    JOS3_FLOW(pelvis + 1, CB, bf_vein[4]);
    JOS3_FLOW(CB, lsh, bf_art[5]);
    JOS3_FLOW(lsh, lar, bf_art[6]);
    JOS3_FLOW(lar, lha, bf_art[7]);
    JOS3_FLOW(lha + 1, lar + 1, bf_vein[7]);
    JOS3_FLOW(lar + 1, lsh + 1, bf_vein[6]);
    JOS3_FLOW(lsh + 1, CB, bf_vein[5]);
    JOS3_FLOW(lha + 2, lar + 2, bf_ava_hand);
    JOS3_FLOW(lar + 2, lsh + 2, bf_ava_hand);
    JOS3_FLOW(lsh + 2, CB, bf_ava_hand);
    JOS3_FLOW(CB, rsh, bf_art[8]);
    JOS3_FLOW(rsh, rar, bf_art[9]);
    JOS3_FLOW(rar, rha, bf_art[10]);
    JOS3_FLOW(rha + 1, rar + 1, bf_vein[10]);
    JOS3_FLOW(rar + 1, rsh + 1, bf_vein[9]);
    JOS3_FLOW(rsh + 1, CB, bf_vein[8]);
    JOS3_FLOW(rha + 2, rar + 2, bf_ava_hand);
    JOS3_FLOW(rar + 2, rsh + 2, bf_ava_hand);
    JOS3_FLOW(rsh + 2, CB, bf_ava_hand);
    JOS3_FLOW(pelvis, lth, bf_art[11]);
    JOS3_FLOW(lth, lle, bf_art[12]);
    JOS3_FLOW(lle, lfo, bf_art[13]);
    JOS3_FLOW(lfo + 1, lle + 1, bf_vein[13]);
    JOS3_FLOW(lle + 1, lth + 1, bf_vein[12]);
    JOS3_FLOW(lth + 1, pelvis + 1, bf_vein[11]);
    JOS3_FLOW(lfo + 2, lle + 2, bf_ava_foot);
    JOS3_FLOW(lle + 2, lth + 2, bf_ava_foot);
    JOS3_FLOW(lth + 2, pelvis + 1, bf_ava_foot);
    JOS3_FLOW(pelvis, rth, bf_art[14]);
    JOS3_FLOW(rth, rle, bf_art[15]);
    JOS3_FLOW(rle, rfo, bf_art[16]);
    JOS3_FLOW(rfo + 1, rle + 1, bf_vein[16]);
    JOS3_FLOW(rle + 1, rth + 1, bf_vein[15]);
    JOS3_FLOW(rth + 1, pelvis + 1, bf_vein[14]);
    JOS3_FLOW(rfo + 2, rle + 2, bf_ava_foot);
    JOS3_FLOW(rle + 2, rth + 2, bf_ava_foot);
    JOS3_FLOW(rth + 2, pelvis + 1, bf_ava_foot);
#undef JOS3_FLOW
  }

  // arr_b (skin-environment), arr_q (heat sources), boundary
  double arr_b[NN], arr_q[NN], rhs[NN];
  for (int i = 0; i < NN; ++i) { arr_b[i] = 0.0; arr_q[i] = 0.0; }
  for (int i = 0; i < N; ++i) arr_b[idx_skin_[i]] += 1 / r_t[i] * bsa_[i];
  for (int i = 0; i < NN; ++i) { arr_b[i] /= cap_[i]; arr_b[i] *= dtime; }

  // A = -(cdt + bf) off-diagonal; diag = rowsum(cdt + bf) + b + 1
  for (int r = 0; r < NN; ++r) {
    double* row = A + r * NN;
    const double* crow = cdt_ + r * NN;
    const double cap = cap_[r];
    for (int c = 0; c < NN; ++c) {
      double bfv = row[c];
      bfv /= cap; bfv *= dtime;           // arr_bf /= cap; *= dtime
      double cdv = crow[c];
      cdv /= cap; cdv *= dtime;           // arr_cdt /= cap; *= dtime
      row[c] = cdv + bfv;                 // arr_cdt + arr_bf
    }
    const double dia = npSum(row, NN) + arr_b[r];
    for (int c = 0; c < NN; ++c) row[c] = -row[c];
    row[r] = row[r] + (dia + 1.0);        // tria + (diag(dia) + eye)
  }

  for (int i = 0; i < N; ++i) {
    arr_q[idx_core_[i]] += qt_cr[i];
    arr_q[idx_skin_[i]] += qt_sk[i];
  }
  arr_q[idx_muscle_[HEAD]] += qt_ms[HEAD];
  arr_q[idx_muscle_[PELVIS]] += qt_ms[PELVIS];
  arr_q[idx_fat_[HEAD]] += qt_fat[HEAD];
  arr_q[idx_fat_[PELVIS]] += qt_fat[PELVIS];
  arr_q[idx_core_[CHEST]] -= res_sh + res_lh;  // respiration from chest core
  for (int i = 0; i < N; ++i) arr_q[idx_skin_[i]] -= e_sk[i];
  for (int i = 0; i < NN; ++i) {
    arr_q[i] += ex_q_[i];
    arr_q[i] /= cap_[i];
    arr_q[i] *= dtime;
  }
  double arr_to[NN];
  for (int i = 0; i < NN; ++i) arr_to[i] = 0.0;
  for (int i = 0; i < N; ++i) arr_to[idx_skin_[i]] += to[i];
  for (int i = 0; i < NN; ++i) rhs[i] = t_body_[i] + arr_b[i] * arr_to[i] + arr_q[i];

  if (!solveDense(A, rhs, NN)) return false;
  if (!allFinite(rhs, NN) || !std::isfinite(co) || !std::isfinite(q_thermogenesis_total) ||
      !std::isfinite(wleres))
    return false;  // non-finite result: keep the previous state
  pre_shiv_ = pre_shiv_next;
  for (int i = 0; i < NN; ++i) t_body_[i] = rhs[i];

  // ---- outputs (JOS3Output, unrounded)
  StepOutput& o = out_;
  o.simulation_time = time_s_;
  o.dt = dtime;
  coreTemps(o.t_core);
  skinTemps(o.t_skin);
  o.t_skin_mean = meanSkinTemp();
  for (int i = 0; i < N; ++i) o.w[i] = wet[i];
  o.w_mean = npAverage(wet, kLocalBsa, N);
  o.weight_loss_by_evap_and_res = npSum(wlesk, N) + wleres;
  o.cardiac_output = co;
  o.q_thermogenesis_total = q_thermogenesis_total;
  o.q_res = res_sh + res_lh;
  o.q_res_sensible = res_sh;
  o.q_res_latent = res_lh;
  for (int i = 0; i < N; ++i) {
    o.q_skin2env[i] = shl_sk[i] + e_sk[i];
    o.q_skin2env_sensible[i] = shl_sk[i];
    o.q_skin2env_latent[i] = e_sk[i];
    o.t_core_set[i] = setpt_cr[i];
    o.t_skin_set[i] = setpt_sk[i];
    o.t_artery[i] = t_body_[idx_artery_[i]];
    o.t_vein[i] = t_body_[idx_vein_[i]];
    o.to[i] = to[i];
    o.r_t[i] = r_t[i];
    o.r_et[i] = r_et[i];
    o.e_skin[i] = e_sk[i];
    o.e_max[i] = e_max[i];
    o.e_sweat[i] = e_sweat[i];
    o.bf_core[i] = bf_core[i];
    o.bf_muscle[i] = bf_muscle[i];
    o.bf_fat[i] = bf_fat[i];
    o.bf_skin[i] = bf_skin[i];
    o.q_bmr_core[i] = q_bmr_cr[i];
    o.q_bmr_muscle[i] = q_bmr_ms[i];
    o.q_bmr_fat[i] = q_bmr_fat[i];
    o.q_bmr_skin[i] = q_bmr_sk[i];
    o.q_work[i] = q_work[i];
    o.q_shiv[i] = q_shiv[i];
    o.q_nst[i] = q_nst[i];
    o.q_thermogenesis_core[i] = qt_cr[i];
    o.q_thermogenesis_muscle[i] = qt_ms[i];
    o.q_thermogenesis_fat[i] = qt_fat[i];
    o.q_thermogenesis_skin[i] = qt_sk[i];
  }
  for (int i = 5; i < N; ++i) o.t_superficial_vein[i - 5] = t_body_[idx_sfvein_[i]];
  o.t_cb = t_body_[0];
  o.t_muscle[0] = t_body_[idx_muscle_[HEAD]];
  o.t_muscle[1] = t_body_[idx_muscle_[PELVIS]];
  o.t_fat[0] = t_body_[idx_fat_[HEAD]];
  o.t_fat[1] = t_body_[idx_fat_[PELVIS]];
  o.bf_ava_hand = bf_ava_hand;
  o.bf_ava_foot = bf_ava_foot;
  return true;
}

// ===========================================================================
// ISO 7726:1998, Annex B (globe thermometer). The globe convection coefficient
// is the larger of natural and forced convection:
//   h_cg,natural = 1.4 * (|tg - ta| / D)^0.25
//   h_cg,forced  = 6.3 * va^0.6 / D^0.4
// forced dominates:
//   Tr = [ (tg + 273)^4 + (1.1e8 * va^0.6) / (eps_g * D^0.4) * (tg - ta) ]^(1/4) - 273
// natural dominates:
//   Tr = [ (tg + 273)^4 + (0.25e8 / eps_g) * (|tg - ta| / D)^0.25 * (tg - ta) ]^(1/4) - 273
// tg globe temp [degC], ta air temp [degC], va air speed [m/s],
// D globe diameter [m] (standard 0.15), eps_g globe emissivity (0.95).
// ===========================================================================
double meanRadiantFromGlobe(double tg, double ta, double v, double D, double emissivity) {
  const double dT = tg - ta;
  const double tgk = tg + 273.0;
  const double t4g = tgk * tgk * tgk * tgk;
  const double hn = 1.4 * std::pow(std::fabs(dT) / D, 0.25);
  const double hf = 6.3 * std::pow(v, 0.6) / std::pow(D, 0.4);
  const double t4 = (hf >= hn)
      ? t4g + (1.1e8 * std::pow(v, 0.6)) / (emissivity * std::pow(D, 0.4)) * dT
      : t4g + (0.25e8 / emissivity) * std::pow(std::fabs(dT) / D, 0.25) * dT;
  return std::pow(t4, 0.25) - 273.0;
}

}  // namespace jos3
