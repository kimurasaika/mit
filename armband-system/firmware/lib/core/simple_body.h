// simple_body.h - the PC simulator's first-order worker model ("--body simple",
// lib/sim/sim_world.cpp SimWorld::updatePhysiology), kept here in lib/core so the
// band's demo-mode virtual worker (virtual_worker.h) runs the very same equations
// on the ESP32. lib/sim uses these definitions too (one copy of the numbers).
// Sources and assumptions: lib/sim/sim_world.h header comment, docs/SIMULATOR.md.
//
//   core  : first order toward Tc_ss = 36.9 + M[w] + K[w] * max(WBGT - 25, 0) - C * cooling
//   HR    : hr_rest + W(t) + k_HR * (Tc - 37) ... ; W(t) -> work term[w], tau 25 s up / 40 s down
//   skin  : first order toward 33.2 + 0.30(Ta-30) + 0.07(Tg-Ta) + 0.45(Tc-37) - sweat[w] - 1.5 C * cooling
// w = work level index: 0 rest, 1 light, 2 moderate, 3 heavy (= ActLevel / sim Work order).
#pragma once

namespace core {
namespace simple_body {

const double kCoreM[4] = {0.10, 0.35, 0.55, 0.75};   // C, steady core rise with the metabolic rate
const double kCoreK[4] = {0.03, 0.06, 0.09, 0.12};   // C per C of WBGT above 25 C
const double kHrWork[4] = {0.0, 12.0, 22.0, 30.0};   // bpm, work term W
const double kSweat[4] = {0.0, 0.1, 0.2, 0.3};       // C, evaporative skin cooling
const double kCoreTauS = 25.0 * 60.0;                // core time constant (simulator time)
const double kSkinTauS = 240.0;                      // skin time constant (simulator time)
const double kHrUpTauS = 25.0, kHrDownTauS = 40.0;   // work term on / off kinetics
const double kShadeGlobeExcessC = 1.0;               // 150 mm globe in the shade = Ta + 1 C

// Steady-state core, C. wbgt = WBGT at the worker; cool = cooling effect, C (0 = none).
inline double coreSteadyC(int w, double wbgt, double cool, double mScale = 1.0, double kScale = 1.0) {
  const double heat = wbgt > 25.0 ? wbgt - 25.0 : 0.0;
  return 36.9 + kCoreM[w] * mScale + kCoreK[w] * kScale * heat - cool;
}

// Steady-state skin under the band, C. ta = air, tg = 150 mm globe, tc = core.
inline double skinSteadyC(int w, double ta, double tg, double tc, double cool) {
  return 33.2 + 0.30 * (ta - 30.0) + 0.07 * (tg - ta) + 0.45 * (tc - 37.0) - kSweat[w] - 1.5 * cool;
}

}  // namespace simple_body
}  // namespace core
