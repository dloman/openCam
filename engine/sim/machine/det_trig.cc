// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Deterministic sine and cosine (det_trig.h). Every floating-point operation below is a single
// IEEE-754 basic operation per statement, so no compiler may fuse a multiply and an add into an
// FMA (clang's default contraction acts only inside one expression); the pragmas say the same
// for compilers that honour them. GCC in ISO C++ mode (-std=c++23) does not contract.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

#include "engine/sim/machine/det_trig.h"

#include <cmath>
#include <limits>

namespace cam::sim::machine {
namespace {

// pi/2 = kP1 + kP2 + kP3 to about 1e-37. kP1 and kP2 have 33 significant bits, so k * kP1 and
// k * kP2 are exact for integer k < 2^20. Computed from 100 decimal digits of pi (hex floats are
// exact; the decimal comments are approximate).
constexpr double kP1 = 0x1.921fb544p+0;              // 1.5707963267341256
constexpr double kP2 = 0x1.0b4611a6p-34;             // 6.077100506303966e-11
constexpr double kP3 = 0x1.3198a2e037073p-69;        // 2.0222662487959506e-21
constexpr double kTwoOverPi = 0x1.45f306dc9c883p-1;  // 0.6366197723675814 (only picks k)
constexpr double kSnap = 0x1p-51;                    // quarter-turn snap, relative to |x|

// Taylor coefficients 1/n! (exact integers divided once, correctly rounded at compile time).
constexpr double kS3 = -1.0 / 6.0;
constexpr double kS5 = 1.0 / 120.0;
constexpr double kS7 = -1.0 / 5040.0;
constexpr double kS9 = 1.0 / 362880.0;
constexpr double kS11 = -1.0 / 39916800.0;
constexpr double kS13 = 1.0 / 6227020800.0;
constexpr double kS15 = -1.0 / 1307674368000.0;
constexpr double kS17 = 1.0 / 355687428096000.0;
constexpr double kC2 = -1.0 / 2.0;
constexpr double kC4 = 1.0 / 24.0;
constexpr double kC6 = -1.0 / 720.0;
constexpr double kC8 = 1.0 / 40320.0;
constexpr double kC10 = -1.0 / 3628800.0;
constexpr double kC12 = 1.0 / 479001600.0;
constexpr double kC14 = -1.0 / 87178291200.0;
constexpr double kC16 = 1.0 / 20922789888000.0;
constexpr double kC18 = -1.0 / 6402373705728000.0;

// sin(r), |r| <= pi/4 (plus rounding): r + r * z * (kS3 + z * (kS5 + ...)), z = r^2.
double sinKernel(double r) {
  const double z = r * r;
  double p = kS17;
  p = p * z; p = p + kS15;
  p = p * z; p = p + kS13;
  p = p * z; p = p + kS11;
  p = p * z; p = p + kS9;
  p = p * z; p = p + kS7;
  p = p * z; p = p + kS5;
  p = p * z; p = p + kS3;
  double t = r * z;
  t = t * p;
  return r + t;
}

// cos(r), |r| <= pi/4: 1 + z * (kC2 + z * (kC4 + ...)).
double cosKernel(double r) {
  const double z = r * r;
  double p = kC18;
  p = p * z; p = p + kC16;
  p = p * z; p = p + kC14;
  p = p * z; p = p + kC12;
  p = p * z; p = p + kC10;
  p = p * z; p = p + kC8;
  p = p * z; p = p + kC6;
  p = p * z; p = p + kC4;
  p = p * z; p = p + kC2;
  const double t = z * p;
  return 1.0 + t;
}

}  // namespace

SinCos detSinCos(double x) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  const bool negative = std::signbit(x);
  const double ax = std::fabs(x);
  if (!(ax <= kDetTrigMaxArg)) return {kNaN, kNaN};   // also NaN and infinities
  // k = nearest integer to ax / (pi/2) (ties and a k off by one near a half quarter-turn only
  // move r a hair past pi/4, where the kernels are still accurate).
  double k = ax * kTwoOverPi;
  k = k + 0.5;
  k = std::floor(k);
  // r = ax - k * pi/2. k * kP1 is exact and within a factor 2 of ax when k >= 1, so the first
  // subtraction is exact (Sterbenz); the two later ones round once each (<= 2^-54 for |r| < 1).
  double r = k * kP1;
  r = ax - r;
  double t = k * kP2;
  r = r - t;
  t = k * kP3;
  r = r - t;
  // Quarter-turn snap (det_trig.h): the double nearest a multiple of pi/2 gives exact 0 / +-1.
  double snap = ax * kSnap;
  if (std::fabs(r) <= snap) r = 0.0;
  const double s = sinKernel(r), c = cosKernel(r);
  SinCos out;
  switch (static_cast<long long>(k) & 3) {
    case 0: out = {s, c}; break;
    case 1: out = {c, -s}; break;
    case 2: out = {-s, -c}; break;
    default: out = {-c, s}; break;
  }
  if (negative) out.sin = -out.sin;
  // Zero results are +0 (the snap can give -0 at odd quadrants), except detSin(-0.0) == -0.0.
  if (out.sin == 0.0) out.sin = ax == 0.0 ? x : 0.0;
  if (out.cos == 0.0) out.cos = 0.0;
  return out;
}

double detSin(double x) { return detSinCos(x).sin; }
double detCos(double x) { return detSinCos(x).cos; }

}  // namespace cam::sim::machine
