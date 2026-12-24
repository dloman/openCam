// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/dexel/det_math.h"

#include <cmath>

namespace cam::stock::dexel::detmath {

namespace {
// (-1)^k / n! for the series terms; constant-folded at compile time (IEEE, same everywhere).
constexpr double signedInvFactorial(int n, int k) {
  double f = 1.0;
  for (int i = 2; i <= n; ++i) f *= i;
  return (k % 2 == 0 ? 1.0 : -1.0) / f;
}
}  // namespace

void sinCos(double x, double& s, double& c) {
  // Reduce by 8 (exact), Taylor series on |y| <= 0.25 (sin to y^17, cos to y^18: truncation
  // below 1e-22), then three double-angle steps.
  const double y = x * 0.125;
  const double y2 = y * y;
  double ps = signedInvFactorial(17, 8);
  for (int k = 7; k >= 0; --k) ps = ps * y2 + signedInvFactorial(2 * k + 1, k);
  double pc = signedInvFactorial(18, 9);
  for (int k = 8; k >= 0; --k) pc = pc * y2 + signedInvFactorial(2 * k, k);
  s = ps * y;
  c = pc;
  for (int i = 0; i < 3; ++i) {
    const double s2 = 2.0 * s * c;
    const double c2 = (c - s) * (c + s);
    s = s2;
    c = c2;
  }
}

double tan(double x) {
  double s, c;
  sinCos(x, s, c);
  return s / c;
}

namespace {
// atan(x) for 0 <= x <= 1: two half-angle reductions (x <= 0.199), then the odd series to
// x^31 (truncation below 1e-24).
double atanUnit(double x) {
  for (int i = 0; i < 2; ++i) x = x / (1.0 + std::sqrt(1.0 + x * x));
  const double x2 = x * x;
  double p = 1.0 / 31.0;
  for (int k = 29; k >= 1; k -= 2) p = p * (-x2) + 1.0 / k;
  return 4.0 * (p * x);
}
}  // namespace

double angleFirstQuadrant(double x, double y) {
  if (y <= x) return x > 0.0 ? atanUnit(y / x) : 0.0;
  return kHalfPi - atanUnit(x / y);
}

}  // namespace cam::stock::dexel::detmath
