// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Units and numeric conventions for the whole engine.
//
// Internal units (never mix inside the engine):
//   length  : millimetres (double)
//   angle   : radians (double)
//   time    : seconds (double)
//   feed    : mm/min (double)
//   spindle : rpm (double)
// Convert to inches, degrees, in/min only at UI and post boundaries.
#pragma once

#include <cmath>
#include <numbers>

namespace cam {

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kTwoPi = 2.0 * std::numbers::pi;

// Default geometric tolerance for equality tests on lengths (mm).
inline constexpr double kLengthEps = 1e-9;
// Default tolerance for angle comparisons (rad).
inline constexpr double kAngleEps = 1e-12;

constexpr double degToRad(double deg) { return deg * kPi / 180.0; }
constexpr double radToDeg(double rad) { return rad * 180.0 / kPi; }
constexpr double inchToMm(double in) { return in * 25.4; }
constexpr double mmToInch(double mm) { return mm / 25.4; }

inline bool nearlyEqual(double a, double b, double tol = kLengthEps) {
  return std::fabs(a - b) <= tol;
}

}  // namespace cam
