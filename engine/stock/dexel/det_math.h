// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V12: the few transcendental functions the dexel stock needs, written with IEEE basic
// operations (+, -, *, /, sqrt) only, so results are bit-identical on every platform (native
// and wasm), unlike the C library's sin/cos/tan/atan2 whose last bits differ between libms.
//
// Used only to set up a cut, never per ray: the cone slope of chamfer, drill and spot tools
// (tan of half the tip angle) and the sweep angle of an XY arc (atan of the end direction). The
// results are accurate to a few ulps; the dexel stock's erosion margin (dexel_stock.h) absorbs
// that, so the conservative guarantee does not depend on these being correctly rounded.
//
// Private to engine/stock/dexel (another package writes the deterministic trig the machine
// model uses; this one is deliberately tiny and self-contained).
#pragma once

namespace cam::stock::dexel::detmath {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kHalfPi = 1.57079632679489661923;

// sin and cos of x for |x| <= 2 (enough for half tip angles and quarter-turn arcs).
void sinCos(double x, double& s, double& c);

// tan(x) for 0 < x < pi/2.
double tan(double x);

// Angle in [0, pi/2] of the direction (x, y) with x >= 0, y >= 0, not both zero.
double angleFirstQuadrant(double x, double y);

}  // namespace cam::stock::dexel::detmath
