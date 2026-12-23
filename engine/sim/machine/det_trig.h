// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Card V10 (RFC 0010 section 7): deterministic sine and cosine, written in our tree.
//
// Why: std::sin / std::cos come from the platform's libm (Apple, glibc, MSVC) natively and from
// musl in the WebAssembly build, and those may differ in the last bit. On a rotary machine that
// would break qualification gate G5 (native and every browser give byte-identical results).
// These functions use only IEEE-754 basic operations (+, -, *, floor) in a fixed order, with
// floating-point contraction off in this translation unit, so they return the same bits on every
// conforming platform.
//
// Method: Cody-Waite argument reduction by pi/2 (pi/2 split into three parts, the first two with
// 33 significant bits so k * part is exact for |k| < 2^20), then fixed Taylor polynomials on
// |r| <= pi/4 (sin through r^17, cos through r^18; truncation below 1e-19). The coefficients are
// 1/n!, evaluated by the compiler as correctly rounded IEEE divisions of exact integers.
// No code or coefficient table from fdlibm, musl or any other library.
//
// Contract
//   - Domain |x| <= kDetTrigMaxArg (about 1.6e6 rad, 2^20 quarter turns). Outside it, or for a
//     non-finite x, every function returns NaN (callers check; KinematicModel refuses such
//     joint values).
//   - Accuracy: |detSin(x) - sin(x)| and |detCos(x) - cos(x)| <= 5e-16 + |x| * 2^-51 (absolute,
//     against the exact sine of the double x). The second term only matters away from zero and
//     is the snap below: it is the size of the rounding of x itself. Pinned by det_trig_test
//     against std::sin / std::cos and against exact values.
//   - Snap to quarter turns: when x is within |x| * 2^-51 (about two ulps of x) of a multiple
//     of pi/2, the reduced argument is taken as exactly 0, so the double nearest to 90, 180,
//     270 deg ... (as degrees * pi / 180 gives it) has sine and cosine exactly 0 or +-1. Poses
//     at multiples of 90 deg are then exact axis permutations.
//   - detSin(0) == 0 and detCos(0) == 1 exactly (identity rotations stay identities).
//   - Symmetric: detSin(-x) == -detSin(x), detCos(-x) == detCos(x), bit for bit, except that a
//     zero result is always +0 (detSin(-0.0) is -0.0).
//   - Deterministic: same bits on every platform and build (checked by a hash of many values in
//     the native and the wasm test targets).
#pragma once

namespace cam::sim::machine {

inline constexpr double kDetTrigMaxArg = 1647099.0;   // < 2^20 * pi/2

struct SinCos {
  double sin = 0.0;
  double cos = 1.0;
};

SinCos detSinCos(double x);
double detSin(double x);
double detCos(double x);

}  // namespace cam::sim::machine
