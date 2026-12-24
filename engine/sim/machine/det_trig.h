// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Card V10 (RFC 0010 section 7): deterministic sine and cosine.
//
// Why: std::sin / std::cos come from the platform's libm (Apple, glibc, MSVC) natively and from
// musl in the WebAssembly build, and those may differ in the last bit. On a rotary machine that
// would break qualification gate G5 (native and every browser give byte-identical results).
// These functions use only IEEE-754 basic operations (+, -, *) in a fixed order, with
// floating-point contraction off in their translation unit, so they return the same bits on every
// conforming platform.
//
// Method: fdlibm's (det_trig.cc is ported from FreeBSD lib/msun, Sun fdlibm notice; registry
// entry fdlibm-trig): __ieee754_rem_pio2's reduction by pi/2 (up to three 33-bit parts of pi/2,
// result as a head and a tail), then __kernel_sin / __kernel_cos (minimax polynomials of degree
// 13 and 14 on |r| <= pi/4, error below 2^-58). No platform libm call is in the result path.
//
// Contract
//   - Domain |x| <= kDetTrigMaxArg (about 1.6e6 rad, 2^20 quarter turns). Outside it, or for a
//     non-finite x, every function returns NaN (callers check; KinematicModel refuses such
//     joint values).
//   - Accuracy: fdlibm's documented bound: the result is "nearly rounded", an error below one
//     ulp of the result (so below 1.2e-16 absolute), against the exact sine / cosine of the
//     double x. Within the quarter-turn snap window below the error is instead at most
//     |x| * 2^-51 (absolute). Pinned by det_trig_test: at most one ulp from std::sin /
//     std::cos (outside the snap window) on 300k random arguments, and against exact values.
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
