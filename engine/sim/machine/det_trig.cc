/*
 * ====================================================
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 *
 * Developed at SunSoft, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this
 * software is freely granted, provided that this notice
 * is preserved.
 * ====================================================
 */
// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Ported from fdlibm as kept in FreeBSD, https://github.com/freebsd/freebsd-src, commit
// 9f2beae91925ecc8f3fec9c5d9f5ae14f1401dda: lib/msun/src/k_sin.c (__kernel_sin),
// lib/msun/src/k_cos.c (__kernel_cos), lib/msun/src/e_rem_pio2.c (__ieee754_rem_pio2, optimized
// by Bruce D. Evans), the quadrant table of lib/msun/src/s_sin.c / s_cos.c / s_sincos.c, and
// rnint() from lib/msun/src/math_private.h. All of these files carry only the Sun notice above
// (k_sin.c, k_cos.c, e_rem_pio2.c say "SunSoft"; s_sin.c, s_cos.c, s_sincos.c and
// math_private.h say "SunPro"; the text is otherwise the same). Registry entry: fdlibm-trig.
//
// Deterministic sine and cosine (det_trig.h). The algorithm, the order of every operation and
// every constant are fdlibm's; the constants are spelled with fdlibm's decimal strings and pinned
// to fdlibm's hex words by static_assert. What is ours: the C++ form; each floating-point
// operation is its own statement (upstream's expression is quoted above each block), so no
// compiler may fuse a multiply and an add into an FMA (clang's default contraction acts only
// inside one expression; the pragmas say the same for compilers that honour them; GCC in ISO
// C++ mode does not contract); the reduction runs on |x| and the sign is applied at the end
// (fdlibm is odd/even symmetric itself, this makes it bit-exact by construction); the
// quarter-turn snap, the domain limit and the zero-sign rules of det_trig.h; and the
// large-argument path (__kernel_rem_pio2, Payne-Hanek) is not ported, see remPio2.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

#include "engine/sim/machine/det_trig.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

namespace cam::sim::machine {
namespace {

// High 32 bits of a double (fdlibm GET_HIGH_WORD).
constexpr std::uint32_t highWord(double x) {
  return static_cast<std::uint32_t>(std::bit_cast<std::uint64_t>(x) >> 32);
}
constexpr std::uint64_t bitsOf(double x) { return std::bit_cast<std::uint64_t>(x); }

// k_sin.c
constexpr double kHalf = 5.00000000000000000000e-01;   // 0x3FE00000, 0x00000000
constexpr double kS1 = -1.66666666666666324348e-01;    // 0xBFC55555, 0x55555549
constexpr double kS2 = 8.33333333332248946124e-03;     // 0x3F811111, 0x1110F8A6
constexpr double kS3 = -1.98412698298579493134e-04;    // 0xBF2A01A0, 0x19C161D5
constexpr double kS4 = 2.75573137070700676789e-06;     // 0x3EC71DE3, 0x57B1FE7D
constexpr double kS5 = -2.50507602534068634195e-08;    // 0xBE5AE5E6, 0x8A2B9CEB
constexpr double kS6 = 1.58969099521155010221e-10;     // 0x3DE5D93A, 0x5ACFD57C
static_assert(bitsOf(kHalf) == 0x3FE0000000000000ull);
static_assert(bitsOf(kS1) == 0xBFC5555555555549ull);
static_assert(bitsOf(kS2) == 0x3F8111111110F8A6ull);
static_assert(bitsOf(kS3) == 0xBF2A01A019C161D5ull);
static_assert(bitsOf(kS4) == 0x3EC71DE357B1FE7Dull);
static_assert(bitsOf(kS5) == 0xBE5AE5E68A2B9CEBull);
static_assert(bitsOf(kS6) == 0x3DE5D93A5ACFD57Cull);

// k_cos.c
constexpr double kOne = 1.00000000000000000000e+00;    // 0x3FF00000, 0x00000000
constexpr double kC1 = 4.16666666666666019037e-02;     // 0x3FA55555, 0x5555554C
constexpr double kC2 = -1.38888888888741095749e-03;    // 0xBF56C16C, 0x16C15177
constexpr double kC3 = 2.48015872894767294178e-05;     // 0x3EFA01A0, 0x19CB1590
constexpr double kC4 = -2.75573143513906633035e-07;    // 0xBE927E4F, 0x809C52AD
constexpr double kC5 = 2.08757232129817482790e-09;     // 0x3E21EE9E, 0xBDB4B1C4
constexpr double kC6 = -1.13596475577881948265e-11;    // 0xBDA8FAE9, 0xBE8838D4
static_assert(bitsOf(kOne) == 0x3FF0000000000000ull);
static_assert(bitsOf(kC1) == 0x3FA555555555554Cull);
static_assert(bitsOf(kC2) == 0xBF56C16C16C15177ull);
static_assert(bitsOf(kC3) == 0x3EFA01A019CB1590ull);
static_assert(bitsOf(kC4) == 0xBE927E4F809C52ADull);
static_assert(bitsOf(kC5) == 0x3E21EE9EBDB4B1C4ull);
static_assert(bitsOf(kC6) == 0xBDA8FAE9BE8838D4ull);

// e_rem_pio2.c
//   invpio2: 53 bits of 2/pi
//   pio2_1:  first  33 bits of pi/2     pio2_1t: pi/2 - pio2_1
//   pio2_2:  second 33 bits of pi/2     pio2_2t: pi/2 - (pio2_1 + pio2_2)
//   pio2_3:  third  33 bits of pi/2     pio2_3t: pi/2 - (pio2_1 + pio2_2 + pio2_3)
constexpr double kInvPio2 = 6.36619772367581382433e-01;  // 0x3FE45F30, 0x6DC9C883
constexpr double kPio2_1 = 1.57079632673412561417e+00;   // 0x3FF921FB, 0x54400000
constexpr double kPio2_1t = 6.07710050650619224932e-11;  // 0x3DD0B461, 0x1A626331
constexpr double kPio2_2 = 6.07710050630396597660e-11;   // 0x3DD0B461, 0x1A600000
constexpr double kPio2_2t = 2.02226624879595063154e-21;  // 0x3BA3198A, 0x2E037073
constexpr double kPio2_3 = 2.02226624871116645580e-21;   // 0x3BA3198A, 0x2E000000
constexpr double kPio2_3t = 8.47842766036889956997e-32;  // 0x397B839A, 0x252049C1
static_assert(bitsOf(kInvPio2) == 0x3FE45F306DC9C883ull);
static_assert(bitsOf(kPio2_1) == 0x3FF921FB54400000ull);
static_assert(bitsOf(kPio2_1t) == 0x3DD0B4611A626331ull);
static_assert(bitsOf(kPio2_2) == 0x3DD0B4611A600000ull);
static_assert(bitsOf(kPio2_2t) == 0x3BA3198A2E037073ull);
static_assert(bitsOf(kPio2_3) == 0x3BA3198A2E000000ull);
static_assert(bitsOf(kPio2_3t) == 0x397B839A252049C1ull);

// math_private.h rnint(): round to the nearest integer (ties to even) for |x| < 2^51. double_t
// is double on every target we build (x86-64 SSE2, arm64, wasm32: FLT_EVAL_METHOD 0).
constexpr double kRnintMagic = 0x1.8p52;

// Ours (det_trig.h): quarter-turn snap, relative to |x|.
constexpr double kSnap = 0x1p-51;

// __kernel_sin(x, y, iy): sin(x + y) on ~[-pi/4, pi/4]; y is the tail of x, iy == 0 means y is 0.
// sin(x) ~ x + S1*x^3 + ... + S6*x^13, |sin(x)/x - poly(x)/x| <= 2^-58 on [0, pi/4].
double kernelSin(double x, double y, int iy) {
  // z = x*x; w = z*z;
  const double z = x * x;
  const double w = z * z;
  // r = S2+z*(S3+z*S4) + z*w*(S5+z*S6);
  double a = z * kS4;
  a = kS3 + a;
  a = z * a;
  a = kS2 + a;
  double b = z * kS6;
  b = kS5 + b;
  const double zw = z * w;
  b = zw * b;
  const double r = a + b;
  // v = z*x;
  const double v = z * x;
  if (iy == 0) {
    // return x+v*(S1+z*r);
    double t = z * r;
    t = kS1 + t;
    t = v * t;
    return x + t;
  }
  // return x-((z*(half*y-v*r)-y)-v*S1);
  double t = kHalf * y;
  const double vr = v * r;
  t = t - vr;
  t = z * t;
  t = t - y;
  const double vs = v * kS1;
  t = t - vs;
  return x - t;
}

// __kernel_cos(x, y): cos(x + y) on [-pi/4, pi/4]; y is the tail of x.
// cos(x) ~ 1 - x*x/2 + C1*x^4 + ... + C6*x^14, remez error <= 2^-58 on [0, pi/4].
double kernelCos(double x, double y) {
  // z = x*x; w = z*z;
  const double z = x * x;
  double w = z * z;
  // r = z*(C1+z*(C2+z*C3)) + w*w*(C4+z*(C5+z*C6));
  double a = z * kC3;
  a = kC2 + a;
  a = z * a;
  a = kC1 + a;
  a = z * a;
  double b = z * kC6;
  b = kC5 + b;
  b = z * b;
  b = kC4 + b;
  const double ww = w * w;
  b = ww * b;
  const double r = a + b;
  // hz = 0.5*z; w = one-hz;
  const double hz = 0.5 * z;
  w = kOne - hz;
  // return w + (((one-w)-hz) + (z*r-x*y));
  double t = kOne - w;
  t = t - hz;
  double u = z * r;
  const double xy = x * y;
  u = u - xy;
  t = t + u;
  return w + t;
}

// One step of the small-argument cases of __ieee754_rem_pio2: x - m*pi/2 for m = 1..4, with
// mPio2_1 = m*pio2_1 (exact) and mPio2_1t = m*pio2_1t (rounded once, as upstream's constant
// expression). Upstream, for hx > 0:
//   z = x - m*pio2_1; y[0] = z - m*pio2_1t; y[1] = (z-y[0])-m*pio2_1t; return m;
// and the same with + and -m for hx < 0 (our x is never negative, see detSinCos).
int remPio2Small(double x, int m, double* y) {
  const double fm = static_cast<double>(m);
  const double mPio2_1 = fm * kPio2_1;
  const double mPio2_1t = fm * kPio2_1t;
  if (highWord(x) >> 31 == 0) {
    const double z = x - mPio2_1;
    y[0] = z - mPio2_1t;
    double t = z - y[0];
    y[1] = t - mPio2_1t;
    return m;
  }
  const double z = x + mPio2_1;
  y[0] = z + mPio2_1t;
  double t = z - y[0];
  y[1] = t + mPio2_1t;
  return -m;
}

// The medium-size path of __ieee754_rem_pio2 (label "medium:"), ix = high word of |x|.
int remPio2Medium(double x, std::int32_t ix, double* y) {
  // fn = rnint((double_t)x*invpio2); n = irint(fn);
  double fn = x * kInvPio2;
  fn = fn + kRnintMagic;
  fn = fn - kRnintMagic;
  const int n = static_cast<int>(fn);
  // r = x-fn*pio2_1; w = fn*pio2_1t;  (1st round good to 85 bits)
  double r = fn * kPio2_1;
  r = x - r;
  double w = fn * kPio2_1t;
  const std::int32_t j = ix >> 20;
  y[0] = r - w;
  std::int32_t i = j - static_cast<std::int32_t>((highWord(y[0]) >> 20) & 0x7ff);
  if (i > 16) {  // 2nd iteration needed, good to 118 bits
    // t = r; w = fn*pio2_2; r = t-w; w = fn*pio2_2t-((t-r)-w); y[0] = r-w;
    double t = r;
    w = fn * kPio2_2;
    r = t - w;
    double a = fn * kPio2_2t;
    double b = t - r;
    b = b - w;
    w = a - b;
    y[0] = r - w;
    i = j - static_cast<std::int32_t>((highWord(y[0]) >> 20) & 0x7ff);
    if (i > 49) {  // 3rd iteration needed, 151 bits, covers all possible cases
      t = r;
      w = fn * kPio2_3;
      r = t - w;
      a = fn * kPio2_3t;
      b = t - r;
      b = b - w;
      w = a - b;
      y[0] = r - w;
    }
  }
  // y[1] = (r-y[0])-w;
  double t = r - y[0];
  y[1] = t - w;
  return n;
}

// __ieee754_rem_pio2(x, y): x - n*pi/2 = y[0] + y[1], returns n. Called only for
// pi/4 < |x| <= kDetTrigMaxArg.
//
// Not ported: the large-argument path (upstream, ix >= 0x413921fb: __kernel_rem_pio2, the
// Payne-Hanek reduction with the 2/pi table). Our domain ends at kDetTrigMaxArg = 1647099.0,
// below 2^20 * pi/2 = 1647099.33..., which is the range the medium path is built for (fn <= 2^20,
// so fn * pio2_1 and fn * pio2_2 are exact). Upstream's cheap high-word cut-off
// (ix < 0x413921fb, i.e. |x| < 1647099.0) sends exactly one in-domain value, 1647099.0 itself,
// to the large path; here every in-domain argument takes the medium path.
int remPio2(double x, double* y) {
  const std::int32_t hx = static_cast<std::int32_t>(highWord(x));
  const std::int32_t ix = hx & 0x7fffffff;
  if (ix <= 0x400f6a7a) {                                   // |x| ~<= 5pi/4
    if ((ix & 0xfffff) == 0x921fb) return remPio2Medium(x, ix, y);  // |x| ~= pi/2 or 2pi/2: cancellation
    if (ix <= 0x4002d97c) return remPio2Small(x, 1, y);     // |x| ~<= 3pi/4
    return remPio2Small(x, 2, y);
  }
  if (ix <= 0x401c463b) {                                   // |x| ~<= 9pi/4
    if (ix <= 0x4015fdbc) {                                 // |x| ~<= 7pi/4
      if (ix == 0x4012d97c) return remPio2Medium(x, ix, y);  // |x| ~= 3pi/2
      return remPio2Small(x, 3, y);
    }
    if (ix == 0x401921fb) return remPio2Medium(x, ix, y);   // |x| ~= 4pi/2
    return remPio2Small(x, 4, y);
  }
  return remPio2Medium(x, ix, y);                           // |x| <= kDetTrigMaxArg, see above
}

}  // namespace

SinCos detSinCos(double x) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  const bool negative = std::signbit(x);
  const double ax = std::fabs(x);
  if (!(ax <= kDetTrigMaxArg)) return {kNaN, kNaN};   // also NaN and infinities
  double s, c;
  const std::uint32_t ix = highWord(ax);
  if (ix <= 0x3fe921fb) {   // |x| ~< pi/4: no reduction (s_sin.c, s_cos.c)
    if (ix < 0x3e400000) {  // |x| < 2^-27: sin(x) = x, cos(x) = 1 (upstream: "generate inexact")
      s = ax;
      c = 1.0;
    } else {
      s = kernelSin(ax, 0.0, 0);
      c = kernelCos(ax, 0.0);
    }
  } else {
    double y[2];
    const int n = remPio2(ax, y);
    // Quarter-turn snap (det_trig.h, ours): the double nearest a multiple of pi/2 gives exact
    // 0 / +-1.
    const double snap = ax * kSnap;
    if (std::fabs(y[0]) <= snap) {
      y[0] = 0.0;
      y[1] = 0.0;
    }
    const double ks = kernelSin(y[0], y[1], 1), kc = kernelCos(y[0], y[1]);
    switch (n & 3) {
      case 0: s = ks; c = kc; break;
      case 1: s = kc; c = -ks; break;
      case 2: s = -ks; c = -kc; break;
      default: s = -kc; c = ks; break;
    }
  }
  SinCos out{s, c};
  if (negative) out.sin = -out.sin;
  // Zero results are +0 (the snap can give -0), except detSin(-0.0) == -0.0.
  if (out.sin == 0.0) out.sin = ax == 0.0 ? x : 0.0;
  if (out.cos == 0.0) out.cos = 0.0;
  return out;
}

double detSin(double x) { return detSinCos(x).sin; }
double detCos(double x) { return detSinCos(x).cos; }

}  // namespace cam::sim::machine
