// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Card V10: deterministic trig (det_trig.h). Accuracy against std::sin / std::cos at the stated
// bound, exact quarter turns, symmetry, domain, and hashes of many values whose expected values
// are checked in both the native and the WebAssembly test targets (machine_test and
// machine_wasm_test run this same file), so a platform difference fails a test.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "engine/fixtures/fixtures.h"
#include "engine/sim/machine/det_trig.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

// SplitMix64: a fixed integer generator (std distributions are implementation-defined).
struct Rng {
  std::uint64_t s;
  std::uint64_t next() {
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  // Uniform in [-r, r]: an exact 53-bit fraction times 2r (one rounding, deterministic).
  double uniform(double r) {
    const double u = static_cast<double>(next() >> 11) * 0x1p-53;
    const double v = u * 2.0;
    const double w = v - 1.0;
    return w * r;
  }
};

std::uint64_t bitsOf(double v) {
  std::uint64_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
}

struct Fnv {
  std::uint64_t h = 0xcbf29ce484222325ull;
  void add(double v) {
    std::uint64_t b = bitsOf(v);
    for (int i = 0; i < 8; ++i) {
      h ^= (b >> (8 * i)) & 0xff;
      h *= 0x100000001b3ull;
    }
  }
};

// One ulp of v: the gap from |v| to the next double away from zero.
double ulpOf(double v) {
  const double a = std::fabs(v);
  return std::nextafter(a, std::numeric_limits<double>::infinity()) - a;
}

// Stated accuracy (det_trig.h), as tested against std: fdlibm's result is nearly rounded (below
// one ulp), the platform's std::sin / std::cos too, and in practice the two differ by at most
// one ulp of std's value. Inside the quarter-turn snap window the error is |x| * 2^-51 instead.
double bound(double x, double ref) { return std::max(ulpOf(ref), std::fabs(x) * 0x1p-51); }

}  // namespace

CAM_TEST(DetTrig, MatchesStdWithinTheStatedBound) {
  Rng g{12345};
  double worst = 0.0;
  for (double range : {0.8, 3.2, 7.0, 100.0, 1e4, 1.6e6}) {
    for (int i = 0; i < 50000; ++i) {
      const double x = g.uniform(range);
      const SinCos sc = detSinCos(x);
      const double rs = std::sin(x), rc = std::cos(x);
      const double es = std::fabs(sc.sin - rs), ec = std::fabs(sc.cos - rc);
      CAM_EXPECT(es <= bound(x, rs));
      CAM_EXPECT(ec <= bound(x, rc));
      worst = std::max(worst, std::max(es, ec));
      CAM_EXPECT(sc.sin == detSin(x));
      CAM_EXPECT(sc.cos == detCos(x));
    }
  }
  CAM_EXPECT(worst <= 0x1p-53);   // one ulp of a value in [0.5, 1)
  // The ends of the domain (every in-domain argument takes fdlibm's medium reduction path).
  for (double x : {kDetTrigMaxArg, -kDetTrigMaxArg, std::nextafter(kDetTrigMaxArg, 0.0)}) {
    CAM_EXPECT(std::fabs(detSin(x) - std::sin(x)) <= bound(x, std::sin(x)));
    CAM_EXPECT(std::fabs(detCos(x) - std::cos(x)) <= bound(x, std::cos(x)));
  }
}

CAM_TEST(DetTrig, SmallArgumentsAndIdentity) {
  CAM_EXPECT(detSin(0.0) == 0.0 && !std::signbit(detSin(0.0)));
  CAM_EXPECT(detCos(0.0) == 1.0);
  CAM_EXPECT(detSin(-0.0) == 0.0 && std::signbit(detSin(-0.0)));
  for (double x : {1e-300, 1e-20, 1e-9, 1e-5}) {
    // Relative accuracy for small arguments (no snap, no reduction).
    CAM_EXPECT(std::fabs(detSin(x) - std::sin(x)) <= std::fabs(x) * 0x1p-51);
    CAM_EXPECT(detCos(x) <= 1.0);
  }
}

CAM_TEST(DetTrig, QuarterTurnsAreExact) {
  // Program degrees converted to radians, as the interpreter does, and multiples of M_PI / 2.
  for (int d = -3600; d <= 3600; d += 90) {
    const double x = d * (3.141592653589793 / 180.0);
    const int q = ((d / 90) % 4 + 4) % 4;
    const double es = q == 1 ? 1.0 : q == 3 ? -1.0 : 0.0;
    const double ec = q == 0 ? 1.0 : q == 2 ? -1.0 : 0.0;
    const SinCos sc = detSinCos(x);
    CAM_EXPECT(sc.sin == es);
    CAM_EXPECT(sc.cos == ec);
    // Zeros are +0 (det_trig.h).
    if (es == 0.0) CAM_EXPECT(!std::signbit(sc.sin));
    if (ec == 0.0) CAM_EXPECT(!std::signbit(sc.cos));
    const double y = (d / 90) * (3.141592653589793 / 2.0);
    CAM_EXPECT(detSin(y) == es);
    CAM_EXPECT(detCos(y) == ec);
  }
  // Just off a quarter turn (far more than the snap) is not snapped.
  const double off = 3.141592653589793 / 2.0 + 1e-12;
  CAM_EXPECT(detCos(off) != 0.0);
  CAM_EXPECT(std::fabs(detCos(off) + 1e-12) <= 1e-15);
}

CAM_TEST(DetTrig, SymmetricBitForBit) {
  Rng g{777};
  for (int i = 0; i < 20000; ++i) {
    const double x = g.uniform(50.0);
    const SinCos a = detSinCos(x), b = detSinCos(-x);
    CAM_EXPECT(a.cos == b.cos && bitsOf(a.cos) == bitsOf(b.cos));
    CAM_EXPECT(a.sin == -b.sin);
    if (a.sin != 0.0) CAM_EXPECT(bitsOf(a.sin) == bitsOf(-b.sin));
  }
}

CAM_TEST(DetTrig, PythagoreanIdentity) {
  Rng g{99};
  for (int i = 0; i < 20000; ++i) {
    const double x = g.uniform(20.0);
    const SinCos sc = detSinCos(x);
    CAM_EXPECT_NEAR(sc.sin * sc.sin + sc.cos * sc.cos, 1.0, 1e-15);
  }
}

CAM_TEST(DetTrig, OutsideTheDomainIsNaN) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  for (double x : {kDetTrigMaxArg * 1.0000001, -2e6, 1e300, kInf, -kInf, std::numeric_limits<double>::quiet_NaN()}) {
    CAM_EXPECT(std::isnan(detSin(x)));
    CAM_EXPECT(std::isnan(detCos(x)));
  }
  CAM_EXPECT(std::isfinite(detSin(kDetTrigMaxArg)));
  CAM_EXPECT(std::isfinite(detCos(-kDetTrigMaxArg)));
}

// Identical-output evidence: the same 300k values hash to the same constant in every build.
// machine_test (native) and machine_wasm_test (Emscripten under Node.js) both run this case; if
// a platform's arithmetic differed in one bit of one value, one of them would fail. The
// constant was produced by this code (the fdlibm port, det_trig.cc) natively and checked to be
// the same in the wasm build.
CAM_TEST(DetTrig, HashOfManyValuesIsTheSameOnEveryPlatform) {
  Fnv h;
  Rng g{2026};
  for (double range : {0.8, 7.0, 1e3}) {
    for (int i = 0; i < 100000; ++i) {
      const SinCos sc = detSinCos(g.uniform(range));
      h.add(sc.sin);
      h.add(sc.cos);
    }
  }
  CAM_EXPECT(h.h == 0x1cfffb6af35a88c6ull);
}

// Rotary kinematic poses (rotationAbout + compose) hash the same on every platform too: the
// RFC 0007 trunnion fixture (A and C rotary) at many joint values.
CAM_TEST(DetTrig, KinematicPoseHashIsTheSameOnEveryPlatform) {
  auto k = KinematicModel::create(fixtures::genericTrunnionAC());
  CAM_ASSERT(k.ok());
  Fnv h;
  Rng g{4};
  for (int i = 0; i < 5000; ++i) {
    JointValues q;
    for (const auto& a : k.value().addresses()) {
      const Link& l = k.value().link(static_cast<std::size_t>(k.value().linkOfAddress(a)));
      q[a] = l.joint.type == JointType::kRotary ? g.uniform(7.0) : g.uniform(300.0);
    }
    auto p = k.value().linkPoses(q);
    CAM_ASSERT(p.ok());
    for (const auto& f : p.value())
      for (Vec3 v : {f.origin, f.x, f.y, f.z}) {
        h.add(v.x);
        h.add(v.y);
        h.add(v.z);
      }
  }
  CAM_EXPECT(h.h == 0x37403a6a5479fa0cull);
}
