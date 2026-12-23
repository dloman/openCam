// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Package V12: deterministic math, tool bodies, erosion, and the swept-ray interval against an
// independent brute force (property / fuzz tests with a fixed seed).
#include <cmath>
#include <cstdio>

#include "engine/stock/dexel/det_math.h"
#include "engine/stock/dexel/dexel_stock.h"
#include "engine/stock/dexel/test_util.h"
#include "engine/stock/dexel/tool_body.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using namespace cam::stock::dexel;
using namespace cam::stock::dexel::testutil;

namespace {
constexpr double kM = DexelStock::kMargin;

ProfileBody cutterOf(const ToolAssembly& t, double cornerTol = 0.01) {
  auto b = cutterBodies(t, cornerTol);
  return b.ok() ? b.value().cutter : ProfileBody{};
}

Vec3 randomUnit(Rng& r) {
  for (;;) {
    const Vec3 v{r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)};
    const double n = norm(v);
    if (n > 0.2 && n <= 1.0) return v / n;
  }
}
}  // namespace

CAM_TEST(DetMath, MatchesLibmClosely) {
  for (int k = 1; k < 200; ++k) {
    const double x = 1.5707 * k / 200.0;
    CAM_EXPECT_NEAR(detmath::tan(x), std::tan(x), 1e-14 * std::fabs(std::tan(x)) * (1.0 + std::tan(x) * std::tan(x)));
    double s, c;
    detmath::sinCos(x, s, c);
    CAM_EXPECT_NEAR(s, std::sin(x), 1e-15);
    CAM_EXPECT_NEAR(c, std::cos(x), 1e-15);
    const double px = std::cos(x), py = std::sin(x);
    CAM_EXPECT_NEAR(detmath::angleFirstQuadrant(px, py), std::atan2(py, px), 1e-15);
  }
  CAM_EXPECT(detmath::angleFirstQuadrant(1.0, 0.0) == 0.0);
  CAM_EXPECT(detmath::angleFirstQuadrant(0.0, 1.0) == detmath::kHalfPi);
}

CAM_TEST(ToolBody, ShapesAndLengths) {
  auto f = cutterBodies(flat(10), 0.01);
  CAM_ASSERT(f.ok());
  CAM_EXPECT(f.value().cutter.rings.size() == 2);
  CAM_EXPECT(f.value().cuttingLength == 22.0);
  CAM_EXPECT(f.value().shank.empty() && f.value().holder.empty());
  auto h = cutterBodies(withHolder(flat(10), 40, 16, 50), 0.01);
  CAM_ASSERT(h.ok());
  CAM_EXPECT(h.value().shank.rings.size() == 2 && h.value().shank.rings[0].h == 22.0 && h.value().shank.rings[1].h == 40.0);
  CAM_EXPECT(h.value().holder.rings[0].rho == 16.0 && h.value().holder.rings[1].h == 90.0);
  auto b = cutterBodies(ball(10), 0.01);
  CAM_ASSERT(b.ok());
  CAM_EXPECT(b.value().cutter.hasSphere && b.value().cutter.sphereR == 5.0);
  CAM_EXPECT(!cutterBodies(flat(0), 0.01).ok());
  CAM_EXPECT(!cutterBodies(ball(10, 4), 0.01).ok());
  ToolAssembly cone = chamfer(10, 0, 0);
  CAM_EXPECT(!cutterBodies(cone, 0.01).ok());
  // Drill 140 deg: cone height R / tan(70 deg).
  auto d = cutterBodies(chamfer(6.8, 0, 140), 0.01);
  CAM_ASSERT(d.ok());
  CAM_EXPECT_NEAR(d.value().cutter.rings[1].h, 3.4 / std::tan(degToRad(70.0)), 1e-12);
  // Tap: ISO minor radius.
  ToolAssembly tap = flat(8);
  tap.cutter.shape = CutterShape::kTap;
  tap.cutter.threadPitch = 1.25;
  auto tb = cutterBodies(tap, 0.01);
  CAM_ASSERT(tb.ok());
  CAM_EXPECT_NEAR(tb.value().cutter.rings[0].rho, 4.0 - 0.541266 * 1.25, 1e-12);
}

CAM_TEST(ToolBody, BullCornerPolylineIsInscribedWithinTolerance) {
  for (double tol : {0.05, 0.01, 0.001}) {
    const ProfileBody b = cutterOf(bull(10, 2), tol);
    CAM_ASSERT(b.rings.size() >= 4);
    CAM_EXPECT(b.rings.front().rho == 3.0 && b.rings.front().h == 0.0);
    // Every vertex on the arc; every chord midpoint inside it by at most tol.
    for (std::size_t i = 0; i + 2 < b.rings.size(); ++i) {
      const Ring& p = b.rings[i];
      const Ring& q = b.rings[i + 1];
      CAM_EXPECT_NEAR(std::hypot(p.rho - 3.0, p.h - 2.0), 2.0, 1e-12);
      const double mr = 0.5 * (p.rho + q.rho) - 3.0, mh = 0.5 * (p.h + q.h) - 2.0;
      const double sag = 2.0 - std::hypot(mr, mh);
      CAM_EXPECT(sag >= -1e-12 && sag <= tol);
    }
  }
}

// Erosion property: a point of erode(b, e, e) moved by any |v| <= e stays in b.
CAM_TEST(ToolBody, ErodedBodyMovedByErosionStaysInside) {
  Rng r{7};
  const ToolAssembly tools[] = {flat(10), ball(8), bull(10, 2), chamfer(10, 1, 90), chamfer(6.8, 0, 140)};
  for (const ToolAssembly& t : tools) {
    const ProfileBody b = cutterOf(t);
    for (double e : {1e-5, 0.05, 0.4}) {
      const ProfileBody eb = erode(b, e, e);
      CAM_ASSERT(!eb.empty());
      int tested = 0;
      for (int k = 0; k < 4000; ++k) {
        const double h = r.uniform(-1, 24), rad = r.uniform(0, 6);
        if (!eb.contains(h, rad * rad)) continue;
        ++tested;
        const Vec3 v = randomUnit(r) * (e * r.uniform(0, 1));
        // Point (rad, 0, h) in the tool frame, moved by v.
        const double x = rad + v.x, y = v.y, z = h + v.z;
        CAM_EXPECT(b.contains(z, x * x + y * y));
      }
      CAM_EXPECT(tested > 100);
    }
  }
}

CAM_TEST(SweptBody, VerticalFlatHorizontalMoveIsExact) {
  const ProfileBody b = cutterOf(flat(10));
  const ProfileBody c = erode(b, kM, kM), v = erode(b, 0.5 * kM, 0.5 * kM);
  const SweptBody sb(c, v, {0, 0, -3}, {20, 0, 0}, {0, 0, 1});
  double lo, hi;
  CAM_ASSERT(sb.rayInterval(10.0, 4.9, lo, hi));
  CAM_EXPECT_NEAR(lo, -3.0, 2e-5);
  CAM_EXPECT_NEAR(hi, 19.0, 2e-5);
  CAM_EXPECT(lo >= -3.0 && hi <= 19.0);
  CAM_EXPECT(sb.rayInterval(-4.0, 2.9, lo, hi));       // inside the start disk
  CAM_EXPECT(!sb.rayInterval(10.0, 5.0001, lo, hi));   // outside the band
  CAM_EXPECT(!sb.rayInterval(-4.0, 3.1, lo, hi));      // outside the start disk: 16 + 9.61 > 25
}

// A flat end tilted by 30 deg about Y moving along Y: the swept solid is the XZ projection of
// the tilted cylinder (a 10 x 22 rectangle) extruded along Y. Bottom edge: z = z0 - (x - x0) tan30.
CAM_TEST(SweptBody, TiltedFlatAnalytic) {
  const ProfileBody b = cutterOf(flat(10));
  const ProfileBody c = erode(b, kM, kM), v = erode(b, 0.5 * kM, 0.5 * kM);
  const double s = 0.5, co = std::sqrt(3.0) / 2.0;
  const SweptBody sb(c, v, {0, 0, 0}, {0, 30, 0}, {s, 0, co});
  for (double x : {-4.0, -2.0, 0.0, 1.5, 4.0}) {
    double lo, hi;
    CAM_ASSERT(sb.rayInterval(x, 15.0, lo, hi));
    const double expectLo = -x * s / co;
    CAM_EXPECT(lo >= expectLo);
    CAM_EXPECT_NEAR(lo, expectLo, 5e-5);
    // Top: the left side edge x = -5 co + u s, z = 5 s + u co, up to u = 22, then the top cap.
    const double u = (x + 5.0 * co) / s;
    const double expectHi = u <= 22.0 ? 5.0 * s + u * co : 0.0;
    if (u <= 22.0) {
      CAM_EXPECT(hi <= expectHi);
      CAM_EXPECT_NEAR(hi, expectHi, 5e-5);
    }
  }
}

// The main property test: random tools, poses and moves against the brute force.
CAM_TEST(SweptBody, FuzzAgainstBruteForce) {
  Rng r{20261223};
  const ToolAssembly tools[] = {flat(10), ball(8), bull(10, 2), chamfer(10, 1, 90), chamfer(6.8, 0, 140), flat(3, 8)};
  int checked = 0, exact = 0, rays = 0;
  double worst = 0.0;
  for (int c = 0; c < 120; ++c) {
    const ToolAssembly& tool = tools[(c + c / 30) % 6];
    const ProfileBody b = cutterOf(tool, 0.02);
    const ProfileBody comp = erode(b, kM, kM), ver = erode(b, 0.5 * kM, 0.5 * kM);
    const Vec3 a = (c % 5 == 0) ? Vec3{0, 0, 1} : randomUnit(r);
    Vec3 d{r.uniform(-12, 12), r.uniform(-12, 12), r.uniform(-6, 6)};
    switch (c % 7) {
      case 1: d = {0, 0, r.uniform(-8, 8)}; break;       // vertical move
      case 2: d = a * r.uniform(-8, 8); break;           // along the axis
      case 3: d = normalized(cross(a, Vec3{0.3, 0.1, 0.9})) * 9.0; break;  // across the axis
      case 4: d = {0, 0, 0}; break;                      // static
      default: break;
    }
    const Vec3 p0{r.uniform(-2, 2), r.uniform(-2, 2), r.uniform(-2, 2)};
    const SweptBody sb(comp, ver, p0, d, a);
    const Box3& bb = sb.bounds();
    for (int k = 0; k < 6; ++k) {
      const double x = r.uniform(bb.min.x, bb.max.x), y = r.uniform(bb.min.y, bb.max.y);
      ++rays;
      double lo, hi, blo, bhi;
      const bool hit = sb.rayInterval(x, y, lo, hi);
      const bool bhit = bruteInterval(b, p0, d, a, x, y, blo, bhi);
      // The quick bounds never exclude a real intersection (up to the erosion margin).
      if (bhit && bhi - blo > 1e-3) {
        CAM_EXPECT(sb.mayHit(x, y));
        CAM_EXPECT(blo >= sb.zLowerBound(x, y) - 1e-4);
      }
      if (hit) {
        // Conservative: both ends lie in the true swept body (exact convex membership test).
        CAM_EXPECT(sweptViolation(b, p0, d, a, {x, y, lo}) <= 1e-9);
        CAM_EXPECT(sweptViolation(b, p0, d, a, {x, y, hi}) <= 1e-9);
        if (!bhit) {
          CAM_EXPECT(hi - lo < 0.02);  // only a sliver the 0.01 mm scan can miss
          continue;
        }
        ++checked;
        // Exact: the computed interval reaches the brute-force one (which is itself an inner
        // estimate, so err may be negative).
        const double err = std::max(lo - blo, bhi - hi);
        if (err > 1e-3)
          std::printf("  case %d ray (%.6f, %.6f): computed [%.9f, %.9f] brute [%.9f, %.9f]\n", c, x, y, lo, hi, blo, bhi);
        worst = std::max(worst, err);
        if (err <= 1e-3) ++exact;
      } else if (bhit) {
        CAM_EXPECT(bhi - blo < 0.02);  // a miss is only allowed for a grazing sliver
      }
    }
  }
  std::printf("  swept fuzz: %d rays, %d hits checked, %d within 1 um, worst %.3g mm\n", rays, checked, exact, worst);
  CAM_EXPECT(checked > 300);
  CAM_EXPECT(exact >= checked * 98 / 100);
}
