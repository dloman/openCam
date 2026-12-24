// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Package V12: StockModel conformance, exact analytic cuts (plunge, slot, ball groove, tilted
// flat through a block, undercuts only a tilted tool reaches), issues, tiles, mesh, and the
// determinism hash (also run in the wasm build).
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <vector>

#include "engine/conformance/stock_model_conformance.h"
#include "engine/fixtures/fixtures.h"
#include "engine/stock/dexel/dexel_stock.h"
#include "engine/stock/dexel/test_util.h"
#include "engine/testing/cam_test.h"
#include "engine/types/mesh.h"
#include "engine/types/units.h"

using namespace cam;
using namespace cam::stock::dexel;
using namespace cam::stock::dexel::testutil;

namespace {

// Conservative and within one micrometre (plus margin) of the exact value.
void expectTop(const DexelStock& s, SnapshotId id, Vec2 p, double exact, double tol = 1.0e-3 + 2e-5) {
  const double t = top(s, id, p);
  CAM_EXPECT(t >= exact - 1e-9);
  CAM_EXPECT_NEAR(t, exact, tol);
}

std::vector<std::pair<double, double>> segs(const DexelStock& s, SnapshotId id, Vec2 p) {
  auto r = s.segmentsAt(id, p);
  return r.ok() ? r.value() : std::vector<std::pair<double, double>>{};
}

struct RegisterConformance {
  RegisterConformance() {
    conformance::registerStockModelSuite("dexel", [] { return std::make_unique<DexelStock>(0.5); });
  }
} registerConformance;

}  // namespace

CAM_TEST(DexelStock, FreshBoxSharesInteriorTiles) {
  DexelStock s(0.2);
  auto id = s.createBox(Box3{{0, 0, -20}, {120, 120, 0}});
  CAM_ASSERT(id.ok());
  auto g = s.snapshotGrid(id.value());
  CAM_ASSERT(g.ok());
  CAM_EXPECT(g.value()->nx == 600 && g.value()->ny == 600);
  CAM_EXPECT(g.value()->tilesX == 19 && g.value()->tilesY == 19);
  CAM_EXPECT(g.value()->tiles[0] == g.value()->tiles[1]);  // interior tiles shared
  CAM_EXPECT(top(s, id.value(), {60, 60}) == 0.0);
  const std::vector<const DexelGrid*> all{g.value().get()};
  CAM_EXPECT(distinctTileBytes(all) < 400000);  // 1 shared + 37 edge tiles
  CAM_EXPECT_NEAR(materialVolume(*g.value()), 120.0 * 120.0 * 20.0, 1e-9 * 288000.0);
}

CAM_TEST(DexelStock, BoxEndsRoundOutward) {
  DexelStock s(0.5);
  auto id = s.createBox(Box3{{0, 0, -10.0004}, {10, 10, 1.2341}});
  CAM_ASSERT(id.ok());
  auto sg = segs(s, id.value(), {5, 5});
  CAM_ASSERT(sg.size() == 1);
  CAM_EXPECT(sg[0].first == -10.001 && sg[0].second == 1.235);
}

CAM_TEST(DexelStock, PlungeFlat) {
  DexelStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({50.25, 30.25, 5}, {50.25, 30.25, -10}, MoveType::kPlunge), flat(10));
  CAM_ASSERT(r.ok());
  const SnapshotId cut = r.value().snapshot;
  expectTop(s, cut, {50.25, 30.25}, -10.0);
  expectTop(s, cut, {54.75, 30.25}, -10.0);   // d = 4.5
  expectTop(s, cut, {55.25, 30.25}, 0.0);     // d = 5.0 + 0: ray on the rim (eroded: kept)
  expectTop(s, cut, {55.75, 30.25}, 0.0);
  expectTop(s, base.value(), {50.25, 30.25}, 0.0);
  // The plunge is shallower than the flute length: nothing left above the cut.
  CAM_EXPECT(segs(s, cut, {50.25, 30.25}).size() == 1);
}

CAM_TEST(DexelStock, SlotFlat) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -10}, {100, 20, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({-10, 10, -3}, {110, 10, -3}), flat(6));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  for (double y : {7.125, 9.875, 12.875}) expectTop(s, r.value().snapshot, {50, y}, -3.0);
  for (double y : {6.875, 13.125, 1.0}) expectTop(s, r.value().snapshot, {50, y}, 0.0);
}

CAM_TEST(DexelStock, BallGroove) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -10}, {100, 20, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({-10, 10, -3}, {110, 10, -3}), ball(10));
  CAM_ASSERT(r.ok());
  auto expect = [](double d) { return -3.0 + 5.0 - std::sqrt(25.0 - d * d); };
  for (double y : {10.125, 11.125, 13.125, 14.625, 7.375})
    expectTop(s, r.value().snapshot, {50.0, y}, std::min(0.0, expect(std::fabs(y - 10.0))));
  expectTop(s, r.value().snapshot, {50.0, 15.375}, 0.0);
}

CAM_TEST(DexelStock, BallRampIsExact) {
  // Ramp down 2 mm over 40 mm: the lowest point on a ray off the path is not at the closest
  // approach (the height map samples it); the dexel interval is exact.
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -10}, {100, 20, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({10, 10, -1}, {50, 10, -3}), ball(10));
  CAM_ASSERT(r.ok());
  // Sphere centre c(x) = (x, 10, 4 - x/20 ... ) i.e. z = -1 + 5 - (x - 10) / 20. Lowest point at
  // ray (X, Y): min over x of c_z(x) - sqrt(25 - (X - x)^2 - dy^2), by dense scan.
  for (double X : {20.125, 30.125, 49.875}) {
    for (double Y : {10.125, 12.875}) {
      const double dy = Y - 10.0;
      double best = 1e9;
      for (int k = 0; k <= 400000; ++k) {
        const double x = 10.0 + 40.0 * k / 400000.0;
        const double q = 25.0 - (X - x) * (X - x) - dy * dy;
        if (q < 0) continue;
        best = std::min(best, 4.0 - (x - 10.0) / 20.0 - std::sqrt(q));
      }
      expectTop(s, r.value().snapshot, {X, Y}, std::min(0.0, best), 1.0e-3 + 1e-4);
    }
  }
}

CAM_TEST(DexelStock, BullAndDrillVertical) {
  DexelStock s(0.25, 0.001);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({-10, 30, -4}, {110, 30, -4}), bull(10, 2));
  CAM_ASSERT(r.ok());
  // Bull profile: flat to d = 3, then the corner arc.
  auto bullZ = [](double d) { return d <= 3.0 ? -4.0 : -4.0 + 2.0 - std::sqrt(4.0 - (d - 3.0) * (d - 3.0)); };
  for (double y : {30.125, 32.875, 33.625, 34.375, 34.875})
    expectTop(s, r.value().snapshot, {50, y}, bullZ(std::fabs(y - 30.0)), 1.0e-3 + 0.001 + 2e-5);
  const ToolAssembly drill = fixtures::drill6_8().assembly;
  auto d = s.remove(base.value(), line({50.125, 30.125, 5}, {50.125, 30.125, -10}, MoveType::kPlunge), drill);
  CAM_ASSERT(d.ok());
  expectTop(s, d.value().snapshot, {50.125, 30.125}, -10.0);
  expectTop(s, d.value().snapshot, {51.125, 30.125}, -10.0 + 1.0 / std::tan(degToRad(70.0)));
}

// Tilted 30 deg about Y, moving along Y through a 20 mm block at tip depth -5: bottom of the cut
// z = -5 - (x - x0) tan 30; near the low side of the tool the cut passes under the top, leaving
// material above it (two segments per ray), which a height map cannot hold.
CAM_TEST(DexelStock, TiltedFlatThroughBlock) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  const double sn = 0.5, co = std::sqrt(3.0) / 2.0;
  const PosedMove mv{{50, -10, -5}, {50, 70, -5}, {sn, 0, co}};
  auto r = s.cutPosed(base.value(), std::span<const PosedMove>(&mv, 1), flat(10));
  CAM_ASSERT(r.ok());
  const SnapshotId cut = r.value().snapshot;
  for (double x : {46.125, 48.125, 50.125, 52.125, 54.125}) {
    const double zlo = -5.0 - (x - 50.0) * sn / co;
    const double u = (x - 50.0 + 5.0 * co) / sn;          // along the upper (left) edge
    const double zhi = -5.0 + 5.0 * sn + u * co;
    auto sg = segs(s, cut, {x, 30.0});
    CAM_ASSERT(!sg.empty());
    CAM_EXPECT(sg[0].first == -20.0);
    CAM_EXPECT(sg[0].second >= zlo - 1e-9);
    CAM_EXPECT_NEAR(sg[0].second, zlo, 1.1e-3);
    if (zhi < 0.0) {
      // Material left above the tilted cut.
      CAM_ASSERT(sg.size() == 2);
      CAM_EXPECT(sg[1].first <= zhi + 1e-9);
      CAM_EXPECT_NEAR(sg[1].first, zhi, 1.1e-3);
      CAM_EXPECT(sg[1].second == 0.0);
    } else {
      CAM_EXPECT(sg.size() == 1);
    }
  }
  // Volume removed: the swept rectangle's area below z = 0 times the block width in Y (60 mm),
  // to the resolution of the sampling (1 % here).
  auto gb = s.snapshotGrid(base.value());
  auto gc = s.snapshotGrid(cut);
  CAM_ASSERT(gb.ok() && gc.ok());
  const double removed = materialVolume(*gb.value()) - materialVolume(*gc.value());
  // Rectangle corners A(-5co, 5s), B(5co, -5s), D = A + 22a, relative to the tip (x0, -5).
  // Area below z = 0 (z_rel < 5): polygon clip computed by hand: A-B-(along BC to z=5)-(along AD to z=5).
  const double bx = 5 * co, bz = -5 * sn, ax = -5 * co, az = 5 * sn;
  const double ub = (5.0 - bz) / co, ua = (5.0 - az) / co;  // edge parameters reaching z_rel = 5
  const double cx = bx + ub * sn, dx = ax + ua * sn;
  // Shoelace over A, B, C'(cx, 5), D'(dx, 5).
  const double area = 0.5 * std::fabs((ax * bz - bx * az) + (bx * 5 - cx * bz) + (cx * 5 - dx * 5) + (dx * az - ax * 5));
  CAM_EXPECT_NEAR(removed, area * 60.0, area * 60.0 * 0.01);
}

// A horizontal tool (axis -X, entering from the -X face) cuts a slot inside the side of the
// block: each ray keeps material below and above it. Then a vertical rapid through the overhang
// is reported (the K07 case: material cut at another orientation).
CAM_TEST(DexelStock, UndercutOnlyReachableTilted) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  const PosedMove side{{10, 20, -10}, {10, 40, -10}, {-1, 0, 0}};
  auto r = s.cutPosed(base.value(), std::span<const PosedMove>(&side, 1), flat(10, 30));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  const SnapshotId cut = r.value().snapshot;
  // Rays on the slot's axis plane (y = 30.125 is 0.125 off the axis line z = -10 does not
  // matter: the rays are vertical): chord z in [-15, -5], ends kept to within 1 um.
  for (double x : {0.125, 5.125, 9.875}) {
    auto sg = segs(s, cut, {x, 30.125});
    CAM_ASSERT(sg.size() == 2);
    CAM_EXPECT(sg[0].first == -20.0 && sg[1].second == 0.0);
    CAM_EXPECT(sg[0].second >= -15.0 && sg[0].second <= -15.0 + 1.1e-3);
    CAM_EXPECT(sg[1].first <= -5.0 && sg[1].first >= -5.0 - 1.1e-3);
  }
  CAM_EXPECT(segs(s, cut, {10.125, 30.125}).size() == 1);   // beyond the tip
  CAM_EXPECT(top(s, cut, {5.125, 30.125}) == 0.0);          // the height map view sees no cut
  // Off the axis by 3 mm: chord half-height 4 mm.
  auto sg = segs(s, cut, {5.125, 30.125});
  CAM_EXPECT(sg.size() == 2);
  auto edge = segs(s, cut, {5.125, 43.125});  // 3.125 mm past the end position (y = 40)
  CAM_ASSERT(edge.size() == 2);
  const double half = std::sqrt(25.0 - 3.125 * 3.125);
  CAM_EXPECT_NEAR(edge[0].second, -10.0 - half, 1.1e-3);
  CAM_EXPECT_NEAR(edge[1].first, -10.0 + half, 1.1e-3);
  // A vertical tool plunging at x = 5 is clear down to -5 only.
  const ToolAssembly v = flat(4);
  auto clear = s.isClearPosed(cut, PosedMove{{5, 30, 1}, {5, 30, -4}, {0, 0, 1}}, v);
  CAM_ASSERT(clear.ok());
  CAM_EXPECT(!clear.value());  // the top layer is still there
  // Into the slot from the open side with the tool horizontal: clear.
  auto in = s.isClearPosed(cut, PosedMove{{-30, 30, -10}, {-1, 30, -10}, {-1, 0, 0}}, flat(6, 30));
  CAM_ASSERT(in.ok());
  CAM_EXPECT(in.value());
  // A rapid down through the overhang into the slot.
  const PosedMove rapid{{5, 30, 5}, {5, 30, -10}, {0, 0, 1}, true, 7};
  auto rr = s.cutPosed(cut, std::span<const PosedMove>(&rapid, 1), v);
  CAM_ASSERT(rr.ok());
  CAM_ASSERT(rr.value().issues.size() == 1);
  CAM_EXPECT(rr.value().issues[0].kind == StockIssue::Kind::kRapidIntoStock);
  CAM_EXPECT(rr.value().issues[0].moveIndex == 7);
}

CAM_TEST(DexelStock, TiltedBallPlungeExact) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  const double c45 = std::sqrt(0.5);
  // Tip ends at (50.125, 30.125, -6) with the axis tilted 45 deg in XZ: centre = tip + 4 a.
  const PosedMove mv{{40.125, 30.125, 4}, {50.125, 30.125, -6}, {c45, 0, c45}};
  auto r = s.cutPosed(base.value(), std::span<const PosedMove>(&mv, 1), ball(8));
  CAM_ASSERT(r.ok());
  const Vec3 c{50.125 + 4 * c45, 30.125, -6 + 4 * c45};
  auto g = s.snapshotGrid(r.value().snapshot);
  CAM_ASSERT(g.ok());
  for (double dx : {0.0, 1.0, -2.0}) {
    // Near the end centre the sphere's bottom at the end pose is the lowest point (earlier poses
    // are higher and to the left). Evaluate at the ray actually sampled (the cell centre).
    const int i = static_cast<int>(std::floor((c.x + dx - g.value()->origin.x) / g.value()->cell));
    const int j = static_cast<int>(std::floor((c.y - g.value()->origin.y) / g.value()->cell));
    const Vec2 ray = g.value()->rayXY(i, j);
    const double ex = ray.x - c.x, ey = ray.y - c.y;
    const double expect = c.z - std::sqrt(16.0 - ex * ex - ey * ey);
    auto sg = segs(s, r.value().snapshot, ray);
    CAM_ASSERT(!sg.empty());
    CAM_EXPECT(sg[0].second >= expect - 1e-9);
    CAM_EXPECT_NEAR(sg[0].second, expect, 1.1e-3);
  }
}

CAM_TEST(DexelStock, ContourFixtureArcsAreConservative) {
  DexelStock s(0.5);
  auto base = s.createBox(Box3{{-20, -20, -20}, {120, 80, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), fixtures::rectangleContourToolpath(), fixtures::flatEndMill10().assembly);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  const SnapshotId cut = r.value().snapshot;
  expectTop(s, cut, {50, 30}, 0.0);
  expectTop(s, cut, {50, -5}, -2.0);
  expectTop(s, cut, {50, -9}, -2.0);
  expectTop(s, cut, {50, -12}, 0.0);
  expectTop(s, cut, {-5, -5}, -2.0);
  expectTop(s, cut, {-8, -8}, 0.0);
  expectTop(s, cut, {108, 30}, -2.0);
  // Around the (0, 0) corner the tool centre runs on r = 5: rays at distance < 10 - resolution/16
  // (twice the chord bound: the chord lies inside the arc and the tool is eroded by the bound)
  // from (0, 0) (outside the part) are cut, rays beyond 10 are not.
  auto g = s.snapshotGrid(cut);
  CAM_ASSERT(g.ok());
  int checked = 0;
  for (int j = 0; j < g.value()->ny; ++j)
    for (int i = 0; i < g.value()->nx; ++i) {
      const Vec2 p = g.value()->rayXY(i, j);
      if (!(p.x < 0 && p.y < 0)) continue;
      const double d = std::sqrt(p.x * p.x + p.y * p.y);
      const double t = top(s, cut, p);
      if (d > 10.0) CAM_EXPECT(t == 0.0);
      if (d < 10.0 - 0.5 / 16.0 - 1e-4) {
        CAM_EXPECT(t >= -2.0 && t <= -2.0 + 1.1e-3);
        if (!(t >= -2.0 && t <= -2.0 + 1.1e-3)) std::printf("  ray (%g, %g) d %.6f top %.6f\n", p.x, p.y, d, t);
      }
      ++checked;
    }
  CAM_EXPECT(checked > 100);
}

CAM_TEST(DexelStock, HelicalArcAndFullCircle) {
  DexelStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {60, 60, 0}});
  CAM_ASSERT(base.ok());
  // Helix: two full turns plus a full circle at the bottom, r = 6 about (30, 30), tool D 6.
  Toolpath tp;
  tp.start = {36, 30, 1};
  tp.moves.push_back(ArcMove{{36, 30, -4}, {30, 30, 0}, Plane::kXY, true, 1, 500.0, MoveType::kCutting});
  tp.moves.push_back(ArcMove{{36, 30, -4}, {30, 30, 0}, Plane::kXY, true, 0, 500.0, MoveType::kCutting});
  auto r = s.remove(base.value(), tp, flat(6));
  CAM_ASSERT(r.ok());
  // Annulus 3..9 around the centre cut to -4; the core (r < 3) and outside (r > 9) untouched.
  for (double a : {0.3, 1.9, 3.7, 5.1}) {
    for (double rr : {3.2, 6.0, 8.7}) {
      const Vec2 p{30 + rr * std::cos(a), 30 + rr * std::sin(a)};
      CAM_EXPECT_NEAR(top(s, r.value().snapshot, p), -4.0, 0.26);  // nearest ray within a cell
    }
  }
  CAM_EXPECT(top(s, r.value().snapshot, {30.125, 30.125}) == 0.0);
  CAM_EXPECT(top(s, r.value().snapshot, {40.125, 30.125}) == 0.0);
  // Non-XY arcs are unsupported (as in the height map).
  Toolpath xz;
  xz.start = {36, 30, -1};
  xz.moves.push_back(ArcMove{{24, 30, -1}, {30, 30, -1}, Plane::kXZ, true, 0, 500.0, MoveType::kCutting});
  auto bad = s.remove(base.value(), xz, flat(6));
  CAM_EXPECT(!bad.ok() && bad.error().code == ErrorCode::kUnsupported);
}

CAM_TEST(DexelStock, IssuesRapidHolderShank) {
  DexelStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({50, 30, 5}, {50, 30, -2}, MoveType::kRapid), flat(10));
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().issues.size() == 1);
  CAM_EXPECT(r.value().issues[0].kind == StockIssue::Kind::kRapidIntoStock);
  CAM_EXPECT(r.value().issues[0].position == Vec3(50, 30, -2));
  // Retracing the same rapid removes nothing more: no issue.
  auto again = s.remove(r.value().snapshot, line({50, 30, 5}, {50, 30, -2}, MoveType::kRapid), flat(10));
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().issues.empty());
  // Flutes 10 mm, stickOut 15, holder r 20 above. Plunge 18 deep: the flutes clear the shank's
  // path (no shank issue); the holder (r 20) reaches z = -3, beyond the cut: holder issue.
  const ToolAssembly t = withHolder(flat(10, 10), 15, 20, 40);
  auto deep = s.remove(base.value(), line({20, 30, 5}, {20, 30, -18}, MoveType::kPlunge), t);
  CAM_ASSERT(deep.ok());
  CAM_ASSERT(deep.value().issues.size() == 1);
  CAM_EXPECT(deep.value().issues[0].kind == StockIssue::Kind::kHolderCollision);
  CAM_EXPECT(deep.value().issues[0].position == Vec3(20, 30, 5));
  // A lateral move at -12: the shank (z -2 .. 3) sweeps the top 2 mm the flutes (z <= -2) leave.
  const ToolAssembly noHolder = flat(10, 10);
  ToolAssembly shankTool = noHolder;
  shankTool.stickOut = 15;
  auto lat = s.remove(base.value(), line({60, 30, -12}, {80, 30, -12}), shankTool);
  CAM_ASSERT(lat.ok());
  CAM_ASSERT(lat.value().issues.size() == 1);
  CAM_EXPECT(lat.value().issues[0].kind == StockIssue::Kind::kShankCollision);
  // The shank never cuts: on the path, material above the flute top stays.
  auto sg = segs(s, lat.value().snapshot, {70.25, 30.25});
  CAM_ASSERT(sg.size() == 2);
  CAM_EXPECT(sg[0].first == -20.0 && sg[0].second >= -12.0 && sg[0].second <= -11.999);
  CAM_EXPECT(sg[1].first <= -2.0 && sg[1].first >= -2.001 && sg[1].second == 0.0);
  // isClear sees cutter, shank and holder.
  auto c1 = s.isClear(base.value(), {20, 30, 5}, {80, 30, 5}, t);
  CAM_ASSERT(c1.ok());
  CAM_EXPECT(c1.value());
  auto c2 = s.isClear(lat.value().snapshot, {70, 30, -12}, {75, 30, -12}, shankTool);  // shank in material
  CAM_ASSERT(c2.ok());
  CAM_EXPECT(!c2.value());
  // Bad axis.
  auto bad = s.isClearPosed(base.value(), PosedMove{{0, 0, 5}, {1, 0, 5}, {0, 0, 2}}, t);
  CAM_EXPECT(!bad.ok() && bad.error().code == ErrorCode::kInvalidArgument);
}

CAM_TEST(DexelStock, SnapshotsShareUnchangedTiles) {
  DexelStock s(0.2);
  auto base = s.createBox(Box3{{0, 0, -20}, {120, 120, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({10, 10, 2}, {12, 10, -1}, MoveType::kCutting), flat(6));
  CAM_ASSERT(r.ok());
  auto gb = s.snapshotGrid(base.value());
  auto gc = s.snapshotGrid(r.value().snapshot);
  CAM_ASSERT(gb.ok() && gc.ok());
  const auto changed = changedTiles(*gb.value(), *gc.value());
  CAM_EXPECT(changed.size() >= 1 && changed.size() <= 4);
  for (int t : changed) CAM_EXPECT(t / 19 <= 3 && t % 19 <= 3);
  const std::vector<const DexelGrid*> both{gb.value().get(), gc.value().get()};
  const std::vector<const DexelGrid*> one{gb.value().get()};
  CAM_EXPECT(distinctTileBytes(both) - distinctTileBytes(one) < 4 * 20000);
  // Release keeps the other snapshot valid.
  CAM_EXPECT(s.release(base.value()).ok());
  CAM_EXPECT(!s.topAt(base.value(), {1, 1}).ok());
  CAM_EXPECT(s.topAt(r.value().snapshot, {1, 1}).ok());
  CAM_EXPECT(!s.release(base.value()).ok());
}

CAM_TEST(DexelStock, MeshIsClosedAndMatchesVolume) {
  DexelStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -10}, {40.2, 30, 0}});
  CAM_ASSERT(base.ok());
  auto g0 = s.snapshotGrid(base.value());
  CAM_ASSERT(g0.ok());
  const Mesh m0 = stockMesh(*g0.value());
  CAM_EXPECT(isStructurallyValid(m0));
  CAM_EXPECT_NEAR(signedVolume(m0), 40.2 * 30 * 10, 1e-6);
  CAM_EXPECT(m0.triangleCount() == 12 * 6);  // one merged box per tile (3 x 2 tiles)
  const PosedMove side{{5, 10, -5}, {5, 20, -5}, {-1, 0, 0}};
  auto r = s.cutPosed(base.value(), std::span<const PosedMove>(&side, 1), flat(4, 30));
  CAM_ASSERT(r.ok());
  auto g1 = s.snapshotGrid(r.value().snapshot);
  CAM_ASSERT(g1.ok());
  const Mesh m1 = stockMesh(*g1.value());
  CAM_EXPECT(isStructurallyValid(m1));
  CAM_EXPECT_NEAR(signedVolume(m1), materialVolume(*g1.value()), 1e-6);
  CAM_EXPECT(materialVolume(*g1.value()) < materialVolume(*g0.value()));
  const Box3 b = bounds(m1);
  CAM_EXPECT(b.max.x == 40.2 && b.min.z == -10.0);
}

// Fixed program (vertical and tilted cuts, every cutter shape, arcs): the content hash is fixed
// by the native build and must be identical in every build (wasm included) and on every run.
CAM_TEST(DexelDeterminism, ProgramHash) {
  auto run = [] {
    DexelStock s(0.4);
    auto id = s.createBox(Box3{{0, 0, -30}, {80, 60, 0}}).value();
    id = s.remove(id, fixtures::rectangleContourToolpath(), fixtures::flatEndMill10().assembly).value().snapshot;
    Rng r{42};
    std::vector<PosedMove> moves;
    Vec3 p{40, 30, -2};
    for (int k = 0; k < 300; ++k) {
      const Vec3 q{r.uniform(5, 75), r.uniform(5, 55), r.uniform(-12, -1)};
      const Vec3 a = normalized(Vec3{r.uniform(-0.6, 0.6), r.uniform(-0.6, 0.6), 1.0});
      moves.push_back({p, q, a, k % 13 == 0, static_cast<std::size_t>(k)});
      p = q;
    }
    const ToolAssembly tools[] = {ball(6), bull(8, 1.5), chamfer(8, 0.5, 90), flat(5)};
    std::uint64_t h = 0;
    for (int t = 0; t < 4; ++t) {
      auto res = s.cutPosed(id, std::span<const PosedMove>(moves.data() + 75 * t, 75), tools[t]);
      id = res.value().snapshot;
      h = h * 31 + res.value().issues.size();
    }
    Toolpath tp;
    tp.start = {20, 20, 2};
    tp.moves.push_back(LinearMove{{20, 20, -6}, 300.0, MoveType::kPlunge});
    tp.moves.push_back(ArcMove{{30, 30, -8}, {25, 25, 0}, Plane::kXY, false, 1, 900.0, MoveType::kCutting});
    id = s.remove(id, tp, ball(4)).value().snapshot;
    return contentHash(*s.snapshotGrid(id).value()) ^ h;
  };
  const std::uint64_t h1 = run(), h2 = run();
  CAM_EXPECT(h1 == h2);
  constexpr std::uint64_t kExpected = 0x28209ad26505aedbull;  // fixed by the native build (macOS arm64)
  if (h1 != kExpected) std::printf("  DexelDeterminism.ProgramHash: got 0x%016" PRIx64 "\n", h1);
  CAM_EXPECT(h1 == kExpected);
}
