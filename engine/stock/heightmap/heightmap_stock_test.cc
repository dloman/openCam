// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <variant>
#include <vector>

#include "engine/conformance/stock_model_conformance.h"
#include "engine/fixtures/fixtures.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using stock::HeightMapStock;

namespace {
ToolAssembly flat10() { return fixtures::flatEndMill10().assembly; }

ToolAssembly ball10() {
  ToolAssembly t = flat10();
  t.cutter.shape = CutterShape::kBall;
  return t;
}

Toolpath line(Vec3 a, Vec3 b, MoveType type = MoveType::kCutting) {
  Toolpath tp;
  tp.start = a;
  tp.moves.push_back(LinearMove{b, type == MoveType::kRapid ? 0.0 : 1000.0, type});
  return tp;
}

double top(const HeightMapStock& s, SnapshotId id, Vec2 p) {
  auto r = s.topAt(id, p);
  return r.ok() ? r.value() : std::nan("");
}
}  // namespace

CAM_TEST(HeightMapStock, ContourFixtureCutsTheExpectedBand) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{-20, -20, -20}, {120, 80, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), fixtures::rectangleContourToolpath(), flat10());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  const SnapshotId cut = r.value().snapshot;
  CAM_EXPECT_NEAR(top(s, cut, {50, 30}), 0.0, 1e-12);     // inside the part: untouched
  CAM_EXPECT_NEAR(top(s, cut, {50, -5}), -2.0, 1e-12);    // on the tool path
  CAM_EXPECT_NEAR(top(s, cut, {50, -9}), -2.0, 1e-12);    // within the 10 mm wide band
  CAM_EXPECT_NEAR(top(s, cut, {50, -12}), 0.0, 1e-12);    // outside the band
  CAM_EXPECT_NEAR(top(s, cut, {-5, -5}), -2.0, 1e-12);    // around the corner arc
  CAM_EXPECT_NEAR(top(s, cut, {-8, -8}), 0.0, 1e-12);     // beyond the rounded corner
  CAM_EXPECT_NEAR(top(s, cut, {108, 30}), -2.0, 1e-12);   // right side band
  CAM_EXPECT_NEAR(top(s, base.value(), {50, -5}), 0.0, 1e-12);  // base snapshot unchanged
}

CAM_TEST(HeightMapStock, BallProfile) {
  HeightMapStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -10}, {100, 20, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({-10, 10, -3}, {110, 10, -3}), ball10());
  CAM_ASSERT(r.ok());
  // Cell center (50.125, 10.125) is 0.125 off the path: bottom = -3 + 5 - sqrt(25 - d^2).
  auto expect = [](double d) { return -3.0 + 5.0 - std::sqrt(25.0 - d * d); };
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {50.0, 10.0}), expect(0.125), 1e-9);
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {50.0, 13.0}), expect(3.125), 1e-9);
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {50.0, 16.0}), 0.0, 1e-12);  // d = 6.125 > R
}

CAM_TEST(HeightMapStock, DrillTipCone) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  const ToolAssembly drill = fixtures::drill6_8().assembly;
  auto r = s.remove(base.value(), line({50.25, 30.25, 5}, {50.25, 30.25, -10}, MoveType::kPlunge), drill);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {50.25, 30.25}), -10.0, 1e-12);  // cell center on axis
  // Two cells over (d = 1.0): bottom = -10 + 1 / tan(70 deg).
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {51.25, 30.25}), -10.0 + 1.0 / std::tan(degToRad(70.0)), 1e-9);
}

CAM_TEST(HeightMapStock, RapidIntoStockIsReported) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = s.remove(base.value(), line({50, 30, 10}, {50, 30, -5}, MoveType::kRapid), flat10());
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().issues.size() == 1);
  CAM_EXPECT(r.value().issues[0].kind == StockIssue::Kind::kRapidIntoStock);
  CAM_EXPECT(r.value().issues[0].moveIndex == 0);
  // A rapid entirely above the stock is fine.
  auto ok = s.remove(base.value(), line({50, 30, 10}, {80, 30, 1}, MoveType::kRapid), flat10());
  CAM_ASSERT(ok.ok());
  CAM_EXPECT(ok.value().issues.empty());
}

CAM_TEST(HeightMapStock, HolderCollisionIsReported) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -60}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  // Plunge 40 mm deep with a 35 mm stick-out: the holder enters the stock.
  auto r = s.remove(base.value(), line({50, 30, 5}, {50, 30, -40}, MoveType::kPlunge), flat10());
  CAM_ASSERT(r.ok());
  bool holder = false;
  for (const auto& i : r.value().issues) holder = holder || i.kind == StockIssue::Kind::kHolderCollision;
  CAM_EXPECT(holder);
}

CAM_TEST(HeightMapStock, IsClear) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto above = s.isClear(base.value(), {10, 10, 1}, {90, 50, 1}, flat10());
  CAM_ASSERT(above.ok());
  CAM_EXPECT(above.value());
  auto through = s.isClear(base.value(), {10, 10, -1}, {90, 50, -1}, flat10());
  CAM_ASSERT(through.ok());
  CAM_EXPECT(!through.value());
  // After cutting a slot at z = -1 the same move is clear.
  auto cut = s.remove(base.value(), line({0, 30, -1}, {100, 30, -1}), flat10());
  CAM_ASSERT(cut.ok());
  auto inSlot = s.isClear(cut.value().snapshot, {10, 30, -1}, {90, 30, -1}, flat10());
  CAM_ASSERT(inSlot.ok());
  CAM_EXPECT(inSlot.value());
}

// Regression (found by the V9 fault set, F18): a column cut down to the stock bottom holds no
// material, so a rapid back down inside a through hole, below the stock bottom, is not a rapid
// into stock. Leaving the hole sideways into intact stock still is.
CAM_TEST(HeightMapStock, ThroughHoleIsEmpty) {
  HeightMapStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto drilled = s.remove(base.value(), line({50, 30, 1}, {50, 30, -25}), flat10());
  CAM_ASSERT(drilled.ok());
  CAM_EXPECT(drilled.value().issues.empty());
  const SnapshotId hole = drilled.value().snapshot;
  CAM_EXPECT_NEAR(top(s, hole, {50, 30}), -20.0, 1e-12);

  auto down = s.remove(hole, line({50, 30, 5}, {50, 30, -22}, MoveType::kRapid), flat10());
  CAM_ASSERT(down.ok());
  CAM_EXPECT(down.value().issues.empty());
  auto clear = s.isClear(hole, {50, 30, 5}, {50, 30, -22}, flat10());
  CAM_ASSERT(clear.ok());
  CAM_EXPECT(clear.value());

  auto sideways = s.remove(hole, line({50, 30, -15}, {70, 30, -15}, MoveType::kRapid), flat10());
  CAM_ASSERT(sideways.ok());
  bool rapid = false;
  for (const auto& i : sideways.value().issues) rapid = rapid || i.kind == StockIssue::Kind::kRapidIntoStock;
  CAM_EXPECT(rapid);
  auto blocked = s.isClear(hole, {50, 30, -15}, {70, 30, -15}, flat10());
  CAM_ASSERT(blocked.ok());
  CAM_EXPECT(!blocked.value());
}

CAM_TEST(HeightMapStock, ArcsAndHelix) {
  HeightMapStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  // Helix two turns down to z=-5 around (50,30), radius 4, with a 10 mm tool: bores a 18 mm hole.
  Toolpath tp;
  tp.start = {54, 30, 1};
  tp.moves.push_back(ArcMove{{54, 30, -5}, {50, 30, 0}, Plane::kXY, true, 1, 800, MoveType::kRamp});
  tp.moves.push_back(ArcMove{{54, 30, -5}, {50, 30, 0}, Plane::kXY, true, 0, 1200, MoveType::kCutting});
  auto r = s.remove(base.value(), tp, flat10());
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {50, 30}), -5.0, 1e-9);   // center reached by the tool
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {58, 30}), -5.0, 1e-9);   // r = 8 < 9 (4 + 5)
  CAM_EXPECT_NEAR(top(s, r.value().snapshot, {60, 30}), 0.0, 1e-12);   // r = 10 > 9
  Toolpath xz;
  xz.start = {10, 10, 0};
  xz.moves.push_back(ArcMove{{20, 10, 0}, {15, 10, 0}, Plane::kXZ, true, 0, 100, MoveType::kCutting});
  auto bad = s.remove(base.value(), xz, flat10());
  CAM_EXPECT(!bad.ok() && bad.error().code == ErrorCode::kUnsupported);
}

CAM_TEST(HeightMapStock, Errors) {
  HeightMapStock s(0.5);
  CAM_EXPECT(!s.createBox(Box3{{0, 0, 0}, {10, 10, 0}}).ok());   // zero height
  auto base = s.createBox(Box3{{0, 0, -5}, {10, 10, 0}});
  CAM_ASSERT(base.ok());
  CAM_EXPECT(!s.topAt(base.value(), {50, 50}).ok());              // outside the stock
  CAM_EXPECT(!s.materialAtZ(base.value(), -1).ok());              // not implemented yet
}

CAM_TEST(HeightMapStock, ReleaseAndGridView) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -5}, {10, 10, 0}});
  CAM_ASSERT(base.ok());
  auto cut = s.remove(base.value(), line({2, 5, -1}, {8, 5, -1}), flat10());
  CAM_ASSERT(cut.ok());
  auto view = s.snapshotGrid(cut.value().snapshot);
  CAM_ASSERT(view.ok());
  CAM_EXPECT(view.value()->nx == 20 && view.value()->ny == 20);
  for (int j = 0; j < 20; ++j)
    for (int i = 0; i < 20; ++i)
      CAM_EXPECT(view.value()->at(i, j) == top(s, cut.value().snapshot, view.value()->center(i, j)));
  CAM_EXPECT(s.release(base.value()).ok());
  CAM_EXPECT(!s.topAt(base.value(), {5, 5}).ok());             // gone
  CAM_EXPECT(!s.release(base.value()).ok());                   // twice: kNotFound
  CAM_EXPECT(top(s, cut.value().snapshot, {5, 5}) == -1.0);    // the other snapshot is intact
  CAM_EXPECT(s.remove(cut.value().snapshot, line({5, 1, -2}, {5, 9, -2}), flat10()).ok());
}

// Segments above the stock top skip the cell walk (holder cylinder and cutter); at and just
// below the top the walk still runs and reports.
CAM_TEST(HeightMapStock, SegmentsAboveTheTopChangeNothing) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -5}, {40, 40, 0}});
  CAM_ASSERT(base.ok());
  ToolAssembly t = flat10();
  t.stickOut = 20;
  t.holder.profile = {{15, 0}, {15, 30}};
  // Tip at Z-20 + stickOut 20: the holder bottom sits exactly on the top. No holder issue.
  auto atTop = s.remove(base.value(), line({20, 5, -20}, {20, 35, -20}), t);
  CAM_ASSERT(atTop.ok());
  bool holder = false;
  for (const auto& is : atTop.value().issues) holder = holder || is.kind == StockIssue::Kind::kHolderCollision;
  CAM_EXPECT(!holder);
  // 1 um lower: the holder enters the material and is reported.
  auto below = s.remove(base.value(), line({20, 5, -20.001}, {20, 35, -20.001}), t);
  CAM_ASSERT(below.ok());
  holder = false;
  for (const auto& is : below.value().issues) holder = holder || is.kind == StockIssue::Kind::kHolderCollision;
  CAM_EXPECT(holder);
  // A rapid with the tip exactly on the top removes nothing and reports nothing.
  auto rapid = s.remove(base.value(), line({0, 0, 0}, {40, 40, 0}, MoveType::kRapid), t);
  CAM_ASSERT(rapid.ok());
  CAM_EXPECT(rapid.value().issues.empty());
  CAM_EXPECT(top(s, rapid.value().snapshot, {20, 20}) == 0.0);
}

// remove() skips a cell when lowestHeightBound() reaches the cell's height; that is exact only
// if lowestHeight() never comes out below the bound. Checked on many seeded random segments and
// cells for every cutter shape (including cones with a tip angle above 180 degrees, where the
// profile falls with the radius), with cells over the whole footprint and just outside it.
CAM_TEST(HeightMapStock, SkipBoundNeverExceedsTheLowestHeight) {
  std::uint64_t state = 0x9E3779B97F4A7C15ull;
  auto uniform = [&state](double lo, double hi) {  // xorshift64*, deterministic
    state ^= state >> 12;
    state ^= state << 25;
    state ^= state >> 27;
    const double u = static_cast<double>((state * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
    return lo + (hi - lo) * u;
  };
  std::vector<Cutter> cutters;
  auto add = [&cutters](CutterShape shape, double d, double r, double tipD, double angle) {
    Cutter c;
    c.shape = shape;
    c.diameter = d;
    c.cornerRadius = r;
    c.tipDiameter = tipD;
    c.tipAngle = angle;
    cutters.push_back(c);
  };
  add(CutterShape::kFlat, 10, 0, 0, 0);
  add(CutterShape::kBall, 6.35, 0, 0, 0);
  add(CutterShape::kBall, 0.5, 0, 0, 0);
  add(CutterShape::kBull, 12, 2, 0, 0);
  add(CutterShape::kDrill, 5.1, 0, 0, 118.0 * kPi / 180.0);
  add(CutterShape::kSpotDrill, 12.7, 0, 0, kPi / 2);
  add(CutterShape::kChamfer, 10, 0, 2, kPi / 2);
  add(CutterShape::kChamfer, 10, 0, 0, 200.0 * kPi / 180.0);  // falling profile
  long long checked = 0, skippable = 0;
  for (const Cutter& c : cutters) {
    const double R = 0.5 * c.diameter;
    for (int n = 0; n < 20000; ++n) {
      const Vec3 a{uniform(-50, 50), uniform(-50, 50), uniform(-20, 5)};
      // Long, short, sub-micron and vertical moves.
      const double len = n % 4 == 0 ? uniform(0, 30) : n % 4 == 1 ? uniform(0, 0.1) : n % 4 == 2 ? uniform(0, 1e-6) : 0.0;
      const double dir = uniform(0, 2 * kPi);
      const Vec3 b{a.x + len * std::cos(dir), a.y + len * std::sin(dir), a.z + uniform(-3, 3)};
      const double t = uniform(-0.2, 1.2);
      const double ang = uniform(0, 2 * kPi), rad = uniform(0, 1.05 * R);
      const Vec2 p{a.x + (b.x - a.x) * t + rad * std::cos(ang), a.y + (b.y - a.y) * t + rad * std::sin(ang)};
      const double low = stock::detail::lowestHeight(a, b, p, c);
      const double bound = stock::detail::lowestHeightBound(a, b, p, c);
      ++checked;
      if (std::isinf(low)) continue;  // not covered: remove() changes nothing either way
      ++skippable;
      if (!(low >= bound - 1e-12)) {
        std::printf("  shape %d: lowest %.17g below bound %.17g\n", static_cast<int>(c.shape), low, bound);
        CAM_EXPECT(low >= bound - 1e-12);
        return;
      }
    }
  }
  std::printf("  %lld cases, %lld covered cells\n", checked, skippable);
  CAM_EXPECT(skippable > 10000);
}

// The skip leaves remove() as it was: a dense ball finish over a dome (tiny steps, rows
// overlapping, the case the skip speeds up) gives the heights of a cell-by-cell reference that
// applies lowestHeight() to every cell under every segment.
CAM_TEST(HeightMapStock, SkipKeepsDenseBallFinishHeights) {
  HeightMapStock s(0.25);
  const Box3 box{{0, 0, -10}, {20, 12, 0}};
  auto base = s.createBox(box);
  CAM_ASSERT(base.ok());
  ToolAssembly t = ball10();
  t.cutter.diameter = 6.35;
  Toolpath tp;
  auto dome = [](double x, double y) { return -6.0 + 3.0 * (1 - (x - 10) * (x - 10) / 100) * (1 - (y - 6) * (y - 6) / 36); };
  tp.start = {0, 0, dome(0, 0)};
  bool forward = true;
  for (double y = 0; y <= 12 + 1e-9; y += 0.6) {
    for (int k = 0; k <= 400; ++k) {
      const double x = forward ? 0.05 * k : 20 - 0.05 * k;
      tp.moves.push_back(LinearMove{{x, y, dome(x, y)}, 1000.0, MoveType::kCutting});
    }
    forward = !forward;
  }
  auto cut = s.remove(base.value(), tp, t);
  CAM_ASSERT(cut.ok());
  auto view = s.snapshotGrid(cut.value().snapshot);
  CAM_ASSERT(view.ok());
  HeightMapStock::Grid ref = *view.value();
  std::fill(ref.h.begin(), ref.h.end(), box.max.z);
  Vec3 at = tp.start;
  for (const auto& m : tp.moves) {
    const Vec3 to = std::get<LinearMove>(m).to;
    for (int j = 0; j < ref.ny; ++j)
      for (int i = 0; i < ref.nx; ++i) {
        if (ref.empty(i, j)) continue;
        const double low = stock::detail::lowestHeight(at, to, ref.center(i, j), t.cutter);
        if (low < ref.at(i, j) - 1e-9) ref.at(i, j) = std::max(ref.bottom, low);
      }
    at = to;
  }
  long long differ = 0;
  for (std::size_t k = 0; k < ref.h.size(); ++k) differ += ref.h[k] != view.value()->h[k];
  CAM_EXPECT(differ == 0);
}

int main(int argc, char** argv) {
  conformance::registerStockModelSuite("heightmap", [] { return std::make_unique<HeightMapStock>(0.5); });
  return testing::runAllTests(argc, argv);
}
