// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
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

// ----- Arc chords are conservative (card V20 prerequisite) -----------------------------------

// A flat 10 mm tool around a full circle of radius 10 at z = -2: the real tool cuts exactly the
// ring 5 <= distance <= 15 from the centre. No cell centre nearer than 5 may be cut. Before the
// fix the chords (error up to resolution / 4 = 0.0625 mm) reached up to 0.0625 mm inside.
CAM_TEST(HeightMapStock, ArcChordsNeverCutInsideTheRealTool) {
  for (double res : {0.25, 0.5, 0.1}) {
    HeightMapStock s(res);
    auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
    CAM_ASSERT(base.ok());
    const Vec2 c{50.03, 30.07};  // off the grid's symmetry
    Toolpath tp;
    tp.start = {c.x + 10, c.y, -2};
    tp.moves.push_back(ArcMove{{c.x + 10, c.y, -2}, {c.x, c.y, -2}, Plane::kXY, true, 0, 1000, MoveType::kCutting});
    auto r = s.remove(base.value(), tp, flat10());
    CAM_ASSERT(r.ok());
    auto g = s.snapshotGrid(r.value().snapshot);
    CAM_ASSERT(g.ok());
    long long inner = 0, outer = 0, ring = 0, ringCut = 0;
    const double sag = res / 4.0 + 1e-9;  // the chord error bound; dev = r D^2 / 8 is about twice it
    for (int j = 0; j < g.value()->ny; ++j)
      for (int i = 0; i < g.value()->nx; ++i) {
        const double d = norm(g.value()->center(i, j) - c), h = g.value()->at(i, j);
        if (d < 5.0 - 1e-12 || d > 15.0 + 1e-12) {
          (d < 5 ? inner : outer) += 1;
          CAM_EXPECT(h == 0.0);  // outside the real tool: never cut
        } else if (d > 5.0 + 3 * sag && d < 15.0 - 3 * sag) {
          ++ring;
          ringCut += h == -2.0;  // well inside the ring: cut (fidelity, not safety)
        }
      }
    CAM_EXPECT(inner > 200 && outer > 1000);
    CAM_EXPECT(ring > 1000 && ringCut == ring);
  }
}

namespace {
std::uint64_t gState = 0x2545F4914F6CDD1Dull;
double uniformArc(double lo, double hi) {  // xorshift64*, deterministic
  gState ^= gState >> 12;
  gState ^= gState << 25;
  gState ^= gState >> 27;
  const double u = static_cast<double>((gState * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
  return lo + (hi - lo) * u;
}

// Exact lowest height the real tool reaches over p while its tip runs along the arc
// centre c, start angle a0, signed sweep th (radians), radius r, z from z0 to z1 linear in the
// angle. +inf if the tool never covers p. Flat tools: any helix. Profiled tools: only z0 == z1,
// where the lowest point is at the least distance from p to the arc (the profile rises with d).
double exactArcLowest(Vec2 c, double r, double a0, double th, double z0, double z1, Vec2 p, const Cutter& cut) {
  const double R = 0.5 * cut.diameter;
  const Vec2 w = p - c;
  const double rho = norm(w), phi = std::atan2(w.y, w.x);
  auto ptAt = [&](double u) { return c + Vec2{r * std::cos(a0 + th * u), r * std::sin(a0 + th * u)}; };
  auto distAt = [&](double u) { return norm(ptAt(u) - p); };
  auto zAt = [&](double u) { return z0 + (z1 - z0) * u; };
  // Candidate parameters: ends, the closest and the farthest angle, and where distance = R.
  std::vector<double> us{0.0, 1.0};
  std::vector<double> angles{phi, phi + kPi};
  if (rho > 1e-12) {
    const double k = (rho * rho + r * r - R * R) / (2 * rho * r);
    if (k > -1 && k < 1) {
      angles.push_back(phi + std::acos(k));
      angles.push_back(phi - std::acos(k));
    }
  }
  for (double ang : angles)
    for (int turn = -6; turn <= 6; ++turn) {
      const double u = (ang + kTwoPi * turn - a0) / th;
      if (u > 0 && u < 1) us.push_back(u);
    }
  const bool flat = cut.shape == CutterShape::kFlat;
  double best = std::numeric_limits<double>::infinity();
  for (double u : us) {
    const double d = distAt(u);
    if (d > R + 1e-9) continue;
    double off = 0.0;
    if (!flat) {
      const double dd = std::min(d, R);
      if (cut.shape == CutterShape::kBall) off = R - std::sqrt(std::max(0.0, R * R - dd * dd));
      else {
        const double rr = cut.cornerRadius, f = R - rr;
        off = dd <= f ? 0.0 : rr - std::sqrt(std::max(0.0, rr * rr - (dd - f) * (dd - f)));
      }
    }
    best = std::min(best, zAt(u) + off);
  }
  return best;
}
}  // namespace

// Property: over random arcs (both directions, helices for flat tools, multi-turn, radii from
// below the resolution to 40 mm) and flat / ball / bull tools, no cell ends below the height the
// real swept tool reaches over its centre (computed in closed form above).
CAM_TEST(HeightMapStock, ArcRemovalNeverDeeperThanTheAnalyticSweptTool) {
  long long cells = 0, cut = 0;
  for (int n = 0; n < 300; ++n) {
    const double res = n % 3 == 0 ? 0.5 : n % 3 == 1 ? 0.25 : 0.2;
    HeightMapStock s(res);
    auto base = s.createBox(Box3{{0, 0, -20}, {60, 60, 0}});
    CAM_ASSERT(base.ok());
    Cutter cutter;
    const int shape = n % 3;
    cutter.shape = shape == 0 ? CutterShape::kFlat : shape == 1 ? CutterShape::kBall : CutterShape::kBull;
    cutter.diameter = uniformArc(1.0, 16.0);
    cutter.cornerRadius = 0.25 * cutter.diameter;
    ToolAssembly tool = flat10();
    tool.cutter = cutter;
    tool.stickOut = 100;  // holder far above
    const Vec2 c{uniformArc(20, 40), uniformArc(20, 40)};
    const double r = n % 10 == 0 ? uniformArc(0.05, 0.6) : uniformArc(0.6, 18);
    const double a0 = uniformArc(-kPi, kPi);
    const bool ccw = n % 2 == 0;
    const int turns = n % 7 == 0 ? 1 : 0;
    double th = uniformArc(0.05, 2 * kPi - 0.05);
    const double z0 = -uniformArc(0.5, 6);
    const double z1 = shape == 0 ? -uniformArc(0.5, 6) : z0;
    Toolpath tp;
    tp.start = {c.x + r * std::cos(a0), c.y + r * std::sin(a0), z0};
    const double a1 = a0 + (ccw ? th : -th);
    tp.moves.push_back(ArcMove{{c.x + r * std::cos(a1), c.y + r * std::sin(a1), z1}, {c.x, c.y, 0}, Plane::kXY, ccw,
                               turns, 1000, MoveType::kCutting});
    const double sweepAll = (ccw ? 1.0 : -1.0) * (th + kTwoPi * turns);
    auto rr = s.remove(base.value(), tp, tool);
    CAM_ASSERT(rr.ok());
    auto g = s.snapshotGrid(rr.value().snapshot);
    CAM_ASSERT(g.ok());
    for (int j = 0; j < g.value()->ny; ++j)
      for (int i = 0; i < g.value()->nx; ++i) {
        const double h = g.value()->at(i, j);
        if (h == 0.0) continue;  // untouched cells are trivially conservative
        ++cut;
        const double ref = std::min(0.0, exactArcLowest(c, r, a0, sweepAll, z0, z1, g.value()->center(i, j), cutter));
        ++cells;
        if (!(h >= ref - 1e-9)) {
          std::printf("  case %d cell (%d,%d): cut to %.12g, real tool reaches only %.12g\n", n, i, j, h, ref);
          CAM_EXPECT(h >= ref - 1e-9);
          return;
        }
      }
  }
  std::printf("  %lld cut cells checked\n", cells);
  CAM_EXPECT(cut > 100000);
}

// The real tool stands exactly at an arc's end point, so a rapid retract from there meets no
// material: the full tool is cut at every chord vertex besides the inner tool along the chord
// (posted_program_check's contour fixture found this).
CAM_TEST(HeightMapStock, RetractFromTheEndOfAnArcIsClean) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{-20, -20, -20}, {120, 80, 0}});
  CAM_ASSERT(base.ok());
  Toolpath tp;
  tp.start = {-5, 0, -2};
  tp.moves.push_back(ArcMove{{-10, 5, -2}, {-10, 0, 0}, Plane::kXY, true, 0, 1200, MoveType::kCutting});
  tp.moves.push_back(LinearMove{{-10, 5, 25}, 0.0, MoveType::kRapid});
  auto r = s.remove(base.value(), tp, flat10());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  // Without the end points the inner tool (r 5 - dev) would have left the cells between
  // 5 - dev and 5 from (-10, 5) standing, and the retract would be a rapid into stock.
}

// removeWithin: deviations widen the checks and narrow the cut; zero deviations change nothing.
CAM_TEST(HeightMapStock, RemoveWithinDeviation) {
  HeightMapStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 30.25, 0}});  // last row of centres: y = 30.125
  CAM_ASSERT(base.ok());
  ToolAssembly t = flat10();
  t.stickOut = 40;
  // A rapid along y = 30.125 + 5.05 at z = -1, beside the stock, just misses the last row.
  const Toolpath near = line({10, 35.175, -1}, {90, 35.175, -1}, MoveType::kRapid);
  auto plain = s.remove(base.value(), near, t);
  CAM_ASSERT(plain.ok());
  CAM_EXPECT(plain.value().issues.empty());
  // Within 0.1 mm of that line the real tool may reach them: reported as a rapid into stock.
  auto dev = s.removeWithin(base.value(), near, t, {{0.1, 0.0}});
  CAM_ASSERT(dev.ok());
  CAM_EXPECT(dev.value().issues.size() == 1 && dev.value().issues[0].kind == StockIssue::Kind::kRapidIntoStock);
  CAM_EXPECT(top(s, dev.value().snapshot, {50, 30.125}) == 0.0);   // but nothing is removed there
  // A cut 4.95 mm away: plain removes the row, a 0.1 mm deviation does not (inner radius 4.9).
  const Toolpath inside = line({10, 35.075, -1}, {90, 35.075, -1});
  auto a = s.remove(base.value(), inside, t);
  auto b = s.removeWithin(base.value(), inside, t, {{0.1, 0.0}});
  CAM_ASSERT(a.ok() && b.ok());
  CAM_EXPECT(top(s, a.value().snapshot, {50, 30.125}) == -1.0);
  CAM_EXPECT(top(s, b.value().snapshot, {50, 30.125}) == 0.0);
  // Vertical deviation: the cut is raised by it.
  auto v = s.removeWithin(base.value(), inside, t, {{0.0, 0.3}});
  CAM_ASSERT(v.ok());
  CAM_EXPECT_NEAR(top(s, v.value().snapshot, {50, 30.125}), -0.7, 1e-12);
  // Holder: radius 20 (flat10 holder), 40 above the tip. A pass 0.05 mm too high for the holder
  // to touch the top is clear; lowered by a 0.1 mm vertical deviation it is reported.
  const Toolpath high = line({10, 30, -39.95}, {11, 30, -39.95});
  auto h0 = s.removeWithin(base.value(), high, t, {{0.0, 0.0}});
  auto h1 = s.removeWithin(base.value(), high, t, {{0.0, 0.1}});
  CAM_ASSERT(h0.ok() && h1.ok());
  bool holder0 = false, holder1 = false;
  for (const auto& is : h0.value().issues) holder0 = holder0 || is.kind == StockIssue::Kind::kHolderCollision;
  for (const auto& is : h1.value().issues) holder1 = holder1 || is.kind == StockIssue::Kind::kHolderCollision;
  CAM_EXPECT(!holder0 && holder1);
  // Errors: wrong count, negative or NaN.
  CAM_EXPECT(!s.removeWithin(base.value(), near, t, {}).ok());
  CAM_EXPECT(!s.removeWithin(base.value(), near, t, {{-0.1, 0.0}}).ok());
  CAM_EXPECT(!s.removeWithin(base.value(), near, t, {{std::nan(""), 0.0}}).ok());
}

CAM_TEST(HeightMapStock, ZeroDeviationIsBitIdenticalToRemove) {
  HeightMapStock s(0.25);
  auto base = s.createBox(Box3{{0, 0, -10}, {40, 30, 0}});
  CAM_ASSERT(base.ok());
  ToolAssembly t = ball10();
  t.cutter.diameter = 6;
  t.stickOut = 8;
  Toolpath tp;
  tp.start = {2, 2, 1};
  std::vector<HeightMapStock::Deviation> zero;
  for (int k = 0; k < 200; ++k) {
    tp.moves.push_back(LinearMove{{2 + 0.17 * k, 2 + 13 * std::fabs(std::sin(0.1 * k)), -3 + std::cos(0.07 * k)},
                                  1000.0, k % 17 == 0 ? MoveType::kRapid : MoveType::kCutting});
    zero.push_back({});
  }
  auto a = s.remove(base.value(), tp, t);
  auto b = s.removeWithin(base.value(), tp, t, zero);
  CAM_ASSERT(a.ok() && b.ok());
  CAM_EXPECT(s.snapshotGrid(a.value().snapshot).value()->h == s.snapshotGrid(b.value().snapshot).value()->h);
  CAM_EXPECT(a.value().issues.size() == b.value().issues.size());
  for (std::size_t k = 0; k < a.value().issues.size() && k < b.value().issues.size(); ++k)
    CAM_EXPECT(a.value().issues[k].kind == b.value().issues[k].kind &&
               a.value().issues[k].moveIndex == b.value().issues[k].moveIndex);
}

// The inner / outer tools bound the real tool at every position within the deviation
// (property, all profiles of the skip-bound test): for random p, segment and offset q of the
// real axis (|q| <= dev), outer <= real <= inner, where "real" is lowestHeight() of the shifted
// segment (sampled: the real sweep goes no higher than it). Also the skip bound stays below
// the inner value.
CAM_TEST(HeightMapStock, InnerAndOuterToolsBoundEveryShiftedTool) {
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
  add(CutterShape::kBull, 12, 2, 0, 0);
  add(CutterShape::kDrill, 5.1, 0, 0, 118.0 * kPi / 180.0);
  add(CutterShape::kChamfer, 10, 0, 0, 200.0 * kPi / 180.0);  // falling profile
  long long checked = 0;
  for (const Cutter& c : cutters) {
    const double R = 0.5 * c.diameter;
    for (int n = 0; n < 20000; ++n) {
      // A point move (the vertical plunge): the sampled heights are then exact at every
      // position, so the inequalities hold without sampling slack.
      const Vec3 a{uniformArc(-5, 5), uniformArc(-5, 5), uniformArc(-5, 0)};
      const Vec3 b{a.x, a.y, a.z + uniformArc(-2, 2)};
      const double dev = uniformArc(0, 0.3 * R);
      const double qa = uniformArc(0, 2 * kPi), qr = uniformArc(0, dev);
      const Vec3 q{qr * std::cos(qa), qr * std::sin(qa), 0};
      const double pa = uniformArc(0, 2 * kPi), pr = uniformArc(0, 1.3 * R);
      const Vec2 p{a.x + pr * std::cos(pa), a.y + pr * std::sin(pa)};
      const double real = stock::detail::lowestHeight(a + q, b + q, p, c);
      const double inner = stock::detail::lowestHeight(a, b, p, c, dev, false);
      const double outer = stock::detail::lowestHeight(a, b, p, c, dev, true);
      const double bound = stock::detail::lowestHeightBound(a, b, p, c);
      ++checked;
      if (!(outer <= real + 1e-9) || !(real <= inner + 1e-9) || !(bound <= inner + 1e-12)) {
        std::printf("  shape %d: outer %.17g real %.17g inner %.17g bound %.17g\n", static_cast<int>(c.shape), outer,
                    real, inner, bound);
        CAM_EXPECT(false);
        return;
      }
    }
  }
  CAM_EXPECT(checked == 100000);
}

// ----- Known limit: material between cell centres (docs/hsim/stock-resolution.md) --------------
// These pin today's documented behaviour. They are not wanted behaviour: they show what the
// height map cannot see. When a fix lands (stock-resolution.md, "Proposal"), they must flip.

// A rib 0.4 mm wide left between two slots, at a 0.5 mm cell, between two cell centres: both
// centres are cut, the rib is not in the height map at all, and a tool driven down through it
// is "clear".
CAM_TEST(HeightMapStock, KnownLimitRibNarrowerThanACellVanishes) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {20, 20, 0}});  // centres at x = 0.25, 0.75, ...
  CAM_ASSERT(base.ok());
  ToolAssembly t = flat10();  // R = 5
  Toolpath tp;
  tp.start = {10.3 - 5, 0, -10};                                 // left slot: x < 10.3
  tp.moves.push_back(LinearMove{{10.3 - 5, 20, -10}, 1000, MoveType::kCutting});
  tp.moves.push_back(LinearMove{{10.7 + 5, 20, -10}, 1000, MoveType::kCutting});  // across the far edge
  tp.moves.push_back(LinearMove{{10.7 + 5, 0, -10}, 1000, MoveType::kCutting});   // right slot: x > 10.7
  // (the move across at y = 20 also cuts the rib near y = 20; the rib x 10.3..10.7 stands for
  // y < 15)
  auto r = s.remove(base.value(), tp, t);
  CAM_ASSERT(r.ok());
  // Real material: the rib x in [10.3, 10.7], y < 15, up to z = 0. The height map says -10.
  CAM_EXPECT(top(s, r.value().snapshot, {10.25, 5}) == -10.0);
  CAM_EXPECT(top(s, r.value().snapshot, {10.75, 5}) == -10.0);
  // A 0.2 mm tool plunged at x = 10.5 into the rib's middle (real contact, 10 mm deep) is
  // "clear": its footprint holds no cell centre at all ...
  ToolAssembly pin = flat10();
  pin.cutter.diameter = 0.2;
  auto c1 = s.isClear(r.value().snapshot, {10.5, 5, 1}, {10.5, 5, -9}, pin);
  CAM_ASSERT(c1.ok());
  CAM_EXPECT(c1.value());
  // ... and so is a 10 mm tool moving across the rib at z = -5 below its top, because the
  // centres it covers were all cut to -10.
  auto c2 = s.isClear(r.value().snapshot, {5.5, 5, -5}, {15.5, 5, -5}, t);
  CAM_ASSERT(c2.ok());
  CAM_EXPECT(c2.value());
}

// The corner of a cell whose centre was cut: a slot whose wall is 0.2 mm past the centres of
// one column (cell 0.5) leaves 0.05 mm of each of those cells uncut... and the wall moves the
// other way when the wall lies just short of the centres: the cell keeps its full height over
// its whole square. The represented wall is up to half a cell from the real one, either way.
CAM_TEST(HeightMapStock, KnownLimitWallIsKnownToHalfACell) {
  HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {20, 20, 0}});
  CAM_ASSERT(base.ok());
  ToolAssembly t = flat10();
  // Slot wall at x = 10.26 (just past the centre 10.25 of column i = 20, square 10..10.5).
  auto r = s.remove(base.value(), line({10.26 - 5, -6, -4}, {10.26 - 5, 26, -4}), t);
  CAM_ASSERT(r.ok());
  // Column 20 is cut over its whole square 10..10.5 although x in [10.26, 10.5] still stands:
  // 0.24 mm of real wall (just under half a cell) is missing from the map.
  CAM_EXPECT(top(s, r.value().snapshot, {10.4, 5}) == -4.0);
  CAM_EXPECT(top(s, r.value().snapshot, {10.6, 5}) == 0.0);
}

int main(int argc, char** argv) {
  conformance::registerStockModelSuite("heightmap", [] { return std::make_unique<HeightMapStock>(0.5); });
  return testing::runAllTests(argc, argv);
}
