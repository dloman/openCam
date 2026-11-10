// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for the Clipper2 Region2DOps adapter: the port conformance suite plus cases the fake
// cannot express (self-intersecting input, near-coincident edges, many islands, joins).
#include <cmath>
#include <memory>

#include "engine/adapters/clipper2/clipper2_region2d_ops.h"
#include "engine/conformance/region2d_ops_conformance.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using adapters::Clipper2Region2DOps;

namespace {

Region2D single(Loop2D l) { return Region2D{{std::move(l)}}; }

Loop2D polygon(std::initializer_list<Vec2> pts) {
  Loop2D l;
  const std::vector<Vec2> v(pts);
  for (size_t i = 0; i < v.size(); ++i) l.segs.push_back(LineSeg2{v[i], v[(i + 1) % v.size()]});
  return l;
}

int countOrientation(const Region2D& r, bool ccw) {
  int n = 0;
  for (const auto& l : r.loops) n += isCounterClockwise(l) == ccw ? 1 : 0;
  return n;
}

bool allClosed(const Region2D& r) {
  for (const auto& l : r.loops)
    if (!isClosed(l)) return false;
  return true;
}

// Largest deviation of output vertices and edge midpoints from a circle of radius r at c.
double maxCircleDeviation(const Region2D& r, Vec2 c, double radius) {
  double worst = 0.0;
  for (const auto& l : r.loops)
    for (const auto& s : l.segs) {
      worst = std::max(worst, std::fabs(distance(startPoint(s), c) - radius));
      worst = std::max(worst, std::fabs(distance(pointAt(s, 0.5), c) - radius));
    }
  return worst;
}

}  // namespace

CAM_TEST(Clipper2Region2DOps, Capabilities) {
  Clipper2Region2DOps ops;
  CAM_EXPECT(!ops.capabilities().preservesArcs);
  CAM_EXPECT(ops.capabilities().generalInputs);
  CAM_EXPECT(ops.tolerance() == Clipper2Region2DOps::kMinTolerance);
  CAM_EXPECT(Clipper2Region2DOps(1e-6).tolerance() == Clipper2Region2DOps::kMinTolerance);
  CAM_EXPECT(Clipper2Region2DOps(0.01).tolerance() == 0.01);
}

CAM_TEST(Clipper2Region2DOps, GrowCircleStaysWithinTolerance) {
  for (double tol : {1e-3, 1e-2}) {
    Clipper2Region2DOps ops(tol);
    for (double d : {0.0, 2.0, -2.0}) {
      auto r = ops.offset(single(makeCircle({3, -4}, 5)), d, JoinType::kRound);
      CAM_ASSERT(r.ok());
      CAM_EXPECT(r.value().loops.size() == 1);
      CAM_EXPECT(allClosed(r.value()));
      CAM_EXPECT(maxCircleDeviation(r.value(), {3, -4}, 5 + d) <= tol);
    }
  }
}

CAM_TEST(Clipper2Region2DOps, RoundedRectangleGrowsExactly) {
  Clipper2Region2DOps ops;
  // A rounded rectangle offset by d is a rounded rectangle with radius r + d.
  auto r = ops.offset(single(makeRoundedRectangle({0, 0}, {40, 20}, 3)), 2.0, JoinType::kRound);
  CAM_ASSERT(r.ok());
  const double expected = 44.0 * 24.0 - (4.0 - kPi) * 25.0;
  CAM_EXPECT_NEAR(area(r.value()), expected, ops.tolerance() * 136 * 2);
}

CAM_TEST(Clipper2Region2DOps, MiterJoinKeepsSharpCorners) {
  Clipper2Region2DOps ops;
  auto r = ops.offset(single(makeRectangle({0, 0}, {40, 20})), 3.0, JoinType::kMiter);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(area(r.value()), 46.0 * 26.0, 1e-6);
  CAM_EXPECT(r.value().loops.size() == 1 && r.value().loops[0].segs.size() == 4);
}

CAM_TEST(Clipper2Region2DOps, SquareJoinCutsAtOffsetDistance) {
  Clipper2Region2DOps ops;
  const double d = 3.0;
  auto r = ops.offset(single(makeRectangle({0, 0}, {40, 20})), d, JoinType::kSquare);
  CAM_ASSERT(r.ok());
  // Each 90 degree corner loses a right isosceles triangle of height h = d * (sqrt2 - 1) and
  // base 2h, i.e. area h * h.
  const double cut = d * (std::sqrt(2.0) - 1.0);
  CAM_EXPECT_NEAR(area(r.value()), 46.0 * 26.0 - 4.0 * cut * cut, 1e-3);
  CAM_EXPECT(r.value().loops[0].segs.size() == 8);
}

CAM_TEST(Clipper2Region2DOps, SelfIntersectingBowtieKeepsPositiveLobe) {
  Clipper2Region2DOps ops;
  // Figure eight crossing at (5, 5): left lobe is CCW (+25), right lobe CW (-25).
  const Region2D bowtie = single(polygon({{0, 0}, {10, 10}, {10, 0}, {0, 10}}));
  auto u = ops.unite(bowtie, Region2D{});
  CAM_ASSERT(u.ok());
  CAM_EXPECT(u.value().loops.size() == 1);
  CAM_EXPECT_NEAR(area(u.value()), 25.0, 1e-6);
  CAM_EXPECT(bounds(u.value()).max.x <= 5.0 + 1e-6);
  auto o = ops.offset(bowtie, -0.5, JoinType::kMiter);
  CAM_ASSERT(o.ok());
  CAM_EXPECT(o.value().loops.size() == 1);
  CAM_EXPECT(area(o.value()) > 0.0 && area(o.value()) < 25.0);
}

CAM_TEST(Clipper2Region2DOps, SelfOverlappingOutersUnite) {
  Clipper2Region2DOps ops;
  Region2D two;
  two.loops.push_back(makeRectangle({0, 0}, {10, 10}));
  two.loops.push_back(makeRectangle({5, 0}, {15, 10}));
  auto r = ops.offset(two, 0.0, JoinType::kRound);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().loops.size() == 1);
  CAM_EXPECT_NEAR(area(r.value()), 150.0, 1e-6);
}

CAM_TEST(Clipper2Region2DOps, NearCoincidentEdgesMergeWithoutSlivers) {
  Clipper2Region2DOps ops;
  // Gap well below the integer grid: the rectangles touch and merge into one loop.
  auto merged = ops.unite(single(makeRectangle({0, 0}, {10, 10})),
                          single(makeRectangle({10 + 1e-7, 0}, {20, 10 + 1e-7})));
  CAM_ASSERT(merged.ok());
  CAM_EXPECT(merged.value().loops.size() == 1);
  CAM_EXPECT_NEAR(area(merged.value()), 200.0, 1e-3);
  // Gap above tolerance: two loops survive.
  auto apart = ops.unite(single(makeRectangle({0, 0}, {10, 10})),
                         single(makeRectangle({10.005, 0}, {20, 10})));
  CAM_ASSERT(apart.ok());
  CAM_EXPECT(apart.value().loops.size() == 2);
  // Subtracting a cutter whose edges lie a hair outside the plate edges leaves no sliver.
  auto cut = ops.subtract(single(makeRectangle({0, 0}, {10, 10})),
                          single(makeRectangle({-1e-7, 5}, {10 + 1e-7, 10 + 1e-7})));
  CAM_ASSERT(cut.ok());
  CAM_EXPECT(cut.value().loops.size() == 1);
  CAM_EXPECT_NEAR(area(cut.value()), 50.0, 1e-3);
  // Exactly shared edge on intersection gives an empty set, not a zero-area loop.
  auto touch = ops.intersect(single(makeRectangle({0, 0}, {10, 10})),
                             single(makeRectangle({10, 0}, {20, 10})));
  CAM_ASSERT(touch.ok());
  CAM_EXPECT(touch.value().empty());
}

CAM_TEST(Clipper2Region2DOps, ManyIslands) {
  Clipper2Region2DOps ops;
  Region2D dots;
  for (int i = 0; i < 10; ++i)
    for (int j = 0; j < 10; ++j) dots.loops.push_back(makeCircle({10.0 * i + 5, 10.0 * j + 5}, 2));
  const double perimeterAll = 100 * kTwoPi * 2;
  auto u = ops.unite(dots, Region2D{});
  CAM_ASSERT(u.ok());
  CAM_EXPECT(u.value().loops.size() == 100);
  CAM_EXPECT_NEAR(area(u.value()), 100 * kPi * 4, ops.tolerance() * perimeterAll * 2);

  const Region2D plate = single(makeRectangle({0, 0}, {100, 100}));
  auto holes = ops.subtract(plate, dots);
  CAM_ASSERT(holes.ok());
  CAM_EXPECT(holes.value().loops.size() == 101);
  CAM_EXPECT(countOrientation(holes.value(), true) == 1);
  CAM_EXPECT(countOrientation(holes.value(), false) == 100);
  CAM_EXPECT(isCounterClockwise(holes.value().loops[0]));  // outer comes first
  CAM_EXPECT_NEAR(area(holes.value()), 10000 - 100 * kPi * 4, ops.tolerance() * (perimeterAll + 400) * 2);

  // Growing the material by 3 closes every r = 2 hole; growing the dots by 3.5 merges them
  // (r = 5.5 > half the spacing) but leaves a pocket at each centre of four dots (7.07 > 5.5).
  auto closed = ops.offset(holes.value(), 3.0, JoinType::kRound);
  CAM_ASSERT(closed.ok());
  CAM_EXPECT(closed.value().loops.size() == 1);
  auto merged = ops.offset(dots, 3.5, JoinType::kRound);
  CAM_ASSERT(merged.ok());
  CAM_EXPECT(countOrientation(merged.value(), true) == 1);
  CAM_EXPECT(countOrientation(merged.value(), false) == 81);  // pockets between the dots

  auto again = ops.subtract(plate, dots);
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().loops.size() == holes.value().loops.size());
  for (size_t i = 0; i < again.value().loops.size(); ++i) {
    const auto& x = again.value().loops[i].segs;
    const auto& y = holes.value().loops[i].segs;
    CAM_ASSERT(x.size() == y.size());
    for (size_t k = 0; k < x.size(); ++k) {
      CAM_EXPECT(startPoint(x[k]).x == startPoint(y[k]).x);
      CAM_EXPECT(startPoint(x[k]).y == startPoint(y[k]).y);
    }
  }
}

CAM_TEST(Clipper2Region2DOps, IslandInsideHoleFollowsItsHole) {
  Clipper2Region2DOps ops;
  Region2D r;
  r.loops.push_back(makeRectangle({0, 0}, {100, 100}));
  r.loops.push_back(reversed(makeRectangle({10, 10}, {90, 90})));
  r.loops.push_back(makeRectangle({40, 40}, {60, 60}));
  auto o = ops.offset(r, -1.0, JoinType::kMiter);
  CAM_ASSERT(o.ok());
  CAM_ASSERT(o.value().loops.size() == 3);
  CAM_EXPECT(isCounterClockwise(o.value().loops[0]));
  CAM_EXPECT(!isCounterClockwise(o.value().loops[1]));
  CAM_EXPECT(isCounterClockwise(o.value().loops[2]));
  CAM_EXPECT_NEAR(area(o.value()), 98.0 * 98.0 - 82.0 * 82.0 + 18.0 * 18.0, 1e-6);
}

CAM_TEST(Clipper2Region2DOps, RejectsBadInput) {
  Clipper2Region2DOps ops;
  auto nan = ops.unite(single(makeRectangle({0, 0}, {std::nan(""), 1})), Region2D{});
  CAM_EXPECT(!nan.ok() && nan.error().code == ErrorCode::kInvalidArgument);
  auto huge = ops.offset(single(makeRectangle({0, 0}, {1e12, 1})), 1.0, JoinType::kRound);
  CAM_EXPECT(!huge.ok() && huge.error().code == ErrorCode::kInvalidArgument);
  auto badDelta = ops.offset(single(makeRectangle({0, 0}, {1, 1})), INFINITY, JoinType::kRound);
  CAM_EXPECT(!badDelta.ok() && badDelta.error().code == ErrorCode::kInvalidArgument);
}

CAM_TEST(Clipper2Region2DOps, EmptyInputs) {
  Clipper2Region2DOps ops;
  const Region2D sq = single(makeRectangle({0, 0}, {1, 1}));
  CAM_EXPECT(ops.offset(Region2D{}, 1.0, JoinType::kRound).value().empty());
  CAM_EXPECT_NEAR(area(ops.unite(Region2D{}, sq).value()), 1.0, 1e-9);
  CAM_EXPECT_NEAR(area(ops.subtract(sq, Region2D{}).value()), 1.0, 1e-9);
  CAM_EXPECT(ops.subtract(Region2D{}, sq).value().empty());
  CAM_EXPECT(ops.intersect(sq, Region2D{}).value().empty());
}

int main(int argc, char** argv) {
  conformance::registerRegion2DOpsSuite("clipper2", [] { return adapters::makeClipper2Ops(); });
  return testing::runAllTests(argc, argv);
}
