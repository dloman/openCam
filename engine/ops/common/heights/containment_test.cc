// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for containment.h against the exact FakeRegion2DOps. Expected areas are closed form
// (rectangles, circles, rounded rectangles); tolerance kAreaTol = 1e-9 mm^2 covers binary
// rounding only, since the fake is exact.
#include "engine/ops/common/heights/containment.h"

#include <cmath>
#include <string>

#include "engine/fakes/fake_region2d_ops.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

namespace cam::ops {
namespace {

constexpr double kAreaTol = 1e-9;
constexpr double kTol = 1e-12;

const fakes::FakeRegion2DOps& ops() {
  static const fakes::FakeRegion2DOps instance;
  return instance;
}

// 100 x 50 rectangle at the origin.
Region2D plate() { return Region2D{{makeRectangle({0, 0}, {100, 50})}}; }

// The plate with a circular hole of radius 5 at (50, 25) (an island for kInside).
Region2D plateWithHole() {
  return Region2D{{makeRectangle({0, 0}, {100, 50}), reversed(makeCircle({50, 25}, 5))}};
}

// Area of a w x h rectangle grown by d with round corners.
double grownRectArea(double w, double h, double d) { return w * h + 2.0 * d * (w + h) + kPi * d * d; }

template <class T>
bool isCode(const Result<T>& r, ErrorCode code, const std::string& needle = "") {
  return !r.ok() && r.error().code == code && r.error().message.find(needle) != std::string::npos;
}

// --- containmentOffset ------------------------------------------------------------------

CAM_TEST(Containment, OffsetSigns) {
  auto on = containmentOffset({Containment::kOn, 3.0, 0.0});
  auto in = containmentOffset({Containment::kInside, 3.0, 0.0});
  auto out = containmentOffset({Containment::kOutside, 3.0, 0.0});
  CAM_ASSERT(on.ok() && in.ok() && out.ok());
  CAM_EXPECT(on.value() == 0.0);
  CAM_EXPECT(in.value() == -3.0);
  CAM_EXPECT(out.value() == 3.0);
}

CAM_TEST(Containment, OffsetWithStockToLeave) {
  auto in = containmentOffset({Containment::kInside, 3.0, 0.5});
  auto out = containmentOffset({Containment::kOutside, 3.0, 0.5});
  auto inNeg = containmentOffset({Containment::kInside, 3.0, -0.25});
  auto outFullNeg = containmentOffset({Containment::kOutside, 3.0, -3.0});
  CAM_ASSERT(in.ok() && out.ok() && inNeg.ok() && outFullNeg.ok());
  CAM_EXPECT_NEAR(in.value(), -3.5, kTol);
  CAM_EXPECT_NEAR(out.value(), 3.5, kTol);
  CAM_EXPECT_NEAR(inNeg.value(), -2.75, kTol);
  CAM_EXPECT(outFullNeg.value() == 0.0);
}

CAM_TEST(Containment, OffsetInvalidSpecs) {
  CAM_EXPECT(isCode(containmentOffset({Containment::kInside, 0.0, 0.0}), ErrorCode::kInvalidArgument, "positive"));
  CAM_EXPECT(isCode(containmentOffset({Containment::kOutside, 0.0, 0.0}), ErrorCode::kInvalidArgument, "positive"));
  CAM_EXPECT(isCode(containmentOffset({Containment::kInside, -1.0, 0.0}), ErrorCode::kInvalidArgument));
  CAM_EXPECT(isCode(containmentOffset({Containment::kOn, -1.0, 0.0}), ErrorCode::kInvalidArgument));
  CAM_EXPECT(isCode(containmentOffset({Containment::kInside, NAN, 0.0}), ErrorCode::kInvalidArgument));
  CAM_EXPECT(isCode(containmentOffset({Containment::kInside, 3.0, INFINITY}), ErrorCode::kInvalidArgument));
  CAM_EXPECT(isCode(containmentOffset({Containment::kOn, 3.0, 0.2}), ErrorCode::kInvalidArgument, "no side"));
  CAM_EXPECT(isCode(containmentOffset({Containment::kInside, 3.0, -3.5}), ErrorCode::kInvalidArgument,
                    "exceeds the tool radius"));
  // On with a zero radius (an engraving point) is fine.
  CAM_EXPECT(containmentOffset({Containment::kOn, 0.0, 0.0}).ok());
}

// --- toolCentreRegion -------------------------------------------------------------------

CAM_TEST(Containment, OnReturnsBoundaryUnchanged) {
  const Region2D b = plateWithHole();
  auto r = toolCentreRegion(ops(), b, {Containment::kOn, 3.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->loops.size() == 2);
  CAM_EXPECT_NEAR(area(r.value()), area(b), 0.0);
  CAM_EXPECT(nearlyEqual(bounds(r.value()).min, Vec2{0, 0}, 0.0));
  CAM_EXPECT(nearlyEqual(bounds(r.value()).max, Vec2{100, 50}, 0.0));
}

CAM_TEST(Containment, InsideShrinksByToolRadius) {
  auto r = toolCentreRegion(ops(), plate(), {Containment::kInside, 3.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(area(r.value()), 94.0 * 44.0, kAreaTol);
  CAM_EXPECT(nearlyEqual(bounds(r.value()).min, Vec2{3, 3}, kTol));
  CAM_EXPECT(nearlyEqual(bounds(r.value()).max, Vec2{97, 47}, kTol));
}

CAM_TEST(Containment, OutsideGrowsByToolRadiusWithRoundCorners) {
  auto r = toolCentreRegion(ops(), plate(), {Containment::kOutside, 3.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(area(r.value()), grownRectArea(100, 50, 3), kAreaTol);
  CAM_EXPECT(nearlyEqual(bounds(r.value()).min, Vec2{-3, -3}, kTol));
  CAM_EXPECT(nearlyEqual(bounds(r.value()).max, Vec2{103, 53}, kTol));
}

CAM_TEST(Containment, StockToLeaveAddsToRadius) {
  auto in = toolCentreRegion(ops(), plate(), {Containment::kInside, 3.0, 0.5});
  auto out = toolCentreRegion(ops(), plate(), {Containment::kOutside, 3.0, 0.5});
  CAM_ASSERT(in.ok() && out.ok());
  CAM_EXPECT_NEAR(area(in.value()), 93.0 * 43.0, kAreaTol);
  CAM_EXPECT_NEAR(area(out.value()), grownRectArea(100, 50, 3.5), kAreaTol);
  // Negative stock to leave equal to the radius: the centre runs on the boundary.
  auto zero = toolCentreRegion(ops(), plate(), {Containment::kInside, 3.0, -3.0});
  CAM_ASSERT(zero.ok());
  CAM_EXPECT_NEAR(area(zero.value()), 5000.0, 0.0);
}

CAM_TEST(Containment, InsideWithHoleGrowsTheIsland) {
  // Outer shrinks by 2, the island hole grows from radius 5 to 7.
  auto r = toolCentreRegion(ops(), plateWithHole(), {Containment::kInside, 2.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->loops.size() == 2);
  CAM_EXPECT_NEAR(area(r.value()), 96.0 * 46.0 - kPi * 49.0, kAreaTol);
}

CAM_TEST(Containment, OutsideWithHoleShrinksTheHole) {
  // Outer grows by 2 (round corners), the hole shrinks from radius 5 to 3.
  auto r = toolCentreRegion(ops(), plateWithHole(), {Containment::kOutside, 2.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->loops.size() == 2);
  CAM_EXPECT_NEAR(area(r.value()), grownRectArea(100, 50, 2) - kPi * 9.0, kAreaTol);
}

CAM_TEST(Containment, OutsideHoleSmallerThanToolDisappears) {
  // A radius-6 tool cannot enter a radius-5 hole: the hole leaves the centre region.
  auto r = toolCentreRegion(ops(), plateWithHole(), {Containment::kOutside, 6.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->loops.size() == 1);
  CAM_EXPECT_NEAR(area(r.value()), grownRectArea(100, 50, 6), kAreaTol);
}

CAM_TEST(Containment, InsideToolTooLargeGivesEmptyRegion) {
  const Region2D small{{makeRectangle({0, 0}, {4, 4})}};
  auto r = toolCentreRegion(ops(), small, {Containment::kInside, 3.0, 0.0});
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r->empty());
  // Exactly fitting (width == diameter) also vanishes: the centre locus is a line, no area.
  auto exact = toolCentreRegion(ops(), small, {Containment::kInside, 2.0, 0.0});
  CAM_ASSERT(exact.ok());
  CAM_EXPECT(exact->empty());
}

CAM_TEST(Containment, CircularBoundary) {
  const Region2D disc{{makeCircle({10, -10}, 20)}};
  auto in = toolCentreRegion(ops(), disc, {Containment::kInside, 4.0, 0.0});
  auto out = toolCentreRegion(ops(), disc, {Containment::kOutside, 4.0, 0.0});
  CAM_ASSERT(in.ok() && out.ok());
  CAM_EXPECT_NEAR(area(in.value()), kPi * 16.0 * 16.0, kAreaTol);
  CAM_EXPECT_NEAR(area(out.value()), kPi * 24.0 * 24.0, kAreaTol);
}

CAM_TEST(Containment, Deterministic) {
  const ContainmentSpec spec{Containment::kOutside, 2.0, 0.1};
  auto a = toolCentreRegion(ops(), plateWithHole(), spec);
  auto b = toolCentreRegion(ops(), plateWithHole(), spec);
  CAM_ASSERT(a.ok() && b.ok());
  CAM_ASSERT(a->loops.size() == b->loops.size());
  for (std::size_t i = 0; i < a->loops.size(); ++i) {
    CAM_ASSERT(a->loops[i].segs.size() == b->loops[i].segs.size());
    for (std::size_t j = 0; j < a->loops[i].segs.size(); ++j) {
      CAM_EXPECT(startPoint(a->loops[i].segs[j]).x == startPoint(b->loops[i].segs[j]).x);
      CAM_EXPECT(startPoint(a->loops[i].segs[j]).y == startPoint(b->loops[i].segs[j]).y);
    }
  }
}

CAM_TEST(Containment, InvalidBoundaries) {
  const ContainmentSpec spec{Containment::kInside, 3.0, 0.0};
  CAM_EXPECT(isCode(toolCentreRegion(ops(), Region2D{}, spec), ErrorCode::kInvalidArgument, "empty"));
  Region2D open{{Loop2D{{LineSeg2{{0, 0}, {10, 0}}, LineSeg2{{10, 0}, {10, 10}}}}}};
  CAM_EXPECT(isCode(toolCentreRegion(ops(), open, spec), ErrorCode::kInvalidArgument, "not closed"));
  Region2D emptyLoop{{Loop2D{}}};
  CAM_EXPECT(isCode(toolCentreRegion(ops(), emptyLoop, spec), ErrorCode::kInvalidArgument, "not closed"));
  // The spec is validated before the port is called.
  CAM_EXPECT(isCode(toolCentreRegion(ops(), plate(), {Containment::kInside, 0.0, 0.0}),
                    ErrorCode::kInvalidArgument));
}

CAM_TEST(Containment, PortErrorsArePassedThrough) {
  // A triangle is outside the fake's supported shapes: kUnsupported, with our context added.
  const Region2D tri{{Loop2D{{LineSeg2{{0, 0}, {10, 0}}, LineSeg2{{10, 0}, {0, 10}}, LineSeg2{{0, 10}, {0, 0}}}}}};
  auto r = toolCentreRegion(ops(), tri, {Containment::kOutside, 1.0, 0.0});
  CAM_EXPECT(isCode(r, ErrorCode::kUnsupported, "containment outside: offset by 1 failed: fake"));
}

// --- strings and parameters -------------------------------------------------------------

CAM_TEST(Containment, StringsRoundTrip) {
  for (Containment m : {Containment::kOn, Containment::kInside, Containment::kOutside})
    CAM_EXPECT(containmentFromString(toString(m)) == m);
  CAM_EXPECT(!containmentFromString("left").has_value());
}

CAM_TEST(Containment, FromParams) {
  ParamSet none;
  auto d = containmentSpecFromParams(none, Containment::kOutside, 3.0);
  CAM_ASSERT(d.ok());
  CAM_EXPECT(d->mode == Containment::kOutside && d->toolRadius == 3.0 && d->radialStockToLeave == 0.0);

  ParamSet p;
  p.set("containment", std::string("inside"));
  p.set("stock_to_leave_radial", 0.2);
  auto s = containmentSpecFromParams(p, Containment::kOutside, 3.0);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(s->mode == Containment::kInside && s->radialStockToLeave == 0.2);

  ParamSet bad;
  bad.set("containment", std::string("left"));
  CAM_EXPECT(isCode(containmentSpecFromParams(bad, Containment::kOn, 3.0), ErrorCode::kInvalidArgument));
  ParamSet badType;
  badType.set("containment", 1LL);
  CAM_EXPECT(isCode(containmentSpecFromParams(badType, Containment::kOn, 3.0), ErrorCode::kInvalidArgument));
  ParamSet badLeave;
  badLeave.set("stock_to_leave_radial", std::string("0.2"));
  CAM_EXPECT(isCode(containmentSpecFromParams(badLeave, Containment::kOn, 3.0), ErrorCode::kInvalidArgument));
  ParamSet nanLeave;
  nanLeave.set("stock_to_leave_radial", NAN);
  CAM_EXPECT(isCode(containmentSpecFromParams(nanLeave, Containment::kOn, 3.0), ErrorCode::kInvalidArgument));
}

}  // namespace
}  // namespace cam::ops
