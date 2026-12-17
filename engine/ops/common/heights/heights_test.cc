// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for heights.h: every height reference, every order rule, step-down sequencing.
// All expected values are exact decimal arithmetic; tolerance kTol = 1e-12 mm covers binary
// rounding of the sums only.
#include "engine/ops/common/heights/heights.h"

#include <cmath>
#include <string>

#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

namespace cam::ops {
namespace {

constexpr double kTol = 1e-12;

// Stock 0..-20 (top at WCS zero, the usual setup), model 2 mm below the stock top, two
// selected faces: a pocket floor at -12 and a shelf at -5.
HeightReferences refs() {
  HeightReferences r;
  r.stockTop = 0.0;
  r.stockBottom = -20.0;
  r.modelTop = -2.0;
  r.modelBottom = -20.0;
  r.selectionTop = -2.0;
  r.selectionBottom = -5.0;
  return r;
}

// A typical valid spec: clearance +10, retract +5, feed +1 over stock top, top = model top,
// bottom = selection bottom.
HeightsSpec spec() {
  HeightsSpec s;
  s.clearance = {HeightRef::kStockTop, 10.0};
  s.retract = {HeightRef::kStockTop, 5.0};
  s.feed = {HeightRef::kStockTop, 1.0};
  s.top = {HeightRef::kModelTop, 0.0};
  s.bottom = {HeightRef::kSelectionBottom, 0.0};
  return s;
}

bool isInvalid(const Result<Heights>& r, const std::string& needle) {
  return !r.ok() && r.error().code == ErrorCode::kInvalidArgument &&
         r.error().message.find(needle) != std::string::npos;
}

template <class T>
bool isInvalidArg(const Result<T>& r) {
  return !r.ok() && r.error().code == ErrorCode::kInvalidArgument;
}

// --- resolveHeights: each reference type -------------------------------------------------

// Resolves `ref + offset` as the bottom of an otherwise generous spec, so only the reference
// under test decides the value.
double bottomFor(HeightRef ref, double offset) {
  HeightsSpec s = spec();
  s.top = {HeightRef::kStockTop, 0.0};
  s.bottom = {ref, offset};
  auto h = resolveHeights(s, refs());
  return h.ok() ? h->bottom : NAN;
}

CAM_TEST(Heights, ReferenceWcsIsAbsolute) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kWcs, -7.5), -7.5, kTol); }
CAM_TEST(Heights, ReferenceStockTop) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kStockTop, -3.0), -3.0, kTol); }
CAM_TEST(Heights, ReferenceStockBottom) {
  // Through cut 0.5 mm into the spoilboard (also produces a warning, tested below).
  CAM_EXPECT_NEAR(bottomFor(HeightRef::kStockBottom, -0.5), -20.5, kTol);
}
CAM_TEST(Heights, ReferenceModelTop) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kModelTop, -1.0), -3.0, kTol); }
CAM_TEST(Heights, ReferenceModelBottom) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kModelBottom, 0.0), -20.0, kTol); }
CAM_TEST(Heights, ReferenceSelectionTop) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kSelectionTop, -0.25), -2.25, kTol); }
CAM_TEST(Heights, ReferenceSelectionBottom) { CAM_EXPECT_NEAR(bottomFor(HeightRef::kSelectionBottom, 0.1), -4.9, kTol); }

CAM_TEST(Heights, ReferenceIsUsedForEveryHeight) {
  HeightReferences r = refs();
  r.stockTop = 1.0;  // distinct references so each height reads a different one
  HeightsSpec s;
  s.clearance = {HeightRef::kWcs, 50.0};
  s.retract = {HeightRef::kStockTop, 4.0};
  s.feed = {HeightRef::kSelectionTop, 5.0};
  s.top = {HeightRef::kModelTop, 1.0};
  s.bottom = {HeightRef::kModelBottom, 2.0};
  auto h = resolveHeights(s, r);
  CAM_ASSERT(h.ok());
  CAM_EXPECT_NEAR(h->clearance, 50.0, kTol);
  CAM_EXPECT_NEAR(h->retract, 5.0, kTol);
  CAM_EXPECT_NEAR(h->feed, 3.0, kTol);
  CAM_EXPECT_NEAR(h->top, -1.0, kTol);
  CAM_EXPECT_NEAR(h->bottom, -18.0, kTol);
  CAM_EXPECT(h->warnings.empty());
}

CAM_TEST(Heights, TypicalSpec) {
  auto h = resolveHeights(spec(), refs());
  CAM_ASSERT(h.ok());
  CAM_EXPECT_NEAR(h->clearance, 10.0, kTol);
  CAM_EXPECT_NEAR(h->retract, 5.0, kTol);
  CAM_EXPECT_NEAR(h->feed, 1.0, kTol);
  CAM_EXPECT_NEAR(h->top, -2.0, kTol);
  CAM_EXPECT_NEAR(h->bottom, -5.0, kTol);
  CAM_EXPECT(h->warnings.empty());
}

CAM_TEST(Heights, NegativeDepthsWithStockBelowWcs) {
  // WCS on the machine table: everything above zero; and WCS far above: everything negative.
  HeightReferences r;
  r.stockTop = -100.0;
  r.stockBottom = -125.0;
  r.modelTop = -100.0;
  r.modelBottom = -125.0;
  HeightsSpec s = spec();
  s.top = {HeightRef::kStockTop, 0.0};
  s.bottom = {HeightRef::kStockTop, -12.0};
  auto h = resolveHeights(s, r);
  CAM_ASSERT(h.ok());
  CAM_EXPECT_NEAR(h->clearance, -90.0, kTol);
  CAM_EXPECT_NEAR(h->bottom, -112.0, kTol);
}

CAM_TEST(Heights, AllHeightsEqualIsAllowed) {
  // Degenerate but legal: zero-depth cut at the stock top with every plane there.
  HeightsSpec s;
  s.clearance = s.retract = s.feed = s.top = s.bottom = {HeightRef::kStockTop, 0.0};
  auto h = resolveHeights(s, refs());
  CAM_ASSERT(h.ok());
  CAM_EXPECT(h->clearance == 0.0 && h->bottom == 0.0);
}

CAM_TEST(Heights, EqualWithinToleranceIsAllowed) {
  HeightsSpec s = spec();
  s.top = {HeightRef::kWcs, -5.0};
  s.bottom = {HeightRef::kWcs, -5.0 + 0.5 * kHeightTolerance};  // above top by half the tolerance
  CAM_EXPECT(resolveHeights(s, refs()).ok());
  // Typical binary rounding: 0.1 + 0.2 vs 0.3.
  s.top = {HeightRef::kWcs, 0.3};
  s.bottom = {HeightRef::kStockTop, 0.1 + 0.2};
  s.feed = s.retract = s.clearance = {HeightRef::kWcs, 0.3};
  CAM_EXPECT(resolveHeights(s, refs()).ok());
}

// --- resolveHeights: invalid combinations ----------------------------------------------

CAM_TEST(Heights, BottomAboveTopIsInvalid) {
  HeightsSpec s = spec();
  s.bottom = {HeightRef::kModelTop, 0.5};
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "bottom height (-1.5) is above top height (-2)"));
  // Just beyond the tolerance is still an error.
  s.bottom = {HeightRef::kModelTop, 2.0 * kHeightTolerance};
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "bottom height"));
}

CAM_TEST(Heights, TopAboveFeedIsInvalid) {
  HeightsSpec s = spec();
  s.top = {HeightRef::kStockTop, 2.0};  // feed is stock top + 1
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "top height (2) is above feed height (1)"));
}

CAM_TEST(Heights, FeedAboveRetractIsInvalid) {
  HeightsSpec s = spec();
  s.feed = {HeightRef::kStockTop, 6.0};  // retract below the feed height
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "feed height (6) is above retract height (5)"));
}

CAM_TEST(Heights, RetractAboveClearanceIsInvalid) {
  HeightsSpec s = spec();
  s.clearance = {HeightRef::kStockTop, 4.0};  // clearance below retract
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "retract height (5) is above clearance height (4)"));
}

CAM_TEST(Heights, ClearanceBelowStockTopIsInvalid) {
  // Everything consistent with itself, but the whole stack sits below the stock top.
  HeightsSpec s;
  s.clearance = {HeightRef::kStockTop, -1.0};
  s.retract = {HeightRef::kStockTop, -1.0};
  s.feed = {HeightRef::kStockTop, -1.0};
  s.top = {HeightRef::kStockTop, -1.0};
  s.bottom = {HeightRef::kStockTop, -3.0};
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "clearance height (-1) is below the stock top (0)"));
}

CAM_TEST(Heights, LowestViolationIsReportedFirst) {
  HeightsSpec s = spec();
  s.bottom = {HeightRef::kStockTop, 20.0};     // above top
  s.clearance = {HeightRef::kStockTop, -10.0};  // below retract
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "bottom height"));
}

CAM_TEST(Heights, SelectionReferenceWithoutSelectionIsInvalid) {
  HeightReferences r = refs();
  r.selectionTop.reset();
  r.selectionBottom.reset();
  HeightsSpec s = spec();  // bottom is relative to the selection bottom
  CAM_EXPECT(isInvalid(resolveHeights(s, r), "bottom height is relative to selection_bottom but no faces are selected"));
  s.bottom = {HeightRef::kModelBottom, 0.0};
  s.top = {HeightRef::kSelectionTop, 0.0};
  CAM_EXPECT(isInvalid(resolveHeights(s, r), "top height is relative to selection_top"));
  // Without any selection reference the same references are fine.
  s.top = {HeightRef::kModelTop, 0.0};
  CAM_EXPECT(resolveHeights(s, r).ok());
}

CAM_TEST(Heights, InconsistentReferencesAreInvalid) {
  HeightReferences r = refs();
  r.stockBottom = 1.0;
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "stock bottom (1) is above stock top (0)"));
  r = refs();
  r.modelBottom = 0.0;
  r.modelTop = -1.0;
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "model bottom"));
  r = refs();
  r.selectionBottom = 3.0;
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "selection bottom"));
  r = refs();
  r.selectionTop.reset();
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "together"));
  r = refs();
  r.stockTop = NAN;
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "finite"));
  r = refs();
  r.selectionBottom = INFINITY;
  CAM_EXPECT(isInvalid(resolveHeights(spec(), r), "finite"));
}

CAM_TEST(Heights, NonFiniteOffsetIsInvalid) {
  HeightsSpec s = spec();
  s.retract.offset = NAN;
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "retract height: offset is not finite"));
  s = spec();
  s.clearance.offset = INFINITY;
  CAM_EXPECT(isInvalid(resolveHeights(s, refs()), "clearance height"));
}

// --- resolveHeights: warnings -----------------------------------------------------------

CAM_TEST(Heights, RetractBelowStockTopWarns) {
  HeightsSpec s = spec();
  s.retract = {HeightRef::kStockTop, -1.0};
  s.feed = {HeightRef::kStockTop, -1.5};
  auto h = resolveHeights(s, refs());
  CAM_ASSERT(h.ok());
  CAM_ASSERT(h->warnings.size() == 1);
  CAM_EXPECT(h->warnings[0].find("retract height (-1) is below the stock top") != std::string::npos);
}

CAM_TEST(Heights, BottomBelowStockBottomWarns) {
  HeightsSpec s = spec();
  s.bottom = {HeightRef::kStockBottom, -0.5};
  auto h = resolveHeights(s, refs());
  CAM_ASSERT(h.ok());
  CAM_ASSERT(h->warnings.size() == 1);
  CAM_EXPECT(h->warnings[0].find("bottom height (-20.5) is below the stock bottom") != std::string::npos);
  // Exactly at the stock bottom: no warning.
  s.bottom = {HeightRef::kStockBottom, 0.0};
  auto h2 = resolveHeights(s, refs());
  CAM_ASSERT(h2.ok());
  CAM_EXPECT(h2->warnings.empty());
}

CAM_TEST(Heights, Deterministic) {
  auto a = resolveHeights(spec(), refs());
  auto b = resolveHeights(spec(), refs());
  CAM_ASSERT(a.ok() && b.ok());
  CAM_EXPECT(a->clearance == b->clearance && a->retract == b->retract && a->feed == b->feed &&
             a->top == b->top && a->bottom == b->bottom);
}

// --- reference strings ----------------------------------------------------------------

CAM_TEST(Heights, ReferenceStringsRoundTrip) {
  const HeightRef all[] = {HeightRef::kWcs,       HeightRef::kStockTop,     HeightRef::kStockBottom,
                           HeightRef::kModelTop,  HeightRef::kModelBottom,  HeightRef::kSelectionTop,
                           HeightRef::kSelectionBottom};
  for (HeightRef r : all) CAM_EXPECT(heightRefFromString(toString(r)) == r);
  CAM_EXPECT(!heightRefFromString("absolute").has_value());
  CAM_EXPECT(!heightRefFromString("Stock_Top").has_value());
}

// --- boxInFrame / referencesFromBoxes ---------------------------------------------------

CAM_TEST(HeightReferences, BoxInTranslatedFrameIsExact) {
  const Box3 world = Box3::fromMinMax({0, 0, -20}, {100, 50, 0});
  const Box3 b = boxInFrame(world, Frame::translation({10, 20, -20}));
  CAM_EXPECT_NEAR(b.min.z, 0.0, kTol);
  CAM_EXPECT_NEAR(b.max.z, 20.0, kTol);
  CAM_EXPECT_NEAR(b.min.x, -10.0, kTol);
  CAM_EXPECT_NEAR(b.max.y, 30.0, kTol);
}

CAM_TEST(HeightReferences, BoxInRotatedFrameIsConservative) {
  // Frame tool axis along world +X (3+2 on the side face): local z = world x.
  Frame f;
  f.x = {0, 1, 0};
  f.y = {0, 0, 1};
  f.z = {1, 0, 0};
  CAM_ASSERT(f.isValid());
  const Box3 b = boxInFrame(Box3::fromMinMax({0, 0, -20}, {100, 50, 0}), f);
  CAM_EXPECT_NEAR(b.min.z, 0.0, kTol);
  CAM_EXPECT_NEAR(b.max.z, 100.0, kTol);
  // 45 degrees about Y: the box's corners spread further than its extent along any axis.
  const double c = std::sqrt(0.5);
  Frame g;
  g.x = {c, 0, -c};
  g.y = {0, 1, 0};
  g.z = {c, 0, c};
  CAM_ASSERT(g.isValid());
  const Box3 cube = boxInFrame(Box3::fromMinMax({-1, -1, -1}, {1, 1, 1}), g);
  CAM_EXPECT_NEAR(cube.max.z, std::sqrt(2.0), 1e-12);
  CAM_EXPECT_NEAR(cube.min.z, -std::sqrt(2.0), 1e-12);
  CAM_EXPECT(boxInFrame(Box3{}, g).empty());
}

CAM_TEST(HeightReferences, FromBoxesWithFaces) {
  const Box3 stock = Box3::fromMinMax({0, 0, -20}, {100, 50, 0});
  const Box3 model = Box3::fromMinMax({1, 1, -20}, {99, 49, -2});
  // Pocket floor (flat at -12), a shelf (flat at -5), a wall from -2 to -8.
  const std::vector<Box3> faces = {Box3::fromMinMax({10, 10, -12}, {20, 20, -12}),
                                   Box3::fromMinMax({30, 10, -5}, {40, 20, -5}),
                                   Box3::fromMinMax({50, 10, -8}, {50, 20, -2})};
  auto r = referencesFromBoxes(stock, model, faces);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r->stockTop, 0.0, kTol);
  CAM_EXPECT_NEAR(r->stockBottom, -20.0, kTol);
  CAM_EXPECT_NEAR(r->modelTop, -2.0, kTol);
  CAM_EXPECT_NEAR(r->modelBottom, -20.0, kTol);
  CAM_ASSERT(r->selectionTop.has_value() && r->selectionBottom.has_value());
  CAM_EXPECT_NEAR(*r->selectionTop, -2.0, kTol);
  // FreeCAD rule: the shallowest bottom of the selected faces (-5), not the deepest (-12).
  CAM_EXPECT_NEAR(*r->selectionBottom, -5.0, kTol);
}

CAM_TEST(HeightReferences, FromBoxesSingleFaceAndNoFaces) {
  const Box3 stock = Box3::fromMinMax({0, 0, -20}, {100, 50, 0});
  const Box3 model = Box3::fromMinMax({0, 0, -20}, {100, 50, 0});
  auto one = referencesFromBoxes(stock, model, {Box3::fromMinMax({10, 10, -12}, {20, 20, -12})});
  CAM_ASSERT(one.ok());
  CAM_EXPECT_NEAR(*one->selectionTop, -12.0, kTol);
  CAM_EXPECT_NEAR(*one->selectionBottom, -12.0, kTol);
  auto none = referencesFromBoxes(stock, model, {});
  CAM_ASSERT(none.ok());
  CAM_EXPECT(!none->selectionTop.has_value() && !none->selectionBottom.has_value());
}

CAM_TEST(HeightReferences, FromBoxesRejectsEmptyBoxes) {
  const Box3 good = Box3::fromMinMax({0, 0, -20}, {100, 50, 0});
  CAM_EXPECT(isInvalidArg(referencesFromBoxes(Box3{}, good, {})));
  CAM_EXPECT(isInvalidArg(referencesFromBoxes(good, Box3{}, {})));
  CAM_EXPECT(isInvalidArg(referencesFromBoxes(good, good, {good, Box3{}})));
  CAM_EXPECT(isInvalidArg(referencesFromBoxes(Box3::fromMinMax({0, 0, -INFINITY}, {1, 1, 0}), good, {})));
}

// --- heightsSpecFromParams --------------------------------------------------------------

CAM_TEST(HeightsParams, DefaultsNeedOnlyBottom) {
  ParamSet p;
  p.set("heights.bottom.ref", std::string("selection_bottom"));
  auto s = heightsSpecFromParams(p);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(s->clearance.ref == HeightRef::kStockTop && s->clearance.offset == 5.0);
  CAM_EXPECT(s->retract.ref == HeightRef::kStockTop && s->retract.offset == 3.0);
  CAM_EXPECT(s->feed.ref == HeightRef::kStockTop && s->feed.offset == 1.0);
  CAM_EXPECT(s->top.ref == HeightRef::kStockTop && s->top.offset == 0.0);
  CAM_EXPECT(s->bottom.ref == HeightRef::kSelectionBottom && s->bottom.offset == 0.0);
  // The defaults pass validation for the standard references.
  auto h = resolveHeights(s.value(), refs());
  CAM_ASSERT(h.ok());
  CAM_EXPECT_NEAR(h->clearance, 5.0, kTol);
  CAM_EXPECT_NEAR(h->retract, 3.0, kTol);
  CAM_EXPECT_NEAR(h->feed, 1.0, kTol);
  CAM_EXPECT_NEAR(h->top, 0.0, kTol);
  CAM_EXPECT_NEAR(h->bottom, -5.0, kTol);
}

CAM_TEST(HeightsParams, ExplicitValues) {
  ParamSet p;
  p.set("heights.clearance.ref", std::string("wcs"));
  p.set("heights.clearance.offset", 50.0);
  p.set("heights.retract.ref", std::string("model_top"));
  p.set("heights.retract.offset", 10LL);  // integer offsets are accepted
  p.set("heights.feed.ref", std::string("selection_top"));
  p.set("heights.top.ref", std::string("model_top"));
  p.set("heights.bottom.ref", std::string("stock_bottom"));
  p.set("heights.bottom.offset", -0.5);
  auto s = heightsSpecFromParams(p);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(s->clearance.ref == HeightRef::kWcs && s->clearance.offset == 50.0);
  CAM_EXPECT(s->retract.ref == HeightRef::kModelTop && s->retract.offset == 10.0);
  CAM_EXPECT(s->feed.ref == HeightRef::kSelectionTop && s->feed.offset == 0.0);
  CAM_EXPECT(s->top.ref == HeightRef::kModelTop);
  CAM_EXPECT(s->bottom.ref == HeightRef::kStockBottom && s->bottom.offset == -0.5);
}

CAM_TEST(HeightsParams, Errors) {
  ParamSet empty;
  auto missing = heightsSpecFromParams(empty);
  CAM_EXPECT(isInvalidArg(missing) && missing.error().message.find("heights.bottom.ref") != std::string::npos);

  ParamSet unknown;
  unknown.set("heights.bottom.ref", std::string("table"));
  CAM_EXPECT(isInvalidArg(heightsSpecFromParams(unknown)));

  ParamSet offsetOnly;
  offsetOnly.set("heights.bottom.ref", std::string("wcs"));
  offsetOnly.set("heights.top.offset", 1.0);
  auto oo = heightsSpecFromParams(offsetOnly);
  CAM_EXPECT(isInvalidArg(oo) && oo.error().message.find("heights.top.offset") != std::string::npos);

  ParamSet badType;
  badType.set("heights.bottom.ref", 3.0);
  CAM_EXPECT(isInvalidArg(heightsSpecFromParams(badType)));

  ParamSet badOffset;
  badOffset.set("heights.bottom.ref", std::string("wcs"));
  badOffset.set("heights.bottom.offset", std::string("-5"));
  CAM_EXPECT(isInvalidArg(heightsSpecFromParams(badOffset)));

  ParamSet nanOffset;
  nanOffset.set("heights.bottom.ref", std::string("wcs"));
  nanOffset.set("heights.bottom.offset", NAN);
  CAM_EXPECT(isInvalidArg(heightsSpecFromParams(nanOffset)));
}

// --- stepDownDepths ---------------------------------------------------------------------

bool depthsNear(const Result<std::vector<double>>& got, const std::vector<double>& want, double tol) {
  if (!got.ok() || got->size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i)
    if (std::fabs((*got)[i] - want[i]) > tol) return false;
  return true;
}

CAM_TEST(StepDown, FixedStepsRemainderAtBottom) {
  // FreeCAD depth_params(start 0, step 3, final -7) -> [-3, -6, -7].
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -7.0, {3.0, 0.0, false}), {-3.0, -6.0, -7.0}, kTol));
}

CAM_TEST(StepDown, FixedStepsExactMultiple) {
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -9.0, {3.0, 0.0, false}), {-3.0, -6.0, -9.0}, kTol));
  // 0.3 / 0.1 is 2.9999... in binary: still three passes, no sliver pass.
  CAM_EXPECT(depthsNear(stepDownDepths(0.3, 0.0, {0.1, 0.0, false}), {0.2, 0.1, 0.0}, 1e-15));
}

CAM_TEST(StepDown, EqualSteps) {
  auto z = stepDownDepths(0.0, -7.0, {3.0, 0.0, true});
  CAM_EXPECT(depthsNear(z, {-7.0 / 3.0, -14.0 / 3.0, -7.0}, kTol));
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -10.0, {2.5, 0.0, true}), {-2.5, -5.0, -7.5, -10.0}, kTol));
}

CAM_TEST(StepDown, FinishStep) {
  // Roughing to -9.5 with full steps, then a 0.5 mm finish pass.
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -10.0, {3.0, 0.5, false}), {-3.0, -6.0, -9.0, -9.5, -10.0}, kTol));
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -10.0, {3.0, 0.5, true}), {-9.5 / 4, -9.5 / 2, -9.5 * 3 / 4, -9.5, -10.0}, kTol));
  // Finish step equal to the whole depth: one pass (FreeCAD returns [final_depth]).
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -2.0, {3.0, 2.0, false}), {-2.0}, 0.0));
  CAM_EXPECT(depthsNear(stepDownDepths(0.0, -1.0, {3.0, 2.0, false}), {-1.0}, 0.0));
}

CAM_TEST(StepDown, ShallowerThanOneStep) {
  CAM_EXPECT(depthsNear(stepDownDepths(-5.0, -6.0, {3.0, 0.0, false}), {-6.0}, 0.0));
}

CAM_TEST(StepDown, ZeroDepthIsOnePassAtBottom) {
  CAM_EXPECT(depthsNear(stepDownDepths(-4.0, -4.0, {3.0, 0.0, false}), {-4.0}, 0.0));
  CAM_EXPECT(depthsNear(stepDownDepths(-4.0, -4.0 + 0.5 * kHeightTolerance, {3.0, 0.0, false}),
                        {-4.0 + 0.5 * kHeightTolerance}, 0.0));
}

CAM_TEST(StepDown, NegativeDepthsAndLastPassIsExactBottom) {
  auto z = stepDownDepths(-5.0, -11.1, {2.0, 0.0, false});
  CAM_EXPECT(depthsNear(z, {-7.0, -9.0, -11.0, -11.1}, kTol));
  CAM_ASSERT(z.ok());
  CAM_EXPECT(z->back() == -11.1);  // bit-exact
}

CAM_TEST(StepDown, StrictlyDecreasingAndBounded) {
  // Property over a grid of inputs: passes strictly decrease, each step <= maxStepDown,
  // all below top, last pass exactly the bottom.
  for (int t = 0; t < 7; ++t) {
    for (int d = 1; d < 40; ++d) {
      for (int s = 1; s < 9; ++s) {
        for (int mode = 0; mode < 4; ++mode) {
          const double top = -1.7 * t, bottom = top - 0.37 * d, step = 0.29 * s;
          const StepDownSpec spec{step, (mode & 1) ? 0.5 * step : 0.0, (mode & 2) != 0};
          auto z = stepDownDepths(top, bottom, spec);
          CAM_ASSERT(z.ok());
          CAM_EXPECT(z->back() == bottom);
          double prev = top;
          for (double zi : *z) {
            CAM_EXPECT(zi < prev);
            CAM_EXPECT(prev - zi <= step + 1e-9);
            prev = zi;
          }
        }
      }
    }
  }
}

CAM_TEST(StepDown, Errors) {
  CAM_EXPECT(isInvalidArg(stepDownDepths(-5.0, -4.0, {1.0, 0.0, false})));  // bottom above top
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -4.0, {0.0, 0.0, false})));
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -4.0, {-1.0, 0.0, false})));
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -4.0, {1.0, -0.1, false})));
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -4.0, {1.0, 1.5, false})));  // finish > step
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, NAN, {1.0, 0.0, false})));
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -4.0, {NAN, 0.0, false})));
  CAM_EXPECT(isInvalidArg(stepDownDepths(0.0, -100.0, {1e-9, 0.0, false})));  // too many passes
  CAM_EXPECT(stepDownDepths(0.0, -100.0, {0.0125, 0.0, false}).ok());       // 8000 passes: allowed
}

}  // namespace
}  // namespace cam::ops
