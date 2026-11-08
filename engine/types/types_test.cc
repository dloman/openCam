// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <cmath>

#include "engine/testing/cam_test.h"
#include "engine/types/frame.h"
#include "engine/types/mesh.h"
#include "engine/types/params.h"
#include "engine/types/region2d.h"
#include "engine/types/result.h"

using namespace cam;

CAM_TEST(Vec, CrossAndNorm) {
  CAM_EXPECT_NEAR(cross(Vec2{1, 0}, Vec2{0, 1}), 1.0, 1e-15);
  CAM_EXPECT(nearlyEqual(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}), Vec3{0, 0, 1}));
  CAM_EXPECT_NEAR(norm(Vec3{3, 4, 12}), 13.0, 1e-12);
  CAM_EXPECT(normalized(Vec2{}) == Vec2{});
}

CAM_TEST(Frame, RoundTrip) {
  Frame f;
  f.origin = {10, 20, 30};
  f.x = {0, 1, 0};
  f.y = {-1, 0, 0};
  f.z = {0, 0, 1};
  CAM_EXPECT(f.isValid());
  const Vec3 p{1, 2, 3};
  CAM_EXPECT(nearlyEqual(f.toLocal(f.toParent(p)), p, 1e-12));
  CAM_EXPECT(nearlyEqual(f.toParent({1, 0, 0}), Vec3{10, 21, 30}, 1e-12));
}

CAM_TEST(Arc, SweepDirections) {
  const ArcSeg2 quarterCcw{{1, 0}, {0, 1}, {0, 0}, true};
  CAM_EXPECT_NEAR(sweep(quarterCcw), kPi / 2, 1e-12);
  const ArcSeg2 threeQuarterCw{{1, 0}, {0, 1}, {0, 0}, false};
  CAM_EXPECT_NEAR(sweep(threeQuarterCw), -3 * kPi / 2, 1e-12);
  const ArcSeg2 full{{1, 0}, {1, 0}, {0, 0}, true};
  CAM_EXPECT_NEAR(sweep(full), kTwoPi, 1e-12);
  CAM_EXPECT_NEAR(length(CurveSeg2{quarterCcw}), kPi / 2, 1e-12);
}

CAM_TEST(Arc, PointAtAndBounds) {
  const CurveSeg2 half = ArcSeg2{{1, 0}, {-1, 0}, {0, 0}, true};
  CAM_EXPECT(nearlyEqual(pointAt(half, 0.5), Vec2{0, 1}, 1e-12));
  const Box2 b = bounds(half);
  CAM_EXPECT_NEAR(b.max.y, 1.0, 1e-12);
  CAM_EXPECT_NEAR(b.min.y, 0.0, 1e-12);
  const CurveSeg2 halfCw = ArcSeg2{{1, 0}, {-1, 0}, {0, 0}, false};
  CAM_EXPECT_NEAR(bounds(halfCw).min.y, -1.0, 1e-12);
}

CAM_TEST(Region, AreasExactForArcs) {
  CAM_EXPECT_NEAR(signedArea(makeRectangle({0, 0}, {4, 3})), 12.0, 1e-12);
  CAM_EXPECT_NEAR(signedArea(makeCircle({5, 5}, 2.0)), kPi * 4.0, 1e-12);
  const double r = 1.0;
  CAM_EXPECT_NEAR(signedArea(makeRoundedRectangle({0, 0}, {10, 6}, r)),
                  60.0 - (4.0 - kPi) * r * r, 1e-12);
  CAM_EXPECT_NEAR(signedArea(reversed(makeCircle({0, 0}, 1.0))), -kPi, 1e-12);
}

CAM_TEST(Region, ClosureAndHoles) {
  Region2D r;
  r.loops.push_back(makeRectangle({0, 0}, {10, 10}));
  r.loops.push_back(reversed(makeCircle({5, 5}, 2.0)));
  for (const auto& l : r.loops) CAM_EXPECT(isClosed(l));
  CAM_EXPECT_NEAR(area(r), 100.0 - kPi * 4.0, 1e-12);
  CAM_EXPECT(isClosed(makeRoundedRectangle({0, 0}, {4, 2}, 1.0)));  // degenerate side lines dropped
}

CAM_TEST(Mesh, CubeVolume) {
  Mesh m;
  m.vertices = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
  m.indices = {0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
               1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7};
  CAM_EXPECT(isStructurallyValid(m));
  CAM_EXPECT_NEAR(signedVolume(m), 1.0, 1e-12);
  CAM_EXPECT_NEAR(surfaceArea(m), 6.0, 1e-12);
}

CAM_TEST(Result, ValueAndError) {
  Result<int> a = 3;
  CAM_EXPECT(a.ok() && a.value() == 3);
  Result<int> b = makeError(ErrorCode::kUnsupported, "nope");
  CAM_EXPECT(!b.ok() && b.error().code == ErrorCode::kUnsupported);
  Status s = Status::Ok();
  CAM_EXPECT(s.ok());
}

CAM_TEST(Params, TypedAccess) {
  ParamSet p;
  p.set("stepover", 1.5);
  p.set("passes", 3LL);
  p.set("climb", true);
  CAM_EXPECT(p.getDouble("stepover").value() == 1.5);
  CAM_EXPECT(p.getDouble("passes").value() == 3.0);
  CAM_EXPECT(p.getBool("climb").value());
  CAM_EXPECT(!p.getString("climb").has_value());
}
