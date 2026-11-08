// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/region2d_ops_conformance.h"

#include <cmath>

#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

namespace cam::conformance {
namespace {

Region2D single(Loop2D l) { return Region2D{{std::move(l)}}; }

double areaTol(const Region2DOps& ops, double perimeter) { return ops.tolerance() * perimeter * 2.0 + 1e-7; }

bool outersCcwHolesCw(const Region2D& r) {
  // At least one loop must be CCW if non-empty; holes must be CW. We check that total area is
  // non-negative and every loop has non-zero area.
  for (const auto& l : r.loops)
    if (std::fabs(signedArea(l)) < 1e-12) return false;
  return area(r) >= -1e-9;
}

}  // namespace

void registerRegion2DOpsSuite(const std::string& name, Region2DOpsFactory make) {
  const std::string p = "Region2DOps[" + name + "].";

  testing::registerTest(p + "GrowCircle", [make] {
    auto ops = make();
    auto r = ops->offset(single(makeCircle({0, 0}, 5)), 2.0, JoinType::kRound);
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), kPi * 49.0, areaTol(*ops, 2 * kPi * 7));
    CAM_EXPECT(outersCcwHolesCw(r.value()));
  });

  testing::registerTest(p + "ShrinkCircleToNothing", [make] {
    auto ops = make();
    auto r = ops->offset(single(makeCircle({0, 0}, 5)), -6.0, JoinType::kRound);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().empty());
  });

  testing::registerTest(p + "GrowRectangleRoundJoin", [make] {
    auto ops = make();
    const double d = 3.0;
    auto r = ops->offset(single(makeRectangle({0, 0}, {40, 20})), d, JoinType::kRound);
    CAM_ASSERT(r.ok());
    const double expected = (40 + 2 * d) * (20 + 2 * d) - (4.0 - kPi) * d * d;
    CAM_EXPECT_NEAR(area(r.value()), expected, areaTol(*ops, 2 * (46 + 26)));
    const Box2 b = bounds(r.value());
    CAM_EXPECT_NEAR(b.min.x, -d, ops->tolerance() + 1e-9);
    CAM_EXPECT_NEAR(b.max.y, 20 + d, ops->tolerance() + 1e-9);
  });

  testing::registerTest(p + "ShrinkRectangle", [make] {
    auto ops = make();
    auto r = ops->offset(single(makeRectangle({0, 0}, {40, 20})), -5.0, JoinType::kRound);
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), 30.0 * 10.0, areaTol(*ops, 80));
  });

  testing::registerTest(p + "HoleShrinksWhenMaterialGrows", [make] {
    auto ops = make();
    Region2D plate;
    plate.loops.push_back(makeRectangle({0, 0}, {100, 60}));
    plate.loops.push_back(reversed(makeCircle({50, 30}, 10)));
    auto r = ops->offset(plate, 2.0, JoinType::kRound);
    CAM_ASSERT(r.ok());
    const double outer = 104.0 * 64.0 - (4.0 - kPi) * 4.0;
    CAM_EXPECT_NEAR(area(r.value()), outer - kPi * 64.0, areaTol(*ops, 400));
  });

  testing::registerTest(p + "UniteDisjoint", [make] {
    auto ops = make();
    auto r = ops->unite(single(makeRectangle({0, 0}, {10, 10})), single(makeCircle({30, 5}, 4)));
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), 100.0 + kPi * 16.0, areaTol(*ops, 70));
  });

  testing::registerTest(p + "SubtractContainedCircle", [make] {
    auto ops = make();
    auto r = ops->subtract(single(makeRectangle({0, 0}, {100, 60})), single(makeCircle({50, 30}, 10)));
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), 6000.0 - kPi * 100.0, areaTol(*ops, 400));
    CAM_EXPECT(outersCcwHolesCw(r.value()));
  });

  testing::registerTest(p + "SubtractDisjointIsIdentity", [make] {
    auto ops = make();
    auto r = ops->subtract(single(makeRectangle({0, 0}, {10, 10})), single(makeCircle({50, 50}, 3)));
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), 100.0, areaTol(*ops, 40));
  });

  testing::registerTest(p + "IntersectContained", [make] {
    auto ops = make();
    auto r = ops->intersect(single(makeRectangle({0, 0}, {100, 60})), single(makeCircle({50, 30}, 10)));
    CAM_ASSERT(r.ok());
    CAM_EXPECT_NEAR(area(r.value()), kPi * 100.0, areaTol(*ops, 70));
  });

  testing::registerTest(p + "IntersectDisjointIsEmpty", [make] {
    auto ops = make();
    auto r = ops->intersect(single(makeRectangle({0, 0}, {10, 10})), single(makeRectangle({20, 0}, {30, 10})));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().empty());
  });

  testing::registerTest(p + "OpeningRemovesThinSlot", [make] {
    auto ops = make();
    // A 1 mm wide strip vanishes under opening with r = 1 (features narrower than 2r).
    auto r = opening(*ops, single(makeRectangle({0, 0}, {50, 1})), 1.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().empty());
  });

  testing::registerTest(p + "OpeningKeepsWideShape", [make] {
    auto ops = make();
    auto r = opening(*ops, single(makeRectangle({0, 0}, {40, 20})), 2.0);
    CAM_ASSERT(r.ok());
    // Opening a rectangle rounds its corners with radius r.
    CAM_EXPECT_NEAR(area(r.value()), 800.0 - (4.0 - kPi) * 4.0, areaTol(*ops, 120));
  });

  testing::registerTest(p + "Deterministic", [make] {
    auto ops = make();
    Region2D plate;
    plate.loops.push_back(makeRectangle({0, 0}, {100, 60}));
    plate.loops.push_back(reversed(makeCircle({50, 30}, 10)));
    auto a = ops->offset(plate, -1.5, JoinType::kRound);
    auto b = ops->offset(plate, -1.5, JoinType::kRound);
    CAM_ASSERT(a.ok() && b.ok());
    CAM_EXPECT(a.value().loops.size() == b.value().loops.size());
    CAM_EXPECT(area(a.value()) == area(b.value()));  // bitwise identical, not just close
  });
}

}  // namespace cam::conformance
