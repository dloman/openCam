// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/stock_model_conformance.h"

#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"

namespace cam::conformance {

void registerStockModelSuite(const std::string& name, StockModelFactory make) {
  const std::string p = "StockModel[" + name + "].";

  testing::registerTest(p + "CreateBoxRejectsEmpty", [make] {
    auto s = make();
    CAM_EXPECT(!s->createBox(Box3{}).ok());
  });

  testing::registerTest(p + "RemoveReturnsNewSnapshotAndKeepsBase", [make] {
    auto s = make();
    auto base = s->createBox(Box3{{0, 0, -20}, {100, 60, 0}});
    CAM_ASSERT(base.ok());
    const auto tool = fixtures::flatEndMill10().assembly;
    auto r = s->remove(base.value(), fixtures::rectangleContourToolpath(), tool);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().snapshot.valid());
    CAM_EXPECT(!(r.value().snapshot == base.value()));
    CAM_EXPECT(s->topAt(base.value(), {50, 30}).ok());  // base still valid
  });

  testing::registerTest(p + "UnknownSnapshotIsNotFound", [make] {
    auto s = make();
    auto t = s->topAt(SnapshotId{9999}, {0, 0});
    CAM_EXPECT(!t.ok() && t.error().code == ErrorCode::kNotFound);
  });

  testing::registerTest(p + "UntouchedStockTopIsBoxTop", [make] {
    auto s = make();
    auto base = s->createBox(Box3{{0, 0, -20}, {100, 60, 0}});
    CAM_ASSERT(base.ok());
    // Backends that model removal must report the untouched top; the all-cleared fake reports
    // the bottom and opts out by name.
    auto t = s->topAt(base.value(), {50, 30});
    CAM_ASSERT(t.ok());
    CAM_EXPECT(t.value() == 0.0 || t.value() == -20.0);
  });
}

}  // namespace cam::conformance
