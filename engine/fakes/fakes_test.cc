// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <atomic>
#include <cmath>

#include "engine/conformance/geometry_kernel_conformance.h"
#include "engine/conformance/post_runtime_conformance.h"
#include "engine/conformance/region2d_ops_conformance.h"
#include "engine/conformance/stock_model_conformance.h"
#include "engine/fakes/fake_geometry_kernel.h"
#include "engine/fakes/fake_operation.h"
#include "engine/fakes/fake_post_runtime.h"
#include "engine/fakes/fake_region2d_ops.h"
#include "engine/fakes/fake_stock_model.h"
#include "engine/fakes/fake_tool_library.h"
#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"

using namespace cam;

// --- Fake-specific behavior ----------------------------------------------------

CAM_TEST(FakeRegion2DOps, ReportsUnsupportedOverlap) {
  fakes::FakeRegion2DOps ops;
  Region2D a{{makeRectangle({0, 0}, {10, 10})}};
  Region2D b{{makeRectangle({5, 5}, {15, 15})}};
  auto r = ops.unite(a, b);
  CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kUnsupported);
}

CAM_TEST(FakeRegion2DOps, ShrinkRoundedPastRadiusGivesSharpRectangle) {
  fakes::FakeRegion2DOps ops;
  Region2D rr{{makeRoundedRectangle({0, 0}, {40, 20}, 2.0)}};
  auto r = ops.offset(rr, -3.0, JoinType::kRound);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(area(r.value()), 34.0 * 14.0, 1e-9);
}

CAM_TEST(FakeGeometryKernel, BoxMeshMatchesFaces) {
  fakes::FakeGeometryKernel k;
  auto h = k.load("fake://box", {});
  CAM_ASSERT(h.ok());
  auto m = k.tessellate(h.value(), {});
  CAM_ASSERT(m.ok());
  CAM_EXPECT(isStructurallyValid(m.value()));
  CAM_EXPECT_NEAR(signedVolume(m.value()), 100.0 * 60.0 * 20.0, 1e-6);
  auto f = k.faces(h.value());
  CAM_ASSERT(f.ok());
  double total = 0.0;
  for (const auto& fi : f.value()) total += fi.area;
  CAM_EXPECT_NEAR(surfaceArea(m.value()), total, 1e-6);
}

CAM_TEST(FakeGeometryKernel, RejectsRotatedFrames) {
  fakes::FakeGeometryKernel k;
  auto h = k.load("fake://box", {});
  CAM_ASSERT(h.ok());
  Frame f;
  f.x = {0, 1, 0};
  f.y = {-1, 0, 0};
  auto r = k.section(h.value(), f, 5.0);
  CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kUnsupported);
}

CAM_TEST(Fixtures, ArcRadiiConsistent) {
  // For every Circular record, the distance from the previous position to the center must equal
  // the distance from the end point to the center (XY plane fixtures only).
  for (const auto& stream : {fixtures::clSimpleContour(), fixtures::clHelixRamp()}) {
    Vec3 pos{};
    for (const auto& r : stream) {
      if (const auto* m = std::get_if<cldata::Rapid>(&r)) pos = m->to;
      else if (const auto* l = std::get_if<cldata::Linear>(&r)) pos = l->to;
      else if (const auto* c = std::get_if<cldata::Circular>(&r)) {
        CAM_EXPECT_NEAR(distance(xy(pos), xy(c->center)), distance(xy(c->to), xy(c->center)), 1e-9);
        pos = c->to;
      }
    }
  }
}

CAM_TEST(Fixtures, ContourPassIsClosedAndContinuous) {
  const auto raw = fixtures::rectangleContourPasses();
  CAM_ASSERT(raw.passes.size() == 1);
  const auto& p = raw.passes[0];
  Vec3 pos = p.start;
  for (const auto& m : p.moves) {
    if (const auto* a = std::get_if<ArcMove>(&m)) {
      CAM_EXPECT_NEAR(distance(xy(pos), xy(a->center)), distance(xy(a->to), xy(a->center)), 1e-9);
      pos = a->to;
    } else {
      pos = std::get<LinearMove>(m).to;
    }
  }
  CAM_EXPECT(nearlyEqual(pos, p.start, 1e-9));
}

CAM_TEST(FakePostRuntime, RequiresLoadAndValidStream) {
  fakes::FakePostRuntime post;
  CAM_EXPECT(!post.run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {}).ok());
  CAM_EXPECT(post.load("unused").ok());
  auto out = post.run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {});
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value().program.find("TOOL 1") != std::string::npos);
}

CAM_TEST(FakeToolLibrary, SortedAndLookup) {
  fakes::FakeToolLibrary lib;
  const auto all = lib.list();
  CAM_ASSERT(all.size() == 4);
  for (std::size_t i = 1; i < all.size(); ++i) CAM_EXPECT(all[i - 1].id < all[i].id);
  CAM_EXPECT(lib.get(ToolId{"t-flat-10"}).ok());
  CAM_EXPECT(!lib.get(ToolId{"missing"}).ok());
}

CAM_TEST(FakeOperation, HonorsCancellation) {
  fakes::FakeContourOperation op;
  OperationContext ctx;
  std::atomic<bool> cancel{true};
  ctx.cancelFlag = &cancel;
  auto r = op.generate(ctx);
  CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kCancelled);
  cancel = false;
  auto ok = op.generate(ctx);
  CAM_EXPECT(ok.ok() && ok.value().passes.passes.size() == 1);
}

// --- Conformance suites against the fakes -------------------------------------------

int main(int argc, char** argv) {
  conformance::registerRegion2DOpsSuite("fake", [] { return std::make_unique<fakes::FakeRegion2DOps>(); });
  conformance::registerGeometryKernelSuite(
      "fake", [] { return std::make_unique<fakes::FakeGeometryKernel>(); },
      conformance::referenceModels("fake://", ""));
  conformance::registerStockModelSuite("fake_uncut", [] {
    return std::make_unique<fakes::FakeStockModel>(fakes::FakeStockModel::Mode::kAllUncut);
  });
  conformance::registerStockModelSuite("fake_cleared", [] {
    return std::make_unique<fakes::FakeStockModel>(fakes::FakeStockModel::Mode::kAllCleared);
  });
  conformance::registerPostRuntimeSuite(
      "fake", [] { return std::make_unique<fakes::FakePostRuntime>(); }, "fake://any-post");
  return testing::runAllTests(argc, argv);
}
