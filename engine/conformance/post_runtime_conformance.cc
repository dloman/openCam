// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/post_runtime_conformance.h"

#include <utility>
#include <vector>

#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"

namespace cam::conformance {
namespace {

std::vector<std::pair<std::string, cldata::Stream>> fixtureStreams() {
  return {{"SimpleContour", fixtures::clSimpleContour()},
          {"DrillCycle", fixtures::clDrillCycle()},
          {"HelixRamp", fixtures::clHelixRamp()},
          {"TwoTools", fixtures::clTwoTools()}};
}

}  // namespace

void registerPostRuntimeSuite(const std::string& name, PostRuntimeFactory make, const std::string& postPath) {
  const std::string p = "PostRuntime[" + name + "].";

  testing::registerTest(p + "RunNeedsALoadedPost", [make] {
    auto runtime = make();
    auto out = runtime->run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {});
    CAM_EXPECT(!out.ok());
  });

  testing::registerTest(p + "RejectsInvalidStream", [make, postPath] {
    auto runtime = make();
    CAM_ASSERT(runtime->load(postPath).ok());
    cldata::Stream stream = fixtures::clSimpleContour();
    stream.erase(stream.begin());  // no ProgramStart
    CAM_EXPECT(!runtime->run(stream, fixtures::genericHaasVmc(), {}).ok());
  });

  for (const auto& [streamName, stream] : fixtureStreams()) {
    testing::registerTest(p + "Deterministic" + streamName, [make, postPath, stream] {
      auto a = make();
      auto b = make();
      CAM_ASSERT(a->load(postPath).ok());
      CAM_ASSERT(b->load(postPath).ok());
      auto first = a->run(stream, fixtures::genericHaasVmc(), {});
      auto again = a->run(stream, fixtures::genericHaasVmc(), {});
      auto other = b->run(stream, fixtures::genericHaasVmc(), {});
      CAM_ASSERT(first.ok() && again.ok() && other.ok());
      const std::string& text = first.value().program;
      CAM_EXPECT(!text.empty());
      CAM_EXPECT(text.back() == '\n');
      CAM_EXPECT(text.find('\r') == std::string::npos);
      CAM_EXPECT(again.value().program == text);
      CAM_EXPECT(other.value().program == text);
      CAM_EXPECT(again.value().warnings == first.value().warnings);
    });
  }
}

}  // namespace cam::conformance
