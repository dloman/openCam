// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// WebAssembly build check for the FCL CollisionWorld adapter: runs the full port conformance
// suite inside the Emscripten build (run under Node.js by fcl_collision_world_wasm_test).
// Also checks that C++ exceptions thrown inside FCL can be caught in this build, because the
// adapter turns them into errors (port rule: no exceptions across ports).
#include <cstdio>
#include <stdexcept>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/conformance/collision_world_conformance.h"
#include "engine/testing/cam_test.h"

namespace {

[[gnu::noinline]] void thrower(int x) {
  if (x > 0) throw std::runtime_error("expected");
}

}  // namespace

int main(int argc, char** argv) {
  using namespace cam;
  testing::registerTest("FclWasm.ExceptionsAreCatchable", [] {
    bool caught = false;
    try {
      thrower(1);
    } catch (const std::exception&) {
      caught = true;
    }
    CAM_EXPECT(caught);
  });
  conformance::registerCollisionWorldSuite("fcl-wasm", [] { return adapters::makeFclCollisionWorld(); });
  return testing::runAllTests(argc, argv);
}
