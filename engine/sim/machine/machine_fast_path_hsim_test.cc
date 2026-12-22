// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4): on every case of the hsim fault and clean sets
// (tests/hsim/manifest.json), the fast paths give exactly the reference path's result
// (SimOptions::referencePath with FclOptions::fastPaths = false), compared field by field
// through dumpResult().
#include <cstdio>
#include <string>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/fault_set.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }

std::string runDump(const Result<sim::setup::Setup>& s, const std::string& text, bool reference) {
  if (!s.ok()) return "setup error: " + s.error().message;
  SimOptions o;
  o.referencePath = reference;
  const CollisionWorldFactory f = [reference] {
    return adapters::makeFclCollisionWorld(adapters::FclOptions{.fastPaths = !reference});
  };
  auto r = runProgramOnMachine(s.value(), text, "", {}, f, o);
  return r.ok() ? dumpResult(r.value()) : "run error: " + r.error().message;
}

void compare(const std::string& id, const Result<sim::setup::Setup>& s, const std::string& text) {
  const std::string fast = runDump(s, text, false), reference = runDump(s, text, true);
  CAM_EXPECT(fast == reference);
  if (fast != reference) std::printf("%s: fast and reference results differ\n", id.c_str());
}

}  // namespace

CAM_TEST(MachineFastPathHsim, EveryCaseSameAsReference) {
  auto m = hsim::loadManifest(&readWorkspaceFile);
  CAM_ASSERT(m.ok());
  int n = 0;
  for (const auto& c : m.value().faults) {
    compare(c.id, hsim::loadSetupForCase(&readWorkspaceFile, m.value(), c), c.programText);
    ++n;
  }
  for (const auto* c : m.value().allClean()) {
    compare(c->id, hsim::loadSetupForCase(&readWorkspaceFile, m.value(), *c), c->programText);
    ++n;
  }
  CAM_EXPECT(n > 30);
}
