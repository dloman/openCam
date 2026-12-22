// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Whole-result dumps of the machine simulation (package V4), for comparing two builds or the
// fast and reference paths. Not a test.
//   bazel run -c opt //engine/sim/machine:machine_result_dump -- OUT [motions] [reference|fast] [case id]
// Writes to OUT the canonical dump (result_dump.h) of every hsim manifest case (faults, clean,
// other clean) followed by the synthetic benchmark program with `motions` motions (default
// 20000; 0 skips it). "reference" runs with SimOptions::referencePath set and the FCL fast paths off.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/fault_set.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: machine_result_dump OUT [motions] [reference|fast] [case id]\n");
    return 2;
  }
  const long long motions = argc > 2 ? std::atoll(argv[2]) : 20000;
  SimOptions opt;
  const bool reference = argc > 3 && std::string(argv[3]) == "reference";
  opt.referencePath = reference;
  const CollisionWorldFactory fcl = [reference] {
    return adapters::makeFclCollisionWorld(adapters::FclOptions{.fastPaths = !reference});
  };
  std::string out;
  auto m = hsim::loadManifest(&readWorkspaceFile);
  if (!m.ok()) {
    std::fprintf(stderr, "manifest: %s\n", m.error().message.c_str());
    return 1;
  }
  const std::string only = argc > 4 ? argv[4] : "";
  auto run = [&](const std::string& id, const Result<sim::setup::Setup>& s, const std::string& text) {
    if (!only.empty() && id != only) return;
    out += "== " + id + "\n";
    if (!s.ok()) {
      out += "setup error: " + s.error().message + "\n";
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto r = runProgramOnMachine(s.value(), text, "", {}, fcl, opt);
    // Timing to stderr only; never in the dump.
    std::fprintf(stderr, "%-10s %8.3f s\n", id.c_str(),
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    out += r.ok() ? dumpResult(r.value()) : "run error: " + r.error().message + "\n";
  };
  for (const auto& c : m.value().faults) run(c.id, hsim::loadSetupForCase(&readWorkspaceFile, m.value(), c), c.programText);
  for (const auto* c : m.value().allClean())
    run(c->id, hsim::loadSetupForCase(&readWorkspaceFile, m.value(), *c), c->programText);
  if (motions > 0) run("synthetic", sim::machine::testing::viseSetup(), sim::machine::testing::syntheticProgram(motions));
  std::ofstream f(argv[1], std::ios::binary);
  f << out;
  std::printf("%zu bytes written to %s\n", out.size(), argv[1]);
  return f ? 0 : 1;
}
