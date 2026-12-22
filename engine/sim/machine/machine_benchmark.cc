// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation timing (package V4). Not a test; prints wall-clock times.
//   bazel run -c opt //engine/sim/machine:machine_benchmark [-- motions [reference|stream]]
// "reference": SimOptions::referencePath and the FCL fast paths off (the exact reference path);
// "stream": swept paths go to SimOptions::sweptPathSink (counted, not kept).
// Synthetic program: T1 facing passes over the vise_basic stock (feeds cut the stock, so the
// height map, stock refreshes, and confirmations all run), with a retract and rapid every
// 50 moves; default 100000 motions. Runs with the FCL CollisionWorld.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"

using namespace cam;
using namespace cam::sim::machine;

int main(int argc, char** argv) {
  const long long motions = argc > 1 ? std::atoll(argv[1]) : 100000;
  const auto setup = testing::viseSetup();
  const std::string text = testing::syntheticProgram(motions);
  const std::string mode = argc > 2 ? argv[2] : "";
  const bool reference = mode == "reference";
  const CollisionWorldFactory fcl = [reference] {
    return adapters::makeFclCollisionWorld(adapters::FclOptions{.fastPaths = !reference});
  };
  for (int run = 0; run < 2; ++run) {
    SimOptions opt;
    SimStats stats;
    opt.referencePath = reference;
    opt.stats = &stats;
    std::size_t streamed = 0;
    if (mode == "stream") opt.sweptPathSink = [&streamed](SweptPath&&) { ++streamed; };
    const auto t0 = std::chrono::steady_clock::now();
    auto r = runProgramOnMachine(setup, text, "", {}, fcl, opt);
    const auto t1 = std::chrono::steady_clock::now();
    if (!r.ok()) {
      std::printf("run failed: %s\n", r.error().message.c_str());
      return 1;
    }
    const double s = std::chrono::duration<double>(t1 - t0).count();
    std::size_t errors = 0;
    for (const auto& is : r.value().issues) errors += is.severity != Severity::kWarning;
    std::printf("run %d: %zu motions (%zu simulated), %s, %zu non-warning issues, %zu stock meshes, %.2f s "
                "(%.1f us/motion)\n",
                run + 1, r.value().interpretedMotions, r.value().simulatedMotions, runStatusName(r.value().status),
                errors, r.value().stockSnapshots.size(), s, 1e6 * s / static_cast<double>(r.value().interpretedMotions));
    std::printf("  level 1 skipped %lld sweeps, level 2 ran %lld, %lld stock uploads, %zu paths streamed\n",
                stats.level1Skipped, stats.level2Sweeps, stats.stockUploads, streamed);
    if (run == 0 && errors > 0)
      for (std::size_t i = 0; i < r.value().issues.size() && i < 10; ++i)
        std::printf("  line %d: %s\n", r.value().issues[i].line, r.value().issues[i].message.c_str());
  }
  return 0;
}
