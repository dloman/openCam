// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation timing (package V4). Not a test; prints wall-clock times.
//   bazel run -c opt //engine/sim/machine:machine_benchmark [-- motions]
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

namespace {

std::string syntheticProgram(long long motions) {
  std::string s = "%\nO0100\nG90 G17 G40 G49 G80 G21\nT1 M06\nG00 G90 G54 X-10. Y2. S8000 M03\nG43 H01 Z25. M08\n";
  long long n = 2;  // the two rapids above
  char buf[96];
  int k = 0;
  while (n < motions - 1) {
    // One pass: rapid to the start, down, then short feed steps along X across the stock.
    const double y = 7.0 + (k % 10) * 5.0;
    const double z = -0.2 * (1 + (k / 10) % 50);
    std::snprintf(buf, sizeof buf, "G00 X-10. Y%.3f\nG01 Z%.3f F2000.\n", y, z);
    s += buf;
    n += 2;
    for (int i = 0; i < 48 && n < motions - 1; ++i, ++n) {
      std::snprintf(buf, sizeof buf, "X%.3f\n", -10.0 + (i + 1) * 120.0 / 48.0);
      s += buf;
    }
    s += "G00 Z5.\n";
    ++n;
    ++k;
  }
  s += "M30\n%\n";
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  const long long motions = argc > 1 ? std::atoll(argv[1]) : 100000;
  const auto setup = testing::viseSetup();
  const std::string text = syntheticProgram(motions);
  const CollisionWorldFactory fcl = [] { return adapters::makeFclCollisionWorld(); };
  for (int run = 0; run < 2; ++run) {
    const auto t0 = std::chrono::steady_clock::now();
    auto r = runProgramOnMachine(setup, text, "", {}, fcl, {});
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
    if (run == 0 && errors > 0)
      for (std::size_t i = 0; i < r.value().issues.size() && i < 10; ++i)
        std::printf("  line %d: %s\n", r.value().issues[i].line, r.value().issues[i].message.c_str());
  }
  return 0;
}
