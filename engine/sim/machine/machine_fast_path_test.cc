// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4): the fast paths (level-1 "far away" test, lazy stock upload,
// FCL adapter fast paths) give exactly the result of the reference path
// (SimOptions::referencePath, FclOptions::fastPaths = false): every issue, position, contact
// point, swept path and stock snapshot, compared through dumpResult(). Programs: the benchmark
// program, seeded random programs over the vise setup (cuts, rapids into stock and jaws, arcs,
// tool changes), and bodies placed exactly at the level-1 boundary. Also the progress callback
// and the swept-path sink, which must not change the result.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {

CollisionWorldFactory fcl(bool fast) {
  return [fast] { return adapters::makeFclCollisionWorld(adapters::FclOptions{.fastPaths = fast}); };
}

struct Pair {
  std::string fast, reference;
  SimStats stats;
};

Pair both(const setup::Setup& s, const std::string& text, SimOptions o = {}) {
  Pair p;
  o.referencePath = false;
  o.stats = &p.stats;
  auto f = runText(s, text, fcl(true), o);
  o.referencePath = true;
  o.stats = nullptr;
  auto r = runText(s, text, fcl(false), o);
  p.fast = f.ok() ? dumpResult(f.value()) : "error: " + f.error().message;
  p.reference = r.ok() ? dumpResult(r.value()) : "error: " + r.error().message;
  return p;
}

void expectSame(const Pair& p, const std::string& what) {
  CAM_EXPECT(p.fast == p.reference);
  if (p.fast != p.reference) {
    std::size_t k = 0;
    while (k < p.fast.size() && k < p.reference.size() && p.fast[k] == p.reference[k]) ++k;
    const std::size_t from = k > 200 ? k - 200 : 0;
    std::printf("%s: fast and reference results differ at byte %zu:\n  fast: ...%s\n  ref:  ...%s\n", what.c_str(), k,
                p.fast.substr(from, 400).c_str(), p.reference.substr(from, 400).c_str());
  }
}

// Deterministic generator (no std distributions: their output is not specified).
struct Lcg {
  std::uint64_t s;
  double unit() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * (1.0 / 9007199254740992.0);
  }
  double in(double lo, double hi) { return lo + (hi - lo) * unit(); }
};

std::string num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.3f", v);
  return b;
}

// A random program over the vise setup: tools 1, 3, 5; rapids above and into the stock and the
// jaws; plunges; straight and arc feeds inside and outside the stock.
std::string randomProgram(std::uint64_t seed, int moves) {
  Lcg g{seed};
  std::vector<std::string> lines = {"O0003", "G90 G17 G40 G49 G80 G21"};
  const int tools[3] = {1, 3, 5};
  int tool = 0;
  double x = 0, y = 0;   // program position (rounded as written)
  auto rnd = [](double v) { return std::round(v * 1000.0) / 1000.0; };
  for (int k = 0; k < moves; ++k) {
    if (k % 25 == 0) {
      tool = tools[static_cast<int>(g.unit() * 3) % 3];
      x = rnd(g.in(-20, 120));
      y = rnd(g.in(-10, 70));
      lines.push_back("T" + std::to_string(tool) + " M06");
      lines.push_back("G00 G90 G54 X" + num(x) + " Y" + num(y) + " S8000 M03");
      lines.push_back("G43 H0" + std::to_string(tool) + " Z25. M08");
      continue;
    }
    const double r = g.unit();
    if (r < 0.25) {
      x = rnd(g.in(-25, 125));
      y = rnd(g.in(-15, 75));
      lines.push_back("G00 X" + num(x) + " Y" + num(y) + " Z" + num(g.in(-3, 25)));
    } else if (r < 0.45) {
      lines.push_back("G01 Z" + num(g.in(-12, 3)) + " F800.");
    } else if (r < 0.8) {
      x = rnd(g.in(-15, 115));
      y = rnd(g.in(-8, 68));
      lines.push_back("G01 X" + num(x) + " Y" + num(y) + " F1500.");
    } else if (r < 0.9) {
      // Arc about a centre at a random offset; the end point lies on the circle.
      const double i = rnd(g.in(-12, 12)), j = rnd(g.in(-12, 12));
      const double rad = std::hypot(i, j), a = g.in(0, 6.283185307179586);
      if (rad < 1.0) continue;
      const double ex = rnd(x + i + rad * std::cos(a)), ey = rnd(y + j + rad * std::sin(a));
      lines.push_back(std::string(g.unit() < 0.5 ? "G02" : "G03") + " X" + num(ex) + " Y" + num(ey) + " I" + num(i) +
                      " J" + num(j) + " F1200.");
      x = ex;
      y = ey;
    } else {
      lines.push_back("G00 Z25.");
    }
  }
  lines.push_back("G00 Z25.");
  lines.push_back("M30");
  return program(lines);
}

}  // namespace

CAM_TEST(MachineFastPath, BenchmarkProgramSameAsReference) {
  const Pair p = both(viseSetup(), syntheticProgram(3000));
  expectSame(p, "synthetic");
  // Level 1 must actually be doing the work here (most sweeps skipped).
  std::printf("synthetic 3000: level 1 skipped %lld sweeps, level 2 ran %lld, %lld stock uploads\n",
              p.stats.level1Skipped, p.stats.level2Sweeps, p.stats.stockUploads);
  CAM_EXPECT(p.stats.level1Skipped > 4 * p.stats.level2Sweeps);
}

CAM_TEST(MachineFastPath, RandomProgramsSameAsReference) {
  long long skipped = 0, swept = 0;
  for (std::uint64_t seed = 1; seed <= 8; ++seed) {
    const Pair p = both(viseSetup(), randomProgram(seed, 60));
    expectSame(p, "random program seed " + std::to_string(seed));
    skipped += p.stats.level1Skipped;
    swept += p.stats.level2Sweeps;
  }
  CAM_EXPECT(skipped > 0 && swept > 0);   // both levels exercised
}

// Positioning feed set so the random programs' F1200 arcs and F1500 lines are positioning
// moves (checked as rapids against the stock, many of them through it) and the F800 plunges
// stay cuts: fast and reference paths agree.
CAM_TEST(MachineFastPath, PositioningFeedRandomProgramsSameAsReference) {
  auto s = viseSetup();
  s.machine.shopRules.positioningFeed = 1200.0;
  long long skipped = 0, swept = 0;
  int positioningIssues = 0;
  for (std::uint64_t seed = 1; seed <= 6; ++seed) {
    const Pair p = both(s, randomProgram(seed, 60));
    expectSame(p, "positioning feed, random program seed " + std::to_string(seed));
    skipped += p.stats.level1Skipped;
    swept += p.stats.level2Sweeps;
    for (std::size_t at = p.fast.find("positioning feed"); at != std::string::npos; at = p.fast.find("positioning feed", at + 1))
      ++positioningIssues;
  }
  CAM_EXPECT(skipped > 0 && swept > 0);
  CAM_EXPECT(positioningIssues > 0);   // the new rule fired
}

CAM_TEST(MachineFastPath, ArcsAndSmallStockResolutionSameAsReference) {
  SimOptions o;
  o.stockResolution = 0.5;
  o.stockRefreshVolume = 200.0;   // many stock refreshes (lazy uploads)
  o.stockCommitMotions = 7;
  expectSame(both(viseSetup(), randomProgram(99, 80), o), "random program, frequent refreshes");
}

// A fixture placed so the tool passes it at exactly the near-miss clearance, at exactly the
// clearance + level-1 margin (0.1 mm), and just beyond: level 1 may skip only the last, and
// the results equal the reference path's in every case.
CAM_TEST(MachineFastPath, FixtureAtTheLevelOneBoundary) {
  const double clearance = 2.0, margin = 0.1;
  struct Case {
    double gap;
    int nearMiss;      // expected near-miss warning: 1 yes, 0 no, -1 either (exactly at the
                       // clearance the tessellation decides)
  };
  const Case cases[] = {{clearance - 0.05, 1}, {clearance, -1}, {clearance + margin, 0},
                        {clearance + margin + 1e-3, 0}, {clearance + 0.5, 0}};
  for (const Case& c : cases) {
    auto s = viseSetup();
    // T1 (radius 5) feeds along X at Y30, Z5 (above the stock); a block's -Y face sits at
    // Y = 30 + 5 + gap, from Z0 to Z20.
    setup::FixtureSpec f;
    f.name = "test block";
    f.kind = setup::FixtureKind::kClamp;
    f.shape.kind = setup::ShapeKind::kBox;
    f.shape.box = Box3{{20, 35 + c.gap, 0}, {80, 50 + c.gap, 20}};
    s.job.fixtures.push_back(f);
    const std::string text = program({"O0004", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X0. Y30. S8000 M03",
                                      "G43 H01 Z25. M08", "G00 Z5.", "G01 X100. F1000.", "G00 Z25.", "M30"});
    SimOptions o;
    o.nearMissClearance = clearance;
    const Pair p = both(s, text, o);
    expectSame(p, "gap " + num(c.gap));
    const bool warned = p.fast.find("near_miss\" \"warning\" \"\" 8") != std::string::npos;
    if (c.nearMiss >= 0) CAM_EXPECT(warned == (c.nearMiss == 1));
    if (c.nearMiss >= 0 && warned != (c.nearMiss == 1)) std::printf("gap %.4f: near miss %s\n", c.gap, warned ? "reported" : "missing");
  }
}

// The same at the stock: the tool rapids over the stock top at exactly clearance + margin, so
// level 1's height test must hand it to level 2; slightly higher it may skip it.
CAM_TEST(MachineFastPath, StockAtTheLevelOneBoundary) {
  for (const double z : {0.0, 1.0, 2.0, 2.1, 2.1001, 2.5, 10.0}) {
    const std::string text = program({"O0005", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X-20. Y30. S8000 M03",
                                      "G43 H01 Z25. M08", "G00 Z" + num(z), "G00 X120.", "G00 Z25.", "M30"});
    expectSame(both(viseSetup(), text), "rapid over the stock at Z" + num(z));
  }
}

// The same with a positioning-feed G1 over the stock top instead of a rapid.
CAM_TEST(MachineFastPath, PositioningFeedAtTheLevelOneBoundary) {
  auto s = viseSetup();
  s.machine.shopRules.positioningFeed = 3000.0;
  for (const double z : {-0.5, 0.0, 1.0, 2.0, 2.1, 2.1001, 2.5, 10.0}) {
    const std::string text = program({"O0005", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X-20. Y30. S8000 M03",
                                      "G43 H01 Z25. M08", "G00 Z" + num(z), "G01 X120. Y35. F3000.", "G00 Z25.", "M30"});
    const Pair p = both(s, text);
    expectSame(p, "positioning feed over the stock at Z" + num(z));
    CAM_EXPECT((p.fast.find("rapid_into_stock") != std::string::npos) == (z < 0));
  }
}

CAM_TEST(MachineFastPath, ProgressCallbackObservesOnly) {
  const auto s = viseSetup();
  const std::string text = randomProgram(5, 40);
  auto plain = runText(s, text, fcl(true));
  CAM_ASSERT(plain.ok());
  std::vector<std::pair<std::size_t, std::size_t>> calls;
  SimOptions o;
  o.progress = [&calls](std::size_t done, std::size_t total) { calls.push_back({done, total}); };
  auto withProgress = runText(s, text, fcl(true), o);
  CAM_ASSERT(withProgress.ok());
  CAM_EXPECT(dumpResult(plain.value()) == dumpResult(withProgress.value()));
  const std::size_t n = plain.value().interpretedMotions;
  CAM_ASSERT(n > 0);
  CAM_EXPECT(calls.size() == n + 1);
  for (std::size_t k = 0; k < calls.size(); ++k) {
    CAM_EXPECT(calls[k].second == n);
    CAM_EXPECT(calls[k].first == std::min(k + 1, n));
  }
}

CAM_TEST(MachineFastPath, SweptPathSinkStreamsTheSamePaths) {
  const auto s = viseSetup();
  const std::string text = randomProgram(6, 40);
  auto plain = runText(s, text, fcl(true));
  CAM_ASSERT(plain.ok());
  MachineSimResult streamedPaths;
  SimOptions o;
  o.sweptPathSink = [&streamedPaths](SweptPath&& p) { streamedPaths.sweptPaths.push_back(std::move(p)); };
  auto streamed = runText(s, text, fcl(true), o);
  CAM_ASSERT(streamed.ok());
  CAM_EXPECT(streamed.value().sweptPaths.empty());
  MachineSimResult rebuilt = streamed.value();
  rebuilt.sweptPaths = std::move(streamedPaths.sweptPaths);
  CAM_EXPECT(dumpResult(rebuilt) == dumpResult(plain.value()));
}
