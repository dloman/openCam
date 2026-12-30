// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fixtures/fixtures.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/sim/verify/posted_program_check.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim;

namespace {
std::optional<ToolAssembly> fixtureTools(int n) {
  for (const Tool& t : {fixtures::flatEndMill10(), fixtures::spotDrill10(), fixtures::drill6_8(), fixtures::tapM8x1_25()})
    if (t.number == n) return t.assembly;
  return std::nullopt;
}
}  // namespace

CAM_TEST(PostedProgramCheck, FixtureContourIsCleanAndCuts) {
  stock::HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{-20, -20, -20}, {120, 80, 0}});
  CAM_ASSERT(base.ok());
  auto r = checkPostedProgram(::cam::testing::readDataFile("fixtures/gcode/haas_simple_contour.nc"), s, base.value(), fixtureTools, ::cam::sim::testdialect::haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  CAM_EXPECT(r.value().simulatedMotions > 10);
  auto t = s.topAt(r.value().finalStock, {50, -5});
  CAM_ASSERT(t.ok());
  CAM_EXPECT_NEAR(t.value(), -2.0, 1e-12);
}

CAM_TEST(PostedProgramCheck, FixtureDrillIsCleanAndReachesDepth) {
  stock::HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = checkPostedProgram(::cam::testing::readDataFile("fixtures/gcode/haas_peck_drill.nc"), s, base.value(), fixtureTools, ::cam::sim::testdialect::haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().issues.empty());
  for (Vec2 p : {Vec2{15.25, 15.25}, Vec2{85.25, 45.25}}) {
    auto t = s.topAt(r.value().finalStock, p);
    CAM_ASSERT(t.ok());
    CAM_EXPECT(t.value() < -17.5);   // drilled to about Z-18 at the hole axis
  }
}

CAM_TEST(PostedProgramCheck, InjectedRapidIntoStockIsFoundOnItsLine) {
  // Line 6 rapids straight down into the part after the tool is at Z5.
  const std::string prog =
      "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n";
  stock::HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = checkPostedProgram(prog, s, base.value(), fixtureTools, ::cam::sim::testdialect::haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().issues.size() == 1);
  CAM_EXPECT(r.value().issues[0].kind == ProgramIssue::Kind::kRapidIntoStock);
  CAM_EXPECT(r.value().issues[0].line == 6);
}

CAM_TEST(PostedProgramCheck, UnknownToolIsReported) {
  const std::string prog = "T9 M06\nG00 G90 X10. Y10. Z5.\nG01 Z-1. F100\nM30\n";
  stock::HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = checkPostedProgram(prog, s, base.value(), fixtureTools, ::cam::sim::testdialect::haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_ASSERT(!r.value().issues.empty());
  CAM_EXPECT(r.value().issues[0].kind == ProgramIssue::Kind::kUnknownTool);
}

CAM_TEST(PostedProgramCheck, InterpreterErrorsPropagate) {
  stock::HeightMapStock s(0.5);
  auto base = s.createBox(Box3{{0, 0, -20}, {100, 60, 0}});
  CAM_ASSERT(base.ok());
  auto r = checkPostedProgram("G187\n", s, base.value(), fixtureTools, ::cam::sim::testdialect::haasTestOptions());
  CAM_EXPECT(!r.ok());
}
