// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Native tests of the hsim C API (the same code the WebAssembly build runs). The result JSON is
// checked by exact substrings: the writer is deterministic.
#include <string>

#include "app/core_api/web/hsim_api.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace {

std::string run(const std::string& program, const std::string& setup) { return hsim_run(program.c_str(), setup.c_str()); }

bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

std::string contourSetup() { return cam::testing::readDataFile("app/web/examples/haas_simple_contour.setup.json"); }

constexpr const char* kSmallSetup =
    R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,-20],"max":[100,60,0]},)"
    R"("tools":[{"number":1,"shape":"flat","diameter":10,"fluteLength":22,"stickout":35,)"
    R"("holder":{"diameter":63.5,"length":60}}]})";

}  // namespace

CAM_TEST(HsimApi, Version) { CAM_EXPECT(hsim_api_version() == HSIM_API_VERSION); }

CAM_TEST(HsimApi, FixtureContourIsVerified) {
  const std::string out = run(cam::testing::readDataFile("fixtures/gcode/haas_simple_contour.nc"), contourSetup());
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"issues\":[]"));
  // 17 motions: XY rapid, G43 Z25, Z5, plunge, 11 contour moves (lead-in line + arc, 4 sides,
  // 4 corners, exit arc), Z25 retract, G28 return.
  CAM_EXPECT(has(out, "\"motionCount\":17"));
  CAM_EXPECT(has(out, "\"programNumber\":\"1001\""));
}

CAM_TEST(HsimApi, FixturePeckDrillIsVerified) {
  const std::string out = run(cam::testing::readDataFile("fixtures/gcode/haas_peck_drill.nc"),
                              cam::testing::readDataFile("app/web/examples/haas_peck_drill.setup.json"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, OutputIsDeterministic) {
  const std::string prog = cam::testing::readDataFile("fixtures/gcode/haas_simple_contour.nc");
  const std::string a = run(prog, contourSetup());
  const std::string b = run(prog, contourSetup());
  CAM_EXPECT(a == b);
}

CAM_TEST(HsimApi, UnknownCodeCannotVerifyWithLine) {
  const std::string out = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"line\":4,"));
  CAM_EXPECT(has(out, "\"motions\":[]"));
}

CAM_TEST(HsimApi, RapidIntoStockIsAnIssueOnItsLine) {
  const std::string out =
      run("%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"line\":6,"));
}

CAM_TEST(HsimApi, MissingLengthCompensationCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nZ5.\nG01 Z-1. F100.\nG00 Z25.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"length_comp\",\"severity\":\"cannot_verify\",\"line\":3,"));
}

CAM_TEST(HsimApi, WrongLengthOffsetCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H02 Z5.\nG00 Z25.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "H2 used with tool T1"));
}

CAM_TEST(HsimApi, NoToolChangeBeforeFirstMoveCannotVerify) {
  // Z is wherever the operator left it: the first XY rapid is not provably clear.
  const std::string out = run("G00 G90 G54 X50. Y30.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"unknown_position\",\"severity\":\"cannot_verify\",\"line\":1,"));
}

CAM_TEST(HsimApi, G28AtProgramStartIsAccepted) {
  const std::string out =
      run("G28 G91 Z0.\nG90\nT1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n",
          kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, IncrementalZFromUnknownHeightCannotVerify) {
  const std::string out = run("T1 M06\nG91 G00 Z-100.\nG90\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"unknown_position\",\"severity\":\"cannot_verify\",\"line\":2,"));
}

CAM_TEST(HsimApi, LowFirstRapidCannotVerify) {
  // Lowering from tool-change height to below the stock top at an XY the program has not set.
  const std::string out = run("T1 M06\nG43 H01 Z-5.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
}

CAM_TEST(HsimApi, OtherWorkOffsetCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G55 X50. Y30.\nG43 H01 Z25.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"work_offset\""));
}

CAM_TEST(HsimApi, UnknownToolCannotVerify) {
  const std::string out = run("T9 M06\nG00 G90 G54 X10. Y10.\nG43 H09 Z5.\nG01 Z-1. F100.\nM30\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"unknown_tool\""));
}

CAM_TEST(HsimApi, MissingM30IsAWarning) {
  const std::string out = run("T1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\n", kSmallSetup);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"severity\":\"warning\""));
}

CAM_TEST(HsimApi, BadSetupCannotVerify) {
  CAM_EXPECT(has(run("M30\n", "{"), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(run("M30\n", R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,0],"max":[1,1,1]},)"
                              R"("tools":[],"colour":"red"})"),
                 "unknown key \\\"colour\\\""));
  // Drills need a tip angle: no silent default.
  CAM_EXPECT(has(run("M30\n", R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,0],"max":[1,1,1]},)"
                              R"("tools":[{"number":3,"shape":"drill","diameter":6.8,"fluteLength":40,)"
                              R"("stickout":50,"holder":{"diameter":40,"length":60}}]})"),
                 "tipAngle"));
  CAM_EXPECT(has(run("M30\n", R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,0],"max":[1,1,1]},"tools":[],"tools":[]})"),
                 "duplicate key"));
}

CAM_TEST(HsimApi, NullInputCannotVerify) {
  CAM_EXPECT(has(hsim_run(nullptr, "{}"), "\"status\":\"cannot verify\""));
}
