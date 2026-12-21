// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Native tests of the hsim C API (the same code the WebAssembly build runs), with the V7 fixture
// files (fixtures/hsim). The result JSON is checked by exact substrings: the writer is
// deterministic.
#include <string>
#include <vector>

#include "app/core_api/web/hsim_api.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace {

std::string file(const std::string& path) { return cam::testing::readDataFile(path); }
std::string testMachine() { return file("fixtures/hsim/machines/test_vmc.machine.json"); }
std::string shopMachine() { return file("fixtures/hsim/machines/shop_haas_vmc.machine.json"); }
std::string viseJob() { return file("fixtures/hsim/jobs/vise_basic.job.json"); }

struct Sub {
  std::string name, text;
};

std::string run(const std::string& machine, const std::string& job, const std::string& program,
                const std::vector<Sub>& subs = {}) {
  std::vector<const char*> names, texts;
  for (const Sub& s : subs) {
    names.push_back(s.name.c_str());
    texts.push_back(s.text.c_str());
  }
  return hsim_run(machine.c_str(), job.c_str(), program.c_str(), static_cast<int32_t>(subs.size()),
                  subs.empty() ? nullptr : names.data(), subs.empty() ? nullptr : texts.data());
}
std::string run(const std::string& program) { return run(testMachine(), viseJob(), program); }

bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

// Replaces the one occurrence of `from` (the test fails if there is not exactly one).
std::string edit(std::string text, const std::string& from, const std::string& to) {
  const auto at = text.find(from);
  if (at == std::string::npos || text.find(from, at + 1) != std::string::npos) {
    ::cam::testing::reportFailure(__FILE__, __LINE__, "edit: not exactly one '" + from + "'");
    return text;
  }
  return text.replace(at, from.size(), to);
}

constexpr const char* kRapidIntoStock =
    "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n";

}  // namespace

CAM_TEST(HsimApi, Version) { CAM_EXPECT(hsim_api_version() == 2); }

CAM_TEST(HsimApi, FixtureContourIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"issues\":[]"));
  // 17 motions: XY rapid, G43 Z25, Z5, plunge, 11 contour moves (lead-in line + arc, 4 sides,
  // 4 corners, exit arc), Z25 retract, G28 return.
  CAM_EXPECT(has(out, "\"motionCount\":17"));
  CAM_EXPECT(has(out, "\"programNumber\":\"1001\""));
  CAM_EXPECT(has(out, "\"programs\":[\"\"]"));
  CAM_EXPECT(has(out, "\"machineId\":\"test-vmc-synthetic\""));
  CAM_EXPECT(has(out, "\"setupWcs\":\"G54\",\"workOffset\":[-350,-200,-400],\"placeholders\":[]"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"vise_jaw\",\"shape\":\"box\",\"min\":[-30,-20,-100]"));
  CAM_EXPECT(has(out, "\"stock\":{\"min\":[0,0,-20],\"max\":[100,60,0]}"));
}

CAM_TEST(HsimApi, FixturePeckDrillIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_peck_drill.nc"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, OutputIsDeterministic) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  CAM_EXPECT(run(prog) == run(prog));
  const std::string job = edit(viseJob(), "\"machine_id\": \"test-vmc-synthetic\"", "\"machine_id\": \"shop-haas-vmc\"");
  CAM_EXPECT(run(shopMachine(), job, prog) == run(shopMachine(), job, prog));
}

CAM_TEST(HsimApi, PlaceholderMachineCannotVerifyAndListsPlaceholders) {
  const std::string job = edit(viseJob(), "\"machine_id\": \"test-vmc-synthetic\"", "\"machine_id\": \"shop-haas-vmc\"");
  const std::string out = run(shopMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"summary\":\"PLACEHOLDER machine file: "));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"placeholder_data\",\"severity\":\"cannot_verify\","
                      "\"program\":\"\",\"line\":0,\"message\":\"machine value "));
  CAM_EXPECT(has(out, "\"machineId\":\"shop-haas-vmc\""));
  CAM_EXPECT(has(out, "\"placeholders\":[{\"field\":"));
  CAM_EXPECT(!has(out, "machine_mismatch"));
}

CAM_TEST(HsimApi, JobForAnotherMachineCannotVerify) {
  const std::string out = run(shopMachine(), viseJob(), file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"machine_mismatch\",\"severity\":\"error\""));
}

CAM_TEST(HsimApi, MissingToolIsAPrerunErrorAndCannotVerify) {
  const std::string out = run("T9 M06\nG00 G90 G54 X10. Y10.\nG43 H09 Z5.\nG01 Z-1. F100.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"unknown_tool\",\"severity\":\"error\",\"program\":\"\",\"line\":1,"));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"missing_length_offset\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
}

CAM_TEST(HsimApi, LengthOffsetNotSetIsAPrerunError) {
  const std::string job = edit(viseJob(), "\"5\": {\"geometry\": 60.0, \"wear\": 0.0},\n", "");
  const std::string out =
      run(testMachine(), job, "T5 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H05 Z25.\nG00 Z30.\nG28 G91 Z0.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"missing_length_offset\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":3,\"message\":\"H5 is not set in the job\"}"));
}

CAM_TEST(HsimApi, WorkOffsetOutsideTravelIsAPrerunError) {
  const std::string job = edit(viseJob(), "\"G54\": [-350.0, -200.0, -400.0]", "\"G54\": [-850.0, -200.0, -400.0]");
  const std::string out = run(testMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"work_offset_outside_travel\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":0,\"message\":\"G54 X-850 is outside X travel [-762, 0]\"}"));
}

CAM_TEST(HsimApi, WrongHForTheToolIsAPrerunError) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H02 Z5.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"length_offset_not_tool\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
  CAM_EXPECT(has(out, "H2 used with tool T1"));  // the simulation stage says the same
}

CAM_TEST(HsimApi, UnknownCodeCannotVerifyWithLine) {
  const std::string out = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":4,"));
  CAM_EXPECT(has(out, "\"motions\":[]"));
}

CAM_TEST(HsimApi, RapidIntoStockIsAnIssueOnItsLine) {
  const std::string out = run(kRapidIntoStock);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"program\":\"\",\"line\":6,"));
}

CAM_TEST(HsimApi, MissingLengthCompensationCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nZ5.\nG01 Z-1. F100.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"length_comp\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":3,"));
}

CAM_TEST(HsimApi, NoToolChangeBeforeFirstMoveCannotVerify) {
  // Z is wherever the operator left it: the first XY rapid is not provably clear.
  const std::string out = run("G00 G90 G54 X50. Y30.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"unknown_position\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":1,"));
}

CAM_TEST(HsimApi, G28AtProgramStartIsAccepted) {
  const std::string out =
      run("G28 G91 Z0.\nG90\nT1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, IncrementalZFromUnknownHeightCannotVerify) {
  const std::string out = run("T1 M06\nG91 G00 Z-100.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"unknown_position\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":2,"));
}

CAM_TEST(HsimApi, LowFirstRapidCannotVerify) {
  // Lowering from tool-change height to below the stock top at an XY the program has not set.
  CAM_EXPECT(has(run("T1 M06\nG43 H01 Z-5.\nM30\n"), "\"status\":\"cannot verify\""));
}

CAM_TEST(HsimApi, OtherWorkOffsetCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G55 X50. Y30.\nG43 H01 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"missing_work_offset\",\"severity\":\"error\",\"program\":\"\",\"line\":2,"));
  CAM_EXPECT(has(out, "\"kind\":\"work_offset\",\"severity\":\"cannot_verify\""));
}

CAM_TEST(HsimApi, MissingM30IsAWarning) {
  const std::string out = run("T1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\n");
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"severity\":\"warning\""));
}

CAM_TEST(HsimApi, SubprogramsAreMatchedByFileName) {
  const std::string job =
      edit(viseJob(), "\"subprograms\": []", "\"subprograms\": [{\"number\": 1000, \"path\": \"subs/O1000.nc\"}]");
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nM98 P1000\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n%\n";
  const std::string sub = "%\nO1000\nG00 Z5.\nG01 Z-1. F100.\nG00 Z25.\nM99\n%\n";

  // Not opened: not simulated, cannot verify.
  std::string out = run(testMachine(), job, main);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_missing\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":0,"
                      "\"message\":\"subprogram O1000 (subs/O1000.nc) is listed in the job but its file was not opened\""));

  // Opened (a path is allowed; the last component must match): simulated, motions carry the
  // program index, and the run still cannot be verified (G43 not tracked through calls).
  out = run(testMachine(), job, main, {{"C:\\nc\\O1000.nc", sub}});
  CAM_EXPECT(has(out, "\"programs\":[\"\",\"O1000\"]"));
  CAM_EXPECT(has(out, ",0,0,0,1]"));  // a motion from O1000: plane XY, cw, not a cycle, program 1
  CAM_EXPECT(has(out, "\"kind\":\"length_comp\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":6,"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(!has(out, "subprogram_missing"));

  // The same name twice is ambiguous; a file the job does not list is a warning.
  out = run(testMachine(), job, main, {{"O1000.nc", sub}, {"a/O1000.nc", sub}});
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_ambiguous\""));
  out = run(testMachine(), job, main, {{"O1000.nc", sub}, {"O2000.nc", sub}});
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_not_in_job\",\"severity\":\"warning\""));
}

CAM_TEST(HsimApi, SubprogramNotSuppliedCannotVerifyOnItsLine) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H01 Z25.\nM98 P2000\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":4,"));
  CAM_EXPECT(has(out, "O2000 was not supplied with the job"));
}

CAM_TEST(HsimApi, StlBodyCannotVerify) {
  const std::string machine = edit(testMachine(),
                                   "\"shape\": \"cylinder\", \"base_center\": [0, 0, 0], \"axis\": [0, 0, 1], \"radius\": 70, \"length\": 120",
                                   "\"shape\": \"stl\", \"path\": \"nose.stl\", \"placement\": {\"origin\": [0, 0, 0], "
                                   "\"x\": [1, 0, 0], \"y\": [0, 1, 0]}");
  const std::string out = run(machine, viseJob(), file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"stl_not_supported\",\"severity\":\"cannot_verify\""));
}

CAM_TEST(HsimApi, BadFilesCannotVerify) {
  CAM_EXPECT(has(run("{", viseJob(), "M30\n"), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(run("{", viseJob(), "M30\n"), "\"kind\":\"machine_file\""));
  CAM_EXPECT(has(run(testMachine(), "not json", "M30\n"), "\"kind\":\"job_file\""));
  // Strict reader: unknown keys are errors.
  const std::string job = edit(viseJob(), "\"setup_wcs\": \"G54\",", "\"setup_wcs\": \"G54\", \"colour\": \"red\",");
  const std::string out = run(testMachine(), job, "M30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "colour"));
  // Version 1 setup JSON is retired.
  CAM_EXPECT(has(run(testMachine(), R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,0],"max":[1,1,1]},"tools":[]})",
                     "M30\n"),
                 "\"kind\":\"job_file\""));
}

CAM_TEST(HsimApi, NullInputCannotVerify) {
  CAM_EXPECT(has(hsim_run(nullptr, "{}", "M30\n", 0, nullptr, nullptr), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(hsim_run("{}", "{}", "M30\n", 1, nullptr, nullptr), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(hsim_run("{}", "{}", "M30\n", -1, nullptr, nullptr), "bad subprogram file list"));
}
