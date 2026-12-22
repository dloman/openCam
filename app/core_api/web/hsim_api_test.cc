// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Native tests of the hsim C API version 3 (the same code the WebAssembly build runs), with the V7
// fixture files (fixtures/hsim). The result JSON is checked by exact substrings (the writer is
// deterministic); the binary blob through the "binary" array table.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

// Rapid down beside the part into the fixed jaw (top Z-5): fixture contact on line 8.
constexpr const char* kFixtureContact =
    "%\nO2\nG90 G17 G40 G49 G80 G21\nT1 M06\nG00 G90 G54 X-40. Y-10. S8000 M03\nG43 H01 Z25. M08\n"
    "G00 Z-8.\nG00 X-20.\nG00 Z25.\nM30\n%\n";

// One typed array of the last result's blob, located through the JSON "binary" table.
struct ArrayRef {
  std::string type;
  std::size_t offset = 0, length = 0;
  bool found = false;
};
ArrayRef arrayRef(const std::string& out, const std::string& name) {
  ArrayRef r;
  const std::string key = "{\"name\":\"" + name + "\",\"type\":\"";
  const auto at = out.find(key);
  if (at == std::string::npos) return r;
  const char* p = out.c_str() + at + key.size();
  const char* q = std::strchr(p, '"');
  r.type.assign(p, q);
  const char* off = std::strstr(q, "\"offset\":");
  const char* len = std::strstr(q, "\"length\":");
  r.offset = std::strtoull(off + 9, nullptr, 10);
  r.length = std::strtoull(len + 9, nullptr, 10);
  r.found = true;
  return r;
}
template <typename T>
std::vector<T> readArray(const std::string& out, const std::string& name) {
  const ArrayRef r = arrayRef(out, name);
  std::vector<T> v(r.length);
  if (r.found && r.length && hsim_result_data() && r.offset + r.length * sizeof(T) <= hsim_result_data_size())
    std::memcpy(v.data(), hsim_result_data() + r.offset, r.length * sizeof(T));
  return v;
}

}  // namespace

CAM_TEST(HsimApi, Version) { CAM_EXPECT(hsim_api_version() == 3); }

CAM_TEST(HsimApi, FixtureContourIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"apiVersion\":3,\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"engineStatus\":\"verified\""));
  CAM_EXPECT(has(out, "\"issues\":[]"));
  // 17 motions: XY rapid, G43 Z25, Z5, plunge, 11 contour moves (lead-in line + arc, 4 sides,
  // 4 corners, exit arc), Z25 retract, G28 return. All simulated by V4.
  CAM_EXPECT(has(out, "\"motionCount\":17,\"simulatedMotions\":17"));
  CAM_EXPECT(has(out, "\"programNumber\":\"1001\""));
  CAM_EXPECT(has(out, "\"programs\":[\"\"]"));
  CAM_EXPECT(has(out, "\"machineId\":\"test-vmc-synthetic\""));
  CAM_EXPECT(has(out, "\"setupWcs\":\"G54\",\"workOffset\":[-350,-200,-400],\"placeholders\":[]"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"vise_jaw\",\"shape\":\"box\",\"min\":[-30,-20,-100]"));
  CAM_EXPECT(has(out, "\"stock\":{\"min\":[0,0,-20],\"max\":[100,60,0]}"));
  CAM_EXPECT(has(out, "the move to the tool-change position at the first M06 (line 6)"));  // V4 assumption
}

CAM_TEST(HsimApi, CleanRunCarriesMotionsTimelineAndMeshes) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_ASSERT(hsim_result_data() != nullptr);
  CAM_EXPECT(has(out, "\"binary\":{\"byteLength\":" + std::to_string(hsim_result_data_size()) + ","));
  // Per-motion arrays.
  const auto line = readArray<std::int32_t>(out, "motion/line");
  const auto kind = readArray<std::uint8_t>(out, "motion/kind");
  const auto to = readArray<float>(out, "motion/to");
  const auto t0 = readArray<double>(out, "motion/t0");
  const auto t1 = readArray<double>(out, "motion/t1");
  CAM_ASSERT(line.size() == 17 && kind.size() == 17 && to.size() == 51 && t1.size() == 17);
  CAM_EXPECT(line[0] == 7 && line[3] == 10 && line[16] == 24);
  CAM_EXPECT(kind[3] == 1 && kind[5] == 2 && kind[16] == 3);   // plunge, first arc, G28
  CAM_EXPECT(to[3 * 3 + 2] == -2.0f);                          // G01 Z-2.
  for (std::size_t i = 0; i < 17; ++i) CAM_EXPECT(t1[i] >= t0[i] && (i == 0 || t0[i] >= t1[i - 1]));
  // Plunge G01 Z-2. F300 from Z5: 7 mm at 300 mm/min = 1.4 s.
  CAM_EXPECT_NEAR(t1[3] - t0[3], 1.4, 1e-9);
  // Timeline: joint values. The plunge ends at machine Z = -2 + G54 Z -400 + H1 95 = -307;
  // X = -10 - 350 after the lead-in; the program ends with Z at machine home.
  const auto jto = readArray<float>(out, "timeline/to");
  const auto jmotion = readArray<std::int32_t>(out, "timeline/motion");
  const auto jkind = readArray<std::uint8_t>(out, "timeline/kind");
  const auto jtool = readArray<std::int32_t>(out, "timeline/tool");
  CAM_ASSERT(!jmotion.empty() && jto.size() == 3 * jmotion.size());
  bool plunge = false;
  for (std::size_t k = 0; k < jmotion.size(); ++k)
    if (jmotion[k] == 3) plunge = std::fabs(jto[3 * k + 2] - (-307.0f)) < 1e-3f && std::fabs(jto[3 * k] - (-365.0f)) < 1e-3f;
  CAM_EXPECT(plunge);
  CAM_EXPECT(jto[jto.size() - 1] == 0.0f);
  CAM_EXPECT(jkind[0] == 5 && jtool[0] == 1);   // M06 swap first (Z already at tool change height)
  CAM_EXPECT(has(out, "\"toolChanges\":[{\"time\":0,\"nextMotion\":0,\"tool\":1,\"previousTool\":0,\"program\":\"\",\"line\":6}]"));
  // Meshes: machine body, fixtures, tool parts, stock snapshots (initial and final).
  CAM_EXPECT(has(out, "{\"name\":\"spindle_nose\",\"kind\":\"spindle\",\"subKind\":\"\",\"link\":\"head\",\"mesh\":\"body/0\"}"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"fixture\",\"subKind\":\"vise_jaw\",\"link\":\"table\""));
  CAM_EXPECT(has(out, "\"parts\":[{\"part\":\"flutes\",\"mesh\":\"tool/1/flutes\"},{\"part\":\"shank\",\"mesh\":\"tool/1/shank\"},"
                      "{\"part\":\"holder\",\"mesh\":\"tool/1/holder\"}]"));
  CAM_EXPECT(has(out, "\"reason\":\"initial\""));
  CAM_EXPECT(has(out, "\"reason\":\"end of program\""));
  const auto nose = readArray<std::uint32_t>(out, "body/0/indices");
  const auto noseP = readArray<float>(out, "body/0/positions");
  CAM_EXPECT(nose.size() % 3 == 0 && !nose.empty());
  for (std::uint32_t i : nose) CAM_EXPECT(3 * i + 2 < noseP.size());
  // The flutes hang from the gauge point (0,0,0) by the gauge length: tip at Z -95, home frame.
  const auto flutes = readArray<float>(out, "tool/1/flutes/positions");
  float lowest = 1e9f;
  for (std::size_t k = 2; k < flutes.size(); k += 3) lowest = std::min(lowest, flutes[k]);
  CAM_EXPECT(std::fabs(lowest - (-95.0f)) < 1e-4f);
  // Final stock is smaller than the 100 x 60 x 20 box (the contour cut a 2 mm step).
  CAM_EXPECT(arrayRef(out, "stock/1/indices").found);
}

CAM_TEST(HsimApi, FixturePeckDrillIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_peck_drill.nc"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, OutputIsDeterministic) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  const std::string a = run(prog);
  const std::vector<std::uint8_t> blobA(hsim_result_data(), hsim_result_data() + hsim_result_data_size());
  const std::string b = run(prog);
  CAM_EXPECT(a == b);
  CAM_EXPECT(blobA.size() == hsim_result_data_size() &&
             std::memcmp(blobA.data(), hsim_result_data(), blobA.size()) == 0);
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
                      "\"line\":3,\"message\":\"H5 is not set in the job\""));
}

CAM_TEST(HsimApi, WorkOffsetOutsideTravelIsAPrerunError) {
  const std::string job = edit(viseJob(), "\"G54\": [-350.0, -200.0, -400.0]", "\"G54\": [-850.0, -200.0, -400.0]");
  const std::string out = run(testMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"work_offset_outside_travel\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":0,\"message\":\"G54 X-850 is outside X travel [-762, 0]\""));
}

CAM_TEST(HsimApi, WrongHForTheToolIsAPrerunError) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H02 Z5.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"length_offset_not_tool\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
}

CAM_TEST(HsimApi, UnknownCodeCannotVerifyWithLine) {
  const std::string out = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":4,"));
  CAM_EXPECT(has(out, "\"motionCount\":0"));
  CAM_EXPECT(has(out, "\"engineStatus\":\"not_run\""));
  // The machine, fixtures and uncut stock are still drawn.
  CAM_EXPECT(has(out, "\"machine\":{\"drawn\":true"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"fixture\""));
  CAM_EXPECT(has(out, "\"stockSnapshots\":[{\"throughMotion\":-1,\"time\":0,\"reason\":\"initial\""));
}

CAM_TEST(HsimApi, RapidIntoStockIsAnIssueOnItsLine) {
  const std::string out = run(kRapidIntoStock);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"program\":\"\",\"line\":6,"));
  CAM_EXPECT(has(out, "\"bodies\":[\"flutes\",\"stock\"],\"roles\":[\"flutes\",\"stock\"]"));
}

CAM_TEST(HsimApi, FixtureContactIsReportedWithLineBodiesAndPosition) {
  const std::string out = run(kFixtureContact);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"fixture_contact\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":8,\"message\":\"line 8: fixture_contact: flutes / fixed jaw at X-385.0099 Y-210 Z-313"));
  CAM_EXPECT(has(out, "\"motion\":3,\"bodies\":[\"flutes\",\"fixed jaw\"],\"roles\":[\"flutes\",\"fixture\"],\"distance\":"));
  CAM_EXPECT(has(out, "\"tool\":1,\"workOffset\":\"G54\",\"workOffsetValue\":[-350,-200,-400],\"lengthOffset\":1,"
                      "\"lengthOffsetValue\":95,"));
  // Placed in the viewer: the tool tip at the contact, in setup work coordinates X-35.0099
  // Y-10 Z-8 (machine Z -313 = -8 - 400 + 95), at a playback time inside motion 3 (line 8).
  const auto at = out.find("\"kind\":\"fixture_contact\"");
  CAM_ASSERT(at != std::string::npos);
  CAM_EXPECT(out.find("\"positionWcs\":[-35.009885877370834,-10,-8]", at) != std::string::npos);
  const auto t0 = readArray<double>(out, "motion/t0");
  const auto t1 = readArray<double>(out, "motion/t1");
  CAM_ASSERT(t0.size() == 5);
  const auto tp = out.find("\"time\":", at);
  const double time = std::atof(out.c_str() + tp + 7);
  CAM_EXPECT(time > t0[3] && time < t1[3]);
}

CAM_TEST(HsimApi, MissingLengthCompensationIsACrash) {
  // Without G43 the real tool hangs 95 mm below where the program thinks: the rapid to Z5 drives
  // the holder into the stock and the vise.
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nZ5.\nG01 Z-1. F100.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"holder_contact\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
  CAM_EXPECT(has(out, "(G54, no H, T1)"));
}

CAM_TEST(HsimApi, NoToolChangeBeforeFirstMoveCannotVerify) {
  const std::string out = run("G00 G90 G54 X50. Y30.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"cannot_verify\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":1,"));
  CAM_EXPECT(has(out, "no tool is known in the spindle"));
}

CAM_TEST(HsimApi, G28AtProgramStartIsAccepted) {
  const std::string out =
      run("G28 G91 Z0.\nG90\nT1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, IncrementalZFromUnknownHeightCannotVerify) {
  const std::string out = run("T1 M06\nG91 G00 Z-100.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"cannot_verify\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":2,"));
}

CAM_TEST(HsimApi, LowFirstRapidCannotVerify) {
  // Lowering from tool-change height to below the stock top at an XY the program has not set.
  CAM_EXPECT(has(run("T1 M06\nG43 H01 Z-5.\nM30\n"), "\"status\":\"cannot verify\""));
}

CAM_TEST(HsimApi, OtherWorkOffsetCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G55 X50. Y30.\nG43 H01 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"missing_work_offset\",\"severity\":\"error\",\"program\":\"\",\"line\":2,"));
  CAM_EXPECT(has(out, "cannot verify: G55 is not set in the job"));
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

  // Opened (a path is allowed; the last component must match): simulated through the call by V4
  // (G43 is followed into the subprogram), and motions carry the program index.
  out = run(testMachine(), job, main, {{"C:\\nc\\O1000.nc", sub}});
  CAM_EXPECT(has(out, "\"programs\":[\"\",\"O1000\"]"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(!has(out, "subprogram_missing"));
  const auto prog = readArray<std::int32_t>(out, "motion/program");
  const auto line = readArray<std::int32_t>(out, "motion/line");
  bool plunge = false;   // O1000 line 4: G01 Z-1.
  for (std::size_t k = 0; k < prog.size(); ++k) plunge = plunge || (prog[k] == 1 && line[k] == 4);
  CAM_EXPECT(plunge);

  // A fault inside the subprogram is reported on the subprogram's line.
  out = run(testMachine(), job, main, {{"O1000.nc", "%\nO1000\nG00 Z5.\nG00 Z-1.\nG00 Z25.\nM99\n%\n"}});
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"program\":\"O1000\",\"line\":4,"));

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
